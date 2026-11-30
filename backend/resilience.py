"""Resilience, rate-limiting, idempotency, and log-sanitization primitives."""

from __future__ import annotations

import hashlib
import hmac
import ipaddress
import json
import logging
import os
import re
import threading
import time
from collections import OrderedDict
from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any

_CONTROL_CHARS_RE = re.compile(r"[\x00-\x1f\x7f]")
_KEY_ID_RE = re.compile(r"\A[A-Za-z0-9._-]{1,64}\Z")


def sanitize_log_value(val: Any) -> str:
    """Escape ASCII control characters (CRLF, ANSI ESC, NUL) to prevent log injection."""
    return _CONTROL_CHARS_RE.sub(lambda m: f"\\x{ord(m.group(0)):02x}", str(val))


class _LogSanitizingFilter(logging.Filter):
    """Strip CR/LF and terminal control characters across messages and non-numeric args."""

    @staticmethod
    def _sanitize_arg(arg: Any) -> Any:
        if arg is None or isinstance(arg, (bool, int, float)):
            return arg
        return sanitize_log_value(arg)

    def filter(self, record: logging.LogRecord) -> bool:
        if isinstance(record.msg, str):
            record.msg = sanitize_log_value(record.msg)
        if record.args:
            if isinstance(record.args, dict):
                record.args = {k: self._sanitize_arg(v) for k, v in record.args.items()}
            elif isinstance(record.args, tuple):
                record.args = tuple(self._sanitize_arg(a) for a in record.args)
        return True


def install_log_sanitizer(logger: logging.Logger | None = None) -> None:
    """Attach `_LogSanitizingFilter` idempotently to the target or root logger."""
    target = logger or logging.getLogger()
    if not any(isinstance(f, _LogSanitizingFilter) for f in target.filters):
        target.addFilter(_LogSanitizingFilter())


class TokenBucketRateLimiter:
    """Thread-safe per-client token-bucket rate limiter with bounded LRU tracking."""

    def __init__(
        self,
        rate_per_sec: float = 10.0,
        burst: int = 30,
        max_clients: int = 4096,
    ) -> None:
        if rate_per_sec <= 0 or burst <= 0 or max_clients <= 0:
            raise ValueError("rate_per_sec, burst, and max_clients must be positive")
        self.rate_per_sec = float(rate_per_sec)
        self.burst = float(burst)
        self.max_clients = int(max_clients)
        self._lock = threading.Lock()
        self._buckets: OrderedDict[str, tuple[float, float]] = OrderedDict()

    def allow(self, client_key: str, cost: float = 1.0) -> tuple[bool, float]:
        """Return `(allowed, retry_after_sec)` for `client_key`."""
        now = time.monotonic()
        with self._lock:
            tokens, last = self._buckets.get(client_key, (self.burst, now))
            elapsed = max(0.0, now - last)
            tokens = min(self.burst, tokens + elapsed * self.rate_per_sec)
            if tokens >= cost:
                tokens -= cost
                self._buckets[client_key] = (tokens, now)
                self._buckets.move_to_end(client_key)
                while len(self._buckets) > self.max_clients:
                    self._buckets.popitem(last=False)
                return True, 0.0

            deficit = cost - tokens
            retry_after = max(0.1, deficit / self.rate_per_sec)
            self._buckets[client_key] = (tokens, now)
            self._buckets.move_to_end(client_key)
            return False, round(retry_after, 2)


class CircuitState(str, Enum):
    CLOSED = "closed"
    OPEN = "open"
    HALF_OPEN = "half_open"


class CircuitBreaker:
    """Thread-safe circuit breaker guarding storage/external I/O dependencies."""

    def __init__(
        self,
        name: str,
        failure_threshold: int = 5,
        recovery_timeout_sec: float = 15.0,
        half_open_max_calls: int = 1,
    ) -> None:
        self.name = name
        self.failure_threshold = max(1, int(failure_threshold))
        self.recovery_timeout_sec = max(0.1, float(recovery_timeout_sec))
        self.half_open_max_calls = max(1, int(half_open_max_calls))
        self._lock = threading.Lock()
        self._state = CircuitState.CLOSED
        self._failures = 0
        self._opened_at = 0.0
        self._half_open_inflight = 0

    @property
    def state(self) -> CircuitState:
        with self._lock:
            if (
                self._state == CircuitState.OPEN
                and (time.monotonic() - self._opened_at) >= self.recovery_timeout_sec
            ):
                self._state = CircuitState.HALF_OPEN
            return self._state

    def allow_request(self) -> bool:
        with self._lock:
            if self._state == CircuitState.CLOSED:
                return True
            if self._state == CircuitState.OPEN:
                if (time.monotonic() - self._opened_at) >= self.recovery_timeout_sec:
                    self._state = CircuitState.HALF_OPEN
                    self._half_open_inflight = 1
                    return True
                return False
            if self._half_open_inflight < self.half_open_max_calls:
                self._half_open_inflight += 1
                return True
            return False

    def cancel_request(self) -> None:
        """Release a half-open probe slot if a caller aborts before recording an outcome."""
        with self._lock:
            if self._state == CircuitState.HALF_OPEN:
                self._half_open_inflight = max(0, self._half_open_inflight - 1)

    def record_success(self) -> None:
        with self._lock:
            self._failures = 0
            self._state = CircuitState.CLOSED
            self._half_open_inflight = 0

    def record_failure(self) -> None:
        with self._lock:
            self._failures += 1
            if self._state == CircuitState.HALF_OPEN or self._failures >= self.failure_threshold:
                self._state = CircuitState.OPEN
                self._opened_at = time.monotonic()
                self._half_open_inflight = 0


class IdempotencyOutcome(str, Enum):
    NEW = "new"
    REPLAY = "replay"
    CONFLICT = "conflict"


@dataclass(frozen=True)
class _IdempotencyEntry:
    payload_hash: str
    status_code: int
    response: dict[str, Any]
    expires_at: float


class IdempotencyStore:
    """TTL-bounded store for HTTP `Idempotency-Key` deduplication and conflict detection."""

    def __init__(self, ttl_sec: float = 300.0, max_entries: int = 2048) -> None:
        self.ttl_sec = float(ttl_sec)
        self.max_entries = int(max_entries)
        self._lock = threading.Lock()
        self._entries: OrderedDict[str, _IdempotencyEntry] = OrderedDict()

    @staticmethod
    def hash_request(scope: str, payload: Any) -> str:
        encoded = json.dumps({"scope": scope, "payload": payload}, sort_keys=True, separators=(",", ":"))
        return hashlib.sha256(encoded.encode("utf-8")).hexdigest()

    def _evict_expired_locked(self, now: float) -> None:
        expired = [k for k, v in self._entries.items() if v.expires_at <= now]
        for k in expired:
            del self._entries[k]

    def check(self, key: str, payload_hash: str) -> tuple[IdempotencyOutcome, int | None, dict[str, Any] | None]:
        now = time.monotonic()
        with self._lock:
            self._evict_expired_locked(now)
            entry = self._entries.get(key)
            if entry is None:
                return IdempotencyOutcome.NEW, None, None
            if entry.payload_hash != payload_hash:
                return IdempotencyOutcome.CONFLICT, None, None
            self._entries.move_to_end(key)
            return IdempotencyOutcome.REPLAY, entry.status_code, dict(entry.response)

    def store(self, key: str, payload_hash: str, status_code: int, response: dict[str, Any]) -> None:
        now = time.monotonic()
        with self._lock:
            self._evict_expired_locked(now)
            self._entries[key] = _IdempotencyEntry(
                payload_hash=payload_hash,
                status_code=status_code,
                response=dict(response),
                expires_at=now + self.ttl_sec,
            )
            self._entries.move_to_end(key)
            while len(self._entries) > self.max_entries:
                self._entries.popitem(last=False)


def read_secret_file(env_var: str, file_env_var: str) -> str:
    """Load a secret from `file_env_var` when set (fail-closed if empty/unreadable), else `env_var`."""
    secret_path_raw = (os.getenv(file_env_var) or "").strip()
    if secret_path_raw:
        secret_path = Path(secret_path_raw)
        try:
            content = secret_path.read_text(encoding="utf-8").strip()
        except OSError as exc:
            raise ValueError(f"Unable to read secret file from {file_env_var}: {exc}") from exc
        if not content:
            raise ValueError(f"Secret file referenced by {file_env_var} is empty")
        return content
    return os.getenv(env_var, "")


def extract_api_key(headers: Mapping[str, str]) -> str | None:
    """Extract an API key from `X-API-Key` or `Authorization: Bearer` headers."""
    api_key: str | None = None
    bearer: str | None = None
    for k, v in headers.items():
        lk = k.lower()
        if lk == "x-api-key" and v:
            api_key = v.strip()
        elif lk == "authorization" and v:
            parts = v.strip().split(None, 1)
            if len(parts) == 2 and parts[0].lower() == "bearer":
                bearer = parts[1].strip()
    return api_key or bearer or None


def parse_api_keys(single_key: str = "", multi_keys_raw: str = "") -> dict[str, str]:
    """Parse `key_id:secret` pairs for zero-downtime key rotation, preserving legacy `single_key`."""
    ring: dict[str, str] = {}
    unnamed_idx = 1
    for raw_entry in (multi_keys_raw or "").split(","):
        entry = raw_entry.strip()
        if not entry:
            continue
        if ":" in entry:
            key_id, secret = entry.split(":", 1)
            key_id = key_id.strip()
            secret = secret.strip()
            if key_id and secret and _KEY_ID_RE.match(key_id):
                ring[key_id] = secret
        else:
            while f"key-{unnamed_idx}" in ring:
                unnamed_idx += 1
            ring[f"key-{unnamed_idx}"] = entry
            unnamed_idx += 1

    single = (single_key or "").strip()
    if single and single not in ring.values():
        ring.setdefault("default", single)
    return ring


def verify_api_key_ring(provided: str | None, key_ring: Mapping[str, str]) -> str | None:
    """Constant-time verification against all active keys; returns matched `key_id` or `None`."""
    if not key_ring:
        return "anonymous"
    if not provided:
        return None
    provided_bytes = provided.encode("utf-8")
    matched_id: str | None = None
    for key_id, secret in key_ring.items():
        if hmac.compare_digest(provided_bytes, secret.encode("utf-8")):
            matched_id = key_id
    return matched_id


IPNetwork = ipaddress.IPv4Network | ipaddress.IPv6Network


def parse_trusted_proxy_networks(cidrs_raw: str) -> tuple[IPNetwork, ...]:
    """Parse comma-separated trusted proxy IPs or CIDRs."""
    nets: list[IPNetwork] = []
    for raw in (cidrs_raw or "").split(","):
        entry = raw.strip()
        if not entry:
            continue
        try:
            nets.append(ipaddress.ip_network(entry, strict=False))
        except ValueError:
            continue
    return tuple(nets)


def _ip_in_networks(ip_str: str, networks: tuple[IPNetwork, ...]) -> bool:
    try:
        addr = ipaddress.ip_address(ip_str)
    except ValueError:
        return False
    return any(addr in net for net in networks)


def resolve_client_ip(
    peer_ip: str | None,
    headers: Mapping[str, str],
    trusted_proxies: tuple[IPNetwork, ...],
) -> str:
    """Trust `X-Forwarded-For` (rightmost untrusted hop) only when `peer_ip` is a trusted proxy."""
    peer = (peer_ip or "").strip()
    if not peer:
        return "unknown"
    if not trusted_proxies or not _ip_in_networks(peer, trusted_proxies):
        return peer

    xff = ""
    for k, v in headers.items():
        if k.lower() == "x-forwarded-for" and v:
            xff = v
            break
    if not xff:
        return peer

    hops = [part.strip() for part in xff.split(",") if part.strip()]
    for hop in reversed(hops):
        try:
            ipaddress.ip_address(hop)
        except ValueError:
            return peer
        if not _ip_in_networks(hop, trusted_proxies):
            return hop
    return peer


class AuthFailureGuard:
    """Progressive exponential lockout for repeated auth/CSRF failures per client IP."""

    def __init__(
        self,
        threshold: int = 5,
        base_block_sec: float = 15.0,
        max_block_sec: float = 300.0,
        max_clients: int = 4096,
    ) -> None:
        self.threshold = max(1, int(threshold))
        self.base_block_sec = max(1.0, float(base_block_sec))
        self.max_block_sec = max(self.base_block_sec, float(max_block_sec))
        self.max_clients = max(1, int(max_clients))
        self._lock = threading.Lock()
        self._entries: OrderedDict[str, tuple[int, float]] = OrderedDict()

    def is_blocked(self, client_ip: str) -> tuple[bool, float]:
        now = time.monotonic()
        with self._lock:
            entry = self._entries.get(client_ip)
            if entry is None:
                return False, 0.0
            _, blocked_until = entry
            if now < blocked_until:
                self._entries.move_to_end(client_ip)
                return True, round(max(0.1, blocked_until - now), 2)
            return False, 0.0

    def record_failure(self, client_ip: str) -> float:
        now = time.monotonic()
        with self._lock:
            fails, _ = self._entries.get(client_ip, (0, 0.0))
            fails += 1
            block_sec = 0.0
            blocked_until = 0.0
            if fails >= self.threshold:
                exponent = min(10, fails - self.threshold)
                block_sec = min(self.max_block_sec, self.base_block_sec * (2**exponent))
                blocked_until = now + block_sec
            self._entries[client_ip] = (fails, blocked_until)
            self._entries.move_to_end(client_ip)
            while len(self._entries) > self.max_clients:
                self._entries.popitem(last=False)
            return round(block_sec, 2)

    def record_success(self, client_ip: str) -> None:
        with self._lock:
            self._entries.pop(client_ip, None)
