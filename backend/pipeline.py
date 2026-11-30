"""Shared telemetry ingestion pipeline, SSE broadcaster, and metrics counters."""

from __future__ import annotations

import json
import logging
import queue
import threading
import time
from collections import OrderedDict
from typing import Any

from backend.clinical import ClinicalAlertEvaluator
from backend.resilience import CircuitBreaker, TokenBucketRateLimiter
from backend.schema import (
    TelemetryValidationError,
    build_dlq_record,
    validate_status_payload,
    validate_telemetry_payload,
)
from backend.storage import SQLiteStorage

LOGGER = logging.getLogger(__name__)


class SSEBroker:
    """Thread-safe Server-Sent Events fan-out with global & per-IP caps and bounded queues."""

    def __init__(
        self,
        max_subscribers: int = 64,
        queue_size: int = 64,
        max_per_ip: int = 8,
    ) -> None:
        self.max_subscribers = max(1, int(max_subscribers))
        self.queue_size = max(1, int(queue_size))
        self.max_per_ip = max(1, int(max_per_ip))
        self._lock = threading.Lock()
        self._subs: set[queue.Queue[str]] = set()
        self._sub_ips: dict[queue.Queue[str], str] = {}
        self._ip_counts: dict[str, int] = {}

    def subscribe_with_reason(
        self, client_ip: str = "unknown"
    ) -> tuple[queue.Queue[str] | None, str | None]:
        ip_key = (client_ip or "unknown").strip() or "unknown"
        q: queue.Queue[str] = queue.Queue(maxsize=self.queue_size)
        with self._lock:
            if self._ip_counts.get(ip_key, 0) >= self.max_per_ip:
                return None, "ip_limit"
            if len(self._subs) >= self.max_subscribers:
                return None, "global_limit"
            self._subs.add(q)
            self._sub_ips[q] = ip_key
            self._ip_counts[ip_key] = self._ip_counts.get(ip_key, 0) + 1
            return q, None

    def subscribe(self, client_ip: str = "unknown") -> queue.Queue[str] | None:
        q, _ = self.subscribe_with_reason(client_ip)
        return q

    def unsubscribe(self, q: queue.Queue[str]) -> None:
        with self._lock:
            self._subs.discard(q)
            ip_key = self._sub_ips.pop(q, None)
            if ip_key is not None:
                remaining = self._ip_counts.get(ip_key, 0) - 1
                if remaining > 0:
                    self._ip_counts[ip_key] = remaining
                else:
                    self._ip_counts.pop(ip_key, None)

    def publish(self, event_name: str, payload: dict[str, Any]) -> None:
        frame = f"event: {event_name}\ndata: {json.dumps(payload, separators=(',', ':'))}\n\n"
        with self._lock:
            subs = list(self._subs)
        for q in subs:
            try:
                q.put_nowait(frame)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(frame)
                except queue.Empty:
                    pass


class TelemetryPipeline:
    """Validates, evaluates clinically, persists, and broadcasts device events."""

    def __init__(
        self,
        storage: SQLiteStorage,
        evaluator: ClinicalAlertEvaluator | None = None,
        sse_broker: SSEBroker | None = None,
        *,
        max_devices: int = 128,
        per_device_rate_per_sec: float = 10.0,
        per_device_burst: int = 100,
    ) -> None:
        self.storage = storage
        self.evaluator = evaluator or ClinicalAlertEvaluator(cooldown_sec=60.0)
        self.sse = sse_broker or SSEBroker()
        self.storage_breaker = CircuitBreaker("sqlite_storage", failure_threshold=5, recovery_timeout_sec=10.0)
        self.started_at = time.monotonic()
        self.max_devices = max(1, int(max_devices))
        self._device_limiter = TokenBucketRateLimiter(
            rate_per_sec=per_device_rate_per_sec,
            burst=per_device_burst,
            max_clients=max(256, self.max_devices * 2),
        )
        self._seq_lock = threading.Lock()
        self._last_seen_seq: OrderedDict[str, tuple[int, int | None]] = OrderedDict()

        self._metrics_lock = threading.Lock()
        self.ingested_total = 0
        self.dlq_total = 0
        self.alerts_emitted_total = 0

    def _reject_to_dlq(self, topic: str, raw_payload: bytes | str, reason: str) -> None:
        dlq_rec = build_dlq_record(topic, raw_payload, reason)
        LOGGER.warning("Rejected telemetry on topic=%s: %s", topic, reason)
        if self.storage_breaker.allow_request():
            try:
                self.storage.record_dlq(dlq_rec)
                self.storage_breaker.record_success()
            except Exception:
                self.storage_breaker.record_failure()
            except BaseException:
                self.storage_breaker.cancel_request()
                raise
        with self._metrics_lock:
            self.dlq_total += 1

    def ingest_telemetry_ex(
        self,
        raw_payload: bytes | str,
        *,
        topic: str = "internal",
        expected_device_id: str | None = None,
    ) -> tuple[str, list[dict[str, Any]]]:
        """Validate, evaluate, persist, and broadcast a telemetry frame with explicit outcome."""
        try:
            event = validate_telemetry_payload(
                raw_payload,
                expected_device_id=expected_device_id,
            )
        except TelemetryValidationError as exc:
            self._reject_to_dlq(topic, raw_payload, str(exc))
            return "dlq", []

        allowed_dev, _ = self._device_limiter.allow(event.device_id)
        if not allowed_dev:
            self._reject_to_dlq(topic, raw_payload, "Device telemetry rate limit exceeded")
            return "dlq", []

        if not self.storage.has_device_or_capacity(event.device_id, self.max_devices):
            self._reject_to_dlq(topic, raw_payload, "Maximum registered devices limit reached")
            return "dlq", []

        if event.seq is not None:
            with self._seq_lock:
                prev = self._last_seen_seq.get(event.device_id)
                if prev is not None:
                    prev_seq, prev_uptime = prev
                    rebooted = (
                        event.uptime_ms is not None
                        and prev_uptime is not None
                        and event.uptime_ms < prev_uptime
                    )
                    if not rebooted and event.seq <= prev_seq:
                        self._reject_to_dlq(
                            topic,
                            raw_payload,
                            f"Replayed or out-of-order seq {event.seq} <= {prev_seq}",
                        )
                        return "dlq", []

        statuses, findings = self.evaluator.evaluate_telemetry(event.device_id, event.metrics)
        if not self.storage_breaker.allow_request():
            LOGGER.error("Storage circuit breaker OPEN; dropping frame for %s", event.device_id)
            return "retryable_error", []

        try:
            created_alerts = self.storage.record_telemetry(event, statuses, findings)
            self.storage_breaker.record_success()
        except Exception as exc:
            self.storage_breaker.record_failure()
            LOGGER.exception("Failed persisting telemetry for %s: %s", event.device_id, exc)
            return "retryable_error", []
        except BaseException:
            self.storage_breaker.cancel_request()
            raise

        if event.seq is not None:
            with self._seq_lock:
                self._last_seen_seq[event.device_id] = (event.seq, event.uptime_ms)
                self._last_seen_seq.move_to_end(event.device_id)
                while len(self._last_seen_seq) > max(256, self.max_devices * 2):
                    self._last_seen_seq.popitem(last=False)

        with self._metrics_lock:
            self.ingested_total += 1
            self.alerts_emitted_total += len(created_alerts)

        self.sse.publish(
            "telemetry",
            {
                "device_id": event.device_id,
                "recorded_at": event.recorded_at.isoformat(),
                "metrics": statuses,
                "sensor_status": event.sensor_status,
            },
        )
        for alert in created_alerts:
            self.sse.publish("alert", alert)

        return "ok", created_alerts

    def ingest_telemetry(
        self,
        raw_payload: bytes | str,
        *,
        topic: str = "internal",
        expected_device_id: str | None = None,
    ) -> tuple[bool, list[dict[str, Any]]]:
        """Validate, evaluate, persist, and broadcast a telemetry frame."""
        outcome, created_alerts = self.ingest_telemetry_ex(
            raw_payload,
            topic=topic,
            expected_device_id=expected_device_id,
        )
        return outcome == "ok", created_alerts

    def ingest_status_ex(
        self,
        raw_payload: bytes | str,
        *,
        topic: str = "internal",
        expected_device_id: str | None = None,
    ) -> str:
        """Process device online/offline status (including MQTT LWT) with explicit outcome."""
        try:
            device_id, status = validate_status_payload(
                raw_payload,
                expected_device_id=expected_device_id,
            )
        except TelemetryValidationError as exc:
            self._reject_to_dlq(topic, raw_payload, str(exc))
            return "dlq"

        if not self.storage.has_device_or_capacity(device_id, self.max_devices):
            self._reject_to_dlq(topic, raw_payload, "Maximum registered devices limit reached")
            return "dlq"

        if not self.storage_breaker.allow_request():
            LOGGER.error("Storage circuit breaker OPEN; dropping status for %s", device_id)
            return "retryable_error"
        try:
            self.storage.set_device_status(device_id, status)
            self.storage_breaker.record_success()
        except Exception as exc:
            self.storage_breaker.record_failure()
            LOGGER.exception("Failed persisting status for %s: %s", device_id, exc)
            return "retryable_error"
        except BaseException:
            self.storage_breaker.cancel_request()
            raise
        self.sse.publish("status", {"device_id": device_id, "status": status})
        return "ok"

    def ingest_status(
        self,
        raw_payload: bytes | str,
        *,
        topic: str = "internal",
        expected_device_id: str | None = None,
    ) -> bool:
        """Process device online/offline status (including MQTT LWT)."""
        return (
            self.ingest_status_ex(
                raw_payload,
                topic=topic,
                expected_device_id=expected_device_id,
            )
            == "ok"
        )
