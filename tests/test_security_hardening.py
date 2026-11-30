"""Regression tests for supply-chain, container sandbox, zero-trust HTTP/SSE, and worst-case hardening."""

from __future__ import annotations

import json
import logging
import os
import re
import socket
import sqlite3
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

from backend.clinical import ClinicalAlertEvaluator
from backend.mqtt_worker import HealthMQTTWorker
from backend.pipeline import SSEBroker, TelemetryPipeline
from backend.resilience import (
    AuthFailureGuard,
    CircuitBreaker,
    CircuitState,
    _LogSanitizingFilter,
    parse_api_keys,
    parse_trusted_proxy_networks,
    read_secret_file,
    resolve_client_ip,
)
from backend.schema import TelemetryValidationError, validate_status_payload
from backend.storage import SQLiteStorage
from backend.web import create_web_server

PROJECT_ROOT = Path(__file__).resolve().parent.parent


class TestSecondPassResilience(unittest.TestCase):
    def test_log_sanitizer_escapes_exception_arguments(self) -> None:
        f = _LogSanitizingFilter()
        exc = ValueError("bad\r\npayload\x1b[31m")
        rec = logging.LogRecord("test", logging.WARNING, "", 0, "err=%s count=%d", (exc, 42), None)
        f.filter(rec)
        self.assertIsInstance(rec.args, tuple)
        self.assertNotIn("\r", rec.args[0])
        self.assertNotIn("\n", rec.args[0])
        self.assertNotIn("\x1b", rec.args[0])
        self.assertEqual(rec.args[1], 42)

    def test_circuit_breaker_half_open_single_probe_and_cancel(self) -> None:
        cb = CircuitBreaker("db", failure_threshold=1, recovery_timeout_sec=0.05, half_open_max_calls=1)
        cb.record_failure()
        self.assertEqual(cb.state, CircuitState.OPEN)
        time.sleep(0.1)
        self.assertTrue(cb.allow_request())
        self.assertFalse(cb.allow_request())
        cb.cancel_request()
        self.assertTrue(cb.allow_request())
        cb.record_success()
        self.assertEqual(cb.state, CircuitState.CLOSED)

    def test_auth_failure_guard_lockout_and_evaluator_lru_bound(self) -> None:
        guard = AuthFailureGuard(threshold=3, base_block_sec=5.0, max_block_sec=30.0)
        self.assertEqual(guard.record_failure("10.0.0.5"), 0.0)
        self.assertEqual(guard.record_failure("10.0.0.5"), 0.0)
        block_sec = guard.record_failure("10.0.0.5")
        self.assertGreaterEqual(block_sec, 5.0)
        blocked, remaining = guard.is_blocked("10.0.0.5")
        self.assertTrue(blocked)
        self.assertGreater(remaining, 0.0)
        guard.record_success("10.0.0.5")
        self.assertFalse(guard.is_blocked("10.0.0.5")[0])

        ev = ClinicalAlertEvaluator(cooldown_sec=60.0, max_entries=3)
        for i in range(6):
            ev.evaluate_telemetry(f"dev-{i}", {"bpm": 72.0})
        self.assertEqual(len(ev._last_state), 3)


class TestMQTTHardening(unittest.TestCase):
    def test_manual_ack_only_on_persisted_or_dlq_not_transient_error(self) -> None:
        storage = SQLiteStorage(":memory:")
        pipeline = TelemetryPipeline(storage=storage)
        worker = HealthMQTTWorker(pipeline)
        fake_client = MagicMock()

        try:
            # 1. Valid payload -> acked
            valid_msg = SimpleNamespace(
                mid=1,
                topic="health/devices/st-1/telemetry",
                payload=b'{"device_id":"st-1","metrics":{"bpm":72}}',
            )
            worker._on_message(fake_client, None, valid_msg)
            fake_client.ack.assert_called_with(1)

            # 2. Invalid schema -> DLQ'd and acked
            bad_msg = SimpleNamespace(
                mid=2,
                topic="health/devices/st-1/telemetry",
                payload=b"{broken",
            )
            worker._on_message(fake_client, None, bad_msg)
            fake_client.ack.assert_called_with(2)

            # 3. Circuit breaker OPEN -> retryable_error, NOT acked
            pipeline.storage_breaker.record_failure()
            for _ in range(5):
                pipeline.storage_breaker.record_failure()
            self.assertEqual(pipeline.storage_breaker.state, CircuitState.OPEN)
            retry_msg = SimpleNamespace(
                mid=3,
                topic="health/devices/st-1/telemetry",
                payload=b'{"device_id":"st-1","metrics":{"bpm":75}}',
            )
            worker._on_message(fake_client, None, retry_msg)
            self.assertNotIn(unittest.mock.call(3), fake_client.ack.mock_calls)
        finally:
            storage.close()

    def test_secret_file_and_require_tls_fail_closed(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            secret_path = Path(tmpdir) / "mqtt.secret"
            secret_path.write_text("s3cr3t-pw\n", encoding="utf-8")
            prev = os.environ.get("MQTT_PASSWORD_FILE")
            try:
                os.environ["MQTT_PASSWORD_FILE"] = str(secret_path)
                self.assertEqual(read_secret_file("MQTT_PASSWORD", "MQTT_PASSWORD_FILE"), "s3cr3t-pw")
            finally:
                if prev is None:
                    os.environ.pop("MQTT_PASSWORD_FILE", None)
                else:
                    os.environ["MQTT_PASSWORD_FILE"] = prev

        storage = SQLiteStorage(":memory:")
        try:
            pipeline = TelemetryPipeline(storage=storage)
            with self.assertRaises(ValueError):
                HealthMQTTWorker(pipeline, require_tls=True, ca_certs="")
        finally:
            storage.close()


class TestStorageAndSSEQuota(unittest.TestCase):
    def test_dlq_and_audit_log_are_bounded(self) -> None:
        storage = SQLiteStorage(":memory:", max_dlq_rows=3, max_audit_rows=4)
        try:
            for i in range(6):
                storage.record_dlq(
                    {
                        "topic": "t",
                        "reason": f"err-{i}",
                        "encoding": "utf-8",
                        "payload_preview": "x",
                    }
                )
                storage.record_audit(
                    event_type="test",
                    actor="op\r\n",
                    client_ip="127.0.0.1",
                    resource="/api/test",
                    outcome="200",
                )
            self.assertEqual(storage.get_snapshot()["totals"]["dlq_rows"], 3)
            events = storage.get_audit_log(limit=10)
            self.assertEqual(len(events), 4)
            self.assertNotIn("\r", events[0]["actor"])
        finally:
            storage.close()

    def test_sse_broker_enforces_per_ip_and_global_limits(self) -> None:
        broker = SSEBroker(max_subscribers=5, max_per_ip=2)
        q1, r1 = broker.subscribe_with_reason("10.0.0.1")
        q2, r2 = broker.subscribe_with_reason("10.0.0.1")
        q3, r3 = broker.subscribe_with_reason("10.0.0.1")
        self.assertIsNotNone(q1)
        self.assertIsNone(r1)
        self.assertIsNotNone(q2)
        self.assertIsNone(r2)
        self.assertIsNone(q3)
        self.assertEqual(r3, "ip_limit")

        q4, _ = broker.subscribe_with_reason("10.0.0.2")
        q5, _ = broker.subscribe_with_reason("10.0.0.2")
        q6, _ = broker.subscribe_with_reason("10.0.0.3")
        q7, r7 = broker.subscribe_with_reason("10.0.0.4")
        self.assertIsNotNone(q4)
        self.assertIsNotNone(q5)
        self.assertIsNotNone(q6)
        self.assertIsNone(q7)
        self.assertEqual(r7, "global_limit")

        assert q1 is not None
        broker.unsubscribe(q1)
        q_re, r_re = broker.subscribe_with_reason("10.0.0.1")
        self.assertIsNotNone(q_re)
        self.assertIsNone(r_re)

    def test_pipeline_anti_replay_device_cardinality_and_audit_chain(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            db_path = Path(tmpdir) / "audit.db"
            storage = SQLiteStorage(db_path)
            pipeline = TelemetryPipeline(storage=storage, max_devices=2)
            try:
                # Device 1 & 2 succeed
                ok1, _ = pipeline.ingest_telemetry(
                    json.dumps({"device_id": "d1", "seq": 10, "uptime_ms": 5000, "metrics": {"bpm": 72}}),
                    topic="health/devices/d1/telemetry",
                    expected_device_id="d1",
                )
                ok2, _ = pipeline.ingest_telemetry(
                    json.dumps({"device_id": "d2", "seq": 1, "uptime_ms": 1000, "metrics": {"bpm": 75}}),
                    topic="health/devices/d2/telemetry",
                    expected_device_id="d2",
                )
                self.assertTrue(ok1 and ok2)

                # Replay same seq -> DLQ
                rep_ok, _ = pipeline.ingest_telemetry(
                    json.dumps({"device_id": "d1", "seq": 10, "uptime_ms": 6000, "metrics": {"bpm": 72}}),
                    topic="health/devices/d1/telemetry",
                    expected_device_id="d1",
                )
                self.assertFalse(rep_ok)

                # Device reboot (uptime_ms < previous) with seq=1 -> allowed
                reb_ok, _ = pipeline.ingest_telemetry(
                    json.dumps({"device_id": "d1", "seq": 1, "uptime_ms": 500, "metrics": {"bpm": 73}}),
                    topic="health/devices/d1/telemetry",
                    expected_device_id="d1",
                )
                self.assertTrue(reb_ok)

                # Device 3 exceeds max_devices=2 -> DLQ
                cap_ok, _ = pipeline.ingest_telemetry(
                    json.dumps({"device_id": "d3", "seq": 1, "uptime_ms": 1000, "metrics": {"bpm": 70}}),
                    topic="health/devices/d3/telemetry",
                    expected_device_id="d3",
                )
                self.assertFalse(cap_ok)

                # Audit chain intact, then tampered directly in SQLite
                storage.record_audit(event_type="t1", actor="op", client_ip="127.0.0.1", resource="/a", outcome="200")
                storage.record_audit(event_type="t2", actor="op", client_ip="127.0.0.1", resource="/b", outcome="200")
                self.assertEqual(storage.verify_audit_chain(), (True, 2))
            finally:
                storage.close()

            conn = sqlite3.connect(db_path)
            conn.execute("UPDATE audit_log SET outcome = '403' WHERE id = 1")
            conn.commit()
            conn.close()

            storage2 = SQLiteStorage(db_path)
            try:
                valid, count = storage2.verify_audit_chain()
                self.assertFalse(valid)
                self.assertEqual(count, 2)
            finally:
                storage2.close()


class TestWebZeroTrustAndHeaders(unittest.TestCase):
    def setUp(self) -> None:
        self.storage = SQLiteStorage(":memory:")
        self.pipeline = TelemetryPipeline(
            storage=self.storage,
            evaluator=ClinicalAlertEvaluator(cooldown_sec=0.0),
            sse_broker=SSEBroker(max_subscribers=16, max_per_ip=2),
        )
        self.key_ring = parse_api_keys(multi_keys_raw="k1:secret-alpha,k2:secret-beta")
        self.trusted = parse_trusted_proxy_networks("127.0.0.1/32")
        self.server, self.csrf_token, self.port = create_web_server(
            self.pipeline,
            bind_host="127.0.0.1",
            port=0,
            demo_mode=True,
            api_key_ring=self.key_ring,
            trusted_proxies=self.trusted,
        )
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.storage.close()

    def _req(
        self,
        path: str,
        *,
        method: str = "GET",
        headers: dict[str, str] | None = None,
        body: bytes | None = None,
    ) -> tuple[int, dict[str, str], bytes]:
        req = urllib.request.Request(
            f"http://127.0.0.1:{self.port}{path}",
            data=body,
            method=method,
            headers=headers or {},
        )
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return resp.status, {k.lower(): v for k, v in resp.headers.items()}, resp.read()
        except urllib.error.HTTPError as err:
            return err.code, {k.lower(): v for k, v in err.headers.items()}, err.read()

    def test_isolation_headers_method_guard_and_api_key_rotation(self) -> None:
        code, hdrs, _ = self._req("/health")
        self.assertEqual(code, 200)
        self.assertEqual(hdrs.get("cross-origin-resource-policy"), "same-origin")
        self.assertEqual(hdrs.get("cross-origin-opener-policy"), "same-origin")
        self.assertIn("camera=()", hdrs.get("permissions-policy", ""))

        code, hdrs, _ = self._req("/api/snapshot", method="DELETE")
        self.assertEqual(code, 405)
        self.assertIn("POST", hdrs.get("allow", ""))

        # Protected /api/* rejects missing/wrong key, accepts either rotated key
        code, _, _ = self._req("/api/snapshot")
        self.assertEqual(code, 401)

        code, _, _ = self._req("/api/snapshot", headers={"X-API-Key": "secret-alpha"})
        self.assertEqual(code, 200)

        code, _, _ = self._req("/api/snapshot", headers={"Authorization": "Bearer secret-beta"})
        self.assertEqual(code, 200)

    def test_idempotency_key_validation_and_audit_log_endpoint(self) -> None:
        _, alerts = self.pipeline.ingest_telemetry(
            json.dumps({"device_id": "st-1", "metrics": {"spo2_pct": 87.0}}),
            topic="health/devices/st-1/telemetry",
            expected_device_id="st-1",
        )
        alert_id = alerts[0]["id"]

        bad_headers = {
            "X-API-Key": "secret-alpha",
            "X-CSRF-Token": self.csrf_token,
            "Content-Type": "application/json",
            "Idempotency-Key": "bad key with spaces!",
        }
        code, _, _ = self._req(f"/api/alerts/{alert_id}/ack", method="POST", headers=bad_headers, body=b"{}")
        self.assertEqual(code, 400)

        ok_headers = {
            "X-API-Key": "secret-alpha",
            "X-CSRF-Token": self.csrf_token,
            "Content-Type": "application/json",
            "Idempotency-Key": "ack-valid-1",
        }
        code, _, _ = self._req(
            f"/api/alerts/{alert_id}/ack",
            method="POST",
            headers=ok_headers,
            body=b'{"actor":"nurse\\r\\n"}',
        )
        self.assertEqual(code, 200)

        code, _, raw = self._req("/api/audit?limit=10", headers={"X-API-Key": "secret-alpha"})
        self.assertEqual(code, 200)
        audit_body = json.loads(raw)
        self.assertTrue(audit_body["chain_valid"])
        events = audit_body["events"]
        self.assertTrue(any(e["event_type"] == "alert_ack" for e in events))

        # Request smuggling guard: Transfer-Encoding rejected with 411
        smuggle_headers = {
            "X-API-Key": "secret-alpha",
            "X-CSRF-Token": self.csrf_token,
            "Content-Type": "application/json",
            "Transfer-Encoding": "chunked",
        }
        code, _, _ = self._req(
            f"/api/alerts/{alert_id}/ack",
            method="POST",
            headers=smuggle_headers,
            body=b"0\r\n\r\n",
        )
        self.assertEqual(code, 411)

        # Strict status schema rejects unexpected keys
        with self.assertRaises(TelemetryValidationError):
            validate_status_payload('{"device_id":"st-1","status":"online","extra":1}')

    def test_bruteforce_401_triggers_429_lockout(self) -> None:
        for _ in range(5):
            code, _, _ = self._req(
                "/api/snapshot",
                headers={"X-API-Key": "wrong-key", "X-Forwarded-For": "198.51.100.77"},
            )
            self.assertEqual(code, 401)
        code, hdrs, _ = self._req(
            "/api/snapshot",
            headers={"X-API-Key": "secret-alpha", "X-Forwarded-For": "198.51.100.77"},
        )
        self.assertEqual(code, 429)
        self.assertIn("retry-after", hdrs)

    def test_sse_per_ip_quota_over_http_and_trusted_proxy_ip(self) -> None:
        self.assertEqual(
            resolve_client_ip("10.9.9.9", {"X-Forwarded-For": "1.2.3.4"}, self.trusted),
            "10.9.9.9",
        )
        self.assertEqual(
            resolve_client_ip("127.0.0.1", {"X-Forwarded-For": "203.0.113.9, 127.0.0.1"}, self.trusted),
            "203.0.113.9",
        )

        # Open 2 live SSE sockets from same IP -> 3rd gets HTTP 429
        open_socks: list[socket.socket] = []
        try:
            for _ in range(2):
                s = socket.create_connection(("127.0.0.1", self.port), timeout=3.0)
                req = (
                    f"GET /api/stream HTTP/1.1\r\n"
                    f"Host: 127.0.0.1:{self.port}\r\n"
                    f"X-API-Key: secret-alpha\r\n"
                    f"X-Forwarded-For: 198.51.100.42\r\n\r\n"
                ).encode("ascii")
                s.sendall(req)
                head = s.recv(1024).decode("utf-8", errors="replace")
                self.assertIn("200 OK", head)
                open_socks.append(s)

            code, _, _ = self._req(
                "/api/stream",
                headers={
                    "X-API-Key": "secret-alpha",
                    "X-Forwarded-For": "198.51.100.42",
                },
            )
            self.assertEqual(code, 429)
        finally:
            for s in open_socks:
                s.close()


class TestSupplyChainAndRepoPolicies(unittest.TestCase):
    def test_ci_actions_pinned_by_sha_and_dependabot_present(self) -> None:
        ci_text = (PROJECT_ROOT / ".github" / "workflows" / "ci.yml").read_text(encoding="utf-8")
        uses_lines = [ln.strip() for ln in ci_text.splitlines() if "uses:" in ln]
        self.assertGreaterEqual(len(uses_lines), 5)
        for line in uses_lines:
            self.assertRegex(line, r"@[0-9a-f]{40}\b", f"Action not SHA-pinned: {line}")
        self.assertIn("bandit ", ci_text)
        self.assertIn('scanners: "secret"', ci_text)
        self.assertIn("cyclonedx", ci_text)
        self.assertIn("USE_TLS 1", ci_text)
        self.assertTrue((PROJECT_ROOT / ".github" / "dependabot.yml").is_file())

    def test_lockfile_dockerfile_and_compose_sandbox(self) -> None:
        lock_text = (PROJECT_ROOT / "requirements.lock").read_text(encoding="utf-8")
        self.assertIn("--hash=sha256:", lock_text)

        df_text = (PROJECT_ROOT / "Dockerfile").read_text(encoding="utf-8")
        self.assertRegex(df_text, r"FROM python:3\.12-slim@sha256:[0-9a-f]{64}")
        self.assertIn("--require-hashes", df_text)

        dc_text = (PROJECT_ROOT / "docker-compose.yml").read_text(encoding="utf-8")
        self.assertIn("cap_drop:", dc_text)
        self.assertIn("pids_limit:", dc_text)
        self.assertIn("noexec,nosuid,nodev", dc_text)
        self.assertIn("internal: true", dc_text)

    def test_firmware_tls_order_csv_guard_and_zero_inline_styles(self) -> None:
        ino_text = (PROJECT_ROOT / "Firmware" / "IoT_health_station.ino").read_text(encoding="utf-8")
        self.assertLess(ino_text.index('#include "config.h"'), ino_text.index("#if USE_TLS"))
        self.assertIn("esp_task_wdt_reset()", ino_text)
        self.assertIn("configTime(", ino_text)
        self.assertIn("ENABLE_SERIAL_CTRL", ino_text)
        self.assertIn("USE_MTLS", ino_text)

        cfg_text = (PROJECT_ROOT / "Firmware" / "config.example.h").read_text(encoding="utf-8")
        self.assertIn("#define ENABLE_SERIAL_CTRL 0", cfg_text)
        self.assertIn("#define USE_MTLS 0", cfg_text)
        self.assertTrue((PROJECT_ROOT / "mosquitto" / "mosquitto.mtls.conf").is_file())

        js_text = (PROJECT_ROOT / "backend" / "static" / "app.js").read_text(encoding="utf-8")
        self.assertIn("/^[=+\\-@\\t\\r]/", js_text)
        self.assertIsNone(re.search(r'style\s*=\s*["\']', js_text))

        html_text = (PROJECT_ROOT / "backend" / "static" / "index.html").read_text(encoding="utf-8")
        self.assertIsNone(re.search(r'style\s*=\s*["\']', html_text))


if __name__ == "__main__":
    unittest.main()
