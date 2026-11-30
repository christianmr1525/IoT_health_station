# IoT Health & Environment Monitoring Station

**English** · [Español](README.es.md)

[![CI & Security Checks](https://github.com/christianmr1525/IoT_health_station/actions/workflows/ci.yml/badge.svg)](https://github.com/christianmr1525/IoT_health_station/actions/workflows/ci.yml)
![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776ab?logo=python&logoColor=white)
![License: MIT](https://img.shields.io/badge/license-MIT-22c55e)

ESP32 pulse-oximeter (BPM, SpO2) and room air monitor (CO/VOC, temperature, humidity) with a local 16×2 LCD, Mosquitto MQTT broker, Python/SQLite backend, and a live web dashboard. Includes a 3-station simulator so you can run and test everything locally without physical hardware.

> [!NOTE]
> Preventive wellness and environmental monitoring prototype only. Not a certified medical device; do not use for clinical diagnosis or emergency triage.

![Dashboard v2.0](Photos/dashboard_v2.png)

<details>
<summary>Hardware &amp; 3D enclosure photos</summary>

| 3D CAD assembly (SolidWorks) | Assembled prototype |
| :---: | :---: |
| ![3D Model](Photos/3D_model.jpg) | ![Health Station Result](Photos/Health_Station_result.jpg) |

</details>

---

## Quick start

```bash
git clone https://github.com/christianmr1525/IoT_health_station.git
cd IoT_health_station
```

### Local demo (Python 3.11+, no hardware or Docker)

```bash
python -m pip install --require-hashes -r requirements.lock
python -m backend.app --demo --open-browser
```

On Windows, use `py -3 -m ...` if `python` is not on your PATH. The command seeds a 3-station simulation (including hypoxia, CO spikes, and offline LWT events) into SQLite and opens `http://127.0.0.1:8095`. Stop with `Ctrl+C`.

**Verify it is running:** open `http://127.0.0.1:8095/health` (or run `curl http://127.0.0.1:8095/health`) and check for `"status":"ok"`.

### Docker Compose (Mosquitto + backend + simulator)

```powershell
# Windows PowerShell
Copy-Item .env.example .env
docker compose --profile sim up -d --build
```

```bash
# Linux / macOS
cp .env.example .env
docker compose --profile sim up -d --build
```

Then open `http://127.0.0.1:8095` (`.env` works out of the box with no edits needed for local runs). To stop the containers:

```bash
docker compose --profile sim down
```

---

## Hardware setup (ESP32)

### Parts & Arduino libraries

- **Board:** ESP32 DevKit V4
- **Sensors & display:** `MAX30102` (SpO2 / BPM), `DHT11` (temp / humidity), `MQ-135` (gas / air quality), `LCD 16×2` (parallel 4-bit)
- **Libraries:** `MQTT` (Joël Gähwiler), `MQUnifiedsensor`, `DHT sensor library` (Adafruit), `MAX3010x`, `LiquidCrystal` (built-in)

### Default GPIO pinout (editable in `Firmware/config.h`)

| Component | ESP32 Pin(s) |
| :--- | :--- |
| **MAX30102 (I2C)** | `SDA=21`, `SCL=22` |
| **DHT11 (Data)** | `GPIO 23` |
| **MQ-135 (Analog)** | `GPIO 32` |
| **LCD 16×2 (4-bit)** | `RS=4`, `EN=5`, `D4=25`, `D5=27`, `D6=14`, `D7=13` |

### Flash & connect

1. Copy [`Firmware/config.example.h`](Firmware/config.example.h) to `Firmware/config.h` and fill in your WiFi SSID/password, `DEVICE_ID`, and `MQTT_BROKER_HOST` (your PC's LAN IP).
2. Flash [`Firmware/IoT_health_station.ino`](Firmware/IoT_health_station.ino) using Arduino IDE.
3. Start Mosquitto and the backend:
   ```bash
   docker compose up -d mosquitto
   python -m backend.app
   ```

By default, `docker-compose.yml` binds Mosquitto to `127.0.0.1:1883`. To accept packets from a physical ESP32 over WiFi, change the port mapping to `1883:1883` (or `8883:8883` with [`mosquitto/mosquitto.prod.conf`](mosquitto/mosquitto.prod.conf) and `USE_TLS 1`) and allow that port on your private network firewall.

---

## Architecture

```mermaid
flowchart TB
  ESP["ESP32 DevKit V4 / Simulator\nMAX30102 · DHT11 · MQ-135\nLocal LCD + 32-Frame Ring Buffer"]
  MQ["Mosquitto MQTT (:1883 / :8883)\nhealth/devices/{id}/telemetry & status (LWT)"]
  VAL["Schema & Security Guard\nBounds · NaN · Anti-Spoof · DLQ"]
  CLIN["Clinical Alert Evaluator\nSpO2 / BPM / CO / Temp + Cooldown"]
  DB["SQLite WAL Storage\ndevices · telemetry · alerts · dlq · audit_log"]
  WEB["HTTP + SSE Server (127.0.0.1:8095)\nCSP · CSRF · Idempotency-Key · /health · /metrics"]

  ESP -->|JSON QoS 1| MQ --> VAL --> CLIN --> DB
  CLIN -->|SSE Push| WEB
  DB -->|History & Snapshot| WEB
```

The ESP32 (or simulator) publishes JSON telemetry over MQTT QoS 1. The backend validates schema/bounds, isolates malformed payloads in `dlq`, evaluates clinical thresholds with cooldown deduplication, stores rows in SQLite WAL, and pushes live updates to the browser via Server-Sent Events (`/api/stream`).

---

## What changed in v2

| Area | v1.0 | v2.0 |
| :--- | :--- | :--- |
| **Firmware (`Firmware/`)** | `vTaskDelay(100)` broke 400 Hz MAX30102 filters (~10 Hz real rate); FreeRTOS socket race; `while(1)` boot halts; LCD waited on cloud | Matched 100 Hz FIFO sampling + moving average + `SQI`; FreeRTOS `xQueue` + spinlock (single socket owner); offline-first LCD; 32-frame RAM ring buffer; exponential backoff; `config.example.h` + `USE_TLS` fix |
| **Backend (`backend/`)** | Opened/closed 2 MySQL connections per packet; broken on `paho-mqtt >= 2.0`; no validation, no DLQ, no tests | `paho-mqtt` v2 (`manual_ack` skipped on transient storage errors); strict JSON/bounds/`NaN`/prototype-pollution checks; bounded `dlq` & `audit_log`; SQLite WAL + retention pruning; `CircuitBreaker` & `IdempotencyStore` |
| **Dashboard (`backend/static/`)** | SpO2 `>= 90%` marked green; full page reload every 5 s; mixed languages; no history or offline badge | Standard thresholds (`SpO2 < 90%` critical); live SSE updates; dark/light themes; range gauges; interactive hover crosshair; **Export CSV**; 1-click alert ack |
| **Security & CI** | Hardcoded credentials, no browser protections, no CI | `127.0.0.1` default bind; Host allowlist; CSP + CSRF + `CORP`/`COOP` + `Permissions-Policy`; anti-Slowloris timeouts; per-IP SSE quota; opt-in `HEALTH_API_KEYS`; SHA-pinned CI (`ruff`, `Bandit`, `pip-audit`, `Trivy`, ESP32 TLS/non-TLS compile) & Dependabot |

---

## Troubleshooting & limitations

- **ESP32 connects to WiFi but dashboard stays empty:** check that `docker-compose.yml` exposes `1883:1883` (not `127.0.0.1:1883`) and that Windows/OS firewall allows port `1883` on your private network.
- **MQ-135 stays on "Warming up...":** `MQ135_WARMUP_MS` blocks readings for the first 60 s after boot. A brand-new MQ-135 also needs a 24–48 h burn-in before ppm readings stabilize.
- **Sensor hardware limits (if upgrading beyond the university prototype):**
  - `DHT11` (±2 °C) -> replace with **SHT41** or **BME688**.
  - `MQ-135` (broad VOC/gas, not a certified CO detector) -> replace with **SCD41** (CO2) + **SEN55** (PM2.5/VOCs) or an electrochemical CO sensor.
  - `MAX30102` -> enclose in an opaque finger clip to block ambient light.

---

## Testing & security

Run the test suite and linter locally:

```bash
python -m unittest discover -s tests -v
# Or via Makefile: make test / make lint / make demo
```

All 29 tests pass locally. GitHub Actions runs `ruff`, `compileall`, `unittest`, `Bandit`, `pip-audit`, `Trivy` (config, secrets, CycloneDX SBOM), and compiles the ESP32 firmware with both `USE_TLS=0` and `USE_TLS=1` + `USE_MTLS=1`.

**Before exposing beyond `localhost` (LAN / cloud):**
1. Put the dashboard behind HTTPS and set `HEALTH_API_KEYS` + `TRUSTED_PROXY_CIDRS` (see [`.env.example`](.env.example)); repeated auth failures trigger exponential IP lockouts (`AuthFailureGuard`).
2. Switch Mosquitto to [`mosquitto/mosquitto.prod.conf`](mosquitto/mosquitto.prod.conf) (or [`mosquitto/mosquitto.mtls.conf`](mosquitto/mosquitto.mtls.conf) for Mutual TLS device certificates) and set `MQTT_REQUIRE_TLS=true` + `MQTT_PASSWORD_FILE`.
3. Set `USE_TLS 1` (and `USE_MTLS 1` if using client certs) and `MQTT_BROKER_PORT 8883` in `Firmware/config.h`; `ENABLE_SERIAL_CTRL 0` keeps USB Serial pause commands disabled by default.

---

## Reference

<details>
<summary>Project layout</summary>

```text
IoT_health_station/
├── .github/
│   ├── workflows/ci.yml       # Ruff, Bandit, pip-audit, Trivy (config/secret/SBOM), ESP32 TLS/non-TLS CI
│   └── dependabot.yml         # Weekly updates for Actions, pip, and Docker
├── Firmware/                  # ESP32 DevKit V4 firmware (IoT_health_station.ino, filters.h, config.example.h)
├── backend/                   # Python 3.11+ ingestion pipeline, SQLite WAL storage, simulator, HTTP/SSE server
│   └── static/                # Zero-CDN web UI (index.html, styles.css, app.js)
├── Hardware/                  # SolidWorks 3D CAD models and STL files
├── Photos/                    # Dashboard and physical prototype photos
├── mosquitto/                 # Dev and prod TLS Mosquitto configs (mosquitto.conf, mosquitto.prod.conf, acl)
├── tests/                     # Unit, clinical-safety, resilience, and security tests (26 tests)
├── .env.example               # Environment variable template
├── Dockerfile                 # Non-root (UID 10001) container pinned by SHA-256 digest
├── docker-compose.yml         # Sandboxed Mosquitto + backend + optional sim profile
├── Makefile                   # Targets: install, demo, run, test, lint, up, down, clean
├── pyproject.toml             # Ruff configuration
├── README.md / README.es.md   # English and Spanish documentation
├── requirements.lock          # Hash-verified Python lockfile
└── requirements.txt           # Runtime dependency (paho-mqtt)
```

</details>

<details>
<summary>MQTT topics &amp; JSON payload</summary>

- **Telemetry:** `health/devices/<device_id>/telemetry` (QoS 1)
- **Status / LWT:** `health/devices/<device_id>/status` (QoS 1, retained: `{"device_id":"...","status":"online"|"offline"}`)

```json
{
  "device_id": "station-living-01",
  "seq": 42,
  "uptime_ms": 84000,
  "metrics": {
    "bpm": 74.2,
    "spo2_pct": 97.6,
    "signal_quality": 0.94,
    "temperature_c": 23.4,
    "humidity_pct": 46.5,
    "air_quality_ppm": 4.8
  },
  "sensor_status": {
    "max30102": true,
    "dht11": true,
    "mq135": true,
    "mq135_warmup": false,
    "finger_detected": true
  }
}
```

`device_id` in the MQTT topic must match `payload.device_id`. Malformed or out-of-bounds payloads are routed to `dlq`.

</details>

<details>
<summary>HTTP API endpoints</summary>

| Endpoint | Method | Purpose |
| :--- | :--- | :--- |
| `/` | `GET` | Web dashboard |
| `/api/session` | `GET` | Session metadata, `csrf_token`, disclaimer |
| `/api/snapshot` | `GET` | All stations, latest metrics, status (`online`/`stale`/`offline`), active alert counts |
| `/api/devices/{id}/history?minutes=60` | `GET` | Time-series history (`1..1440` minutes) |
| `/api/alerts?include_acked=false` | `GET` | Active or historical alerts |
| `/api/alerts/{id}/ack` | `POST` | Acknowledge alert (requires `X-CSRF-Token`, `Content-Type: application/json`; supports `Idempotency-Key`) |
| `/api/audit` | `GET` | Recent security and alert-ack events (`audit_log`) |
| `/api/stream` | `GET` | Server-Sent Events (`snapshot`, `telemetry`, `alert`, `alert_ack`, `status`) |
| `/health` | `GET` | Service status, MQTT connectivity, circuit-breaker state |
| `/metrics` | `GET` | Prometheus `0.0.4` metrics |

</details>

<details>
<summary>Alert thresholds</summary>

| Metric | Normal | Warning | Critical |
| :--- | :--- | :--- | :--- |
| **SpO2** | `>= 95.0%` | `90.0 – 94.9%` | `< 90.0%` |
| **Heart Rate** | `50 – 100 bpm` | `40 – 49` or `101 – 120 bpm` | `< 40` or `> 120 bpm` |
| **Air Quality / CO** | `<= 10 ppm` | `10.1 – 35 ppm` | `> 35 ppm` |
| **Temperature** | `18 – 28 °C` | `10 – 17.9` or `28.1 – 34 °C` | `< 10` or `> 34 °C` |
| **Humidity** | `30 – 60% RH` | `< 30%` or `> 60%` | — |

</details>

<details>
<summary>Environment variables (.env)</summary>

Copying `.env.example` to `.env` requires no edits for local or Docker demo runs. Only change these when customizing ports, retention, or enabling network security:

| Variable | Default | Edit locally? | When to change |
| :--- | :--- | :--- | :--- |
| `HEALTH_PORT` | `8095` | No | Port `8095` is already in use |
| `HEALTH_RETENTION_DAYS` | `30` | No | Keep more or fewer days of SQLite telemetry |
| `ALERT_COOLDOWN_SEC` | `60` | No | Adjust minimum seconds between duplicate alerts |
| `SIM_INTERVAL_SEC` | `2.0` | No | Speed up or slow down Docker simulator ticks |
| `HEALTH_API_KEYS` | *(empty)* | No | Exposing beyond `localhost` (`key_id:secret` pairs) |
| `TRUSTED_PROXY_CIDRS` | *(empty)* | No | Running behind Nginx/Caddy/Traefik |
| `MQTT_USERNAME` / `MQTT_PASSWORD_FILE` | *(empty)* | No | Mosquitto has `allow_anonymous false` |
| `MQTT_CA_CERTS` / `MQTT_REQUIRE_TLS` | *(empty)* / `false` | No | Using TLS on port `8883` in production |

</details>

---

## License

[MIT](LICENSE)
