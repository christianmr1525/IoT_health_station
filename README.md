# IoT Health & Environment Monitoring Station (`v2.0`)

**English** · [Español](README.es.md)

[![CI & Security Checks](https://github.com/christianmr1525/IoT_health_station/actions/workflows/ci.yml/badge.svg)](https://github.com/christianmr1525/IoT_health_station/actions/workflows/ci.yml)
![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776ab?logo=python&logoColor=white)
![License: MIT](https://img.shields.io/badge/license-MIT-22c55e)

A full-stack **biomedical and indoor air-quality monitoring station** built with an **ESP32**, **MQTT (Mosquitto)**, a security-hardened **Python + SQLite** backend, and a live **Clinical Instrument Web Dashboard**.

In plain terms, a small sensor node measures **heart rate (BPM)**, **blood oxygen (SpO2)**, **air quality / CO (ppm)**, **temperature**, and **humidity** — displays them on a local 16×2 LCD even without internet, and streams live charts and clinical alerts to your browser. You can **run the entire system in 1 minute without any physical hardware** using its built-in 3-station simulator.

> [!IMPORTANT]
> **Preventive Wellness Disclaimer:** This system is an engineering & preventive wellness prototype. It is **not** a certified medical device and must not be used for clinical diagnosis or emergency triage.

![Clinical Instrument Dashboard v2.0](Photos/dashboard_v2.png)

<details>
<summary>Physical Prototype &amp; 3D Enclosure Photos</summary>

| 3D CAD Assembly (SolidWorks) | Assembled Hardware Prototype |
| :---: | :---: |
| ![3D Model](Photos/3D_model.jpg) | ![Health Station Result](Photos/Health_Station_result.jpg) |

</details>

---

## How It Works (10-Second View)

```text
[1. Sensors / Simulator] ──▶ [2. MQTT Broker] ──▶ [3. Python Brain + SQLite] ──▶ [4. Live Web Dashboard]
   Reads vitals & air         Delivers messages      Validates, stores &          Real-time charts, gauges
   (every ~2 seconds)         safely (QoS 1)         detects unsafe readings      & 1-click alert ack
```

<details>
<summary>Detailed System Architecture Diagram</summary>

```mermaid
flowchart TB
  ESP["ESP32 DevKit V4 / Simulator\nMAX30102 · DHT11 · MQ-135\nOffline LCD + 32-Frame Ring Buffer"]
  MQ["Mosquitto MQTT (:1883 / :8883)\nhealth/devices/{id}/telemetry & status (LWT)"]
  VAL["Schema & Security Guard\nBounds · NaN · Anti-Spoof · DLQ"]
  CLIN["Clinical Alert Evaluator\nSpO2 / BPM / CO / Temp + Cooldown"]
  DB["SQLite WAL Storage\ndevices · telemetry · alerts · dlq · audit_log"]
  WEB["Hardened HTTP + SSE Server (127.0.0.1:8095)\nCSP · CSRF · Idempotency-Key · /health · /metrics"]

  ESP -->|JSON QoS 1| MQ --> VAL --> CLIN --> DB
  CLIN -->|SSE Live Push| WEB
  DB -->|History & Snapshot| WEB
```

</details>

---

## Try It in 1 Minute (No Hardware Needed)

### Option A — 1-Command Local Demo (Python 3.11+)
Starts an in-process 3-station simulator (including simulated hypoxia, CO elevation, and offline LWT events), SQLite WAL storage, and the live SSE dashboard at `http://127.0.0.1:8095`:

```bash
python -m pip install --require-hashes -r requirements.lock
python -m backend.app --demo --open-browser
```
*(On Windows, if `python` is not on your PATH, use `py -3 -m ...`.)*

### Option B — Full Docker Stack (Mosquitto + Backend + Simulator)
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
Open `http://127.0.0.1:8095` in your browser.

---

## Replicate with Real Hardware (ESP32)

### 1. Components & Arduino Libraries
- **Board:** ESP32 DevKit V4
- **Sensors & Display:** `MAX30102` (pulse oximeter), `DHT11` (temp/humidity), `MQ-135` (gas/air quality), `LCD 16×2` (parallel 4-bit)
- **Arduino Libraries:** `MQTT` (Joël Gähwiler), `MQUnifiedsensor`, `DHT sensor library` (Adafruit), `MAX3010x`, `LiquidCrystal` (built-in)

### 2. Default GPIO Pinout (configurable in `Firmware/config.h`)

| Component | ESP32 Pin(s) |
| :--- | :--- |
| **MAX30102 (I2C)** | Default ESP32 I2C (`SDA=21`, `SCL=22`) |
| **DHT11 (Data)** | `GPIO 23` |
| **MQ-135 (Analog)** | `GPIO 32` |
| **LCD 16×2 (4-bit)** | `RS=4`, `EN=5`, `D4=25`, `D5=27`, `D6=14`, `D7=13` |

### 3. Configure, Flash & Connect
1. Copy [`Firmware/config.example.h`](Firmware/config.example.h) to `Firmware/config.h` and set your WiFi credentials, `DEVICE_ID`, and `MQTT_BROKER_HOST` (your PC's local IP).
2. Flash [`Firmware/IoT_health_station.ino`](Firmware/IoT_health_station.ino) to your ESP32 via Arduino IDE.
3. Start Mosquitto and the Python backend:
   ```bash
   docker compose up -d mosquitto
   python -m backend.app
   ```
   > [!NOTE]
   > By default, `docker-compose.yml` binds Mosquitto to `127.0.0.1:1883` (local-only). To accept packets from a physical ESP32 on your home/lab WiFi, bind `1883:1883` (or `8883:8883` with [`mosquitto/mosquitto.prod.conf`](mosquitto/mosquitto.prod.conf) + `USE_TLS 1`) and allow that port on your private network firewall.

---

## Evolution: From University Prototype (`v1.0`) to Production-Grade (`v2.0`)

| Layer | What Was Broken in `v1.0` | How `v2.0` Fixes It |
| :--- | :--- | :--- |
| **Edge Firmware (`Firmware/`)** | `vTaskDelay(100)` broke MAX30102 400 Hz filters (~10 Hz real rate); FreeRTOS socket race condition; `while(1)` boot halts; LCD depended on cloud round-trip; hardcoded credentials | Matched 100 Hz FIFO sampling + moving average + `SQI`; FreeRTOS `xQueue` + spinlock (single socket owner); offline-first 16×2 LCD; 32-frame RAM ring buffer; exponential backoff; `config.example.h` + `USE_TLS` support |
| **Backend (`backend/`)** | Opened/closed 2 MySQL connections per message; broken on `paho-mqtt >= 2.0`; no `device_id`, no validation, no DLQ, no tests | `paho-mqtt` v2 (`manual_ack` only on persisted/DLQ'd frames); strict schema/bounds/`NaN`/prototype-pollution guards; bounded `dlq` & `audit_log`; SQLite WAL + automatic retention pruning; `CircuitBreaker` & `IdempotencyStore` |
| **Clinical UI (`backend/static/`)** | SpO2 `>= 90%` marked green; full page reload every 5 s; mixed languages; no history or offline indicator | Evidence-aligned clinical thresholds (`SpO2 < 90%` critical); live SSE updates; asymmetrical instrument layout (Dark & Light); range gauges; hover crosshair; **Export CSV** (formula-injection safe); 1-click alert ack |
| **Security & CI/CD** | Plaintext credentials, no browser protections, no automated tests | Localhost `127.0.0.1` default bind; Host allowlist; CSP + CSRF + `CORP`/`COOP` + `Permissions-Policy`; anti-Slowloris timeouts; per-IP SSE quota; opt-in `HEALTH_API_KEYS`; SHA-pinned CI (`ruff`, `Bandit`, `pip-audit`, `Trivy`, ESP32 TLS/non-TLS compile) & Dependabot |

---

## Security, Testing & Honest Hardware Limits

- **Run the test suite locally:**
  ```bash
  python -m unittest discover -s tests -v
  # Or via Makefile: make test / make lint / make demo
  ```
  *(26/26 unit, clinical-safety, resilience & security tests passing; CI runs `ruff`, `compileall`, `unittest`, `Bandit` SAST, `pip-audit`, `Trivy` config/secret/CycloneDX SBOM scans, and dual `USE_TLS=0` / `USE_TLS=1` ESP32 firmware builds, with weekly Dependabot updates.)*
- **Before Exposing Beyond `localhost` (LAN / Cloud Checklist):**
  1. Place the dashboard behind HTTPS and configure `HEALTH_API_KEYS` (zero-downtime key rotation) + `TRUSTED_PROXY_CIDRS` (see [`.env.example`](.env.example)).
  2. Switch Mosquitto to [`mosquitto/mosquitto.prod.conf`](mosquitto/mosquitto.prod.conf) (`allow_anonymous false`, `password_file`, [`mosquitto/acl`](mosquitto/acl), TLS `:8883`) and set `MQTT_REQUIRE_TLS=true` + `MQTT_PASSWORD_FILE`.
  3. Set `USE_TLS 1` and `MQTT_BROKER_PORT 8883` in `Firmware/config.h` with your broker CA certificate.
- **Honest Hardware Limitations (Beyond Software):**
  While the software pipeline is production-hardened, the low-cost university sensors have physical limits: `DHT11` (±2 °C) should be upgraded to **SHT41** or **BME688**; `MQ-135` is a general VOC/gas sensor (not a certified CO detector) and should be replaced with **SCD41** (CO₂) + **SEN55** (PM2.5/VOCs) or an electrochemical CO cell; and **MAX30102** requires an opaque finger clip to block ambient light.

---

## Technical Reference

<details>
<summary>Project Structure</summary>

```text
IoT_health_station/
├── .github/
│   ├── workflows/ci.yml       # Ruff, Bandit, pip-audit, Trivy (config/secret/SBOM) & ESP32 TLS/non-TLS CI
│   └── dependabot.yml         # Automated weekly updates for Actions, pip, and Docker
├── Firmware/                  # ESP32 DevKit V4 firmware (IoT_health_station.ino, filters.h, config.example.h)
├── backend/                   # Python 3.11+ ingestion pipeline, SQLite WAL storage, simulator & HTTP/SSE server
│   └── static/                # Zero-CDN clinical instrument web UI (index.html, styles.css, app.js)
├── Hardware/                  # SolidWorks 3D CAD models & STL enclosure files
├── Photos/                    # Dashboard & physical prototype photos
├── mosquitto/                 # Mosquitto dev & TLS prod configs (mosquitto.conf, mosquitto.prod.conf, acl)
├── tests/                     # Unit, clinical-safety, resilience & security tests (26 tests)
├── .env.example               # Environment variables template (retention, API key ring, proxy CIDRs, TLS)
├── Dockerfile                 # Non-root (UID 10001) container image pinned by SHA-256 digest
├── docker-compose.yml         # Sandboxed Mosquitto + backend + optional simulator profile
├── Makefile                   # Common dev targets (install, demo, run, test, lint, up, down)
├── pyproject.toml             # Ruff linter configuration
├── README.md / README.es.md   # English & Spanish documentation
├── requirements.lock          # Hash-verified Python dependency lockfile
└── requirements.txt           # Runtime Python dependency (paho-mqtt)
```

</details>

<details>
<summary>MQTT Topics &amp; JSON Payload Contract</summary>

- **Telemetry Topic:** `health/devices/<device_id>/telemetry` (QoS 1)
- **Status / LWT Topic:** `health/devices/<device_id>/status` (QoS 1, retained: `{"device_id":"...","status":"online"|"offline"}`)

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
*(The `device_id` in the MQTT topic must match `payload.device_id`; malformed or out-of-bounds payloads are isolated in the `dlq` table.)*

</details>

<details>
<summary>HTTP API &amp; Observability Endpoints</summary>

| Endpoint | Method | Purpose |
| :--- | :--- | :--- |
| `/` | `GET` | Clinical Instrument Dashboard |
| `/api/session` | `GET` | Session metadata, `csrf_token`, and wellness disclaimer |
| `/api/snapshot` | `GET` | All stations, latest metrics, `online/stale/offline` status, active alert counts |
| `/api/devices/{id}/history?minutes=60` | `GET` | Time-series history (`1..1440` minutes) |
| `/api/alerts?include_acked=false` | `GET` | Active or historical clinical/environmental alerts |
| `/api/alerts/{id}/ack` | `POST` | Acknowledge alert (requires `X-CSRF-Token`, `Content-Type: application/json`; supports `Idempotency-Key`) |
| `/api/audit` | `GET` | Recent security & alert-acknowledgement audit events (`audit_log`) |
| `/api/stream` | `GET` | Server-Sent Events (`snapshot`, `telemetry`, `alert`, `alert_ack`, `status`) |
| `/health` | `GET` | Health status, MQTT connectivity, circuit-breaker state |
| `/metrics` | `GET` | Prometheus `0.0.4` metrics exposition |

</details>

<details>
<summary>Clinical &amp; Environmental Thresholds</summary>

| Metric | Normal | Warning | Critical |
| :--- | :--- | :--- | :--- |
| **SpO2** | `>= 95.0%` | `90.0 – 94.9%` | `< 90.0%` |
| **Heart Rate** | `50 – 100 bpm` | `40 – 49` or `101 – 120 bpm` | `< 40` or `> 120 bpm` |
| **Air Quality / CO** | `<= 10 ppm` | `10.1 – 35 ppm` | `> 35 ppm` |
| **Temperature** | `18 – 28 °C` | `10 – 17.9` or `28.1 – 34 °C` | `< 10` or `> 34 °C` |
| **Humidity** | `30 – 60% RH` | `< 30%` or `> 60%` | — |

</details>

---

## License

[MIT](LICENSE)
