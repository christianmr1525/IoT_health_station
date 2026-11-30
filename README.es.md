# Estación de Monitoreo de Salud y Ambiente IoT

[English](README.md) · **Español**

[![CI & Security Checks](https://github.com/christianmr1525/IoT_health_station/actions/workflows/ci.yml/badge.svg)](https://github.com/christianmr1525/IoT_health_station/actions/workflows/ci.yml)
![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776ab?logo=python&logoColor=white)
![License: MIT](https://img.shields.io/badge/license-MIT-22c55e)

Monitor biomédico (BPM, SpO2) y de calidad del aire (CO/VOC, temperatura, humedad) basado en ESP32, broker MQTT (Mosquitto), backend en Python/SQLite y dashboard web en tiempo real. Incluye una pantalla LCD local de 16×2 para operar sin internet y un simulador de 3 estaciones para probar todo en tu PC sin hardware físico.

> [!NOTE]
> Prototipo de monitoreo preventivo y ambiental únicamente. No es un dispositivo médico certificado ni debe usarse para diagnóstico clínico o emergencias.

![Dashboard v2.0](Photos/dashboard_v2.png)

<details>
<summary>Fotos del hardware y carcasa 3D</summary>

| Ensamble CAD 3D (SolidWorks) | Prototipo armado |
| :---: | :---: |
| ![Modelo 3D](Photos/3D_model.jpg) | ![Resultado físico](Photos/Health_Station_result.jpg) |

</details>

---

## Inicio rápido

```bash
git clone https://github.com/christianmr1525/IoT_health_station.git
cd IoT_health_station
```

### Demo local (Python 3.11+, sin hardware ni Docker)

```bash
python -m pip install --require-hashes -r requirements.lock
python -m backend.app --demo --open-browser
```

En Windows, usa `py -3 -m ...` si `python` no está en el PATH. El comando inicia 3 estaciones simuladas (incluyendo episodios de hipoxia, picos de CO y desconexiones LWT), guarda los datos en SQLite y abre `http://127.0.0.1:8095`. Se detiene con `Ctrl+C`.

**Verificar que arrancó bien:** abre `http://127.0.0.1:8095/health` (o ejecuta `curl http://127.0.0.1:8095/health`) y confirma `"status":"ok"`.

### Docker Compose (Mosquitto + backend + simulador)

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

Luego abre `http://127.0.0.1:8095` (no necesitas editar `.env` para correrlo en local). Para apagar los contenedores:

```bash
docker compose --profile sim down
```

---

## Armado con hardware real (ESP32)

### Materiales y librerías de Arduino

- **Placa:** ESP32 DevKit V4
- **Sensores y pantalla:** `MAX30102` (SpO2 / BPM), `DHT11` (temp / humedad), `MQ-135` (gas / calidad del aire), `LCD 16×2` (paralelo 4-bit)
- **Librerías:** `MQTT` (Joël Gähwiler), `MQUnifiedsensor`, `DHT sensor library` (Adafruit), `MAX3010x`, `LiquidCrystal` (incluida)

### Pines GPIO por defecto (configurables en `Firmware/config.h`)

| Componente | Pines en ESP32 |
| :--- | :--- |
| **MAX30102 (I2C)** | `SDA=21`, `SCL=22` |
| **DHT11 (Datos)** | `GPIO 23` |
| **MQ-135 (Analógico)** | `GPIO 32` |
| **LCD 16×2 (4-bit)** | `RS=4`, `EN=5`, `D4=25`, `D5=27`, `D6=14`, `D7=13` |

### Configurar y cargar

1. Copia [`Firmware/config.example.h`](Firmware/config.example.h) como `Firmware/config.h` y coloca tu red WiFi, `DEVICE_ID` y `MQTT_BROKER_HOST` (la IP local de tu PC).
2. Carga [`Firmware/IoT_health_station.ino`](Firmware/IoT_health_station.ino) al ESP32 desde Arduino IDE.
3. Levanta Mosquitto y el backend:
   ```bash
   docker compose up -d mosquitto
   python -m backend.app
   ```

Por defecto, `docker-compose.yml` expone Mosquitto solo en `127.0.0.1:1883`. Para recibir datos de un ESP32 físico por WiFi, cambia el mapeo a `1883:1883` (o `8883:8883` usando [`mosquitto/mosquitto.prod.conf`](mosquitto/mosquitto.prod.conf) y `USE_TLS 1`) y permite ese puerto en el firewall de tu red privada.

---

## Arquitectura

```mermaid
flowchart TB
  ESP["ESP32 DevKit V4 / Simulador\nMAX30102 · DHT11 · MQ-135\nLCD Local + Buffer RAM 32 tramas"]
  MQ["Mosquitto MQTT (:1883 / :8883)\nhealth/devices/{id}/telemetry y status (LWT)"]
  VAL["Validador de Esquema y Seguridad\nLímites · NaN · Anti-Spoof · DLQ"]
  CLIN["Evaluador Clínico de Alertas\nSpO2 / BPM / CO / Temp + Cooldown"]
  DB["Base SQLite WAL\ndevices · telemetry · alerts · dlq · audit_log"]
  WEB["Servidor HTTP + SSE (127.0.0.1:8095)\nCSP · CSRF · Idempotency-Key · /health · /metrics"]

  ESP -->|JSON QoS 1| MQ --> VAL --> CLIN --> DB
  CLIN -->|Push SSE| WEB
  DB -->|Historial y Snapshot| WEB
```

El ESP32 (o el simulador) publica lecturas JSON por MQTT QoS 1. El backend valida el esquema y rangos físicos, aparta tramas corruptas en `dlq`, evalúa umbrales con cooldown anti-spam, guarda en SQLite WAL y empuja cambios en vivo al navegador mediante Server-Sent Events (`/api/stream`).

---

## Qué cambió en v2

| Capa | v1.0 | v2.0 |
| :--- | :--- | :--- |
| **Firmware (`Firmware/`)** | `vTaskDelay(100)` rompía filtros de 400 Hz del MAX30102 (~10 Hz reales); race condition en sockets FreeRTOS; bloqueos `while(1)` al iniciar; LCD dependía de la nube | Muestreo sincronizado a 100 Hz + promedio móvil + `SQI`; cola `xQueue` + spinlock (un solo dueño del socket); LCD offline-first; buffer RAM de 32 tramas; backoff exponencial; `config.example.h` + fix `USE_TLS` |
| **Backend (`backend/`)** | Abría/cerraba 2 conexiones MySQL por mensaje; roto con `paho-mqtt >= 2.0`; sin validación, sin DLQ ni pruebas | `paho-mqtt` v2 (`manual_ack` omitido si falla storage); validación estricta JSON/límites/`NaN`/prototype pollution; `dlq` y `audit_log` acotados; SQLite WAL + poda automática; `CircuitBreaker` e `IdempotencyStore` |
| **Dashboard (`backend/static/`)** | SpO2 `>= 90%` en verde; recarga completa cada 5 s; textos mezclados; sin historial ni estado offline | Umbrales estándar (`SpO2 < 90%` crítico); SSE en vivo; tema oscuro/claro; medidores de rango; cursor interactivo; **Export CSV**; confirmación de alertas en 1 clic |
| **Seguridad y CI** | Credenciales en código, sin defensas web ni CI | Bind por defecto en `127.0.0.1`; allowlist de `Host`; CSP + CSRF + `CORP`/`COOP` + `Permissions-Policy`; timeouts anti-Slowloris; cuota SSE por IP; `HEALTH_API_KEYS` opcional; CI por SHA (`ruff`, `Bandit`, `pip-audit`, `Trivy`, compilación ESP32 TLS y no-TLS) y Dependabot |

---

## Solución de problemas y limitaciones

- **El ESP32 conecta al WiFi pero no aparece en el dashboard:** revisa que `docker-compose.yml` use `1883:1883` (no `127.0.0.1:1883`) y que el firewall de tu PC permita el puerto `1883` en red privada.
- **El MQ-135 se queda en "Warming up...":** `MQ135_WARMUP_MS` retiene lecturas los primeros 60 s tras encender. Un sensor nuevo requiere además 24–48 h de estabilización inicial.
- **Límites del hardware económico (si buscas mayor precisión fuera del prototipo escolar):**
  - `DHT11` (±2 °C) -> cambiar por **SHT41** o **BME688**.
  - `MQ-135` (gas general, no es detector certificado de CO) -> cambiar por **SCD41** (CO2) + **SEN55** (PM2.5/VOCs) o celda electroquímica de CO.
  - `MAX30102` -> encerrar en una pinza opaca para bloquear luz ambiental.

---

## Pruebas y seguridad

Corre las pruebas y el linter en local:

```bash
python -m unittest discover -s tests -v
# O con Makefile: make test / make lint / make demo
```

Las 29 pruebas pasan en local. En GitHub Actions corren `ruff`, `compileall`, `unittest`, `Bandit`, `pip-audit`, `Trivy` (configuración, secretos y SBOM CycloneDX) y compilación del firmware ESP32 con `USE_TLS=0` y `USE_TLS=1` + `USE_MTLS=1`.

**Antes de exponerlo fuera de `localhost` (LAN / nube):**
1. Coloca el dashboard detrás de HTTPS y configura `HEALTH_API_KEYS` + `TRUSTED_PROXY_CIDRS` (ver [`.env.example`](.env.example)); fallos repetidos de auth disparan bloqueo exponencial por IP (`AuthFailureGuard`).
2. Cambia Mosquitto a [`mosquitto/mosquitto.prod.conf`](mosquitto/mosquitto.prod.conf) (o [`mosquitto/mosquitto.mtls.conf`](mosquitto/mosquitto.mtls.conf) para certificados cliente mTLS) y activa `MQTT_REQUIRE_TLS=true` + `MQTT_PASSWORD_FILE`.
3. Activa `USE_TLS 1` (y `USE_MTLS 1` si usas certificado cliente) y `MQTT_BROKER_PORT 8883` en `Firmware/config.h`; `ENABLE_SERIAL_CTRL 0` mantiene desactivada la pausa por USB Serial.

---

## Referencia técnica

<details>
<summary>Estructura del proyecto</summary>

```text
IoT_health_station/
├── .github/
│   ├── workflows/ci.yml       # Ruff, Bandit, pip-audit, Trivy (config/secretos/SBOM), ESP32 TLS/no-TLS CI
│   └── dependabot.yml         # Actualizaciones semanales para Actions, pip y Docker
├── Firmware/                  # Firmware ESP32 DevKit V4 (IoT_health_station.ino, filters.h, config.example.h)
├── backend/                   # Pipeline Python 3.11+, SQLite WAL, simulador, servidor HTTP/SSE
│   └── static/                # Interfaz web sin CDNs externos (index.html, styles.css, app.js)
├── Hardware/                  # Modelos CAD 3D (SolidWorks) y archivos STL
├── Photos/                    # Captura del dashboard y fotos del prototipo
├── mosquitto/                 # Configs dev y prod TLS de Mosquitto (mosquitto.conf, mosquitto.prod.conf, acl)
├── tests/                     # Pruebas unitarias, clínicas, de resiliencia y seguridad (26 pruebas)
├── .env.example               # Plantilla de variables de entorno
├── Dockerfile                 # Contenedor sin root (UID 10001) fijado por digest SHA-256
├── docker-compose.yml         # Mosquitto + backend + perfil simulador en sandbox
├── Makefile                   # Atajos: install, demo, run, test, lint, up, down, clean
├── pyproject.toml             # Configuración de Ruff
├── README.md / README.es.md   # Documentación en inglés y español
├── requirements.lock          # Lockfile Python verificado por hash SHA-256
└── requirements.txt           # Dependencia de ejecución (paho-mqtt)
```

</details>

<details>
<summary>Tópicos MQTT y formato JSON</summary>

- **Telemetría:** `health/devices/<device_id>/telemetry` (QoS 1)
- **Estado / LWT:** `health/devices/<device_id>/status` (QoS 1, retained: `{"device_id":"...","status":"online"|"offline"}`)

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

El `device_id` del tópico MQTT debe coincidir con `payload.device_id`. Cualquier trama malformada o fuera de rango se aísla en `dlq`.

</details>

<details>
<summary>Endpoints HTTP</summary>

| Endpoint | Método | Uso |
| :--- | :--- | :--- |
| `/` | `GET` | Dashboard web |
| `/api/session` | `GET` | Metadatos de sesión, `csrf_token` y aviso preventivo |
| `/api/snapshot` | `GET` | Estaciones, últimas métricas, estado (`online`/`stale`/`offline`) y alertas activas |
| `/api/devices/{id}/history?minutes=60` | `GET` | Historial (`1..1440` minutos) |
| `/api/alerts?include_acked=false` | `GET` | Alertas activas o históricas |
| `/api/alerts/{id}/ack` | `POST` | Confirmar alerta (requiere `X-CSRF-Token`, `Content-Type: application/json`; soporta `Idempotency-Key`) |
| `/api/audit` | `GET` | Eventos recientes de seguridad y confirmaciones (`audit_log`) |
| `/api/stream` | `GET` | Server-Sent Events (`snapshot`, `telemetry`, `alert`, `alert_ack`, `status`) |
| `/health` | `GET` | Estado del servicio, MQTT y `CircuitBreaker` |
| `/metrics` | `GET` | Métricas Prometheus `0.0.4` |

</details>

<details>
<summary>Umbrales de alerta</summary>

| Métrica | Normal | Aviso | Crítico |
| :--- | :--- | :--- | :--- |
| **SpO2** | `>= 95.0%` | `90.0 – 94.9%` | `< 90.0%` |
| **Ritmo Cardíaco** | `50 – 100 bpm` | `40 – 49` o `101 – 120 bpm` | `< 40` o `> 120 bpm` |
| **Calidad de Aire / CO** | `<= 10 ppm` | `10.1 – 35 ppm` | `> 35 ppm` |
| **Temperatura** | `18 – 28 °C` | `10 – 17.9` o `28.1 – 34 °C` | `< 10` o `> 34 °C` |
| **Humedad** | `30 – 60% RH` | `< 30%` o `> 60%` | — |

</details>

<details>
<summary>Variables de entorno (.env)</summary>

Al copiar `.env.example` como `.env` no hace falta editar nada para correr el demo local o en Docker. Solo ajusta estas variables si cambias puertos, retención o activas seguridad de red:

| Variable | Valor por defecto | ¿Editar en local? | Cuándo cambiarla |
| :--- | :--- | :--- | :--- |
| `HEALTH_PORT` | `8095` | No | El puerto `8095` ya está ocupado |
| `HEALTH_RETENTION_DAYS` | `30` | No | Guardar más o menos días de historial en SQLite |
| `ALERT_COOLDOWN_SEC` | `60` | No | Segundos mínimos entre alertas repetidas |
| `SIM_INTERVAL_SEC` | `2.0` | No | Acelerar o frenar el simulador en Docker |
| `HEALTH_API_KEYS` | *(vacío)* | No | Si expones el dashboard fuera de `localhost` (`key_id:secret`) |
| `TRUSTED_PROXY_CIDRS` | *(vacío)* | No | Si pones Nginx/Caddy/Traefik delante |
| `MQTT_USERNAME` / `MQTT_PASSWORD_FILE` | *(vacío)* | No | Si Mosquitto usa `allow_anonymous false` |
| `MQTT_CA_CERTS` / `MQTT_REQUIRE_TLS` | *(vacío)* / `false` | No | Si activas TLS en el puerto `8883` |

</details>

---

## Licencia

[MIT](LICENSE)
