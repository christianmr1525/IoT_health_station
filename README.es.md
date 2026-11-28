# Estación de Monitoreo de Salud y Ambiente IoT (`v2.0`)

[English](README.md) · **Español**

[![CI & Security Checks](https://github.com/christianmr1525/IoT_health_station/actions/workflows/ci.yml/badge.svg)](https://github.com/christianmr1525/IoT_health_station/actions/workflows/ci.yml)
![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776ab?logo=python&logoColor=white)
![License: MIT](https://img.shields.io/badge/license-MIT-22c55e)

Sistema completo de **monitoreo biomédico y de calidad del aire interior** construido con un nodo **ESP32**, mensajería **MQTT (Mosquitto)**, un backend endurecido en **Python + SQLite** y un **Dashboard Web clínico en vivo**.

En pocas palabras: una cajita con sensores mide **ritmo cardíaco (BPM)**, **oxígeno en la sangre (SpO2)**, **calidad del aire / CO (ppm)**, **temperatura** y **humedad** — muestra todo en una pantalla LCD local aunque no haya internet, y envía gráficas y alertas en tiempo real a tu navegador. Puedes **probar el sistema entero en 1 minuto sin tener hardware físico** usando su simulador de 3 estaciones incluido.

> [!IMPORTANT]
> **Aviso de Bienestar Preventivo:** Este sistema es un prototipo de ingeniería y bienestar preventivo. **No** es un dispositivo médico certificado y no debe usarse para diagnóstico clínico ni triaje de emergencias.

![Dashboard Clínico v2.0](Photos/dashboard_v2.png)

<details>
<summary>Fotos del Prototipo Físico y Carcasa 3D</summary>

| Ensamble CAD 3D (SolidWorks) | Prototipo Físico Armado |
| :---: | :---: |
| ![Modelo 3D](Photos/3D_model.jpg) | ![Prototipo Armado](Photos/Health_Station_result.jpg) |

</details>

---

## Cómo funciona (en 10 segundos)

```text
[1. Sensores / Simulador] ──▶ [2. Broker MQTT] ──▶ [3. Cerebro Python + SQLite] ──▶ [4. Dashboard Web en vivo]
   Lee signos y aire           Entrega mensajes       Valida, guarda y detecta        Gráficas en tiempo real,
   (cada ~2 segundos)          de forma segura        lecturas fuera de rango         medidores y confirmación
```

<details>
<summary>Diagrama Detallado de Arquitectura</summary>

```mermaid
flowchart TB
  ESP["ESP32 DevKit V4 / Simulador\nMAX30102 · DHT11 · MQ-135\nLCD Offline + Buffer RAM 32 tramas"]
  MQ["Mosquitto MQTT (:1883 / :8883)\nhealth/devices/{id}/telemetry y status (LWT)"]
  VAL["Validador de Esquema y Seguridad\nLímites físicos · NaN · Anti-Spoof · DLQ"]
  CLIN["Evaluador Clínico de Alertas\nSpO2 / BPM / CO / Temp + Cooldown"]
  DB["Base SQLite WAL\ndevices · telemetry · alerts · dlq · audit_log"]
  WEB["Servidor HTTP + SSE Endurecido (127.0.0.1:8095)\nCSP · CSRF · Idempotency-Key · /health · /metrics"]

  ESP -->|JSON QoS 1| MQ --> VAL --> CLIN --> DB
  CLIN -->|Push SSE en vivo| WEB
  DB -->|Historial y Snapshot| WEB
```

</details>

---

## Pruébalo en 1 minuto (sin hardware)

### Opción A — Demo local en 1 comando (Python 3.11+)
Levanta un simulador de 3 estaciones (con episodios simulados de hipoxia, subida de CO y desconexión LWT), almacenamiento SQLite WAL y el dashboard en vivo en `http://127.0.0.1:8095`:

```bash
python -m pip install --require-hashes -r requirements.lock
python -m backend.app --demo --open-browser
```
*(En Windows, si `python` no está en el PATH, usa `py -3 -m ...`.)*

### Opción B — Stack completo con Docker (Mosquitto + Backend + Simulador)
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
Abre `http://127.0.0.1:8095` en tu navegador.

---

## Cómo replicarlo con hardware real (ESP32)

### 1. Materiales y librerías de Arduino
- **Placa:** ESP32 DevKit V4
- **Sensores y pantalla:** `MAX30102` (oxímetro), `DHT11` (temp/humedad), `MQ-135` (gas/calidad de aire), `LCD 16×2` (paralelo 4-bit)
- **Librerías en Arduino IDE:** `MQTT` (Joël Gähwiler), `MQUnifiedsensor`, `DHT sensor library` (Adafruit), `MAX3010x`, `LiquidCrystal` (incluida)

### 2. Conexión de pines GPIO (configurable en `Firmware/config.h`)

| Componente | Pines en el ESP32 |
| :--- | :--- |
| **MAX30102 (I2C)** | I2C por defecto del ESP32 (`SDA=21`, `SCL=22`) |
| **DHT11 (Datos)** | `GPIO 23` |
| **MQ-135 (Analógico)** | `GPIO 32` |
| **LCD 16×2 (4-bit)** | `RS=4`, `EN=5`, `D4=25`, `D5=27`, `D6=14`, `D7=13` |

### 3. Configurar, cargar y conectar
1. Copia [`Firmware/config.example.h`](Firmware/config.example.h) a `Firmware/config.h` y coloca tu red WiFi, `DEVICE_ID` y `MQTT_BROKER_HOST` (la IP local de tu PC).
2. Carga [`Firmware/IoT_health_station.ino`](Firmware/IoT_health_station.ino) al ESP32 desde Arduino IDE.
3. Enciende Mosquitto y el backend de Python:
   ```bash
   docker compose up -d mosquitto
   python -m backend.app
   ```
   > [!NOTE]
   > Por seguridad, `docker-compose.yml` escucha únicamente en `127.0.0.1:1883` (solo tu PC). Para recibir datos de un ESP32 físico en tu WiFi, cambia el puerto a `1883:1883` (o `8883:8883` usando [`mosquitto/mosquitto.prod.conf`](mosquitto/mosquitto.prod.conf) + `USE_TLS 1`) y permite ese puerto en el Firewall en perfil de red privada.

---

## Evolución: de prototipo universitario (`v1.0`) a nivel producción (`v2.0`)

| Capa | Cómo estaba en `v1.0` | Cómo quedó en `v2.0` |
| :--- | :--- | :--- |
| **Firmware (`Firmware/`)** | `vTaskDelay(100)` rompía los filtros de 400 Hz del MAX30102 (~10 Hz reales); condición de carrera en sockets FreeRTOS; bloqueos `while(1)` si faltaba un sensor; el LCD dependía de internet | Muestreo sincronizado a 100 Hz + promedio móvil + `SQI`; cola `xQueue` + spinlock (un solo dueño del socket); LCD 100% *offline-first*; buffer RAM de 32 tramas; reconexión exponencial; `config.example.h` + soporte `USE_TLS` |
| **Backend (`backend/`)** | Abría y cerraba 2 conexiones MySQL por mensaje; roto con `paho-mqtt >= 2.0`; sin `device_id`, sin validación, sin DLQ ni pruebas | `paho-mqtt` v2 (`manual_ack` solo tras guardar o aislar en DLQ); validación estricta de esquema, límites físicos, `NaN` y *prototype pollution*; `dlq` y `audit_log` acotados; SQLite WAL con poda automática; `CircuitBreaker` e `IdempotencyStore` |
| **Dashboard Web (`backend/static/`)** | SpO2 `>= 90%` marcado en verde; recargaba toda la página cada 5 s; textos mezclados; sin historial ni estado offline | Umbrales clínicos reales (`SpO2 < 90%` crítico); actualización en vivo por SSE; diseño instrumental asimétrico (Oscuro y Claro); medidores de rango; cursor interactivo; **Export CSV** seguro; confirmación de alertas en 1 clic |
| **Seguridad y CI/CD** | Credenciales en código, sin defensas web ni pruebas automáticas | Enlace solo en `127.0.0.1`; allowlist de `Host`; CSP + CSRF + `CORP`/`COOP` + `Permissions-Policy`; timeouts anti-Slowloris; cuota SSE por IP; `HEALTH_API_KEYS` opcional; CI pinneado por SHA (`ruff`, `Bandit`, `pip-audit`, `Trivy`, compilación ESP32 TLS y no-TLS) y Dependabot |

---

## Seguridad, pruebas automáticas y límites reales del hardware

- **Correr las pruebas en tu PC:**
  ```bash
  python -m unittest discover -s tests -v
  # O usando Makefile: make test / make lint / make demo
  ```
  *(26/26 pruebas unitarias, de seguridad clínica, resiliencia y ciberseguridad pasando; GitHub Actions corre `ruff`, `compileall`, `unittest`, `Bandit` SAST, `pip-audit`, escaneos `Trivy` de config/secretos/SBOM CycloneDX y compilación dual `USE_TLS=0` / `USE_TLS=1` para ESP32, más actualizaciones semanales con Dependabot.)*
- **Antes de exponerlo fuera de `localhost` (LAN / Nube):**
  1. Pon el dashboard detrás de HTTPS y activa `HEALTH_API_KEYS` (rotación sin caídas) + `TRUSTED_PROXY_CIDRS` (ver [`.env.example`](.env.example)).
  2. Usa [`mosquitto/mosquitto.prod.conf`](mosquitto/mosquitto.prod.conf) (`allow_anonymous false`, `password_file`, [`mosquitto/acl`](mosquitto/acl), TLS `:8883`) y activa `MQTT_REQUIRE_TLS=true` + `MQTT_PASSWORD_FILE`.
  3. Activa `USE_TLS 1` y `MQTT_BROKER_PORT 8883` en `Firmware/config.h` con el certificado CA de tu broker.
- **Límites honestos del hardware (más allá del software):**
  Aunque la parte de software ya está endurecida para producción, los sensores escolares económicos tienen límites físicos: el `DHT11` (±2 °C) conviene cambiarlo por **SHT41** o **BME688**; el `MQ-135` mide gases generales (no es un detector certificado de monóxido de carbono) y conviene reemplazarlo por **SCD41** (CO₂) + **SEN55** (PM2.5/VOCs) o un sensor electroquímico de CO; y el **MAX30102** necesita una pinza opaca para bloquear la luz ambiental.

---

## Referencia Técnica

<details>
<summary>Estructura del Proyecto</summary>

```text
IoT_health_station/
├── .github/
│   ├── workflows/ci.yml       # CI: Ruff, Bandit, pip-audit, Trivy (config/secretos/SBOM) y compilación ESP32 TLS/no-TLS
│   └── dependabot.yml         # Actualizaciones semanales automáticas para Actions, pip y Docker
├── Firmware/                  # Firmware ESP32 DevKit V4 (IoT_health_station.ino, filters.h, config.example.h)
├── backend/                   # Pipeline Python 3.11+, SQLite WAL, simulador y servidor HTTP/SSE
│   └── static/                # Interfaz web clínica sin CDNs externos (index.html, styles.css, app.js)
├── Hardware/                  # Modelos CAD 3D (SolidWorks) y archivos STL imprimibles
├── Photos/                    # Captura del dashboard y fotos del prototipo físico
├── mosquitto/                 # Configuraciones dev y prod TLS de Mosquitto (mosquitto.conf, mosquitto.prod.conf, acl)
├── tests/                     # Pruebas unitarias, clínicas, de resiliencia y seguridad (26 pruebas)
├── .env.example               # Plantilla de variables de entorno (retención, API keys, proxies, TLS)
├── Dockerfile                 # Imagen sin privilegios root (UID 10001) fijada por digest SHA-256
├── docker-compose.yml         # Stack aislado en Docker: Mosquitto + backend + perfil simulador
├── Makefile                   # Atajos comunes (install, demo, run, test, lint, up, down)
├── pyproject.toml             # Configuración del linter Ruff
├── README.md / README.es.md   # Documentación en inglés y español
├── requirements.lock          # Dependencias Python verificadas por hash SHA-256
└── requirements.txt           # Dependencia de ejecución (paho-mqtt)
```

</details>

<details>
<summary>Tópicos MQTT y Contrato JSON</summary>

- **Tópico de Telemetría:** `health/devices/<device_id>/telemetry` (QoS 1)
- **Tópico de Estado / LWT:** `health/devices/<device_id>/status` (QoS 1, retained: `{"device_id":"...","status":"online"|"offline"}`)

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
*(El `device_id` del tópico MQTT debe coincidir con `payload.device_id`; cualquier trama malformada o fuera de rango se aísla en la tabla `dlq`.)*

</details>

<details>
<summary>Endpoints HTTP y Observabilidad</summary>

| Endpoint | Método | Propósito |
| :--- | :--- | :--- |
| `/` | `GET` | Dashboard Web Clínico |
| `/api/session` | `GET` | Metadatos de sesión, `csrf_token` y aviso preventivo |
| `/api/snapshot` | `GET` | Todas las estaciones, últimas métricas, estado `online/stale/offline` y alertas activas |
| `/api/devices/{id}/history?minutes=60` | `GET` | Serie histórica (`1..1440` minutos) |
| `/api/alerts?include_acked=false` | `GET` | Alertas clínicas/ambientales activas o históricas |
| `/api/alerts/{id}/ack` | `POST` | Confirmar alerta (requiere `X-CSRF-Token`, `Content-Type: application/json`; soporta `Idempotency-Key`) |
| `/api/audit` | `GET` | Eventos recientes de seguridad y confirmaciones (`audit_log`) |
| `/api/stream` | `GET` | Server-Sent Events (`snapshot`, `telemetry`, `alert`, `alert_ack`, `status`) |
| `/health` | `GET` | Estado de salud, conexión MQTT y estado del `CircuitBreaker` |
| `/metrics` | `GET` | Métricas en formato Prometheus `0.0.4` |

</details>

<details>
<summary>Umbrales Clínicos y Ambientales</summary>

| Métrica | Normal | Aviso (Warning) | Crítico |
| :--- | :--- | :--- | :--- |
| **SpO2** | `>= 95.0%` | `90.0 – 94.9%` | `< 90.0%` |
| **Ritmo Cardíaco** | `50 – 100 bpm` | `40 – 49` o `101 – 120 bpm` | `< 40` o `> 120 bpm` |
| **Calidad de Aire / CO** | `<= 10 ppm` | `10.1 – 35 ppm` | `> 35 ppm` |
| **Temperatura** | `18 – 28 °C` | `10 – 17.9` o `28.1 – 34 °C` | `< 10` o `> 34 °C` |
| **Humedad** | `30 – 60% RH` | `< 30%` o `> 60%` | — |

</details>

---

## Licencia

[MIT](LICENSE)
