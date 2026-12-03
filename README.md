# Guardian AI Smart Pet Feeder

Guardian AI is an IoT pet-feeding system that combines local visual recognition, physical PIR motion confirmation and deterministic Arduino control.

<p align="center">
  <a href="https://arianadaboc.github.io/smart-pet-feeder/demo.html">
    <img src="documentation/assets/demo-preview.svg" alt="Guardian AI Smart Pet Feeder - watch the demo" width="100%">
  </a>
</p>

<p align="center">
  <a href="https://arianadaboc.github.io/smart-pet-feeder/demo.html"><b>▶ Watch the demo</b></a> ·
  <a href="#how-it-works">How it works</a> ·
  <a href="#feeding-modes">Feeding modes</a> ·
  <a href="#key-features">Features</a> ·
  <a href="#getting-started">Getting started</a> ·
  <a href="documentation/Guardian-AI-Project-Documentation-EN.pdf">Documentation</a>
</p>


## Why this project

A motion sensor can tell that *something* is near a feeder, but not *which* animal it is. A camera classifier on its own is not safe either, because an uncertain frame, a network error or a look-alike subject could open the food gate. Guardian AI separates the problem into three independent responsibilities:

- **Identity** — a local CLIP model decides whether the camera frame matches a registered pet;
- **Presence** — the PIR sensor confirms fresh physical movement at the feeder;
- **Actuation** — the Arduino alone decides when the servo opens, for how long, and when the cooldown ends.

Automatic feeding happens only when all of these agree:

1. the ESP32-CAM frame matches a registered pet through the local CLIP recognition server;
2. the Arduino detects fresh PIR motion within the following ten-second authorization window;
3. the feeder is not in cooldown.

The owner can also dispense the configured portion manually from the application or with the physical button. The Arduino enforces portion timing, the adjustable cooldown and the final servo state regardless of the command source.

## How it works

```mermaid
flowchart LR
    CAM["ESP32-CAM<br/>MJPEG stream + JPEG capture"] -->|frame| APP["React web app<br/>Live Camera page"]
    APP -->|"POST /api/recognize"| AI["Local AI server<br/>Next.js + CLIP ViT-B/32"]
    AI -->|"pet ID, similarity, margin"| APP
    APP -->|"POST /authorize or /manual-feed"| NODE["ESP8266 NodeMCU<br/>Wi-Fi / UART bridge"]
    APP <-->|"settings, history, pets"| CVX[("Convex backend")]
    NODE <-->|"telemetry, feed events,<br/>settings poll every 15 s"| CVX
    NODE <-->|"CMD:* / EVT:* over UART 9600"| ARD["Arduino controller<br/>state machine"]
    ARD --> HW["Servo · PIR · DHT11 · LCD<br/>LEDs · buzzer · button"]
```

1. The **ESP32-CAM** streams live video on port `81` (`/stream`) and serves single frames (`/capture`). It never runs the identity model and its `/feed` endpoint is intentionally blocked.
2. The **web application** captures a frame and sends it to the **local AI server**, which turns it into a normalized CLIP embedding and compares it with the stored reference embeddings of every registered pet.
3. If the best match passes the similarity threshold and is clearly separated from the second candidate, the application sends an authorization to the **ESP8266 bridge** (`POST /authorize`).
4. The bridge forwards `CMD:WAIT_MOTION` to the **Arduino** and retries until it receives an acknowledgement.
5. The Arduino enters the `VERIFYING` state and shows a ten-second countdown on the LCD. A new PIR signal starts dispensing; no motion means the request expires and nothing is dispensed.
6. The servo stays open for `portion ÷ calibrated flow rate` seconds, closes, and the feeder enters the configured cooldown.
7. The Arduino reports every state change, a feeding summary and telemetry; the bridge forwards it to **Convex**, so the dashboard, history and notifications update in real time.

### Arduino state machine

```mermaid
stateDiagram-v2
    [*] --> BOOTING
    BOOTING --> STANDBY
    STANDBY --> VERIFYING: AI authorization (CMD:WAIT_MOTION)
    VERIFYING --> FEEDING: fresh PIR motion
    VERIFYING --> STANDBY: 10 s timeout or CMD:STOP
    STANDBY --> FEEDING: app Feed Now or physical button
    FEEDING --> COOLDOWN: portion time reached, long button press or CMD:STOP
    COOLDOWN --> STANDBY: cooldown expired
```

Requests that arrive during `COOLDOWN` are rejected on the Arduino itself (`EVT:BLOCKED:COOLDOWN`), so the rule holds even if the web interface is bypassed.

## Feeding modes

| Mode | Trigger | Safety behavior |
| --- | --- | --- |
| Smart automatic | Registered pet recognized by AI | Arduino waits up to 10 s for new PIR motion before dispensing |
| Manual application | Owner presses **Feed Now** | Arduino applies the configured portion and cooldown; rejected during cooldown |
| Physical control | Short press on the feeder button in standby | Works locally, even offline; a long press (≥ 1 s) during feeding stops the gate |

## Key features

- local visual identity matching against photos of registered pets (no cloud inference needed);
- two-step automatic feeding based on AI authorization followed by fresh PIR motion;
- live ESP32-CAM monitoring and recognition status in the web application;
- support for multiple registered pets and reference-photo management;
- configurable food portions, cooldown duration (1–720 minutes) and temperature limits;
- manual feeding from the application or directly from the physical button;
- real-time device status, temperature, humidity and estimated food-level telemetry;
- feeding history, recognition events, notifications and CSV export;
- health insights based on feeding activity and consumption trends;
- guided dispenser calibration with the resulting flow rate stored in EEPROM;
- automatic Wi-Fi reconnection and a local queue (up to 10 events) for feedings that happen while offline;
- offline detection when the Arduino heartbeat is missing for about 30 seconds;
- audible, visual and LCD feedback for feeding, cooldown and error states.

## Hardware

| Component | Role |
| --- | --- |
| Arduino (Uno-class board) | Owns the state machine, PIR input, servo timing, LCD, LEDs, buzzer and cooldown |
| ESP8266 NodeMCU | Wi-Fi ↔ UART bridge, local HTTP API on port 80, Convex sync and offline queue |
| AI-Thinker ESP32-CAM | Live MJPEG stream and JPEG captures |
| PIR motion sensor | Confirms physical presence after AI authorization |
| DHT11 | Temperature and humidity telemetry |
| Servo motor + food gate | Dispenses food for a calculated time |
| 16×2 I²C LCD (0x27), LEDs, buzzer, push button | Local feedback and manual control |

### Arduino pin map

| Function | Pin |
| --- | --- |
| Servo | D7 |
| Physical button (`INPUT_PULLUP`) | D2 |
| PIR sensor | D11 |
| DHT11 | D3 |
| Buzzer | D8 |
| Green / red status LEDs | A1 / A2 |
| UART to NodeMCU (SoftwareSerial RX / TX) | D10 / D12 |
| NodeMCU side of the UART (RX / TX) | D5 / D6 |

Use a stable external power supply for the servo and connect all boards to a common ground.

## Repository structure

```text
smart-pet-feeder/
├── demo.html                         # interactive demo page (GitHub Pages)
├── documentation/
│   ├── Guardian-AI-Project-Documentation-EN.pdf   # seven-page technical documentation
│   └── assets/                       # diagrams and figures
└── guardian-ai-system/
    ├── src/                          # React + TypeScript + Vite web application
    ├── convex/                       # Convex schema, queries, mutations and HTTP routes
    ├── local-ai-server/              # Next.js CLIP recognition server (port 3000)
    ├── Arduino_Feeder_Code/          # Arduino firmware (state machine)
    ├── ESP8266_Bridge_Code/          # NodeMCU Wi-Fi / UART bridge firmware
    └── ESP32_CAM_Server/             # ESP32-CAM streaming firmware
```

The original prototype materials are archived separately in a private repository.

## Tech stack

- **Web application:** React 19, TypeScript, Vite, Tailwind CSS, Zustand, React Router, Recharts
- **Backend and auth:** Convex (database, real-time queries, HTTP actions) and Clerk
- **Local AI:** Next.js 15 and `@huggingface/transformers` running the quantized `Xenova/clip-vit-base-patch32` model
- **Firmware:** Arduino C++ (`Servo`, `LiquidCrystal_I2C`, `DHT`, `SoftwareSerial`, `EEPROM`), ESP8266 core (`ESP8266WiFi`, `ESP8266WebServer`, `ESP8266HTTPClient`) and the ESP32 camera driver (`esp_camera`, `esp_http_server`)

## Getting started

### Prerequisites

- Node.js 20+ and npm
- A [Convex](https://www.convex.dev/) account and a [Clerk](https://clerk.com/) application
- Arduino IDE with the ESP8266 and ESP32 board packages installed
- The hardware listed above, with every device on the same local network

### 1. Web application and Convex

```bash
cd guardian-ai-system
npm install
cp .env.example .env.local      # then fill in the values below
npx convex dev                  # creates/links a Convex deployment and pushes the functions
npm run dev                     # in a second terminal
```

| Variable | Description |
| --- | --- |
| `VITE_CLERK_PUBLISHABLE_KEY` | Clerk publishable key |
| `VITE_CONVEX_URL` | Convex deployment URL (`https://<deployment>.convex.cloud`) |
| `VITE_CONVEX_SITE_URL` | Convex HTTP actions URL (`https://<deployment>.convex.site`) |

Without the Clerk and Convex values the application shows a configuration screen instead of the dashboard.

### 2. Local AI server

```bash
cd guardian-ai-system/local-ai-server
npm install
npm run dev                     # listens on 0.0.0.0:3000
```

Keep it running on a PC, mini-PC or Raspberry Pi on the same network. The first enrollment downloads the CLIP model and can take a few minutes. Reference embeddings are stored in `local-ai-server/data/pets.json` (ignored by git).

| Endpoint | Purpose |
| --- | --- |
| `GET /api/status` | Health check and enrolled pets |
| `POST /api/enroll` | Multipart `petId`, `petName`, `image` — adds a reference embedding |
| `POST /api/recognize` | Multipart `image` (optional `threshold`) — returns the best match, similarity and margin |

Matching can be tuned with the environment variables `CLIP_SIMILARITY_THRESHOLD` (default `0.88`) and `CLIP_MINIMUM_MARGIN` (default `0.04`). For reliable results, enroll 15–30 varied photos per pet (different angles, distances and lighting) and test the threshold with both positive and negative examples.

### 3. Firmware

1. **ESP32-CAM** — set `ssid` and `password` in `ESP32_CAM_Server.ino`, flash it as *AI Thinker ESP32-CAM*, and note the IP printed on the serial monitor. The stream is available at `http://<camera-ip>:81/stream`; enter that URL in the application **Settings**.
2. **ESP8266 NodeMCU** — set `ssid`, `password`, `convexHost` (your `<deployment>.convex.site`) and `ownerId` (your Clerk user ID) in `ESP8266_Bridge_Code.ino`, then flash it.
3. **Arduino** — install the `LiquidCrystal_I2C` and `DHT sensor library` libraries and flash `Arduino_Feeder_Code.ino`.

By default the web application looks for the local AI server at `http://127.0.0.1:3000` and the NodeMCU at `http://192.168.100.50`. These can be overridden in the browser with the `guardian_local_ai_url` and `guardian_nodemcu_url` localStorage keys.

### 4. Calibrate the dispenser

Open the calibration wizard in **Settings**. The feeder opens the gate for exactly five seconds; weigh the food that fell out and enter the value. The Arduino computes `gramsPerSecond = measuredGrams / 5` and stores it in EEPROM, so every later portion is converted into an opening time of `portion ÷ gramsPerSecond`.

## Serial protocol (NodeMCU ↔ Arduino)

Plain-text lines at 9600 baud. Commands go to the Arduino, events come back.

| Command | Effect |
| --- | --- |
| `CMD:WAIT_MOTION` | AI authorization — start the 10-second PIR verification window |
| `CMD:MANUAL_FEED` | Dispense the configured portion immediately (rejected during cooldown) |
| `CMD:STOP` | Close the gate or cancel a pending verification |
| `CMD:SET_TARGET:<grams>` | Set the portion (0–500 g) |
| `CMD:SET_COOLDOWN:<seconds>` | Set the cooldown (60–43200 s) |
| `CMD:TARE` / `CMD:CALIBRATE:<grams>` | Run the 5-second test dispense / save the measured flow rate |
| `CMD:CAM_ONLINE` / `CMD:CAM_OFFLINE` | Report network/camera availability |

| Event | Meaning |
| --- | --- |
| `EVT:STATUS:<state>` | `BOOTING`, `STANDBY`, `VERIFYING`, `FEEDING`, `COOLDOWN` or `ERROR` |
| `EVT:TELEMETRY:<temp>:<hum>:<grams>:<state>` | Periodic telemetry (every ~10 s) |
| `EVT:SUMMARY:<grams>:<temp>:<hum>:<source>` | Result of a feeding attempt, including `AI_PIR_TIMEOUT` and `WEB_CANCELLED` |
| `EVT:ACK:*` / `EVT:BLOCKED:COOLDOWN` | Command accepted / rejected because of cooldown |
| `EVT:ALIVE` | Heartbeat every 10 s |

## Safety design

- AI recognition can never drive the servo directly; it only opens a short authorization window.
- PIR confirms presence, not identity, so motion alone cannot trigger automatic feeding.
- Every authorization expires after about ten seconds.
- Cooldown is enforced by the Arduino, not only by the interface.
- Commands are acknowledged and retried by the bridge.
- Network errors, AI server errors, empty frames, unknown pets and low scores all result in **no feeding**.
- A long press on the physical button stops active dispensing.

Nutritional estimates in the application are informational and should be reviewed by a veterinarian before changing an animal's diet.

## Testing checklist

| Scenario | Expected result |
| --- | --- |
| Registered pet + new PIR motion | One configured portion, followed by cooldown |
| Registered pet without motion | Authorization expires; nothing is dispensed |
| Unknown subject + PIR motion | Automatic feeding stays blocked |
| Empty frame or AI server offline | Recognition fails safely; no command is sent |
| Manual request during cooldown | Rejected; remaining cooldown is preserved |
| Physical button in standby | One configured portion is dispensed |
| Arduino heartbeat missing | Device shown offline after ~30 s |

## Limitations and next steps

- Food quantity is **estimated from time**, not weighed; it depends on kibble shape, hopper level and mechanical consistency. A load cell would allow closed-loop portion control.
- CLIP is a general-purpose vision model, not a dedicated pet-biometrics model. Very similar animals may need a higher threshold, better enrollment photos or a fine-tuned model.
- Detecting and cropping the animal before computing the embedding would reduce the influence of the background.
- The local HTTP endpoints (NodeMCU and AI server) have no authentication yet and should only be used on a trusted network.

## Documentation

The complete seven-page technical documentation — architecture, hardware, local AI, application settings, safety and evaluation — is available in [`documentation/Guardian-AI-Project-Documentation-EN.pdf`](documentation/Guardian-AI-Project-Documentation-EN.pdf).
