<div align="center">

# 🔥 WiFi CSI Occupancy Detection → Smart Heater Control

**ESP32-C6 firmware that turns a room's ordinary WiFi signal into a presence sensor — and uses it to switch a heater on and off automatically.**

[![Platform](https://img.shields.io/badge/platform-ESP32--C6-E7352C)](https://www.espressif.com/en/products/socs/esp32-c6)
[![Framework](https://img.shields.io/badge/framework-ESP--IDF%20v5.5-blue)](https://docs.espressif.com/projects/esp-idf/)
[![Language](https://img.shields.io/badge/language-C-555)](#)
[![Sensing](https://img.shields.io/badge/sensing-WiFi%20CSI-success)](#)
[![ML](https://img.shields.io/badge/on--device%20ML-Logistic%20Regression-9cf)](#)
[![Heater](https://img.shields.io/badge/integration-Mill%20Smart%20WiFi%20Heater-orange)](#)

*Project: **ESP32‑CS6 IoT Sensor Integration** · Baseline: `hd_v5_final_build` · April 2026 Sprint*
*By **MHTechFusion** — Freiburg im Breisgau, Germany*

</div>

---

## TL;DR

This project detects whether a person is in a room **without any camera, PIR sensor, or wearable** — using only the **Channel State Information (CSI)** already carried by ordinary WiFi packets. When the ESP32‑C6 decides the room has become *occupied* or *empty*, it drives a **Mill Invisible Smart WiFi 400 W Panel Heater** on or off (and restores or sets back the target temperature) over the heater's local REST API.

Everything — signal processing, the false‑positive logic, and an on‑device machine‑learning model — runs **locally on the chip**, with **no cloud dependency**, completing in under **2 ms per second** of CPU time.

> The only sensing element is the WiFi radio. The only output is a heater that heats the room **only when someone is actually in it**.

---

## Why this matters

A panel heater left on an empty room is wasted energy. The obvious fix — a motion sensor — fails the most important case: a **person sitting still, reading, or sleeping** registers as "no motion," so the heater switches off on someone who is very much present. Cameras solve presence but are invasive and overkill for a thermostat.

WiFi CSI sidesteps all three problems:

- **No extra sensor** — it reuses the radio the heater and the controller already need for WiFi.
- **Privacy‑preserving** — it measures radio‑wave distortion, not images or audio.
- **Sees stillness** — a dedicated breathing‑Doppler channel keeps a *motionless but breathing* occupant detected, so the heater does **not** shut off on a sleeping person.

The result is occupancy‑aware heating that behaves the way a person would expect: warm when you are there, backing off when you are not, and not fooled by stillness.

---

## The control loop at a glance

```mermaid
flowchart LR
    AP["2.4 GHz WiFi AP<br/>(router / ESP-NOW sender)"] -- "WiFi packets" --> ESP

    subgraph ESP["ESP32-C6 — hd_v5 firmware"]
        direction TB
        CSI["CSI RX callback<br/>per-frame channel data"] --> PIPE["hd_detect pipeline<br/>signal processing + on-device ML"]
        PIPE --> SM["Occupancy state machine<br/>(SPRT decision engine)"]
        SM --> EVT{"State change?"}
    end

    EVT -- "HD_EVENT_OCCUPIED" --> ON["Restore setpoint /<br/>heater ON"]
    EVT -- "HD_EVENT_EMPTY" --> OFF["Start setback timer /<br/>heater OFF"]
    ON --> HEAT["Mill Invisible Smart WiFi Heater<br/>local REST API (HTTP)"]
    OFF --> HEAT
    FAULT["Any fault / reboot"] -. "heater_safe_state()" .-> SAFE["Force heater OFF<br/>(GPIO low / relay open)"]
    SAFE --> HEAT
```

**Three stages — Sense → Decide → Act:**

| Stage | Component | What happens |
|-------|-----------|--------------|
| **Sense** | WiFi radio + CSI callback | Every incoming packet yields a snapshot of how the room distorted the radio signal. |
| **Decide** | `hd_detect` ESP‑IDF component | The CSI stream is fused into an occupancy decision with multi‑layer false‑positive suppression. |
| **Act** | Event callback → Mill REST API | `OCCUPIED` / `EMPTY` transitions are wired to heater commands; a safety hook forces the heater off on any fault. |

---

## How it works

### 1 · Sense — WiFi Channel State Information

The ESP32‑C6 is associated with a 2.4 GHz access point. Every packet it receives carries **CSI** — fine‑grained data describing the amplitude and phase of the channel across WiFi subcarriers. A human body absorbs and reflects 2.4 GHz radio waves, so a person entering, moving, or even just breathing in the room perturbs the CSI in characteristic, measurable ways.

CSI frames arrive through a registered receive callback. For a deterministic, jitter‑free stream the project includes an optional **ESP‑NOW CSI sender** (`csi_sender/`) — a second ESP32‑C6 that emits exactly 10 frames/second, removing dependence on irregular router traffic.

### 2 · Decide — the `hd_detect` component

This is the WiFi‑CSI brain of the system: a self‑contained ESP‑IDF component that consumes raw CSI and answers one question — *is there a human in this room right now?* Its public surface is a single header (`hd_detect.h`) and an event callback. Internally it runs a multi‑stage pipeline:

- **Hybrid motion score `M(t)`** — six normalised signals fused every second: frame‑to‑frame amplitude change, PCA background residual, subcarrier spatial decorrelation, breathing/micro‑motion Doppler energy, spatial asymmetry ratio, and an Allan‑variance non‑stationarity term.
- **On‑device machine learning** — a 9‑feature **logistic‑regression** model (trained offline, exported to `lr_model_export.json`, baked into firmware) is fused into the score. A `tools/export_gbt.py` path supports retraining a custom model.
- **Three‑layer false‑positive suppression** — a Student‑t **SPRT** (sequential probability ratio test) that rewards sustained evidence over brief spikes, a **spike veto** for transient jumps, and a **temporal guard** requiring elevated motion across multiple seconds. All three must agree before occupancy is declared.
- **Breathing‑Doppler hold** — a DFT in the 0.125–0.31 Hz band detects respiration and pauses the "room empty" timer, so a still, sleeping occupant is **not** declared absent.
- **Auto‑calibration & persistence** — on first boot the module learns the empty‑room RF fingerprint (10–20 min, no user action) and saves it to NVS flash. Every reboot afterward warm‑starts in under 10 seconds.
- **Night mode** — during a configurable window the exit threshold doubles and a separate quieter night baseline is used, protecting sleeping occupants from false "empty" decisions.

> Detection internals, the full `M(t)` weighting, NVS schema, and tuning parameters are documented in the **[component integration reference](ESP32-CS6-IoT-Sensor-Integration-april-sprint/README.md)**.

### 3 · Act — driving the heater on and off

This is the integration the whole system exists to serve. The detection component emits exactly four events; heater control is wired into the two that represent a real occupancy change:

```c
#include "hd_detect.h"

static void on_hd_event(hd_event_t event, uint64_t ts_us)
{
    switch (event) {
        case HD_EVENT_CALIBRATING:
            // First boot only — learning the empty room. Do not act yet.
            break;

        case HD_EVENT_READY:
            // Detection is live. OCCUPIED / EMPTY are now valid.
            break;

        case HD_EVENT_OCCUPIED:
            // A person is in the room.
            heater_set_comfort();      // restore setpoint → heater ON  (Mill REST API)
            break;

        case HD_EVENT_EMPTY:
            // The room is empty.
            heater_start_setback();    // setback timer → heater OFF     (Mill REST API)
            break;
    }
}
```

The callback runs inside the WiFi receive task, so it stays lightweight — it posts to a queue or sets a flag and returns; the actual HTTP call to the heater happens on a separate task.

#### Talking to the Mill heater (local REST API)

The **Mill Invisible Smart WiFi 400 W Panel Heater** exposes a **local REST API over HTTP** on the LAN (Mill Generation‑3 API). Integration steps:

1. **Join the same network** — the heater is provisioned onto the same 2.4 GHz WiFi as the ESP32‑C6 (via the Mill app).
2. **Resolve its address** — obtain the heater's IP from the router's client list, or `192.168.4.1` in the heater's Access‑Point mode.
3. **Query & command over HTTP** — `GET` for status (temperature, power, mode); `POST` to set temperature or switch on/off.

Example temperature command (the same HTTP call pattern used for on/off control):

```c
HTTPClient http;
http.begin("http://192.168.1.105/set-temperature");   // heater's IP
http.addHeader("Content-Type", "application/json");
String payload = "{\"type\": \"Normal\", \"value\": 22}";
int httpCode = http.POST(payload);                     // 22 °C when occupied; setback value when empty
```

Reference API: [Mill Generation_3_REST_API](https://github.com/Mill-International-AS/Generation_3_REST_API).

#### Safety first: `heater_safe_state()`

Driving a heating element demands a fail‑safe. The firmware **requires** the integrator to implement:

```c
void heater_safe_state(void);   // must drive the element to a known-OFF state
```

It must force the heater **off** (GPIO low / relay open / PWM 0 %) during any firmware fault, reconnect, or reboot. This is deliberately a *required external symbol*: if you forget it, the **linker fails** — the safety requirement cannot be silently skipped before shipping. For bench work without real hardware, build with `-DHD_DEV_STUB_HEATER_SAFE` to get a logging‑only stub.

---

## Detection performance targets

| Metric | Target |
|--------|--------|
| Empty‑room false‑positive rate | < 0.5 % |
| Detection — person walking | 10–20 s |
| Detection — normal activity | 15–25 s |
| Detection — sitting still | 30–45 s |
| Detection — sleeping (breathing only) | held continuously |
| Exit latency after room empties | 15–25 min |
| False exit while sleeping | near zero (lower with night mode) |
| Warm‑up on reboot | < 10 s |
| First‑install auto‑calibration | 10–20 min, no user action |
| Flash footprint | ~500 KB of 4096 KB (~12 %) |
| RAM (detection component) | ~5.5 KB |
| Per‑second CPU time | < 2 ms |

---

## Build & flash

**Requirements**

- ESP‑IDF **v5.5.0+** (tested on v5.5.1)
- **ESP32‑C6** target
- A **2.4 GHz** WiFi router

**Development build**

```bash
idf.py set-target esp32c6
idf.py menuconfig          # set WiFi SSID / password under Example Connection Configuration
idf.py build
idf.py flash monitor       # add  -DHD_DEV_STUB_HEATER_SAFE  to build without real heater hardware
```

Use `idf.py app-flash` on subsequent flashes to **preserve NVS calibration**.

**Production integration checklist**

1. Implement `heater_safe_state()` in your BSP (drive the element OFF).
2. Wire `HD_EVENT_OCCUPIED` / `HD_EVENT_EMPTY` to your Mill REST API on/off + setback logic.
3. Provide your own WiFi connection logic (`HD_CUSTOM_WIFI`) and drop the example connection helper.
4. Set `CONFIG_HD_LOG_VERBOSE=n` and keep `CONFIG_HD_CALIB_SAVE_INTERVAL_S=7200` in `sdkconfig.defaults`.

**Optional — deterministic CSI stream**

```bash
cd csi_sender && idf.py set-target esp32c6 && idf.py build flash   # second ESP32-C6, ≥ 1 m from the receiver
```

---

## Repository structure

```
.
├── README.md                                   ← you are here (portfolio overview)
├── ESP32-CS6-IoT-Sensor-Integration-april-sprint/
│   ├── README.md                               Full component integration reference
│   ├── main/
│   │   ├── app_main.c                           WiFi + CSI setup, on_hd_event() callback
│   │   ├── heater_stub.c                        heater_safe_state() stub (replace in BSP)
│   │   └── idf_component.yml                     Dependencies (esp_csi_gain_ctrl)
│   ├── components/
│   │   └── hd_detect/                            ← the WiFi-CSI detection engine
│   │       ├── include/hd_detect.h              Public API (the only header your app needs)
│   │       └── src/                              Pipeline: calibration, SPRT, decision, Doppler, PCA…
│   ├── csi_sender/                              Optional ESP-NOW 10 Hz CSI source (2nd ESP32-C6)
│   ├── tools/
│   │   ├── analyze_log.py                        Session log analysis & anomaly detection
│   │   └── export_gbt.py                         Train / export a custom ML model
│   ├── lr_model_export.json                     Exported logistic-regression weights
│   └── sdkconfig.defaults                        Build configuration
└── docs/
    ├── Integration_Plan_for_Mill_…_Heater.docx  Heater integration plan
    └── MHTech_Fusion-April_Sprint.docx          April 2026 sprint plan
```

---

## Project context — April 2026 Sprint

The codebase ships from a **working baseline** (`hd_v5_final_build`), not a prototype: earlier sessions fixed an original calibration deadlock, confirmed calibration completes and reaches `READY`, and produced real `OCCUPIED` / `EMPTY` transitions.

The April sprint focused on **reliable movement‑based detection with close to zero false positives**, structured across four weeks:

| Week | Goal |
|------|------|
| 1 (1–7 Apr) | Freeze the baseline, verify clean cold start, collect clean reference logs |
| 2 (8–14 Apr) | Tune movement detection using evidence from the logs only |
| 3 (15–21 Apr) | Reduce false positives, prove repeatability, freeze a candidate build |
| 4 (22–30 Apr) | Long‑run validation and end‑of‑April sign‑off |

**Heater integration** is scheduled to follow the sensor/decision‑logic sprint, modularised into a dedicated control layer and validated against the success criterion: *the heater operates only under appropriate conditions (i.e. when a person is present).*

---

## Roadmap

- ✅ CSI acquisition, auto‑calibration, NVS warm‑start
- ✅ Hybrid motion score + on‑device logistic‑regression fusion
- ✅ Three‑layer false‑positive suppression + breathing‑Doppler hold
- ✅ Night mode, OTA‑safe persistence, factory reset
- 🔜 Full Mill REST API control module (on/off + adaptive setpoint)
- 🔜 End‑to‑end occupancy‑driven heating validation
- 🔜 Long‑run field robustness across multiple rooms

---

## Team & ownership

**MHTechFusion** — Alter Weg 16A, Freiburg im Breisgau, 79112, Germany

- **Sardar Hasnain Ali** — CEO / Project Head (Firmware Expert)
- **Muhammad Hassan** — Firmware & ML Engineer

*Ownership & originality:* This project and its documentation are original work created by the project team for the ESP32‑CS6 IoT Sensor Integration. All technical descriptions and technology selections were developed independently.

---

## Further reading

- 📘 **[Component integration reference](ESP32-CS6-IoT-Sensor-Integration-april-sprint/README.md)** — full API, detection internals, tuning, NVS schema, troubleshooting
- 📄 **[Heater integration plan](docs/Integration_Plan_for_Mill_Invisible_Smart_WiFi_Heater_with_IoT_Sensor_System.docx)** — Mill REST API setup, control logic, testing strategy
- 📄 **[April sprint plan](docs/MHTech_Fusion-April_Sprint.docx)** — objectives, milestones, success metrics
