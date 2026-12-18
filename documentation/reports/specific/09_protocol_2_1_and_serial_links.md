# Subsystem Report 9 — Unified Protocol 2.1 & Serial Links

> **Purpose:** Document the exact wire language spoken between the Ubuntu PC, each Arduino Mega 2560, and each STM32 Blue Pill — plus the link abstraction that lets Collarms swap effortlessly between real USB hardware and simulation.

---

## At a Glance

| Link | Transport | Speed / Format | Protection |
| :--- | :--- | :--- | :--- |
| **PC ↔ Arduino Mega 2560** | USB CDC Serial | `250000` baud, `8N1`, ASCII lines (`\n`) | CRC-8 (`0x07`), `#seq` idempotency, `150 ms` watchdog |
| **Mega ↔ STM32 Blue Pill** | `Serial1` / `USART1` | `115200` baud, ASCII lines (`\n`) | CRC-8 (`0x07`) + dedicated `PB12 → D2` hardware alert |
| **PC Max Line Size** | Host → Mega: **`96` B** | Mega → Host: **`128` B** | Covers worst-case 12-angle `-179.99` `POS` packet |
| **Source Files** | `arduino_firmware/PROTOCOL_2_1.md`, `app/core/protocol.py`, `app/core/arm_link.py`, `scripts/arduino_simulator.py` | — | — |

---

## 1. Why Unified Protocol 2.1?

A robot serial link needs three qualities at once:
1. **Human-Readable:** Students can read live frames right inside the Quad Terminals (`#42 MOVE ...*A1`).
2. **Noise-Resistant:** Stepper motors generate heavy electrical noise (EMI). Every line ends with a **CRC-8 checksum** (`poly = 0x07`, `init = 0x00`, formatted `*XX` uppercase hex). If more than **`5` bad CRC lines arrive in `1 s`**, the Mega raises `FAULT 6` (`COMMUNICATION_ERROR`).
3. **Exact Baud Timing:** **`250000` baud** divides evenly into the Arduino Mega's `16 MHz` clock (`UBRR = 3`, `0%` timing error), eliminating framing glitches.

**Host Frame Format:** `#<seq> <VERB> [args...]*<CRC>` (`seq` wraps `1..65535`). Repeating the same consecutive `seq` + `VERB` replies `OK` **without re-running the motion** (idempotent retries).

---

## 2. Host → Mega Commands (Complete Reference)

| Command | Meaning (Plain English) | Allowed States |
| :--- | :--- | :--- |
| `PING` | Dead-man heartbeat; arms watchdog on first call, replies `PONG <seq>` | Always |
| `CFG` | Sets 11 per-joint parameters (`steps/deg`, limits, `vmax/amax`, offsets, deadband, `kp`) | `BOOT`, `IDLE`, `STOPPED` |
| `CFG_SYS` | Sets `hb_timeout_ms` (`100–1000 ms`) and optional `ocp_ma` (`200–10000 mA`) | `BOOT`, `IDLE`, `STOPPED` |
| `CFG_DONE` | Validates all 6 joints, syncs encoders, enters `IDLE` | `BOOT`, `IDLE`, `STOPPED` |
| `MOVE` | Coordinated 6-axis target `<a1..a6> <speed_deg_s>`; emits `DONE <seq>` | `IDLE`, `STOPPED`, `MOVING` |
| `JOG` | Continuous velocity jog (must refresh `< 250 ms`); emits `EVT LIMIT` at edge | `IDLE`, `STOPPED`, `JOGGING` |
| `STOP` | Controlled halt holding position, enters `STOPPED` | Always |
| `HOME` | Moves one or all joints to `0.00°` at `30% vmax`; emits `DONE <seq>` | `IDLE`, `STOPPED` |
| `GRIPPER` | Drives `MG996R` servo (`0–100%` → `1000–2000 µs` on `D46`) | `IDLE`, `MOVING`, `JOGGING`, `STOPPED` |
| `STEP_RAW` | Sends raw calibration steps (`|steps| ≤ 4000`); emits `CAL` | `BOOT`, `IDLE`, `STOPPED` |
| `RELEASE` / `ENGAGE` | Releases/re-engages `J2` (`D39`) or shared `DRV8825` group (`D34`) with encoder sync | `IDLE`, `STOPPED` |
| `GET_POS` / `GET_STATUS` | Requests immediate position or status snapshot | Non-`BOOT` / Always |
| `CLEAR_FAULT` | Re-checks `~FAULT`, `OC_ALERT`, NTCs & encoders before leaving `FAULT` | `FAULT` only |
| `SET_SPEED` | Scales velocity live (`0.01 – 1.00`) | Always |

---

## 3. Mega → Host Telemetry & Responses

| Packet | Rate | Contents |
| :--- | :--- | :--- |
| **`READY`** | `1 Hz` (in `BOOT`) | Arm ID (`A`/`B`), firmware version, protocol version (`2`), joint count |
| **`POS`** | **`50 Hz`** | 6 planned stepper angles + 6 AS5600 encoder angles (`x` = failed encoder) |
| **`CTRL`** | **`50 Hz`** | 6 raw 10-bit Delta-Pen ADCs (`Delta1–3`, `Pitch`, `Roll`, `Scale`) + 3 button bits |
| **`ENV`** | **`20 Hz`** TX | 6 NTC temperatures (`°C`) + 6 STM32 shunt currents (`mA`; `x` if open/short/stale) |
| **`LOSS`** | `2 Hz` | Cumulative lost/corrected microsteps per joint since boot |
| **`STATUS`** | On change & `1 Hz` | State, fault code, valid mask, released mask, optional text |
| **`PONG` / `OK` / `DONE` / `ERR` / `EVT` / `CAL`** | Event-driven | Heartbeat reply, ack, move complete, error code, limit event, calibration report |

### Unified Fault Codes (`STATUS`)

| Code | Name | Trigger Condition |
| :---: | :--- | :--- |
| `0` | `NONE` | Healthy, no active fault |
| `1` | `HEARTBEAT_TIMEOUT` | Missed `PING` past `hb_timeout_ms` (`150 ms` default) |
| `2` | `LIMIT_EXCEEDED` | Joint outside soft limits |
| `3` | `LOST_STEPS` | `|planned - encoder| > 3.0°` |
| `4` | `EMERGENCY_STOP` | Hardware E-Stop |
| `5` | `INVALID_COMMAND` | Reserved |
| `6` | `COMMUNICATION_ERROR` | `> 5` CRC-8 errors in `1 s` |
| `7` | `CALIBRATION_ERROR` | Config / homing error |
| `8` | `DRIVER_FAULT` | `DRV8825` `~FAULT` (`D38, D40–D43`) LOW |
| `9` | `OVERTEMP` | Motor NTC (`A0–A5`) `≥ 85.0 °C` |
| `10` | `OVERCURRENT` | STM32 `D2 OC_ALERT` or shunt limit exceeded |
| `11` | `ENCODER_FAULT` | `AS5600` / `TCA9548A` read failed during motion |

---

## 4. Mega ↔ STM32 `Serial1` (`115200` baud, CRC-8)

- **STM32 → Mega (`50 Hz`):** `I <c1..c6>*XX` (per-joint mA) and immediate `OCP <joint> <mA>*XX` on trip (accompanied by physical **`PB12` LOW → Mega `D2 INT0`**).
- **Mega → STM32:** `SET_OCP <j1..j6_mA>*XX`, `CLEAR_OCP*XX`, and `PING*XX`.

---

## 5. `BaseArmLink` — Real Hardware vs. Simulator Parity

```mermaid
classDiagram
    class BaseArmLink {
        +connect()
        +disconnect()
        +send(command)
        +add_listener(cb)
        +remove_listener(cb)
    }
    class SerialArmLink {
        +USB CDC 250000 baud
        +50 ms PING heartbeat thread
        +Background I/O reader loop
    }
    class FakeArmLink {
        +Time-synchronized S-curve MoveJ
        +Synthetic POS / ENV / CTRL / STATUS
        +Zero hardware required
    }
    BaseArmLink <|-- SerialArmLink
    BaseArmLink <|-- FakeArmLink
```

- Because `CommandGate` and the entire UI talk only to `BaseArmLink`, **`FakeArmLink` behaves just like real arms** — executing coordinated, time-synchronized S-curve moves so all 6 joints start and finish together.
- An external standalone script (`scripts/arduino_simulator.py`) also speaks real Protocol 2.1 over pseudo-terminals (`pty`) for testing `SerialArmLink` parsing end to end without physical boards.

> **[PHOTO PLACEHOLDER — `sub_09_protocol_terminal_capture.png`]**
> - **What to capture:** Screenshot of the bottom Quad Terminal showing real Protocol 2.1 TX/RX packets (`#seq MOVE`, `POS`, `ENV`, `PONG`, `*XX` CRC-8 checksums).
> - **Suggested caption:** *Figure 1 — Live Protocol 2.1 frames with sequence numbers and CRC-8 checksums captured inside the Quad Terminal.*

---

## Quick Glossary

- **USB CDC:** USB Communications Device Class — presents the Arduino over USB as a standard virtual serial port (`/dev/ttyACM*`).
- **Baud Rate:** Number of serial symbols transmitted per second (`250000` ≈ 25,000 characters/sec).
- **S-Curve Motion:** Smooth acceleration and deceleration profile that avoids harsh mechanical jerks when starting or stopping.
- **EMI:** Electromagnetic interference created by switching stepper currents, which CRC-8 helps detect reliably.
