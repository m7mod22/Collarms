# Subsystem Report 10 — Dual-MCU Firmware & PCB v2 Hardware

> **Purpose:** Explain the electronics and embedded firmware inside each Collarms robotic arm — why **two microcontrollers** share one **24 V PCB v2** carrier board, how stepper stepping and encoder correction work without full PID tuning complexity, and which hardware safety rules protect the boards.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Carrier PCB** | `arm_controller_24v` (PCB v2) — one board per arm (`ARM_ID`: `'A'` or `'B'`) |
| **Primary MCU** | **Arduino Mega 2560** (`arduino_firmware/mega_arm/`) — motion, encoders, NTC, Delta-Pen, gripper |
| **Safety/Current MCU** | **STM32F103C8T6 Blue Pill** (`arduino_firmware/stm32_current_monitor/`) — 6-ch shunt ADC & fast OCP |
| **Supply Voltage** | **24 V** motor rail + isolated **5–6 V ≥ 2 A** gripper servo rail (`J_SERVO_PWR`) |
| **Stepper Drivers** | On-board **`DRV8825`** (`J1, J3–J6`, `1/16` microstep) + external **`TB6600`** (`J2` NEMA 23) |
| **Position Feedback** | `TCA9548A` (`0x70`) I2C mux + 6× `AS5600` (`0x36`) 12-bit magnetic encoders (`100 Hz`) |

---

## 1. Why Dual-MCU Instead of One Board?

An Arduino Mega 2560 is wonderful at generating deterministic `Timer1` stepper pulses (`10 kHz`) and handling many digital pins — **but** polling 6 noisy current shunts fast enough to catch a short circuit in ~1 millisecond while also serving I2C encoders and USB serial would overload it.

Splitting responsibilities solves this cleanly:

```mermaid
flowchart LR
    PC["Ubuntu PC (USB CDC 250000 baud)"] <--> MEGA["Arduino Mega 2560 (Timer1 10 kHz Stepping, I2C Encoders, NTC A0-A5, Delta-Pen A8-A13, MG996R D46)"]
    MEGA <-->|"Serial1 115200 baud (CRC-8)"| STM["STM32F103C8T6 Blue Pill (PA0-PA5 Shunts, 72 MHz Fast Loop)"]
    STM -->|"PB12 Active-LOW (~1 ms Trip) -> D2 INT0"| MEGA
    MEGA --> DRV["DRV8825 Drivers (J1, J3-J6) + External TB6600 (J2)"]
    MEGA <--> MUX["TCA9548A (0x70) -> 6x AS5600 Encoders (0x36)"]
    DRV --> MOT["6 Stepper Motors (24 V)"]
    MOT -->|"Low-Side 0.2 ohm 5W Shunts"| STM
```

---

## 2. Firmware-Owned Hardware Map (`config.h` & `stm32_config.h`)

### Stepper Drivers & Timing

- **Joint 1, 3, 4, 5, 6:** On-board **`DRV8825`** drivers sharing active-LOW enable (`D34`), microstep pins (`D35–D37`, default `1/16`: `M0=0, M1=0, M2=1`), and individual `~FAULT` pins (`D38, D40–D43`, debounced `3 ms`).
- **Joint 2 (High-Torque Shoulder):** External **`TB6600`** (`D23 PUL+`, `D29 DIR+`, `D39 ENA+` with `270 Ω` pull-up; no `~FAULT` pin). Pulse width `≥ 4 µs` and direction setup `5 µs` to satisfy the TB6600's `6N137` optocoupler.
- **Firmware-Owned Ratios (`config.h`):** Belt ratios (`J1: 7.50`, `J2: 7.50`, `J3: 3.75`, `J4: 3.75`, `J5: 1.25`, `J6: 1.00`), gearbox ratios (`1.00`), `MOTOR_STEPS_PER_REV` (`200.0`), and microstep factors live directly in firmware (`defaultStepsPerDeg()`). Swapping a pulley or belt only requires editing one line in `config.h`!

### Why Proportional Deadband Correction (Instead of Full PID)?

Stepper motors already hold precise discrete step angles when unloaded. Instead of fighting step quantization with noisy derivative/integral PID terms, Collarms uses **proportional correction with a deadband**:
- **Polling:** `AS5600` encoders are read at **`100 Hz`** via the `TCA9548A` (`400 kHz` I2C, hardware reset `D44`). Multi-turn rollover unwrapping tracks continuous joint rotation past `360°`.
- **Deadband (`0.5°`, `Kp = 0.5`):** Small errors `< 0.5°` are ignored so the arm never buzzes or hunts.
- **Correction:** Errors between `0.5°` and `3.0°` emit gentle corrective pulses (up to `20` pulses at `10 Hz` max rate) and increment the `LOSS` telemetry counter.
- **Lost-Step Fault:** If `|planned - encoder| > 3.0°`, firmware trips **`FAULT 3` (`LOST_STEPS`)** safely instead of grinding into an obstacle.

### Sensors, Delta-Pen & Gripper Pins

| Subsystem | Pins | Rate / Notes |
| :--- | :--- | :--- |
| **Motor Thermistors (`NTC B3950 100k`)** | `A0 – A5` (`10 kΩ` 1% pull-up) | `25 Hz` sampling; `≥ 85.0 °C` for `5` consecutive reads triggers `FAULT 9` |
| **STM32 Current Shunts (`0.2 Ω 5 W`)** | `PA0 – PA5` (`1 kΩ + 100 nF` RC) | `64`-sample zero-current boot calibration; default OCP: `2600 mA` (J1,3–6), `4500 mA` (J2); `10` hits ≈ **`1 ms`** trip |
| **Delta-Pen Analog Inputs (6 Pots)** | `A8 – A13` | `50 Hz` (`Delta1–3`, `Pitch`, `Roll`, `Scale`; **no Yaw**) |
| **Delta-Pen Push Buttons** | `D48` (Clutch), `D49` (Gripper), `D47` (Start/End) | `INPUT_PULLUP`, active-LOW, `20 ms` debounce |
| **Gripper Servo (`MG996R`)** | `D46` (`Timer5 OC5A`) | Direct hardware `50 Hz` PWM (`1000–2000 µs`) — **zero `Servo.h` interrupt conflict** with `Timer1` |
| **Active Buzzer & `TCA_RST`** | `D45` (Buzzer), `D44` (`TCA_RST`) | Strictly `digitalWrite()` only (`Timer5` shares `D44/D45/D46`!) |

> **[PHOTO PLACEHOLDER — `sub_10_pcb_v2_top.jpg`]**
> - **What to capture:** Clear top-down photo of the assembled 24 V PCB v2 (`arm_controller_24v`) carrier board with callouts pointing to the Mega 2560, STM32 Blue Pill, `DRV8825` sockets, `TB6600` header, `JP_5V_MEGA`, `JP_GND`, and `J_SERVO_PWR`.
> - **Suggested caption:** *Figure 1 — Dual-MCU 24 V PCB v2 carrier board integrating five DRV8825 drivers, external TB6600 control, TCA9548A I2C mux, NTC inputs, and STM32 shunt monitoring.*

> **[PHOTO PLACEHOLDER — `sub_10_encoder_and_motor.jpg`]**
> - **What to capture:** Close-up photo of one robotic joint showing the stepper motor, belt/pulley reduction, mounted `AS5600` magnetic encoder, and thermistor probe.
> - **Suggested caption:** *Figure 2 — Closed-loop joint assembly combining belt reduction, AS5600 magnetic shaft feedback, and NTC thermal monitoring.*

---

## 3. Critical PCB v2 Hardware Safety Rules

> **Always follow these five bench rules before powering up:**
> 1. **Pull `JP_5V_MEGA` before plugging USB** into the Arduino Mega 2560 (prevents back-feeding 5 V power rails).
> 2. **Keep `JP_GND` installed during operation** so `MOT_RTN` (STM32 shunt reference) and `Logic GND` (Mega reference) share `0 V`.
> 3. **Keep `V_SERVO` (`J_SERVO_PWR`, 5–6 V ≥ 2 A) isolated** from `+5 V` and `+24 V`.
> 4. **Never hot-plug stepper motors** while `24 V` is energized; keep `DRV8825` Pin 1 `NC`.
> 5. **Timer5 rule:** Never call `analogWrite()` or `tone()` on `D44` or `D45` — `D46` owns `Timer5` for jitter-free `50 Hz` servo PWM.

---

## 4. Firmware Verification Tests

Native host unit tests live in `arduino_firmware/tests/` so math and protocol logic can be checked on any PC without flashing hardware:
- `test_protocol_v2_1.py` — validates CRC-8, framing, and Protocol 2.1 codecs.
- `test_firmware_math.cpp` — validates step-to-angle conversion, rollover unwrapping, NTC Steinhart/Beta math, and STM32 shunt scaling.

---

## Quick Glossary

- **Shunt Resistor:** A tiny, high-power resistor (`0.2 Ω`) in the motor return path; measuring the small voltage across it reveals exact current draw.
- **I2C Multiplexer (`TCA9548A`):** A smart switch letting one Arduino talk to 6 identical `AS5600` encoders that all share the same address (`0x36`).
- **Microstepping (`1/16`):** Splitting each physical motor step (`1.8°`) into 16 smoother sub-steps (`3200` pulses/rev).
- **Optocoupler:** A light-isolated chip (`6N137` inside the TB6600) separating noisy motor power from delicate microcontroller pins.
