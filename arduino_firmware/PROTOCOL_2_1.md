# Collarms Unified Serial Protocol 2.1 (`Collarms_Firmware_V1`)

Applies to `Collarms_Firmware_V1/mega_arm`, `Collarms_Firmware_V1/stm32_current_monitor`, and `Collarms_Firmware_V1/pc_protocol_reference/protocol.py`.

---

## 1. USB CDC Transport (Ubuntu PC ↔ Arduino Mega 2560)
* **Baud:** `250000` 8N1 (exact divisor on 16 MHz Mega).
* **Framing:** ASCII lines terminated with `\n` (`\r` ignored).
  * Host → Mega max line: **`96` bytes** (excluding `\n`).
  * Mega → Host max line: **`128` bytes** (covers worst-case 12-angle `-179.99` `POS` frame).
* **CRC-8:** Polynomial `0x07`, init `0x00`, no reflection, no final XOR, computed over every byte before `*`, formatted as `*XX` uppercase hex (`crc8("123456789") == 0xF4`).
* **Host format:** `#<seq> <VERB> [args...]*<CRC>` (`seq` in `1..65535`). Duplicate consecutive `seq` + `VERB` replies `OK` without re-executing.
* **`> 5` bad CRC lines in `1 s`** triggers `FAULT 6` (`COMMUNICATION_ERROR`).

---

## 2. Host → Mega Commands

| Command | Args | Allowed States | Notes |
| :--- | :--- | :--- | :--- |
| `PING` | none | Always | Arms watchdog on first call; replies `PONG <seq>` |
| `CFG` | `<j> <steps_deg> <min> <max> <vmax> <amax> <enc_off> <enc_dir> <dir_inv> <deadband> <kp>` | `BOOT, IDLE, STOPPED` | 11 args; `max - min <= 720` (firmware preloads defaults from `config.h` on boot) |
| `CFG_SYS` | `<hb_timeout_ms> [ocp_ma]` | `BOOT, IDLE, STOPPED` | `hb_timeout_ms` `100..1000`; optional `ocp_ma` `200..10000` pushed to STM32 |
| `CFG_DONE` | none | `BOOT, IDLE, STOPPED` | Validates all 6 `CFG`s, syncs encoders, enters `IDLE` |
| `MOVE` | `<a1..a6> <speed_deg_s>` | `IDLE, STOPPED, MOVING` | Coordinated 6-axis move; emits `DONE <seq>` on finish |
| `JOG` | `<joint> <vel_deg_s>` | `IDLE, STOPPED, JOGGING` | Refresh `< 250 ms`; emits `EVT LIMIT <joint>` at soft limit |
| `STOP` | none | Always | Controlled halt holding position, enters `STOPPED` |
| `HOME` | `[joint]` | `IDLE, STOPPED` | Moves to `0.00°` at `30% vmax`; enters `HOMING`, emits `DONE <seq>` |
| `GRIPPER` | `<0..100>` | `IDLE, MOVING, JOGGING, STOPPED` | Drives `MG996R` on `D46` (`1000..2000 µs`) |
| `STEP_RAW` | `<joint> <steps>` | `BOOT, IDLE, STOPPED` | `|steps| <= 4000`; emits `CAL` |
| `RELEASE` | `<0..6>` | `IDLE, STOPPED` | `2` releases `J2` (`D39`); `1,3..6` or `0` releases shared `D34` group (`released_mask` sets bits `0,2,3,4,5`) |
| `ENGAGE` | `<0..6>` | `IDLE, STOPPED` | Syncs group encoders before re-enabling `D34`/`D39` |
| `GET_POS` | none | Non-`BOOT` | Immediate `POS` |
| `GET_STATUS` | none | Always | Immediate `STATUS` |
| `CLEAR_FAULT` | none | `FAULT` only | Re-checks `~FAULT`, `OC_ALERT`, NTCs, and encoders before entering `STOPPED` |
| `SET_SPEED` | `<0.01..1.00>` | Always | Scales velocity immediately |

---

## 3. Mega → Host Telemetry & Responses

* `READY <arm> <fw_version> <proto_version> <joints>*XX` (`1 Hz` in `BOOT`)
* `PONG <seq>*XX`
* `POS <j1..j6> <e1..e6>*XX` (`50 Hz`, `x` for failed encoder)
* `ENV <t1..t6> <c1..c6>*XX` (`20 Hz` TX, `25 Hz` NTC sampling, NTC °C to 1 decimal, STM32 shunt mA integer, `x` if open/short/stale)
* `LOSS <l1..l6>*XX` (`2 Hz` TX, unsigned cumulative per-joint lost/corrected microsteps since boot)
* `CTRL <a0..a5> <clutch> <grip> <op>*XX` (`50 Hz`, 6 raw 10-bit ADCs `[Delta1..3, Pitch, Roll, Scale]` + 3 active-HIGH pressed bits)
* `STATUS <state> <fault_code> <valid_mask> <released_mask> [text]*XX` (on change & `1 Hz`)
* `DONE <seq>*XX`, `EVT LIMIT <joint>*XX`, `CAL <joint> <steps> <before> <after>*XX`, `OK <seq> <VERB>*XX`, `ERR <seq> <code> <NAME> [detail]*XX`

### Unified Fault Codes (`STATUS`)
| Code | Name | Meaning |
| :---: | :--- | :--- |
| `0` | `NONE` | No active fault |
| `1` | `HEARTBEAT_TIMEOUT` | Missed `PING` beyond `hb_timeout_ms` |
| `2` | `LIMIT_EXCEEDED` | Joint outside soft limits |
| `3` | `LOST_STEPS` | `|planned - encoder| > 3.0°` |
| `4` | `EMERGENCY_STOP` | Hardware E-stop |
| `5` | `INVALID_COMMAND` | Reserved |
| `6` | `COMMUNICATION_ERROR` | `> 5` CRC errors in `1 s` |
| `7` | `CALIBRATION_ERROR` | Config / homing error |
| `8` | `DRIVER_FAULT` | `DRV8825` `~FAULT` (`D38, D40..D43`) LOW |
| `9` | `OVERTEMP` | Motor NTC (`A0..A5`) `>= 85.0 °C` |
| `10` | `OVERCURRENT` | STM32 `D2 OC_ALERT` or shunt mA limit exceeded |
| `11` | `ENCODER_FAULT` | `AS5600`/`TCA9548A` read failed during motion |

---

## 4. STM32F103C8T6 ↔ Mega `Serial1` (`115200` baud, CRC-8)
* **STM32 → Mega (`50 Hz`):** `I <c1> <c2> <c3> <c4> <c5> <c6>*XX` (mA per joint), `OCP <joint> <mA>*XX` (on trip, alongside `PB12` LOW → `D2 INT0`).
* **Mega → STM32:** `SET_OCP <j1..j6_mA>*XX`, `CLEAR_OCP*XX`, `PING*XX`.
