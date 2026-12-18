# Safety & Communication Overview

> **Purpose:** Explain how Collarms keeps two strong robotic arms safe in a shared space and give a single big-picture map of every communication bus connecting the operator's click to physical motor motion.

---

## At a Glance

| Layer | Mechanism | Response Time / Rate |
| :--- | :--- | :--- |
| **1. Operator Layer** | Confirmation popups & latched E-Stop button | Human-paced |
| **2. PC Safety Layer** | `CommandGate` predictive checks + swept path test | Before every move starts |
| **3. Shared-Space Layer** | Analytical surface air gap + MoveIt 2 mesh check | `50 Hz` analytical / `10 Hz` MoveIt 2 |
| **4. Serial Watchdog** | `PING`/`PONG` dead-man heartbeat (Protocol 2.1) | `50 ms` ping / `150 ms` timeout |
| **5. Firmware Layer** | Lost-step, soft-limit, `~FAULT`, & NTC overtemp checks | `100 Hz` encoder / `25 Hz` NTC |
| **6. Hardware Layer** | STM32 `0.2 Ω` shunt overcurrent latch (`PB12 → D2`) | `~1 ms` trip latency |

---

## 1. Defense-in-Depth Safety Model

No single software check is ever trusted alone. If a laptop crashes, a USB cable is unplugged, or a motor stalls against an obstacle, a lower layer independently stops the arm.

```mermaid
flowchart TB
    L1["Layer 1: Operator UI (E-Stop Latch, Danger Prompts, Expert Boundaries)"]
    L2["Layer 2: CommandGate (Limits, In-Flight Merge, Swept Path, Mirror Pre-Check)"]
    L3["Layer 3: Inter-Arm Collision (Air-Gap Zones + ROS 2 MoveIt 2 Mesh Check)"]
    L4["Layer 4: Protocol 2.1 Watchdog (CRC-8 + 150 ms Missed-Heartbeat Stop)"]
    L5["Layer 5: Mega Firmware (Soft Limits, Lost Steps > 3 deg, NTC >= 85 C, ~FAULT)"]
    L6["Layer 6: STM32 Hardware Trip (Shunt Current OCP -> D2 INT0 ~1 ms)"]

    L1 --> L2 --> L3 --> L4 --> L5 --> L6
```

### Surface-to-Surface Air-Gap Zones

Collarms converts 3D centerline distance between Arm A and Arm B links into real **surface air gap** (subtracting `95.0 mm` total link diameter):

| Zone | Top-Bar Label | Air Gap | Speed Scale | System Response |
| :--- | :--- | :--- | :--- | :--- |
| **SAFE** | `Far` | `> 150 mm` | `1.0×` | Full commanded speed |
| **CLOSE** | `Close` | `90 – 150 mm` | `0.6×` | Automatic slowdown applied to new & active moves |
| **DANGER** | `Danger` | `50 – 90 mm` | `0.8×` | Slowdown + confirmation popup before starting |
| **STOP** | `Collided!` | `≤ 50 mm` | `0.0×` | Blocked before start; active entry latches E-Stop |

*(Note: Speed scaling updates live even while a move is already running, so arms slow down dynamically as they approach each other.)*

---

## 2. Life of a Single Move Command

This sequence shows what happens when an operator asks Arm A to move to a new angle — from button click to updated 3D twin:

```mermaid
sequenceDiagram
    participant Op as Operator / Tab
    participant Gate as CommandGate
    participant Col as Collision Check (Air-Gap + ROS 2)
    participant Link as SerialArmLink (USB CDC)
    participant Mega as Arduino Mega 2560
    participant STM as STM32 Blue Pill
    participant UI as 3D Twin & Monitor

    Op->>Gate: Request move (e.g. MoveJointsCommand)
    Gate->>Col: Check target & swept ~10 deg path vs. Arm B
    Col-->>Gate: SAFE / CLOSE / DANGER / STOP + min_dist
    alt Blocked (E-Stop, limit, or STOP)
        Gate-->>Op: Reject + log to SYSTEM_SAFETY terminal
    else Approved
        Gate->>Link: Send CRC-8 frame (#seq MOVE ...)
        Link->>Mega: USB CDC 250000 baud
        Mega->>Mega: Timer1 10 kHz steps + 100 Hz AS5600 check
        STM-->>Mega: 50 Hz shunt current (or ~1 ms OC_ALERT)
        Mega-->>Link: 50 Hz POS + 20 Hz ENV + DONE #seq
        Link-->>UI: BridgeSignals update 3D Twin, graphs & badges
    end
```

---

## 3. The Four Communication Buses

Collarms uses four separate buses, each chosen to fit the speed, reliability, and electrical needs of the link:

| Bus | Endpoints | Speed / Format | What Travels Over It |
| :--- | :--- | :--- | :--- |
| **1. USB CDC Serial** | Ubuntu PC ↔ Mega A / B | `250000` baud, ASCII + **CRC-8** (Protocol 2.1) | Motion commands, homing, gripper, `PING`/`PONG`, `POS`, `ENV`, `CTRL`, `LOSS`, `STATUS` |
| **2. UART `Serial1`** | Mega ↔ STM32 Blue Pill | `115200` baud, ASCII + **CRC-8** (plus `PB12 → D2` wire) | 50 Hz 6-channel motor currents (`I`), instant overcurrent trip (`OCP`), threshold config |
| **3. I2C (`400 kHz`)** | Mega ↔ `TCA9548A` → `6× AS5600` | Binary register reads via `0x70` mux | Magnetic encoder shaft angles (`100 Hz` polling per arm, multi-turn unwrapping) |
| **4. ROS 2 Topics/Services** | Desktop App ↔ `move_group` / `collision_monitor` / RViz2 | DDS middleware (local PC) | `/joint_states`, `/safety_state`, `/min_distance`, `/check_state_validity` |

> **[PHOTO PLACEHOLDER — `03_estop_and_collision_states.png`]**
> - **What to capture:** Side-by-side or composite screenshot showing the red `E-STOP ENGAGED (CLICK TO CLEAR)` toolbar state alongside a `Danger` or `Close` collision warning badge/popup.
> - **Suggested caption:** *Figure 1 — Operator-visible safety latches: collision STOP automatically engages E-Stop and halts both arms until cleared.*

> **[PHOTO PLACEHOLDER — `03_usb_and_wiring_overview.jpg`]**
> - **What to capture:** Photo of the two USB cables linking the Ubuntu laptop to PCB v2 Arm A and Arm B, highlighting the separated 24 V power feed and logic/sensor cables.
> - **Suggested caption:** *Figure 2 — Dual USB CDC links separate PC-side control from isolated 24 V motor power and dual-MCU protection on each arm.*

---

## 4. What Happens When Something Fails?

| Failure Event | Immediate Response | Recovery |
| :--- | :--- | :--- |
| **PC freezes or USB unplugs** | Mega watchdog fires after `150 ms` (`FAULT 1`) and holds motors safely | Reconnect, re-establish `PING`, clear fault |
| **Corrupted serial cable noise** | Bad CRC-8 lines rejected; `> 5` bad lines/s triggers `FAULT 6` | Fix cabling/EMI, resend `CLEAR_FAULT` |
| **Arm hits obstacle / misses steps** | `|planned - encoder| > 3.0°` raises `FAULT 3` (`LOST_STEPS`) | Clear obstruction, inspect, re-home |
| **Motor overheats** | NTC thermistor `≥ 85.0 °C` (5 consecutive reads) raises `FAULT 9` | Let motor cool down before clearing |
| **Short circuit / motor stall spike** | STM32 trips `PB12 → D2` in `~1 ms` (`FAULT 10`) | Remove fault, power/fault check, clear |
| **Real mode selected without Arduino** | Collarms reports disconnected error clearly — **never silently switches to Sim** | Plug in/select port and click *Reconnect Real Hardware* |

---

## 5. Deep-Dive Reports

- [CommandGate & Predictive Safety](../specific/08_command_gate_and_predictive_safety.md)
- [Unified Protocol 2.1 & Serial Links](../specific/09_protocol_2_1_and_serial_links.md)
- [Dual-MCU Firmware & PCB v2 Hardware](../specific/10_dual_mcu_firmware_and_pcb_v2_hardware.md)
- [3D Digital Twin & ROS 2 / MoveIt 2](../specific/07_3d_digital_twin_and_ros2_moveit2.md)

---

## Quick Glossary

- **Dead-Man Watchdog:** A countdown timer that stops the robot automatically if the PC stops saying "I'm still alive" (`PING`).
- **Overcurrent Protection (OCP):** Fast hardware/firmware cutoff that prevents excessive amps from burning motor drivers or wiring.
- **Defense in Depth:** Layering independent safety checks (software, network, firmware, hardware) so no single failure causes harm.
- **Idempotency:** Sending the same numbered command twice (e.g., after a retry) only executes it once.
