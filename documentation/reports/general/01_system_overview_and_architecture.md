# System Overview & Core Architecture

> **Purpose:** Give any reader — organization guests, mechatronics students, or professors — a complete big-picture understanding of what **Collarms** is, why it is designed this way, and how all of its hardware and software layers fit together.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **System** | Dual 6-DOF stepper-driven robotic arms working in one shared workspace |
| **Desktop Software** | Ubuntu PC app built with Python + PySide6 (dark UI, 60 FPS 3D Digital Twin) |
| **Safety & Planning** | Single `CommandGate`, analytical air-gap checker + ROS 2 / MoveIt 2 |
| **Controller Hardware** | 24 V PCB v2 (`arm_controller_24v`), one carrier board per arm |
| **Microcontrollers** | Dual-MCU per arm: **Arduino Mega 2560** + **STM32F103C8T6 Blue Pill** |
| **Communication** | Unified Protocol 2.1 (`250000` baud USB CDC, CRC-8) + `Serial1` (`115200` baud) |
| **Simulation Support** | Full built-in software simulator (`--fake`) with zero hardware needed |
| **Separate Reports** | Kinematics & Inverse Kinematics (IK) math are covered in separate dedicated reports |

> **[PHOTO PLACEHOLDER — `01_system_full_bench.jpg`]**
> - **What to capture:** Wide photo of both 6-DOF robotic arms facing each other on the bench, connected to the Ubuntu laptop running Collarms.
> - **Suggested caption:** *Figure 1 — The Collarms dual-arm workcell with both 6-DOF arms sharing a single coordinated workspace.*

---

## 1. Why Collarms Exists

Operating two robotic arms in the same space creates three hard engineering problems at once:

1. **Coordinated Control:** Two arms must move smoothly on their own or together without waiting blindly or deadlocking.
2. **Shared-Space Safety:** Either arm can enter the other arm's reach, so every command must be checked *before* motion begins and monitored continuously while moving.
3. **Observability & Maintainability:** Operators and researchers need live 3D feedback, electrical/thermal health tracking, repeatable teaching, and a safe way to test programs without risking physical hardware.

Collarms solves all three inside one unified desktop application paired with deterministic, dual-microcontroller electronics.

---

## 2. System Block Diagram

```mermaid
flowchart TB
    subgraph PC["Ubuntu PC (The Brain)"]
        UI["PySide6 Desktop UI (6 Mode Tabs + 3D Twin + Terminals)"]
        GATE["CommandGate (Single Safety Chokepoint)"]
        CORE["Core Services (Program Runner, Delta Teleop, Kinematics/IK*, SQLite Telemetry)"]
        ROS["ROS 2 + MoveIt 2 (Collision Monitor + Optional RViz2)"]
        UI --> CORE
        CORE --> GATE
        UI --> GATE
        ROS <-->|"joint_states / safety_state"| GATE
    end

    subgraph ARMA["Arm A Hardware (24 V PCB v2)"]
        MEGA_A["Arduino Mega 2560 (Timer1 Stepper Engine + Encoders + NTC + Delta-Pen)"]
        STM_A["STM32 Blue Pill (6-Ch Shunt Current + Fast OCP)"]
        ACT_A["6 Steppers (J2 TB6600, J1/J3-J6 DRV8825) + AS5600 + MG996R Gripper"]
        MEGA_A <-->|"Serial1 115200 CRC-8 + OC_ALERT"| STM_A
        MEGA_A --> ACT_A
    end

    subgraph ARMB["Arm B Hardware (24 V PCB v2)"]
        MEGA_B["Arduino Mega 2560 (Timer1 Stepper Engine + Encoders + NTC + Delta-Pen)"]
        STM_B["STM32 Blue Pill (6-Ch Shunt Current + Fast OCP)"]
        ACT_B["6 Steppers (J2 TB6600, J1/J3-J6 DRV8825) + AS5600 + MG996R Gripper"]
        MEGA_B <-->|"Serial1 115200 CRC-8 + OC_ALERT"| STM_B
        MEGA_B --> ACT_B
    end

    GATE <-->|"USB CDC 250000 baud (Protocol 2.1, CRC-8)"| MEGA_A
    GATE <-->|"USB CDC 250000 baud (Protocol 2.1, CRC-8)"| MEGA_B
```

*\*Note: Kinematics and Inverse Kinematics (`app/core/kinematics.py`) act as a modular calculation service called by Cartesian jog, Delta-Pen teleoperation, and path planning. Their mathematical derivation is documented separately.*

> **[PHOTO PLACEHOLDER — `01_main_window_overview.png`]**
> - **What to capture:** Full-screen screenshot of Collarms in Simulation Mode (`--fake`) showing the Top Toolbar, 3D Digital Twin (left), mode tabs (right), and Quad Terminals (bottom).
> - **Suggested caption:** *Figure 2 — The Collarms desktop interface unifying live 3D visualization, control tabs, safety status, and raw serial telemetry.*

---

## 3. The 7 Core Design Principles

Understanding these seven ideas unlocks the entire repository:

1. **Brain / Muscle Separation**
   - The **Ubuntu PC ("Brain")** handles planning, safety prediction, collision checks, program sequencing, 3D rendering, and long-term data storage.
   - Each **PCB v2 Controller ("Muscle")** handles deterministic microsecond stepper pulses, encoder polling, temperature/current sensing, and autonomous emergency shutdowns.
   - *Why it matters:* Heavy math never interferes with smooth motor pulse timing, and PC-side features can evolve without reflashing firmware.

2. **One Safety Chokepoint (`CommandGate`)**
   - Every move command — from sliders, step buttons, Cartesian jog, Delta-Pen styluses, automated programs, homing, or the terminal — passes through `CommandGate` (`app/core/gate.py`).
   - No UI widget or background loop talks directly to the USB serial port.

3. **Shared World Coordinate Frame `(0, 0, 0)`**
   - The world origin sits at the exact **midpoint on the table surface between Arm A and Arm B**.
   - In the live URDF and `CollisionCalculator` (`app/core/ros_client.py`), Arm A is mounted at `x = -600 mm` facing `+X` (`yaw = 0°`), and Arm B is mounted at `x = +600 mm` facing `-X` (`yaw = 180°`) — `1.2 m` apart facing each other.
   - *(Note: The editable template `app/config/arms.yaml.template` still carries a placeholder comment of `-250 mm`; runtime collision math follows `robot.urdf` at `±600 mm`.)*

4. **Teach in Joint Angles, Visualize in 3D**
   - Saved points store **actual joint angles (`J1–J6`)** read from magnetic encoders rather than relying only on `XYZ` coordinates.
   - Both the 3D Digital Twin and UI readouts prioritize encoder feedback (`encoder_angles_deg`) so what you see on screen matches physical arm posture.

5. **Surface-to-Surface Air-Gap Safety Zones**
   - Instead of checking only if bone centerlines touch, Collarms subtracts both link radii (`47.5 mm × 2 = 95.0 mm`) from centerline distance to estimate the real **surface air gap** between the arms:
     - **SAFE (`Far`)**: `> 150 mm` → normal speed (`1.0×`)
     - **CLOSE**: `90 – 150 mm` → automatic slowdown (`0.6×`)
     - **DANGER**: `50 – 90 mm` → slowdown (`0.8×`) + operator confirmation popup
     - **STOP (`Collided!`)**: `≤ 50 mm` → blocked / immediate halt + latched E-Stop

6. **Real vs. Simulation Parity**
   - A common link interface (`BaseArmLink`) lets Collarms run either against real USB Arduinos (`SerialArmLink`) or a built-in coordinated physics/telemetry simulator (`FakeArmLink`).
   - Switching to **Real Operation** in the *Options* tab enforces strict **Protocol 2.1** verification and never silently falls back to fake motion if hardware disconnects.

7. **Passive Dual Delta-Pen Teleoperation**
   - Each arm has an optional passive (unpowered) handheld Delta-Pen controller wired directly into its Mega board (`A8–A13` + 3 push buttons). Operators can guide either arm physically in real time with a **Clutch** button for comfortable re-anchoring and a **Gripper** toggle.

> **[PHOTO PLACEHOLDER — `01_pcb_v2_and_arms_diagram.jpg`]**
> - **What to capture:** Side-by-side photo of one 24 V PCB v2 carrier board (with Mega 2560 and STM32 Blue Pill mounted) next to a labeled arm joint or workcell origin tape mark.
> - **Suggested caption:** *Figure 3 — One dual-MCU PCB v2 controller drives all six joints, sensors, gripper servo, and Delta-Pen inputs for its arm.*

---

## 4. High-Level Repository Map

| Folder | Role |
| :--- | :--- |
| `app/core/` | Pure-Python headless backend (zero Qt imports) — safe to test or reuse with another UI |
| `app/ui/` | PySide6 desktop interface (main window, 6 mode tabs, 3D twin, terminals, dialogs) |
| `arduino_firmware/` | Dual-MCU firmware (`mega_arm/`, `stm32_current_monitor/`), Protocol 2.1 spec, unit tests |
| `ros2_ws/` | ROS 2 packages (`arm_description`, `arm_moveit_config`, `arm_collision_monitor`, `arm_bringup`) |
| `packaging/` & `scripts/` | One-command Ubuntu installer, desktop launcher, and standalone Arduino simulator |
| `tests/` | Automated headless Python & Qt UI verification suite (`./run_tests.sh`) |

---

## 5. Where to Read Next

- Continue with [02 — Application Shell & Operator UI](./02_application_shell_and_operator_ui.md) to tour the desktop screen.
- Continue with [03 — Safety & Communication Overview](./03_safety_and_communication_overview.md) to see how commands travel safely from click to motor.
- Jump to any tab or subsystem report via the [Master Index](../README.md).

---

## Quick Glossary

- **6-DOF:** Six Degrees of Freedom — a robotic arm with 6 independently controlled joints (`J1–J6`).
- **Digital Twin:** A live 3D virtual model that mirrors the physical robot's exact angles in real time.
- **URDF:** Unified Robot Description Format — an XML file describing a robot's links, joints, limits, and 3D meshes.
- **Closed-Loop Feedback:** Using real sensors (magnetic encoders) to verify and correct the motor's actual position rather than assuming every step succeeded.
- **CRC-8:** A compact error-detection checksum appended to every serial message so garbled bytes are rejected immediately.
