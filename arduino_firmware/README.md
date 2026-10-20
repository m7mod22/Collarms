# Dual Robotic Arm System - Serial Communication Protocol & Firmware (v2.0)

This document defines the official serial communication protocol between the Ubuntu laptop (`app/core/arm_link.py` via `protocol.py`) and the Arduino Mega microcontrollers driving the DRV8825 stepper motors and AS5600 magnetic encoders.

---

## 1. Physical & Transport Layer

* **Interface**: USB Serial (CDC ACM), full duplex.
* **Baud Rate**: `250000` baud (supports 50 Hz high-rate encoder and 10 Hz environmental telemetry simultaneously).
* **Framing**: `8` data bits, `no` parity, `1` stop bit (`8N1`).
* **Line Termination**: ASCII newline (`\n` or `\r\n`). Lines are trimmed of whitespace.
* **Buffer Strategy**: Non-blocking line parser on Arduino with a 128-byte RX ring buffer.

---

## 2. Core Safety & Architectural Principles

1. **Brain / Muscle Split**:
   * The Arduino Mega is a command executor and sensor reporter only.
   * It never plans Cartesian trajectories, solves inverse kinematics, or makes autonomous high-level decisions.
   * Points and programs are stored exclusively on the laptop.
2. **Dead-Man Heartbeat**:
   * The laptop's control thread sends a `PING <seq>` command every **50 ms**.
   * If the Arduino does not receive a `PING` within **150 ms**, the firmware autonomously decelerates all steppers to a full stop and enters `FAULT (HEARTBEAT_TIMEOUT)`.
3. **Controlled Stop, Never Auto-Home**:
   * On any fault, collision alarm, limit hit, or `STOP` command, the motors decelerate safely and **hold their current position**.
   * The firmware **never** returns to home automatically, as that could cause a mechanical collision with the second arm.
4. **Coordinated Multi-Axis `MoveJ`**:
   * When commanding multiple joints (e.g. `MOVE 17 J1=90 J3=-20 V=50`), the firmware calculates the axis requiring the longest duration at its individual max speed.
   * All other moving axes have their speed and acceleration scaled down so that all joints start, cruise, decelerate, and reach the target simultaneously.
5. **AS5600 12-Bit Encoders & TCA9548A Multiplexer**:
   * All 6 AS5600 encoders share I2C address `0x36` and are addressed via a TCA9548A switch (`0x70`).
   * Software unwraps the 12-bit counts across the $4095 \leftrightarrow 0$ rollover boundary.
   * Wire timeout is set to 3 ms (`Wire.setWireTimeout(3000, true)`) to prevent bus lockup from stepper EMI.
6. **Settling Deadband & Lost Steps Detection**:
   * Steppers are open-loop position devices.
   * After the step profile completes, a **150 ms settling window** allows inertia and belt elasticity to damp.
   * If the final settled position is within $\pm 0.5^\circ$, the move is confirmed as `ACHIEVED`.
   * If following error exceeds $3.0^\circ$ during motion, the firmware triggers `FAULT LOST_STEPS`.

---

## 3. Host-to-Arduino Commands (Top Terminal)

All commands are single-line ASCII strings starting with a command verb and carrying an incrementing sequence ID:

| Command | Arguments | Description | Example |
| :--- | :--- | :--- | :--- |
| `PING` | `<seq>` | Heartbeat message. Resets watchdog timer. | `PING 1042` |
| `MOVE` | `<seq> [J1=..] [J2=..] ... [V=..]` | Coordinated multi-joint move (`MoveJ`). Emits `ACK` then `ACHIEVED`. | `MOVE 17 J1=90.0 J3=-20.0 V=50` |
| `MOVE_Q`| `<seq> [J1=..] [J2=..] ... [V=..]` | Quiet move for Expert Mode live slider dragging (omits `ACHIEVED`). | `MOVE_Q 18 J1=91.2 V=80` |
| `STOP` | *None* | Immediate controlled deceleration to full stop; holds position. | `STOP` |
| `CONFIG` | `<seq> J<id> zero=<cnt> counts_deg=<val> steps_deg=<val> min=<val> max=<val>` | Sets runtime joint calibration without reflashing. | `CONFIG 1 J1 zero=1482 counts_deg=11.38 steps_deg=44.44` |
| `SET_ZERO` | `<seq> <joint_id>` | Sets current encoder reading as joint zero ($0^\circ$). $0$ zeroes all. | `SET_ZERO 2 1` |
| `CLEAR_FAULT` | `<seq>` | Clear current fault condition after operator deliberate reset. | `CLEAR_FAULT 3` |
| `GRIPPER` | `<seq> <position>` | Set gripper position ($0$ = fully closed, $100$ = fully open). | `GRIPPER 4 100` |

---

## 4. Arduino-to-Host Responses & Telemetry

### 4.1 Top Terminal Responses
* **Acknowledgment**:
  ```text
  ACK <seq>
  ```
* **Completion Confirmation**:
  ```text
  ACHIEVED <seq>
  ```
* **Fault Notification**:
  ```text
  FAULT <seq> J<joint_id> <REASON>
  ```
  Reasons: `LOST_STEPS`, `LIMIT_EXCEEDED`, `HEARTBEAT_TIMEOUT`, `DRIVER_FAULT`, `OVERTEMP`, `OVERCURRENT`.

### 4.2 Bottom Terminal Streams
* **Joint Position Telemetry (50 Hz)**:
  ```text
  POS <seq> <s1> <s2> <s3> <s4> <s5> <s6> <e1> <e2> <e3> <e4> <e5> <e6>
  ```
  `s1..s6`: Stepper position in degrees.
  `e1..e6`: AS5600 encoder measured angles in degrees.
* **Environmental Telemetry (10 Hz)**:
  ```text
  ENV <seq> <t1> <t2> <t3> <t4> <t5> <t6> <c1> <c2> <c3> <c4> <c5> <c6>
  ```
  `t1..t6`: Joint temperatures in degrees Celsius.
  `c1..c6`: Joint motor currents in milliamperes ($\text{mA}$).
