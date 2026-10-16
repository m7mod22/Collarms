# Dual Robotic Arm System - Serial Communication Protocol

This document defines the official serial communication protocol between the Ubuntu laptop (`app/core/arm_link.py` via `protocol.py`) and the Arduino Mega microcontrollers driving the stepper motors and AS5600 magnetic encoders.

---

## 1. Physical & Transport Layer

* **Interface**: USB Serial (CDC ACM), full duplex.
* **Baud Rate**: `115200` baud.
* **Framing**: `8` data bits, `no` parity, `1` stop bit (`8N1`).
* **Line Termination**: ASCII newline (`\n` or `\r\n`). Lines are trimmed of whitespace.
* **Buffer Strategy**: Non-blocking line parser on Arduino with a 128-byte RX ring buffer.

---

## 2. Core Safety & Architectural Principles

1. **Brain / Muscle Split**:
   * The Arduino Mega is a command executor and sensor reporter only.
   * It never plans trajectories, solves kinematics, or makes autonomous high-level decisions.
   * Points and programs are stored only on the laptop.
2. **Dead-Man Heartbeat**:
   * The laptop's control thread sends a `PING <seq>` command every **50 ms**.
   * If the Arduino does not receive a `PING` within **150 ms** (configurable via `arms.yaml`), the firmware autonomously decelerates all steppers to a full stop and enters `FAULT (HEARTBEAT_TIMEOUT)`.
3. **Controlled Stop, Never Auto-Home**:
   * On any fault, collision alarm, limit hit, or `STOP` command, the motors decelerate safely and **hold their current position**.
   * The firmware **never** returns to home automatically, as that could cause a mechanical collision with the second arm.
4. **Position Correction with Deadband**:
   * Steppers are open-loop position devices.
   * AS5600 magnetic encoders monitor for lost steps and mechanical backlash.
   * Proportional compensation with a deadband (e.g. `±0.5°`) is applied when not in high-speed motion, without a noisy full PID loop.

---

## 3. Host-to-Arduino Commands (Laptop -> Mega)

All commands are single-line ASCII strings starting with a command verb:

| Command | Arguments | Description | Example |
| :--- | :--- | :--- | :--- |
| `PING` | `<seq>` | Heartbeat message. Resets watchdog. | `PING 1042` |
| `MOVE` | `<j1> <j2> <j3> <j4> <j5> <j6> [speed]` | Move all joints to target angles (degrees) at target speed (deg/s). | `MOVE 0.00 45.00 -90.00 0.00 30.00 0.00 35.0` |
| `JOG` | `<joint_id> <velocity>` | Continuous velocity jog on joint (1-6) in deg/s. Velocity 0 halts jog. | `JOG 2 15.0` |
| `STOP` | *None* | Immediate controlled deceleration to full stop; holds position. | `STOP` |
| `HOME` | `[joint_id]` | Home specified joint (1-6) or all joints (`0` or omitted). | `HOME 1` or `HOME` |
| `GRIPPER` | `<position>` | Set gripper position (0 = fully closed, 100 = fully open). | `GRIPPER 100` |
| `GET_POS` | *None* | Request current joint positions (stepper count and encoder). | `GET_POS` |
| `GET_STATUS` | *None* | Request current operational state and fault codes. | `GET_STATUS` |
| `CLEAR_FAULT`| *None* | Clear current fault condition after operator deliberate reset. | `CLEAR_FAULT` |
| `SET_SPEED` | `<scale>` | Dynamic speed scaling multiplier (0.1 to 1.0) applied to motion. | `SET_SPEED 0.3` |

---

## 4. Arduino-to-Host Responses & Telemetry (Mega -> Laptop)

Every command returns an acknowledgment or error, and telemetry is reported either periodically (50 Hz) or on request:

### 4.1 Heartbeat Response
```text
PONG <seq>
```
* Returned immediately upon receiving `PING <seq>`. Allows laptop to measure round-trip latency.

### 4.2 Position Report (`POS`)
```text
POS <j1> <j2> <j3> <j4> <j5> <j6> [e1 e2 e3 e4 e5 e6]
```
* `j1`..`j6`: Current stepper position in degrees.
* `e1`..`e6`: (Optional) Current AS5600 encoder measured angles in degrees.
* Example: `POS 0.00 45.02 -89.98 0.00 30.01 0.00 0.05 44.95 -90.10 0.00 29.90 0.00`

### 4.3 Status Report (`STATUS`)
```text
STATUS <state> <fault_code> [message]
```
* **States**:
  * `IDLE`: Stationary, ready for commands.
  * `MOVING`: Executing coordinated trajectory.
  * `JOGGING`: Running under continuous velocity jog.
  * `HOMING`: Joint homing routine in progress.
  * `FAULT`: Stopped due to fault/timeout; requires `CLEAR_FAULT`.
  * `STOPPED`: Stopped by `STOP` command or gate; motors holding.
* **Fault Codes**:
  * `0`: `NONE` (No fault)
  * `1`: `HEARTBEAT_TIMEOUT` (Host missed ping > 150 ms)
  * `2`: `LIMIT_EXCEEDED` (Soft or hard limit triggered)
  * `3`: `LOST_STEPS` (Encoder delta exceeded step tolerance)
  * `4`: `EMERGENCY_STOP` (E-stop command or hardware pin)
  * `5`: `INVALID_COMMAND` (Syntax or range error)
  * `6`: `COMMUNICATION_ERROR` (Framing/parity/CRC error)

### 4.4 Command Acknowledgment & Errors
```text
OK [COMMAND_NAME]
```
```text
ERR <error_code> <message>
```
* Examples:
  * `OK MOVE`
  * `OK STOP`
  * `ERR 5 Missing joint arguments in MOVE`

---

## 5. Typical Transaction Flow

```
Laptop (arm_link.py)                       Arduino Mega (arm_a.ino)
      |                                              |
      |--------------- PING 101 -------------------->|  (Watchdog reset)
      |<-------------- PONG 101 ---------------------|
      |                                              |
      |--- MOVE 0.0 30.0 -45.0 0.0 15.0 0.0 25.0 --->|  (Trajectory start)
      |<-------------- OK MOVE ----------------------|
      |<-- POS 0.0 5.1 -7.6 0.0 2.5 0.0 ------------|  (Telemetry update)
      |<-- POS 0.0 15.2 -22.5 0.0 7.5 0.0 ----------|
      |                                              |
      |--------------- PING 102 -------------------->|
      |<-------------- PONG 102 ---------------------|
      |                                              |
      |<-- STATUS IDLE 0 Target reached ------------|
```
