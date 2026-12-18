# Subsystem Report 8 — CommandGate & Predictive Safety

> **Purpose:** Explain the single software chokepoint (`CommandGate`) that screens every single motion command in Collarms — blocking collisions *before* they happen, scaling speed dynamically in tight zones, and managing E-Stop latches and terminal logging.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Source File** | `app/core/gate.py` (`CommandGate`, `SafetyState`, `TerminalStreamRouter`) |
| **Design Rule** | Zero Qt imports — pure Python; **no UI or script may bypass it** |
| **Safety States** | `SAFE`, `CLOSE`, `DANGER`, `SLOW` (recovery), `STOP` |
| **Default Joint Limits** | `J1: ±200°`, `J2: −30..200°`, `J3: −120..150°`, `J4: ±200°`, `J5: ±170°`, `J6: ±200°` |
| **Trajectory Sweep** | Adaptive intermediate checks roughly every `~10°` along a move |

---

## 1. Why One Single Chokepoint?

In complex robotics apps, motion comes from everywhere: sliders, `−`/`+` buttons, `Go to` boxes, Cartesian jog, Delta-Pen styluses, automated programs, homing buttons, and CLI terminals. If each screen talked to the serial port directly, one forgotten safety check could cause a crash.

Collarms routes **all** commands through **`CommandGate`**:

```mermaid
flowchart LR
    S1["Manual Jog Sliders / Buttons / Go-To"] --> G["CommandGate"]
    S2["Cartesian Jog & Symmetric Mirror"] --> G
    S3["Delta-Pen Teleoperation"] --> G
    S4["ProgramRunner (Teach/Run)"] --> G
    S5["Toolbar Home Buttons"] --> G
    S6["Quad Terminal CLI"] --> G

    G --> V["1. check_move_viability()"]
    V -->|"Reject"| LOG["Log Alert + Block Move"]
    V -->|"Approve"| SUB["2. submit_command() (Speed Scaling)"]
    SUB --> LINK["Arm A / Arm B Link"]
```

---

## 2. What `check_move_viability()` Checks Before Any Move Starts

Every outgoing move passes a multi-step pre-flight checklist:

1. **E-Stop Check:** Is the Emergency Stop latch engaged? If yes, reject immediately.
2. **Active `STOP` Latch:** Are the arms currently in a collision `STOP` state?
3. **Finite & In-Bounds Angles:** Rejects `NaN`/`Inf` values or targets outside each joint's configured limits.
4. **In-Flight Target Merging:** Combines partial updates (`targets_dict`) with where the arm is *currently heading* so fast consecutive commands never create blind spots.
5. **Adaptive Swept Path Check (`~10°` steps):** Instead of checking only the destination, sweeps intermediate waypoints between start and finish against **both** the partner arm's current pose *and* its active target pose.
6. **Homing Clearance:** Checks `HomeCommand` trajectories before sending an arm home.
7. **Symmetric Mirror Pre-Check:** In Symmetric Movement mode, validates the **follower** arm *before* letting the leader arm move.

---

## 3. Safety State Machine & Live Speed Scaling

`CommandGate.set_safety_state()` updates each arm link's **`speed_scale` in real time**, meaning even an already-moving arm slows down immediately as it gets closer to the other arm:

```mermaid
stateDiagram-v2
    [*] --> SAFE
    SAFE --> CLOSE: Air gap 90-150 mm (0.6x speed)
    CLOSE --> SAFE: Air gap > 150 mm (1.0x speed)
    CLOSE --> DANGER: Air gap 50-90 mm (0.8x speed)
    DANGER --> CLOSE: Air gap 90-150 mm
    DANGER --> STOP: Air gap <= 50 mm or MoveIt2 COLLISION
    CLOSE --> STOP: Sudden entry <= 50 mm
    SAFE --> STOP: MoveIt2 COLLISION / Fault
    STOP --> SLOW: Operator clears E-Stop (recovery scaling)
    SLOW --> SAFE: Arms separate > 150 mm
```

- **Auto E-Stop on Collision:** Entering `STOP` automatically engages the E-Stop latch in `CommandGate`.
- **Metadata Preservation:** When scaling speed on a `MoveJointsCommand`, `CommandGate` preserves `speed_pct`, `targets_dict`, sequence ID, and `quiet` flags cleanly via `dataclasses.replace`.

> **[PHOTO PLACEHOLDER — `sub_08_collision_popup_and_log.png`]**
> - **What to capture:** Screenshot showing a Predictive Guard collision warning dialog (or Danger confirmation popup) alongside the `SYSTEM_SAFETY` terminal message explaining why the move was blocked.
> - **Suggested caption:** *Figure 1 — CommandGate blocking an unsafe move before dispatch and logging the exact reason to the Safety terminal channel.*

---

## 4. Expert Mode Permissions Matrix

Toggled in [Options → Safety Options](./06_tab_options.md), Expert Mode keeps **core safety intact** while reducing friction for experienced operators:

| Capability | OFF (Standard) | ON (Expert Capability Enabled) |
| :--- | :--- | :--- |
| **Live Slider Drag (`25 Hz`)** | Move sent on mouse release | Continuous `25 Hz` motion while dragging, clamped at non-STOP edge |
| **Skip Danger Zone Popups (`50–90 mm`)** | Confirmation modal shown | Allowed smoothly at `0.8×` speed without modal click |
| **Suppress Blocking Warning Popups** | Warning modal shown on block | Modal silenced — **STOP blocking stays enforced** if Predictive Guard is ON |

---

## 5. `TerminalStreamRouter` (Four-Channel Log Hub)

Built right inside `app/core/gate.py`, `TerminalStreamRouter` maintains thread-safe ring buffers (`500` lines each by default) feeding the bottom Quad Terminals:
- `PROTOCOL` — raw TX/RX frames
- `ENCODER` — AS5600 feedback streams
- `TEMP_PWR` — electrical/thermal readings
- `SYSTEM_SAFETY` — E-Stop latches, collision zone shifts, gate rejections

---

## Quick Glossary

- **Chokepoint Architecture:** Routing every request through one central gatekeeper so safety rules can never be skipped.
- **Swept Path Check:** Testing points *along* the path from start to goal, not only the final endpoint.
- **In-Flight Target:** The destination an arm is currently traveling toward while still mid-move.
- **Latching E-Stop:** A safety stop that stays locked even after the trigger disappears, requiring deliberate human reset.
