# Tab Report 2 — Manual Jog

> **Purpose:** Give operators direct, hands-on control over both robotic arms — either on-screen via sliders/buttons (**Direct manual jog**) or physically in 3D space using two passive handheld controllers (**Delta Teleop**).

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Tab Name** | `Manual jog` |
| **Sub-Tabs** | `Direct manual jog` and `Delta Teleop` |
| **UI Sources** | `app/ui/modes/manual_mode.py`, `app/ui/widgets/jog_panel.py`, `app/ui/widgets/delta_teleop_panel.py` |
| **Backend Engines** | `app/core/gate.py` (`CommandGate`), `app/core/teleop.py` (`DualDeltaTeleopController`) |
| **IK Note** | Cartesian jog and Delta-Pen translation call the separate Kinematics/IK service (covered in separate IK reports) |

---

## 1. Sub-Tab 1 — `Direct manual jog`

Provides two identical, independent control panels — one for **Arm A** and one for **Arm B** — each enforcing the arm's **Jog Speed bar** (safe default: **`25%`**, range `1–100%`) so no click or drag ever launches a joint at unsafe speed.

### Joint Control Controls (Per Arm)

- **`🏠 Home ARM_A` / `Home ARM_B`:** Moves that arm back to `0°` through `CommandGate`.
- **Per-Joint Row (`J1–J6`):**
  - **Slider** matching joint limits (`J1: ±200°`, `J2: −30° to +200°`, `J3: −120° to +150°`, `J4: ±200°`, `J5: ±170°`, `J6: ±200°`).
  - **`−` / `+` step buttons** with configurable step size (`0.1° – 90.0°`).
  - **Numeric `Go to` input + button** to send an exact target angle.
  - **Live angle readout** synced to actual **encoder feedback** from *any* motion source (homing, manual jog, running program, or terminal commands).

### Cartesian Jog & Collaboration Modes

- **Cartesian Jog (`End Effector`):** `−X/+X`, `−Y/+Y`, `−Z/+Z`, and `−Rx/+Rx` buttons with configurable step (`0.5 – 50.0 mm`) and speed (`5.0 – 200.0`). *Uses the external Kinematics/IK solver to convert requested direction into joint targets before sending through `CommandGate`.*
- **`Symmetric Movement` Toggle:** Mirrors commanded angles from one arm to the paired arm so both arms can perform coordinated mirrored motions during demos (with the follower arm checked for collisions *before* the leader moves).

### Normal vs. Expert Live Slider Drag

- **Normal Mode (Default):** Moving a slider previews the pose; releasing the mouse submits a single guarded move (`_submit_guarded_move()`). If **Predictive Guard** predicts a `STOP`, a warning popup blocks the move and snaps the slider back; if it predicts `DANGER` (`50–90 mm`), it asks for confirmation.
- **Expert Mode Live Drag (Enabled in *Options*):** Sends smooth updates at **`25 Hz`** (`40 ms` timer) while dragging — and **clamps the slider** right at the farthest non-STOP boundary so it cannot overshoot into a collision.

> **[PHOTO PLACEHOLDER — `tab_02_direct_manual_jog.png`]**
> - **What to capture:** Screenshot of `Manual jog` → `Direct manual jog` showing the Jog Speed bar, J1–J6 sliders with `−`/`+`/`Go to` controls, Cartesian Jog buttons, and Symmetric Movement button.
> - **Suggested caption:** *Figure 1 — Direct Manual Jog panel combining safe speed-limited joint controls, Cartesian jogging, and mirrored Symmetric Movement.*

---

## 2. Sub-Tab 2 — `Delta Teleop`

Allows an operator to move one or both 6-DOF arms naturally in real time using two **passive (unpowered) handheld Delta-Pen controllers** wired straight into each arm's Arduino Mega (`A8–A13` analog sensors + 3 push buttons).

### Key Design Rule: Motion Comes Strictly from the Hardware

The UI **never** actuates joints, opens/closes the gripper, or manually re-zeros origin via software buttons. The screen only configures **session preferences and diagnostics**:

| Control | Range / Function |
| :--- | :--- |
| **`Enable Teleop` (per arm)** | Includes/excludes Arm A or Arm B in the active operation session |
| **`Gripper Close Target %`** | Sets what percentage "closed" means when pressing the pen's Gripper button (`0–100%`) |
| **`Arm Speed Response`** | Shared speed scaling slider (`10–100%` synced with `deg/s` readout) |
| **`Start Operation` / `End Operation`** | Controls the shared session timer (mirrored by either pen's physical Start/End button) |
| **`▸ Calibration & Raw ADCs`** | Collapsible drawer showing raw 10-bit ADC readings, **`Zero Encoder ADCs`**, and **`Save Config`** |
| **`▸ Operation History (N Operations)`** | Collapsible log listing every recorded session (number, start/end time, duration), saved to `teleop_operations.json`, with **`Clear History`** |

### How the Physical Delta-Pen Maps to the Arm

*(Conceptual overview only — IK equations are documented in your separate IK reports.)*

```mermaid
flowchart LR
    PEN["Passive Delta-Pen (3 Delta Arms + Pitch + Roll + Linear Scale Pot)"] -->|"CTRL Packet (50 Hz)"| ENG["DualDeltaTeleopController"]
    BTNS["3 Pen Buttons (Clutch | Gripper | Start/End)"] -->|"CTRL Packet (50 Hz)"| ENG
    ENG -->|"X,Y,Z + Scale -> J1..J4 (IK Service) | Pitch -> J5 | Roll -> J6"| GATE["CommandGate"]
    GATE --> ARM["Arm A / Arm B"]
```

- **Clutch Button (Hold-to-Pause):** While held, the arm freezes safely; when released, the controller **re-anchors** to the pen's new resting position so the arm never jumps suddenly (*bump-free resumption*).
- **Gripper Button (Toggle):** Flips the `MG996R` servo between **100% open** and the UI's **`Gripper Close Target %`**.
- **Start/End Button:** Mirrors the UI's `Start Operation` / `End Operation` buttons to start or finish one shared timed session (which can be replayed later inside *Analytics → Historical Graphs*!).

> **[PHOTO PLACEHOLDER — `tab_02_delta_teleop.png`]**
> - **What to capture:** Screenshot of `Manual jog` → `Delta Teleop` showing both arm cards, Speed Response bar, Start/End Operation controls, and the Calibration or Operation History drawer open.
> - **Suggested caption:** *Figure 2 — Delta Teleop workspace showing shared operation timing, per-arm gripper target %, calibration drawer, and saved operation history.*

> **[PHOTO PLACEHOLDER — `tab_02_physical_delta_pen.jpg`]**
> - **What to capture:** Close-up photo of the physical handheld Delta-Pen controller held in a hand, clearly showing the stylus, push buttons (Clutch, Gripper, Start/End), and wiring.
> - **Suggested caption:** *Figure 3 — Passive handheld Delta-Pen controller feeding 6 analog channels and 3 debounced buttons directly to its arm's Arduino Mega.*

---

## 3. Safety Rules & Edge Cases

- Every single entry point (`slider`, `−/+`, `Go to`, `Cartesian`, `Home`, `Symmetric`, and `Delta Teleop`) routes through **`CommandGate.check_move_viability()`**.
- Before any modal warning popup appears during slider dragging, the UI cleanly releases the slider's mouse grab (`_release_active_slider_drag()`) so dismissing the dialog never causes unintended lingering motion.
- If a pen moves past kinematic comfort (high condition number), `DualDeltaTeleopController` respects velocity/acceleration limits (`v_lim_deg_s`, `a_lim_deg_s2`) and `CommandGate` safety checks.

---

## Quick Glossary

- **Jogging:** Moving a robot slowly and directly by hand (via buttons or sliders) to position or inspect it.
- **Cartesian Jog:** Commanding the gripper tip to move along straight room axes (`X`, `Y`, `Z`, `Rx`) instead of rotating one motor at a time.
- **Passive Controller:** An unpowered mechanical input device using sensors (potentiometers/encoders) with no motors of its own.
- **Bump-Free Re-Anchoring:** Resetting the relative reference offset after releasing the Clutch so the robot resumes from where you are instead of snapping toward the new hand position.
