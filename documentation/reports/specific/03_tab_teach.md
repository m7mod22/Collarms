# Tab Report 3 — Teach

> **Purpose:** Let operators build, edit, reorder, validate, and save repeatable two-arm programs — **strictly separated from executing them** so authoring can never accidentally launch a production cycle.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Tab Name** | `Teach` |
| **UI Source** | `app/ui/modes/teach_mode.py`, `app/ui/widgets/command_table.py` |
| **Supporting Dialogs** | `save_point_dialog.py`, `edit_command_dialog.py`, `save_program_dialog.py`, `load_program_dialog.py`, `deadlock_dialog.py` |
| **Backend Engine** | `app/core/program.py` (`TwoLaneProgram`, `ProgramValidator`), `app/core/storage.py` |
| **Save Location** | `~/.local/share/robotarm/programs/*.json` |

---

## 1. Why Teach Is Separate from Run

In industrial robotics, confusing "editing a step" with "running the robot" causes accidents. Collarms enforces a strict boundary:
- **Teach Tab:** Move an arm into position, capture points, insert waits/gripper/sync actions, reorder steps, check for deadlocks, and **Save**.
- **Run Program Tab:** Load a saved program and **execute** it safely with Start/Pause/Resume/Stop.

---

## 2. How the Screen Is Organized

- **Active Arm Selector:** Radio buttons choosing **`Arm A`** or **`Arm B`** as the target lane for new commands.
- **Program Persistence Bar:** **`Load Program`**, **`Save`**, and **`Save As`** buttons.
- **Dual-Lane Command Table (`CommandTable`):** Side-by-side **`Arm A Commands`** and **`Arm B Commands`** lists where **Points and Actions live together as numbered consecutive commands** (`Command 1`, `Command 2`, ...).
- **Embedded Manual Jog Panel:** Lets you jog the arm right inside *Teach* without switching tabs. When the 3D Digital Twin is hidden, *Teach* can automatically switch between **side-by-side** and **stacked** layouts (configurable in *Options → Show & Hide*).

> **[PHOTO PLACEHOLDER — `tab_03_teach_workspace.png`]**
> - **What to capture:** Screenshot of the `Teach` tab showing the Active Arm selector, Add Point / Add Action boxes, both Arm A and Arm B command lanes with sample steps, and the embedded Jog panel.
> - **Suggested caption:** *Figure 1 — Teach tab uniting two-lane program authoring with an embedded manual jog panel for capturing live arm poses.*

---

## 3. Adding Points vs. Adding Actions

### `Add Point (Capture Live Arm Pose)`

Captures the arm's **current actual joint angles (`J1–J6`)** plus a Cartesian `XYZ` reference, along with:

| Parameter | Options | Meaning |
| :--- | :--- | :--- |
| **Path Type** | `Point to point`, `Linear motion`, `Circular path midpoint`, `Circular path` | How the arm moves *to* this waypoint (joint arc, straight line, or 3-point curve using a midpoint + destination) |
| **Speed Mode** | `Custom` vs. `Specified` | `Custom` keeps this point's own speed (`1.0 – 150.0`); `Specified` follows the global program speed set in *Run program* |

> **Why store joint angles instead of only `XYZ`?**
> A robotic arm can often reach the exact same `XYZ` spot in more than one posture (e.g., elbow-up vs. elbow-down). Storing actual `J1–J6` encoder angles guarantees **100% repeatable physical posture** every time the program replays, even if link geometry or calibration changes slightly.

### `Add Action`

| Action Type | Parameters | Purpose |
| :--- | :--- | :--- |
| **`Wait`** | Duration `0.1 – 300.0 s` | Pauses only this arm's lane |
| **`Wait for other arm`** | Target command `#` (`1 – 999`) + **`Until Starts`** / **`Until Finished`** | Creates a cross-arm synchronization barrier (`Sync`) |
| **`Close gripper`** | Width `0.0 – 100.0 mm` | Closes the gripper to a specified opening |
| **`Open gripper`** | — | Opens the gripper |

---

## 4. Editing & Reordering Commands

Operators have full table editing tools right below the dual-lane view:

- **`Retake Point`:** Overwrites the selected point's saved joint angles with the arm's *new* live position.
- **`Edit`:** Opens `edit_command_dialog.py` to tweak path type, speed, wait duration, sync target, or gripper opening.
- **`Move Up ▲` / `Move Down ▼`:** Reorders steps inside a lane. **Smart feature:** cross-arm `Wait for other arm` links point to **permanent UUIDs** (not fragile row numbers), so moving rows around never breaks synchronization!
- **`Remove ✖`:** Deletes the selected command.
- **`Clear Arm` / `Clear All`:** Empties one lane or the entire program (protected by confirmation prompts).

> **[PHOTO PLACEHOLDER — `tab_03_edit_command_dialog.png`]**
> - **What to capture:** Screenshot of the Edit Command dialog (or Deadlock warning dialog) popped up over the Teach table.
> - **Suggested caption:** *Figure 2 — Editing command parameters without breaking UUID-backed cross-arm wait links.*

---

## 5. Pre-Save Deadlock Protection

Before saving a program, `ProgramValidator` checks every `Wait for other arm` arrow. If **Arm A waits for Arm B** while **Arm B is already waiting for Arm A** (a mutual cycle), `deadlock_dialog.py` alerts the operator immediately so the impossible wait is fixed *before* anyone ever presses **Start**.

For how the execution graph and deadlock detector work internally, see [Program Engine & Deadlock Prevention](./11_program_engine_and_deadlock_prevention.md).

---

## Quick Glossary

- **Two-Lane Program:** A single saved file containing two parallel command lists — one for Arm A and one for Arm B.
- **Waypoint (Point):** A saved robot posture (`J1–J6` angles) plus motion path and speed settings.
- **Circular Midpoint:** An intermediate point placed along a desired curve, followed immediately by the `Circular path` destination point to define an arc.
- **UUID:** Universally Unique Identifier — a permanent hidden ID tag attached to every command so reordering rows never breaks cross-arm references.
