# Tab Report 4 — Run Program

> **Purpose:** Safely execute saved two-lane programs on Arm A and Arm B simultaneously, giving operators clear start/pause/stop controls, live step tracking, cycle counting, and immediate fault visibility.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Tab Name** | `Run program` |
| **UI Source** | `app/ui/modes/run_mode.py`, `app/ui/widgets/command_table.py` |
| **Backend Engine** | `app/core/program.py` (`ProgramRunner`) + `app/core/gate.py` (`CommandGate`) |
| **Safety Dialog** | `app/ui/dialogs/fault_dialog.py` + safety/gate alert banner |
| **Source Programs** | Loaded from `~/.local/share/robotarm/programs/*.json` |

---

## 1. Why It Exists

After a program is authored and validated in [Teach](./03_tab_teach.md), operators need a clean, distraction-free control panel to actually run the job — without accidentally editing waypoints mid-cycle. *Run program* handles execution lifecycle, loop repetition, live highlighting of both lanes, and instant fault reporting.

---

## 2. Controls & Screen Layout

| Control | Function |
| :--- | :--- |
| **Program Selector + `↻ Refresh`** | Lists all saved programs from disk and reloads the list if a new file was saved |
| **`Load Program`** | Loads the selected program into the dual-lane view and validates it before enabling execution |
| **`Loop Execution` Checkbox** | Repeats the program automatically when both arms finish the last step |
| **Cycle Counter** | Tracks how many full cycles have completed during the current run |
| **Global Speed Scaling Modifier** | Scales every `Specified`-speed point cleanly (while `Custom`-speed points keep their individual speed) |
| **`▶ Start`** | Launches Arm A and Arm B lanes concurrently through `ProgramRunner` |
| **`⏸ Pause`** | Suspends progression cleanly without losing your place |
| **`⏵ Resume`** | Continues execution from the paused step |
| **`⏹ Stop`** | Immediately halts both arms safely and resets the runner |
| **Dual-Lane Command Table** | Displays both lanes side by side with **live row-by-row highlighting** as each arm advances |
| **Safety / Gate Alert Banner** | Surfaces E-Stop, collision STOP, or hardware fault alerts clearly at the top of the tab |

> **[PHOTO PLACEHOLDER — `tab_04_run_program_active.png`]**
> - **What to capture:** Screenshot of `Run program` mid-execution showing the Start/Pause/Resume/Stop controls, Loop toggle, cycle counter, and active highlighted rows in both Arm A and Arm B lanes.
> - **Suggested caption:** *Figure 1 — Run Program tab tracking both robotic arms concurrently with live row-by-row highlighting and cycle counting.*

---

## 3. How Concurrent Execution Flows

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> RUNNING: Load & Start (after Validation)
    RUNNING --> PAUSED: Pause
    PAUSED --> RUNNING: Resume
    RUNNING --> STOPPED: Stop
    PAUSED --> STOPPED: Stop
    RUNNING --> FAULT: E-Stop / Collision STOP / Hardware Fault
    FAULT --> IDLE: Fault Cleared & Reset
    RUNNING --> COMPLETED: Both Lanes Finish (Loop OFF)
    RUNNING --> RUNNING: Both Lanes Finish (Loop ON -> Cycle++)
    COMPLETED --> IDLE: Reset / Reload
    STOPPED --> IDLE: Reset / Reload
```

- **Independent Progress:** Arm A does not wait for Arm B between ordinary moves — both lanes run in parallel at full efficiency.
- **Explicit Synchronization:** Only a `Wait for other arm` command pauses one lane until the partner arm reaches the linked UUID step (`ON_START` or `ON_FINISH`).
- **Live Telemetry Recording:** Completed cycles feed the **`Last program cycle`** 3-cycle overlay inside [Monitor → Monitoring graphs](./01_tab_monitor.md).

---

## 4. Safety Rules During Execution

- Every motion and gripper command from `ProgramRunner` travels through **`CommandGate`**, so **Predictive Collision Guard**, surface air-gap slowdowns (`0.6×` / `0.8×`), and E-Stop protection stay fully active during automated runs.
- Clicking **`EMERGENCY STOP`** on the top toolbar immediately stops both arms and transitions the runner out of normal execution.
- If a hardware fault occurs on either Mega or STM32 (such as `LOST_STEPS`, `OVERTEMP`, or `OVERCURRENT`), execution halts and alerts the operator via the fault banner / dialog.

---

## Quick Glossary

- **Global Speed Modifier:** A single dial (e.g., 50%) that lets you slow down an entire program safely during first-time testing.
- **Cycle Counter:** Counts each complete start-to-finish run of both arms when looping is enabled.
- **Concurrent Execution:** Arm A and Arm B executing their own independent step lists at the same time.
