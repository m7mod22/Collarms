# Testing UI Prototype Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the complete PySide6 testing UI prototype for Collarms matching the 6-mode specification from the design documents (`86b25166.docx` and `25326b49.docx`), fully wired to the backend core (`app/core/`).

**Architecture:** Strict clean architecture separation between `app/ui/` (display and input only, zero business logic, zero direct hardware access) and `app/core/` (backend logic, zero Qt imports). All user actions, homing requests, manual jogs, and terminal commands pass exclusively through `CommandGate`. Telemetry and safety states are communicated to UI widgets via thread-safe Qt Signals.

**Tech Stack:** Python 3.12, PySide6 (Qt 6), pytest, pyqtgraph (for 50Hz telemetry & cycle overlay plots), SQLite (`history.db`).

**Spec:** `86b25166.docx` (UI Specification Part 1: Shell, Header, Terminals) and `25326b49.docx` (UI Specification Part 2: Modes).

## Global Constraints

- **Strict Layering:** `app/core/` has ZERO Qt imports. `app/ui/` has ZERO direct hardware, serial port, or ROS2 node calls.
- **Single Command Gate:** Every motion command (joint jog, Cartesian jog, homing, program replay, typed terminal command) MUST route through `CommandGate` (`app/core/gate.py`).
- **Teach vs Run Mode Separation:** Teach Mode is strictly for authoring, editing, and saving commands. Run Program Mode is strictly for executing, pausing, and monitoring programs.
- **Dynamic Terminal Visibility:** In Teach Mode, the bottom Quad-Terminals auto-hide to provide maximum space for teaching and embedded jogging. When switching to other modes, terminals restore based on user preferences.
- **Digital Twin Flexibility:** The ROS2 3D digital twin view can be toggled (shown/hidden). When hidden, the active mode view expands to 100% full screen width.
- **Deadlock Safety:** Programs with circular cross-lane wait dependencies must be caught by `ProgramValidator` with a clear user alert before saving or running.
- **Verification & Git:** Every milestone must pass `./run_tests.sh`, be verified with `collarms --fake`, committed, and pushed to `https://github.com/m7mod22/Collarms.git` on `main`.

## Review Focus

1. **Homing Collision Protection:** Homing both arms simultaneously must execute sequentially or with trajectory verification through `gate.home_all()` so physical arms never cross paths.
2. **High-Rate Terminal Stream Throttling:** Incoming high-rate streams (`[ENC]`, `[TEMP]`) must be rate-limited/batched to ~25-30 Hz updates with capped ring buffers to prevent UI thread freezing.
3. **Wait-For-Arm Reference Stability:** When rows are reordered (moved up/down) or deleted in Teach Mode, wait references between Arm A and Arm B must remain intact using stable UUIDs.
4. **Gripper Stroke Units:** Gripper parameters must be expressed in millimeters (`mm`) per side for double-finger grippers (or single-finger stroke).
5. **Unsaved Changes Guard:** Leaving Teach Mode or loading another program with unsaved modifications must prompt a confirmation dialog to prevent accidental data loss.

---

### Task 1: Main Window Shell & Top Header Controls

**Files:**
- Modify: `app/ui/main_window.py`
- Modify: `app/ui/resources/style.qss`
- Test: `tests/test_ui_shell.py`

**Interfaces:**
- Consumes: `app.core.gate.CommandGate`, `app.core.arm_link.BaseArmLink`, `app.core.telemetry.TelemetryEvaluator`
- Produces: `MainWindow`, `TopHeaderBar` with Go Home dropdown (`Both arms`, `Arm A`, `Arm B`), Arm A/B state badges (`IDLE`, `MOVING`, `RUNNING`), Maintenance health notifier (`Perfect`, `Good`, `Poor`, `Faulty`), Collision notifier (`Far`, `Close`, `Almost collided`), Persistent E-Stop button, and 6 horizontal Mode Tabs.

- [ ] **Step 1: Write headless test for Top Header Bar and Mode Tabs in `tests/test_ui_shell.py`**
- [ ] **Step 2: Run test to verify it fails (`pytest tests/test_ui_shell.py`)**
- [ ] **Step 3: Implement `MainWindow` layout, header badges, homing menu, and 6 mode tab bar**
- [ ] **Step 4: Update `style.qss` with color tokens matching docx spec (Dark green #22543d, Light green #38a169, Yellow #ecc94b, Red #e53e3e, Gray #718096)**
- [ ] **Step 5: Run test to verify it passes**
- [ ] **Step 6: Commit and push: `git commit -m "feat(ui): implement main window shell and top header controls"`**

---

### Task 2: Quad-Terminals Lower Panel & Stream Router

**Files:**
- Create: `app/ui/widgets/terminal_panel.py`
- Modify: `app/ui/main_window.py`
- Test: `tests/test_ui_terminals.py`

**Interfaces:**
- Consumes: `app.core.gate.TerminalStreamRouter`, `app.core.gate.StreamChannel`, `gate.router.send_command`
- Produces: `QuadTerminalPanel` containing 4 terminals:
  - Top Left: Arm A action sender + interactive CLI input box.
  - Top Right: Arm B action sender + interactive CLI input box.
  - Bottom Left: Arm A incoming data feed + tag filter panel (`[ENC]`, `[TEMP]`, `[PWR]`, `[SAFETY]`) + "Unhide all" button.
  - Bottom Right: Arm B incoming data feed + tag filter panel + "Unhide all" button.
  - Left & Right port selector dropdowns.
  - Signal `visibility_toggled(bool)` to auto-hide in Teach Mode.

- [ ] **Step 1: Write headless test for Quad-Terminals filtering and command dispatching**
- [ ] **Step 2: Run test to verify it fails**
- [ ] **Step 3: Implement `QuadTerminalPanel` in `app/ui/widgets/terminal_panel.py` with batching (30Hz timer) and capped history**
- [ ] **Step 4: Integrate `QuadTerminalPanel` into `MainWindow` splitter with auto-hide trigger on tab index changed**
- [ ] **Step 5: Run tests to verify it passes**
- [ ] **Step 6: Commit and push: `git commit -m "feat(ui): implement quad-terminal panel with stream filtering and auto-hide"`**

---

### Task 3: Mode 2 - Direct Manual Jog Panel

**Files:**
- Create: `app/ui/widgets/jog_panel.py`
- Create: `app/ui/modes/manual_mode.py`
- Modify: `app/ui/main_window.py`
- Test: `tests/test_ui_jog.py`

**Interfaces:**
- Consumes: `app.core.gate.CommandGate.jog()`, `gate.move_joints()`, `app.core.kinematics.ArmKinematics.jog_cartesian()`
- Produces: `DirectManualJogWidget` with:
  - 6 Joint sliders per arm with +/- buttons, step modifier dropdown, current angle box, and custom angle "Go to" box.
  - Cartesian Jog group ($X, Y, Z, Rx, Ry, Rz$) with hold-to-increment/decrement, step multiplier ($1\times, 5\times, 10\times$), speed modifier, and live $X, Y, Z$ position display.
  - Control Types group per arm (e.g., Symmetric Movement enable/disable button).
  - Two-arm mimic jog tab (placeholder under team review).

- [ ] **Step 1: Write headless test for Joint Jog, Go To, and Cartesian Jog dispatches through CommandGate**
- [ ] **Step 2: Run test to verify it fails**
- [ ] **Step 3: Implement `JogPanel` in `app/ui/widgets/jog_panel.py` and `ManualJogMode` in `app/ui/modes/manual_mode.py`**
- [ ] **Step 4: Connect live telemetry signals to update slider positions and Cartesian XYZ readouts**
- [ ] **Step 5: Run test to verify it passes**
- [ ] **Step 6: Commit and push: `git commit -m "feat(ui): implement direct manual jog mode and cartesian controls"`**

---

### Task 4: Mode 3 - Teach Mode with Dual-Lane Command Table

**Files:**
- Create: `app/ui/widgets/command_table.py`
- Create: `app/ui/modes/teach_mode.py`
- Modify: `app/ui/main_window.py`
- Test: `tests/test_ui_teach.py`

**Interfaces:**
- Consumes: `app.core.program.TwoLaneProgram`, `ProgramCommand`, `CommandActionType`, `MotionPathType`, `SpeedMode`, `WaitCondition`
- Produces: `TeachModeWidget` with:
  - Embedded `JogPanel` (left/right split depending on ROS2 view toggle).
  - Arm selection radio: `Arm A` / `Arm B`.
  - Dual-column command table (`Arm A Commands`, `Arm B Commands`), numbered `Command 1` to `Command N`.
  - "Add Point" panel: path type (`Point to point`, `Linear motion`, `Circular path midpoint`, `Circular path`), speed modifier (`Custom` vs `Specified`).
  - "Add Action" panel: `Wait` (s), `Wait for other arm` (cmd #, `Until it starts` vs `Until it is finished`), `Close gripper` (mm), `Open gripper`.
  - Command operation buttons: Edit, Retake (live pose overwrite), Move Up, Move Down, Remove, Clear Arm, Clear All.

- [ ] **Step 1: Write headless test for adding points, actions, reordering rows, and retaking live poses**
- [ ] **Step 2: Run test to verify it fails**
- [ ] **Step 3: Implement `CommandTableWidget` in `app/ui/widgets/command_table.py`**
- [ ] **Step 4: Implement `TeachMode` in `app/ui/modes/teach_mode.py` embedding `JogPanel` and wiring command buttons**
- [ ] **Step 5: Run test to verify it passes**
- [ ] **Step 6: Commit and push: `git commit -m "feat(ui): implement teach mode with dual-lane command table and action panels"`**

---

### Task 5: Teach Mode Dialogs & Program Persistence

**Files:**
- Create: `app/ui/dialogs/confirm_dialog.py`
- Create: `app/ui/dialogs/save_program_dialog.py`
- Create: `app/ui/dialogs/load_program_dialog.py`
- Create: `app/ui/dialogs/edit_command_dialog.py`
- Create: `app/ui/dialogs/deadlock_dialog.py`
- Modify: `app/ui/modes/teach_mode.py`
- Test: `tests/test_ui_dialogs.py`

**Interfaces:**
- Consumes: `app.core.storage.ProgramStorage`, `app.core.program.ProgramValidator`
- Produces: Interactive modal dialogs for:
  - Confirming Retake, Remove, and Clear All actions.
  - Program loading with saved programs list.
  - Program saving and "Save As" with existing name collision warning.
  - Editing command path parameters, speed, and gripper mm.
  - Graphical deadlock warning popup highlighting circular cross-lane wait cycles.
  - Unsaved changes alert when leaving Teach mode or loading another program.

- [ ] **Step 1: Write headless test for persistence workflows, deadlock alerts, and unsaved changes confirmation**
- [ ] **Step 2: Run test to verify it fails**
- [ ] **Step 3: Implement dialog classes in `app/ui/dialogs/`**
- [ ] **Step 4: Wire persistence buttons (Load, Save, Save As) in `TeachMode` with `ProgramValidator` check**
- [ ] **Step 5: Run test to verify it passes**
- [ ] **Step 6: Commit and push: `git commit -m "feat(ui): implement teach mode dialogs and deadlock validation warning"`**

---

### Task 6: Mode 4 - Run Program Mode

**Files:**
- Create: `app/ui/modes/run_mode.py`
- Modify: `app/ui/main_window.py`
- Test: `tests/test_ui_run_mode.py`

**Interfaces:**
- Consumes: `app.core.program.ProgramRunner`, `app.core.storage.ProgramStorage`, `app.core.gate.CommandGate`
- Produces: `RunProgramModeWidget` with:
  - Program selector dropdown.
  - Start, Pause, Resume, Stop buttons.
  - Loop execution checkbox & cycle counter.
  - Dual-lane command table with active row highlighting (green = executing, blue = waiting on other arm, gray = completed).
  - Gate safety trip banner with fault recovery prompt.

- [ ] **Step 1: Write headless test for ProgramRunner integration and row highlighting**
- [ ] **Step 2: Run test to verify it fails**
- [ ] **Step 3: Implement `RunProgramMode` in `app/ui/modes/run_mode.py`**
- [ ] **Step 4: Connect runner step callbacks to UI thread signals for smooth row-by-row tracking**
- [ ] **Step 5: Run test to verify it passes**
- [ ] **Step 6: Commit and push: `git commit -m "feat(ui): implement run program mode with live dual-lane execution tracking"`**

---

### Task 7: Mode 1 - Monitor Mode (Numbers & Graphs)

**Files:**
- Create: `app/ui/modes/monitor_mode.py`
- Modify: `app/ui/main_window.py`
- Test: `tests/test_ui_monitor.py`

**Interfaces:**
- Consumes: `app.core.telemetry.TelemetryEvaluator`, `app.core.telemetry.HistoryDatabase`
- Produces: `MonitorModeWidget` with:
  - Sub-tab 1 "Monitoring numbers": Total power (per arm), 6 motors per arm (Current A, Power W, Temp °C, Torque Nm / lost steps, Health badge, expected maintenance interval).
  - Sub-tab 2 "Monitoring graphs": 6 motor graphs per arm + 1 total power graph per arm. Info type selector (Ampere, Temperature, Power). Timeline selector (6mo, 3mo, 1mo, 1wk, 1d, 1h, 10m, 1m, Last program cycle).
  - 3-cycle overlay visualization for "Last program cycle" (full, medium, dim intensity).

- [ ] **Step 1: Write headless test for telemetry number readouts and timeline query wiring**
- [ ] **Step 2: Run test to verify it fails**
- [ ] **Step 3: Implement `MonitorMode` in `app/ui/modes/monitor_mode.py` with pyqtgraph / plot widgets**
- [ ] **Step 4: Wire SQLite `history.db` queries for cycle overlay and continuous historical plots**
- [ ] **Step 5: Run test to verify it passes**
- [ ] **Step 6: Commit and push: `git commit -m "feat(ui): implement monitor mode numbers and multi-timeline graphs"`**

---

### Task 8: Mode 5 - Analytics and Diagnosis Mode

**Files:**
- Create: `app/ui/modes/analytics_mode.py`
- Modify: `app/ui/main_window.py`
- Test: `tests/test_ui_analytics.py`

**Interfaces:**
- Consumes: `app.core.telemetry.TelemetryEvaluator`, `app.core.gate.CommandGate.event_log`
- Produces: `AnalyticsModeWidget` with:
  - 12-motor visual diagnostic matrix with 4 health levels (`Perfect`, `Good`, `Poor`, `Faulty`).
  - System-wide status card (`OPTIMAL`, `OPERATIONAL`, `WARNING`, `CRITICAL`).
  - Safety & Gate fault event log table with export capability.
  - Cycle performance metrics (average cycle time, peak motor load, thermal headroom).

- [ ] **Step 1: Write headless test for diagnostic matrix and fault log display**
- [ ] **Step 2: Run test to verify it fails**
- [ ] **Step 3: Implement `AnalyticsMode` in `app/ui/modes/analytics_mode.py`**
- [ ] **Step 4: Connect live telemetry updates to refresh health matrix**
- [ ] **Step 5: Run test to verify it passes**
- [ ] **Step 6: Commit and push: `git commit -m "feat(ui): implement analytics and diagnosis mode with 12-motor matrix"`**

---

### Task 9: Mode 6 - Show & Hide Settings Mode & ROS2 View Integration

**Files:**
- Create: `app/ui/modes/show_hide_mode.py`
- Create: `app/ui/widgets/twin_view.py`
- Modify: `app/ui/main_window.py`
- Test: `tests/test_ui_show_hide.py`

**Interfaces:**
- Consumes: `app.ui.main_window.MainWindow`
- Produces: `ShowHideModeWidget` with:
  - ROS2 3D Digital Twin visibility toggle (`Show` / `Hide`).
  - Screen layout adapter: when ROS2 view is hidden, mode view stretches to 100% width; in Teach mode, layout switches between bottom-docked and side-by-side.
  - Terminal display preferences (`4 Terminals`, `2 Terminals`, `Hide All`).
  - Stream tag filter defaults.

- [ ] **Step 1: Write headless test for layout resizing when ROS2 view and terminals are toggled**
- [ ] **Step 2: Run test to verify it fails**
- [ ] **Step 3: Implement `ShowHideMode` in `app/ui/modes/show_hide_mode.py` and `TwinViewWidget` in `app/ui/widgets/twin_view.py`**
- [ ] **Step 4: Wire visibility signals to `MainWindow` splitter and adjust Teach Mode layout**
- [ ] **Step 5: Run test to verify it passes**
- [ ] **Step 6: Commit and push: `git commit -m "feat(ui): implement show and hide settings mode and responsive screen layout"`**

---

### Task 10: Full Application End-to-End Verification & Documentation

**Files:**
- Modify: `PROJECT_SPEC_PROMPT.md`
- Test: `tests/` (complete suite via `./run_tests.sh`)
- App: `app/main.py --fake`

**Interfaces:**
- Consumes: All UI modes and backend modules
- Produces: 100% passing test suite, verified launching desktop application, and updated spec documentation.

- [ ] **Step 1: Run complete test suite via `./run_tests.sh` and ensure all tests pass**
- [ ] **Step 2: Test launch `collarms --fake` in headless environment to verify error-free startup and teardown**
- [ ] **Step 3: Update `PROJECT_SPEC_PROMPT.md` with Section 9 reflecting the UI prototype completion**
- [ ] **Step 4: Final commit and push to GitHub `origin main`**
