# Health Status, Arm Motion States, and Twin View Clean-Up Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Force all joint and arm health statuses to "PERFECT" across the application, dynamically reflect the 4 physical arm states (IDLE, MANUAL, RUNNING, FAULT) in the top toolbar during manual movement and program execution, and remove the "2D Blueprint" and "Launch External RViz2" buttons from the 3D digital twin viewport header.

**Architecture:** 
1. Telemetry & Health: Temporarily lock `evaluate_motor_health()` to return `MotorHealthStatus.PERFECT` and `evaluate_system_health()` to return `SystemHealthStatus.OPTIMAL`. Synchronize the "Monitoring numbers" tab directly with `analytics_mode._samples` so joint health values and badges are unified. Neutralize false `error_deg` spikes when moving manually.
2. Arm State Indicators: Implement `_update_arm_state_badge(arm_name, state)` on `MainWindow` mapping physical states (`IDLE`, `MANUAL`, `RUNNING`, `FAULT`, plus `HOMING`) with distinct styling. Wire incoming `StatusResponse` telemetry packets, jog commands, and program runner lifecycle events to this handler.
3. Twin View Header: Remove `btn_view_2d` and `btn_ext_rviz` from `TwinViewWidget`'s header layout while maintaining internal compatibility.

**Tech Stack:** Python 3.12, PySide6 (Qt6), PyVista / VTK, pytest.

**Spec:** User prompt requirements and project specifications for telemetry, monitoring, physical state reporting, and 3D twin UI.

## Global Constraints
- Do NOT perform git commits without explicit user permission.
- Monitoring data collection parameters must remain untouched:
  - `sampling_rate_hz: 3.0`
  - `flush_interval_seconds: 300`
  - `retention_days: 30`
  - `max_storage_mb: 1500`
- Zero regressions in existing test suite (`pytest tests/`).

## Review Focus
1. Moving any arm joint manually must keep health badges green ("Perfect" / "PERFECT") across both top toolbar and cards.
2. Joint 2 must start at "PERFECT", exactly matching all other 11 joints.
3. Moving or jogging an arm manually must immediately transition its top state badge from `IDLE` to `MANUAL`.
4. Stopping manual motion must transition the badge back to `IDLE`.
5. Running an automated program must transition the badge to `RUNNING`.
6. Digital twin header must display only the title and "Start ROS 2 Workspace" button (no 2D Blueprint, no External RViz2).

---

### Task 1: Force Health Evaluation to PERFECT and Unify Health across Analytics, Monitor Numbers, and Header

**Files:**
- Modify: `app/core/telemetry.py:83-117`
- Modify: `app/ui/modes/analytics_mode.py:200-217, 374-415`
- Modify: `app/ui/modes/monitor_mode.py:159-178, 470-520`
- Modify: `app/ui/main_window.py:440-465`
- Test: `tests/test_telemetry.py`
- Test: `tests/test_ui_monitor.py`

**Interfaces:**
- `evaluate_motor_health(sample: MotorTelemetrySample) -> MotorHealthStatus`: returns `MotorHealthStatus.PERFECT`.
- `evaluate_system_health(statuses: List[MotorHealthStatus]) -> Tuple[SystemHealthStatus, str]`: returns `(SystemHealthStatus.OPTIMAL, "All 12 joints operating in optimal condition")`.
- `MainWindow.arm_a_health_badge`: text `"Perfect"`, style `#1c4532` / `#48bb78`.
- `MainWindow.arm_b_health_badge`: text `"Perfect"`, style `#1c4532` / `#48bb78`.

- [ ] **Step 1: Write unit tests verifying that all motor samples and system health evaluate to PERFECT/OPTIMAL regardless of motion**

Add tests in `tests/test_ui_monitor.py` checking that:
- All 12 motor cards in the "Monitoring numbers" tab have health badge text `"PERFECT"`.
- Simulated motion on an arm does not alter the health status to FAULTY.
- Arm A and Arm B top bar badges remain `"Perfect"`.

- [ ] **Step 2: Update `evaluate_motor_health` and `evaluate_system_health` in `app/core/telemetry.py`**

Set `evaluate_motor_health` to return `MotorHealthStatus.PERFECT` for now (preserving the threshold logic in commented/fallback structure for future parameter equations).
Set `evaluate_system_health` to return `(SystemHealthStatus.OPTIMAL, "All 12 joints operating in optimal condition")`.

- [ ] **Step 3: Update `analytics_mode.py` baseline samples and telemetry handler**

In `app/ui/modes/analytics_mode.py`:
- In `self._samples`, normalize Joint 2 current from 1180mA to nominal 620mA and temperature from 47.5°C to 36.5°C so initial state is completely uniform.
- In `on_telemetry()`, when updating `s.actual_deg`, set `s.target_deg = s.actual_deg` if no explicit target is supplied so position delta does not create artificial tracking error.
- Suppress auto-logging fault events when status is PERFECT.

- [ ] **Step 4: Ensure Monitor Mode ("Monitoring numbers" tab) synchronizes health with Analytics Mode**

In `app/ui/modes/monitor_mode.py`:
- Ensure `update_sample()` maintains `"PERFECT"` with `#1c4532` styling.
- Ensure `on_telemetry()` reads or aligns samples with `analytics_mode` so both tabs present identical health states.

- [ ] **Step 5: Run tests to verify health remains PERFECT across all components**

Run: `PYTHONPATH=. QT_QPA_PLATFORM=offscreen .venv/bin/pytest tests/test_ui_monitor.py tests/test_telemetry.py -v`
Expected: All tests pass.

---

### Task 2: Implement Dynamic Physical Arm State Badges (IDLE, MANUAL, RUNNING, FAULT)

**Files:**
- Modify: `app/ui/main_window.py:214-230, 435-495`
- Modify: `app/ui/widgets/jog_panel.py:120-160, 480-530`
- Modify: `app/ui/modes/run_mode.py:250-275`
- Test: `tests/test_ui_main_window_states.py` (or new test file)

**Interfaces:**
- `MainWindow._update_arm_state_badge(arm_name: str, state_text: str) -> None`:
  - `"IDLE"`: Text `f"{Arm}: IDLE"`, background `#4a5568`, color `#e2e8f0`, border radius 6px.
  - `"MANUAL"`: Text `f"{Arm}: MANUAL"`, background `#2b6cb0`, color `#bee3f8`, border `1px solid #3182ce`.
  - `"RUNNING"`: Text `f"{Arm}: RUNNING"`, background `#22543d`, color `#68d391`, border `1px solid #38a169`.
  - `"FAULT"`: Text `f"{Arm}: FAULT"`, background `#742a2a`, color `#f56565`, border `1px solid #e53e3e`.
  - `"HOMING"`: Text `f"{Arm}: HOMING"`, background `#2c5282`, color `#90cdf4`, border `1px solid #4299e1`.

- [ ] **Step 1: Write test for physical arm state badge updates**

Create `tests/test_ui_arm_states.py`:
- Verify `arm_a_state_badge` starts at `"Arm A: IDLE"`.
- Verify calling `_update_arm_state_badge("arm_a", "MANUAL")` sets text to `"Arm A: MANUAL"` and blue styling.
- Verify calling `_update_arm_state_badge("arm_a", "RUNNING")` sets text to `"Arm A: RUNNING"` and green styling.
- Verify calling `_update_arm_state_badge("arm_a", "FAULT")` sets text to `"Arm A: FAULT"` and red styling.
- Verify calling `_update_arm_state_badge("arm_a", "IDLE")` returns to `"Arm A: IDLE"`.

- [ ] **Step 2: Implement `_update_arm_state_badge` in `app/ui/main_window.py`**

Define `_update_arm_state_badge(arm_name: str, state: str | ArmState)` with style dictionary for IDLE, MANUAL, RUNNING, FAULT, and HOMING.
Handle incoming `StatusResponse` in `_on_telemetry_received`:
- `ArmState.JOGGING` -> `"MANUAL"`
- `ArmState.MOVING` -> `"RUNNING"` if program runner is active, else `"MANUAL"`
- `ArmState.HOMING` -> `"HOMING"`
- `ArmState.FAULT` -> `"FAULT"`
- `ArmState.IDLE` / `ArmState.STOPPED` -> `"IDLE"`

- [ ] **Step 3: Connect manual jog interactions and program runner lifecycle**

- In `JogPanel` / `ManualJogMode`: emit signal or notify `main_window` when jog commands are sent (or active) so badge shifts to `MANUAL` immediately, and resets to `IDLE` on release.
- In `RunProgramMode`: when `runner.start()` is called, update active arms to `RUNNING`; when paused/stopped/completed, update back to `IDLE`.

- [ ] **Step 4: Run tests to verify arm state badge transitions**

Run: `PYTHONPATH=. QT_QPA_PLATFORM=offscreen .venv/bin/pytest tests/test_ui_arm_states.py -v`
Expected: PASS.

---

### Task 3: Remove "2D Blueprint" and "Launch External RViz2" Buttons from Digital Twin Header

**Files:**
- Modify: `app/ui/widgets/twin_view.py:503-535`
- Test: `tests/test_ui_twin_view.py`

**Interfaces:**
- `TwinViewWidget`: Header toolbar contains the title and `btn_rviz` ("Start ROS 2 Workspace").
- Neither `btn_view_2d` nor `btn_ext_rviz` is added to `header` layout.

- [ ] **Step 1: Write test to verify twin view header button clean-up**

Update `tests/test_ui_twin_view.py` to assert that:
- `widget.btn_view_2d` is not visible / not in header layout.
- `widget.btn_ext_rviz` is not visible / not in header layout.
- The 3D viewport remains the default active viewport.

- [ ] **Step 2: Modify `app/ui/widgets/twin_view.py` header layout**

In `_setup_ui()`:
- Remove `header.addWidget(self.btn_view_3d)` and `header.addWidget(self.btn_view_2d)`.
- Remove `header.addWidget(self.btn_ext_rviz)`.
- Keep `self.btn_view_2d` and `self.btn_ext_rviz` initialized as hidden attributes so existing internal methods or lifecycle checks don't raise AttributeErrors.
- Header now cleanly displays: title label on the left, stretch spacer, and `btn_rviz` ("Start ROS 2 Workspace") on the right.

- [ ] **Step 3: Run twin view tests**

Run: `PYTHONPATH=. QT_QPA_PLATFORM=offscreen .venv/bin/pytest tests/test_ui_twin_view.py -v`
Expected: PASS.

---

### Task 4: Verification and System Regression Test

**Files:**
- All modified files

- [ ] **Step 1: Run complete test suite**

Run: `PYTHONPATH=. QT_QPA_PLATFORM=offscreen .venv/bin/pytest tests/`
Expected: All tests pass without errors or timeouts.

- [ ] **Step 2: Verify interactive behavior**
- Verify all 12 motor cards in "Monitoring numbers" show "PERFECT".
- Verify Arm A and Arm B Health badges in top toolbar show "Perfect" in green.
- Verify moving joints in Manual Jog updates Arm State badge to "Arm A: MANUAL", then back to "Arm A: IDLE", with Health remaining "Perfect".
- Verify 3D twin view header has no "2D Blueprint" or "Launch External RViz2" buttons.
