# Collarms Documentation Reports — Master Index

Welcome to the **Collarms** public documentation library. These **15 modular reports** (`3` general + `12` specific) explain how the dual 6-DOF robotic arm system works from end to end — covering every application tab, backend module, safety layer, dual-MCU PCB v2 controller, and communication bus in plain, presentation-ready language.

> **Note on Kinematics & Inverse Kinematics (IK):** Detailed Kinematics and IK math (DLS/Jacobian derivations, matrices, and solver internals) are intentionally excluded here because they are covered in separate dedicated reports. Where a feature relies on IK (Cartesian jog, Delta-Pen teleoperation, or `MoveL`/`MoveC` paths), it is referenced cleanly as a modular service.

> **Source of Truth:** Every pin number, baud rate, threshold, fault code, UI control, and file path in these reports was verified against the live codebase (`PROTOCOL_2_1.md`, `config.h`, `stm32_config.h`, `app/core/`, `app/ui/`, and `ros2_ws/`), correcting outdated details in the root `README.md`.

---

## Suggested Reading Order by Audience

- **Organization Guests / First-Time Visitors (10 min):** Start with [General 01](./general/01_system_overview_and_architecture.md), [General 02](./general/02_application_shell_and_operator_ui.md), and skim the screenshots/diagrams in Tabs `01–06`.
- **Mechatronics Students:** Read all 3 General reports, then follow Tabs `01–06` alongside [Subsystem 09 — Protocol 2.1](./specific/09_protocol_2_1_and_serial_links.md) and [Subsystem 10 — Dual-MCU Firmware & PCB v2](./specific/10_dual_mcu_firmware_and_pcb_v2_hardware.md).
- **Professors & Technical Reviewers:** Review [General 03 — Safety & Communication](./general/03_safety_and_communication_overview.md), then inspect Subsystems [`07`](./specific/07_3d_digital_twin_and_ros2_moveit2.md), [`08`](./specific/08_command_gate_and_predictive_safety.md), [`09`](./specific/09_protocol_2_1_and_serial_links.md), [`10`](./specific/10_dual_mcu_firmware_and_pcb_v2_hardware.md), [`11`](./specific/11_program_engine_and_deadlock_prevention.md), and [`12`](./specific/12_telemetry_database_storage_and_deployment.md).

---

## General Reports (`general/` — 3 Reports)

| # | Report | What It Covers |
| :---: | :--- | :--- |
| 01 | [System Overview & Core Architecture](./general/01_system_overview_and_architecture.md) | Brain/Muscle split, 7 core concepts, block diagram, shared world frame `(0,0,0)` |
| 02 | [Application Shell & Operator Interface](./general/02_application_shell_and_operator_ui.md) | Top Toolbar badges, splitters, 6 Mode Tabs map, Quad Terminals, `BridgeSignals` |
| 03 | [Safety & Communication Overview](./general/03_safety_and_communication_overview.md) | 6-layer defense in depth, life of a single move, 4 communication buses, fault recovery |

---

## Specific Reports (`specific/` — 12 Reports)

### Part A — The 6 Desktop UI Tabs

| # | Report | What It Covers |
| :---: | :--- | :--- |
| 01 | [Tab: Monitor](./specific/01_tab_monitor.md) | 12 motor cards, 14 fixed-scale graphs, locked `0–240 W` total power, 3-cycle overlay |
| 02 | [Tab: Manual Jog](./specific/02_tab_manual_jog.md) | Direct joint/Cartesian jog, Symmetric Movement, Delta-Pen teleop & operation history |
| 03 | [Tab: Teach](./specific/03_tab_teach.md) | Dual-lane authoring table, Points vs. Actions, UUID links, pre-save deadlock check |
| 04 | [Tab: Run Program](./specific/04_tab_run_program.md) | Start/Pause/Resume/Stop, Loop & cycle counter, live lane highlighting, fault banner |
| 05 | [Tab: Analytics and Diagnosis](./specific/05_tab_analytics_and_diagnosis.md) | 12 datasheet + trend health cards (`1d–6m`) and DVR-style Historical Graphs replay |
| 06 | [Tab: Options](./specific/06_tab_options.md) | *Show & Hide*, *Safety Options* (Predictive Guard / Expert Mode), *Hardware & Ports* |

### Part B — Core Backend, 3D, Communication, Hardware & Ops

| # | Report | What It Covers |
| :---: | :--- | :--- |
| 07 | [3D Digital Twin & ROS 2 / MoveIt 2](./specific/07_3d_digital_twin_and_ros2_moveit2.md) | 60 FPS PyVista/VTK viewport, camera/2D views, RViz2 parity, hybrid collision checks |
| 08 | [CommandGate & Predictive Safety](./specific/08_command_gate_and_predictive_safety.md) | Single chokepoint, `~10°` swept path check, speed scaling, Expert Mode matrix |
| 09 | [Unified Protocol 2.1 & Serial Links](./specific/09_protocol_2_1_and_serial_links.md) | `250000` baud CRC-8 framing, commands, telemetry rates, fault codes `0–11`, `FakeArmLink` |
| 10 | [Dual-MCU Firmware & PCB v2 Hardware](./specific/10_dual_mcu_firmware_and_pcb_v2_hardware.md) | Mega 2560 + STM32 Blue Pill, `DRV8825`/`TB6600`, `TCA9548A`+`AS5600`, safety rules |
| 11 | [Program Engine & Deadlock Prevention](./specific/11_program_engine_and_deadlock_prevention.md) | Two-lane data model, UUID sync barriers, graph cycle detection, execution state machine |
| 12 | [Telemetry Database, Storage & Deployment](./specific/12_telemetry_database_storage_and_deployment.md) | Non-blocking SQLite `history.db`, XDG layout, `setup_all.sh`, automated pytest suite |

---

## Master Photo Capture Checklist (28 Slots)

Drop captured photos and screenshots into [`./images/`](./images/) using the exact filenames below, then replace each `> **[PHOTO PLACEHOLDER — ...]**` block with `![Caption](../images/<filename>)`:

- [ ] `01_system_full_bench.jpg` — *General 01*: Wide bench photo of both arms + Ubuntu laptop
- [ ] `01_main_window_overview.png` — *General 01*: Full-screen Collarms window (`--fake`)
- [ ] `01_pcb_v2_and_arms_diagram.jpg` — *General 01*: PCB v2 board beside labeled arm joint / origin
- [ ] `02_top_toolbar_closeup.png` — *General 02*: Cropped close-up of the Top Toolbar badges
- [ ] `02_quad_terminals.png` — *General 02*: Bottom Quad Terminals with live Arm A / B streams
- [ ] `03_estop_and_collision_states.png` — *General 03*: E-Stop engaged banner + Danger/Close warning
- [ ] `03_usb_and_wiring_overview.jpg` — *General 03*: Dual USB cables + separated 24 V power feeds
- [ ] `tab_01_monitor_numbers.png` — *Tab 01*: `Monitoring numbers` with 12 motor cards
- [ ] `tab_01_monitor_graphs.png` — *Tab 01*: `Monitoring graphs` + locked `0–240 W` total power chart
- [ ] `tab_02_direct_manual_jog.png` — *Tab 02*: `Direct manual jog` controls & speed bar
- [ ] `tab_02_delta_teleop.png` — *Tab 02*: `Delta Teleop` cards & open drawer
- [ ] `tab_02_physical_delta_pen.jpg` — *Tab 02*: Physical handheld Delta-Pen controller
- [ ] `tab_03_teach_workspace.png` — *Tab 03*: `Teach` dual-lane table + embedded jog panel
- [ ] `tab_03_edit_command_dialog.png` — *Tab 03*: Edit Command or Deadlock warning dialog
- [ ] `tab_04_run_program_active.png` — *Tab 04*: `Run program` mid-execution with active highlights
- [ ] `tab_05_health_diagnosis.png` — *Tab 05*: `Health & Diagnosis` 12 joint cards & period selector
- [ ] `tab_05_historical_graphs.png` — *Tab 05*: `Historical Graphs` replay & Operation selector
- [ ] `tab_06_options_show_hide.png` — *Tab 06*: `Options` → `Show & Hide` sub-tab
- [ ] `tab_06_options_safety.png` — *Tab 06*: `Options` → `Safety Options` sub-tab
- [ ] `tab_06_options_hardware.png` — *Tab 06*: `Options` → `Hardware & Ports` sub-tab
- [ ] `sub_07_3d_digital_twin.png` — *Subsystem 07*: Embedded 3D Digital Twin view & header buttons
- [ ] `sub_07_rviz2_comparison.png` — *Subsystem 07*: In-app 3D Twin vs. external RViz2 side by side
- [ ] `sub_08_collision_popup_and_log.png` — *Subsystem 08*: Predictive Guard block popup + Safety log
- [ ] `sub_09_protocol_terminal_capture.png` — *Subsystem 09*: Live Protocol 2.1 TX/RX lines with CRC-8
- [ ] `sub_10_pcb_v2_top.jpg` — *Subsystem 10*: Top-down photo of assembled 24 V PCB v2 board
- [ ] `sub_10_encoder_and_motor.jpg` — *Subsystem 10*: Joint stepper, belt, AS5600 & NTC close-up
- [ ] `sub_11_deadlock_example.png` — *Subsystem 11*: Deadlock warning dialog or whiteboard flow
- [ ] `sub_12_tests_and_launcher.png` — *Subsystem 12*: Passing `./run_tests.sh` or desktop launcher
