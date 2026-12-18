# Subsystem Report 12 — Telemetry Database, Storage & Deployment

> **Purpose:** Explain how Collarms keeps months of sensor data safely without freezing the screen, where every user file lives on Ubuntu, how a brand-new laptop can install the whole project in one command, and how automated tests verify everything.

---

## At a Glance

| Item | Detail |
| :--- | :--- |
| **Telemetry Engine** | `app/core/telemetry.py` (`TelemetryManager`, `TelemetryDatabase`) |
| **Storage Layer** | `app/core/storage.py` (`StorageManager` — the **only** file allowed to know disk paths) |
| **Config Directory** | `~/.config/robotarm/arms.yaml` (Linux XDG standard) |
| **Data Directory** | `~/.local/share/robotarm/` (`points/`, `programs/`, `monitoring/history.db`, `teleop_operations.json`, `logs/`) |
| **DB Policy** | `3.0 Hz` sampling, `300 s` flush interval, `30`-day retention, `1500 MB` max size |
| **Installer & Tests** | `packaging/setup_all.sh` (7-step Ubuntu setup), `./run_tests.sh` (headless pytest) |

---

## 1. Non-Blocking Telemetry Architecture (`history.db`)

Writing to SQLite on the Qt GUI thread was an early cause of UI stutter. Collarms now isolates disk I/O completely:

```mermaid
flowchart LR
    HW["Arm Telemetry (ENV 20 Hz + LOSS 2 Hz)"] --> RAM["Thread-Safe In-Memory Cache (Instant Live UI)"]
    RAM -->|"Sampled at 3.0 Hz"| Q["Background Write Queue"]
    Q -->|"Flushed Every 300 s (Off GUI Thread)"| DB["SQLite history.db (Multi-Tier + Retention Cap)"]
    DB -->|"Range Queries with NaN Offline Gaps"| HIST["Historical Graphs & 3-Cycle Overlay"]
```

- **Zero GUI Blocking:** Heavy disk flushes and `VACUUM` pruning never block button clicks or the 60 FPS 3D Twin.
- **Bounded Storage:** Automatic retention caps prevent `history.db` from filling up an Ubuntu laptop over months of lab work (`30` days / `1500 MB` default, configurable in `arms.yaml`).
- **Gap-Aware Replay:** Long-range queries insert explicit `NaN` gaps across robot power-off windows so graphs never draw fake straight lines across downtime.
- **3-Cycle Overlay Storage:** Stores completed program cycles normalized by progress (`0–100%`) so *Monitor* can overlay the last three runs cleanly.

---

## 2. Centralized File Storage (`StorageManager`)

No UI widget or backend module hardcodes `/home/...` paths. Everything flows through **`StorageManager`** (`"objects in, objects out"`):

```text
~/.config/robotarm/
└── arms.yaml                       # Active hardware, safety, monitoring & UI Options settings

~/.local/share/robotarm/
├── points/                         # Saved individual joint waypoints (*.json)
├── programs/                       # Two-lane motion programs (*.json)
├── monitoring/
│   └── history.db                  # SQLite live & historical telemetry database
├── teleop_operations.json          # Recorded Delta-Pen session numbers, timestamps & durations
└── logs/                           # Exported diagnostics & runtime logs
```

*First-run behavior:* If `arms.yaml` does not exist yet, `StorageManager` automatically copies `app/config/arms.yaml.template` into `~/.config/robotarm/arms.yaml`. Atomic temporary-file writes protect JSON/YAML files against corruption during sudden power loss.

---

## 3. One-Command Portable Ubuntu Setup (`packaging/setup_all.sh`)

To let any student, lab PC, or teammate clone and run Collarms cleanly on Ubuntu 22.04 / 24.04 (with zero hardcoded `/home/mahmod` paths), `packaging/setup_all.sh` automates **7 steps**:

1. **System & Graphics Libraries:** Installs Python build tools, Qt6 cursor/XKB packages (`libxcb-cursor0`), and OpenGL/VTK libraries.
2. **USB Serial Permissions:** Adds the user to the `dialout` group so Arduino USB ports (`/dev/ttyACM*`, `/dev/ttyUSB*`) work without `sudo`.
3. **ROS 2 & MoveIt 2:** Installs matching ROS 2 distro packages (`Jazzy` on 24.04 / `Humble` on 22.04), `rviz2`, `xacro`, and MoveIt 2.
4. **ROS 2 Workspace Build:** Sanitizes active Python virtualenvs/conda paths inside a clean subshell, then runs `rosdep` + `colcon build` in `ros2_ws/`.
5. **Python Virtual Environment:** Creates `.venv/` and installs pinned packages from `requirements.txt` / `app/requirements.txt`.
6. **Desktop Launcher & CLI:** Installs the app shortcut and symlinks (`collarms`, `robotarm`) resolving symlinks safely.
7. **Automated Verification:** Runs `./run_tests.sh` to confirm the fresh machine passes tests before finishing.

> **[PHOTO PLACEHOLDER — `sub_12_tests_and_launcher.png`]**
> - **What to capture:** Screenshot of a terminal showing `./run_tests.sh` passing cleanly (or the Collarms desktop icon alongside the terminal launcher command `collarms --fake`).
> - **Suggested caption:** *Figure 1 — Portable one-command installation verified automatically by Collarms's headless test suite.*

---

## 4. Automated Testing Strategy

Always run tests via **`./run_tests.sh`** (which invokes `.venv/bin/python3` instead of Ubuntu's system Python to avoid PySide6 `SIGSEGV` mismatches):

| Test Area | Examples in `tests/` & `arduino_firmware/tests/` |
| :--- | :--- |
| **Protocol & Links** | `test_protocol.py`, `test_arduino_simulator.py`, `test_stream_and_homing.py`, `test_protocol_v2_1.py` |
| **Safety & Gate** | `test_gate_and_link.py`, `test_collision_and_ros.py`, `test_ros2_dual_arm_pipeline.py` |
| **Programs & Storage** | `test_program.py`, `test_storage.py`, `test_telemetry.py`, `test_teleop.py` |
| **Headless UI Modes** | `test_ui_shell.py`, `test_ui_monitor.py`, `test_ui_jog.py`, `test_ui_cartesian_jog.py`, `test_ui_delta_teleop.py`, `test_ui_teach.py`, `test_ui_run_mode.py`, `test_ui_analytics.py`, `test_ui_show_hide.py`, `test_ui_twin_view.py`, `test_ui_terminals.py`, `test_ui_arm_states.py` |
| **Firmware Native Math** | `arduino_firmware/tests/test_firmware_math.cpp` |

*(Plus `test_kinematics.py` covering the separate kinematics/IK module.)*

---

## Quick Glossary

- **XDG Base Directories:** Linux standard folders separating user settings (`~/.config/`) from persistent app data (`~/.local/share/`).
- **SQLite:** A lightweight, serverless single-file database (`history.db`) ideal for desktop engineering apps.
- **`colcon build`:** The standard ROS 2 build tool compiling packages in `ros2_ws/src/` into `ros2_ws/install/`.
- **Atomic Write:** Writing to a temporary file first and renaming it into place only when complete, preventing half-written corrupted files.
