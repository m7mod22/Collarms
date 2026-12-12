# Collarms — Dual Robotic Arm Control System

A precision desktop control application for two 6-DOF stepper-driven robotic arms on Ubuntu, featuring real-time 3D PyVista/VTK digital twin visualization, ROS 2 + MoveIt 2 surface-to-surface collision avoidance, a single `CommandGate` safety chokepoint, parallel Inverse Kinematics, coordinated multi-axis motion, dual-lane program sequencing, and YAML-configurable SQLite telemetry history.

---

## 1. Quick Start (Turnkey Setup on Any Ubuntu Machine)

To clone and run this application on any Ubuntu machine (Ubuntu 22.04 LTS or 24.04 LTS):

```bash
git clone https://github.com/m7mod22/Collarms.git "Collarms Project"
cd "Collarms Project"
bash packaging/setup_all.sh
```

### What `setup_all.sh` automates:
1. **System & Graphics Libraries**: Installs `python3-pip`, `python3-venv`, `python3-dev`, `python3-pil`, `cmake`, `build-essential`, `libxcb-cursor0`, `libxkbcommon-x11-0`, and OpenGL/VTK runtime libraries (`libgl1`, `libglu1-mesa`, `libegl1`).
2. **USB Permissions**: Configures `udev` rules and `dialout` group membership so Arduino USB serial ports (`/dev/ttyACM*`, `/dev/ttyUSB*`) are accessible without `sudo`.
3. **ROS 2 & MoveIt 2**: Detects or installs ROS 2 (Jazzy for 24.04 Noble / Humble for 22.04 Jammy), along with `robot-state-publisher`, `joint-state-publisher-gui`, `rviz2`, `xacro`, `tf2-ros`, and MoveIt 2 (`moveit-core`, `moveit-ros-move-group`, `moveit-kinematics`, `moveit-planners-ompl`, `moveit-plugins`, `moveit-configs-utils`, `moveit-ros-visualization`).
4. **ROS 2 Workspace Build**: Runs `rosdep install` and `colcon build` inside `ros2_ws/` so all custom URDF, mesh, MoveIt 2, and collision monitor packages are compiled into `ros2_ws/install/`.
5. **Python Virtual Environment**: Creates `.venv` and installs all Python dependencies from [`requirements.txt`](requirements.txt) / [`app/requirements.txt`](app/requirements.txt) (`PySide6`, `pyvista`, `pyvistaqt`, `vtk`, `pyqtgraph`, `numpy`, `scipy`, `pyserial`, `PyYAML`, `Pillow`, etc.).
6. **System Integration**: Installs the `Collarms` `.desktop` launcher and links `~/.local/bin/collarms` and `~/.local/bin/robotarm`.
7. **Self-Verification**: Runs the automated test suite (`run_tests.sh`) to confirm everything works cleanly.

---

## 2. Running the Application

### Software Simulation Mode (No hardware needed)
```bash
collarms --fake
```
*(or `robotarm --fake` / `./packaging/launch_app.sh --fake`)*

### Live Hardware Mode
```bash
collarms
```
*(or specify serial ports: `collarms --port-a /dev/ttyACM0 --port-b /dev/ttyACM1`)*

### Running Automated Tests
```bash
./run_tests.sh
```

---

## 3. Core Architecture & Capabilities

### Brain / Muscle Split & Closed-Loop Hardware Sync
* **Arduino Mega Firmware (`arduino_firmware/`)**: Executes low-level coordinated multi-axis Timer1 Bresenham/DDA step generation (`MOVE`, `MOVE_Q`, `JOG`, `STOP`, `HOME`, `GRIPPER`, `PING`) and streams AS5600 12-bit magnetic encoder, thermistor temperature, and driver current telemetry back at 50 Hz.
* **Host Control Application (`app/`)**: Performs kinematics, trajectory interpolation, program sequencing, telemetry persistence, 3D digital twin rendering, and collision management on the PC.
* **Dead-Man Heartbeat**: The host emits `PING <seq>` every 50 ms; if an Arduino loses heartbeat for >150 ms, it halts motors independently.

### Single Command Gate & Predictive Collision Guard ([`app/core/gate.py`](app/core/gate.py), [`app/core/ros_client.py`](app/core/ros_client.py))
* **Universal Chokepoint**: Every motion source—sliders, Step/Go-To buttons, Cartesian IK jog, Teach/Run two-lane programs, symmetric mirroring, homing, and Quad-Terminal commands—is validated through `CommandGate.check_move_viability` and dispatched through `CommandGate.submit_command`.
* **Surface-to-Surface Air-Gap Collision Zones**:
  * **FAR / SAFE** (`> 150 mm`): Normal speed (`1.0×`).
  * **CLOSE** (`90 – 150 mm`): Automatic `0.6×` speed scaling.
  * **DANGER** (`50 – 90 mm`): Automatic `0.8×` speed scaling + operator confirmation prompt.
  * **COLLISION / STOP** (`≤ 50 mm`): Predictive Guard blocks the move before hardware moves, triggers immediate controlled hold (`STOP`) on contact risk, and latches `E-STOP ENGAGED (CLICK TO CLEAR)` for explicit recovery.
* **Swept & In-Flight Target Protection**: Predictive Guard merges partial joint commands (`targets_dict`) with active in-flight targets, checks intermediate trajectory waypoints (`~10°` adaptive density), and evaluates against both the other arm's instantaneous pose and active target pose.

### Parallel Inverse Kinematics & Coordinated Execution ([`app/core/kinematics.py`](app/core/kinematics.py), [`app/core/arm_link.py`](app/core/arm_link.py))
* **Parallel IK Compilation**: `ArmKinematics.inverse_kinematics` caches static link-origin and tool-flange matrices, uses single-pass `SO(3)` Jacobian/FK evaluation (`_fk_ee_and_jacobian`), and solves all candidate seeds concurrently via a `ThreadPoolExecutor` (`_IK_EXECUTOR`), picking the converged joint branch closest to the current pose.
* **Parallel Multi-Axis Execution**: Both simulation (`FakeArmLink` / `scripts/arduino_simulator.py`) and firmware (`motion_engine.cpp`) synchronize all 6 joints on a shared progress profile so every joint starts, moves proportionally in parallel, and arrives simultaneously.

### Application Modes & 3D Digital Twin (`app/ui/`)
* **3D Digital Twin (`twin_view.py`)**: 60 FPS PyVista/VTK STL workcell viewport driven by encoder telemetry, automatic ROS 2 MoveIt collision workspace lifecycle management, and on-demand external RViz2 viewer button.
* **Monitor (`monitor_mode.py`)**: Live joint telemetry, thermal/current health badges, and PyQtGraph historical charts backed by SQLite (`3.0 Hz` sampling, `300 s` disk flush, `30`-day / `1500 MB` retention configurable in `arms.yaml`) with Pause/Clear controls and `0–240 W` dual-arm power graphing.
* **Manual Jog (`manual_mode.py`, `jog_panel.py`)**: 6-DOF sliders, Step/Go-To controls, Arm Home, parallel Cartesian XYZ/Rx IK jog, and Symmetric Movement mirroring.
* **Teach & Run Program (`teach_mode.py`, `run_mode.py`, `program.py`)**: Two-lane Arm A / Arm B sequencer supporting `MoveJ`, `MoveL` (SLERP), `MoveC` (3-point arc), `Gripper`, `Wait`, and cross-arm `Sync` barriers.
* **Analytics & Diagnosis (`analytics_mode.py`)**: Per-joint thermal, current, and lost-step health evaluation feeding the top-bar Arm A / Arm B health indicators.
* **Options (`show_hide_mode.py`)**:
  * **Show & Hide**: Customize panel/tab visibility and layout presets.
  * **Safety Options**: Toggle **Predictive Guard** and **Expert Mode** with independent nested checkboxes for **Live Slider Drag** (25 Hz continuous dragging with collision-boundary clamping and clean popup release), **Skip Danger Zone Confirmation Popups (50–90 mm)**, and **Suppress Blocking Warning Popups**.

---

## 4. Configuration & Data Paths (XDG Standards)
* **Config**: `~/.config/robotarm/arms.yaml` (auto-seeded from `app/config/arms.yaml.template`, including editable `monitoring.history_recording` parameters).
* **Data**: `~/.local/share/robotarm/{points,programs,logs,telemetry.db}` managed via [`app/core/storage.py`](app/core/storage.py) and [`app/core/telemetry.py`](app/core/telemetry.py).

---

## 5. Repository Structure

```text
.
├── app/
│   ├── config/
│   │   ├── arms.yaml.template       # Default YAML config & history recording settings
│   │   └── robot.urdf -> ../../ros2_ws/src/arm_description/urdf/robot.urdf
│   ├── core/                        # BACKEND - Zero Qt imports
│   │   ├── arm_link.py              # SerialArmLink (hardware) + FakeArmLink (coordinated sim)
│   │   ├── gate.py                  # Single CommandGate chokepoint & Predictive Guard
│   │   ├── kinematics.py            # Parallel DLS IK, FK, Jacobian, SLERP/circular planning
│   │   ├── program.py               # Two-lane program engine & deadlock validator
│   │   ├── protocol.py              # ASCII serial v2.0 encoder/decoder
│   │   ├── ros_client.py            # ROS 2 /joint_states + air-gap CollisionCalculator
│   │   ├── storage.py               # XDG config/data manager
│   │   └── telemetry.py             # SQLite telemetry history buffer & retention store
│   ├── main.py                      # Application entry point (--fake, --port-a, --port-b)
│   ├── requirements.txt             # Pinned Python dependencies
│   └── ui/                          # FRONTEND - PySide6 widgets & dark theme
│       ├── main_window.py           # Main shell (E-Stop, health/collision badges, splitter)
│       ├── theme.py                 # Dark QPalette & anti-artifact scroll-area helpers
│       ├── modes/                   # monitor, manual, teach, run, program, setup, analytics, show_hide
│       ├── resources/               # style.qss, Collarms_logo.jpeg, icon.png
│       └── widgets/                 # jog_panel, twin_view, terminal_panel, point_table, command_table
├── arduino_firmware/                # Arduino Mega 2560 firmware & protocol parser
├── packaging/                       # setup_all.sh, install.sh, launch_app.sh, desktop entry
├── ros2_ws/                         # ROS 2 workspace (arm_description, arm_moveit_config, arm_bringup)
├── scripts/                         # Virtual PTY Arduino simulator & workspace launchers
├── run_tests.sh                     # Automated headless pytest runner
└── tests/                           # Automated test suite (109 headless unit & UI tests)
```
