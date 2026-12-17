# Collarms — Dual Robotic Arm Control System

**Collarms** is an Ubuntu desktop control suite for operating **two 6-DOF stepper-driven robotic arms** working together in a shared workspace. It combines a dark-themed PySide6 interface, a real-time 60 FPS 3D PyVista/VTK digital twin, ROS 2 + MoveIt 2 collision avoidance, parallel Inverse Kinematics, passive Dual Delta-Pen teleoperation, dual-lane program sequencing, and SQLite live & historical telemetry replay—plus a full software simulator (`--fake`) so everything can be developed and tested without physical hardware.

---

## 1. Key Concepts (How Collarms Works)

If you are new to the project, these 7 core ideas explain the entire architecture:

1. **Brain / Muscle Separation (PC vs. Arduino)**
   * **Brain (Ubuntu App in `app/` + ROS 2):** Handles Inverse Kinematics, collision prediction, trajectory planning, program sequencing, 3D rendering, and database logging.
   * **Muscle (Two Arduino Mega 2560s in `arduino_firmware/`):** Only executes low-level step pulses (`Timer1` Bresenham/DDA) and streams back encoder, temperature, current, and Delta-Pen sensor readings at `50 Hz`.
   * **Why:** Keeping heavy math off the microcontroller ensures deterministic stepper timing while making kinematics and safety logic easy to upgrade on the PC.

2. **Single `CommandGate` Safety Chokepoint (`app/core/gate.py`)**
   * Every motion command—whether from a UI slider, `-`/`+` step button, Cartesian XYZ jog, Delta-Pen controller, Teach/Run program, homing, or terminal—must pass through `CommandGate.check_move_viability()` before `CommandGate.submit_command()` sends it to the arm.
   * No UI widget or background loop can bypass the gate.

3. **Surface-to-Surface Air-Gap Collision Zones (`app/core/ros_client.py`)**
   * Collision distance is measured as the **air gap between arm surfaces** (centerline distance minus `95.0 mm`), verified by both a `50 Hz` analytical link-segment calculator and MoveIt 2 STL mesh checks (`/safety_state`):

   | Zone | Surface Air Gap | Speed Scale | System Behavior |
   | :--- | :--- | :--- | :--- |
   | **SAFE / FAR** | `> 150 mm` | `1.0×` | Normal motion |
   | **CLOSE** | `90 – 150 mm` | `0.6×` | Automatic slowdown applied to active & new moves |
   | **DANGER** | `50 – 90 mm` | `0.8×` | Slowdown + operator confirmation prompt (unless overridden in Expert Mode) |
   | **COLLISION / STOP** | `≤ 50 mm` | `0.0×` | Predictive Guard blocks move before start; active contact latches **`E-STOP ENGAGED (CLICK TO CLEAR)`** |

4. **Shared World Frame `(0, 0, 0)`**
   * The world origin sits at the **midpoint between Arm A and Arm B** (`1.2 m` apart, facing each other). Both arms' URDF transforms, 3D twin meshes, collision checks, and symmetric mirroring reference this shared coordinate frame.

5. **Teach in Joint Angles, Visualize in 3D**
   * Saved points store **actual joint angles** (`J1–J6` from AS5600 encoders) rather than only Cartesian `XYZ`. Cartesian coordinates are shown for reference, ensuring physical repeatability even if kinematic parameters are tuned or swapped later.
   * Both the 3D Digital Twin and UI angle readouts track `encoder_angles_deg` directly so the screen always matches physical reality.

6. **Hybrid Delta-Pen Teleoperation (`app/core/teleop.py`)**
   * Each arm can be guided in real time by a passive (unpowered) Delta-Pen stylus wired into its Arduino:
     * Stylus **X / Y / Z** translation drives **J1–J4** via 4-DOF Damped Least Squares (DLS) position IK.
     * Stylus **Pitch → J5** and **Roll → J6** map directly to the wrist joints to avoid orientation singularities and wrist flips.
     * A **Clutch** button pauses motion and continuously re-anchors the rest origin for bump-free resumption.

7. **Two-Lane Sequencing & `Sync` Barriers (`app/core/program.py`)**
   * Programs run **Arm A** and **Arm B** as two parallel command lanes (`MoveJ`, `MoveL` SLERP, `MoveC` 3-point arc, `Gripper`, `Wait`, `Sync`). A built-in **deadlock validator** checks cross-arm `Sync` pairings before execution begins.

---

## 2. Quick Start (Ubuntu 22.04 / 24.04)

Clone the repository and run the turnkey installer:

```bash
git clone https://github.com/m7mod22/Collarms.git "Collarms Project"
cd "Collarms Project"
bash packaging/setup_all.sh
```

### What `packaging/setup_all.sh` automates:
1. **System & Graphics Libraries**: Installs Python build tools, Qt6 cursor/XKB runtime packages (`libxcb-cursor0`, `libxkbcommon-x11-0`), and OpenGL/VTK libraries (`libgl1`, `libglu1-mesa`, `libegl1`).
2. **USB Serial Permissions**: Installs `udev` rules and adds your user to `dialout` so Arduino ports (`/dev/ttyACM*`, `/dev/ttyUSB*`) work without `sudo`.
3. **ROS 2 & MoveIt 2**: Installs ROS 2 (`Jazzy` on Ubuntu 24.04 / `Humble` on Ubuntu 22.04), `rviz2`, `xacro`, `tf2-ros`, and MoveIt 2 packages.
4. **ROS 2 Workspace Build**: Sanitizes active virtualenvs and builds `ros2_ws/` via `rosdep` + `colcon build`.
5. **Python Environment**: Creates `.venv/` and installs pinned dependencies from [`requirements.txt`](requirements.txt) / [`app/requirements.txt`](app/requirements.txt) (`PySide6`, `pyvista`, `pyvistaqt`, `vtk`, `pyqtgraph`, `numpy`, `scipy`, `pyserial`, `PyYAML`, `Pillow`, `platformdirs`).
6. **Desktop Launcher**: Installs the `Collarms` desktop entry and symlinks `~/.local/bin/collarms` and `~/.local/bin/robotarm`.
7. **Self-Verification**: Runs `./run_tests.sh` to confirm the setup passes all automated checks.

---

## 3. Running & Testing

```bash
# Software simulation mode (no physical Arduinos required)
collarms --fake

# Live hardware mode (auto-detects USB ports, or pass them explicitly)
collarms
collarms --port-a /dev/ttyACM0 --port-b /dev/ttyACM1

# Headless automated test suite
./run_tests.sh
```

*(You can also launch via `robotarm --fake` or `./packaging/launch_app.sh --fake`.)*

---

## 4. Technical Architecture Deep Dive

### Hardware, Firmware & Serial Protocol (`arduino_firmware/`, `app/core/protocol.py`)
* **PCB v2 (`arm_controller_24v`) Driver Architecture:** Joints 1, 3, 4, 5, 6 (NEMA 17) run on 5× socketed `DRV8825` drivers (`STEP` `D22,D24..D27`, `DIR` `D28,D30..D33`, `~FAULT` `D38,D40..D43`, shared `~EN` `D34`, shared `M0..M2` `D35..D37`), while Joint 2 (high-torque NEMA 23) runs via an external opto-isolated `TB6600` (`PUL+` `D23`, `DIR+` `D29`, `ENA+` `D39`).
* **Multiplexed 400 kHz I²C Encoders:** Six 12-bit `AS5600` magnetic encoders (`0x36`) connect through a `TCA9548A` I²C multiplexer (`0x70`) on hardware `D20 (SDA) / D21 (SCL)` with `D44` hardware reset recovery (`Wire.setWireTimeout`).
* **Sensors, Actuators & STM32 Co-Processor:**
  * `A0–A5`: 6× `100 kΩ B3950` motor NTC thermistors (`10 kΩ 1%` pull-ups).
  * `STM32F103C8T6` (`MOT_RTN` domain): Samples 6× `0.2 Ω 5 W` low-side current shunts (`PA0..PA5`), streams CRC-8 telemetry over `Serial1` (`115200` baud on `D18/D19`), and triggers hardware `OC_ALERT` (`PB12` → Mega `D2 INT0`).
  * `A8–A13` + `D47–D49` (`INPUT_PULLUP`): 6 Delta-Pen potentiometers (3 Delta + Pitch + Roll + Scale, no Yaw) and 3 buttons (`D48` Clutch, `D49` Gripper, `D47` Start/End Operation), streamed as `CTRL` packets.
  * `D45` active buzzer & `D46` `MG996R` gripper servo (isolated `5–6 V` rail, direct `Timer5 OC5A` hardware PWM leaving `Timer1` dedicated to the 10 kHz stepper DDA ISR).
* **Unified Protocol 2.1 & Dead-Man Watchdog:** `250000` baud USB CDC with `#<seq>` + CRC-8 (`*XX`), `READY` → `CFG*` → `CFG_DONE` handshake, and `50 ms` `PING` heartbeat (`150 ms` timeout halts all axes independently).

### Kinematics & Predictive Collision Guard (`app/core/kinematics.py`, `app/core/gate.py`)
* **Parallel IK Compilation:** `ArmKinematics.inverse_kinematics` caches static link/tool matrices, computes single-pass `SO(3)` FK + Jacobian (`_fk_ee_and_jacobian`), and evaluates all candidate seeds in parallel via `ThreadPoolExecutor`, returning the converged branch closest to the current pose.
* **Coordinated Parallel Motion:** Both `FakeArmLink` (time-synchronized S-curve interpolation) and Arduino firmware (`mega_arm/src/motion.cpp`) scale axis speeds proportionally so all 6 joints start and reach their targets simultaneously.
* **Swept & In-Flight Gate Checks:** `CommandGate.check_move_viability` merges partial commands (`targets_dict`) with active in-flight targets, sweeps intermediate waypoints every `~10°`, validates joint limits (`[-180°, 180°]`), checks symmetric follower arms before moving the leader, and evaluates predicted clearance against both the other arm's current pose and active target pose.

### UI Modes & Digital Twin (`app/ui/`)
* **Top Header & Quad Terminals (`main_window.py`, `terminal_panel.py`):** Global **E-Stop** latch/clear button, **Home Both Arms**, per-arm state (`IDLE`, `MANUAL`, `RUNNING`, `FAULT`) & health badges, live air-gap **Collision** badge, **1 Hz system clock**, and a 4-pane collapsible terminal with Arm A / Arm B / Safety / System filters.
* **3D Digital Twin (`twin_view.py`):** 60 FPS PyVista/VTK Kinova Gen3 STL workcell driven by encoder telemetry, auto-managed ROS 2 MoveIt 2 launch/shutdown, and an on-demand **Launch External RViz2** button.
* **Monitor (`monitor_mode.py`):** Live `12V NEMA 17` per-joint current, temperature, and power readouts, `60 s` rolling charts, fixed `0–240 W` Total Arm Power charts, Pause/Resume & Clear History controls, backed by a non-blocking RAM ring buffer + background SQLite writer (`3.0 Hz` sampling, `300 s` flush, `30`-day / `1500 MB` retention).
* **Manual Control (`manual_mode.py`):**
  * **Manual Jog (`jog_panel.py`):** 6-DOF sliders, `-`/`+` step & Go-To controls, Arm Home, parallel Cartesian `XYZ/Rx` IK jog, and Symmetric Movement mirroring (all obeying the per-arm Jog Speed bar).
  * **Delta Teleop (`delta_teleop_panel.py`):** Dual-arm Delta-Pen workspace with Arm Speed Response (`%` and `deg/s`), Gripper Close Target %, Start/End Operation timer, and a collapsible **Operation History** drawer saved to `teleop_operations.json`.
* **Teach & Run Program (`teach_mode.py`, `run_mode.py`):** Two-lane authoring table (Teach) separated cleanly from execution & live step tracking (Run Program).
* **Analytics & Diagnosis (`analytics_mode.py`, `historical_graphs_panel.py`):**
  * **Health & Diagnosis:** Per-joint diagnostic cards and exportable event log.
  * **Historical Graphs:** Non-blocking past-timestamp replay (`Start`/`End` pickers, `1 minute` to `Full Range` windows, `1x–300x` playback speeds, sliding high-res gap-aware SQLite queries) plus an **Operation:** selector to jump directly to any recorded Delta-Pen operation number.
* **Options (`show_hide_mode.py`):**
  * **Show & Hide:** Toggle panels, terminals, and layout presets.
  * **Safety Options:** Toggle **Predictive Guard** and **Expert Mode** with independent nested checkboxes for **Live Slider Drag** (`25 Hz` with collision-boundary clamping), **Skip Danger Zone Confirmation Popups (50–90 mm)**, and **Suppress Blocking Warning Popups**.

---

## 5. Configuration & Data Paths (XDG Standards)
* **Configuration:** `~/.config/robotarm/arms.yaml` (auto-created from [`app/config/arms.yaml.template`](app/config/arms.yaml.template)).
* **Persistent Data:** `~/.local/share/robotarm/`
  * `points/` & `programs/` — Saved joint waypoints and two-lane JSON programs
  * `monitoring/history.db` — SQLite live & historical motor telemetry database
  * `teleop_operations.json` — Recorded Delta-Pen operations (number, start/end timestamps, duration)
  * `logs/` — Diagnostic exports and runtime logs

---

## 6. Project Structure

```text
.
├── app/
│   ├── main.py                              # Application entry point (--fake, --port-a, --port-b)
│   ├── requirements.txt                     # Pinned Python dependencies
│   ├── config/
│   │   ├── arms.yaml.template               # Default hardware, safety, monitoring & teleop config
│   │   └── robot.urdf                       # Symlink to ros2_ws dual-arm URDF
│   ├── core/                                # Headless backend (zero Qt dependencies)
│   │   ├── arm_link.py                      # SerialArmLink (hardware) & FakeArmLink (coordinated sim)
│   │   ├── gate.py                          # Single CommandGate chokepoint, Predictive Guard & E-Stop
│   │   ├── kinematics.py                    # Parallel DLS IK, 4-DOF teleop IK, FK, SLERP/circular planning
│   │   ├── program.py                       # Two-lane program engine & deadlock validator
│   │   ├── protocol.py                      # ASCII serial v2.0 & Delta CTRL packet parser/encoder
│   │   ├── ros_client.py                    # ROS 2 /joint_states & MoveIt 2 CollisionCalculator
│   │   ├── storage.py                       # XDG config, points, programs & teleop_operations store
│   │   ├── telemetry.py                     # SQLite history.db buffer, retention & gap-aware queries
│   │   └── teleop.py                        # DualDeltaTeleopController & operation session tracking
│   └── ui/                                  # PySide6 dark-themed desktop interface
│       ├── main_window.py                   # Main shell (E-Stop, badges, clock, splitter, terminals)
│       ├── theme.py                         # Dark QPalette & scroll-area anti-artifact helpers
│       ├── dialogs/                         # Calibration, confirmation, deadlock, fault & save/load dialogs
│       ├── modes/                           # monitor, manual, teach, run, program, setup, analytics, show_hide
│       ├── resources/                       # style.qss, Collarms_logo.jpeg, icon.png
│       └── widgets/                         # twin_view, jog_panel, delta_teleop_panel, historical_graphs_panel,
│                                            # command_table, point_table, terminal_panel, terminal_widget
├── arduino_firmware/                        # PCB v2 dual-MCU firmware (Mega 2560 + STM32F103C8T6)
│   ├── mega_arm/                            # mega_arm.ino + src/ (Timer1 DDA, Timer5 PWM, TCA9548A, STM32 link)
│   ├── stm32_current_monitor/               # Blue Pill 6-channel 0.2R shunt ADC + OC_ALERT + USART1
│   ├── PROTOCOL_2_1.md
│   └── README.md
├── packaging/                               # Ubuntu setup, install, launch & desktop integration scripts
│   ├── install.sh
│   ├── launch_app.sh
│   ├── robotarm.desktop
│   └── setup_all.sh
├── ros2_ws/src/                             # ROS 2 + MoveIt 2 dual-arm packages (URDF, STL meshes, collision monitor)
│   ├── arm_bringup/
│   ├── arm_collision_monitor/
│   ├── arm_description/
│   ├── arm_moveit_config/
│   └── moveit_configs_utils/
├── scripts/                                 # Virtual PTY Arduino simulator & ROS 2 launch helpers
│   ├── arduino_simulator.py
│   ├── gen_urdf.sh
│   ├── launch_simulator.sh
│   ├── launch_workspace.sh
│   └── robot.urdf.xacro
├── tests/                                   # Automated headless unit & UI test suite
├── PROJECT_SPEC_PROMPT.md                   # Core architecture & design specification
├── pytest.ini
├── requirements.txt
└── run_tests.sh                             # Headless pytest runner
```
