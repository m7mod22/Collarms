# Dual Robotic Arm Control System

A precision desktop control application for two stepper-driven robotic arms on Ubuntu, featuring industrial teach-and-repeat workflows, dual-lane program sequencing, MoveIt2 collision avoidance, and a single command safety gate.

---

## 1. Quick Start (Turnkey Setup on Any Ubuntu Machine)

To clone and run this application on any Ubuntu machine (Ubuntu 22.04 LTS or 24.04 LTS):

```bash
git clone https://github.com/m7mod22/test.git "Collarms Project"
cd "Collarms Project"
bash packaging/setup_all.sh
```

### What `setup_all.sh` automates:
1. **System Libraries**: Installs `python3-pip`, `python3-venv`, `build-essential`, and `libxcb-cursor0` (required for Qt6 X11 rendering).
2. **USB Permissions**: Configures `udev` rules and `dialout` group membership so Arduino USB serial ports (`/dev/ttyACM*`, `/dev/ttyUSB*`) are accessible without `sudo`.
3. **ROS2 & MoveIt2**: Detects or installs ROS2 (Jazzy for 24.04 Noble / Humble for 22.04 Jammy), along with `robot-state-publisher`, `rviz2`, and `moveit-core`.
4. **Python Virtual Environment**: Creates `.venv` and installs all dependencies from [`app/requirements.txt`](app/requirements.txt).
5. **System Integration**: Installs the `.desktop` launcher and links `~/.local/bin/robotarm`.
6. **Self-Verification**: Runs the automated test suite (`run_tests.sh`) to confirm everything works.

---

## 2. Running the Application

### Software Simulation Mode (No hardware needed)
```bash
robotarm --fake
```
*(or `./packaging/launch_app.sh --fake`)*

### Live Hardware Mode
```bash
robotarm
```
*(or specify ports: `robotarm --port-a /dev/ttyACM0 --port-b /dev/ttyACM1`)*

### Running Automated Tests
```bash
./run_tests.sh
```

---

## 3. Core Architecture & Safety Principles

1. **Brain / Muscle Split**:
   * The Arduino Mega never plans trajectories or makes high-level decisions. It executes low-level primitives (`MOVE`, `JOG`, `STOP`, `HOME`, `GRIPPER`, `PING`) and reports sensor telemetry back.
   * All kinematics, trajectory planning, program logic, and collision management run on the laptop.
2. **Single Command Gate ([`app/core/gate.py`](app/core/gate.py))**:
   * Every motion source (manual jog, sliders, program runner) must pass through `gate.py`.
   * Evaluates MoveIt2's `/safety_state`:
     * `SAFE`: Normal speed.
     * `SLOW`: Speed automatically scaled down (default $0.3\times$).
     * `STOP`: Motion blocked; immediate controlled deceleration hold.
3. **Dead-Man Heartbeat**:
   * The control thread emits `PING <seq>` every 50 ms.
   * If an Arduino does not receive a ping within 150 ms, it independently stops all motors in hardware.
4. **Controlled Deceleration Stop, Never Auto-Home**:
   * When faults or collision risks arise, motors hold their position in place — never returning to home automatically.
5. **MoveIt2 Scope**:
   * Used strictly for `/check_state_validity` collision checks. All kinematics (FK/IK/Jacobian) are implemented in pure Python.
6. **Linux Standards**:
   * Configuration lives in `~/.config/robotarm/arms.yaml` (seeded from `app/config/arms.yaml.template`).
   * Points and programs live in `~/.local/share/robotarm/{points,programs,logs}/`, managed exclusively through `app/core/storage.py`.

---

## 4. Repository Structure

```text
.
├── app/
│   ├── config/
│   │   ├── arms.yaml.template       # Default configuration template
│   │   └── robot.urdf -> ../../ros2_ws/src/arm_description/urdf/robot.urdf
│   ├── core/                        # BACKEND - Zero Qt imports
│   │   ├── arm_link.py              # SerialArmLink (hardware) + FakeArmLink (simulation)
│   │   ├── gate.py                  # Single chokepoint for all motion commands
│   │   ├── kinematics.py            # FK / IK / Jacobian in pure Python
│   │   ├── program.py               # Two-lane program model & runner
│   │   ├── protocol.py              # ASCII serial command serializer/deserializer
│   │   ├── ros_client.py            # ROS2 /joint_states and collision safety bridge
│   │   └── storage.py               # XDG path manager (arms.yaml, points, programs)
│   ├── main.py                      # Main bootstrapper (--fake support)
│   ├── requirements.txt             # Pinned Python dependencies
│   └── ui/                          # FRONTEND - Display & user inputs only
│       ├── main_window.py           # Shell window (E-stop, status badges, mode tabs)
│       ├── modes/                   # Setup, Manual, Teach, Program, Run, Monitor
│       ├── resources/               # style.qss (dark industrial theme), icon.png
│       └── widgets/                 # Jog panel, point table, terminal, twin view
├── arduino_firmware/
│   ├── README.md                    # Serial protocol specification
│   ├── arm_a/arm_a.ino              # Arduino sketch for Arm A
│   └── arm_b/arm_b.ino              # Arduino sketch for Arm B
├── packaging/
│   ├── install.sh                   # Desktop shortcut & icon installer
│   ├── launch_app.sh                # Main executable shell launcher
│   ├── robotarm.desktop             # XDG desktop shortcut
│   └── setup_all.sh                 # Turnkey workstation environment installer
├── ros2_ws/                         # ROS2 workspace (RViz twin + MoveIt collision node)
├── run_tests.sh                     # Automated pytest runner
└── tests/                           # Headless unit test suite
```
