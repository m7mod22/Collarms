#!/usr/bin/env bash
# ==============================================================================
# Collarms - Dual Robotic Arm Control System - Complete Automated Setup
# ==============================================================================
# This script sets up a complete, turnkey development and runtime environment
# on a fresh Ubuntu machine (Ubuntu 22.04 LTS Jammy or 24.04 LTS Noble).
#
# What it automates:
# 1. Installs essential system, OpenGL/VTK, and Qt6 X11 dependencies via apt.
# 2. Configures USB serial permissions (dialout group + udev rules).
# 3. Detects / installs ROS 2 (Jazzy for Noble 24.04, Humble for Jammy 22.04)
#    plus all required MoveIt 2, RViz2, URDF/xacro, and colcon packages.
# 4. Resolves rosdep dependencies and builds ros2_ws/ via colcon build.
# 5. Creates Python virtual environment (.venv) and installs all requirements.
# 6. Installs the desktop application launcher and CLI commands (collarms / robotarm).
# 7. Executes the full automated test suite to verify the installation.
# ==============================================================================

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"

echo "======================================================================"
echo "    Collarms Dual Robotic Arm System - Automated Workstation Setup"
echo "======================================================================"

# --- 1. Detect Operating System & Architecture ---
if [ ! -f /etc/os-release ]; then
    echo "[-] Error: /etc/os-release not found. This installer requires Linux." >&2
    exit 1
fi

# shellcheck source=/dev/null
. /etc/os-release

if [ "$ID" != "ubuntu" ]; then
    echo "[-] Warning: Detected $NAME ($ID). This installer is tuned for Ubuntu."
fi

UBUNTU_CODENAME="${UBUNTU_CODENAME:-$VERSION_CODENAME}"
echo "[+] Detected OS: $NAME $VERSION_ID ($UBUNTU_CODENAME)"

# Determine appropriate ROS2 distribution
TARGET_ROS_DISTRO="jazzy"
if [ "$UBUNTU_CODENAME" = "jammy" ]; then
    TARGET_ROS_DISTRO="humble"
elif [ "$UBUNTU_CODENAME" = "noble" ]; then
    TARGET_ROS_DISTRO="jazzy"
fi

# --- 2. Install System APT Packages ---
echo ""
echo "[+] Step 1/7: Installing core system, Qt6, and OpenGL/VTK dependencies via apt..."
sudo apt-get update -y
sudo apt-get install -y \
    curl \
    git \
    build-essential \
    cmake \
    python3-pip \
    python3-venv \
    python3-dev \
    python3-pil \
    libxcb-cursor0 \
    libxkbcommon-x11-0 \
    libgl1 \
    libglu1-mesa \
    libegl1 \
    libxrender1 \
    libxcursor1 \
    libxi6 \
    libfontconfig1 \
    libdbus-1-3 \
    udev

# --- 3. Configure USB Serial Permissions ---
echo ""
echo "[+] Step 2/7: Configuring USB serial permissions..."
sudo usermod -a -G dialout "$USER" || true

UDEV_RULE_FILE="/etc/udev/rules.d/99-robotarm-serial.rules"
if [ ! -f "$UDEV_RULE_FILE" ]; then
    echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", MODE="0666", GROUP="dialout"' | sudo tee "$UDEV_RULE_FILE" >/dev/null
    echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", MODE="0666", GROUP="dialout"' | sudo tee -a "$UDEV_RULE_FILE" >/dev/null
    echo 'SUBSYSTEM=="tty", KERNEL=="ttyACM[0-9]*", MODE="0666", GROUP="dialout"' | sudo tee -a "$UDEV_RULE_FILE" >/dev/null
    echo 'SUBSYSTEM=="tty", KERNEL=="ttyUSB[0-9]*", MODE="0666", GROUP="dialout"' | sudo tee -a "$UDEV_RULE_FILE" >/dev/null
    sudo udevadm control --reload-rules || true
    sudo udevadm trigger || true
    echo "  [+] Installed USB serial udev rules ($UDEV_RULE_FILE)."
fi

# --- 4. Verify / Install ROS 2 & MoveIt 2 ---
echo ""
echo "[+] Step 3/7: Checking ROS 2 ($TARGET_ROS_DISTRO) & MoveIt 2 installation..."
ROS_SETUP="/opt/ros/$TARGET_ROS_DISTRO/setup.bash"

if [ ! -f "$ROS_SETUP" ]; then
    echo "  [*] ROS 2 $TARGET_ROS_DISTRO not found. Setting up official ROS 2 repositories..."
    sudo apt-get install -y software-properties-common
    sudo add-apt-repository universe -y
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $UBUNTU_CODENAME main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt-get update -y
    echo "  [+] Installing ros-$TARGET_ROS_DISTRO-desktop..."
    sudo apt-get install -y "ros-$TARGET_ROS_DISTRO-desktop"
fi

echo "  [+] Ensuring all required ROS 2 & MoveIt 2 packages are installed..."
sudo apt-get install -y \
    "ros-$TARGET_ROS_DISTRO-robot-state-publisher" \
    "ros-$TARGET_ROS_DISTRO-joint-state-publisher" \
    "ros-$TARGET_ROS_DISTRO-joint-state-publisher-gui" \
    "ros-$TARGET_ROS_DISTRO-rviz2" \
    "ros-$TARGET_ROS_DISTRO-xacro" \
    "ros-$TARGET_ROS_DISTRO-tf2-ros" \
    "ros-$TARGET_ROS_DISTRO-srdfdom" \
    "ros-$TARGET_ROS_DISTRO-launch-param-builder" \
    "ros-$TARGET_ROS_DISTRO-moveit-core" \
    "ros-$TARGET_ROS_DISTRO-moveit-ros-planning" \
    "ros-$TARGET_ROS_DISTRO-moveit-ros-move-group" \
    "ros-$TARGET_ROS_DISTRO-moveit-kinematics" \
    "ros-$TARGET_ROS_DISTRO-moveit-planners-ompl" \
    "ros-$TARGET_ROS_DISTRO-moveit-plugins" \
    "ros-$TARGET_ROS_DISTRO-moveit-ros-visualization" \
    "ros-$TARGET_ROS_DISTRO-moveit-configs-utils" \
    python3-colcon-common-extensions \
    python3-rosdep

# --- 5. Build Local ROS 2 Workspace ---
echo ""
echo "[+] Step 4/7: Installing rosdep dependencies and building ros2_ws/..."
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init || true
fi
rosdep update || true
(
    set +u
    unset VIRTUAL_ENV CONDA_PREFIX
    export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
    # shellcheck source=/dev/null
    source "$ROS_SETUP"
    set -u
    cd "$PROJECT_ROOT/ros2_ws"
    rosdep install --from-paths src --ignore-src -r -y || true
    colcon build
)
echo "  [+] ROS 2 workspace built cleanly in ros2_ws/install/."

# --- 6. Python Virtual Environment Setup ---
echo ""
echo "[+] Step 5/7: Setting up Python virtual environment (.venv)..."
if [ ! -d ".venv" ]; then
    python3 -m venv .venv
    echo "  [+] Created virtual environment in .venv/"
fi

.venv/bin/pip install --upgrade pip setuptools wheel
.venv/bin/pip install -r requirements.txt
echo "  [+] All Python dependencies installed successfully."

# Ensure scripts are executable
chmod +x "$PROJECT_ROOT/run_tests.sh" "$PROJECT_ROOT"/packaging/*.sh "$PROJECT_ROOT"/scripts/*.sh 2>/dev/null || true

# --- 7. Desktop Integration & Launchers ---
echo ""
echo "[+] Step 6/7: Installing desktop shortcut and CLI commands..."
bash packaging/install.sh

# --- 8. Run Verification Test Suite ---
echo ""
echo "[+] Step 7/7: Running automated test suite to verify installation..."
QT_QPA_PLATFORM=offscreen bash run_tests.sh

echo ""
echo "======================================================================"
echo "    INSTALLATION COMPLETE & FULLY VERIFIED!"
echo "======================================================================"
echo "You can now run:"
echo "  collarms --fake     (Run software simulation mode)"
echo "  collarms            (Run with physical hardware connected)"
echo "======================================================================"
