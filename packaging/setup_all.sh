#!/usr/bin/env bash
# ==============================================================================
# Dual Robotic Arm Control System - Complete Automated Environment Setup
# ==============================================================================
# This script sets up a complete, turnkey development and runtime environment
# on a fresh Ubuntu machine (Ubuntu 22.04 LTS Jammy or 24.04 LTS Noble).
#
# What it automates:
# 1. Installs essential system libraries (Python venv, build tools, libxcb-cursor0).
# 2. Configures USB serial permissions (dialout group + udev rules).
# 3. Detects / installs ROS2 (Jazzy for Noble 24.04, Humble for Jammy 22.04).
# 4. Installs required ROS2 / MoveIt packages (robot-state-publisher, rviz2, moveit).
# 5. Creates Python virtual environment (.venv) and installs all app requirements.
# 6. Installs the desktop application launcher and CLI symlink (~/.local/bin/robotarm).
# 7. Executes automated test suite to verify the installation.
# ==============================================================================

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PROJECT_ROOT"

echo "======================================================================"
echo "    Dual Robotic Arm System - Automated Workstation Setup"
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
echo "[+] Step 1/6: Installing core system dependencies via apt..."
sudo apt-get update -y
sudo apt-get install -y \
    curl \
    git \
    build-essential \
    python3-pip \
    python3-venv \
    python3-dev \
    libxcb-cursor0 \
    udev

# --- 3. Configure USB Serial Permissions ---
echo ""
echo "[+] Step 2/6: Configuring USB serial permissions..."
# Add user to dialout group
sudo usermod -a -G dialout "$USER" || true

# Install udev rule allowing immediate non-root access to Arduino USB serial ports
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

# --- 4. Verify / Install ROS2 ---
echo ""
echo "[+] Step 3/6: Checking ROS2 installation..."
ROS_SETUP="/opt/ros/$TARGET_ROS_DISTRO/setup.bash"

if [ ! -f "$ROS_SETUP" ]; then
    echo "  [*] ROS2 $TARGET_ROS_DISTRO not found. Setting up official ROS2 repositories..."
    sudo apt-get install -y software-properties-common
    sudo add-apt-repository universe -y
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $UBUNTU_CODENAME main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt-get update -y
    echo "  [+] Installing ros-$TARGET_ROS_DISTRO-desktop..."
    sudo apt-get install -y "ros-$TARGET_ROS_DISTRO-desktop"
fi

# Install ROS2 robotics & visualization packages needed by project
echo "  [+] Ensuring ROS2 packages are installed..."
sudo apt-get install -y \
    "ros-$TARGET_ROS_DISTRO-robot-state-publisher" \
    "ros-$TARGET_ROS_DISTRO-joint-state-publisher" \
    "ros-$TARGET_ROS_DISTRO-rviz2" \
    "ros-$TARGET_ROS_DISTRO-moveit-core" \
    "ros-$TARGET_ROS_DISTRO-moveit-ros-planning" \
    python3-colcon-common-extensions || true

# --- 5. Python Virtual Environment Setup ---
echo ""
echo "[+] Step 4/6: Setting up Python virtual environment..."
if [ ! -d ".venv" ]; then
    python3 -m venv .venv
    echo "  [+] Created virtual environment in .venv/"
fi

# Upgrade pip & install all dependencies
.venv/bin/pip install --upgrade pip setuptools wheel
.venv/bin/pip install -r app/requirements.txt
echo "  [+] All Python dependencies installed successfully."

# --- 6. Desktop Integration & Launchers ---
echo ""
echo "[+] Step 5/6: Installing desktop shortcut and CLI command..."
bash packaging/install.sh

# --- 7. Run Verification Test Suite ---
echo ""
echo "[+] Step 6/6: Running test suite to verify installation..."
bash run_tests.sh

echo ""
echo "======================================================================"
echo "    INSTALLATION COMPLETE & FULLY VERIFIED!"
echo "======================================================================"
echo "You can now run:"
echo "  robotarm --fake     (Run software simulation mode)"
echo "  robotarm            (Run with physical hardware connected)"
echo "======================================================================"
