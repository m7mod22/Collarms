#!/usr/bin/env bash
# ==============================================================================
# Dual Robotic Arm Control System - ROS 2 Workspace & RViz2 Launcher
# ==============================================================================
set -e

SCRIPT_DIR="$(cd -P "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -P "$SCRIPT_DIR/.." && pwd)"
WS_DIR="$PROJECT_ROOT/ros2_ws"

# 1. Source ROS 2 base installation
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "/opt/ros/jazzy/setup.bash"
elif [ -f "/opt/ros/humble/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "/opt/ros/humble/setup.bash"
else
    echo "Error: No ROS 2 installation found in /opt/ros" >&2
    exit 1
fi

# 2. Source local built workspace and export paths
if [ -f "$WS_DIR/install/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "$WS_DIR/install/setup.bash"
    if [ -d "$WS_DIR/install/moveit_plugins" ]; then
        export AMENT_PREFIX_PATH="$WS_DIR/install/moveit_plugins:${AMENT_PREFIX_PATH:-}"
        export LD_LIBRARY_PATH="$WS_DIR/install/moveit_plugins/lib:${LD_LIBRARY_PATH:-}"
    fi
    if [ -d "$WS_DIR/install/moveit_ros_move_group" ]; then
        export AMENT_PREFIX_PATH="$WS_DIR/install/moveit_ros_move_group:${AMENT_PREFIX_PATH:-}"
        export LD_LIBRARY_PATH="$WS_DIR/install/moveit_ros_move_group/lib:${LD_LIBRARY_PATH:-}"
    fi
else
    echo "Error: Workspace not built. Missing $WS_DIR/install/setup.bash" >&2
    exit 1
fi

# 3. Launch the full arm system
# Defaults to use_fake_joint_states:=false and launch_rviz:=false (companion RViz window launched cleanly on demand)
exec ros2 launch arm_bringup arm_system.launch.py use_fake_joint_states:=false launch_rviz:=false "$@"
