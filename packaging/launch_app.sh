#!/usr/bin/env bash
# ==============================================================================
# Dual Robotic Arm Control System - Desktop Launcher Script
# ==============================================================================
# 1. Resolves symlinks so it works whether called directly or via ~/.local/bin/robotarm.
# 2. Sources the ROS2 environment (e.g. ROS Jazzy / Humble).
# 3. Activates the Python virtual environment if one exists.
# 4. Sets PYTHONPATH to the project root.
# 5. Executes the PySide6 application (app/main.py).
# ==============================================================================

set -e

# Resolve repository root directory, handling symlinks
SOURCE="${BASH_SOURCE[0]}"
while [ -h "$SOURCE" ]; do
    DIR="$(cd -P "$(dirname "$SOURCE")" && pwd)"
    SOURCE="$(readlink "$SOURCE")"
    [[ $SOURCE != /* ]] && SOURCE="$DIR/$SOURCE"
done
SCRIPT_DIR="$(cd -P "$(dirname "$SOURCE")" && pwd)"
PROJECT_ROOT="$(cd -P "$SCRIPT_DIR/.." && pwd)"
cd "$PROJECT_ROOT"

# --- 1. Source ROS2 Environment ---
ROS_SOURCED=0
if [ -n "$ROS_DISTRO" ] && [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "/opt/ros/$ROS_DISTRO/setup.bash"
    ROS_SOURCED=1
elif [ -f "/opt/ros/jazzy/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "/opt/ros/jazzy/setup.bash"
    ROS_SOURCED=1
elif [ -f "/opt/ros/humble/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "/opt/ros/humble/setup.bash"
    ROS_SOURCED=1
fi

if [ "$ROS_SOURCED" -eq 0 ]; then
    echo "[launch_app.sh] Warning: No active ROS2 environment found in /opt/ros. Running in standalone mode." >&2
fi

# Source local ROS2 workspace build if available
if [ -f "$PROJECT_ROOT/ros2_ws/install/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "$PROJECT_ROOT/ros2_ws/install/setup.bash"
    if [ -d "$PROJECT_ROOT/ros2_ws/install/moveit_plugins" ]; then
        export AMENT_PREFIX_PATH="$PROJECT_ROOT/ros2_ws/install/moveit_plugins:${AMENT_PREFIX_PATH:-}"
        export LD_LIBRARY_PATH="$PROJECT_ROOT/ros2_ws/install/moveit_plugins/lib:${LD_LIBRARY_PATH:-}"
    fi
    if [ -d "$PROJECT_ROOT/ros2_ws/install/moveit_ros_move_group" ]; then
        export AMENT_PREFIX_PATH="$PROJECT_ROOT/ros2_ws/install/moveit_ros_move_group:${AMENT_PREFIX_PATH:-}"
        export LD_LIBRARY_PATH="$PROJECT_ROOT/ros2_ws/install/moveit_ros_move_group/lib:${LD_LIBRARY_PATH:-}"
    fi
fi

# --- 2. Activate Python Virtual Environment ---
if [ -d "$PROJECT_ROOT/.venv" ] && [ -f "$PROJECT_ROOT/.venv/bin/activate" ]; then
    # shellcheck source=/dev/null
    source "$PROJECT_ROOT/.venv/bin/activate"
elif [ -d "$PROJECT_ROOT/venv" ] && [ -f "$PROJECT_ROOT/venv/bin/activate" ]; then
    # shellcheck source=/dev/null
    source "$PROJECT_ROOT/venv/bin/activate"
fi

# --- 3. Set Python Path ---
export PYTHONPATH="$PROJECT_ROOT:${PYTHONPATH:-}"

# --- 4. Launch Application ---
exec python3 "$PROJECT_ROOT/app/main.py" "$@"
