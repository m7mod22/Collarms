from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="arm_collision_monitor",
            executable="collision_monitor_node",
            name="collision_monitor",
            output="screen",
            parameters=[{"check_rate_hz": 10.0}],
        )
    ])