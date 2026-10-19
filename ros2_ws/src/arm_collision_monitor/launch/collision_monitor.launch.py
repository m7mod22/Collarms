#!/usr/bin/env python3
"""Launch file for Collarms Collision Monitor Node."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="arm_collision_monitor",
            executable="collision_monitor_node.py",
            name="collision_monitor_node",
            output="screen",
            parameters=[{
                "distance_safe_mm": 100.0,
                "distance_slow_mm": 80.0,
                "distance_stop_mm": 30.0,
            }],
        )
    ])
