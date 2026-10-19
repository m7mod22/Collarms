#!/usr/bin/env python3
"""Bringup launch file for Collarms Dual Arm System (ROS2 Jazzy)."""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Read robot URDF file
    urdf_path = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "arm_description",
        "urdf",
        "robot.urdf",
    )
    with open(urdf_path, "r") as f:
        robot_desc = f.read()

    return LaunchDescription([
        # Robot State Publisher
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_desc}],
        ),
        # Joint State Publisher
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            output="screen",
            parameters=[{"rate": 50}],
        ),
        # Collision Monitor Node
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
        ),
    ])
