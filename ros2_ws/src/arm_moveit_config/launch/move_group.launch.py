#!/usr/bin/env python3
"""MoveGroup launch file for Collarms MoveIt2 planning scene."""

import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node


def load_yaml(path: str):
    with open(path, "r") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    workspace_dir = os.path.dirname(pkg_dir)

    urdf_path = os.path.join(workspace_dir, "arm_description", "urdf", "robot.urdf")
    srdf_path = os.path.join(pkg_dir, "config", "robot.srdf")
    kinematics_path = os.path.join(pkg_dir, "config", "kinematics.yaml")
    joint_limits_path = os.path.join(pkg_dir, "config", "joint_limits.yaml")

    with open(urdf_path, "r") as f:
        robot_desc = f.read()

    with open(srdf_path, "r") as f:
        robot_desc_semantic = f.read()

    kinematics_yaml = load_yaml(kinematics_path)
    joint_limits_yaml = load_yaml(joint_limits_path)

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            {"robot_description": robot_desc},
            {"robot_description_semantic": robot_desc_semantic},
            kinematics_yaml,
            joint_limits_yaml,
            {"publish_geometry_updates": True},
            {"publish_state_updates": True},
            {"publish_transforms_updates": True},
        ],
    )

    return LaunchDescription([move_group_node])
