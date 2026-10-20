import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory("arm_description"), "urdf", "robot.urdf"
    )

    moveit_config = (
        MoveItConfigsBuilder("dual_arm", package_name="arm_moveit_config")
        .robot_description(file_path=urdf_path)
        .robot_description_semantic(file_path="config/robot.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"publish_robot_description_semantic": True},
        ],
    )

    return LaunchDescription([move_group])