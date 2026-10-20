import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Fake /joint_states with sliders: for testing only.
    # Use use_fake_joint_states:=false when the real app publishes /joint_states.
    use_fake = LaunchConfiguration("use_fake_joint_states")
    fake_arg = DeclareLaunchArgument(
        "use_fake_joint_states",
        default_value="true",
        description="Publish fake /joint_states with sliders (testing only)",
    )

    urdf_path = os.path.join(
        get_package_share_directory("arm_description"), "urdf", "robot.urdf"
    )
    with open(urdf_path, "r") as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
    )

    joint_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        condition=IfCondition(use_fake),
    )

    rviz_config = os.path.join(
        get_package_share_directory("arm_moveit_config"), "config", "dual_arm.rviz"
    )
    launch_rviz = LaunchConfiguration("launch_rviz")
    launch_rviz_arg = DeclareLaunchArgument(
        "launch_rviz",
        default_value="false",
        description="Launch external RViz2 desktop window (optional)",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
        condition=IfCondition(launch_rviz),
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("arm_moveit_config"),
                "launch", "move_group.launch.py",
            )
        )
    )

    collision_monitor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("arm_collision_monitor"),
                "launch", "collision_monitor.launch.py",
            )
        )
    )

    return LaunchDescription(
        [fake_arg, launch_rviz_arg, robot_state_publisher, joint_gui, move_group, collision_monitor, rviz]
    )