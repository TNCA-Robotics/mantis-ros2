#!/usr/bin/env python3
"""Mantis 机械臂纯模型 RViz 预览启动文件。

常用参数:
- link3: Link3 名义规格 (140/200 mm)，默认 200
- link3_insertion_mm: Link3 碳管插入量 (mm)，默认 0.0
- gripper: 夹爪型号 (gripper_a/legacy_gripper)，默认 gripper_a
- camera: 腕部相机 (orbbec_astra_stereo_s_u3/realsense_d405/none)，默认 orbbec_astra_stereo_s_u3
- gui: 是否启动关节滑块 GUI (true/false)，默认 true

使用示例:
  ros2 launch mantis_description display.launch.py
  ros2 launch mantis_description display.launch.py link3:=140 gripper:=legacy_gripper camera:=realsense_d405

Standalone RViz model preview launch file for the Mantis arm.

Common arguments:
- link3: Nominal Link3 length (140/200 mm, default: 200)
- link3_insertion_mm: Link3 tube insertion depth in mm (default: 0.0)
- gripper: Gripper model (gripper_a/legacy_gripper, default: gripper_a)
- camera: Wrist camera (orbbec_astra_stereo_s_u3/realsense_d405/none, default: orbbec_astra_stereo_s_u3)
- gui: Launch joint_state_publisher_gui (true/false, default: true)

Usage examples:
  ros2 launch mantis_description display.launch.py
  ros2 launch mantis_description display.launch.py link3:=140 gripper:=legacy_gripper camera:=realsense_d405
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = FindPackageShare("mantis_description")
    xacro_file = PathJoinSubstitution([description_share, "urdf", "mantis.urdf.xacro"])
    rviz_file = PathJoinSubstitution([description_share, "rviz", "display.rviz"])

    prefix = LaunchConfiguration("prefix")
    link3 = LaunchConfiguration("link3")
    gripper = LaunchConfiguration("gripper")
    camera = LaunchConfiguration("camera")
    gui = LaunchConfiguration("gui")

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                xacro_file,
                " prefix:=",
                prefix,
                " link3:=",
                link3,
                " link3_insertion_mm:=",
                LaunchConfiguration("link3_insertion_mm"),
                " gripper:=",
                gripper,
                " camera:=",
                camera,
            ]
        ),
        value_type=str,
    )

    declared_arguments = [
        DeclareLaunchArgument(
            "prefix",
            default_value="mantis_",
            description="Instance prefix for all Mantis joints, links, and frames.",
        ),
        DeclareLaunchArgument(
            "link3",
            default_value="200",
            choices=["140", "200"],
            description="Link3 length specification in millimeters.",
        ),
        DeclareLaunchArgument(
            "link3_insertion_mm",
            default_value="0.0",
            description="Link3 tube insertion depth in millimeters.",
        ),
        DeclareLaunchArgument(
            "gripper",
            default_value="gripper_a",
            choices=["gripper_a", "legacy_gripper"],
            description="Gripper model.",
        ),
        DeclareLaunchArgument(
            "camera",
            default_value="orbbec_astra_stereo_s_u3",
            choices=["orbbec_astra_stereo_s_u3", "realsense_d405", "none"],
            description="Mounted camera model.",
        ),
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            choices=["true", "false"],
            description="Whether to use joint_state_publisher_gui.",
        ),
    ]

    nodes = [
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            name="joint_state_publisher_gui",
            condition=IfCondition(gui),
            output="both",
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            condition=UnlessCondition(gui),
            output="both",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="both",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_file],
            parameters=[{"use_sim_time": False}],
            output="both",
        ),
    ]

    return LaunchDescription(declared_arguments + nodes)
