"""Mantis MoveIt 2 规划启动文件（基础控制栈 + move_group）。

常用参数:
- hardware_file / socket_path / instance_id / runtime_file: 同 control.launch.py
- start_control: 是否一并启动基础控制栈 (true/false)，默认 true

使用示例:
  ros2 launch mantis_moveit_config moveit.launch.py
  ros2 launch mantis_moveit_config moveit.launch.py start_control:=false hardware_file:=/path/to/hardware.yaml

MoveIt 2 planning launch file (base control stack + move_group).

Common arguments:
- hardware_file / socket_path / instance_id / runtime_file: Same as control.launch.py
- start_control: Launch the base control stack alongside move_group (true/false, default: true)

Usage examples:
  ros2 launch mantis_moveit_config moveit.launch.py
  ros2 launch mantis_moveit_config moveit.launch.py start_control:=false hardware_file:=/path/to/hardware.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mantis_bringup.configuration import load_configuration, robot_description
from mantis_bringup.launch_support import CONTROL_OPTIONS, common_arguments, control_actions, instance_actions, required_process
from mantis_moveit_config.configuration import moveit_parameters


def setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    hardware, identity, domain = load_configuration(value("hardware_file"), value("runtime_file"), value("instance_id"))
    description = robot_description(hardware, identity, value("socket_path"), {key: value(key) for key in CONTROL_OPTIONS})
    move_group = Node(package="moveit_ros_move_group", executable="move_group", namespace=identity,
                      parameters=[moveit_parameters(hardware, identity, description)],
                      remappings=[("joint_states", "joint_state_broadcaster/joint_states"), ("tf", "/tf"), ("tf_static", "/tf_static")], output="screen")
    actions = instance_actions(identity, domain) + [required_process(move_group)]
    if value("start_control") == "true":
        return actions + control_actions(description, identity, on_ready=[move_group], socket_path=value("socket_path"))
    return actions + [move_group]


def generate_launch_description():
    return LaunchDescription(common_arguments() + [
        DeclareLaunchArgument("start_control", default_value="true", choices=["true", "false"], description="Launch the base control stack; set to false when connecting to an existing control stack with the same hardware configuration."),
        OpaqueFunction(function=setup),
    ])
