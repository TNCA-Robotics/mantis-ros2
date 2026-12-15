"""Mantis 基础控制栈启动文件（ros2_control + robot_state_publisher）。

常用参数:
- hardware_file: 硬件配置文件路径，默认 /etc/tnca-mantis/hardware.yaml
- socket_path: hardwared UDS 路径，默认 /run/tnca-mantis/hardware.sock
- instance_id / runtime_file: 实例命名空间与前缀（默认 mantis）
- initial_controller: 初始机械臂控制器 (trajectory/servo)，默认 trajectory

使用示例:
  ros2 launch mantis_bringup control.launch.py
  ros2 launch mantis_bringup control.launch.py hardware_file:=/path/to/hardware.yaml socket_path:=/tmp/mantis-sim/hardware.sock

Base control stack launch file (ros2_control + robot_state_publisher).

Common arguments:
- hardware_file: Path to hardware.yaml (default: /etc/tnca-mantis/hardware.yaml)
- socket_path: Path to hardwared UDS (default: /run/tnca-mantis/hardware.sock)
- instance_id / runtime_file: Instance namespace and prefix (default: mantis)
- initial_controller: Initial arm controller (trajectory/servo, default: trajectory)

Usage examples:
  ros2 launch mantis_bringup control.launch.py
  ros2 launch mantis_bringup control.launch.py hardware_file:=/path/to/hardware.yaml socket_path:=/tmp/mantis-sim/hardware.sock
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from mantis_bringup.configuration import load_configuration, robot_description
from mantis_bringup.launch_support import CONTROL_OPTIONS, common_arguments, control_actions, instance_actions


def setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    hardware, identity, domain = load_configuration(value("hardware_file"), value("runtime_file"), value("instance_id"))
    description = robot_description(hardware, identity, value("socket_path"), {key: value(key) for key in CONTROL_OPTIONS})
    return instance_actions(identity, domain) + control_actions(description, identity, value("initial_controller"), socket_path=value("socket_path"))


def generate_launch_description():
    return LaunchDescription(common_arguments() + [
        DeclareLaunchArgument("initial_controller", default_value="trajectory", choices=["trajectory", "servo"], description="Initial arm controller."),
        OpaqueFunction(function=setup),
    ])
