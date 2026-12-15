"""Mantis 完整控制栈启动文件（基础控制栈 + MoveIt 2 + 50 Hz 实时参考 Servo）。

启动后默认处于轨迹模式，显式调用 /<instance_id>/servo_reference/enable 后切换至 Servo。

常用参数:
- hardware_file / socket_path / instance_id / runtime_file: 同 control.launch.py
- start_control: 是否启动基础控制栈 (true/false)，默认 true
- start_moveit: 是否启动 move_group 提供规划场景 (true/false)，默认 true

使用示例:
  ros2 launch mantis_servo servo.launch.py
  ros2 service call /mantis/servo_reference/enable std_srvs/srv/SetBool "{data: true}"

Complete control stack launch file (base control + MoveIt 2 + 50 Hz reference Servo).

Starts in trajectory mode by default; call /<instance_id>/servo_reference/enable to switch to Servo.

Common arguments:
- hardware_file / socket_path / instance_id / runtime_file: Same as control.launch.py
- start_control: Launch the base control stack (true/false, default: true)
- start_moveit: Launch move_group for the live planning scene (true/false, default: true)

Usage examples:
  ros2 launch mantis_servo servo.launch.py
  ros2 service call /mantis/servo_reference/enable std_srvs/srv/SetBool "{data: true}"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from mantis_bringup.configuration import load_configuration, robot_description
from mantis_bringup.launch_support import CONTROL_OPTIONS, common_arguments, control_actions, instance_actions, required_process
from mantis_moveit_config.configuration import moveit_parameters
from mantis_servo.configuration import servo_parameters


def setup(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    hardware, identity, domain = load_configuration(value("hardware_file"), value("runtime_file"), value("instance_id"))
    description = robot_description(hardware, identity, value("socket_path"), {key: value(key) for key in CONTROL_OPTIONS})
    remaps = [("tf", "/tf"), ("tf_static", "/tf_static")]
    servo = Node(package="mantis_servo", executable="reference_node", name="servo_reference", namespace=identity,
                 parameters=[servo_parameters(hardware, identity, description)], remappings=remaps, output="screen")
    nodes = [servo]
    if value("start_moveit") == "true":
        nodes.insert(0, Node(package="moveit_ros_move_group", executable="move_group", namespace=identity,
                             parameters=[moveit_parameters(hardware, identity, description)],
                             remappings=remaps + [("joint_states", "joint_state_broadcaster/joint_states")], output="screen"))
    actions = instance_actions(identity, domain) + [required_process(node) for node in nodes]
    return actions + (control_actions(description, identity, on_ready=nodes, socket_path=value("socket_path")) if value("start_control") == "true" else nodes)


def generate_launch_description():
    return LaunchDescription(common_arguments() + [
        DeclareLaunchArgument("start_control", default_value="true", choices=["true", "false"], description="Launch the base control stack."),
        DeclareLaunchArgument("start_moveit", default_value="true", choices=["true", "false"], description="Launch move_group to provide the live planning scene."),
        OpaqueFunction(function=setup),
    ])
