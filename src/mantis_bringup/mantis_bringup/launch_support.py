"""提供控制入口与 MoveIt 入口共用的实例参数、关键进程监督和控制器启动顺序。

Provide shared instance arguments, required-process supervision, and controller startup ordering for the control and MoveIt entry points.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, SetEnvironmentVariable, SetLaunchConfiguration
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile


CONTROL_OPTIONS = ("session_ttl_ms", "command_timeout_ms", "state_timeout_ms", "rpc_timeout_ms", "disable_torque_on_deactivate")


def common_arguments():
    """声明各控制入口共用的 launch 参数（硬件配置、实例身份、UDS 路径及超时选项）。

    Declare launch arguments shared across control entry points (hardware config, instance identity, UDS path, and timeouts).
    """
    return [
        DeclareLaunchArgument("hardware_file", default_value="/etc/tnca-mantis/hardware.yaml", description="Hardware configuration shared with hardwared."),
        DeclareLaunchArgument("runtime_file", default_value="", description="Unified runtime identity file (runtime.env)."),
        DeclareLaunchArgument("instance_id", default_value=os.environ.get("MANTIS_INSTANCE_ID", ""), description="Instance identifier (default: mantis)."),
        DeclareLaunchArgument("socket_path", default_value="/run/tnca-mantis/hardware.sock", description="Unix domain socket path for the running hardwared."),
        DeclareLaunchArgument("session_ttl_ms", default_value="3000", description="Write session TTL in milliseconds."),
        DeclareLaunchArgument("command_timeout_ms", default_value="500", description="Command target timeout in milliseconds."),
        DeclareLaunchArgument("state_timeout_ms", default_value="1000", description="Maximum age of measured state snapshots in milliseconds."),
        DeclareLaunchArgument("rpc_timeout_ms", default_value="3000", description="IPC timeout for lifecycle and mode switch handovers in milliseconds."),
        DeclareLaunchArgument("disable_torque_on_deactivate", default_value="false", choices=["true", "false"], description="Whether to disable torque after deactivation and confirmed HOLD."),
    ]


def instance_actions(identity, domain):
    """将 instance_id、关节前缀和可选 ROS_DOMAIN_ID 注入 launch 上下文。

    Inject instance_id, joint prefix, and optional ROS_DOMAIN_ID into the launch context.
    """
    actions = [SetLaunchConfiguration("instance_id", identity), SetLaunchConfiguration("prefix", identity + "_")]
    if domain is not None:
        actions.append(SetEnvironmentVariable("ROS_DOMAIN_ID", domain))
    return actions


def required_process(process, *, on_success=None):
    """监督关键进程；异常退出时终止 launch，提供 on_success 时在正常退出后触发后续动作。

    Supervise a required process; abort launch on unexpected exit, or trigger on_success actions after a zero exit code.
    """
    def on_exit(event, context):
        if context.is_shutdown:
            return []
        if on_success is not None and event.returncode == 0:
            return on_success
        raise RuntimeError(f"Required process {event.process_name} exited unexpectedly with code {event.returncode}")

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))


def control_actions(description, identity, initial_controller="trajectory", on_ready=None, socket_path="/run/tnca-mantis/hardware.sock"):
    """构造常驻硬件状态桥接、硬件就绪等待门控及 ros2_control/控制器启动链。

    Build the always-on hardware status/reboot monitor, readiness gate, and ros2_control/controller launch chain.
    """
    controllers = ParameterFile(str(Path(get_package_share_directory("mantis_bringup")) / "config/controllers.yaml"), allow_substs=True)
    monitor = Node(package="mantis_hardware_interface", executable="mantis_hardware_monitor", name="hardware_monitor",
                   namespace=identity, parameters=[{"socket_path": socket_path}], output="screen")
    gate = Node(package="mantis_hardware_interface", executable="mantis_hardware_monitor", name="hardware_ready_gate",
                namespace=identity, parameters=[{"socket_path": socket_path, "wait_ready_only": True}], output="screen")
    manager = Node(package="controller_manager", executable="ros2_control_node", namespace=identity,
                   parameters=[controllers, {"robot_description": description}], output="screen")
    publisher = Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=identity,
                     parameters=[{"robot_description": description, "frame_prefix": "", "use_sim_time": False}],
                     remappings=[("joint_states", "joint_state_broadcaster/joint_states"), ("tf", "/tf"), ("tf_static", "/tf_static")], output="screen")
    selected = "arm_trajectory_controller" if initial_controller == "trajectory" else "arm_servo_controller"
    inactive = "arm_servo_controller" if selected == "arm_trajectory_controller" else "arm_trajectory_controller"
    spawner = Node(package="controller_manager", executable="spawner", namespace=identity,
                   arguments=["joint_state_broadcaster", selected, "gripper_controller", "--activate-as-group",
                              "--controller-manager", f"/{identity}/controller_manager", "--controller-manager-timeout", "30", "--switch-timeout", "15"], output="screen")
    inactive_spawner = Node(package="controller_manager", executable="spawner", namespace=identity,
                            arguments=[inactive, "--inactive", "--controller-manager", f"/{identity}/controller_manager"], output="screen")

    control_stack = [required_process(manager), required_process(publisher),
                     required_process(spawner, on_success=[inactive_spawner] + (on_ready or [])),
                     required_process(inactive_spawner, on_success=[]), manager, publisher, spawner]
    return [required_process(monitor), required_process(gate, on_success=control_stack), monitor, gate]
