"""使用真实 hardwared、伪固件和标准 controller action 验证闭环。"""

import importlib
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time

import pytest
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from control_msgs.msg import DynamicJointState, JointTolerance
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces, SwitchController
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint


class Observer:
    def __init__(self, path, pb):
        self.pb = pb
        self.socket = socket.socket(socket.AF_UNIX)
        self.socket.settimeout(3)
        self.socket.connect(str(path))
        self.sequence = 0

    def exact(self, size):
        output = b""
        while len(output) < size:
            data = self.socket.recv(size - len(output))
            if not data:
                raise EOFError("hardwared disconnected")
            output += data
        return output

    def state(self):
        self.sequence += 1
        packet = self.pb.Envelope(schema_version=1, request_id=self.sequence)
        packet.request.get_state.SetInParent()
        data = packet.SerializeToString()
        self.socket.sendall(struct.pack("!I", len(data)) + data)
        reply = self.pb.Envelope.FromString(self.exact(struct.unpack("!I", self.exact(4))[0]))
        assert reply.response.result.code == self.pb.OK
        return reply.response.state


def wait_for(condition, seconds=10, node=None):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if node:
            rclpy.spin_once(node, timeout_sec=0.01)
        result = condition()
        if result:
            return result
        if not node:
            time.sleep(0.01)
    raise AssertionError("Timed out waiting for condition")


def await_result(future, node, seconds=10):
    wait_for(future.done, seconds, node)
    return future.result()


@pytest.mark.parametrize("link3,legacy,identity,torque_enabled", [(200, False, "mantis", True), (140, True, "left_arm", False)])
def test_control_loop(tmp_path, link3, legacy, identity, torque_enabled):
    sdk = Path(os.environ["MANTIS_SDK_TEST_SOURCE"]).resolve()
    sys.path.insert(0, str(sdk / "tests"))
    from fake_firmware import Firmware
    sys.path.insert(0, os.environ["MANTIS_TEST_PROTO_PYTHON_PATH"])
    pb = importlib.import_module("hardware_pb2")
    firmware = Firmware(legacy=legacy)
    firmware.torque = torque_enabled
    firmware.q = [0.25, -0.15, 1.3, 0.3]
    firmware.target = firmware.q[:]
    hardware = tmp_path / "hardware.yaml"
    gripper = "legacy_gripper" if legacy else "gripper_a"
    hardware.write_text(f"schema_version: 1\nlink3: {link3}\ngripper: {gripper}\ncamera: realsense_d405\nstartup_ready_pose_enabled: false\nsimulation: true\n", encoding="utf-8")
    # UDS 路径受 sockaddr_un 长度限制，pytest 的用例目录只保存配置和日志。
    import tempfile
    runtime = tempfile.TemporaryDirectory(prefix="mantis-control-")
    socket_path = Path(runtime.name) / "hardware.sock"
    processes = []
    observer = None
    node = None
    daemon_log = (tmp_path / "hardwared.log").open("w+")
    control_log = (tmp_path / "control.log").open("w+")
    try:
        processes.append(subprocess.Popen([os.environ["MANTIS_HARDWARED"], "--serial", firmware.path, "--socket", str(socket_path), "--hardware", str(hardware)], stdout=daemon_log, stderr=subprocess.STDOUT, start_new_session=True))
        wait_for(socket_path.exists)
        observer = Observer(socket_path, pb)
        wait_for(lambda: observer.state().phase == pb.READY)
        env = dict(os.environ, ROS_DOMAIN_ID="91", ROS_LOCALHOST_ONLY="1")
        os.environ.update(ROS_DOMAIN_ID="91", ROS_LOCALHOST_ONLY="1")
        rclpy.init()
        node = rclpy.create_node("control_contract_test", namespace=identity)
        states, dynamics = [], []
        node.create_subscription(JointState, f"/{identity}/joint_state_broadcaster/joint_states", lambda m: states.append(m), 10)
        node.create_subscription(DynamicJointState, f"/{identity}/joint_state_broadcaster/dynamic_joint_states", lambda m: dynamics.append(m), 10)
        processes.append(subprocess.Popen(["ros2", "launch", "mantis_bringup", "control.launch.py", f"hardware_file:={hardware}", f"socket_path:={socket_path}", f"instance_id:={identity}"], env=env, stdout=control_log, stderr=subprocess.STDOUT, start_new_session=True))
        manager = f"/{identity}/controller_manager"
        listing = node.create_client(ListControllers, manager + "/list_controllers")
        assert listing.wait_for_service(timeout_sec=20)

        def controllers_ready():
            result = await_result(listing.call_async(ListControllers.Request()), node)
            status = {c.name: c.state for c in result.controller}
            return status.get("arm_trajectory_controller") == "active" and status.get("gripper_controller") == "active" and status.get("arm_servo_controller") == "inactive"

        wait_for(controllers_ready, 20, node)
        wait_for(lambda: states and dynamics, node=node)
        expected_names = [identity + "_" + suffix for suffix in ("joint_1", "joint_2", "joint_3", "gripper_joint")]
        assert set(states[-1].name) == set(expected_names)
        assert max(abs(a - b) for a, b in zip(firmware.q, [0.25, -0.15, 1.3, 0.3])) < 0.002
        commands = [command["T"] for command in firmware.commands]
        # 根据初始力矩状态验证直接接管或 HOLD 后使能的激活路径。
        if torque_enabled:
            assert 0 not in commands and 210 not in commands
        else:
            assert commands.index(0) < commands.index(210)
        assert firmware.torque
        assert all(abs(value - firmware.q[expected_names.index(name)]) < 0.002 for name, value in zip(states[-1].name, states[-1].position))
        dynamic = dynamics[-1]
        values = dict(zip(dynamic.interface_values[0].interface_names, dynamic.interface_values[0].values))
        assert dynamic.header.stamp.sec == int(values["sample_time_sec"])
        assert dynamic.header.stamp.nanosec == int(values["sample_time_nanosec"])
        assert values["simulation"] == 1
        assert not any(name in ("/joint_states", "/dynamic_joint_states") for name, _ in node.get_topic_names_and_types())

        arm = ActionClient(node, FollowJointTrajectory, f"/{identity}/arm_trajectory_controller/follow_joint_trajectory")
        assert arm.wait_for_server(timeout_sec=5)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = expected_names[:3]
        point = JointTrajectoryPoint(positions=[0.45, -0.05, 1.5])
        point.time_from_start.sec = 2
        goal.trajectory.points = [point]
        handle = await_result(arm.send_goal_async(goal), node)
        assert handle.accepted
        result = await_result(handle.get_result_async(), node)
        assert result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        assert all(abs(a - b) < 0.02 for a, b in zip(firmware.q[:3], point.positions))

        gripper_action = ActionClient(node, GripperCommand, f"/{identity}/gripper_controller/gripper_cmd")
        assert gripper_action.wait_for_server(timeout_sec=5)
        grip = GripperCommand.Goal()
        grip.command.position = 0.6
        handle = await_result(gripper_action.send_goal_async(grip), node)
        result = await_result(handle.get_result_async(), node)
        assert result.result.reached_goal
        wait_for(lambda: abs(firmware.q[3] - 0.6) < 0.02, node=node)

        switch = node.create_client(SwitchController, manager + "/switch_controller")
        request = SwitchController.Request(activate_controllers=["arm_servo_controller"], deactivate_controllers=["arm_trajectory_controller"], strictness=2)
        request.timeout.sec = 10
        assert await_result(switch.call_async(request), node, 15).ok
        wait_for(lambda: observer.state().mode == pb.SERVO, node=node)
        interfaces = node.create_client(ListHardwareInterfaces, manager + "/list_hardware_interfaces")
        ownership = await_result(interfaces.call_async(ListHardwareInterfaces.Request()), node)
        claimed = {i.name for i in ownership.command_interfaces if i.is_claimed}
        assert claimed == {name + "/servo_position" for name in expected_names[:3]} | {expected_names[3] + "/position"}
        stream = node.create_publisher(Float64MultiArray, f"/{identity}/arm_servo_controller/commands", 10)
        wait_for(lambda: stream.get_subscription_count() > 0, node=node)
        stream.publish(Float64MultiArray(data=[0.35, -0.1, 1.4]))
        wait_for(lambda: all(abs(a - b) < 0.02 for a, b in zip(firmware.q[:3], [0.35, -0.1, 1.4])), node=node)
        request.activate_controllers = ["arm_trajectory_controller"]
        request.deactivate_controllers = ["arm_servo_controller"]
        assert await_result(switch.call_async(request), node, 15).ok
        wait_for(lambda: observer.state().mode == pb.TRAJECTORY, node=node)

        # 保留新鲜反馈但冻结实际位置，轨迹必须依据跟随误差中止。
        actual = firmware.q[:]
        original_handle = firmware.handle

        def stalled(command):
            reply = original_handle(command)
            if command["T"] == 102:
                firmware.target = actual[:]
            return reply

        firmware.handle = stalled
        point.positions = [1.0, -0.1, 1.4]
        point.time_from_start.sec = 1
        goal.trajectory.points = [point]
        goal.path_tolerance = [JointTolerance(name=name, position=0.1) for name in expected_names[:3]]
        handle = await_result(arm.send_goal_async(goal), node)
        result = await_result(handle.get_result_async(), node, 8)
        assert result.result.error_code == FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED

        # 模拟串口反馈停止，广播器不得继续以新时间戳发布旧状态。
        firmware.silent = True
        wait_for(lambda: not observer.state().fresh, node=node)
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
        count = len(states)
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
        assert len(states) == count
        assert observer.state().phase in (pb.HOLD, pb.FAULT, pb.DISCONNECTED)
    except Exception:
        control_log.flush()
        daemon_log.flush()
        print((tmp_path / "control.log").read_text())
        print((tmp_path / "hardwared.log").read_text())
        raise
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if observer:
            observer.socket.close()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        firmware.close()
        control_log.close()
        daemon_log.close()
        runtime.cleanup()


def test_unpowered_fault_stays_alive_and_recovers_after_reboot(tmp_path):
    """未接 12V 锁存时 control-core 保持常驻、通过纯 ROS 话题上报故障，并在 ROS 软重启后自动拉起 ros2_control。"""
    sdk = Path(os.environ["MANTIS_SDK_TEST_SOURCE"]).resolve()
    sys.path.insert(0, str(sdk / "tests"))
    from fake_firmware import Firmware
    sys.path.insert(0, os.environ["MANTIS_TEST_PROTO_PYTHON_PATH"])
    pb = importlib.import_module("hardware_pb2")

    class Wait12VFirmware(Firmware):
        def __init__(self):
            super().__init__(legacy=False, pending=True)
            self.startup = 3
            self.invalid = True
            self.phase_text = "wait 12v"
            self.fault_text = "wait 12v"
            self.voltage = 0.2

        def detailed(self):
            d = super().detailed()
            d["phase"] = self.phase_text
            d["fault"] = self.fault_text
            d["voltage_v"] = self.voltage
            return d

        def handle(self, c):
            if c.get("T") == 600:
                self.commands.append(c)
                self.startup = 2
                self.invalid = False
                self.pending = True
                self.phase_text = "ready"
                self.fault_text = "none"
                self.voltage = 12.1
                return b'{"T":600,"ok":true,"code":"OK"}\r\n'
            return super().handle(c)

    firmware = Wait12VFirmware()
    hardware = tmp_path / "hardware.yaml"
    hardware.write_text("schema_version: 1\nlink3: 200\ngripper: gripper_a\ncamera: orbbec_astra_stereo_s_u3\nstartup_ready_pose_enabled: false\nsimulation: true\n", encoding="utf-8")
    import tempfile
    runtime = tempfile.TemporaryDirectory(prefix="mantis-unpowered-")
    socket_path = Path(runtime.name) / "hardware.sock"
    processes = []
    observer = None
    node = None
    daemon_log = (tmp_path / "hardwared.log").open("w+")
    control_log = (tmp_path / "control.log").open("w+")
    try:
        processes.append(subprocess.Popen([os.environ["MANTIS_HARDWARED"], "--serial", firmware.path, "--socket", str(socket_path), "--hardware", str(hardware)], stdout=daemon_log, stderr=subprocess.STDOUT, start_new_session=True))
        wait_for(socket_path.exists)
        observer = Observer(socket_path, pb)
        wait_for(lambda: observer.state().phase == pb.FAULT)
        env = dict(os.environ, ROS_DOMAIN_ID="92", ROS_LOCALHOST_ONLY="1")
        os.environ.update(ROS_DOMAIN_ID="92", ROS_LOCALHOST_ONLY="1")
        rclpy.init()
        node = rclpy.create_node("unpowered_recovery_test", namespace="mantis")
        monitor_msgs = []
        node.create_subscription(DiagnosticArray, "/mantis/hardware_monitor/status", lambda m: monitor_msgs.append(m), 10)
        control_proc = subprocess.Popen(["ros2", "launch", "mantis_bringup", "control.launch.py", f"hardware_file:={hardware}", f"socket_path:={socket_path}", "instance_id:=mantis"], env=env, stdout=control_log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(control_proc)

        def fault_reported():
            if not monitor_msgs or not monitor_msgs[-1].status:
                return False
            kv = {v.key: v.value for v in monitor_msgs[-1].status[0].values}
            return kv.get("connected") == "true" and kv.get("firmware_startup") == "3" and kv.get("firmware_phase") == "wait 12v" and kv.get("reboot_supported") == "true"

        wait_for(fault_reported, 15, node)
        assert control_proc.poll() is None, "control-core should stay alive waiting for 12V instead of crashing"

        reboot_client = node.create_client(Trigger, "/mantis/hardware_monitor/reboot")
        assert reboot_client.wait_for_service(timeout_sec=10)
        reply = await_result(reboot_client.call_async(Trigger.Request()), node, 10)
        assert reply.success, reply.message
        assert any(c.get("T") == 600 for c in firmware.commands)

        listing = node.create_client(ListControllers, "/mantis/controller_manager/list_controllers")
        assert listing.wait_for_service(timeout_sec=20)

        def controllers_ready():
            result = await_result(listing.call_async(ListControllers.Request()), node)
            status = {c.name: c.state for c in result.controller}
            return status.get("arm_trajectory_controller") == "active" and status.get("gripper_controller") == "active"

        wait_for(controllers_ready, 20, node)
    except Exception:
        control_log.flush()
        daemon_log.flush()
        print((tmp_path / "control.log").read_text())
        print((tmp_path / "hardwared.log").read_text())
        raise
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if observer:
            observer.socket.close()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        firmware.close()
        control_log.close()
        daemon_log.close()
        runtime.cleanup()
