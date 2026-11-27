"""真实 hardwared 与 20 Hz 伪固件上的 Servo 会话及控制器交接。"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import pytest
import yaml
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from control_msgs.msg import JointJog
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped, PoseStamped, Pose
from moveit_msgs.msg import CollisionObject
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class Probe:
    def __init__(self, identity):
        self.node = rclpy.create_node("servo_test", namespace=identity)
        self.identity = identity
        self.names = [identity + f"_joint_{i}" for i in (1, 2, 3)]
        self.status = {}
        self.references, self.actual, self.poses, self.outputs = [], [], [], []
        self.node.create_subscription(DiagnosticArray, "servo_reference/status", self.on_status, 10)
        self.node.create_subscription(JointTrajectory, "servo_reference/reference", self.references.append, 10)
        self.node.create_subscription(JointState, "joint_state_broadcaster/joint_states", self.actual.append, 10)
        self.node.create_subscription(PoseStamped, "servo_reference/reference_tcp", self.poses.append, 10)
        self.node.create_subscription(Float64MultiArray, "arm_servo_controller/commands", self.outputs.append, 10)
        self.twist = self.node.create_publisher(TwistStamped, "servo_reference/delta_twist_cmds", 1)
        self.joint = self.node.create_publisher(JointJog, "servo_reference/delta_joint_cmds", 1)
        self.obstacle = self.node.create_publisher(CollisionObject, "collision_object", 1)

    def on_status(self, msg):
        if msg.status:
            self.status = {v.key: v.value for v in msg.status[0].values}
            self.status["reason"] = msg.status[0].message

    def wait(self, condition, timeout=15):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.005)
            if condition():
                return
        raise AssertionError(f"Wait timed out: {self.status}")

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def result(self, future, timeout=15):
        self.wait(future.done, timeout)
        return future.result()

    def call(self, kind, name, request):
        client = self.node.create_client(kind, name)
        try:
            assert client.wait_for_service(timeout_sec=20)
            return self.result(client.call_async(request))
        finally:
            self.node.destroy_client(client)

    def enable(self):
        def request():
            return self.call(SetBool, "servo_reference/enable", SetBool.Request(data=True)).success
        self.wait(request, 20)
        self.wait(lambda: self.status.get("ready") == "true" and self.status.get("state") == "HOLDING", 20)
        self.wait(lambda: self.poses and self.references)

    def stop(self):
        started, samples = time.monotonic(), len(self.actual)
        response = self.call(Trigger, "servo_reference/stop", Trigger.Request())
        assert response.success
        # 状态与实测关节消息来自不同话题，等待两者都满足停稳条件。
        self.wait(lambda: self.status.get("state") == "HOLDING" and self.status.get("settled") == "true" and float(self.status["actual_sample_mono"]) >= started + 0.24 and len(self.actual) - samples >= 4)
        assert time.monotonic() - started >= 0.24

    def send(self, seconds, velocity=0.005, axis="x", tool=False, joint=False):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if joint:
                message = JointJog(joint_names=self.names, velocities=[velocity, 0., 0.])
                message.header.stamp = self.node.get_clock().now().to_msg()
                self.joint.publish(message)
            else:
                message = TwistStamped()
                message.header.stamp = self.node.get_clock().now().to_msg()
                message.header.frame_id = self.identity + ("_tcp" if tool else "_base_link")
                setattr(message.twist.linear, axis, velocity)
                self.twist.publish(message)
            self.pump(0.02)
            assert self.status.get("state") != "FAULT", self.status

    def claims(self):
        response = self.call(ListHardwareInterfaces, "controller_manager/list_hardware_interfaces", ListHardwareInterfaces.Request())
        return {i.name for i in response.command_interfaces if i.is_claimed}


@pytest.mark.parametrize("link3,legacy,identity", [(200, False, "servo_arm"), (140, True, "left_servo")])
def test_servo(tmp_path, link3, legacy, identity):
    sys.path.insert(0, str(Path(os.environ["MANTIS_SDK_TEST_SOURCE"]) / "tests"))
    from fake_firmware import Firmware
    firmware = Firmware(legacy=legacy, sample_period=0.05)
    firmware.q = [0., 0., 2.618, 0.3]
    firmware.target = firmware.q[:]
    hardware = tmp_path / "hardware.yaml"
    hardware.write_text(f"schema_version: 1\nlink3: {link3}\ngripper: {'legacy_gripper' if legacy else 'gripper_a'}\ncamera: realsense_d405\nstartup_ready_pose_enabled: false\nsimulation: true\n", encoding="utf-8")
    runtime = tempfile.TemporaryDirectory(prefix="mantis-servo-")
    socket = Path(runtime.name) / "hardware.sock"
    processes, logs = [], []
    probe = None
    os.environ.update(ROS_DOMAIN_ID="93", ROS_LOCALHOST_ONLY="1")
    try:
        logs.append((tmp_path / "hardwared.log").open("w+"))
        processes.append(subprocess.Popen([os.environ["MANTIS_HARDWARED"], "--serial", firmware.path, "--socket", str(socket), "--hardware", str(hardware)], stdout=logs[-1], stderr=subprocess.STDOUT, start_new_session=True))
        end = time.monotonic() + 15
        while not (socket.exists() and not firmware.pending and any(c["T"] == 105 for c in firmware.commands)):
            assert time.monotonic() < end
            time.sleep(0.02)
        rclpy.init()
        probe = Probe(identity)
        logs.append((tmp_path / "servo.log").open("w+"))
        processes.append(subprocess.Popen(["ros2", "launch", "mantis_servo", "servo.launch.py", f"hardware_file:={hardware}", f"socket_path:={socket}", f"instance_id:={identity}"], stdout=logs[-1], stderr=subprocess.STDOUT, start_new_session=True))
        probe.wait(lambda: probe.status.get("state") == "INACTIVE", 35)
        probe.pump(0.5)
        assert not probe.outputs
        probe.enable()
        assert probe.claims() == {n + "/servo_position" for n in probe.names} | {identity + "_gripper_joint/position"}
        assert len(probe.references[-1].joint_names) == 3
        before = probe.poses[-1].pose.position
        start_poses = len(probe.poses)
        a_count, r_count = len(probe.actual), len(probe.references)
        probe.send(2.)
        actual_count, reference_count = len(probe.actual) - a_count, len(probe.references) - r_count
        assert 25 <= actual_count <= 48, actual_count
        assert 75 <= reference_count <= 120, reference_count
        probe.stop()
        after = probe.poses[-1].pose.position
        assert after.x - before.x > 0.005
        for pose in probe.poses[start_poses:]:
            assert abs(pose.pose.position.y - before.y) < 2e-6
            assert abs(pose.pose.position.z - before.z) < 2e-6
        stamps = [(s.header.stamp.sec, s.header.stamp.nanosec) for s in probe.actual]
        assert len(stamps) == len(set(stamps))
        assert not any(n == "/joint_states" for n, _ in probe.node.get_topic_names_and_types())

        before = probe.poses[-1].pose.position.x
        probe.send(2., velocity=0.0002)
        probe.stop()
        assert probe.poses[-1].pose.position.x - before > 0.00025
        probe.send(0.5, velocity=-0.003)
        # 客户端停止发消息后，内部周期不延长命令期限。
        probe.wait(lambda: probe.status.get("state") == "HOLDING" and probe.status.get("settled") == "true")
        invalid = TwistStamped()
        invalid.header.stamp = probe.node.get_clock().now().to_msg()
        invalid.header.frame_id = identity + "_base_link"
        invalid.twist.angular.z = 1.
        rejected = int(probe.status["rejected_commands"])
        probe.twist.publish(invalid)
        probe.wait(lambda: int(probe.status["rejected_commands"]) > rejected)
        assert probe.status["state"] == "HOLDING"

        probe.send(1., velocity=0.002, axis="y", tool=True)
        probe.stop()
        probe.send(1., velocity=0.02, joint=True)
        probe.stop()
        # 保持 20 Hz 新鲜测量但阻止设备跟随，参考须缩速且保持原有直线。
        original_handle = firmware.handle

        def blocked(command):
            reply = original_handle(command)
            if command["T"] == 102:
                firmware.target = firmware.q[:]
            return reply

        firmware.handle = blocked
        origin = probe.poses[-1].pose.position
        probe.send(3., velocity=0.02)
        assert float(probe.status["reference_advance_scale"]) < 0.9, (probe.status, origin, probe.poses[-1].pose.position, firmware.q)
        assert float(probe.status["tcp_following_error"]) > 0.012
        assert float(probe.status["max_joint_error"]) <= yaml.safe_load((Path(__file__).parents[1] / "config/reference.yaml").read_text())["joint_hard_error"]
        assert abs(probe.poses[-1].pose.position.y - origin.y) < 2e-6
        assert abs(probe.poses[-1].pose.position.z - origin.z) < 2e-6
        firmware.handle = original_handle
        probe.stop()
        grip = ActionClient(probe.node, GripperCommand, "gripper_controller/gripper_cmd")
        assert grip.wait_for_server(timeout_sec=5)
        goal = GripperCommand.Goal(); goal.command.position = 0.4
        handle = probe.result(grip.send_goal_async(goal))
        assert handle.accepted and probe.result(handle.get_result_async()).result.reached_goal
        assert probe.status["controller_owned"] == "true"

        assert probe.call(SetBool, "servo_reference/enable", SetBool.Request(data=False)).success
        probe.wait(lambda: probe.status["state"] == "INACTIVE")
        assert probe.claims() == {n + "/position" for n in probe.names} | {identity + "_gripper_joint/position"}
        count = len(probe.outputs); probe.pump(0.2); assert len(probe.outputs) == count
        arm = ActionClient(probe.node, FollowJointTrajectory, "arm_trajectory_controller/follow_joint_trajectory")
        assert arm.wait_for_server(timeout_sec=5)
        target = firmware.q[:3]; target[0] += 0.12
        goal = FollowJointTrajectory.Goal(); goal.trajectory.joint_names = probe.names
        point = JointTrajectoryPoint(positions=target); point.time_from_start.sec = 1; goal.trajectory.points = [point]
        handle = probe.result(arm.send_goal_async(goal)); assert handle.accepted
        probe.pump(0.1)
        assert not probe.call(SetBool, "servo_reference/enable", SetBool.Request(data=True)).success
        assert probe.result(handle.get_result_async()).result.error_code == 0
        probe.pump(0.4)
        probe.enable()
        assert max(abs(a - b) for a, b in zip(probe.references[-1].points[0].positions, firmware.q)) < 0.002

        # 静态接触保持参考；反馈中断后的故障应自动交回轨迹控制器。
        collision = CollisionObject(id="servo_test_obstacle")
        collision.header.frame_id = identity + "_base_link"
        collision.operation = CollisionObject.ADD
        collision.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.15])]
        pose = Pose(position=probe.poses[-1].pose.position); pose.orientation.w = 1.
        collision.primitive_poses = [pose]
        probe.wait(lambda: probe.obstacle.get_subscription_count() > 0)
        probe.obstacle.publish(collision)
        probe.pump(0.5)
        assert probe.status["state"] != "FAULT", probe.status
        collision.operation = CollisionObject.REMOVE; probe.obstacle.publish(collision)
        probe.pump(1.)
        firmware.freeze = True
        probe.wait(lambda: probe.status["state"] == "FAULT")
        probe.pump(0.2); count = len(probe.actual); probe.pump(0.2); assert len(probe.actual) == count
        firmware.freeze = False
        probe.wait(lambda: probe.status["state"] == "INACTIVE", 25)
        restored = probe.call(ListControllers, "controller_manager/list_controllers", ListControllers.Request())
        assert any(c.name == "arm_trajectory_controller" and c.state == "active" for c in restored.controller)
        probe.enable()
        probe.send(0.5, velocity=0.002)
        probe.stop()
    except Exception:
        if probe:
            print("Servo status:", probe.status)
        for log in logs:
            log.flush()
            print(Path(log.name).read_text()[-20000:])
        raise
    finally:
        if probe:
            probe.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=3)
        firmware.close()
        for log in logs:
            log.close()
        runtime.cleanup()
