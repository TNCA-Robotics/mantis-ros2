"""通过 MoveIt 规划、执行和停止，验证 SDK、控制器与实测状态组成的闭环。"""

import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import pytest
import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, PositionConstraint
from moveit_msgs.srv import GetMotionPlan, GetPositionFK, GetPositionIK
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String


def wait_for(condition, node=None, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if node:
            rclpy.spin_once(node, timeout_sec=0.01)
        else:
            time.sleep(0.01)
        value = condition()
        if value:
            return value
    raise AssertionError("Timed out waiting for MoveIt closed-loop condition")


def result(future, node, timeout=10):
    wait_for(future.done, node, timeout)
    return future.result()


@pytest.mark.parametrize("link3,legacy,identity", [(200, False, "mantis"), (140, True, "left_arm")])
def test_moveit_execution(tmp_path, link3, legacy, identity):
    sys.path.insert(0, str(Path(os.environ["MANTIS_SDK_TEST_SOURCE"]) / "tests"))
    from fake_firmware import Firmware
    firmware = Firmware(legacy=legacy)
    firmware.q = [0.0, 0.0, 2.618, 0.3]
    firmware.target = firmware.q[:]
    hardware = tmp_path / "hardware.yaml"
    hardware.write_text(f"schema_version: 1\nlink3: {link3}\ngripper: {'legacy_gripper' if legacy else 'gripper_a'}\ncamera: realsense_d405\nstartup_ready_pose_enabled: false\nsimulation: true\n", encoding="utf-8")
    runtime = tempfile.TemporaryDirectory(prefix="mantis-moveit-")
    socket_path = Path(runtime.name) / "hardware.sock"
    processes = []
    node = None
    daemon_log = (tmp_path / "hardwared.log").open("w+")
    launch_log = (tmp_path / "moveit.log").open("w+")
    try:
        processes.append(subprocess.Popen([os.environ["MANTIS_HARDWARED"], "--serial", firmware.path, "--socket", str(socket_path), "--hardware", str(hardware)], stdout=daemon_log, stderr=subprocess.STDOUT, start_new_session=True))
        wait_for(lambda: socket_path.exists() and not firmware.pending and any(command["T"] == 105 for command in firmware.commands))
        # 与基础控制测试使用独立 Domain，允许 colcon 并行执行两个包。
        env = dict(os.environ, ROS_DOMAIN_ID="92", ROS_LOCALHOST_ONLY="1")
        os.environ.update(ROS_DOMAIN_ID="92", ROS_LOCALHOST_ONLY="1")
        rclpy.init()
        node = rclpy.create_node("moveit_execution_test", namespace=identity)
        names = [identity + "_" + name for name in ("joint_1", "joint_2", "joint_3", "gripper_joint")]
        states = []
        node.create_subscription(JointState, f"/{identity}/joint_state_broadcaster/joint_states", states.append, 10)
        processes.append(subprocess.Popen(["ros2", "launch", "mantis_moveit_config", "moveit.launch.py", f"hardware_file:={hardware}", f"socket_path:={socket_path}", f"instance_id:={identity}"], env=env, stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True))
        planning = node.create_client(GetMotionPlan, "plan_kinematic_path")
        assert planning.wait_for_service(timeout_sec=30)
        wait_for(lambda: states, node)
        assert set(states[-1].name) == set(names)
        assert all(abs(a - b) < 0.002 for a, b in zip(firmware.q, [0.0, 0.0, 2.618, 0.3]))
        execution = ActionClient(node, ExecuteTrajectory, "execute_trajectory")
        assert execution.wait_for_server(timeout_sec=5)

        def plan(group, constraints, scaling=0.5):
            request = GetMotionPlan.Request()
            motion = request.motion_plan_request
            motion.group_name = identity + "_" + group
            motion.pipeline_id = "ompl"
            motion.planner_id = "RRTConnectkConfigDefault"
            motion.allowed_planning_time = 3.0
            motion.num_planning_attempts = 1
            motion.max_velocity_scaling_factor = scaling
            motion.max_acceleration_scaling_factor = scaling
            motion.start_state.is_diff = True
            motion.goal_constraints = [constraints]
            response = result(planning.call_async(request), node).motion_plan_response
            assert response.error_code.val == MoveItErrorCodes.SUCCESS
            assert response.trajectory.joint_trajectory.points
            trajectory = response.trajectory.joint_trajectory
            assert all(abs(value - firmware.q[names.index(name)]) < 0.02 for name, value in zip(trajectory.joint_names, trajectory.points[0].positions))
            return response.trajectory

        def execute(trajectory):
            goal = ExecuteTrajectory.Goal(trajectory=trajectory)
            handle = result(execution.send_goal_async(goal), node)
            assert handle.accepted
            return handle

        # 用 MoveIt 模型的 FK 服务生成目标，再通过已加载的 C ABI 插件执行 IK。
        target = [0.15, 0.02, 2.5]
        fk = node.create_client(GetPositionFK, "compute_fk")
        assert fk.wait_for_service(timeout_sec=5)
        request = GetPositionFK.Request()
        request.header.frame_id = identity + "_base_link"
        request.fk_link_names = [identity + "_tool_0"]
        request.robot_state.joint_state = JointState(name=names, position=target + [0.3])
        response = result(fk.call_async(request), node)
        assert response.error_code.val == MoveItErrorCodes.SUCCESS
        pose = response.pose_stamped[0]
        ik = node.create_client(GetPositionIK, "compute_ik")
        assert ik.wait_for_service(timeout_sec=5)
        request = GetPositionIK.Request()
        request.ik_request.group_name = identity + "_arm"
        request.ik_request.ik_link_name = identity + "_tool_0"
        request.ik_request.pose_stamped = pose
        request.ik_request.robot_state.joint_state = JointState(name=names, position=firmware.q[:])
        request.ik_request.avoid_collisions = True
        request.ik_request.timeout.sec = 1
        response = result(ik.call_async(request), node)
        assert response.error_code.val == MoveItErrorCodes.SUCCESS

        # 三活动关节使用位置目标，规划时保留实际姿态及全模型碰撞检查。
        position = PositionConstraint()
        position.header.frame_id = identity + "_base_link"
        position.link_name = identity + "_tool_0"
        position.weight = 1.0
        position.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])]
        region = Pose(position=pose.pose.position)
        region.orientation.w = 1.0
        position.constraint_region.primitive_poses = [region]
        trajectory = plan("arm", Constraints(position_constraints=[position]))
        finished = result(execute(trajectory).get_result_async(), node, 15)
        assert finished.result.error_code.val == MoveItErrorCodes.SUCCESS
        last = trajectory.joint_trajectory.points[-1].positions
        assert all(abs(a - b) < 0.02 for a, b in zip(firmware.q[:3], last))

        grip = Constraints(joint_constraints=[JointConstraint(joint_name=names[3], position=0.5, tolerance_above=0.001, tolerance_below=0.001, weight=1.0)])
        finished = result(execute(plan("gripper", grip)).get_result_async(), node, 15)
        assert finished.result.error_code.val == MoveItErrorCodes.SUCCESS
        wait_for(lambda: abs(firmware.q[3] - 0.5) < 0.02, node)

        # 使用 MoveGroupInterface::stop() 的标准执行事件停止轨迹，并核对实际位置保持。
        stop = node.create_publisher(String, "trajectory_execution_event", 10)
        wait_for(lambda: stop.get_subscription_count() > 0, node)
        goal = Constraints(joint_constraints=[JointConstraint(joint_name=name, position=value, tolerance_above=0.001, tolerance_below=0.001, weight=1.0) for name, value in zip(names[:3], [0.7, 0.02, 2.5])])
        handle = execute(plan("arm", goal, scaling=0.1))
        before = firmware.q[0]
        wait_for(lambda: abs(firmware.q[0] - before) > 0.02, node)
        stop.publish(String(data="stop"))
        assert result(handle.get_result_async(), node).result.error_code.val == MoveItErrorCodes.PREEMPTED
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
        stopped = firmware.q[0]
        assert abs(stopped - 0.7) > 0.1
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
        assert abs(firmware.q[0] - stopped) < 0.005
    except Exception:
        launch_log.flush()
        daemon_log.flush()
        print((tmp_path / "moveit.log").read_text())
        print((tmp_path / "hardwared.log").read_text())
        raise
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        firmware.close()
        launch_log.close()
        daemon_log.close()
        runtime.cleanup()
