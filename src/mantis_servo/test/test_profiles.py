"""跨型号、夹爪、相机验证 TCP 参考模型和官方 Servo 适配。"""
import itertools
import os
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
import pytest
import yaml
from mantis_bringup.configuration import robot_description
from mantis_moveit_config.configuration import moveit_parameters
from mantis_servo.configuration import servo_parameters


@pytest.mark.parametrize("link3,gripper,camera", itertools.product((140, 200), ("gripper_a", "legacy_gripper"), ("orbbec_astra_stereo_s_u3", "realsense_d405")))
def test_model(tmp_path, link3, gripper, camera):
    identity = "servo_model"
    hardware = dict(link3=link3, gripper=gripper, camera=camera, simulation=True)
    description = robot_description(hardware, identity, "/tmp/test.sock")
    normal = moveit_parameters(hardware, identity, description)
    servo = servo_parameters(hardware, identity, description)
    assert ET.fromstring(normal["robot_description_semantic"]).find("group/chain").attrib["tip_link"] == identity + "_tool_0"
    assert ET.fromstring(servo["robot_description_semantic"]).find("group/chain").attrib["tip_link"] == identity + "_tcp"
    assert "robot_description_kinematics" not in servo
    assert servo["moveit_servo"]["publish_period"] == 0.02
    path = tmp_path / "parameters.yaml"
    path.write_text(yaml.safe_dump({"/**": {"ros__parameters": servo}}), encoding="utf-8")
    environment = dict(os.environ, MANTIS_SERVO_MODEL_PARAMETERS=str(path), ROS_DOMAIN_ID="94", ROS_LOCALHOST_ONLY="1")
    subprocess.run([os.environ["MANTIS_SERVO_MODEL_TEST"]], env=environment, check=True, timeout=20)


@pytest.mark.parametrize("use_sim_time", [False, True])
def test_node_clock_remapping_and_shutdown(tmp_path, monkeypatch, use_sim_time):
    import rclpy
    from std_msgs.msg import Float64

    identity = "servo_runtime"
    hardware = dict(link3=140, gripper="legacy_gripper", camera="realsense_d405", simulation=True)
    parameters = servo_parameters(hardware, identity, robot_description(hardware, identity, "/tmp/test.sock"))
    parameters["use_sim_time"] = use_sim_time
    path = tmp_path / "parameters.yaml"
    path.write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}), encoding="utf-8")
    monkeypatch.setenv("ROS_DOMAIN_ID", "95")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    topic = f"/{identity}/collision_scale"
    command = [os.environ["MANTIS_SERVO_NODE"], "--ros-args", "--params-file", str(path), "-r", f"__ns:=/{identity}",
               "-r", "__node:=renamed_reference", "-r", f"~/collision_velocity_scale:={topic}"]
    if use_sim_time:
        result = subprocess.run(command, capture_output=True, text=True, timeout=10)
        assert result.returncode == 1 and "requires use_sim_time=false" in result.stderr
        return

    rclpy.init()
    probe = rclpy.create_node("servo_runtime_test")
    received = []
    probe.create_subscription(Float64, topic, lambda message: received.append(message.data), 10)
    with (tmp_path / "reference.log").open("w+") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 10
            while len(received) < 3:
                assert process.poll() is None and time.monotonic() < deadline
                rclpy.spin_once(probe, timeout_sec=0.05)
            publishers = probe.get_publishers_info_by_topic(topic)
            assert len(publishers) == 1 and publishers[0].node_namespace == f"/{identity}"
            assert publishers[0].node_name == "renamed_reference_collision"
            process.send_signal(signal.SIGINT)
            assert process.wait(timeout=8) == 0
        finally:
            if process.poll() is None:
                process.kill()
                process.wait(timeout=3)
            probe.destroy_node()
            rclpy.shutdown()
