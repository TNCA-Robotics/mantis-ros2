"""跨型号、夹爪、相机和实例核对模型、运动学与控制器契约。"""

import itertools
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest
from mantis_bringup.configuration import robot_description
from mantis_moveit_config.configuration import moveit_parameters


@pytest.mark.parametrize("link3,gripper,camera", list(itertools.product((140, 200), ("gripper_a", "legacy_gripper"), ("orbbec_astra_stereo_s_u3", "realsense_d405"))))
@pytest.mark.parametrize("insertion", [0.0, 11.75])
def test_profile(tmp_path, link3, gripper, camera, insertion):
    identity = "left_arm" if link3 == 140 else "mantis"
    hardware = dict(link3=link3, link3_insertion_mm=insertion, gripper=gripper, camera=camera, simulation=True)
    description = robot_description(hardware, identity, "/tmp/mantis-test.sock")
    parameters = moveit_parameters(hardware, identity, description)
    prefix = identity + "_"
    urdf, srdf = ET.fromstring(description), ET.fromstring(parameters["robot_description_semantic"])
    arm = srdf.find(f"group[@name='{prefix}arm']/chain")
    assert arm.attrib == {"base_link": prefix + "base_link", "tip_link": prefix + "tool_0"}
    expected = [prefix + f"joint_{i}" for i in (1, 2, 3)] + [prefix + "gripper_joint"]
    assert [j.attrib["name"] for j in urdf.findall("ros2_control/joint")] == expected
    manager = parameters["moveit_simple_controller_manager"]
    assert manager["arm_trajectory_controller"]["joints"] == expected[:3]
    assert manager["gripper_controller"]["joints"] == expected[3:]
    assert manager["gripper_controller"]["action_ns"] == "gripper_cmd"
    assert manager["arm_trajectory_controller"]["action_ns"] == "follow_joint_trajectory"
    moving_joints = {joint.attrib["name"] for joint in urdf.findall("joint") if joint.attrib["type"] != "fixed"}
    assert set(parameters["robot_description_planning"]["joint_limits"]) == moving_joints
    assert parameters["robot_description_kinematics"][prefix + "arm"]["link3"] == link3
    assert parameters["robot_description_kinematics"][prefix + "arm"]["link3_insertion_mm"] == insertion
    for joint in urdf.findall("ros2_control/joint"):
        name = joint.attrib["name"]
        values = parameters["robot_description_planning"]["joint_limits"][name]
        command = joint.find("command_interface[@name='position']")
        assert values["min_position"] == float(command.find("param[@name='min']").text)
        assert values["max_position"] == float(command.find("param[@name='max']").text)
    links = {link.attrib["name"] for link in urdf.findall("link")}
    disabled = set()
    for entry in srdf.findall("disable_collisions"):
        pair = frozenset((entry.attrib["link1"], entry.attrib["link2"]))
        assert pair <= links
        disabled.add(pair)
    assert frozenset((prefix + "base_link", prefix + "link_3")) not in disabled
    model = tmp_path / "model.urdf"
    semantic = tmp_path / "model.srdf"
    model.write_text(description, encoding="utf-8")
    semantic.write_text(parameters["robot_description_semantic"], encoding="utf-8")
    env = dict(os.environ, MANTIS_TEST_URDF=str(model), MANTIS_TEST_SRDF=str(semantic), MANTIS_TEST_PREFIX=prefix, MANTIS_TEST_LINK3=str(link3), MANTIS_TEST_INSERTION=str(insertion))
    subprocess.run([os.environ["MANTIS_KINEMATICS_TEST"]], env=env, check=True, timeout=12)


def test_reject_mixed_profile():
    hardware = dict(link3=140, gripper="gripper_a", camera="realsense_d405", simulation=True)
    description = robot_description(hardware, "mantis", "/tmp/mantis-test.sock")
    with pytest.raises(ValueError):
        moveit_parameters({**hardware, "link3": 200}, "mantis", description)
    with pytest.raises(ValueError):
        moveit_parameters(hardware, "other", description)
