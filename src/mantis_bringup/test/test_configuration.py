"""硬件配置和实例命名的准入检查。"""

import sys

import pytest
import yaml

from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, ExecuteProcess, OpaqueFunction, TimerAction
from launch.events import Shutdown
from mantis_bringup.configuration import load_configuration
from mantis_bringup.launch_support import required_process


@pytest.fixture
def hardware(tmp_path):
    path = tmp_path / "hardware.yaml"
    path.write_text("schema_version: 1\nlink3: 200\ngripper: gripper_a\ncamera: orbbec_astra_stereo_s_u3\n", encoding="utf-8")
    return path


def test_identity_and_runtime(hardware, tmp_path):
    config, identity, domain = load_configuration(hardware)
    assert (identity, domain, config["simulation"]) == ("mantis", None, False)
    runtime = tmp_path / "runtime.env"
    runtime.write_text("MANTIS_INSTANCE_ID=left_arm\nROS_DOMAIN_ID=37\n", encoding="utf-8")
    assert load_configuration(hardware, runtime)[1:] == ("left_arm", "37")
    with pytest.raises(ValueError):
        load_configuration(hardware, runtime, "right_arm")


@pytest.mark.parametrize("insertion", [0, 7.5, 13.25])
def test_link3_insertion(hardware, insertion):
    config = yaml.safe_load(hardware.read_text())
    config["link3_insertion_mm"] = insertion
    hardware.write_text(yaml.safe_dump(config), encoding="utf-8")
    assert load_configuration(hardware)[0]["link3_insertion_mm"] == insertion


@pytest.mark.parametrize("field,value", [("schema_version", True), ("link3", 150), ("link3", "200"), ("gripper", "unknown"), ("camera", "none"), ("simulation", "false"), ("startup_ready_pose_enabled", 1), ("ready_pose", [0.0, 0.0, 2.0]), ("stow_pose", [0.0, -2.0, 3.07, 0.0]), ("stow_pose", [0.0, -1.5, 3.07, 2.5])])
def test_reject_invalid_hardware(hardware, field, value):
    config = yaml.safe_load(hardware.read_text())
    config[field] = value
    hardware.write_text(yaml.safe_dump(config), encoding="utf-8")
    with pytest.raises(ValueError):
        load_configuration(hardware)


def test_preset_poses_default_and_custom(hardware):
    config = load_configuration(hardware)[0]
    assert config["ready_pose"] == [0.0, 0.0, 2.356, 0.0]
    assert config["stow_pose"] == [0.0, -1.50, 3.07, 0.0]
    raw = yaml.safe_load(hardware.read_text())
    raw["ready_pose"] = [0.0, -0.1, 2.4, 0.0]
    raw["stow_pose"] = [0.0, -1.48, 3.05, 0.0]
    hardware.write_text(yaml.safe_dump(raw), encoding="utf-8")
    loaded = load_configuration(hardware)[0]
    assert loaded["ready_pose"] == [0.0, -0.1, 2.4, 0.0]
    assert loaded["stow_pose"] == [0.0, -1.48, 3.05, 0.0]


@pytest.mark.parametrize("identity", ["A", "../arm", "left/arm", "a" * 33])
def test_reject_invalid_identity(hardware, identity):
    with pytest.raises(ValueError):
        load_configuration(hardware, instance_id=identity)


@pytest.mark.parametrize("returncode", [0, 7, -15])
def test_required_process_unexpected_exit(returncode):
    command = f"raise SystemExit({returncode})" if returncode >= 0 else "import os, signal; os.kill(os.getpid(), signal.SIGTERM)"
    process = ExecuteProcess(cmd=[sys.executable, "-c", command])
    service = LaunchService(noninteractive=True)
    service.include_launch_description(LaunchDescription([required_process(process), process]))
    assert service.run() == 1


@pytest.mark.parametrize("returncode", [0, 7])
def test_required_spawner_result(returncode):
    completed = []
    process = ExecuteProcess(cmd=[sys.executable, "-c", f"raise SystemExit({returncode})"])
    continuation = OpaqueFunction(function=lambda context: completed.append(True))
    service = LaunchService(noninteractive=True)
    service.include_launch_description(LaunchDescription([required_process(process, on_success=[continuation]), process]))
    assert service.run() == (0 if returncode == 0 else 1)
    assert completed == ([True] if returncode == 0 else [])


def test_required_process_normal_shutdown():
    process = ExecuteProcess(cmd=[sys.executable, "-c", "import time; time.sleep(30)"])
    shutdown = TimerAction(period=0.1, actions=[EmitEvent(event=Shutdown(reason="Normal test shutdown"))])
    service = LaunchService(noninteractive=True)
    service.include_launch_description(LaunchDescription([required_process(process), process, shutdown]))
    assert service.run() == 0
