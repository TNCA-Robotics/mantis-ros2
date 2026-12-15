"""校验 Mantis 硬件组合，并从统一实例身份派生 ROS 名称与机器人描述。

Validate the Mantis hardware combination and derive ROS names and the robot description from one shared instance identity.
"""

import math
import re
from pathlib import Path

import yaml

DEFAULT_READY_POSE = [0.0, 0.0, 2.356, 0.0]
DEFAULT_STOW_POSE = [0.0, -1.50, 3.07, 0.0]


def _validate_pose(hardware, key, default):
    if key not in hardware:
        hardware[key] = list(default)
        return
    values = hardware[key]
    if not isinstance(values, list) or len(values) != 4:
        raise ValueError(f"{key} must be a 4-element joint array in radians")
    gripper_max = 1.5 if hardware["gripper"] == "legacy_gripper" else 2.15
    bounds = [(-math.pi, math.pi), (-math.pi / 2.0, math.pi / 2.0), (-math.pi / 4.0, math.pi), (0.0, gripper_max)]
    parsed = []
    for idx, item in enumerate(values):
        if type(item) not in (int, float) or not math.isfinite(item):
            raise ValueError(f"{key}[{idx}] must be a finite number")
        lo, hi = bounds[idx]
        if item < lo - 1e-6 or item > hi + 1e-6:
            raise ValueError(f"{key}[{idx}] is outside allowed joint limits [{lo:.4f}, {hi:.4f}]")
        parsed.append(min(hi, max(lo, float(item))))
    hardware[key] = parsed


def load_configuration(hardware_file, runtime_file="", instance_id=""):
    """加载并校验 hardware.yaml 与可选 runtime.env，返回 (hardware, identity, ros_domain_id)。

    Load and validate hardware.yaml and optional runtime.env, returning (hardware, identity, ros_domain_id).
    """
    hardware = yaml.safe_load(Path(hardware_file).read_text(encoding="utf-8"))
    if not isinstance(hardware, dict) or type(hardware.get("schema_version")) is not int or hardware["schema_version"] != 1:
        raise ValueError("hardware.yaml must use schema_version: 1")
    allowed = {"schema_version", "link3", "link3_insertion_mm", "gripper", "camera", "startup_ready_pose_enabled", "simulation", "ready_pose", "stow_pose"}
    if hardware.keys() - allowed:
        raise ValueError("hardware.yaml contains unknown fields")
    if type(hardware.get("link3")) is not int or hardware["link3"] not in (140, 200):
        raise ValueError("Must explicitly select link3: 140 or 200")
    if hardware.get("gripper") not in ("gripper_a", "legacy_gripper"):
        raise ValueError("Must explicitly select a valid gripper")
    if hardware.get("camera") not in ("orbbec_astra_stereo_s_u3", "realsense_d405"):
        raise ValueError("Must explicitly select a valid camera")
    for key, default in (("simulation", False), ("startup_ready_pose_enabled", True)):
        if type(hardware.setdefault(key, default)) is not bool:
            raise ValueError(f"{key} must be a boolean")
    _validate_pose(hardware, "ready_pose", DEFAULT_READY_POSE)
    _validate_pose(hardware, "stow_pose", DEFAULT_STOW_POSE)
    runtime = {}
    if runtime_file:
        for line in Path(runtime_file).read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            key, separator, value = line.partition("=")
            if not separator or key not in ("MANTIS_INSTANCE_ID", "ROS_DOMAIN_ID") or key in runtime:
                raise ValueError("Invalid or duplicate field in runtime.env")
            runtime[key] = value.strip()
    configured_id = runtime.get("MANTIS_INSTANCE_ID", "")
    if instance_id and configured_id and instance_id != configured_id:
        raise ValueError("instance_id does not match runtime.env")
    identity = instance_id or configured_id or "mantis"
    if not re.fullmatch(r"[a-z][a-z0-9_]{0,31}", identity):
        raise ValueError("Invalid MANTIS_INSTANCE_ID")
    if "ROS_DOMAIN_ID" in runtime and not re.fullmatch(r"\d+", runtime["ROS_DOMAIN_ID"]):
        raise ValueError("ROS_DOMAIN_ID must be a non-negative integer")
    return hardware, identity, runtime.get("ROS_DOMAIN_ID")


def robot_description(hardware, identity, socket_path, control_options=None):
    """按硬件配置和实例前缀展开完整 URDF XML（含 ros2_control 插件参数）。

    Expand the full URDF XML (including ros2_control plugin parameters) for the given hardware and instance prefix.
    """
    import xacro
    from ament_index_python.packages import get_package_share_directory

    mappings = {key: str(hardware[key]) for key in ("link3", "gripper", "camera")}
    mappings["link3_insertion_mm"] = str(hardware.get("link3_insertion_mm", 0.0))
    mappings.update(prefix=identity + "_", ros2_control="true", socket_path=socket_path, simulation=str(hardware["simulation"]).lower())
    mappings.update(control_options or {})
    model = Path(get_package_share_directory("mantis_description")) / "urdf/mantis.urdf.xacro"
    return xacro.process_file(str(model), mappings=mappings).toxml()
