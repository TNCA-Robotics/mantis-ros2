"""校验 Mantis 硬件组合，并从统一实例身份派生 ROS 名称与机器人描述。

Validate the Mantis hardware combination and derive ROS names and the robot description from one shared instance identity.
"""

import re
from pathlib import Path

import yaml


def load_configuration(hardware_file, runtime_file="", instance_id=""):
    """加载并校验 hardware.yaml 与可选 runtime.env，返回 (hardware, identity, ros_domain_id)。

    Load and validate hardware.yaml and optional runtime.env, returning (hardware, identity, ros_domain_id).
    """
    hardware = yaml.safe_load(Path(hardware_file).read_text(encoding="utf-8"))
    if not isinstance(hardware, dict) or type(hardware.get("schema_version")) is not int or hardware["schema_version"] != 1:
        raise ValueError("hardware.yaml must use schema_version: 1")
    allowed = {"schema_version", "link3", "link3_insertion_mm", "gripper", "camera", "startup_ready_pose_enabled", "simulation"}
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
