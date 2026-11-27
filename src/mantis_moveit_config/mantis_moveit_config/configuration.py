"""从统一硬件组合和已展开机器人模型构造 MoveIt 规划参数。

Construct MoveIt planning parameters from the shared hardware combination and expanded robot model.
"""

from itertools import combinations
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro
import yaml


def collision_matrix(robot, extra_pairs):
    """计算需要禁用的自碰撞对（相邻连杆、固定刚体组件及显式机械接触对），保留独立运动部件间的碰撞检测。

    Compute disabled self-collision pairs (adjacent links, rigid fixed assemblies, and explicit contact pairs) while keeping checks between moving parts.
    """
    links = {link.attrib["name"] for link in robot.findall("link")}
    rigid = {link: link for link in links}

    def root(link):
        while rigid[link] != link:
            link = rigid[link]
        return link

    pairs = {}
    for joint in robot.findall("joint"):
        parent, child = joint.find("parent").attrib["link"], joint.find("child").attrib["link"]
        pairs[tuple(sorted((parent, child)))] = "Adjacent"
        if joint.attrib["type"] == "fixed":
            rigid[root(child)] = root(parent)
    collidable = [link.attrib["name"] for link in robot.findall("link") if link.find("collision") is not None]
    for first, second in combinations(collidable, 2):
        if root(first) == root(second):
            pairs[tuple(sorted((first, second)))] = "RigidAssembly"
    for first, second in extra_pairs:
        if first not in links or second not in links:
            raise ValueError("Collision matrix references a link that does not exist in the current model")
        pairs[tuple(sorted((first, second)))] = "MechanicalContact"
    return pairs


def moveit_parameters(hardware, identity, description):
    """校验 URDF 与硬件配置一致后，生成完整的 MoveIt 参数字典（SRDF、运动学、OMPL、关节限位与控制器映射）。

    Validate URDF consistency with hardware config and build the complete MoveIt parameter dict (SRDF, kinematics, OMPL, joint limits, and controllers).
    """
    config_dir = Path(get_package_share_directory("mantis_moveit_config")) / "config"
    load = lambda name: yaml.safe_load((config_dir / name).read_text(encoding="utf-8"))
    prefix = identity + "_"
    robot = ET.fromstring(description)
    control = robot.find("ros2_control")
    if control is None:
        raise ValueError("MoveIt requires a robot_description matching the control stack")
    model_profile = {p.attrib["name"]: p.text for p in control.findall("hardware/param")}
    for key, expected in {"prefix": prefix, "link3": str(hardware["link3"]), "gripper": hardware["gripper"], "camera": hardware["camera"]}.items():
        if model_profile.get(key) != expected:
            raise ValueError(f"MoveIt mismatch with robot_description for {key}")
    srdf = ET.fromstring(xacro.process_file(str(config_dir / "mantis.srdf.xacro"), mappings={"prefix": prefix, "gripper": hardware["gripper"]}).toxml())
    extra = [[prefix + name for name in pair] for pair in load("collision_pairs.yaml")[hardware["gripper"]]]
    for (first, second), reason in sorted(collision_matrix(robot, extra).items()):
        ET.SubElement(srdf, "disable_collisions", link1=first, link2=second, reason=reason)

    kinematics = load("kinematics.yaml")
    kinematics.update(link3=hardware["link3"], link3_insertion_mm=float(hardware.get("link3_insertion_mm", 0.0)), prefix=prefix)
    planning = load("ompl_planning.yaml")
    for group in (prefix + "arm", prefix + "gripper"):
        planning[group] = {"planner_configs": ["RRTConnectkConfigDefault"], "default_planner_config": "RRTConnectkConfigDefault", "enforce_joint_model_state_space": True, "longest_valid_segment_fraction": 0.005}
    limits = load("joint_limits.yaml")
    limits["joint_limits"] = {prefix + name: values for name, values in limits["joint_limits"].items()}
    joints = {joint.attrib["name"]: joint for joint in robot.findall("joint")}
    # 时间参数化遍历组内 mimic 变量，速度和加速度按现有传动倍率继承。
    for name, joint in joints.items():
        mimic = joint.find("mimic")
        if mimic is not None:
            source = limits["joint_limits"][mimic.attrib["joint"]]
            ratio = abs(float(mimic.attrib.get("multiplier", "1")))
            limits["joint_limits"][name] = {
                "has_velocity_limits": True, "max_velocity": source["max_velocity"] * ratio,
                "has_acceleration_limits": True, "max_acceleration": source["max_acceleration"] * ratio,
            }
    for name, values in limits["joint_limits"].items():
        limit = joints[name].find("limit")
        values.update(has_position_limits=True, min_position=float(limit.attrib["lower"]), max_position=float(limit.attrib["upper"]))
    controllers = load("moveit_controllers.yaml")
    manager = controllers["moveit_simple_controller_manager"]
    for name in manager["controller_names"]:
        manager[name]["joints"] = [prefix + joint for joint in manager[name]["joints"]]
        if "command_joint" in manager[name]:
            manager[name]["command_joint"] = prefix + manager[name]["command_joint"]

    return {
        "robot_description": description,
        "robot_description_semantic": ET.tostring(srdf, encoding="unicode"),
        "robot_description_kinematics": {prefix + "arm": kinematics},
        "robot_description_planning": limits,
        "planning_pipelines": ["ompl"], "default_planning_pipeline": "ompl", "ompl": planning,
        "use_sim_time": False,
        "publish_robot_description": True,
        "publish_robot_description_semantic": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        **controllers,
    }
