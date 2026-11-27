"""为独立参考控制生成以 TCP 为末端的三关节 Servo 规划组。

Generate a three-joint Servo planning group ending at the TCP for independent reference control.
"""
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_directory
from mantis_moveit_config.configuration import moveit_parameters


def servo_parameters(hardware, identity, description):
    """基于统一 MoveIt 参数派生参考 Servo 节点配置（规划链末端改为 tcp，关闭重复场景发布并合并 reference.yaml / servo.yaml）。

    Derive reference Servo node parameters from the shared MoveIt config (retargets arm tip to tcp, disables duplicate scene publishing, and merges reference.yaml / servo.yaml).
    """
    parameters = deepcopy(moveit_parameters(hardware, identity, description))
    semantic = ET.fromstring(parameters["robot_description_semantic"])
    prefix = identity + "_"
    semantic.find(f"group[@name='{prefix}arm']/chain").set("tip_link", prefix + "tcp")
    # 参考位置链直接结束于 TCP；全模型夹爪几何与碰撞矩阵继续保留。
    for end_effector in semantic.findall("end_effector"):
        semantic.remove(end_effector)
    parameters["robot_description_semantic"] = ET.tostring(semantic, encoding="unicode")
    # Servo 使用官方逆 Jacobian 路径；通常规划继续使用原有 tool_0 运动学插件。
    parameters.pop("robot_description_kinematics")
    for key in ("publish_robot_description", "publish_robot_description_semantic", "publish_planning_scene", "publish_geometry_updates", "publish_state_updates", "publish_transforms_updates"):
        parameters[key] = False
    directory = Path(get_package_share_directory("mantis_servo")) / "config"
    parameters.update(yaml.safe_load((directory / "reference.yaml").read_text(encoding="utf-8")))
    servo = yaml.safe_load((directory / "servo.yaml").read_text(encoding="utf-8"))
    servo.update(move_group_name=prefix + "arm", planning_frame=prefix + "base_link", ee_frame_name=prefix + "tcp", robot_link_command_frame=prefix + "base_link")
    parameters.update(prefix=prefix, moveit_servo=servo)
    return parameters
