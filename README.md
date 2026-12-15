# mantis-ros2

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue?logo=ros&logoColor=white) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white) ![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white) [![License](https://img.shields.io/badge/License-AGPL--3.0--or--later-blue)](LICENSE)

[English](README_EN.md) | 中文

Mantis 机械臂的 ROS 2 Humble 核心工作空间，提供模块化 URDF/Xacro 模型、`ros2_control` 硬件接口、解析运动学插件、MoveIt 2 运动规划与实时 MoveIt Servo。

在 Mantis 系统中，控制链自上而下为 `mantis-web-frontend → mantis-web-backend → mantis-ros2-app → mantis-ros2 → mantis-sdk (hardwared) → mantis-firmware`，相机与媒体资源由 `mantis-vision` 统一管理。本仓库承接底层串口守护进程 `mantis-hardwared`，为机械臂提供标准的 ROS 2 控制、运动规划与实时伺服能力。本仓库仅依赖 `mantis-sdk` 与标准 ROS 2 Humble，可完全脱离上层应用独立编译、仿真、测试与二次开发，面向 ROS 2 开发者与机器人系统集成者。

**安全提示**：**严禁在机器狗运动过程中驱动机械臂。** 机器狗执行起立、趴下、转向、行走或机身姿态调整前，必须先将机械臂收回至安全位置并确认停稳；仅在机器狗静止稳定时方可控制机械臂。

> **已安装整机 `.deb` 安装包（`tnca-mantis`）的说明**
>
> 如果设备已安装整机 `.deb` 包（可在 `mantis-release` 仓库的 GitHub Releases 页面获取），本仓库的控制栈与 `mantis-hardwared` 已预装在 `/opt/tnca-mantis` 并由系统服务托管，**日常开箱使用无需从源码重新编译**。此时本仓库主要用于：
> 1. **接口与控制参考**：查阅 [启动指南](#启动指南) 与 [控制方式](#控制方式) 中的关节限位、坐标系及 Topic / Action / Service 接口，直接开发上层 ROS 2 / MoveIt / Servo 应用，或运行 `scripts/servo_keyboard_teleop.py` 进行键盘调试；接管整机控制器前，须先按 `mantis-release` 中的二次开发说明停止对应产品服务；
> 2. **机器人模型复用**：引用 `mantis_description` 的 URDF/Xacro 与网格资源，嵌入自定义移动底盘、多机仿真或自有 MoveIt 工作空间；
> 3. **源码定制与二次开发**：需要修改模型、控制器、运动学或 Servo 行为时，可按本文档独立编译、测试与验证。
>
> 如需在标准 ROS 2 Humble 主机上脱离整机环境独立开发与仿真，请依次阅读 [环境与依赖](#环境与依赖)、[构建工作空间](#构建工作空间) 和 [快速开始](#快速开始)。

## 目录

- [核心能力](#核心能力) — 6 个功能包概览：模型、硬件接口、解析运动学、控制栈、MoveIt 2 与实时伺服
- [核心概念](#核心概念) — 分层架构、配置同源、控制模式切换与 Link3 插入量
- [包结构](#包结构) — 仓库目录树与各功能包核心文件说明
- [环境与依赖](#环境与依赖) — ROS 2 Humble、前置 SDK 与依赖包安装命令
- [构建工作空间](#构建工作空间) — 指向已导出的 `mantis-sdk` 并使用 `colcon` 编译
- [快速开始](#快速开始) — 纯模型预览、无硬件仿真体验与连接真实机械臂
- [启动指南](#启动指南) — 启动入口对比、通用 Launch 参数与加载节点/控制器总表
- [控制方式](#控制方式) — 关节定义表、轨迹与夹爪控制、MoveIt 2 规划与 MoveIt Servo 实时控制（含键盘遥操作）
- [验证与测试](#验证与测试) — 运行态检查与自动化单元测试/端到端集成测试
- [二次开发](#二次开发) — 嵌入自定义 Xacro、多实例部署与上层集成要点
- [常见问题与排错](#常见问题与排错) — SDK 查找、启动自检失败与 Servo 运行期排错
- [相关组件](#相关组件) — Mantis 系统其他仓库说明
- [License](#license) — 版权、开源协议与上游模型声明

## 核心能力

- **模块化机器人模型（`mantis_description`）**：提供参数化 URDF/Xacro 与独立 RViz 预览入口，支持 `140 mm` / `200 mm` 两种 Link3 规格与实际插入量补偿、`gripper_a`（含连杆 mimic）与 `legacy_gripper` 两种夹爪，以及 `orbbec_astra_stereo_s_u3`（默认）/ `realsense_d405` / `none` 三种腕部相机配置。
- **硬件接口、实测状态广播与硬件监测（`mantis_hardware_interface`）**：`MantisSystem` 通过本地 UDS 对接 `mantis-hardwared`，导出 4 个活动关节（`joint_1`、`joint_2`、`joint_3`、`gripper_joint`），负责 `TRAJECTORY`/`SERVO` 模式互斥切换、HOLD 确认、故障恢复及臂部/夹爪独立的待机与恢复保持；`MeasuredJointStateBroadcaster` 以硬件采样时间戳发布 `JointState` 并支持夹爪限速（`gripper_speed_limit`）；`mantis_hardware_monitor` 提供常驻只读状态桥接、受控软重启服务与可选的硬件就绪等待门控。
- **解析运动学插件（`mantis_kinematics_plugin`）**：封装 `mantis-sdk` 的 `libmantis_kinematics` C ABI，作为 MoveIt `KinematicsBase` 插件提供高速解析正逆解，并在初始化时自动与 URDF 执行 FK 一致性校验。
- **基础控制栈（`mantis_bringup`）**：通过 `control.launch.py` 统一加载 `hardware.yaml`，先启动常驻的 `hardware_monitor` 与硬件就绪门控 `hardware_ready_gate`，待硬件进入就绪状态后再拉起 `robot_state_publisher`、50 Hz `controller_manager`，以及轨迹控制器（`arm_trajectory_controller`）、夹爪控制器（`gripper_controller`）和伺服位置控制器（`arm_servo_controller`）。
- **MoveIt 2 运动规划（`mantis_moveit_config`）**：通过 `moveit.launch.py` 基于同一份 `hardware.yaml` 动态生成 URDF/SRDF 与碰撞矩阵，内置 OMPL（`RRTConnectkConfigDefault`）规划与解析运动学配置。
- **实时参考伺服（`mantis_servo`）**：通过 `servo.launch.py` 结合官方 MoveIt Servo 2.5 与 Ruckig 在 50 Hz 下维护独立参考轨迹，提供完整 PlanningScene 碰撞检测、奇异点减速与 `arm_trajectory_controller ↔ arm_servo_controller` 自动交接，支持笛卡尔线速度（`TwistStamped`）与关节速度（`JointJog`）输入，并附带独立键盘遥操作脚本。

## 核心概念

### 1. 分层架构与三层启动入口

本仓库的 6 个 ROS 2 功能包按从底向上的三层结构组织，并分别提供渐进式的 Launch 入口：

```text
上层应用 / MoveIt 客户端 / Servo 客户端 / 独立遥操作脚本
        │
┌───────┴──────────────────────────────────────────────────────┐
│  mantis-ros2（按需选择以下任一入口启动）                     │
│                                                              │
│  [层 3] servo.launch.py   (mantis_servo)                     │
│         └─ 50 Hz 参考伺服 + MoveIt Servo + Ruckig 碰撞制动   │
│  [层 2] moveit.launch.py  (mantis_moveit_config)             │
│         └─ move_group + OMPL 规划 + mantis_kinematics_plugin │
│  [层 1] control.launch.py (mantis_bringup)                   │
│         ├─ hardware_monitor (常驻只读状态与软重启桥接)       │
│         ├─ hardware_ready_gate (等待硬件就绪后拉起控制栈)    │
│         └─ robot_state_publisher + ros2_control (50 Hz)      │
│            ├─ mantis_description (参数化 URDF/Xacro 模型)    │
│            └─ mantis_hardware_interface (MantisSystem)       │
└──────────────────────────────┬───────────────────────────────┘
                               │  本地 Unix Domain Socket (Protobuf IPC)
                               ▼
                      mantis-hardwared (mantis-sdk)
                               │  USB 串口 (115200 8N1)
                               ▼
                   机械臂本体 / fake_firmware.py 模拟器
```

- **默认联动启动**：启动高层入口会自动启动下层组件，例如 `servo.launch.py` 会依次启动基础控制栈、`move_group` 与 `servo_reference`；若基础控制栈或 MoveIt 已在独立进程中运行，可传入 `start_control:=false` 或 `start_moveit:=false` 分进程接入。
- **就绪门控与关键进程监督**：启动基础控制栈时会先运行常驻节点 `hardware_monitor` 负责硬件诊断与软重启服务，同时启动一次性门控 `hardware_ready_gate`。在未接通 12V 供电或固件故障锁存等硬件尚未进入 `READY` 或已确认 `HOLD` 的阶段，控制栈持续等待，待硬件恢复或软重启就绪后再自动启动 `ros2_control_node` 及上层节点。`hardware_monitor`、`ros2_control_node`、`robot_state_publisher`、`move_group` 与 `servo_reference` 均作为关键常驻进程受监督，任一核心节点异常退出时整个 Launch 会同步终止。

### 2. 配置同源与实例命名空间

- **`hardware.yaml` 同源校验**：`mantis-ros2` 与 `mantis-hardwared` 共用同一份 `hardware.yaml`（`schema_version: 1`），并支持可选的 `ready_pose` 与 `stow_pose`。硬件接口在 `on_configure` 阶段会严格核对两侧的 `link3`、`camera`、`gripper`、`simulation` 等硬件规格，任一项不一致都会拒绝启动，避免仿真/真机或模型规格错配。
- **实例前缀（`instance_id`）**：所有节点、控制器、话题、服务与 Action 均位于 `/<instance_id>/` 命名空间下（默认 `/mantis`），机械臂自身的连杆与关节名称统一带 `<instance_id>_` 前缀（默认 `mantis_`）；独立 URDF 的根连杆固定为 `world`，`/tf` 与 `/tf_static` 保持全局。

### 3. 控制模式切换（`TRAJECTORY` ↔ `SERVO`）

机械臂 3 个本体关节同一时刻仅允许一种写入模式，由硬件接口与 `mantis-hardwared` 互斥管理：

- **轨迹模式（`TRAJECTORY`，默认）**：由 `arm_trajectory_controller` 接管，用于 MoveIt 2 规划执行或直接发送 `FollowJointTrajectory` Action。
- **实时伺服模式（`SERVO`）**：由 `arm_servo_controller` 接管。显式调用 `servo_reference/enable` 服务（`data: true`）后，节点会检查实测状态并自动完成控制器与 `hardwared` 模式交接；调用 `data: false` 时停稳并交回轨迹控制器。内部状态流转为 `INACTIVE → STARTING → HOLDING ↔ RUNNING → BRAKING`（硬超时或接口丢失时冻结输出进入 `FAULT`）。
- **夹爪独立控制**：`gripper_controller` 始终独立运行，在轨迹与伺服模式下均可随时响应 `GripperCommand`。

### 4. Link3 插入量（`link3_insertion_mm`）

- Mantis 第三连杆（Link3）采用碳纤维管，名义规格（`link3`）为 `140` 或 `200`（单位 mm）。装配时碳管插入两端结构件的缩进量以 `link3_insertion_mm`（单位 mm，默认 `0.0`）表示。
- **有效长度 = `link3 - link3_insertion_mm`**（例如 `link3: 200`、`link3_insertion_mm: 11.75` 对应 `188.25 mm`）。配置加载器会将同一数值同步传给 Xacro 与 `mantis_kinematics_plugin`，保证 URDF 模型、碰撞几何与解析正逆运动学完全一致。

## 包结构

```text
mantis-ros2/
├── scripts/
│   └── servo_keyboard_teleop.py              # 独立 Servo 键盘遥操作脚本
└── src/
    ├── mantis_description/                   # 参数化机器人模型与独立预览
    │   ├── launch/display.launch.py          # 纯模型 RViz 可视化启动
    │   ├── rviz/display.rviz                 # RViz 默认视图配置
    │   ├── meshes/                           # 机械臂、夹爪与相机网格资源
    │   └── urdf/
    │       ├── mantis.urdf.xacro             # 顶层 URDF 入口
    │       ├── mantis_macro.xacro            # 机械臂总装宏 (load_mantis)
    │       ├── mantis.ros2_control.xacro     # ros2_control 硬件接口宏 (mantis_ros2_control)
    │       ├── mantis_camera_macro.xacro     # Orbbec / D405 相机与支架宏
    │       ├── arms/mantis_arm_macro.xacro   # 3-DOF 臂体与 Link3 插入量几何
    │       └── end_effectors/                # Gripper-A（含 mimic）与 legacy_gripper 宏
    │
    ├── mantis_hardware_interface/            # ros2_control 硬件插件、状态广播器与硬件监测节点
    │   ├── include/mantis_hardware_interface/
    │   ├── src/
    │   │   ├── mantis_system.cpp             # MantisSystem 硬件插件（对接 hardwared UDS）
    │   │   ├── measured_joint_state_broadcaster.cpp  # 硬件采样时间戳广播与夹爪限速
    │   │   └── hardware_monitor.cpp          # 常驻硬件状态/软重启桥接与就绪门控节点
    │   └── test/                             # 硬件状态机与模式互斥单元测试
    │
    ├── mantis_kinematics_plugin/             # MoveIt 解析运动学插件
    │   ├── include/mantis_kinematics_plugin/
    │   └── src/mantis_kinematics_plugin.cpp  # 封装 libmantis_kinematics C ABI 与 FK 校验
    │
    ├── mantis_bringup/                       # 基础控制栈与配置加载器
    │   ├── launch/control.launch.py          # ros2_control + robot_state_publisher 入口
    │   ├── config/controllers.yaml           # 50 Hz 控制器管理器与各控制器配置
    │   ├── mantis_bringup/                   # hardware.yaml / runtime.env 解析与进程监督
    │   └── test/                             # 配置单测与假固件端到端集成测试
    │
    ├── mantis_moveit_config/                 # 动态 MoveIt 2 规划配置
    │   ├── launch/moveit.launch.py           # 基础控制栈 + move_group 入口
    │   ├── config/                           # SRDF、碰撞矩阵、关节限值、运动学与 OMPL 参数
    │   ├── mantis_moveit_config/             # 动态参数展开
    │   └── test/                             # 多硬件组合校验、运动学与 MoveIt 执行集成测试
    │
    └── mantis_servo/                         # 50 Hz 实时参考伺服与安全制动
        ├── launch/servo.launch.py            # 完整控制栈（控制 + MoveIt + Servo）入口
        ├── config/
        │   ├── reference.yaml                # 参考动态限值、跟随误差包络与超时阈值
        │   └── servo.yaml                    # 官方 MoveIt Servo 2.5 参数
        ├── include/mantis_servo/             # Reference 与 ServoAdapter 头文件
        ├── src/                              # reference_node、Ruckig 参考生成与直通滤波插件
        └── test/                             # 参考单测、模型组合测试与 Servo 端到端集成测试
```

## 环境与依赖

- **操作系统与 ROS 2**：Linux + ROS 2 Humble。开发与仿真推荐 Ubuntu 22.04；`mantis_servo` 依赖 Humble 对应的 MoveIt Servo 2.5 与 Ruckig。
- **编译工具**：CMake ≥ 3.16、C++17 编译器、`colcon`。
- **上游依赖（`mantis-sdk`）**：按默认 `MANTIS_BUILD_KINEMATICS=ON` 编译 `mantis-sdk` 以提供 `mantis::device`、`mantis::kinematics` 与 `mantis-hardwared`，并将 CMake 包配置与头文件导出到本地目录，如 `build/install` 或 `$HOME/.local`：

  ```bash
  # 在 mantis-sdk 仓库根目录执行
  cmake --install build --prefix build/install
  ```

- **安装 ROS 2 与系统依赖**（Ubuntu 22.04 + ROS 2 Humble）：

  ```bash
  sudo apt install \
    python3-colcon-common-extensions python3-yaml python3-pytest \
    protobuf-compiler python3-protobuf \
    ros-humble-ros2-control ros-humble-ros2-controllers \
    ros-humble-xacro ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui \
    ros-humble-rviz2 ros-humble-moveit ros-humble-moveit-servo ros-humble-ruckig
  ```

  也可以在已初始化 `rosdep` 的环境中使用 `rosdep` 安装（`mantis_sdk` 由源码编译导出，需跳过）：

  ```bash
  rosdep install --from-paths src --ignore-src -r -y --skip-keys mantis_sdk
  ```

## 构建工作空间

在 `mantis-ros2` 根目录执行编译，并将 `<MANTIS_SDK_PREFIX>` 替换为上一步 `mantis-sdk` 的导出目录（例如 `../mantis-sdk/build/install` 或 `$HOME/.local`）：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers "$(nproc)" \
  --cmake-args \
  -DCMAKE_PREFIX_PATH="<MANTIS_SDK_PREFIX>" \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

构建说明：
- 除 `-DCMAKE_PREFIX_PATH="<MANTIS_SDK_PREFIX>"` 外，也可显式传入 `-Dmantis_DIR="<MANTIS_SDK_PREFIX>/lib/cmake/mantis"`（指向 `cmake --install` 导出的前缀目录）。
- `mantis_hardware_interface` 与 `mantis_kinematics_plugin` 构建时已启用 `INSTALL_RPATH_USE_LINK_PATH`，运行期会自动定位所链接的 `mantis-sdk` 动态库。
- 如需运行依赖 `fake_firmware.py` 的端到端集成测试，且 `mantis-sdk` 源码不在默认同级目录 `../mantis-sdk` 下，可额外传入 `-DMANTIS_SDK_TEST_SOURCE="<MANTIS_SDK_SRC>"`。

## 快速开始

### 方式一：纯模型 RViz 预览（无需硬件与 `mantis-hardwared`）

直接加载 URDF/Xacro 并在 RViz 中拖动关节滑块预览不同硬件组合：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mantis_description display.launch.py \
  link3:=200 link3_insertion_mm:=0.0 gripper:=gripper_a camera:=orbbec_astra_stereo_s_u3 gui:=true
```

独立预览默认使用 `orbbec_astra_stereo_s_u3`，也可按需切换为 `realsense_d405` 或 `none`（不挂载相机）；控制栈则通过 `hardware.yaml` 显式选择 `orbbec_astra_stereo_s_u3` 或 `realsense_d405`。

### 方式二：无硬件仿真体验（推荐首次完整上手）

借助 `mantis-sdk` 内置的 `fake_firmware.py`，无需真实机械臂即可跑通 `mantis-hardwared → ros2_control → MoveIt 2 → MoveIt Servo` 完整流程：

1. **启动固件模拟器**：在终端 1 进入 `mantis-sdk` 根目录执行，记下打印出的伪终端路径，如 `/dev/pts/N`：

   ```bash
   python3 tests/fake_firmware.py
   ```

2. **启动 `mantis-hardwared`**：在终端 2 进入 `mantis-sdk` 根目录执行，将 `/dev/pts/N` 替换为终端 1 输出的路径：

   ```bash
   install -d -m 700 /tmp/mantis-sim
   ./build/mantis-hardwared \
     --serial /dev/pts/N \
     --socket /tmp/mantis-sim/hardware.sock \
     --hardware config/hardware.example.yaml \
     --config config/hardwared.yaml
   ```

3. **启动完整控制栈**：在终端 3 进入 `mantis-ros2` 根目录执行；将 `<MANTIS_SDK_DIR>` 替换为本机 `mantis-sdk` 路径，确保与终端 2 使用同一份 `hardware.yaml`：

   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 launch mantis_servo servo.launch.py \
     hardware_file:=<MANTIS_SDK_DIR>/config/hardware.example.yaml \
     socket_path:=/tmp/mantis-sim/hardware.sock
   ```

   如果只需要基础控制或 MoveIt 规划，也可分别改用 `mantis_bringup control.launch.py` 或 `mantis_moveit_config moveit.launch.py`。

4. **检查状态或启动键盘遥操作**：在终端 4 进入 `mantis-ros2` 根目录执行：

   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 control list_controllers -c /mantis/controller_manager
   ros2 topic echo /mantis/joint_state_broadcaster/joint_states --once
   python3 scripts/servo_keyboard_teleop.py
   ```

### 方式三：连接真实机械臂

1. 确认驱动板供电拨动开关已拨至 **`ON`**，且 12V 舵机供电早于或与 USB 控制线同时接通。
2. 按 `mantis-sdk` 文档准备与当前机械臂一致的 `hardware.yaml`，将 `simulation` 设为 `false` 并核对 `link3`、`link3_insertion_mm`、`gripper`、`camera`；然后创建 `0700` 权限目录并启动 `mantis-hardwared`，例如监听 `/run/user/$(id -u)/mantis/hardware.sock`。
3. 在 `mantis-ros2` 根目录使用**同一份** `hardware.yaml` 与 `socket_path` 启动完整控制栈，或按需改用 `control.launch.py`、`moveit.launch.py`：

   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 launch mantis_servo servo.launch.py \
     hardware_file:=/path/to/hardware.yaml \
     socket_path:=/run/user/$(id -u)/mantis/hardware.sock
   ```

> 运动前请确认机器狗静止稳定、机械臂工作空间内无障碍物且急停或断电开关可用，并优先从低速指令开始测试；机器狗运动期间严禁驱动机械臂。

## 启动指南

### 启动入口对比

| 启动入口 | 用途 | 默认激活机械臂控制器 | 依赖 `mantis-hardwared` |
| --- | --- | --- | --- |
| `mantis_description` / `display.launch.py` | 纯 URDF/Xacro 模型与 RViz 滑块预览 | 无 | 否 |
| `mantis_bringup` / `control.launch.py` | 基础 `ros2_control` 控制、轨迹/夹爪 Action 与状态发布 | `arm_trajectory_controller`（可选 `servo`） | 是 |
| `mantis_moveit_config` / `moveit.launch.py` | 基础控制栈 + MoveIt 2 规划、碰撞检测与轨迹执行 | `arm_trajectory_controller` | 是 |
| `mantis_servo` / `servo.launch.py` | 完整控制栈（控制 + MoveIt 2 + 50 Hz 实时参考伺服） | 启动时为 `arm_trajectory_controller`，`enable` 后切换至 `arm_servo_controller` | 是 |

`moveit.launch.py` 与 `servo.launch.py` 默认会自动启动基础控制栈（`servo.launch.py` 还会启动 `move_group`），不要并行重复启动 `control.launch.py`。如需分进程接入已运行的控制栈或 MoveIt，传入 `start_control:=false`（及 `start_moveit:=false`）并保持 `hardware_file`、`instance_id`、`socket_path` 一致。

### 通用 Launch 参数

`control.launch.py`、`moveit.launch.py`、`servo.launch.py` 共享以下参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `hardware_file` | `/etc/tnca-mantis/hardware.yaml` | 与 `mantis-hardwared` 共享的硬件配置（`schema_version: 1`） |
| `runtime_file` | `""` | 可选 `runtime.env`，仅允许 `MANTIS_INSTANCE_ID` 与 `ROS_DOMAIN_ID` |
| `instance_id` | 环境变量 `MANTIS_INSTANCE_ID` 或 `mantis` | 命名空间与连杆/关节前缀（正则 `[a-z][a-z0-9_]{0,31}`） |
| `socket_path` | `/run/tnca-mantis/hardware.sock` | `mantis-hardwared` UDS 路径 |
| `session_ttl_ms` | `3000` | 写入会话 TTL（`300–5000 ms`） |
| `command_timeout_ms` | `500` | 指令目标超时（`20..(session_ttl_ms-1)`） |
| `state_timeout_ms` | `1000` | 实测状态最大允许过期时间（`20–5000 ms`） |
| `rpc_timeout_ms` | `3000` | 生命周期与模式切换 RPC 超时（`100–10000 ms`） |
| `disable_torque_on_deactivate` | `false` | 硬件接口反激活并确认 HOLD 后是否卸力 |

各入口额外参数：`control.launch.py` 支持 `initial_controller:=trajectory|servo`（默认 `trajectory`）；`moveit.launch.py` 支持 `start_control:=true|false`；`servo.launch.py` 支持 `start_control` 与 `start_moveit`（默认均为 `true`）。

### 启动后加载的节点与控制器

| 节点 / 控制器 | 类型 | 加载条件 |
| --- | --- | --- |
| `hardware_monitor` | 常驻只读硬件状态桥接与受控软重启服务（`mantis_hardware_monitor`） | `start_control:=true`，始终运行 |
| `hardware_ready_gate` | 一次性硬件就绪等待门控，等待 `READY` 或已确认 `HOLD` 后退出 | `start_control:=true`，仅启动阶段运行 |
| `robot_state_publisher` | TF 与模型状态广播 | `start_control:=true` |
| `ros2_control_node`（`controller_manager`） | 50 Hz 控制器管理器与 `MantisSystem` | `start_control:=true` |
| `joint_state_broadcaster` | 实测时间戳 `JointState` 广播与夹爪限速 | `start_control:=true`（始终激活） |
| `arm_trajectory_controller` | 3-DOF 臂体轨迹控制（`JointTrajectoryController`） | 默认激活；进入 Servo 时停用 |
| `arm_servo_controller` | 3-DOF 臂体实时位置前向控制（`servo_position`） | 默认以 `inactive` 加载；`enable` 后激活 |
| `gripper_controller` | 夹爪 Action 控制（`GripperActionController`，含堵转检测） | 始终激活，轨迹/伺服模式均可独立使用 |
| `move_group` | MoveIt 2 规划场景、OMPL 规划与解析 IK 执行 | `moveit.launch.py`、`servo.launch.py`（`start_moveit:=true`） |
| `servo_reference` / `servo_reference_collision` | 50 Hz 独立参考轨迹生成与双线程碰撞距离监测 | `servo.launch.py` |

## 控制方式

以下所有话题、服务与 Action 均以默认实例 `/mantis`（前缀 `mantis_`）为例；多实例部署时将 `/mantis` 与 `mantis_` 替换为对应的 `/<instance_id>` 与 `<instance_id>_`。

### 关节定义

| 关节 | 类型 | 旋转轴 | 运动范围（rad） | MoveIt 最大速度（rad/s） | MoveIt 最大加速度（rad/s²） |
| --- | --- | --- | --- | --- | --- |
| `<prefix>joint_1` | 旋转 | Z | `[-3.1416, +3.1416]`（`[-π, +π]`） | `0.8` | `2.0` |
| `<prefix>joint_2` | 旋转 | Z | `[-1.5708, +1.5708]`（`[-π/2, +π/2]`） | `0.8` | `2.0` |
| `<prefix>joint_3` | 旋转 | Z | `[-0.7854, +3.1416]`（`[-π/4, +π]`） | `0.8` | `2.0` |
| `<prefix>gripper_joint` | 旋转 | Z（`gripper_a` 为 `-Z`） | `[0.0, 2.15]`（`gripper_a`）<br>`[0.0, 1.50]`（`legacy_gripper`） | `0.8` | `2.0` |

> `gripper_a` 的其余连杆关节由 URDF `mimic` 关系自动联动，控制时只需驱动 `gripper_joint`（`0.0` 为闭合，数值增大为张开）。

### 1. ROS 2 标准轨迹与夹爪控制

`controller_manager` 更新频率为 `50 Hz`，`gripper_controller` 默认 `goal_tolerance: 0.03` 并启用堵转检测（`allow_stalling: true`，`stall_velocity_threshold: 0.05`，`stall_timeout: 0.35 s`）。

```bash
# 发送臂体轨迹目标（移动到就绪姿态 ready: [0.0, 0.0, 2.356]）
ros2 action send_goal /mantis/arm_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "{
    trajectory: {
      joint_names: [mantis_joint_1, mantis_joint_2, mantis_joint_3],
      points: [
        {
          positions: [0.0, 0.0, 2.356],
          time_from_start: {sec: 3, nanosec: 0}
        }
      ]
    }
  }"

# 控制夹爪开合（0.0 = 闭合；gripper_a 张开参考位 2.0，legacy_gripper 为 1.5）
ros2 action send_goal /mantis/gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand "{
    command: {position: 1.0, max_effort: 0.0}
  }"

# 可选：动态设置夹爪速度上限（限幅 [0.0, 2.0] rad/s）
ros2 topic pub --once /mantis/gripper_speed_limit std_msgs/msg/Float64 "{data: 1.0}"

# 查看实测关节状态
ros2 topic echo /mantis/joint_state_broadcaster/joint_states --once
```

### 2. MoveIt 2 运动规划

`moveit.launch.py` 基于 `hardware.yaml` 同步展开 URDF、SRDF、碰撞矩阵与解析运动学配置：

- **规划组**：`<prefix>arm`（运动学链 `<prefix>base_link → <prefix>tool_0`，由 `mantis_kinematics_plugin` 提供解析 FK/IK）与 `<prefix>gripper`。
- **预置命名状态**：`ready`（`[0, 0, 2.356]`）、`stow`（`[0, -1.5, 3.07]`）、`closed`（`0.0`）、`open`（`gripper_a` 为 `2.0`，`legacy_gripper` 为 `1.5`）。
- **规划器与缩放**：内置 OMPL（`RRTConnectkConfigDefault`），`mantis_moveit_config/config/joint_limits.yaml` 默认速度与加速度缩放系数均为 `0.4`，可在规划请求中按需覆盖。

### 3. MoveIt Servo 实时控制

`servo.launch.py` 在 `50 Hz` 下维护独立参考轨迹，结合官方 MoveIt Servo 2.5（奇异点减速、关节限位、独立线程碰撞距离缩放）与 Ruckig 动态平滑/制动路径验证，再通过 `arm_servo_controller` 下发；起点靠近碰撞边界时，允许沿远离障碍或减小穿透方向低速退出。`mantis_servo/config/reference.yaml` 默认限值：本体关节速度 `0.35 rad/s`、加速度 `1.2 rad/s²`、加加速度 `6.0 rad/s³`，TCP 线速度 `0.05 m/s`；指令超时 `0.60 s`，反馈软/硬超时 `0.8 / 1.5 s`；静止确认窗口 `0.12 s`、停稳位置误差 `0.08 rad`。

#### 方式 A：使用独立键盘遥操作脚本（推荐）

先启动 `servo.launch.py`，再在另一个已 `source` 环境的终端运行独立脚本（自动进入 Servo，退出时自动制动并交回轨迹控制器）：

```bash
python3 scripts/servo_keyboard_teleop.py
# 多实例或使用 legacy_gripper 时可传参：
python3 scripts/servo_keyboard_teleop.py --instance-id mantis --gripper gripper_a
```

常用按键：`t`/`j` 切换笛卡尔平移/关节点动、`f` 切换 `base_link`/`tcp` 坐标系、`W/S/A/D/Q/E` 控制 X/Y/Z 平移、`1/2/3` 与 `r` 控制关节与方向、`o`/`c`/`g` 步进夹爪、`↑`/`↓` 切换低中高速度档位、`Space` 立即制动、`Ctrl+C` 退出。

#### 方式 B：直接通过 ROS 2 服务与话题控制

```bash
# 1. 请求进入 Servo 模式，确认状态变为 HOLDING 且 ready=true
ros2 service call /mantis/servo_reference/enable std_srvs/srv/SetBool '{data: true}'
ros2 topic echo /mantis/servo_reference/status --once

# 2a. 笛卡尔平移速度（单位 m/s；坐标系为 mantis_base_link 或 mantis_tcp，角速度须为零）
ros2 topic pub -r 50 /mantis/servo_reference/delta_twist_cmds geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now, frame_id: mantis_base_link}, twist: {linear: {x: 0.01}}}'

# 2b. 或关节点动速度（单位 rad/s；须按 joint_1/2/3 顺序且 displacements 为空；切换输入类型前须先停稳）
ros2 topic pub -r 50 /mantis/servo_reference/delta_joint_cmds control_msgs/msg/JointJog \
  '{header: {stamp: now, frame_id: mantis_base_link}, joint_names: [mantis_joint_1, mantis_joint_2, mantis_joint_3], velocities: [0.1, 0.0, 0.0]}'

# 3. 显式制动并退出 Servo，交回轨迹控制器
ros2 service call /mantis/servo_reference/stop std_srvs/srv/Trigger '{}'
ros2 service call /mantis/servo_reference/enable std_srvs/srv/SetBool '{data: false}'
```

### 核心 ROS 2 接口总表

以下接口位于 `/<instance_id>/` 下（`/tf` 与 `/tf_static` 保持全局）：

| 名称 | 类型 | 类别 | 说明 |
| --- | --- | --- | --- |
| `hardware_monitor/status` | `diagnostic_msgs/DiagnosticArray` | Topic（输出） | 常驻硬件连接、设备阶段、电源/固件状态与故障诊断，频率 5 Hz |
| `hardware_monitor/reboot` | `std_srvs/Trigger` | Service | 触发控制器受控软重启（固件 `T600`），空闲静止或故障锁存态可用 |
| `joint_state_broadcaster/joint_states` | `sensor_msgs/JointState` | Topic（输出） | 带硬件采样时间戳的 4 关节实测位置与速度 |
| `joint_state_broadcaster/dynamic_joint_states` | `control_msgs/DynamicJointState` | Topic（输出） | 完整硬件状态接口（采样号、设备阶段、模式、故障码等） |
| `gripper_speed_limit` | `std_msgs/Float64` | Topic（输入） | 夹爪速度上限设定，限幅 `[0.0, 2.0]` rad/s |
| `arm_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Action | 3 个本体关节轨迹执行接口 |
| `gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | Action | 夹爪开合位置控制接口（轨迹/伺服模式均可独立调用） |
| `servo_reference/enable` | `std_srvs/SetBool` | Service | `true` 进入 Servo，`false` 停稳并交回轨迹控制器 |
| `servo_reference/stop` | `std_srvs/Trigger` | Service | 制动并保留 Servo 会话，可重复调用，等待 `HOLDING` 与 `settled=true` |
| `servo_reference/delta_twist_cmds` | `geometry_msgs/TwistStamped` | Topic（输入） | TCP 平移速度（m/s）；`frame_id` 为 `<prefix>base_link` 或 `<prefix>tcp`，角速度须为零 |
| `servo_reference/delta_joint_cmds` | `control_msgs/JointJog` | Topic（输入） | 按 `joint_1`、`joint_2`、`joint_3` 顺序的关节速度（rad/s），`displacements` 须为空 |
| `servo_reference/reference_tcp` | `geometry_msgs/PoseStamped` | Topic（输出） | 参考 TCP 在 `<prefix>base_link` 下的位姿 |
| `servo_reference/reference` | `trajectory_msgs/JointTrajectory` | Topic（输出） | 3 关节参考位置、速度与加速度 |
| `servo_reference/status` | `diagnostic_msgs/DiagnosticArray` | Topic（输出） | Servo 状态机、ready/settled、跟随误差、缩放系数与拒绝计数 |

## 验证与测试

- **运行态只读检查**（默认命名空间 `/mantis`）：

  ```bash
  ros2 topic echo /mantis/hardware_monitor/status --once
  ros2 control list_controllers -c /mantis/controller_manager
  ros2 topic echo /mantis/joint_state_broadcaster/joint_states --once
  ros2 topic echo /mantis/servo_reference/status --once
  ```

- **运行自动化测试套件**：

  ```bash
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  colcon test --event-handlers console_direct+
  colcon test-result --verbose
  ```

  单元测试可完全独立运行，覆盖配置解析、硬件接口状态机、多组合 URDF/SRDF/运动学与参考轨迹算法；当检测到 `mantis-sdk/tests/fake_firmware.py` 时，会自动运行依赖真实 `mantis-hardwared` 的 `control_loop`、`moveit_execution` 与 `servo_integration` 端到端集成测试。

## 二次开发

### 嵌入多机或移动底盘 URDF

在自定义 Xacro 中引入 `mantis_macro.xacro` 与 `mantis.ros2_control.xacro`，通过 `parent`、`prefix` 和 `<origin>` 将 Mantis 机械臂挂载到父连杆上：

```xml
<xacro:include filename="$(find mantis_description)/urdf/mantis_macro.xacro"/>
<xacro:include filename="$(find mantis_description)/urdf/mantis.ros2_control.xacro"/>

<xacro:load_mantis
    parent="base_mount_link"
    prefix="mantis_"
    link3="200"
    link3_insertion_mm="0.0"
    gripper="gripper_a"
    camera="orbbec_astra_stereo_s_u3">
  <origin xyz="0 0 0" rpy="0 0 0"/>
</xacro:load_mantis>

<xacro:mantis_ros2_control
    prefix="mantis_"
    link3="200"
    gripper="gripper_a"
    camera="orbbec_astra_stereo_s_u3"
    socket_path="/run/tnca-mantis/hardware.sock"
    simulation="false"/>
```

### 多实例部署

为每台机械臂分配独立的 `instance_id`（满足 `[a-z][a-z0-9_]{0,31}`）与 `socket_path`，所有节点/控制器命名空间（`/<instance_id>/`）与 TF 连杆/关节前缀（`<instance_id>_`）均会自动派生。也可通过 `runtime_file` 统一传入 `MANTIS_INSTANCE_ID` 与 `ROS_DOMAIN_ID`。

### 上层 Servo 客户端编写要点

- 发送 `delta_twist_cmds` 与 `delta_joint_cmds` 时直接传入 SI 物理速度（m/s、rad/s），超限时参考生成器会按 `reference.yaml` 与碰撞距离自动缩放；
- 停止运动后应停止持续发布零速度（或仅在归零时发送一帧零值），让节点顺利由 `BRAKING` 进入 `HOLDING`；在笛卡尔速度与关节速度两种输入之间切换前须先停稳；
- 夹爪始终由独立的 `gripper_controller/gripper_cmd` Action 控制。

## 常见问题与排错

- **编译时报找不到 `mantis` 或缺少 `mantis::kinematics`**：确认已编译 `mantis-sdk`（保持 `MANTIS_BUILD_KINEMATICS=ON`）并执行 `cmake --install build --prefix <PREFIX>` 导出，再在 `colcon build` 时传入 `-DCMAKE_PREFIX_PATH="<PREFIX>"` 或 `-Dmantis_DIR="<PREFIX>/lib/cmake/mantis"`。
- **启动后控制栈处于等待状态或 `MantisSystem` 在 `on_configure` 阶段失败**：若因未接通 12V 供电或固件故障锁存等原因导致硬件尚未就绪，`hardware_ready_gate` 会保持等待，可通过 `ros2 topic echo /mantis/hardware_monitor/status --once` 查看实时电压与固件故障原因，排除供电问题后调用 `ros2 service call /mantis/hardware_monitor/reboot std_srvs/srv/Trigger '{}'` 软重启恢复。若已进入 `on_configure` 但启动失败，请确认当前用户有权访问 `socket_path` 且两边使用了同一份 `hardware.yaml`；硬件接口会严格校验 `link3`、`camera`、`simulation`、`active_gripper_profile`、`protocol == json-v1`、`mapping == mantis-urdf-v1`、`startup == 2`、`source == serial` 以及舵机在线掩码（`31`），任一项不一致都会拒绝启动。
- **启动 `servo_reference` 报错参数无效或运动指令被拒绝**：`reference_node` 禁止启用 `use_sim_time=true` 且所有参数运行期只读（修改配置后须重启节点）；指令被拒绝时，请确认已调用 `servo_reference/enable`、`frame_id` 为 `<prefix>base_link` 或 `<prefix>tcp`、`delta_twist_cmds` 角速度为零，且切换 Twist/Joint 前已停稳。
- **任一核心进程退出导致整个 Launch 终止**：`hardware_monitor`、`ros2_control_node`、`robot_state_publisher`、`move_group` 与 `servo_reference` 均配置为必需进程，请结合终端日志排查最先退出的节点。

## 相关组件

- `mantis-release`：整机 Debian 安装包（`tnca-mantis`）发布、版本说明、整机安装与使用说明及二次开发说明
- `mantis-web-frontend`：基于 Vue 3 + Vite 的浏览器控制前端（实时视频、点选抓取、点动控制）
- `mantis-web-backend`：浏览器接入后端（`mantis-web` HTTP/WebSocket 网关与 `mantis-video-gateway` WebRTC 视频网关）
- `mantis-ros2-app`：产品控制 gRPC 网关（`mantis_control_gateway`）、视觉 ROS 2 适配器与应用启动配置
- `mantis-sdk`：Linux 设备守护进程（`mantis-hardwared`）、C++ 设备客户端、CLI 工具与解析运动学库
- `mantis-vision`：相机采集守护进程（`mantis-visiond`）、深度定位、感知与 H.264 视频编码
- `mantis-firmware`：ESP32 底层控制固件（舵机总线驱动、上电自检、保护机制与串口/HTTP JSON 协议）

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`). See [LICENSE](LICENSE) for the full license text.

Some base link models, mass/inertia data, and geometric parameters in `src/mantis_description`, including `meshes/mantis_m2/` and `meshes/gripper/legacy_gripper.stl`, are modified and derived from Waveshare RoArm-M2 (Copyright (C) 2025 Waveshare, GPL-3.0-or-later). Modifications include reworked visual and collision meshes, parameterized Link3 length and tube insertion depth, and added Gripper-A and wrist-mounted camera assemblies.
