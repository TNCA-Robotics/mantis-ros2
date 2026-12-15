# mantis-ros2

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue?logo=ros&logoColor=white) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white) ![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white) [![License](https://img.shields.io/badge/License-AGPL--3.0--or--later-blue)](LICENSE)

English | [中文](README.md)

The core ROS 2 Humble workspace for the Mantis robotic arm, providing modular URDF/Xacro models, a `ros2_control` hardware interface, an analytical kinematics plugin, MoveIt 2 motion planning, and real-time MoveIt Servo.

In the Mantis system, the control stack runs top-to-bottom as `mantis-web-frontend → mantis-web-backend → mantis-ros2-app → mantis-ros2 → mantis-sdk (hardwared) → mantis-firmware`, while camera and media resources are managed centrally by `mantis-vision`. This repository connects to the underlying serial daemon `mantis-hardwared` and exposes standard ROS 2 control, motion planning, and real-time servo capabilities. It depends only on `mantis-sdk` and standard ROS 2 Humble, and can be built, simulated, tested, and extended independently of the application layer. It is intended for ROS 2 developers and robotics system integrators.

**Safety Notice**: **Never drive the robotic arm while the quadruped robot is in motion.** Before standing up, lying down, turning, walking, or adjusting body posture, retract the arm to a safe position and confirm it is completely stationary; control the arm only when the quadruped is stationary and stable.

> **Note on the prebuilt `.deb` package (`tnca-mantis`)**
>
> On devices with the full-system `.deb` package installed (available from the GitHub Releases page of `mantis-release`), this control stack and `mantis-hardwared` are preinstalled under `/opt/tnca-mantis` and managed by systemd services; **out-of-the-box operation requires no rebuilding from source**. In that setup, this repository serves primarily for:
> 1. **Interface and control reference**: Look up joint limits, coordinate frames, and Topic / Action / Service interfaces in [Launch Guide](#launch-guide) and [Control Methods](#control-methods) when developing ROS 2 / MoveIt / Servo applications, or run `scripts/servo_keyboard_teleop.py` for keyboard testing; before taking over the product controllers, stop the corresponding product service per the Developer Guide in `mantis-release`.
> 2. **Robot model reuse**: Include the URDF/Xacro files and meshes from `mantis_description` in a custom mobile base, multi-robot simulation, or MoveIt workspace.
> 3. **Source customization and development**: Modify models, controllers, kinematics, or Servo behavior and build/test independently following this guide.
>
> For standalone development and simulation on a standard ROS 2 Humble host, read [Requirements and Dependencies](#requirements-and-dependencies), [Building the Workspace](#building-the-workspace), and [Quick Start](#quick-start) in order.

## Table of Contents

- [Core Features](#core-features) — Overview of the 6 packages: model, hardware interface, analytical kinematics, control stack, MoveIt 2, and real-time Servo
- [Core Concepts](#core-concepts) — Layered architecture, shared hardware configuration, mode handover, and Link3 insertion depth
- [Package Structure](#package-structure) — Workspace directory tree and key files per package
- [Requirements and Dependencies](#requirements-and-dependencies) — ROS 2 Humble, `mantis-sdk`, and dependency installation commands
- [Building the Workspace](#building-the-workspace) — Pointing `colcon` to an exported `mantis-sdk` prefix
- [Quick Start](#quick-start) — Standalone RViz preview, hardware-free simulation, and physical arm startup
- [Launch Guide](#launch-guide) — Launch entrypoints, common arguments, and loaded nodes/controllers
- [Control Methods](#control-methods) — Joint definitions, trajectory/gripper actions, MoveIt 2 planning, and MoveIt Servo (including keyboard teleop)
- [Verification and Testing](#verification-and-testing) — Runtime checks and unit/end-to-end automated tests
- [Development](#development) — Embedding in custom Xacro, multi-instance deployment, and Servo client guidelines
- [Troubleshooting](#troubleshooting) — SDK discovery, startup validation errors, and Servo runtime issues
- [Related Components](#related-components) — Other repositories in the Mantis system
- [License](#license) — Copyright, license, and upstream model attribution

## Core Features

- **Modular robot models (`mantis_description`)**: Parameterized URDF/Xacro and a standalone RViz preview entrypoint supporting `140 mm` / `200 mm` Link3 lengths with tube insertion compensation, `gripper_a` (with mimic linkage joints) and `legacy_gripper`, and `orbbec_astra_stereo_s_u3` (default) / `realsense_d405` / `none` wrist camera configurations.
- **Hardware interface, measured state broadcasting, and hardware monitor (`mantis_hardware_interface`)**: `MantisSystem` connects to `mantis-hardwared` over a local UDS, exports 4 active joints (`joint_1`, `joint_2`, `joint_3`, `gripper_joint`), and handles mutually exclusive `TRAJECTORY`/`SERVO` mode switching, HOLD confirmation, fault recovery, and independent arm/gripper startup and recovery idle holding. `MeasuredJointStateBroadcaster` publishes `JointState` messages with hardware sample timestamps and supports gripper speed limiting (`gripper_speed_limit`). `mantis_hardware_monitor` provides an always-on read-only status bridge, a controlled soft reboot service, and an optional hardware readiness gate.
- **Analytical kinematics plugin (`mantis_kinematics_plugin`)**: Wraps `libmantis_kinematics` C ABI from `mantis-sdk` as a MoveIt `KinematicsBase` plugin for fast analytical FK/IK, automatically cross-checking FK consistency against the URDF on startup.
- **Base control stack (`mantis_bringup`)**: `control.launch.py` loads `hardware.yaml`, starts the always-on `hardware_monitor` and the `hardware_ready_gate`, and brings up `robot_state_publisher`, the 50 Hz `controller_manager`, `arm_trajectory_controller`, `gripper_controller`, and `arm_servo_controller` once the hardware is ready.
- **MoveIt 2 motion planning (`mantis_moveit_config`)**: `moveit.launch.py` dynamically expands URDF/SRDF and collision matrices from the same `hardware.yaml`, configured with OMPL (`RRTConnectkConfigDefault`) and the analytical kinematics plugin.
- **Real-time reference servo (`mantis_servo`)**: `servo.launch.py` combines official MoveIt Servo 2.5 and Ruckig to maintain an independent 50 Hz reference trajectory with full PlanningScene collision checking, singularity slowdown, automatic `arm_trajectory_controller ↔ arm_servo_controller` handover, translational `TwistStamped` and `JointJog` inputs, and a standalone keyboard teleoperation script.

## Core Concepts

### 1. Layered Architecture and Three Launch Levels

The 6 ROS 2 packages are stacked in three layers with progressive launch entrypoints:

```text
Application / MoveIt Clients / Servo Clients / Standalone Teleop Script
        │
┌───────┴───────────────────────────────────────────────────────────────┐
│  mantis-ros2 (select the entrypoint for the required layer)           │
│                                                                       │
│  [Layer 3] servo.launch.py   (mantis_servo)                           │
│            └─ 50 Hz reference servo + MoveIt Servo + Ruckig braking   │
│  [Layer 2] moveit.launch.py  (mantis_moveit_config)                   │
│            └─ move_group + OMPL planning + mantis_kinematics_plugin   │
│  [Layer 1] control.launch.py (mantis_bringup)                         │
│            ├─ hardware_monitor (always-on status & soft reboot)       │
│            ├─ hardware_ready_gate (waits for hardware readiness)      │
│            └─ robot_state_publisher + ros2_control (50 Hz)            │
│               ├─ mantis_description (parameterized URDF/Xacro model)  │
│               └─ mantis_hardware_interface (MantisSystem)             │
└──────────────────────────────────┬────────────────────────────────────┘
                                   │  Local Unix Domain Socket (Protobuf IPC)
                                   ▼
                         mantis-hardwared (mantis-sdk)
                                   │  USB Serial (115200 8N1)
                                   ▼
                    Physical Arm / fake_firmware.py Simulator
```

- **Cascaded startup by default**: Launching a higher layer automatically starts the layers below it, such as `servo.launch.py` starting the base control stack, `move_group`, and `servo_reference` in order. To attach to an already running control stack or MoveIt instance in a separate process, pass `start_control:=false` or `start_moveit:=false`.
- **Readiness gating and required-process supervision**: Starting the base control stack first launches the always-on `hardware_monitor` node for hardware diagnostics and soft reboot service, together with the one-shot `hardware_ready_gate`. While the hardware has not yet reached `READY` or confirmed `HOLD`, such as before 12 V power is supplied or while a firmware fault is latched, the control stack waits and starts `ros2_control_node` and higher layers automatically once the hardware recovers or reboots into readiness. `hardware_monitor`, `ros2_control_node`, `robot_state_publisher`, `move_group`, and `servo_reference` are supervised as required processes; if any exits unexpectedly, the entire launch terminates cleanly.

### 2. Shared Configuration and Instance Namespace

- **Single source of truth (`hardware.yaml`)**: `mantis-ros2` and `mantis-hardwared` share the same `hardware.yaml` (`schema_version: 1`), with optional `ready_pose` and `stow_pose`. During `on_configure`, `MantisSystem` strictly checks `link3`, `camera`, `gripper`, and `simulation` against `mantis-hardwared` and rejects startup on any mismatch.
- **Instance prefix (`instance_id`)**: All nodes, controllers, topics, services, and actions live under `/<instance_id>/` (default `/mantis`), and the arm's own link and joint names carry the `<instance_id>_` prefix (default `mantis_`). The standalone URDF root link remains `world`, and `/tf` and `/tf_static` remain global.

### 3. Control Mode Handover (`TRAJECTORY` ↔ `SERVO`)

The three arm joints allow only one active write mode at a time, managed mutually exclusively by `MantisSystem` and `mantis-hardwared`:

- **Trajectory mode (`TRAJECTORY`, default)**: Owned by `arm_trajectory_controller` for MoveIt 2 execution or direct `FollowJointTrajectory` goals.
- **Real-time Servo mode (`SERVO`)**: Owned by `arm_servo_controller`. Calling `servo_reference/enable` (`data: true`) checks measured feedback and performs controller and `hardwared` mode handover automatically; calling `data: false` brakes to a settled stop and hands ownership back to the trajectory controller. Internal states follow `INACTIVE → STARTING → HOLDING ↔ RUNNING → BRAKING` (freezing output into `FAULT` on hard timeout or interface loss).
- **Independent gripper control**: `gripper_controller` remains active independently in both trajectory and Servo modes.

### 4. Link3 Insertion Depth (`link3_insertion_mm`)

- The third link (Link3) uses a carbon-fiber tube with nominal specification `link3` of `140` or `200` (mm). The depth inserted into structural sockets on each unit is configured via `link3_insertion_mm` (mm, default `0.0`).
- **Effective length = `link3 - link3_insertion_mm`** (e.g., `link3: 200`, `link3_insertion_mm: 11.75` yields `188.25 mm`). The configuration loader passes the same value to both Xacro and `mantis_kinematics_plugin`, keeping the URDF geometry, collision model, and analytical FK/IK consistent.

## Package Structure

```text
mantis-ros2/
├── scripts/
│   └── servo_keyboard_teleop.py              # Standalone Servo keyboard teleop script
└── src/
    ├── mantis_description/                   # Parameterized robot model and standalone preview
    │   ├── launch/display.launch.py          # Standalone RViz model viewer
    │   ├── rviz/display.rviz                 # Default RViz configuration
    │   ├── meshes/                           # Arm, gripper, and camera mesh assets
    │   └── urdf/
    │       ├── mantis.urdf.xacro             # Top-level URDF entrypoint
    │       ├── mantis_macro.xacro            # Top-level assembly macro (load_mantis)
    │       ├── mantis.ros2_control.xacro     # ros2_control hardware macro (mantis_ros2_control)
    │       ├── mantis_camera_macro.xacro     # Orbbec / D405 camera and bracket macro
    │       ├── arms/mantis_arm_macro.xacro   # 3-DOF arm and Link3 insertion geometry
    │       └── end_effectors/                # Gripper-A (with mimic) and legacy_gripper macros
    │
    ├── mantis_hardware_interface/            # ros2_control hardware plugin, state broadcaster & hardware monitor
    │   ├── include/mantis_hardware_interface/
    │   ├── src/
    │   │   ├── mantis_system.cpp             # MantisSystem hardware plugin (hardwared UDS client)
    │   │   ├── measured_joint_state_broadcaster.cpp  # Hardware-timestamped broadcaster & gripper speed limit
    │   │   └── hardware_monitor.cpp          # Always-on status/soft-reboot bridge & readiness gate node
    │   └── test/                             # Hardware state-machine and mutual-exclusion unit tests
    │
    ├── mantis_kinematics_plugin/             # MoveIt analytical kinematics plugin
    │   ├── include/mantis_kinematics_plugin/
    │   └── src/mantis_kinematics_plugin.cpp  # Wraps libmantis_kinematics C ABI with URDF FK checks
    │
    ├── mantis_bringup/                       # Base control stack and configuration loader
    │   ├── launch/control.launch.py          # ros2_control + robot_state_publisher entrypoint
    │   ├── config/controllers.yaml           # 50 Hz controller_manager and controller settings
    │   ├── mantis_bringup/                   # hardware.yaml / runtime.env parsing & supervision
    │   └── test/                             # Configuration unit tests and fake-firmware end-to-end integration tests
    │
    ├── mantis_moveit_config/                 # Dynamic MoveIt 2 planning configuration
    │   ├── launch/moveit.launch.py           # Base control stack + move_group entrypoint
    │   ├── config/                           # SRDF, collision pairs, joint limits, kinematics & OMPL
    │   ├── mantis_moveit_config/             # Dynamic parameter expansion
    │   └── test/                             # Hardware matrix, kinematics, and MoveIt execution tests
    │
    └── mantis_servo/                         # 50 Hz real-time reference Servo and safety braking
        ├── launch/servo.launch.py            # Complete control stack (control + MoveIt + Servo)
        ├── config/
        │   ├── reference.yaml                # Reference dynamics, following envelope & timeouts
        │   └── servo.yaml                    # Official MoveIt Servo 2.5 parameters
        ├── include/mantis_servo/             # Reference and ServoAdapter headers
        ├── src/                              # reference_node, Ruckig reference & passthrough filter
        └── test/                             # Reference unit tests, model matrix & end-to-end tests
```

## Requirements and Dependencies

- **OS and ROS 2**: Linux + ROS 2 Humble. Ubuntu 22.04 is recommended for development and simulation; `mantis_servo` depends on the Humble version of MoveIt Servo 2.5 and Ruckig.
- **Build tools**: CMake ≥ 3.16, C++17 compiler, and `colcon`.
- **Upstream dependency (`mantis-sdk`)**: Build `mantis-sdk` with the default `MANTIS_BUILD_KINEMATICS=ON` to provide `mantis::device`, `mantis::kinematics`, and `mantis-hardwared`, and export its CMake package files and headers to a local prefix directory such as `build/install` or `$HOME/.local`:

  ```bash
  # Run inside the mantis-sdk repository root
  cmake --install build --prefix build/install
  ```

- **Install ROS 2 and system packages** (Ubuntu 22.04 + ROS 2 Humble):

  ```bash
  sudo apt install \
    python3-colcon-common-extensions python3-yaml python3-pytest \
    protobuf-compiler python3-protobuf \
    ros-humble-ros2-control ros-humble-ros2-controllers \
    ros-humble-xacro ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui \
    ros-humble-rviz2 ros-humble-moveit ros-humble-moveit-servo ros-humble-ruckig
  ```

  Alternatively, in an initialized `rosdep` environment (skip `mantis_sdk` since it is exported from source):

  ```bash
  rosdep install --from-paths src --ignore-src -r -y --skip-keys mantis_sdk
  ```

## Building the Workspace

From the `mantis-ros2` root directory, replace `<MANTIS_SDK_PREFIX>` with the export prefix used for `mantis-sdk` (for example `../mantis-sdk/build/install` or `$HOME/.local`):

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers "$(nproc)" \
  --cmake-args \
  -DCMAKE_PREFIX_PATH="<MANTIS_SDK_PREFIX>" \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

Build notes:
- Instead of `-DCMAKE_PREFIX_PATH="<MANTIS_SDK_PREFIX>"`, `-Dmantis_DIR="<MANTIS_SDK_PREFIX>/lib/cmake/mantis"` can also be passed, pointing to the prefix exported by `cmake --install`.
- `mantis_hardware_interface` and `mantis_kinematics_plugin` enable `INSTALL_RPATH_USE_LINK_PATH`, so linked `mantis-sdk` shared libraries are resolved automatically at runtime.
- To enable end-to-end integration tests backed by `fake_firmware.py` when `mantis-sdk` is not in the default sibling directory `../mantis-sdk`, also pass `-DMANTIS_SDK_TEST_SOURCE="<MANTIS_SDK_SRC>"`.

## Quick Start

### Option 1: Standalone RViz Model Preview (No Hardware or `mantis-hardwared` Required)

Inspect URDF/Xacro hardware combinations directly in RViz with joint sliders:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mantis_description display.launch.py \
  link3:=200 link3_insertion_mm:=0.0 gripper:=gripper_a camera:=orbbec_astra_stereo_s_u3 gui:=true
```

The standalone preview defaults to `orbbec_astra_stereo_s_u3` and also supports `realsense_d405` or `none`. The control stack requires an explicit selection of `orbbec_astra_stereo_s_u3` or `realsense_d405` in `hardware.yaml`.

### Option 2: Hardware-Free Simulation (Recommended First Run)

Using `tests/fake_firmware.py` from `mantis-sdk`, the complete `mantis-hardwared → ros2_control → MoveIt 2 → MoveIt Servo` workflow can run without physical hardware:

1. **Start the firmware simulator**: In Terminal 1, run from the `mantis-sdk` root and note the printed PTY path, such as `/dev/pts/N`:

   ```bash
   python3 tests/fake_firmware.py
   ```

2. **Start `mantis-hardwared`**: In Terminal 2, run from the `mantis-sdk` root and replace `/dev/pts/N` with the path printed in Terminal 1:

   ```bash
   install -d -m 700 /tmp/mantis-sim
   ./build/mantis-hardwared \
     --serial /dev/pts/N \
     --socket /tmp/mantis-sim/hardware.sock \
     --hardware config/hardware.example.yaml \
     --config config/hardwared.yaml
   ```

3. **Launch the complete ROS 2 stack**: In Terminal 3, run from the `mantis-ros2` root; replace `<MANTIS_SDK_DIR>` with the local `mantis-sdk` path so both sides share the same `hardware.yaml`:

   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 launch mantis_servo servo.launch.py \
     hardware_file:=<MANTIS_SDK_DIR>/config/hardware.example.yaml \
     socket_path:=/tmp/mantis-sim/hardware.sock
   ```

   When only base control or MoveIt planning is needed, launch `mantis_bringup control.launch.py` or `mantis_moveit_config moveit.launch.py` instead.

4. **Inspect state or launch keyboard teleop**: In Terminal 4, run from the `mantis-ros2` root:

   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 control list_controllers -c /mantis/controller_manager
   ros2 topic echo /mantis/joint_state_broadcaster/joint_states --once
   python3 scripts/servo_keyboard_teleop.py
   ```

### Option 3: Connecting a Physical Arm

1. Verify the driver board power toggle switch is set to **`ON`**, and ensure 12 V servo power is connected no later than the USB control cable.
2. Prepare a `hardware.yaml` matching the physical arm following the `mantis-sdk` guide: set `simulation: false` and verify `link3`, `link3_insertion_mm`, `gripper`, and `camera`; then create a `0700` socket directory and start `mantis-hardwared`, for example on `/run/user/$(id -u)/mantis/hardware.sock`.
3. Launch the control stack from the `mantis-ros2` root with the **exact same** `hardware.yaml` and `socket_path`, or use `control.launch.py` or `moveit.launch.py` as needed:

   ```bash
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ros2 launch mantis_servo servo.launch.py \
     hardware_file:=/path/to/hardware.yaml \
     socket_path:=/run/user/$(id -u)/mantis/hardware.sock
   ```

> Before moving a physical arm, confirm the quadruped is stationary and stable, the workspace is clear, and an emergency stop or power cutoff is within reach, and start with low-speed commands; never drive the arm while the quadruped is in motion.

## Launch Guide

### Launch Entrypoints

| Launch Entrypoint | Purpose | Default Active Arm Controller | Requires `mantis-hardwared` |
| --- | --- | --- | --- |
| `mantis_description` / `display.launch.py` | Standalone URDF/Xacro RViz preview with joint sliders | None | No |
| `mantis_bringup` / `control.launch.py` | Base `ros2_control` stack, trajectory/gripper actions, and state publishing | `arm_trajectory_controller` (or `servo`) | Yes |
| `mantis_moveit_config` / `moveit.launch.py` | Base control stack + MoveIt 2 planning, collision checking, and execution | `arm_trajectory_controller` | Yes |
| `mantis_servo` / `servo.launch.py` | Complete control stack (control + MoveIt 2 + 50 Hz real-time Servo) | `arm_trajectory_controller` at startup; switches to `arm_servo_controller` on `enable` | Yes |

`moveit.launch.py` and `servo.launch.py` start the base control stack automatically (`servo.launch.py` also starts `move_group`); do not run `control.launch.py` alongside them unless attaching across processes with `start_control:=false` (and `start_moveit:=false`) using identical `hardware_file`, `instance_id`, and `socket_path`.

### Common Launch Arguments

Shared across `control.launch.py`, `moveit.launch.py`, and `servo.launch.py`:

| Argument | Default | Description |
| --- | --- | --- |
| `hardware_file` | `/etc/tnca-mantis/hardware.yaml` | Hardware configuration shared with `mantis-hardwared` (`schema_version: 1`) |
| `runtime_file` | `""` | Optional `runtime.env`; only `MANTIS_INSTANCE_ID` and `ROS_DOMAIN_ID` are allowed |
| `instance_id` | Env `MANTIS_INSTANCE_ID` or `mantis` | Namespace and link/joint prefix (regex `[a-z][a-z0-9_]{0,31}`) |
| `socket_path` | `/run/tnca-mantis/hardware.sock` | `mantis-hardwared` UDS path |
| `session_ttl_ms` | `3000` | Write session TTL (`300–5000 ms`) |
| `command_timeout_ms` | `500` | Command target timeout (`20..(session_ttl_ms-1)`) |
| `state_timeout_ms` | `1000` | Maximum permitted age of measured state (`20–5000 ms`) |
| `rpc_timeout_ms` | `3000` | Lifecycle and mode-switch RPC timeout (`100–10000 ms`) |
| `disable_torque_on_deactivate` | `false` | Whether to disable torque after deactivation and confirmed HOLD |

Additional arguments: `control.launch.py` accepts `initial_controller:=trajectory|servo` (default `trajectory`); `moveit.launch.py` accepts `start_control:=true|false`; `servo.launch.py` accepts `start_control` and `start_moveit` (both default to `true`).

### Loaded Nodes and Controllers

| Node / Controller | Type | When Loaded |
| --- | --- | --- |
| `hardware_monitor` | Always-on read-only hardware status bridge & controlled soft reboot service (`mantis_hardware_monitor`) | `start_control:=true`, always running |
| `hardware_ready_gate` | One-shot hardware readiness gate that exits once `READY` or confirmed `HOLD` is reached | `start_control:=true`, startup phase only |
| `robot_state_publisher` | TF and robot model state broadcasting | `start_control:=true` |
| `ros2_control_node` (`controller_manager`) | 50 Hz controller manager and `MantisSystem` | `start_control:=true` |
| `joint_state_broadcaster` | Hardware-timestamped `JointState` broadcaster & gripper speed limit | `start_control:=true` (always active) |
| `arm_trajectory_controller` | 3-DOF arm trajectory control (`JointTrajectoryController`) | Active by default; deactivated while in Servo |
| `arm_servo_controller` | 3-DOF real-time forward position control (`servo_position`) | Loaded `inactive` by default; activated on `enable` |
| `gripper_controller` | Gripper action control (`GripperActionController`, stall detection) | Always active in both trajectory and Servo modes |
| `move_group` | MoveIt 2 planning scene, OMPL planning, and analytical IK execution | `moveit.launch.py`, `servo.launch.py` (`start_moveit:=true`) |
| `servo_reference` / `servo_reference_collision` | 50 Hz independent reference generator & threaded collision monitor | `servo.launch.py` |

## Control Methods

All examples below use the default instance `/mantis` (prefix `mantis_`). For other instances, replace `/mantis` and `mantis_` with `/<instance_id>` and `<instance_id>_`.

### Joint Definitions

| Joint | Type | Axis | Range (rad) | MoveIt Max Velocity (rad/s) | MoveIt Max Acceleration (rad/s²) |
| --- | --- | --- | --- | --- | --- |
| `<prefix>joint_1` | Revolute | Z | `[-3.1416, +3.1416]` (`[-π, +π]`) | `0.8` | `2.0` |
| `<prefix>joint_2` | Revolute | Z | `[-1.5708, +1.5708]` (`[-π/2, +π/2]`) | `0.8` | `2.0` |
| `<prefix>joint_3` | Revolute | Z | `[-0.7854, +3.1416]` (`[-π/4, +π]`) | `0.8` | `2.0` |
| `<prefix>gripper_joint` | Revolute | Z (`-Z` for `gripper_a`) | `[0.0, 2.15]` (`gripper_a`)<br>`[0.0, 1.50]` (`legacy_gripper`) | `0.8` | `2.0` |

> The remaining linkage joints of `gripper_a` follow `gripper_joint` automatically via URDF `mimic` constraints (`0.0` is closed; increasing values open the gripper).

### 1. Standard ROS 2 Trajectory and Gripper Control

`controller_manager` runs at `50 Hz`, and `gripper_controller` uses `goal_tolerance: 0.03` with stall detection enabled (`allow_stalling: true`, `stall_velocity_threshold: 0.05`, `stall_timeout: 0.35 s`).

```bash
# Send an arm trajectory goal (move to the ready pose: [0.0, 0.0, 2.356])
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

# Command gripper position (0.0 = closed; open reference is 2.0 for gripper_a, 1.5 for legacy_gripper)
ros2 action send_goal /mantis/gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand "{
    command: {position: 1.0, max_effort: 0.0}
  }"

# Optional: set gripper speed limit dynamically (clamped to [0.0, 2.0] rad/s)
ros2 topic pub --once /mantis/gripper_speed_limit std_msgs/msg/Float64 "{data: 1.0}"

# Read measured joint states
ros2 topic echo /mantis/joint_state_broadcaster/joint_states --once
```

### 2. MoveIt 2 Motion Planning

`moveit.launch.py` generates URDF, SRDF, collision pairs, and analytical kinematics parameters consistently from `hardware.yaml`:

- **Planning groups**: `<prefix>arm` (kinematic chain `<prefix>base_link → <prefix>tool_0`, backed by `mantis_kinematics_plugin`) and `<prefix>gripper`.
- **Named states**: `ready` (`[0, 0, 2.356]`), `stow` (`[0, -1.5, 3.07]`), `closed` (`0.0`), and `open` (`2.0` for `gripper_a`, `1.5` for `legacy_gripper`).
- **Planner and scaling**: OMPL (`RRTConnectkConfigDefault`) with default velocity and acceleration scaling factors of `0.4` in `mantis_moveit_config/config/joint_limits.yaml` (overridable per planning request).

### 3. MoveIt Servo Real-Time Control

`servo.launch.py` maintains an independent 50 Hz reference trajectory combining official MoveIt Servo 2.5 (singularity slowdown, joint limits, and threaded collision-distance scaling) with Ruckig smoothing and braking-path verification before commanding `arm_servo_controller`; when starting near a collision boundary, low-speed motion away from contact or reducing penetration is permitted. Default limits in `mantis_servo/config/reference.yaml`: arm joint velocity `0.35 rad/s`, acceleration `1.2 rad/s²`, jerk `6.0 rad/s³`, TCP linear speed `0.05 m/s`; command timeout `0.60 s`, soft/hard feedback timeouts `0.8 / 1.5 s`; stationary window `0.12 s` and settled position error `0.08 rad`.

#### Method A: Standalone Keyboard Teleoperation Script (Recommended)

After starting `servo.launch.py`, run the standalone script in another sourced terminal (automatically enters Servo on startup, then brakes and returns control to the trajectory controller on exit):

```bash
python3 scripts/servo_keyboard_teleop.py
# Specify a custom instance or legacy_gripper if needed:
python3 scripts/servo_keyboard_teleop.py --instance-id mantis --gripper gripper_a
```

Keybindings: `t`/`j` switch between Cartesian translation and joint jog, `f` toggles `base_link`/`tcp` frame, `W/S/A/D/Q/E` translate along X/Y/Z, `1/2/3` and `r` jog joints and reverse direction, `o`/`c`/`g` step the gripper, `↑`/`↓` cycle Low/Medium/High speed levels, `Space` stops immediately, `Ctrl+C` exits cleanly.

#### Method B: Direct ROS 2 Service and Topic Control

```bash
# 1. Request Servo entry and confirm status reaches HOLDING with ready=true
ros2 service call /mantis/servo_reference/enable std_srvs/srv/SetBool '{data: true}'
ros2 topic echo /mantis/servo_reference/status --once

# 2a. Translational Twist command (m/s; frame_id must be mantis_base_link or mantis_tcp, angular velocity zero)
ros2 topic pub -r 50 /mantis/servo_reference/delta_twist_cmds geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now, frame_id: mantis_base_link}, twist: {linear: {x: 0.01}}}'

# 2b. Or joint velocity command (rad/s; exact joint_1/2/3 order, empty displacements; settle before switching type)
ros2 topic pub -r 50 /mantis/servo_reference/delta_joint_cmds control_msgs/msg/JointJog \
  '{header: {stamp: now, frame_id: mantis_base_link}, joint_names: [mantis_joint_1, mantis_joint_2, mantis_joint_3], velocities: [0.1, 0.0, 0.0]}'

# 3. Brake and exit Servo, handing ownership back to the trajectory controller
ros2 service call /mantis/servo_reference/stop std_srvs/srv/Trigger '{}'
ros2 service call /mantis/servo_reference/enable std_srvs/srv/SetBool '{data: false}'
```

### Core ROS 2 Interface Reference

All interfaces live under `/<instance_id>/` (`/tf` and `/tf_static` remain global):

| Name | Type | Kind | Description |
| --- | --- | --- | --- |
| `hardware_monitor/status` | `diagnostic_msgs/DiagnosticArray` | Topic (out) | Always-on hardware connectivity, device phase, power/firmware state, and fault diagnostics at 5 Hz |
| `hardware_monitor/reboot` | `std_srvs/Trigger` | Service | Trigger controlled controller soft reboot (firmware `T600`), available when idle/stationary or fault-locked |
| `joint_state_broadcaster/joint_states` | `sensor_msgs/JointState` | Topic (out) | Hardware-timestamped positions and velocities for all 4 joints |
| `joint_state_broadcaster/dynamic_joint_states` | `control_msgs/DynamicJointState` | Topic (out) | Full hardware state interfaces (sample counter, device phase/mode, fault code, etc.) |
| `gripper_speed_limit` | `std_msgs/Float64` | Topic (in) | Gripper speed ceiling, clamped to `[0.0, 2.0]` rad/s |
| `arm_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Action | 3-joint arm trajectory execution |
| `gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | Action | Independent gripper position control (available in trajectory and Servo modes) |
| `servo_reference/enable` | `std_srvs/SetBool` | Service | `true` enters Servo; `false` settles and returns control to the trajectory controller |
| `servo_reference/stop` | `std_srvs/Trigger` | Service | Brake while keeping the Servo session, safe to call repeatedly, waiting for `HOLDING` and `settled=true` |
| `servo_reference/delta_twist_cmds` | `geometry_msgs/TwistStamped` | Topic (in) | TCP translational velocity (m/s) in `<prefix>base_link` or `<prefix>tcp`; angular must be zero |
| `servo_reference/delta_joint_cmds` | `control_msgs/JointJog` | Topic (in) | Joint velocities (rad/s) ordered `joint_1`, `joint_2`, `joint_3`; `displacements` must be empty |
| `servo_reference/reference_tcp` | `geometry_msgs/PoseStamped` | Topic (out) | Reference TCP pose expressed in `<prefix>base_link` |
| `servo_reference/reference` | `trajectory_msgs/JointTrajectory` | Topic (out) | 3-joint reference position, velocity, and acceleration |
| `servo_reference/status` | `diagnostic_msgs/DiagnosticArray` | Topic (out) | Servo state, ready/settled flags, following error, velocity scales, and rejected count |

## Verification and Testing

- **Runtime read-only checks** (default namespace `/mantis`):

  ```bash
  ros2 topic echo /mantis/hardware_monitor/status --once
  ros2 control list_controllers -c /mantis/controller_manager
  ros2 topic echo /mantis/joint_state_broadcaster/joint_states --once
  ros2 topic echo /mantis/servo_reference/status --once
  ```

- **Run the automated test suite**:

  ```bash
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  colcon test --event-handlers console_direct+
  colcon test-result --verbose
  ```

  Unit tests run standalone and cover configuration loading, hardware state-machine behavior, multi-profile URDF/SRDF/kinematics validation, and reference-trajectory algorithms. When `mantis-sdk/tests/fake_firmware.py` is detected, the `control_loop`, `moveit_execution`, and `servo_integration` end-to-end tests run automatically against a live `mantis-hardwared` instance.

## Development

### Embedding in a Multi-Robot or Mobile-Base URDF

Include `mantis_macro.xacro` and `mantis.ros2_control.xacro` in a custom Xacro and attach the arm to a parent link via `parent`, `prefix`, and `<origin>`:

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

### Multi-Instance Deployment

Assign a distinct `instance_id` (matching `[a-z][a-z0-9_]{0,31}`) and `socket_path` to each arm. Node and controller namespaces (`/<instance_id>/`) and TF link/joint prefixes (`<instance_id>_`) are derived automatically. `MANTIS_INSTANCE_ID` and `ROS_DOMAIN_ID` can also be supplied through `runtime_file`.

### Writing Custom Servo Clients

- Publish physical SI velocities (`m/s` and `rad/s`) on `delta_twist_cmds` / `delta_joint_cmds`; the reference generator automatically scales commands to respect `reference.yaml` and collision distance.
- Stop publishing once idle (or publish a single zero message on stop) so `reference_node` transitions cleanly from `BRAKING` into `HOLDING`; settle before switching between Cartesian and joint input types.
- Continue controlling the gripper through the independent `gripper_controller/gripper_cmd` action.

## Troubleshooting

- **Build cannot find `mantis` or `mantis::kinematics`**: Verify that `mantis-sdk` was built with `MANTIS_BUILD_KINEMATICS=ON` and exported via `cmake --install build --prefix <PREFIX>`, then pass `-DCMAKE_PREFIX_PATH="<PREFIX>"` or `-Dmantis_DIR="<PREFIX>/lib/cmake/mantis"` to `colcon build`.
- **Control stack waits at startup or `MantisSystem` fails in `on_configure`**: While the hardware is not yet ready, such as when 12 V power is missing or a firmware fault is latched, `hardware_ready_gate` keeps the control stack waiting; inspect live bus voltage and firmware fault details via `ros2 topic echo /mantis/hardware_monitor/status --once`, then after resolving power issues call `ros2 service call /mantis/hardware_monitor/reboot std_srvs/srv/Trigger '{}'` to recover. If `on_configure` fails, confirm the current user has permission to access `socket_path` and both sides load the same `hardware.yaml`; the hardware interface strictly validates `link3`, `camera`, `simulation`, `active_gripper_profile`, `protocol == json-v1`, `mapping == mantis-urdf-v1`, `startup == 2`, `source == serial`, and servo online mask (`31`).
- **`servo_reference` rejects parameters or motion commands**: `reference_node` forbids `use_sim_time=true` and treats all parameters as read-only (restart the node after config edits). If commands are rejected, check that `servo_reference/enable` succeeded, `frame_id` is `<prefix>base_link` or `<prefix>tcp`, angular velocity is zero on `delta_twist_cmds`, and the arm has settled before switching between Twist and Joint inputs.
- **Entire launch exits when one core process stops**: `hardware_monitor`, `ros2_control_node`, `robot_state_publisher`, `move_group`, and `servo_reference` are required processes; check the logs for the first node that exited.

## Related Components

- `mantis-release`: Prebuilt Debian packages (`tnca-mantis`), release notes, installation and user guides, and the Developer Guide
- `mantis-web-frontend`: Vue 3 + Vite browser frontend for live video, click-to-grasp, and jog control
- `mantis-web-backend`: Browser access backend (`mantis-web` HTTP/WebSocket gateway and `mantis-video-gateway` WebRTC video gateway)
- `mantis-ros2-app`: Product control gRPC gateway (`mantis_control_gateway`), vision ROS 2 adapter, and application launch configuration
- `mantis-sdk`: Linux device daemon (`mantis-hardwared`), C++ device client, CLI tools, and analytical kinematics library
- `mantis-vision`: Camera acquisition daemon (`mantis-visiond`), depth localization, perception, and H.264 video encoding
- `mantis-firmware`: ESP32 low-level control firmware (servo bus driver, startup self-tests, safety protections, and serial/HTTP JSON protocols)

## License

Copyright (C) 2026 TNCA

This project is licensed under the GNU Affero General Public License version 3 or, at your option, any later version (`AGPL-3.0-or-later`). See [LICENSE](LICENSE) for the full license text.

Some base link models, mass/inertia data, and geometric parameters in `src/mantis_description`, including `meshes/mantis_m2/` and `meshes/gripper/legacy_gripper.stl`, are modified and derived from Waveshare RoArm-M2 (Copyright (C) 2025 Waveshare, GPL-3.0-or-later). Modifications include reworked visual and collision meshes, parameterized Link3 length and tube insertion depth, and added Gripper-A and wrist-mounted camera assemblies.
