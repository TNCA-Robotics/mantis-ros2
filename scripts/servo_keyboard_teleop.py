#!/usr/bin/env python3
"""Mantis MoveIt Servo 独立键盘遥操作脚本。

运行前请先启动 ``mantis_servo/servo.launch.py``。脚本默认自动调用
``/<instance_id>/servo_reference/enable`` 进入 Servo 会话，按 50 Hz
发布 SI 物理单位的笛卡尔平移速度（m/s）或关节速度（rad/s），并通过
``/<instance_id>/gripper_controller/gripper_cmd`` Action 独立控制夹爪；
退出时自动制动并交回轨迹控制器。

Standalone keyboard teleoperation script for Mantis MoveIt Servo.

Launch ``mantis_servo/servo.launch.py`` before running this script. By default
it enters the Servo session via ``/<instance_id>/servo_reference/enable``,
publishes SI-unit translational Twist (m/s) or JointJog (rad/s) commands at
50 Hz, controls the gripper independently through the
``/<instance_id>/gripper_controller/gripper_cmd`` action, and cleanly brakes
and hands ownership back to the trajectory controller on exit.
"""

from __future__ import annotations

import argparse
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from control_msgs.action import GripperCommand
from control_msgs.msg import JointJog
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger


# 速度档位采用 SI 物理单位，与 src/mantis_servo/config/reference.yaml 上限对齐：
# linear_speed <= 0.05 m/s, joint_velocity <= 0.35 rad/s。
SPEED_LEVELS = [
    {"label": "Low", "linear": 0.015, "joint": 0.10},
    {"label": "Medium", "linear": 0.030, "joint": 0.20},
    {"label": "High", "linear": 0.050, "joint": 0.35},
]
DEFAULT_SPEED_LEVEL = 1
PUBLISH_RATE_HZ = 50.0
LINEAR_SLEW_PER_SEC = 0.15   # m/s^2
JOINT_SLEW_PER_SEC = 0.80    # rad/s^2
HOLD_TIMEOUT_SEC = 0.20      # 松键后自动减速停稳的保持窗口（秒）
GRIPPER_LIMITS = {
    "gripper_a": 2.15,
    "legacy_gripper": 1.50,
}
_ARROW_MAP = {"A": "UP", "B": "DOWN", "C": "RIGHT", "D": "LEFT"}


class KeyboardReader:
    """以 cbreak 模式非阻塞读取终端按键，并在退出时恢复终端属性。

    Reads terminal keypresses non-blockingly in cbreak mode and restores
    terminal attributes on exit.
    """

    def __init__(self) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("Keyboard teleoperation requires an interactive terminal.")
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)

    def __enter__(self) -> KeyboardReader:
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *_args) -> None:
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)

    @staticmethod
    def _read_available(timeout: float) -> str:
        buffer = []
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or not select.select([sys.stdin], [], [], remaining)[0]:
                break
            buffer.append(sys.stdin.read(1))
        return "".join(buffer)

    @classmethod
    def read_key(cls) -> str | None:
        """读取单个按键或方向键转义序列；无输入时立即返回 None。

        Read a single key or arrow-key escape sequence, returning None if idle.
        """
        if not select.select([sys.stdin], [], [], 0.0)[0]:
            return None
        character = sys.stdin.read(1)
        if character == "\x03":
            return "CTRL_C"
        if character != "\x1b":
            return character

        tail = cls._read_available(0.005)
        if not tail:
            return None
        for ch in reversed(tail):
            if ch in _ARROW_MAP:
                return _ARROW_MAP[ch]
        return None


class MantisKeyboardTeleop(Node):
    """管理 Mantis Servo 会话、速度斜坡、模式切换与夹爪 Action 控制。

    Manages the Mantis Servo session, velocity slewing, Twist/Joint mode
    switching, and independent gripper action control.
    """

    def __init__(self, instance_id: str, gripper_max: float, gripper_step: float) -> None:
        super().__init__("mantis_servo_keyboard_teleop")
        self.instance_id = instance_id.strip("/")
        self.namespace_prefix = f"/{self.instance_id}"
        self.prefix = f"{self.instance_id}_"
        self.base_frame = f"{self.prefix}base_link"
        self.tcp_frame = f"{self.prefix}tcp"
        self.joint_names = [f"{self.prefix}joint_1", f"{self.prefix}joint_2", f"{self.prefix}joint_3"]
        self.gripper_joint_name = f"{self.prefix}gripper_joint"
        self.gripper_max = gripper_max
        self.gripper_step = gripper_step

        self.twist_pub = self.create_publisher(
            TwistStamped, f"{self.namespace_prefix}/servo_reference/delta_twist_cmds", 10
        )
        self.joint_pub = self.create_publisher(
            JointJog, f"{self.namespace_prefix}/servo_reference/delta_joint_cmds", 10
        )
        self.enable_client = self.create_client(
            SetBool, f"{self.namespace_prefix}/servo_reference/enable"
        )
        self.stop_client = self.create_client(
            Trigger, f"{self.namespace_prefix}/servo_reference/stop"
        )
        self.gripper_client = ActionClient(
            self, GripperCommand, f"{self.namespace_prefix}/gripper_controller/gripper_cmd"
        )

        self.status_sub = self.create_subscription(
            DiagnosticArray, f"{self.namespace_prefix}/servo_reference/status", self._on_status, 10
        )
        self.joint_state_sub = self.create_subscription(
            JointState, f"{self.namespace_prefix}/joint_state_broadcaster/joint_states", self._on_joint_state, 10
        )

        self.mode = "twist"
        self.command_frame = self.base_frame
        self.joint_direction = 1.0
        self.speed_level = DEFAULT_SPEED_LEVEL

        self.target_linear = [0.0, 0.0, 0.0]
        self.output_linear = [0.0, 0.0, 0.0]
        self.target_joints = [0.0, 0.0, 0.0]
        self.output_joints = [0.0, 0.0, 0.0]
        self.last_motion_time = 0.0
        self.was_moving = False

        self.servo_state = "UNKNOWN"
        self.servo_ready = False
        self.servo_settled = False
        self.servo_reason = ""
        self.last_reported_fault = ""

        self.gripper_target: float | None = None
        self.gripper_measured: float | None = None
        self._pending_futures: list = []

    @property
    def speed(self) -> dict[str, float | str]:
        return SPEED_LEVELS[self.speed_level]

    def _on_status(self, msg: DiagnosticArray) -> None:
        if not msg.status:
            return
        status = msg.status[0]
        values = {item.key: item.value for item in status.values}
        prev_state = self.servo_state
        self.servo_state = values.get("state", "UNKNOWN")
        self.servo_ready = values.get("ready") == "true"
        self.servo_settled = values.get("settled") == "true"
        self.servo_reason = status.message
        if self.servo_state == "FAULT" and self.servo_reason != self.last_reported_fault:
            self.last_reported_fault = self.servo_reason
            self.print_message(f"[FAULT] {self.servo_reason}")
            self.print_status()
        elif prev_state != self.servo_state and self.servo_state != "FAULT":
            self.last_reported_fault = ""

    def _on_joint_state(self, msg: JointState) -> None:
        if self.gripper_joint_name in msg.name:
            index = msg.name.index(self.gripper_joint_name)
            if index < len(msg.position):
                self.gripper_measured = float(msg.position[index])
                if self.gripper_target is None:
                    self.gripper_target = max(0.0, min(self.gripper_max, self.gripper_measured))

    def wait_for_service_response(self, future, timeout_sec: float):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result() if future.done() else None

    def enable_servo(self, enable: bool, timeout_sec: float) -> bool:
        """调用 servo_reference/enable 进入或退出 Servo，并等待目标状态就绪。

        Call servo_reference/enable to enter or exit Servo and wait for the
        expected session state.
        """
        if not self.enable_client.wait_for_service(timeout_sec=min(timeout_sec, 5.0)):
            self.print_message(
                f"Service {self.namespace_prefix}/servo_reference/enable unavailable. "
                "Is mantis_servo/servo.launch.py running?"
            )
            return False

        req = SetBool.Request()
        req.data = enable
        res = self.wait_for_service_response(self.enable_client.call_async(req), 5.0)
        if res is None:
            self.print_message("Timed out waiting for servo_reference/enable response.")
            return False
        if not res.success:
            self.print_message(f"servo_reference/enable({enable}) rejected: {res.message}")
            return False

        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if enable and self.servo_ready and self.servo_state in ("HOLDING", "RUNNING"):
                return True
            if not enable and self.servo_state == "INACTIVE":
                return True
            if enable and self.servo_state == "FAULT":
                self.print_message(f"Servo entered FAULT while starting: {self.servo_reason}")
                return False

        self.print_message(
            f"Timed out waiting for Servo {'ready' if enable else 'INACTIVE'} "
            f"(current state: {self.servo_state})."
        )
        return False

    def request_stop_async(self) -> None:
        """异步请求 servo_reference/stop 制动，不阻塞主循环。"""
        if self.stop_client.service_is_ready():
            self._pending_futures.append(self.stop_client.call_async(Trigger.Request()))

    def send_gripper_step(self, delta: float) -> None:
        """以当前位置为基准步进夹爪目标并异步发送 GripperCommand Action。"""
        if not self.gripper_client.server_is_ready():
            self.print_message(
                f"Gripper action {self.namespace_prefix}/gripper_controller/gripper_cmd not ready."
            )
            self.print_status()
            return
        base = self.gripper_target
        if base is None:
            base = self.gripper_measured if self.gripper_measured is not None else 0.0
        target = max(0.0, min(self.gripper_max, base + delta))
        self.gripper_target = target

        goal = GripperCommand.Goal()
        goal.command.position = target
        goal.command.max_effort = 0.0
        self._pending_futures.append(self.gripper_client.send_goal_async(goal))
        self.print_status()

    def clear_command(self, immediate: bool = False) -> None:
        self.target_linear = [0.0, 0.0, 0.0]
        self.target_joints = [0.0, 0.0, 0.0]
        if immediate:
            self.output_linear = [0.0, 0.0, 0.0]
            self.output_joints = [0.0, 0.0, 0.0]

    @staticmethod
    def _slew(current: float, target: float, maximum_step: float) -> float:
        return current + max(-maximum_step, min(maximum_step, target - current))

    def update_output(self, period: float) -> None:
        linear_step = LINEAR_SLEW_PER_SEC * period
        joint_step = JOINT_SLEW_PER_SEC * period
        self.output_linear = [
            self._slew(c, t, linear_step) for c, t in zip(self.output_linear, self.target_linear)
        ]
        self.output_joints = [
            self._slew(c, t, joint_step) for c, t in zip(self.output_joints, self.target_joints)
        ]

    def _publish_twist(self, linear: list[float]) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.command_frame
        msg.twist.linear.x = linear[0]
        msg.twist.linear.y = linear[1]
        msg.twist.linear.z = linear[2]
        # Mantis 为三自由度本体，角速度必须恒为零。
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = 0.0
        self.twist_pub.publish(msg)

    def _publish_joint(self, velocities: list[float]) -> None:
        msg = JointJog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.joint_names = list(self.joint_names)
        msg.velocities = list(velocities)
        self.joint_pub.publish(msg)

    def publish_if_needed(self) -> None:
        """仅在有非零输出或刚归零的瞬间发布命令，避免空闲时反复触发制动。

        Publish commands only while moving or on the transition back to zero,
        so the reference node settles cleanly into HOLDING when idle.
        """
        if self.mode == "twist":
            active = any(abs(v) > 1e-9 for v in self.output_linear)
            if active:
                self._publish_twist(self.output_linear)
                self.was_moving = True
            elif self.was_moving:
                self._publish_twist([0.0, 0.0, 0.0])
                self.was_moving = False
        else:
            active = any(abs(v) > 1e-9 for v in self.output_joints)
            if active:
                self._publish_joint(self.output_joints)
                self.was_moving = True
            elif self.was_moving:
                self._publish_joint([0.0, 0.0, 0.0])
                self.was_moving = False

    def publish_zero_current_mode(self) -> None:
        if self.mode == "twist":
            self._publish_twist([0.0, 0.0, 0.0])
        else:
            self._publish_joint([0.0, 0.0, 0.0])
        self.was_moving = False

    def apply_hold_timeout(self) -> None:
        if self.last_motion_time and time.monotonic() - self.last_motion_time > HOLD_TIMEOUT_SEC:
            self.clear_command()
            self.last_motion_time = 0.0

    def prune_futures(self) -> None:
        self._pending_futures = [f for f in self._pending_futures if not f.done()]

    def print_status(self) -> None:
        if self.mode == "twist":
            mode_str = f"Twist ({self.command_frame})"
        else:
            direction = "+" if self.joint_direction > 0.0 else "-"
            mode_str = f"Joint ({direction})"
        gripper_val = (
            f"{self.gripper_target:.2f}"
            if self.gripper_target is not None
            else (f"{self.gripper_measured:.2f}" if self.gripper_measured is not None else "--")
        )
        sys.stdout.write(
            f"\r\033[K[{mode_str}] Speed: {self.speed['label']} "
            f"| Servo: {self.servo_state} | Gripper: {gripper_val}/{self.gripper_max:.2f} rad"
        )
        sys.stdout.flush()

    def print_message(self, message: str) -> None:
        sys.stdout.write(f"\r\033[K{message}\n")
        sys.stdout.flush()

    def process_key(self, key: str | None) -> bool:
        if key is None:
            return True
        if key == "CTRL_C":
            return False
        if key == " ":
            self.clear_command(immediate=True)
            self.last_motion_time = 0.0
            self.publish_zero_current_mode()
            self.request_stop_async()
            self.print_message("Motion stopped.")
            self.print_status()
            return True
        if key == "UP":
            self.speed_level = min(self.speed_level + 1, len(SPEED_LEVELS) - 1)
            self.print_status()
            return True
        if key == "DOWN":
            self.speed_level = max(self.speed_level - 1, 0)
            self.print_status()
            return True

        lower = key.lower()
        if lower == "t":
            if self.mode != "twist":
                self.clear_command(immediate=True)
                self.last_motion_time = 0.0
                if self.was_moving:
                    self.publish_zero_current_mode()
                self.mode = "twist"
            self.print_status()
            return True
        if lower == "j":
            if self.mode != "joint":
                self.clear_command(immediate=True)
                self.last_motion_time = 0.0
                if self.was_moving:
                    self.publish_zero_current_mode()
                self.mode = "joint"
            self.print_status()
            return True
        if lower == "f":
            self.clear_command()
            self.command_frame = self.tcp_frame if self.command_frame == self.base_frame else self.base_frame
            self.print_status()
            return True
        if lower == "r":
            self.joint_direction *= -1.0
            self.clear_command()
            self.print_status()
            return True
        if lower == "o":
            self.send_gripper_step(+self.gripper_step)
            return True
        if lower == "c":
            self.send_gripper_step(-self.gripper_step)
            return True
        if lower == "g":
            self.send_gripper_step(self.gripper_step * self.joint_direction)
            return True

        if self.mode == "twist":
            self._process_twist_key(lower)
        else:
            self._process_joint_key(key)
        return True

    def _process_twist_key(self, key: str) -> None:
        axis_map = {
            "w": (0, 1.0),
            "s": (0, -1.0),
            "a": (1, 1.0),
            "d": (1, -1.0),
            "q": (2, 1.0),
            "e": (2, -1.0),
        }
        command = axis_map.get(key)
        if command is None:
            return
        axis, direction = command
        self.clear_command()
        self.target_linear[axis] = float(self.speed["linear"]) * direction
        self.last_motion_time = time.monotonic()

    def _process_joint_key(self, key: str) -> None:
        if key not in ("1", "2", "3"):
            return
        self.clear_command()
        self.target_joints[int(key) - 1] = float(self.speed["joint"]) * self.joint_direction
        self.last_motion_time = time.monotonic()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Mantis MoveIt Servo 独立键盘遥操作工具 / Standalone keyboard teleop for Mantis Servo."
    )
    parser.add_argument(
        "--instance-id",
        default=os.environ.get("MANTIS_INSTANCE_ID") or "mantis",
        help="Mantis 实例命名空间与前缀（默认读取 MANTIS_INSTANCE_ID 或 mantis）。",
    )
    parser.add_argument(
        "--gripper",
        choices=sorted(GRIPPER_LIMITS.keys()),
        default="gripper_a",
        help="夹爪型号，用于限制目标行程（gripper_a: 0~2.15 rad，legacy_gripper: 0~1.50 rad）。",
    )
    parser.add_argument(
        "--gripper-step",
        type=float,
        default=0.10,
        help="单次按键夹爪步进量（rad，默认 0.10）。",
    )
    parser.add_argument(
        "--no-auto-enable",
        action="store_true",
        help="跳过启动/退出时自动调用 servo_reference/enable（改由外部手动切换）。",
    )
    parser.add_argument(
        "--enable-timeout",
        type=float,
        default=15.0,
        help="等待 Servo 就绪或退出的超时时间（秒，默认 15.0）。",
    )
    return parser.parse_args()


def print_instructions(instance_id: str, gripper_max: float) -> None:
    print(
        f"Mantis MoveIt Servo 键盘遥操作（实例: /{instance_id}）\n"
        "  模式切换: t = 笛卡尔平移 (Twist), j = 关节点动 (Joint), f = 切换 base_link / tcp 坐标系\n"
        "  笛卡尔:   W/S = +/-X, A/D = +/-Y, Q/E = +/-Z（仅平移，角速度恒为 0）\n"
        "  关节:     1/2/3 = joint_1/2/3, r = 反转方向 (+ / -)\n"
        f"  夹爪:     o = 张开步进, c = 闭合步进, g = 按当前 +/- 方向步进（范围 0.00 ~ {gripper_max:.2f} rad）\n"
        "  通用:     ↑/↓ = 切换速度档位 (Low/Medium/High), Space = 立即制动, Ctrl+C = 退出并交回轨迹控制\n"
    )


def main() -> int:
    args = parse_args()
    if args.gripper_step <= 0.0:
        print("Error: --gripper-step must be positive.", file=sys.stderr)
        return 2

    stop_requested = False

    def request_stop(*_args) -> None:
        nonlocal stop_requested
        stop_requested = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    gripper_max = GRIPPER_LIMITS[args.gripper]
    node = MantisKeyboardTeleop(args.instance_id, gripper_max, args.gripper_step)
    enabled_by_script = False
    period = 1.0 / PUBLISH_RATE_HZ
    last_status_refresh = 0.0
    exit_code = 0

    try:
        # 先短暂 spin 以便接收初始状态与夹爪位置。
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.05)

        if not args.no_auto_enable:
            print(f"正在启用 /{node.instance_id}/servo_reference ...")
            if not node.enable_servo(True, args.enable_timeout):
                return 1
            enabled_by_script = True

        print_instructions(node.instance_id, gripper_max)
        node.print_status()

        with KeyboardReader():
            while rclpy.ok() and not stop_requested:
                cycle_start = time.monotonic()

                # 读取本周期内已到达的所有按键，避免长按堆积延迟。
                while True:
                    key = KeyboardReader.read_key()
                    if key is None:
                        break
                    if not node.process_key(key):
                        stop_requested = True
                        break
                if stop_requested:
                    break

                node.apply_hold_timeout()
                node.update_output(period)
                node.publish_if_needed()
                node.prune_futures()
                rclpy.spin_once(node, timeout_sec=0.0)

                now = time.monotonic()
                if now - last_status_refresh >= 0.25:
                    node.print_status()
                    last_status_refresh = now

                remaining = period - (time.monotonic() - cycle_start)
                if remaining > 0.0:
                    time.sleep(remaining)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        exit_code = 1
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.clear_command(immediate=True)
        if node.was_moving:
            node.publish_zero_current_mode()
        if enabled_by_script and rclpy.ok():
            node.print_message("\n正在制动并退出 Servo 会话...")
            node.enable_servo(False, min(args.enable_timeout, 10.0))
        sys.stdout.write("\nTeleoperation stopped.\n")
        node.destroy_node()
        rclpy.shutdown()

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
