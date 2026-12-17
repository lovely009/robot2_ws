"""Standalone always-on ROS 2 neck_controller node."""

from __future__ import annotations

import json
from pathlib import Path
import re
import signal
import sys
import threading
import time
from typing import Any

from ament_index_python.packages import get_package_share_directory
from firmware_msgs.msg import NeckServoCommand, NeckServoState
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from robot_transmission.neck_config import find_neck_config, load_neck_config
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from trajectory_msgs.msg import JointTrajectory

from .core import NeckControllerCore


def _stamp_to_ns(stamp: Any) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _parse_trajectory_id(frame_id: str) -> int:
    text = (frame_id or '').strip()
    if '/' in text:
        tail = text.rsplit('/', 1)[-1]
        if tail.isdigit():
            return int(tail)
    return 0


class NeckControllerNode(Node):
    """Independent 3-DoF RBF neck controller (UART9 8-servo subsystem)."""

    def __init__(self, **kwargs: Any) -> None:
        super().__init__('neck_controller', **kwargs)
        self._lock = threading.RLock()

        default_model_dir = ''
        try:
            default_model_dir = get_package_share_directory('robot_description')
        except Exception:
            pass
        model_dir = str(self.declare_parameter('model_dir', default_model_dir).value or '')
        model_name = str(self.declare_parameter('model', 'robot2').value or 'robot2')
        rate_hz = float(self.declare_parameter('rate_hz', 100.0).value or 100.0)
        rate_hz = max(10.0, min(200.0, rate_hz))
        seq_state_file = str(
            self.declare_parameter('seq_state_file', '/tmp/robot2_neck_cmd_seq.json').value or ''
        ).strip()

        neck_cfg = None
        neck_path = find_neck_config(model_dir, model_name)
        if neck_path is not None:
            try:
                neck_cfg = load_neck_config(neck_path)
                self.get_logger().info(f'已加载独立颈部配置: {neck_path}')
            except Exception as exc:
                self.get_logger().error(f'加载颈部配置失败 ({neck_path}): {exc}')
        else:
            self.get_logger().info(f'模型 {model_name} 无独立 neck.yaml，颈部控制器进入待机模式')

        self._core = NeckControllerCore(
            neck_cfg,
            model_name=model_name,
            seq_store_path=Path(seq_state_file) if seq_state_file else None,
        )
        self._last_status_json = ''
        self._last_status_pub_mono = 0.0

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._cmd_pub = self.create_publisher(NeckServoCommand, '/neck/command', qos_profile_sensor_data)
        self._js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self._status_pub = self.create_publisher(String, '/neck/status', latched)

        self.create_subscription(NeckServoState, '/neck/state', self._on_neck_state, qos_profile_sensor_data)
        self.create_subscription(JointState, '/neck/joint_target', self._on_joint_target, 1)
        self.create_subscription(JointTrajectory, '/neck/trajectory', self._on_trajectory, 10)
        self.create_subscription(Empty, '/neck/stop', self._on_neck_stop, 10)
        self.create_subscription(Empty, '/neck/center_raw', self._on_center_raw, 10)
        self.create_subscription(Empty, '/control/stop', self._on_global_stop, 10)

        self.create_timer(1.0 / rate_hz, self._on_step)
        self._publish_status(force=True)

    def _on_neck_state(self, msg: NeckServoState) -> None:
        now_mono = time.monotonic()
        now_ns = self.get_clock().now().nanoseconds
        with self._lock:
            joints = self._core.on_neck_state(
                stamp_ns=_stamp_to_ns(msg.header.stamp),
                now_ns=now_ns,
                now_mono=now_mono,
                session_id=int(msg.session_id),
                sequence=int(msg.sequence),
                startup_state=int(msg.startup_state),
                fault_latched=bool(msg.fault_latched),
                fault_axis=int(msg.fault_axis),
                fault_code=int(msg.fault_code),
                online_mask=int(msg.online_mask),
                enabled_mask=int(msg.enabled_mask),
                position_valid_mask=int(msg.position_valid_mask),
                current_valid_mask=int(msg.current_valid_mask),
                position_raw=list(msg.position_raw),
                position_age_ms=list(msg.position_age_ms),
                current_raw=list(msg.current_raw),
            )
            self._publish_status(now_mono=now_mono)
        if joints:
            js = JointState()
            js.header.stamp = msg.header.stamp
            if js.header.stamp.sec == 0 and js.header.stamp.nanosec == 0:
                js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(joints.keys())
            js.position = [joints[j][0] for j in js.name]
            js.velocity = [joints[j][1] for j in js.name]
            js.effort = [joints[j][2] for j in js.name]
            self._js_pub.publish(js)

    def _on_joint_target(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position) or not msg.name:
            return
        targets = {str(n): float(p) for n, p in zip(msg.name, msg.position)}
        now_mono = time.monotonic()
        input_stamp_ns = _stamp_to_ns(msg.header.stamp)
        expected_stop_epoch: int | None = None
        expected_boot_id: str | None = None
        raw_fid = (msg.header.frame_id or '').strip()
        if raw_fid.startswith('neck_epoch:'):
            match = re.fullmatch(r'neck_epoch:([0-9]{1,12}):([0-9a-f]{1,32})', raw_fid)
            if match is None:
                self.get_logger().warning(f'拒绝非法或缺少启动标识的颈部代次: {raw_fid}')
                return
            try:
                expected_stop_epoch = int(match.group(1))
            except ValueError:
                self.get_logger().warning(f'拒绝非法颈部代次数值: {raw_fid}')
                return
            expected_boot_id = match.group(2)
        with self._lock:
            ok, err = self._core.set_joint_target(
                targets,
                now_mono,
                input_stamp_ns=input_stamp_ns,
                expected_stop_epoch=expected_stop_epoch,
                expected_boot_id=expected_boot_id,
            )
            if not ok and err:
                self.get_logger().warning(f'拒绝颈部点位目标: {err}')
            self._publish_status(now_mono=now_mono, force=True)

    def _publish_cmd(self, cmd: Any) -> None:
        if cmd is None:
            return
        msg = NeckServoCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.session_id = cmd.session_id
        msg.sequence = cmd.sequence
        msg.axis_mask = cmd.axis_mask
        msg.position_raw = cmd.position_raw
        msg.speed = cmd.speed
        msg.acceleration = cmd.acceleration
        msg.torque_limit = cmd.torque_limit
        self._cmd_pub.publish(msg)

    def _on_trajectory(self, msg: JointTrajectory) -> None:
        now_mono = time.monotonic()
        input_stamp_ns = _stamp_to_ns(msg.header.stamp)
        tid = _parse_trajectory_id(msg.header.frame_id)
        points = [
            (
                float(p.time_from_start.sec) + float(p.time_from_start.nanosec) * 1e-9,
                [float(v) for v in p.positions],
                [float(v) for v in p.velocities],
                [float(v) for v in p.accelerations],
            )
            for p in msg.points
        ]
        hold_cmd = None
        with self._lock:
            ok, err, hold_cmd = self._core.start_trajectory(
                trajectory_id=tid,
                joint_names=[str(j) for j in msg.joint_names],
                points=points,
                now_mono=now_mono,
                input_stamp_ns=input_stamp_ns,
            )
            if not ok and err:
                self.get_logger().warning(f'拒绝颈部轨迹 (tid={tid}): {err}')
            self._publish_status(now_mono=now_mono, force=True)
        self._publish_cmd(hold_cmd)

    def _on_center_raw(self, _msg: Empty) -> None:
        now_mono = time.monotonic()
        with self._lock:
            ok, err = self._core.start_raw_center(now_mono)
            if not ok and err:
                self.get_logger().warning(f'拒绝颈部 8 轴原始回中: {err}')
            self._publish_status(now_mono=now_mono, force=True)

    def _on_neck_stop(self, _msg: Empty) -> None:
        now_mono = time.monotonic()
        now_ns = self.get_clock().now().nanoseconds
        with self._lock:
            hold_cmd = self._core.stop_motion(
                reason='颈部运动已停止（保持当前位置）',
                is_estop=False,
                now_mono=now_mono,
                stop_stamp_ns=now_ns,
            )
            self._publish_status(now_mono=now_mono, force=True)
        self._publish_cmd(hold_cmd)

    def _on_global_stop(self, _msg: Empty) -> None:
        now_mono = time.monotonic()
        now_ns = self.get_clock().now().nanoseconds
        with self._lock:
            self._core.stop_motion(
                reason='已触发全局软急停 /control/stop',
                is_estop=True,
                now_mono=now_mono,
                stop_stamp_ns=now_ns,
            )
            self._publish_status(now_mono=now_mono, force=True)

    def _on_step(self) -> None:
        now_mono = time.monotonic()
        with self._lock:
            cmd = self._core.step(now_mono)
            self._publish_status(now_mono=now_mono)
        self._publish_cmd(cmd)

    def destroy_node(self) -> bool:
        with self._lock:
            self._core.persist_cmd_seq(force=True)
        return super().destroy_node()

    def _publish_status(self, *, now_mono: float | None = None, force: bool = False) -> None:
        now = time.monotonic() if now_mono is None else now_mono
        payload = json.dumps(self._core.status_dict(now), ensure_ascii=False, sort_keys=True)
        if force or payload != self._last_status_json or (now - self._last_status_pub_mono) >= 0.5:
            self._last_status_json = payload
            self._last_status_pub_mono = now
            out = String()
            out.data = payload
            self._status_pub.publish(out)


def main(args: list[str] | None = None) -> int:
    rclpy.init(args=args)
    node = NeckControllerNode()

    def _handle_signal(_signum: int, _frame: Any) -> None:
        rclpy.try_shutdown()

    signal.signal(signal.SIGTERM, _handle_signal)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
