#!/usr/bin/env python3
"""独立虚拟颈部协议桥：在 virtual_mcu + MuJoCo 仿真下模拟 STM32 /neck/* 协议。

数据流：
  MuJoCo (/joint_states 里的 neck_yaw/pitch/roll)
    ──▶ virtual_neck_bridge (NeckModel RBF 逆解为 8 舵机 raw)
    ──▶ /neck/state (50 Hz) ──▶ neck_controller & Web
  neck_controller (/neck/command 8 舵机 raw) & Web (/neck/service)
    ──▶ virtual_neck_bridge (NeckModel RBF 正解为 3 关节角)
    ──▶ /robot_sim/neck_position_commands (JointState) ──▶ mujoco_effort_bridge

安全对齐：收到 /control/stop 时与 STM32 真机一致，立即 8 轴卸力（enabled_mask = 0）。
"""

from __future__ import annotations

import math
from pathlib import Path
import signal
import threading
import time
from typing import Any

from robot_transmission.neck_config import load_neck_config


def _now_stamp_msg():
    from builtin_interfaces.msg import Time as RosTime

    ns = time.time_ns()
    msg = RosTime()
    msg.sec = int(ns // 1_000_000_000)
    msg.nanosec = int(ns % 1_000_000_000)
    return msg


class VirtualNeckCore:
    """无 ROS 依赖的独立虚拟颈部状态机（读 neck.yaml）。"""

    def __init__(self, neck_config_file: Path, *, session_id: int | None = None) -> None:
        self.neck_config = load_neck_config(neck_config_file)
        self.joints: tuple[str, ...] = self.neck_config.joints
        self.session_id = int(session_id) if session_id else ((int(time.time()) & 0x7FFFFFFF) or 1)
        self.started_mono = time.monotonic()
        self.neck_seq = 0
        self.enabled_mask = 0
        self.pos_raw: list[int] = [int(round(self.neck_config.model.raw_center))] * 8
        self.target_raw: list[int] = list(self.pos_raw)
        self.current_raw: list[int] = [0] * 8
        self.joint_feedback: dict[str, float] = {j: 0.0 for j in self.joints}
        self.joint_targets: dict[str, float] = {j: 0.0 for j in self.joints}
        self.has_command = False
        self.last_joint_state_mono: float | None = None
        self.lock = threading.RLock()

    def tick_ms(self, now_mono: float | None = None) -> int:
        now = time.monotonic() if now_mono is None else now_mono
        return int(max(0.0, (now - self.started_mono) * 1000.0)) & 0xFFFFFFFF

    def state_age_ms(self, now_mono: float | None = None) -> int:
        if self.last_joint_state_mono is None:
            return 65535
        now = time.monotonic() if now_mono is None else now_mono
        return min(65535, int(max(0.0, (now - self.last_joint_state_mono) * 1000.0)))

    def has_feedback(self) -> bool:
        return self.last_joint_state_mono is not None

    def update_joint_states(
        self,
        names: list[str],
        positions: list[float],
        now_mono: float | None = None,
    ) -> bool:
        now = time.monotonic() if now_mono is None else now_mono
        incoming: dict[str, float] = {}
        for name, pos in zip(names, positions):
            if name in self.joints and math.isfinite(pos):
                incoming[name] = float(pos)
        if not all(j in incoming for j in self.joints):
            return False
        with self.lock:
            first_sample = self.last_joint_state_mono is None
            for j in self.joints:
                self.joint_feedback[j] = incoming[j]
                if first_sample or self.enabled_mask == 0:
                    self.joint_targets[j] = incoming[j]
            try:
                raw = list(self.neck_config.model.joint_positions_to_raw(incoming))
            except Exception:
                return False
            for idx in range(8):
                self.pos_raw[idx] = int(raw[idx])
                if first_sample or not (self.enabled_mask & (1 << idx)):
                    self.target_raw[idx] = int(raw[idx])
            self.last_joint_state_mono = now
            return True

    def apply_command(
        self,
        *,
        session_id: int,
        axis_mask: int,
        position_raw: list[int],
        sequence: int = 0,
        now_mono: float | None = None,
    ) -> bool:
        del now_mono
        with self.lock:
            if session_id and int(session_id) != self.session_id:
                return False
            seq = int(sequence) & 0xFFFFFFFF
            if seq != 0:
                last_seq = getattr(self, "_last_cmd_seq", 0)
                if last_seq != 0:
                    diff = (seq - last_seq) & 0xFFFFFFFF
                    if not (0 < diff < 0x80000000):
                        return False
                self._last_cmd_seq = seq
            active_mask = int(axis_mask) & self.enabled_mask & 0xFF
            if active_mask == 0:
                return True
            raw_min = int(self.neck_config.model.raw_min)
            raw_max = int(self.neck_config.model.raw_max)
            for k in range(8):
                if active_mask & (1 << k) and k < len(position_raw):
                    self.target_raw[k] = max(raw_min, min(raw_max, int(position_raw[k])))
            effective_raw = [
                self.target_raw[k] if (self.enabled_mask & (1 << k)) else self.pos_raw[k]
                for k in range(8)
            ]
            try:
                solved = self.neck_config.model.raw_to_joint_positions(effective_raw)
            except Exception:
                return False
            for j in self.joints:
                val = solved.get(j)
                if val is not None and math.isfinite(val):
                    self.joint_targets[j] = float(val)
            self.has_command = True
            return True

    def apply_stop(self) -> None:
        """与 STM32 真机一致：/control/stop 立即 8 轴卸力并清除活动目标。"""
        with self.lock:
            self.enabled_mask = 0
            self.has_command = False
            for k in range(8):
                self.target_raw[k] = self.pos_raw[k]
            for j in self.joints:
                self.joint_targets[j] = self.joint_feedback.get(j, 0.0)

    def handle_service(self, *, op: int, servo_id: int, axis_mask: int) -> dict[str, Any]:
        with self.lock:
            mask = int(axis_mask) & 0xFF
            if mask == 0:
                mask = (1 << (int(servo_id) - 1)) if 1 <= int(servo_id) <= 8 else 0xFF
            if op == 1:  # OP_ENABLE
                newly = mask & (~self.enabled_mask & 0xFF)
                self.enabled_mask = (self.enabled_mask | mask) & 0xFF
                for k in range(8):
                    if newly & (1 << k):
                        self.target_raw[k] = self.pos_raw[k]
                if newly:
                    for j in self.joints:
                        self.joint_targets[j] = self.joint_feedback.get(j, 0.0)
            elif op == 2:  # OP_DISABLE
                self.enabled_mask &= (~mask & 0xFF)
                if self.enabled_mask == 0:
                    self.has_command = False
                    for j in self.joints:
                        self.joint_targets[j] = self.joint_feedback.get(j, 0.0)
            elif op in (3, 4, 9, 10):  # SCAN / CLEAR_FAULT / STATUS_SINGLE / PING
                pass
            else:
                return {
                    "status": 7,  # STATUS_NOT_SUPPORTED
                    "startup_state": 1,
                    "enabled_mask": self.enabled_mask,
                }
            idx = max(0, min(7, (int(servo_id) - 1) if 1 <= int(servo_id) <= 8 else 0))
            return {
                "status": 0,  # STATUS_OK
                "startup_state": 1,
                "enabled_mask": self.enabled_mask,
                "position_raw": int(self.pos_raw[idx]),
                "voltage_0p1v": 120,
                "temperature_c": 32,
            }

    def compute_neck_targets(self) -> tuple[bool, dict[str, float]]:
        with self.lock:
            if self.enabled_mask != 0:
                return True, {j: float(self.joint_targets.get(j, 0.0)) for j in self.joints}
            return False, {j: float("nan") for j in self.joints}


class VirtualNeckNode:
    def __init__(self) -> None:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from firmware_msgs.msg import NeckServoCommand, NeckServoState
        from firmware_msgs.srv import NeckServoControl
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Empty

        self._rclpy = rclpy
        self._NeckServoState = NeckServoState
        self._JointState = JointState
        self.node = Node("virtual_neck_bridge")

        neck_config_file = str(self.node.declare_parameter("neck_config_file", "").value).strip()
        joint_states_topic = str(
            self.node.declare_parameter("joint_states_topic", "/robot_sim/plant_joint_states").value
        )
        neck_cmd_topic = str(
            self.node.declare_parameter("neck_position_topic", "/robot_sim/neck_position_commands").value
        )
        control_hz = float(self.node.declare_parameter("control_hz", 100.0).value)
        state_hz = float(self.node.declare_parameter("state_hz", 50.0).value)

        if not neck_config_file:
            raise RuntimeError("virtual_neck_bridge requires neck_config_file parameter")

        self.core = VirtualNeckCore(Path(neck_config_file))

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._state_pub = self.node.create_publisher(NeckServoState, "/neck/state", sensor_qos)
        self._plant_pub = self.node.create_publisher(JointState, neck_cmd_topic, 1)

        self.node.create_subscription(JointState, joint_states_topic, self._on_joint_states, sensor_qos)
        self.node.create_subscription(NeckServoCommand, "/neck/command", self._on_neck_command, sensor_qos)
        self.node.create_subscription(Empty, "/control/stop", self._on_stop, reliable_qos)
        self.node.create_service(NeckServoControl, "/neck/service", self._on_service)

        self.node.create_timer(1.0 / max(control_hz, 10.0), self._on_control_tick)
        self.node.create_timer(1.0 / max(state_hz, 5.0), self._on_state_tick)
        self.node.get_logger().info(
            f"独立虚拟颈部桥就绪：session={self.core.session_id}, 关节={list(self.core.joints)} -> {neck_cmd_topic}"
        )

    def _on_joint_states(self, msg) -> None:
        self.core.update_joint_states(list(msg.name), list(msg.position))

    def _on_neck_command(self, msg) -> None:
        self.core.apply_command(
            session_id=int(msg.session_id),
            axis_mask=int(msg.axis_mask),
            position_raw=list(msg.position_raw),
            sequence=int(msg.sequence),
        )

    def _on_stop(self, _msg) -> None:
        self.core.apply_stop()
        self._publish_state()

    def _on_service(self, request, response):
        res = self.core.handle_service(
            op=int(request.op),
            servo_id=int(request.servo_id),
            axis_mask=int(request.axis_mask),
        )
        response.status = int(res["status"])
        response.startup_state = int(res.get("startup_state", 1))
        response.fault_axis = 0
        response.fault_code = 0
        response.enabled_mask = int(res.get("enabled_mask", 0))
        response.unconfirmed_mask = 0
        response.value = 0
        response.raw_value = 0
        response.position_raw = int(res.get("position_raw", 2048))
        response.speed_raw = 0
        response.load_raw = 0
        response.voltage_0p1v = int(res.get("voltage_0p1v", 120))
        response.temperature_c = int(res.get("temperature_c", 32))
        response.servo_error = 0
        response.reg_length = 0
        if response.status == 0:
            self._publish_state()
        return response

    def _on_control_tick(self) -> None:
        if not self.core.has_feedback():
            return
        enabled, targets = self.core.compute_neck_targets()
        js = self._JointState()
        js.header.stamp = _now_stamp_msg()
        js.header.frame_id = "enabled" if enabled else "disabled"
        js.name = list(targets.keys())
        js.position = [targets[j] for j in js.name]
        self._plant_pub.publish(js)

    def _on_state_tick(self) -> None:
        if not self.core.has_feedback():
            return
        self._publish_state()

    def _publish_state(self) -> None:
        NeckServoState = self._NeckServoState
        now = time.monotonic()
        msg = NeckServoState()
        msg.header.stamp = _now_stamp_msg()
        with self.core.lock:
            self.core.neck_seq = (self.core.neck_seq + 1) & 0xFFFFFFFF or 1
            age_ms = self.core.state_age_ms(now)
            msg.session_id = self.core.session_id
            msg.tick_ms = self.core.tick_ms(now)
            msg.sequence = self.core.neck_seq
            msg.startup_state = NeckServoState.STARTUP_READY
            msg.startup_epoch = 1
            msg.fault_axis = 0
            msg.fault_code = 0
            msg.fault_latched = False
            msg.service_busy = False
            msg.detected_mask = 0xFF
            msg.online_mask = 0xFF
            msg.checked_mask = 0xFF
            msg.enabled_mask = self.core.enabled_mask & 0xFF
            msg.position_valid_mask = 0xFF if age_ms <= 300 else 0x00
            msg.current_valid_mask = 0xFF if age_ms <= 300 else 0x00
            msg.moving_mask = 0
            msg.torque_unknown_mask = 0
            msg.released_mask = (~self.core.enabled_mask) & 0xFF
            msg.clear_no_ack_mask = 0
            msg.position_raw = [int(v) for v in self.core.pos_raw]
            msg.target_raw = [int(v) for v in self.core.target_raw]
            msg.current_raw = [int(v) for v in self.core.current_raw]
            msg.position_age_ms = [age_ms] * 8
            msg.servo_error = [0] * 8
        self._state_pub.publish(msg)

    def spin(self) -> None:
        self._rclpy.spin(self.node)

    def destroy(self) -> None:
        self.node.destroy_node()


def main() -> None:
    import rclpy

    rclpy.init()
    bridge = None

    def _handle_sigterm(_signum, _frame) -> None:
        raise SystemExit(0)

    previous_sigterm = signal.signal(signal.SIGTERM, _handle_sigterm)
    try:
        bridge = VirtualNeckNode()
        bridge.spin()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        signal.signal(signal.SIGTERM, previous_sigterm)
        if bridge is not None:
            bridge.destroy()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
