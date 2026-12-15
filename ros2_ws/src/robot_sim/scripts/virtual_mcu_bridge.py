#!/usr/bin/env python3
"""无硬件全链路仿真：虚拟 MCU 协议桥（同构 STM32 Schema 8 + 颈部 8 舵机协议）。

数据与控制闭环（100% 复用实机 MicroRosSystem / workbench_control / gravity_controller /
self_collision / action_player / Web 工作台）：

  Web / ActionPlayer / Gravity & Self-Collision / workbench_control / MicroRosSystem
    ── /motor/command (37 CAN 电机) & /neck/command (8 颈部舵机) ──▶ virtual_mcu_bridge
    ── /arm_effort_controller/commands (37 力矩 + 3 颈部位置) ──▶ mujoco_effort_bridge (MuJoCo)
    ── /joint_states ──▶ virtual_mcu_bridge
    ── /motor/motion + /motor/state + /neck/state ──▶ MicroRosSystem & bench_manager & Web

提供与真实固件同构的 ROS 2 服务：
  /motor/submit_policy     (firmware_msgs/srv/SubmitPolicy)
  /motor/get_device_info   (firmware_msgs/srv/GetDeviceInfo)
  /motor/execute_config    (firmware_msgs/srv/ExecuteConfig)
  /neck/service            (firmware_msgs/srv/NeckServoControl)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
import signal
import threading
import time
from typing import Any

import yaml

# 与 fdcan_motor_sim.py / firmware 完全一致的 VAXOR 协议标度常量。
VAXOR_GEAR_RATIO = 50.0
VAXOR_TORQUE_PER_AMP = 0.042 * 50.0 * 0.65
VAXOR_KP_FROM_CURRENT_GAIN_SCALE = 0.001115
VAXOR_KD_FROM_CURRENT_GAIN_SCALE = 85.636
SPRING_TORQUE_KEEP = -1.0
LAST_ERROR_MOTOR_NONE = 65535


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def _resolve_relative(base_file: Path, raw_path: str) -> Path:
    path = Path(raw_path)
    if not path.is_absolute():
        path = base_file.parent / path
    return path.resolve()


def _sim_joint_pd_gains(
    protocol: str,
    kp: float,
    kd: float,
    gear_ratio: float,
    joint_nm_per_amp: float,
    tau_limit: float,
) -> tuple[float, float]:
    """将协议线增益换算为离散 100 Hz 仿真稳定的关节侧 (Nm/rad, Nm*s/rad) PD 增益。"""
    if protocol == "vaxor":
        gear = gear_ratio if gear_ratio > 0.0 else VAXOR_GEAR_RATIO
        nm_per_amp = joint_nm_per_amp if joint_nm_per_amp > 0.0 else VAXOR_TORQUE_PER_AMP
        kp_joint = (kp / VAXOR_KP_FROM_CURRENT_GAIN_SCALE) * gear * nm_per_amp
        kd_joint = (kd / VAXOR_KD_FROM_CURRENT_GAIN_SCALE) * gear * nm_per_amp
        limit = tau_limit if tau_limit > 0.0 else 1.8
        return min(kp_joint, max(limit / 0.05, 10.0)), min(kd_joint, 0.8)
    return kp, kd


@dataclass
class VirtualMotorSlot:
    motor_id: int
    actuator_name: str
    mjcf_joint: str
    bus_index: int
    protocol: str  # "cerb" | "vaxor"
    model_name: str
    peak_torque_nm: float
    gear_ratio: float
    joint_nm_per_amp: float
    default_kp: float
    default_kd: float
    default_max_spring_torque_nm: float = 0.0
    pos_min_rad: float = -math.pi
    pos_max_rad: float = math.pi
    vel_limit_rad_s: float = 3.1416
    torque_limit_nm: float = 45.0
    t_max_nm: float = 300.0
    kp_max: float = 2500.0
    kd_max: float = 500.0
    p_max: float = 3.14
    v_max: float = 3.14

    # 运行态
    policy_enabled: bool = False
    kp: float = 0.0
    kd: float = 0.0
    max_spring_torque_nm: float = 0.0
    policy_generation: int = 0
    soft_stopped: bool = False
    hold_pos: float = 0.0
    cmd_pos: float = 0.0
    cmd_vel: float = 0.0
    cmd_tau_ff: float = 0.0
    cmd_at: float | None = None
    pos_fb: float = 0.0
    vel_fb: float = 0.0
    eff_fb: float = 0.0
    applied_torque_nm: float = 0.0
    limit_protect: float = 1.0  # 正向语义 1=开（DeviceParamEntry rec_safety/dev_safety 取反 0=开）
    direction: float = 0.0
    record_dirty: bool = False


class VirtualMcuCore:
    """无 ROS 依赖的虚拟 MCU 核心状态机与 MIT 力矩换算器，便于纯 Python 单测。"""

    def __init__(
        self,
        *,
        sim_driver_file: Path,
        full_driver_file: Path | None = None,
        topology_file: Path | None = None,
        command_joint_names: list[str] | None = None,
        command_timeout_s: float = 0.5,
        session_id: int | None = None,
        standby_hold: bool = False,
    ) -> None:
        from robot_transmission import Axis, Model

        self._axis_type = Axis
        self.sim_driver_file = Path(sim_driver_file).resolve()
        self.sim_model = Model.load(str(self.sim_driver_file))
        self.full_driver_file = (
            Path(full_driver_file).resolve()
            if full_driver_file is not None and Path(full_driver_file).is_file()
            else None
        )
        self.full_model = (
            Model.load(str(self.full_driver_file)) if self.full_driver_file is not None else None
        )
        self.command_timeout_s = max(0.05, float(command_timeout_s))
        self.standby_hold = bool(standby_hold)
        self._standby_released = not self.standby_hold

        # JS Number.isSafeInteger 上限 2^53 - 1；使用 31 位正整数确保跨语言安全。
        self.session_id = int(session_id) if session_id else ((int(time.time()) & 0x7FFFFFFF) or 1)
        self.started_mono = time.monotonic()
        self.info_revision = 1
        self.state_seq = 0
        self.motion_seq = 0
        self.command_seq = 0
        self.stop_generation = 0
        self.policy_generation = 0
        self.request_id = 0
        self.snapshot_accepted = 0
        self.snapshot_rejected = 0
        self.policy_accepted = 0
        self.policy_rejected = 0

        self.motors: dict[int, VirtualMotorSlot] = {}
        self.actuator_to_id: dict[str, int] = {}
        self.sim_joints: list[str] = list(self.sim_model.joint_names)

        self._load_motor_metadata(topology_file)

        if command_joint_names:
            self.command_joint_names = list(command_joint_names)
        else:
            self.command_joint_names = list(self.sim_joints)

        self.mj_pos: dict[str, float] = {}
        self.mj_vel: dict[str, float] = {}
        self.mj_eff: dict[str, float] = {}
        self.last_joint_state_mono: float | None = None
        self.lock = threading.RLock()

    def _load_motor_metadata(self, topology_file: Path | None) -> None:
        sim_doc = yaml.safe_load(self.sim_driver_file.read_text(encoding="utf-8")) or {}
        sim_hw = sim_doc.get("motor_hardware") or {}
        sim_motors_cfg = sim_hw.get("motors") or {}
        specs_path = _resolve_relative(self.sim_driver_file, str(sim_hw["motor_specs_file"]))
        specs_doc = yaml.safe_load(specs_path.read_text(encoding="utf-8")) or {}
        motor_types = specs_doc.get("motor_types") or {}

        full_motors_cfg: dict[str, Any] = {}
        if self.full_driver_file is not None:
            full_doc = yaml.safe_load(self.full_driver_file.read_text(encoding="utf-8")) or {}
            full_motors_cfg = (full_doc.get("motor_hardware") or {}).get("motors") or {}

        topo_profiles: dict[str, Any] = {}
        topo_by_motor: dict[str, Any] = {}
        if topology_file is not None and Path(topology_file).is_file():
            topo_doc = yaml.safe_load(Path(topology_file).read_text(encoding="utf-8")) or {}
            sim_section = topo_doc.get("simulation") or {}
            topo_profiles = sim_section.get("profiles") or {}
            for entry in sim_section.get("motors") or []:
                if isinstance(entry, dict) and entry.get("motor"):
                    topo_by_motor[str(entry["motor"])] = entry

        motor_params_by_id: dict[int, dict[str, Any]] = {}
        params_path = self.sim_driver_file.parent / "motor_params.yaml"
        if params_path.is_file():
            pdoc = yaml.safe_load(params_path.read_text(encoding="utf-8")) or {}
            templates = pdoc.get("templates") or {}
            for entry in pdoc.get("motors") or []:
                if not isinstance(entry, dict) or entry.get("id") is None:
                    continue
                merged: dict[str, Any] = {}
                tpl = templates.get(str(entry.get("template") or ""))
                if isinstance(tpl, dict):
                    merged.update(tpl)
                if isinstance(entry.get("overrides"), dict):
                    merged.update(entry["overrides"])
                motor_params_by_id[int(entry["id"])] = merged

        bus_names: list[str] = []
        for act_name, mid in sorted(self.sim_model.actuator_ids.items(), key=lambda kv: kv[1]):
            mid = int(mid)
            cfg = sim_motors_cfg.get(act_name) or {}
            full_cfg = full_motors_cfg.get(act_name) or {}
            mtype = str(cfg.get("type") or full_cfg.get("type") or "cerb_r48_101")
            spec = motor_types.get(mtype) or {}
            params = dict(spec.get("parameters") or {})
            params.update(cfg.get("parameters") or {})
            protocol = str(spec.get("protocol") or ("vaxor" if "vaxor" in mtype else "cerb"))

            bus_name = str(cfg.get("bus") or "arm")
            if bus_name not in bus_names:
                bus_names.append(bus_name)
            bus_index = min(bus_names.index(bus_name), 3)

            peak_torque = params.get("peak_torque_nm", params.get("rated_torque_nm", 11.0))
            peak_torque = float(peak_torque) if peak_torque else 11.0
            gear_ratio = float(params.get("gear_ratio") or (VAXOR_GEAR_RATIO if protocol == "vaxor" else 101.0))
            efficiency = float(params.get("gear_efficiency") or 1.0)
            kt = float(params.get("torque_constant_nm_per_amp") or 0.042)
            joint_nm_per_amp = kt * gear_ratio * efficiency

            cmd_cfg = full_cfg.get("command") or cfg.get("command") or {}
            default_kp = float(cmd_cfg.get("kp", 30.0 if protocol == "cerb" else 0.008))
            default_kd = float(cmd_cfg.get("kd", 1.0))
            default_spring = float(cmd_cfg.get("max_spring_torque_nm", 0.0) or 0.0)

            mjcf_joint = str(cfg.get("joint") or "")
            if not mjcf_joint:
                for group in self.sim_model.groups:
                    if act_name in group.actuators and group.joints:
                        mjcf_joint = str(group.joints[0])
                        break

            prof_name = str((topo_by_motor.get(act_name) or {}).get("profile") or "")
            prof = topo_profiles.get(prof_name) or {}
            pos_min = math.radians(float(prof.get("hard_lower_deg", -180.0)))
            pos_max = math.radians(float(prof.get("hard_upper_deg", 180.0)))
            vel_lim = float(prof.get("velocity_rad_s", 3.1416))
            eff_lim = float(prof.get("effort_nm", peak_torque))
            mp = motor_params_by_id.get(mid) or {}

            slot = VirtualMotorSlot(
                motor_id=mid,
                actuator_name=act_name,
                mjcf_joint=mjcf_joint,
                bus_index=bus_index,
                protocol=protocol,
                model_name=mtype,
                peak_torque_nm=peak_torque,
                gear_ratio=gear_ratio,
                joint_nm_per_amp=joint_nm_per_amp,
                default_kp=default_kp,
                default_kd=default_kd,
                default_max_spring_torque_nm=default_spring,
                pos_min_rad=pos_min,
                pos_max_rad=pos_max,
                vel_limit_rad_s=vel_lim,
                torque_limit_nm=eff_lim,
                t_max_nm=float(mp.get("t_max", 300.0 if protocol == "cerb" else eff_lim)),
                kp_max=float(mp.get("kp_max", 2500.0)),
                kd_max=float(mp.get("kd_max", 500.0)),
                p_max=float(mp.get("p_max", 3.14)),
                v_max=float(mp.get("v_max", 3.14)),
                kp=default_kp,
                kd=default_kd,
                max_spring_torque_nm=default_spring,
            )
            self.motors[mid] = slot
            self.actuator_to_id[act_name] = mid

    def tick_ms(self, now_mono: float | None = None) -> int:
        now = time.monotonic() if now_mono is None else now_mono
        return int(max(0.0, (now - self.started_mono) * 1000.0)) & 0xFFFFFFFF

    def state_age_ms(self, now_mono: float | None = None) -> int:
        if self.last_joint_state_mono is None:
            return 0xFFFFFFFF
        now = time.monotonic() if now_mono is None else now_mono
        return int(max(0.0, (now - self.last_joint_state_mono) * 1000.0))

    def has_feedback(self) -> bool:
        return self.last_joint_state_mono is not None

    def update_joint_states(
        self,
        names: list[str],
        positions: list[float],
        velocities: list[float],
        efforts: list[float],
        now_mono: float | None = None,
    ) -> bool:
        """摄入 MuJoCo /joint_states 并刷新电机侧反馈与颈部舵机原始刻度。"""
        now = time.monotonic() if now_mono is None else now_mono
        with self.lock:
            for idx, name in enumerate(names):
                p = float(positions[idx]) if idx < len(positions) else math.nan
                v = float(velocities[idx]) if idx < len(velocities) else 0.0
                e = float(efforts[idx]) if idx < len(efforts) else 0.0
                if not (math.isfinite(p) and math.isfinite(v)):
                    continue
                self.mj_pos[name] = p
                self.mj_vel[name] = v
                self.mj_eff[name] = e if math.isfinite(e) else 0.0

            if not all(j in self.mj_pos for j in self.sim_joints):
                return False

            joint_axes = {
                j: self._axis_type(self.mj_pos[j], self.mj_vel.get(j, 0.0), self.mj_eff.get(j, 0.0))
                for j in self.sim_joints
            }
            act_axes = self.sim_model.joint_to_actuator(joint_axes)
            first_sample = self.last_joint_state_mono is None
            for act_name, axis in act_axes.items():
                mid = self.actuator_to_id.get(act_name)
                if mid is None:
                    continue
                slot = self.motors[mid]
                slot.pos_fb = float(axis.position)
                slot.vel_fb = float(axis.velocity)
                slot.eff_fb = float(axis.effort)
                if first_sample:
                    slot.hold_pos = slot.pos_fb

            self.last_joint_state_mono = now
            return True

    def apply_policy(
        self,
        *,
        session_id: int,
        targets: list[dict[str, Any]],
    ) -> dict[str, Any]:
        """处理 /motor/submit_policy，保持与固件 param_bridge 相同的票据语义。"""
        with self.lock:
            if not targets:
                self.policy_rejected += 1
                return {
                    "accepted": False,
                    "session_id": self.session_id,
                    "intent_id": "",
                    "policy_generation": 0,
                    "request_id": 0,
                    "reason": "empty policy targets",
                }
            any_enable = any(bool(t.get("enabled")) for t in targets)
            if any_enable and int(session_id) != self.session_id:
                self.policy_rejected += 1
                return {
                    "accepted": False,
                    "session_id": self.session_id,
                    "intent_id": "",
                    "policy_generation": 0,
                    "request_id": 0,
                    "reason": f"session mismatch (got {session_id}, expected {self.session_id})",
                }
            seen: set[int] = set()
            for t in targets:
                mid = int(t.get("motor_id", 0))
                kp = float(t.get("kp", 0.0))
                kd = float(t.get("kd", 0.0))
                spring = float(t.get("max_spring_torque_nm", 0.0))
                if mid not in self.motors or mid in seen:
                    self.policy_rejected += 1
                    return {
                        "accepted": False,
                        "session_id": self.session_id,
                        "intent_id": "",
                        "policy_generation": 0,
                        "request_id": 0,
                        "reason": f"unknown or duplicate motor_id {mid}",
                    }
                if (
                    not math.isfinite(kp) or kp < 0.0
                    or not math.isfinite(kd) or kd < 0.0
                    or not math.isfinite(spring)
                    or (spring < 0.0 and spring != SPRING_TORQUE_KEEP)
                ):
                    self.policy_rejected += 1
                    return {
                        "accepted": False,
                        "session_id": self.session_id,
                        "intent_id": "",
                        "policy_generation": 0,
                        "request_id": 0,
                        "reason": f"invalid policy target for motor {mid}",
                    }
                seen.add(mid)

            if any_enable:
                self._standby_released = True
                self.policy_generation = (self.policy_generation + 1) & 0xFFFFFFFF or 1
                self.request_id = (self.request_id + 1) & 0xFFFFFFFF or 1
                gen = self.policy_generation
                req_id = self.request_id
                intent_id = f"vsim-{req_id}"
            else:
                gen = 0
                req_id = 0
                intent_id = "vsim-disable"

            for t in targets:
                mid = int(t["motor_id"])
                slot = self.motors[mid]
                was_enabled = slot.policy_enabled
                enabled = bool(t["enabled"])
                slot.policy_enabled = enabled
                slot.kp = float(t["kp"])
                slot.kd = float(t["kd"])
                spring = float(t.get("max_spring_torque_nm", 0.0))
                if spring >= 0.0:
                    slot.max_spring_torque_nm = spring
                if enabled:
                    slot.policy_generation = gen
                    slot.soft_stopped = False
                    if not was_enabled:
                        slot.hold_pos = slot.pos_fb
                        slot.cmd_at = None
                else:
                    slot.soft_stopped = False
                    slot.cmd_at = None
                    slot.applied_torque_nm = 0.0

            self.policy_accepted += 1
            return {
                "accepted": True,
                "session_id": self.session_id,
                "intent_id": intent_id,
                "policy_generation": gen,
                "request_id": req_id,
                "reason": "",
            }

    def apply_motor_command(
        self,
        *,
        session_id: int,
        sequence: int,
        targets: list[dict[str, Any]],
        now_mono: float | None = None,
    ) -> bool:
        """摄入 /motor/command 完整快照；未出现的已使能电机按契约进入软停阻尼。"""
        now = time.monotonic() if now_mono is None else now_mono
        with self.lock:
            if targets and int(session_id) != self.session_id:
                self.snapshot_rejected += 1
                return False
            parsed: dict[int, tuple[float, float, float]] = {}
            for t in targets:
                mid = int(t.get("motor_id", 0))
                pos = float(t.get("position", math.nan))
                vel = float(t.get("velocity", math.nan))
                eff = float(t.get("effort", math.nan))
                if not (math.isfinite(pos) and math.isfinite(vel) and math.isfinite(eff)):
                    self.snapshot_rejected += 1
                    return False
                if mid in self.motors:
                    parsed[mid] = (pos, vel, eff)

            self.command_seq = int(sequence) & 0xFFFFFFFF
            self.snapshot_accepted += 1
            for mid, slot in self.motors.items():
                if not slot.policy_enabled:
                    continue
                if mid in parsed:
                    pos, vel, eff = parsed[mid]
                    slot.cmd_pos = pos
                    slot.cmd_vel = vel
                    slot.cmd_tau_ff = eff
                    slot.cmd_at = now
                    slot.soft_stopped = False
                else:
                    # 完整快照语义：缺席电机 = 软停（仅阻尼、不施加弹簧与前馈）。
                    slot.soft_stopped = True
                    slot.cmd_at = None
            return True

    def apply_stop(self) -> None:
        """响应 /control/stop：触发软停阻尼并递增 stop_generation。"""
        with self.lock:
            self.stop_generation = (self.stop_generation + 1) & 0xFFFFFFFF
            for slot in self.motors.values():
                slot.cmd_at = None
                slot.soft_stopped = True

    def execute_config(self, *, kind: int, command: int, targets: list[dict[str, Any]]) -> dict[str, Any]:
        """处理 /motor/execute_config：内存更新参数并返回成功终态。"""
        with self.lock:
            completed = 0
            failed = 0
            if kind == 0:  # CONFIG_KIND_PARAM_SET
                for t in targets:
                    mid = int(t.get("motor_id", 0))
                    field_id = int(t.get("field", -1))
                    val = float(t.get("value", math.nan))
                    slot = self.motors.get(mid)
                    if slot is None or not math.isfinite(val):
                        failed += 1
                        continue
                    if field_id == 0:
                        slot.pos_min_rad = val
                    elif field_id == 1:
                        slot.pos_max_rad = val
                    elif field_id == 2:
                        slot.vel_limit_rad_s = val
                    elif field_id == 3:
                        slot.torque_limit_nm = val
                    elif field_id == 4:
                        slot.limit_protect = 1.0 if val >= 0.5 else 0.0
                    elif field_id == 5:
                        slot.direction = 1.0 if val >= 0.5 else 0.0
                    elif field_id == 6:
                        slot.t_max_nm = val
                    elif field_id == 8:
                        slot.kp_max = val
                    elif field_id == 9:
                        slot.kd_max = val
                    elif field_id == 10:
                        slot.p_max = val
                    elif field_id == 11:
                        slot.v_max = val
                    else:
                        failed += 1
                        continue
                    slot.record_dirty = False
                    completed += 1
                if completed:
                    self.info_revision = (self.info_revision + 1) & 0xFFFFFFFF or 1
                return {
                    "status": 1 if failed == 0 else 2,
                    "error_code": 0 if failed == 0 else 1,
                    "completed_targets": completed,
                    "failed_targets": failed,
                }
            # SYSTEM_COMMAND (SAVE / REFRESH / SET_ZERO / CLEAR_FAULT / REPORT / ...)
            if kind == 1:
                if command == 3:  # CLEAR_FAULT
                    for slot in self.motors.values():
                        slot.soft_stopped = False
                return {
                    "status": 1,
                    "error_code": 0,
                    "completed_targets": 1,
                    "failed_targets": 0,
                }
            return {
                "status": 1,
                "error_code": 0,
                "completed_targets": 0,
                "failed_targets": 0,
            }

    def compute_plant_command(self, now_mono: float | None = None) -> list[float]:
        """按真机固件 MIT 方程计算 MuJoCo /arm_effort_controller/commands 数组。"""
        now = time.monotonic() if now_mono is None else now_mono
        with self.lock:
            act_torques: dict[str, float] = {}
            for slot in self.motors.values():
                if not slot.policy_enabled:
                    slot.applied_torque_nm = 0.0
                    if not self._standby_released:
                        # 首次使能前的台架吊架托持：防止启动等待期间整机在重力下塌陷撞入自碰撞禁区；
                        # 一旦用户首次使能，托持永久释放，后续失能为真实 0 N·m。
                        limit = slot.peak_torque_nm
                        kp_eff, kd_eff = _sim_joint_pd_gains(
                            slot.protocol,
                            slot.default_kp,
                            slot.default_kd,
                            slot.gear_ratio,
                            slot.joint_nm_per_amp,
                            limit,
                        )
                        tau_hold = kp_eff * (slot.hold_pos - slot.pos_fb) - kd_eff * slot.vel_fb
                        act_torques[slot.actuator_name] = _clamp(tau_hold, -limit, limit)
                    else:
                        act_torques[slot.actuator_name] = 0.0
                    continue

                limit = slot.peak_torque_nm
                kp_eff, kd_eff = _sim_joint_pd_gains(
                    slot.protocol,
                    slot.kp,
                    slot.kd,
                    slot.gear_ratio,
                    slot.joint_nm_per_amp,
                    limit,
                )
                cmd_fresh = (
                    slot.cmd_at is not None
                    and 0.0 <= (now - slot.cmd_at) <= self.command_timeout_s
                )
                if cmd_fresh:
                    pos_err = slot.cmd_pos - slot.pos_fb
                    vel_err = slot.cmd_vel - slot.vel_fb
                    tau_ff = slot.cmd_tau_ff
                    tau_spring = kp_eff * pos_err
                    if slot.max_spring_torque_nm > 0.0 and kp_eff > 0.0:
                        cap = slot.max_spring_torque_nm
                        budget_pos = min(cap, max(0.0, limit - tau_ff))
                        budget_neg = min(cap, max(0.0, limit + tau_ff))
                        tau_spring = _clamp(tau_spring, -budget_neg, budget_pos)
                    tau_damp = kd_eff * vel_err
                    tau_total = _clamp(tau_spring + tau_damp + tau_ff, -limit, limit)
                elif slot.soft_stopped or slot.cmd_at is not None:
                    # 软停或命令超时：纯阻尼制动，不施加幽灵弹簧。
                    tau_total = _clamp(-kd_eff * slot.vel_fb, -limit, limit)
                else:
                    # 刚使能尚未收到首帧命令（HOLDING 过渡态）：稳住使能瞬间姿态。
                    tau_spring = kp_eff * (slot.hold_pos - slot.pos_fb)
                    if slot.max_spring_torque_nm > 0.0 and kp_eff > 0.0:
                        cap = min(slot.max_spring_torque_nm, limit)
                        tau_spring = _clamp(tau_spring, -cap, cap)
                    tau_damp = -kd_eff * slot.vel_fb
                    tau_total = _clamp(tau_spring + tau_damp, -limit, limit)

                slot.applied_torque_nm = tau_total
                act_torques[slot.actuator_name] = tau_total

            joint_efforts = self.sim_model.actuator_effort_to_joint(act_torques)
            output: list[float] = []
            for jname in self.command_joint_names:
                if jname in joint_efforts:
                    output.append(float(joint_efforts[jname]))
                else:
                    output.append(0.0)
            return output


def _now_stamp_msg():
    from builtin_interfaces.msg import Time as RosTime

    ns = time.time_ns()
    msg = RosTime()
    msg.sec = int(ns // 1_000_000_000)
    msg.nanosec = int(ns % 1_000_000_000)
    return msg


class VirtualMcuNode:
    """ROS 2 节点封装，将 VirtualMcuCore 挂接到标准固件话题与服务。"""

    def __init__(self) -> None:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from firmware_msgs.msg import (
            DeviceParamEntry,
            MotorCommandArray,
            MotorDeviceInfo,
            MotorDiagnostics,
            MotorMotionStateArray,
            MotorMotionStateTarget,
            MotorState,
            MotorSystemState,
            MotorTopologyEntry,
        )
        from firmware_msgs.srv import (
            ExecuteConfig,
            GetDeviceInfo,
            SubmitPolicy,
        )
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Empty, Float64MultiArray

        self._rclpy = rclpy
        self._msgs = {
            "DeviceParamEntry": DeviceParamEntry,
            "MotorDeviceInfo": MotorDeviceInfo,
            "MotorDiagnostics": MotorDiagnostics,
            "MotorMotionStateArray": MotorMotionStateArray,
            "MotorMotionStateTarget": MotorMotionStateTarget,
            "MotorState": MotorState,
            "MotorSystemState": MotorSystemState,
            "MotorTopologyEntry": MotorTopologyEntry,
            "Float64MultiArray": Float64MultiArray,
        }

        self.node = Node("virtual_mcu_bridge")
        sim_driver = str(self.node.declare_parameter("sim_driver_file", "").value).strip()
        full_driver = str(self.node.declare_parameter("full_driver_file", "").value).strip()
        topology_file = str(self.node.declare_parameter("topology_file", "").value).strip()
        joint_names_raw = str(self.node.declare_parameter("joint_names", "").value).strip()
        effort_topic = str(
            self.node.declare_parameter("effort_topic", "/arm_effort_controller/commands").value
        )
        joint_states_topic = str(
            self.node.declare_parameter("joint_states_topic", "/joint_states").value
        )
        control_hz = float(self.node.declare_parameter("control_hz", 100.0).value)
        state_hz = float(self.node.declare_parameter("state_hz", 50.0).value)
        command_timeout_s = float(self.node.declare_parameter("command_timeout_s", 0.5).value)
        standby_hold = bool(self.node.declare_parameter("standby_hold", True).value)

        if not sim_driver:
            raise RuntimeError("virtual_mcu_bridge requires sim_driver_file parameter")

        joint_names = [s.strip() for s in joint_names_raw.split(",") if s.strip()] if joint_names_raw else None
        self.core = VirtualMcuCore(
            sim_driver_file=Path(sim_driver),
            full_driver_file=Path(full_driver) if full_driver else None,
            topology_file=Path(topology_file) if topology_file else None,
            command_joint_names=joint_names,
            command_timeout_s=command_timeout_s,
            standby_hold=standby_hold,
        )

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

        self._effort_pub = self.node.create_publisher(Float64MultiArray, effort_topic, 10)
        self._state_pub = self.node.create_publisher(MotorSystemState, "/motor/state", sensor_qos)
        self._motion_pub = self.node.create_publisher(MotorMotionStateArray, "/motor/motion", sensor_qos)

        self.node.create_subscription(JointState, joint_states_topic, self._on_joint_states, sensor_qos)
        self.node.create_subscription(MotorCommandArray, "/motor/command", self._on_motor_command, reliable_qos)
        self.node.create_subscription(Empty, "/control/stop", self._on_stop, reliable_qos)

        self.node.create_service(SubmitPolicy, "/motor/submit_policy", self._on_submit_policy)
        self.node.create_service(GetDeviceInfo, "/motor/get_device_info", self._on_get_device_info)
        self.node.create_service(ExecuteConfig, "/motor/execute_config", self._on_execute_config)

        self.node.create_timer(1.0 / max(control_hz, 10.0), self._on_control_tick)
        self.node.create_timer(1.0 / max(state_hz, 5.0), self._on_state_tick)

        self.node.get_logger().info(
            f"虚拟 MCU 协议桥就绪（纯 CAN）：session={self.core.session_id}, "
            f"CAN 电机 {len(self.core.motors)} 台, "
            f"输出 {len(self.core.command_joint_names)} 路 -> {effort_topic}"
        )

    def _on_joint_states(self, msg) -> None:
        self.core.update_joint_states(
            list(msg.name),
            list(msg.position),
            list(msg.velocity),
            list(msg.effort),
        )

    def _on_motor_command(self, msg) -> None:
        targets = [
            {
                "motor_id": int(t.motor_id),
                "position": float(t.position),
                "velocity": float(t.velocity),
                "effort": float(t.effort),
            }
            for t in msg.targets
        ]
        self.core.apply_motor_command(
            session_id=int(msg.session_id),
            sequence=int(msg.sequence),
            targets=targets,
        )

    def _on_stop(self, _msg) -> None:
        self.core.apply_stop()

    def _on_submit_policy(self, request, response):
        targets = [
            {
                "motor_id": int(t.motor_id),
                "enabled": bool(t.enabled),
                "kp": float(t.kp),
                "kd": float(t.kd),
                "confirm_unprotected": bool(t.confirm_unprotected),
                "max_spring_torque_nm": float(t.max_spring_torque_nm),
            }
            for t in request.targets
        ]
        res = self.core.apply_policy(session_id=int(request.session_id), targets=targets)
        response.accepted = bool(res["accepted"])
        response.session_id = int(res["session_id"])
        response.intent_id = str(res["intent_id"])[:31]
        response.policy_generation = int(res["policy_generation"])
        response.request_id = int(res["request_id"])
        response.reason = str(res["reason"])[:63]
        if response.accepted:
            self._publish_system_state()
        return response

    def _on_get_device_info(self, request, response):
        MotorDeviceInfo = self._msgs["MotorDeviceInfo"]
        MotorTopologyEntry = self._msgs["MotorTopologyEntry"]
        DeviceParamEntry = self._msgs["DeviceParamEntry"]

        req_mid = int(request.motor_id)
        info = MotorDeviceInfo()
        info.header.stamp = _now_stamp_msg()
        info.schema_version = MotorDeviceInfo.SCHEMA_VERSION
        with self.core.lock:
            info.session_id = self.core.session_id
            info.info_revision = self.core.info_revision
            for mid in sorted(self.core.motors):
                if req_mid > 0 and mid != req_mid:
                    continue
                slot = self.core.motors[mid]
                topo = MotorTopologyEntry()
                topo.motor_id = mid
                topo.bus_index = slot.bus_index
                topo.protocol = (
                    MotorTopologyEntry.PROTOCOL_VAXOR
                    if slot.protocol == "vaxor"
                    else MotorTopologyEntry.PROTOCOL_CERB
                )
                topo.model_name = slot.model_name[:31]
                topo.capability_flags = 0
                topo.online = True
                topo.conflict = False
                info.topology.append(topo)

                param = DeviceParamEntry()
                param.motor_id = mid
                param.dev_init_state = 2  # OK
                param.record_dirty = slot.record_dirty
                param.mismatch_mask = 0
                safety_raw = 0.0 if slot.limit_protect >= 0.5 else 1.0
                param.rec_pos_min = float(slot.pos_min_rad)
                param.rec_pos_max = float(slot.pos_max_rad)
                param.rec_vel_limit = float(slot.vel_limit_rad_s)
                param.rec_torque_limit = float(slot.torque_limit_nm)
                param.rec_safety = safety_raw
                param.rec_direction = float(slot.direction)
                param.dev_pos_min = float(slot.pos_min_rad)
                param.dev_pos_max = float(slot.pos_max_rad)
                param.dev_vel_limit = float(slot.vel_limit_rad_s)
                param.dev_torque_limit = float(slot.torque_limit_nm)
                param.dev_safety = safety_raw
                param.dev_direction = float(slot.direction)
                param.rec_t_max = float(slot.t_max_nm)
                param.dev_t_max = float(slot.t_max_nm)
                param.rec_node_id = float(mid)
                param.dev_node_id = float(mid)
                param.rec_kp_max = float(slot.kp_max)
                param.dev_kp_max = float(slot.kp_max)
                param.rec_kd_max = float(slot.kd_max)
                param.dev_kd_max = float(slot.kd_max)
                param.rec_p_max = float(slot.p_max)
                param.dev_p_max = float(slot.p_max)
                param.rec_v_max = float(slot.v_max)
                param.dev_v_max = float(slot.v_max)
                info.params.append(param)
        response.info = info
        return response

    def _on_execute_config(self, request, response):
        req = request.request
        targets = [
            {"motor_id": int(t.motor_id), "field": int(t.field), "value": float(t.value)}
            for t in req.targets
        ]
        res = self.core.execute_config(
            kind=int(req.kind),
            command=int(req.command),
            targets=targets,
        )
        out = response.result
        out.session_id = self.core.session_id
        out.request_id = int(req.request_id) or ((self.core.request_id + 1) & 0xFFFFFFFF)
        out.kind = int(req.kind)
        out.command = int(req.command)
        out.status = int(res["status"])
        out.error_code = int(res["error_code"])
        out.completed_targets = int(res["completed_targets"])
        out.failed_targets = int(res["failed_targets"])
        out.intent_id = ""
        return response

    def _on_control_tick(self) -> None:
        now = time.monotonic()
        if not self.core.has_feedback():
            return
        cmd = self._msgs["Float64MultiArray"]()
        cmd.data = self.core.compute_plant_command(now)
        self._effort_pub.publish(cmd)
        self._publish_motion_state(now)

    def _on_state_tick(self) -> None:
        if not self.core.has_feedback():
            return
        self._publish_system_state()

    def _publish_motion_state(self, now_mono: float | None = None) -> None:
        MotorMotionStateArray = self._msgs["MotorMotionStateArray"]
        MotorMotionStateTarget = self._msgs["MotorMotionStateTarget"]

        now = time.monotonic() if now_mono is None else now_mono
        msg = MotorMotionStateArray()
        msg.header.stamp = _now_stamp_msg()
        with self.core.lock:
            self.core.motion_seq = (self.core.motion_seq + 1) & 0xFFFFFFFF or 1
            msg.session_id = self.core.session_id
            msg.tick_ms = self.core.tick_ms(now)
            msg.seq = self.core.motion_seq
            age_ms = self.core.state_age_ms(now)
            for mid in sorted(self.core.motors):
                slot = self.core.motors[mid]
                item = MotorMotionStateTarget()
                item.motor_id = mid
                item.position = float(slot.pos_fb)
                item.velocity = float(slot.vel_fb)
                item.effort = float(slot.applied_torque_nm if slot.policy_enabled else slot.eff_fb)
                item.state_age_ms = age_ms
                cmd_fresh = (
                    slot.policy_enabled
                    and slot.cmd_at is not None
                    and 0.0 <= (now - slot.cmd_at) <= self.core.command_timeout_s
                )
                item.target_source = (
                    MotorMotionStateTarget.TARGET_SOURCE_SNAPSHOT
                    if cmd_fresh
                    else MotorMotionStateTarget.TARGET_SOURCE_NONE
                )
                msg.states.append(item)
        self._motion_pub.publish(msg)

    def _publish_system_state(self, now_mono: float | None = None) -> None:
        MotorSystemState = self._msgs["MotorSystemState"]
        MotorState = self._msgs["MotorState"]
        MotorDiagnostics = self._msgs["MotorDiagnostics"]

        now = time.monotonic() if now_mono is None else now_mono
        msg = MotorSystemState()
        msg.header.stamp = _now_stamp_msg()
        msg.schema_version = MotorSystemState.SCHEMA_VERSION
        with self.core.lock:
            self.core.state_seq = (self.core.state_seq + 1) & 0xFFFFFFFF or 1
            tick_ms = self.core.tick_ms(now)
            age_ms = self.core.state_age_ms(now)
            msg.session_id = self.core.session_id
            msg.snapshot_tick_ms = tick_ms
            msg.sequence = self.core.state_seq
            msg.info_revision = self.core.info_revision
            msg.command_sequence = self.core.command_seq
            msg.stop_generation = self.core.stop_generation
            msg.required_policy_generation = self.core.policy_generation
            msg.lease_valid = True
            msg.lease_id = 1
            msg.lease_sequence = 1
            msg.lease_valid_until_tick_ms = (tick_ms + 5000) & 0xFFFFFFFF
            msg.lease_active = True
            msg.clock_valid = True
            msg.clock_sync_age_ms = 0
            msg.clock_sync_failures = 0
            msg.clock_offset_ns = 0
            msg.last_error = 0
            msg.last_error_motor = LAST_ERROR_MOTOR_NONE
            msg.firmware_values_valid = False
            msg.firmware_unsaved = False
            msg.imu_ready = True
            msg.imu_gyro_calibrated = True
            msg.imu_gyro_bias = [0.0, 0.0, 0.0]

            diag = MotorDiagnostics()
            diag.snapshot_accepted = self.core.snapshot_accepted
            diag.snapshot_rejected = self.core.snapshot_rejected
            diag.policy_accepted = self.core.policy_accepted
            diag.policy_rejected = self.core.policy_rejected
            diag.heap_free = 131072
            msg.diagnostics = diag

            for mid in sorted(self.core.motors):
                slot = self.core.motors[mid]
                st = MotorState()
                st.motor_id = mid
                st.bus_index = slot.bus_index
                st.online = True
                if slot.policy_enabled:
                    st.control_lifecycle = MotorState.CONTROL_LIFECYCLE_ACTIVE
                    st.lifecycle = MotorState.DEVICE_LIFECYCLE_ACTIVE
                    cmd_fresh = (
                        slot.cmd_at is not None
                        and 0.0 <= (now - slot.cmd_at) <= self.core.command_timeout_s
                    )
                    if cmd_fresh:
                        st.execution_state = MotorState.EXECUTION_COMMAND
                    elif slot.soft_stopped:
                        st.execution_state = MotorState.EXECUTION_SOFT_STOP
                    else:
                        st.execution_state = MotorState.EXECUTION_HOLDING
                    st.motion_enabled = True
                else:
                    st.control_lifecycle = MotorState.CONTROL_LIFECYCLE_INACTIVE
                    st.lifecycle = MotorState.DEVICE_LIFECYCLE_READY_DISABLED
                    st.execution_state = MotorState.EXECUTION_IDLE
                    st.motion_enabled = False
                st.policy_enabled = slot.policy_enabled
                st.state_age_ms = age_ms
                st.unified_fault_code = 0
                st.vendor_fault_code = 0
                st.last_failure_reason = 0
                st.policy_generation = slot.policy_generation
                st.temperature = 35.0
                st.current = (
                    float(slot.applied_torque_nm / slot.joint_nm_per_amp)
                    if slot.joint_nm_per_amp > 0.0
                    else 0.0
                )
                st.voltage = 48.0
                st.drive_mode = 1
                st.protection_flags = 0
                st.limit_flags = 0
                st.device_protect_known = True
                st.device_protect_enabled = slot.limit_protect >= 0.5
                st.device_direction_known = True
                st.device_direction = int(slot.direction)
                msg.motors.append(st)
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
        bridge = VirtualMcuNode()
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
