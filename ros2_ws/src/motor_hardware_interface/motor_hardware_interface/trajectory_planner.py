"""低频工作台客户端；运动周期、插值和重力均由 ros2_control 拥有。"""
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import signal
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration, Time
from firmware_msgs.msg import MotorPolicyTarget, MotorSystemState
from firmware_msgs.srv import SubmitPolicy
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from controller_manager_msgs.srv import ListControllers, SwitchController
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.msg import ParameterDescriptor, ParameterType, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from robot_transmission import Axis, Model
from robot_transmission.coupled_limits import CoupledLimits
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Int32, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .feedback_publisher import build_transmission_status
from .helpers import (
    analyze_gravity_subset, default_follow_velocity_limits, disabled_config_metadata,
    gravity_excluded_metadata, gravity_ignored_joints, resolve_gravity_urdf,
)
from .self_collision_pusher import (
    DEFAULT_L1_MARGIN_M, FollowCollisionGuard, SelfCollisionPusher, resolve_collision_assets,
)
from .topic_bridge import BridgeError
from .transmission_bridge import (
    load_persisted_joint_limits, parse_joint_limits, save_persisted_joint_limits,
)


def _bounds_close(a, b, tol=1e-9):
    return all(
        (math.isinf(x) and math.isinf(y) and (x > 0) == (y > 0))
        or (math.isfinite(x) and math.isfinite(y) and abs(x - y) <= tol)
        for x, y in zip(a, b)
    )

FRESH_NS = 500_000_000
RPC_TIMEOUT = 2.
ASSEMBLY_TIMEOUT = 2.
DYNAMIC_STATUS_PERIOD = 0.2
DYNAMIC_LIMIT_EPS = 1e-4
TRAJECTORY_MAX_POINTS = 8192  # 与网页一致，按展开后的电机路点计数。
HOLD_COMPLIANCE_RAD = 0.02  # 软停/重力顺从导致未指令关节或起点轻微越过耦合箱式限位的容差。
UNCONTROLLED_CACHE_TOL_RAD = 2e-3  # 轨迹缓存复用时未受控关节允许的最大编码器微抖（仍受利普希茨间隙界约束）。
COMPLIANCE_BULGE_RAD = 0.002  # 三次 Hermite 首段因实测初速度产生的轻微减速凸起容差。
RECOVERY_MAX_VEL_RAD_S = 0.25  # 处于 20mm (L1) 缓冲层内缓慢拉回脱离时的最大首段关节速度（约 14°/s）。
RECOVERY_MIN_DURATION_S = 1.0  # 缓冲层脱离拉回首段的最短平滑时长。
GRAVITY_KD_SCALE = 0.3
VAXOR_KP_TO_WIRE = 0.001115 / (50.0 * 0.042 * 50.0 * 0.65)
CERB_KP_MAX = 500.0
VAXOR_KP_MAX = 0.65535
RELEASE_HOLD_FRAME_ID = 'workbench-release-hold'
POLICY_RETRY_MAX = 3
POLICY_RETRY_DELAY_S = 0.06
ACTION = '/host_control/trajectory_controller/follow_joint_trajectory'
CHANNELS = ('position', 'velocity', 'effort')


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def fresh(stamp, now):
    if stamp <= 0 or not -50_000_000 <= now - stamp <= FRESH_NS:
        raise ValueError('输入或反馈时间戳无效、过期或来自未来')


class WorkbenchModel:
    """公开转换接口；所有未指定关节只从本次新鲜实测生成静止保持。"""
    def __init__(self, config_file, urdf_file):
        try:
            self.model = Model.load(config_file)
        except (ValueError, RuntimeError) as error:
            raise ValueError(str(error)) from error
        self.joint_names = list(self.model.joint_names)
        self.ids = dict(self.model.actuator_ids)
        self.names_by_id = {value: key for key, value in self.ids.items()}
        if (not self.joint_names or not 0 < len(self.ids) <= 37
                or len(self.names_by_id) != len(self.ids)
                or any(not 1 <= value <= 64 for value in self.ids.values())):
            raise ValueError('模型 motor_id 必须唯一、位于 1..64 且最多 37 台')
        with open(config_file, encoding='utf-8') as handle:
            hardware = yaml.safe_load(handle)['motor_hardware']
        motors = hardware['motors']
        self.policy_defaults = {}
        self.motor_types = {}
        for name, motor_id in self.ids.items():
            self.motor_types[motor_id] = str(motors[name].get('type') or '')
            command = motors[name].get('command') or {}
            gains = {key: command.get(key) for key in ('kp', 'kd')}
            if all(type(value) in (int, float) and math.isfinite(value) and value >= 0
                   for value in gains.values()):
                raw_spring = command.get('max_spring_torque_nm')
                if type(raw_spring) in (int, float) and math.isfinite(raw_spring) and raw_spring >= 0:
                    gains['max_spring_torque_nm'] = float(raw_spring)
                self.policy_defaults[motor_id] = gains
        self.group_by_name = {group.name: group for group in self.model.groups}
        self.group_by_motor_id = {
            self.ids[actuator]: group.name
            for group in self.model.groups
            for actuator in group.actuators
        }
        root = ET.parse(urdf_file).getroot()
        joints = root.findall('joint')
        nodes = {joint.get('name'): joint for joint in joints}
        if (root.tag != 'robot' or len(nodes) != len(joints)
                or any('xacro' in element.tag for element in root.iter())):
            raise ValueError('必须提供关节名唯一、展开后的 URDF')
        self.limits = {}
        for name in self.joint_names:
            joint = nodes.get(name)
            if (joint is None or joint.get('type') not in ('revolute', 'prismatic', 'continuous')
                    or joint.find('mimic') is not None):
                raise ValueError(f'{name} 必须是 URDF 中独立的活动关节')
            limit = joint.find('limit')
            try:
                velocity, effort = float(limit.get('velocity')), float(limit.get('effort'))
                lower, upper = -math.inf, math.inf
                if joint.get('type') != 'continuous':
                    lower, upper = float(limit.get('lower')), float(limit.get('upper'))
                    if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
                        raise ValueError()
                if not all(math.isfinite(v) and v > 0 for v in (velocity, effort)):
                    raise ValueError()
            except (AttributeError, TypeError, ValueError) as error:
                raise ValueError(f'{name} 缺少有效的 URDF P/V/E 限位') from error
            self.limits[name] = lower, upper, velocity, effort
        workspace_config = {}
        if hardware.get('coupled_limits_file'):
            path = Path(config_file).resolve().parent / hardware['coupled_limits_file']
            workspace_config = yaml.safe_load(path.read_text(encoding='utf-8'))
            for name, bounds in workspace_config['joint_limits'].items():
                if name not in self.limits:
                    continue
                lower, upper, velocity, effort = self.limits[name]
                if len(bounds) != 2 or not all(math.isfinite(v) for v in bounds):
                    raise ValueError(f'{name} 的耦合模型位置限位无效')
                lower, upper = max(lower, bounds[0]), min(upper, bounds[1])
                if lower >= upper:
                    raise ValueError(f'{name} 的耦合模型与 URDF 位置范围无交集')
                self.limits[name] = lower, upper, velocity, effort
        self.default_limits = dict(self.limits)
        self.follow_velocity_limits = {
            n: min(self.limits[n][2], cap)
            for n, cap in default_follow_velocity_limits(config_file, self.joint_names).items()
        }
        # 部分注册组使用输入轴回退，只为会话中完整的输出关节对加载耦合区域。
        groups = {name: group for name, group in workspace_config.get('coupled_limits', {}).items()
                  if set(group['joints']).issubset(self.joint_names)}
        self.workspace = CoupledLimits(groups, self.joint_names)
        coupled_tx_joints = {
            joint for group in self.model.groups if len(group.joints) > 1 for joint in group.joints
        }
        self._coupled_joint_indices = [
            idx for idx, name in enumerate(self.joint_names) if name in coupled_tx_joints
        ]
        zero = self.model.actuator_to_joint({a: Axis() for a in self.ids})
        self.position_tolerance = dict.fromkeys(self.joint_names, 1e-7)
        for actuator in self.ids:
            delta = self.model.actuator_to_joint({a: Axis(
                12.5 / 32767 if a == actuator else 0.) for a in self.ids})
            for name in self.joint_names:
                # 两次量化测量的差最多一格，再由同一传动 Model 换算到关节。
                self.position_tolerance[name] += abs(delta[name].position - zero[name].position)
        disabled_meta = disabled_config_metadata(config_file)
        self.disabled_groups = list(disabled_meta['groups'])
        self.disabled_joints = list(disabled_meta['joints'])
        self.disabled_motor_ids = list(disabled_meta['motor_ids'])
        self.coupled_group_names = [
            group.name for group in self.model.groups if len(group.joints) > 1
        ]
        self.coupled_joint_names = [
            joint for group in self.model.groups if len(group.joints) > 1 for joint in group.joints
        ]
        self.coupled_motor_ids = {
            self.ids[actuator]
            for group in self.model.groups
            if len(group.joints) > 1
            for actuator in group.actuators
        }
        excluded_meta = gravity_excluded_metadata(config_file)
        self.gravity_excluded_group_names = list(excluded_meta['groups'])
        self.gravity_excluded_joint_names = list(excluded_meta['joints'])
        self.gravity_excluded_motor_ids = set(excluded_meta['motor_ids'])
        gravity_urdf = resolve_gravity_urdf(urdf_file, self.joint_names)
        ignored_gravity = list(dict.fromkeys(
            gravity_ignored_joints(urdf_file, gravity_urdf, self.joint_names)
            + self.gravity_excluded_joint_names
        ))
        gravity_analysis = analyze_gravity_subset(
            gravity_urdf, self.joint_names,
            ignored_joints=ignored_gravity,
            assumed_zero_joints=self.disabled_joints)
        self.gravity_model_error = gravity_analysis['error']
        self.gravity_eligible_joints = gravity_analysis['eligible_joints']
        self.gravity_skipped_joints = gravity_analysis['skipped_joints']
        eligible_set = set(self.gravity_eligible_joints)
        self.gravity_eligible_motor_ids = {
            self.ids[actuator]
            for group in self.model.groups
            if set(group.joints) <= eligible_set
            for actuator in group.actuators
        }
        self.collision_pusher = None
        self.follow_collision_guard = None
        self._last_measured_full: dict[str, float] = {}
        self.last_trajectory_collision_cert: dict | None = None
        col_urdf, col_srdf = resolve_collision_assets(urdf_file)
        if col_urdf:
            self.collision_pusher = SelfCollisionPusher(urdf_file, col_urdf, col_srdf)
            self.follow_collision_guard = FollowCollisionGuard(self.collision_pusher)
        self.last_clamp_notice = ''

    @staticmethod
    def _new_clamp_events():
        return {'pos': set(), 'vel': set(), 'eff': set(), 'coupled': set(),
                'collision': '', 'time_scale': 1.0}

    @staticmethod
    def _format_clamp_notice(events):
        def _summarize(items):
            ordered = sorted(items)
            return ', '.join(ordered[:3]) + (f' 等{len(ordered)}项' if len(ordered) > 3 else '')
        parts = []
        if events['pos']:
            parts.append(f"位置已钳位至软限（{_summarize(events['pos'])}）")
        if events['coupled']:
            parts.append(f"耦合关节已投影至可行域（{_summarize(events['coupled'])}）")
        if events.get('collision'):
            parts.append(str(events['collision']))
        if events['vel']:
            parts.append(f"速度已钳位（{_summarize(events['vel'])}）")
        if events['eff']:
            parts.append(f"力矩已钳位（{_summarize(events['eff'])}）")
        if events['time_scale'] > 1.0 + 1e-6:
            parts.append(f"轨迹已按速度限位降至 {100.0 / events['time_scale']:.1f}%")
        return '；'.join(parts)

    @staticmethod
    def _bezier_segment_valid(mask, o0, o1, step, *controls):
        h0, h1 = mask.shape
        pending = [(controls, 0)]
        while pending:
            pts, depth = pending.pop()
            bx_min = min(p[0] for p in pts)
            bx_max = max(p[0] for p in pts)
            by_min = min(p[1] for p in pts)
            by_max = max(p[1] for p in pts)
            blo0 = math.floor((bx_min - o0) / step + 1e-8)
            bhi0 = math.ceil((bx_max - o0) / step - 1e-8)
            blo1 = math.floor((by_min - o1) / step + 1e-8)
            bhi1 = math.ceil((by_max - o1) / step - 1e-8)
            if (0 <= blo0 <= bhi0 < h0 and 0 <= blo1 <= bhi1 < h1
                    and mask[blo0:bhi0 + 1, blo1:bhi1 + 1].all()):
                continue
            if depth == 12:
                return False
            left = [pts[0]]
            right = [pts[-1]]
            cur = list(pts)
            while len(cur) > 1:
                cur = [((cur[m][0] + cur[m + 1][0]) * 0.5, (cur[m][1] + cur[m + 1][1]) * 0.5)
                       for m in range(len(cur) - 1)]
                left.append(cur[0])
                right.append(cur[-1])
            right.reverse()
            pending.append((tuple(right), depth + 1))
            pending.append((tuple(left), depth + 1))
        return True

    @staticmethod
    def _quintic_coeffs(p0, v0, a0, p1, v1, a1, dt):
        dp = p1 - p0
        V0 = v0 * dt
        V1 = v1 * dt
        A0 = 0.5 * a0 * dt * dt
        A1 = 0.5 * a1 * dt * dt
        c1 = V0
        c2 = A0
        c3 = 10.0 * dp - 6.0 * V0 - 4.0 * V1 - 3.0 * A0 + A1
        c4 = -15.0 * dp + 8.0 * V0 + 7.0 * V1 + 3.0 * A0 - 2.0 * A1
        c5 = 6.0 * dp - 3.0 * (V0 + V1) - (A0 - A1)
        return c1, c2, c3, c4, c5

    @staticmethod
    def _quintic_bezier_1d(p0, v0, a0, p1, v1, a1, dt):
        V0 = v0 * dt
        V1 = v1 * dt
        dt2 = dt * dt
        b0 = p0
        b1 = p0 + 0.2 * V0
        b2 = p0 + 0.4 * V0 + 0.05 * dt2 * a0
        b3 = p1 - 0.4 * V1 + 0.05 * dt2 * a1
        b4 = p1 - 0.2 * V1
        b5 = p1
        return b0, b1, b2, b3, b4, b5

    @classmethod
    def _quintic_pos_overshoot(cls, p0, v0, a0, p1, v1, a1, dt, lo_tol, hi_tol):
        overshoot = (p0 < lo_tol) | (p0 > hi_tol) | (p1 < lo_tol) | (p1 > hi_tol)
        b0, b1, b2, b3, b4, b5 = cls._quintic_bezier_1d(p0, v0, a0, p1, v1, a1, dt)
        b_min = np.minimum.reduce([b0, b1, b2, b3, b4, b5])
        b_max = np.maximum.reduce([b0, b1, b2, b3, b4, b5])
        suspect = ((b_min < lo_tol) | (b_max > hi_tol)) & (~overshoot)
        if not suspect.any():
            return overshoot
        c1, c2, c3, c4, c5 = cls._quintic_coeffs(p0, v0, a0, p1, v1, a1, dt)
        lo_arr = np.broadcast_to(lo_tol, p0.shape)
        hi_arr = np.broadcast_to(hi_tol, p0.shape)
        for i, j in np.argwhere(suspect):
            coeffs = (
                5.0 * float(c5[i, j]),
                4.0 * float(c4[i, j]),
                3.0 * float(c3[i, j]),
                2.0 * float(c2[i, j]),
                float(c1[i, j]),
            )
            first_nz = next((k for k, v in enumerate(coeffs) if abs(v) > 1e-14), None)
            if first_nz is None or first_nz >= 4:
                continue
            p0v = float(p0[i, j])
            c1v, c2v, c3v, c4v, c5v = (
                float(c1[i, j]), float(c2[i, j]), float(c3[i, j]),
                float(c4[i, j]), float(c5[i, j]),
            )
            lo_v, hi_v = float(lo_arr[i, j]), float(hi_arr[i, j])
            for r in np.roots(coeffs[first_nz:]):
                if abs(r.imag) <= 1e-9:
                    u = float(r.real)
                    if 0.0 < u < 1.0:
                        pos_u = p0v + (c1v + (c2v + (c3v + (c4v + c5v * u) * u) * u) * u) * u
                        if pos_u < lo_v or pos_u > hi_v:
                            overshoot[i, j] = True
                            break
        return overshoot

    @classmethod
    def _quintic_peak_vel(cls, p0, v0, a0, p1, v1, a1, dt, *, vel_limit=None):
        peak = np.maximum(np.abs(v0), np.abs(v1))
        b0, b1, b2, b3, b4, b5 = cls._quintic_bezier_1d(p0, v0, a0, p1, v1, a1, dt)
        inv_dt = 1.0 / dt
        vel_hull = np.maximum.reduce([
            np.abs((b1 - b0) * 5.0 * inv_dt),
            np.abs((b2 - b1) * 5.0 * inv_dt),
            np.abs((b3 - b2) * 5.0 * inv_dt),
            np.abs((b4 - b3) * 5.0 * inv_dt),
            np.abs((b5 - b4) * 5.0 * inv_dt),
        ])
        floor = peak if vel_limit is None else np.maximum(peak, vel_limit)
        need = vel_hull > floor + 1e-12
        if not need.any():
            return peak
        c1, c2, c3, c4, c5 = cls._quintic_coeffs(p0, v0, a0, p1, v1, a1, dt)
        pure_cubic = need & (np.abs(c5) <= 1e-12) & (np.abs(c4) <= 1e-12) & (np.abs(c3) > 1e-14)
        if pure_cubic.any():
            uv = -c2 / np.where(pure_cubic, 3.0 * c3, 1.0)
            in_seg = pure_cubic & (uv > 0.0) & (uv < 1.0)
            if in_seg.any():
                vel_u = np.abs((c1 + (2.0 * c2 + 3.0 * c3 * uv) * uv) * inv_dt)
                peak = np.maximum(peak, np.where(in_seg, vel_u, 0.0))
        general = need & (~pure_cubic)
        if general.any():
            for i, j in np.argwhere(general):
                coeffs = (
                    20.0 * float(c5[i, j]),
                    12.0 * float(c4[i, j]),
                    6.0 * float(c3[i, j]),
                    2.0 * float(c2[i, j]),
                )
                first_nz = next((k for k, v in enumerate(coeffs) if abs(v) > 1e-14), None)
                if first_nz is None or first_nz >= 3:
                    continue
                h = float(dt[i, 0])
                c1v, c2v, c3v, c4v, c5v = (
                    float(c1[i, j]), float(c2[i, j]), float(c3[i, j]),
                    float(c4[i, j]), float(c5[i, j]),
                )
                pv = float(peak[i, j])
                for r in np.roots(coeffs[first_nz:]):
                    if abs(r.imag) <= 1e-9:
                        u = float(r.real)
                        if 0.0 < u < 1.0:
                            vel_u = abs((c1v + (2.0 * c2v + (3.0 * c3v + (4.0 * c4v + 5.0 * c5v * u) * u) * u) * u) / h)
                            if vel_u > pv:
                                pv = vel_u
                peak[i, j] = pv
        return peak

    @classmethod
    def _cubic_pos_overshoot(cls, p0, v0, p1, v1, dt, lo_tol, hi_tol):
        a = 2.0 * p0 - 2.0 * p1 + dt * (v0 + v1)
        b = -3.0 * p0 + 3.0 * p1 - dt * (2.0 * v0 + v1)
        c = dt * v0
        overshoot = (p0 < lo_tol) | (p0 > hi_tol) | (p1 < lo_tol) | (p1 > hi_tol)
        has_a = np.abs(a) > 1e-14
        disc = 4.0 * b * b - 12.0 * a * c
        has_roots = has_a & (disc >= 0.0)
        sqrt_disc = np.sqrt(np.where(has_roots, disc, 0.0))
        denom_a = np.where(has_a, 6.0 * a, 1.0)
        for s in ((-2.0 * b + sqrt_disc) / denom_a, (-2.0 * b - sqrt_disc) / denom_a):
            in_seg = has_roots & (s >= 0.0) & (s <= 1.0)
            if in_seg.any():
                pos_s = ((a * s + b) * s + c) * s + p0
                overshoot |= in_seg & ((pos_s < lo_tol) | (pos_s > hi_tol))
        has_b = (~has_a) & (np.abs(b) > 1e-14)
        sb = -c / np.where(has_b, 2.0 * b, 1.0)
        in_seg_b = has_b & (sb >= 0.0) & (sb <= 1.0)
        if in_seg_b.any():
            pos_sb = ((a * sb + b) * sb + c) * sb + p0
            overshoot |= in_seg_b & ((pos_sb < lo_tol) | (pos_sb > hi_tol))
        return overshoot

    @staticmethod
    def _cubic_peak_vel(p0, v0, p1, v1, dt):
        a = 2.0 * p0 - 2.0 * p1 + dt * (v0 + v1)
        b = -3.0 * p0 + 3.0 * p1 - dt * (2.0 * v0 + v1)
        c = dt * v0
        peak = np.maximum(np.abs(v0), np.abs(v1))
        has_a = np.abs(a) > 1e-14
        sv = -b / np.where(has_a, 3.0 * a, 1.0)
        in_seg_v = has_a & (sv >= 0.0) & (sv <= 1.0)
        if in_seg_v.any():
            vel_sv = np.abs((3.0 * a * sv * sv + 2.0 * b * sv + c) / dt)
            peak = np.maximum(peak, np.where(in_seg_v, vel_sv, 0.0))
        return peak

    @staticmethod
    def _recompute_monotone_velocities(times_ns, P, V, m_pos, start_idx, joint_indices):
        for j in joint_indices:
            if start_idx == 0:
                kt = np.concatenate(([0], times_ns))
                kp = np.concatenate(([m_pos[j]], P[:, j]))
                offset = 1
            else:
                kt = times_ns
                kp = P[:, j]
                offset = 0
            M = len(kt)
            for k in range(1, M - 1):
                dt0 = (kt[k] - kt[k - 1]) / 1e9
                dt1 = (kt[k + 1] - kt[k]) / 1e9
                d0 = (kp[k] - kp[k - 1]) / dt0
                d1 = (kp[k + 1] - kp[k]) / dt1
                if d0 * d1 > 0.0:
                    lim = 3.0 * min(abs(d0), abs(d1))
                    w1 = 2.0 * dt1 + dt0
                    w2 = dt1 + 2.0 * dt0
                    vel = max(-lim, min(lim, (w1 + w2) / (w1 / d0 + w2 / d1)))
                else:
                    vel = 0.0
                V[k - offset, j] = vel
            if M - 1 - offset >= start_idx:
                V[M - 1 - offset, j] = 0.0

    def active_workspace_groups(self, groups=None):
        selected = self.workspace.groups if groups is None else {
            name: self.workspace.groups[name] for name in groups
        }
        return {
            name: spec for name, spec in selected.items()
            if all(
                j in self.default_limits and _bounds_close(self.limits[j][:2], self.default_limits[j][:2])
                for j in spec[0]
            )
        }

    @property
    def dynamic_joint_names(self):
        active_names = {
            joint for joints, _, _, _ in self.active_workspace_groups().values() for joint in joints
        }
        return [name for name in self.joint_names if name in active_names]

    def active_limits(self, positions, *, groups=None):
        selected = self.active_workspace_groups(groups)
        if not selected:
            return {name: bounds[:2] for name, bounds in self.limits.items()}
        if not all(name in positions and math.isfinite(positions[name])
                   for spec in selected.values() for name in spec[0]):
            raise ValueError('动态限位缺少有效关节位置')
        self.workspace.validate(positions, groups=selected)
        return self.workspace.active_limits(
            {name: bounds[:2] for name, bounds in self.limits.items()}, positions, groups=selected)

    def feedback(self, message, now_ns, *, external_positions=None):
        fresh(stamp_ns(message.header.stamp), now_ns)
        names = list(message.name)
        if (len(names) != len(set(names)) or not set(self.joint_names).issubset(names)
                or any(len(values) != len(names) for values in
                       (message.position, message.velocity, message.effort))):
            raise ValueError('反馈必须包含全部受控关节及完整 P/V/E')
        result = {name: Axis(p, v, e) for name, p, v, e in zip(
            names, message.position, message.velocity, message.effort) if name in self.limits}
        if not all(math.isfinite(v) for axis in result.values()
                   for v in (axis.position, axis.velocity, axis.effort)):
            raise ValueError('反馈包含非有限值')
        # MCU 量化可能把边界回读推到相邻无效网格。仅在一格量化误差内
        # 归一实测保持位置；显式目标仍使用原值执行严格的耦合区域校验。
        for joints, lower, step, _ in self.active_workspace_groups().values():
            for name, origin in zip(joints, lower):
                axis = result[name]
                tolerance = self.position_tolerance[name]
                minimum, maximum = self.limits[name][:2]
                if not minimum - tolerance <= axis.position <= maximum + tolerance:
                    continue
                grid_position = float(origin + round((axis.position - origin) / step) * step)
                if abs(axis.position - grid_position) <= tolerance:
                    result[name] = Axis(grid_position, axis.velocity, axis.effort)
        # Preserve the full fresh posture snapshot (merging external full-body state under motor_ids subsets,
        # with controlled /host_control/joint_states taking precedence) so whole-body self-collision FK uses real posture.
        full_positions = {}
        if external_positions:
            for name, p in external_positions.items():
                if math.isfinite(p):
                    full_positions[name] = float(p)
        for name, p in zip(names, message.position):
            if math.isfinite(p):
                full_positions[name] = float(p)
        for name, axis in result.items():
            full_positions[name] = float(axis.position)
        self._last_measured_full = full_positions
        return result

    def _complete(self, targets, measured, *, commanded=None, clamp_events=None):
        if set(measured) != set(self.joint_names):
            raise ValueError('缺少全模型新鲜反馈')
        events = clamp_events if clamp_events is not None else self._new_clamp_events()
        explicit = set(targets) if commanded is None else set(commanded)
        result = {name: targets.get(name, Axis(measured[name].position))
                  for name in self.joint_names}
        for name, axis in result.items():
            lower, upper, velocity, effort = self.limits[name]
            uncommanded = name not in explicit
            if not uncommanded:
                m_pos = measured[name].position
                if not math.isfinite(m_pos) or m_pos < lower - HOLD_COMPLIANCE_RAD or m_pos > upper + HOLD_COMPLIANCE_RAD:
                    raise ValueError(f'{name} 当前实测位置超过软限位，不自动拉回')
            values = []
            for idx, (value, low, high) in enumerate(((axis.position, lower, upper),
                                                      (axis.velocity, -velocity, velocity),
                                                      (axis.effort, -effort, effort))):
                if not math.isfinite(value):
                    raise ValueError(f'{name} 目标非有限或超过 URDF P/V/E 限位')
                if low <= value <= high:
                    values.append(value)
                else:
                    bounded = low if value < low else high
                    if idx == 0 and uncommanded:
                        # 未指令保持关节允许软停/重力顺从产生的微小越界并钳位到边界。
                        if abs(value - bounded) <= HOLD_COMPLIANCE_RAD or math.isclose(value, bounded, rel_tol=2**-24, abs_tol=2**-150):
                            values.append(bounded)
                        else:
                            raise ValueError(f'{name} 目标非有限或超过 URDF P/V/E 限位')
                    else:
                        values.append(bounded)
                        if not math.isclose(value, bounded, rel_tol=2**-24, abs_tol=2**-150):
                            events[('pos', 'vel', 'eff')[idx]].add(name)
            result[name] = Axis(*values)
        # 其他组可原位保持；只校验本次会运动或施力的耦合组。
        moving_groups = [name for name, (joints, _, _, _) in self.active_workspace_groups().items()
                         if any(joint in explicit and (
                                result[joint].position != measured[joint].position
                                or result[joint].velocity != 0. or result[joint].effort != 0.)
                                for joint in joints)]
        if moving_groups:
            pos_map = {name: axis.position for name, axis in result.items()}
            box_limits = {name: bounds[:2] for name, bounds in self.limits.items()}
            inf_step = dict.fromkeys(self.joint_names, math.inf)
            for group_name in moving_groups:
                try:
                    self.workspace.validate(pos_map, groups=[group_name])
                except ValueError:
                    joints = self.workspace.groups[group_name][0]
                    for jname in joints:
                        lo_j, hi_j = self.limits[jname][:2]
                        mj = measured[jname].position
                        if not math.isfinite(mj) or mj < lo_j - HOLD_COMPLIANCE_RAD or mj > hi_j + HOLD_COMPLIANCE_RAD:
                            raise ValueError(f'{jname} 当前实测位置超过软限位，不自动拉回')
                    prev_pos = {
                        n: float(min(self.limits[n][1], max(self.limits[n][0], measured[n].position)))
                        for n in self.joint_names
                    }
                    self.workspace.validate(prev_pos, groups=[group_name])
                    projected = self.workspace.project_step(box_limits, prev_pos, pos_map, inf_step, groups=[group_name])
                    for jname in joints:
                        result[jname] = Axis(projected[jname], result[jname].velocity, result[jname].effort)
                        pos_map[jname] = projected[jname]
                    events['coupled'].add(group_name)
        # 同一 Model 验证完整传动组，禁止在客户端再实现混控。
        self.model.joint_to_actuator(result)
        return result

    def _motors(self, targets, measured=None):
        ids = [target.motor_id for target in targets]
        if len(ids) != len(set(ids)) or not set(ids).issubset(self.names_by_id):
            raise ValueError('motor_id 重复或不属于模型')
        values = {self.names_by_id[p.motor_id]: Axis(p.position, p.velocity, p.effort)
                  for p in targets}
        if measured is not None:
            holds = self.model.joint_to_actuator(
                {name: Axis(axis.position) for name, axis in measured.items()})
            values = {name: values.get(name, axis) for name, axis in holds.items()}
        for group in self.model.groups:
            present = set(group.actuators).intersection(values)
            if present and present != set(group.actuators):
                raise ValueError(f'{group.name} 必须提供完整传动组')
        try:
            return self.model.actuator_to_joint(values)
        except (ValueError, RuntimeError) as error:
            raise ValueError(str(error)) from error

    def manual(self, message, measured, now_ns):
        fresh(stamp_ns(message.header.stamp), now_ns)
        if not 0 < len(message.targets) <= 37:
            raise ValueError('手动快照数量无效')
        events = self._new_clamp_events()
        values = self._complete(self._motors(message.targets, measured), measured, clamp_events=events)
        self.last_clamp_notice = self._format_clamp_notice(events)
        return [getattr(values[name], channel) for name in self.joint_names for channel in CHANNELS]

    def joint_target(self, message, measured, now_ns, previous=None, *, commanded=None, reset_guard=None, dry_run=False, controller_state=None):
        fresh(stamp_ns(message.header.stamp), now_ns)
        names = list(message.name)
        if (not names or len(names) != len(set(names)) or not set(names).issubset(self.joint_names)
                or len(message.position) != len(names) or message.velocity or message.effort):
            raise ValueError('连续目标必须为模型内唯一关节及完整位置，不接受速度/力矩')
        targets = dict(previous or {})
        targets.update({name: Axis(value) for name, value in zip(names, message.position)})
        events = self._new_clamp_events()
        values = self._complete(targets, measured, commanded=commanded, clamp_events=events)
        if self.follow_collision_guard is not None:
            should_reset = (not previous) if reset_guard is None else bool(reset_guard)
            if dry_run:
                guard = (
                    FollowCollisionGuard(
                        self.collision_pusher,
                        l2_margin_m=self.follow_collision_guard.l2_margin_m,
                        l1_margin_m=self.follow_collision_guard.l1_margin_m,
                        hysteresis_m=self.follow_collision_guard.hysteresis_m,
                        max_call_delta_rad=self.follow_collision_guard.max_call_delta_rad,
                    )
                    if should_reset else self.follow_collision_guard
                )
            else:
                guard = self.follow_collision_guard
                if should_reset:
                    guard.reset()
            movable = list(commanded) if commanded is not None else list(names)
            req_pose = {**self._last_measured_full, **{n: values[n].position for n in self.joint_names}}
            meas_pose = {**self._last_measured_full, **{n: measured[n].position for n in self.joint_names}}
            box_lim = {n: (self.limits[n][0], self.limits[n][1]) for n in self.joint_names}
            follow_caps = getattr(self, 'follow_velocity_limits', {})
            vel_lim = {n: follow_caps.get(n, self.limits[n][2]) for n in self.joint_names}
            meas_vel = {n: measured[n].velocity for n in self.joint_names}
            safe_pose, modified, held = guard.guard(
                req_pose, movable, box_lim, workspace=self.workspace,
                measured_pose=meas_pose, measured_vel=meas_vel,
                velocity_limits=vel_lim, now_s=now_ns * 1e-9,
                require_full_state=True, adaptive_subset=True,
                recovery_joints=self.joint_names, dry_run=dry_run,
                controller_state=controller_state)
            if modified:
                values = {n: Axis(safe_pose[n], values[n].velocity, values[n].effort) for n in self.joint_names}
                events['collision'] = (
                    '自碰撞保护已保持安全位置' if held
                    else f'自碰撞保护已钳制推离至安全位置（{DEFAULT_L1_MARGIN_M * 1000.0:.0f}mm 膨胀层）'
                )
        self.last_clamp_notice = self._format_clamp_notice(events)
        output = JointState(name=self.joint_names, position=[values[n].position for n in self.joint_names])
        # Stamp output directly with the exact certification timestamp now_ns (never via a mutable shared field)
        # and bind RT reception max_age_ns into header.frame_id when certified against a bounded RT anchor window.
        cert_ns = int(now_ns)
        output.header.stamp = Time(sec=cert_ns // 10**9, nanosec=cert_ns % 10**9)
        if self.follow_collision_guard is not None and not dry_run:
            rt_max_age_ns = int(getattr(self.follow_collision_guard, 'last_rt_max_age_ns', 0) or 0)
            if rt_max_age_ns > 0:
                output.header.frame_id = f'max_age_ns:{rt_max_age_ns}'
        return output

    def joint_trajectory(
        self,
        message,
        measured,
        now_ns,
        *,
        linear=False,
        _clamp_events=None,
        _collision_depth=0,
        _accept_floor=None,
    ):
        self.last_trajectory_collision_cert = None
        if stamp_ns(message.header.stamp):
            fresh(stamp_ns(message.header.stamp), now_ns)
        names = list(message.joint_names)
        if (not names or not message.points or len(names) != len(set(names))
                or not set(names).issubset(self.joint_names)):
            raise ValueError('轨迹为空、关节名重复或不属于模型')
        if set(measured) != set(self.joint_names):
            raise ValueError('缺少全模型新鲜反馈')
        events = _clamp_events if _clamp_events is not None else self._new_clamp_events()
        # Input stamp checks freshness; admission/switch latency must not shorten validated segments.
        J = len(self.joint_names)
        N = len(message.points)
        joint_index = {n: j for j, n in enumerate(self.joint_names)}
        col_idx = [joint_index[n] for n in names]
        m_pos = np.array([measured[n].position for n in self.joint_names], dtype=np.float64)
        m_vel = np.array([measured[n].velocity for n in self.joint_names], dtype=np.float64)
        P = np.broadcast_to(m_pos, (N, J)).copy()
        V = np.zeros((N, J), dtype=np.float64)
        A = np.zeros((N, J), dtype=np.float64)
        times_ns = np.empty(N, dtype=np.int64)
        expected_len = len(names)
        accel_flags = [bool(point.accelerations) for point in message.points]
        has_accel = any(accel_flags)
        if has_accel:
            if linear:
                raise ValueError('线性轨迹不支持 acceleration')
            if not all(accel_flags):
                raise ValueError('轨迹所有路点须同时提供或省略 acceleration')
        previous = 0
        for index, point in enumerate(message.points):
            t = stamp_ns(point.time_from_start)
            if (not 0 <= point.time_from_start.nanosec < 10**9 or t < 0
                    or t > 0xFFFFFFFF * 10**6 or (index and t <= previous)):
                raise ValueError('轨迹时间必须非负、严格递增且可由状态毫秒表示')
            if (len(point.positions) != expected_len
                    or any(values and len(values) != expected_len
                           for values in (point.velocities, point.effort, point.accelerations))):
                raise ValueError('轨迹通道长度不匹配')
            if has_accel and not point.velocities:
                raise ValueError('轨迹提供 acceleration 时必须同时提供 velocity')
            if any(not math.isfinite(e) or e != 0 for e in point.effort):
                raise ValueError('JTC 仅占 P/V；轨迹非零 effort 无执行接口，请使用手动 P/V/E')
            times_ns[index] = t
            previous = t
            P[index, col_idx] = point.positions
            if point.velocities:
                V[index, col_idx] = point.velocities
            if point.accelerations:
                A[index, col_idx] = point.accelerations

        lo = np.array([self.limits[n][0] for n in self.joint_names], dtype=np.float64)
        hi = np.array([self.limits[n][1] for n in self.joint_names], dtype=np.float64)
        vl = np.array([self.limits[n][2] for n in self.joint_names], dtype=np.float64)

        if not np.isfinite(P).all():
            i, j = np.argwhere(~np.isfinite(P))[0]
            raise ValueError(f'{self.joint_names[j]} 目标非有限或超过 URDF P/V/E 限位')
        if not np.isfinite(V).all():
            i, j = np.argwhere(~np.isfinite(V))[0]
            raise ValueError(f'{self.joint_names[j]} 目标非有限或超过 URDF P/V/E 限位')
        if has_accel and not np.isfinite(A).all():
            i, j = np.argwhere(~np.isfinite(A))[0]
            raise ValueError(f'{self.joint_names[j]} 目标非有限或超过 URDF P/V/E 限位')

        # 当前实测位置本身超出软限（超过顺从容差）时仍拒绝，不自动拉回。
        for j, name in enumerate(self.joint_names):
            if not math.isfinite(m_pos[j]) or m_pos[j] < lo[j] - HOLD_COMPLIANCE_RAD or m_pos[j] > hi[j] + HOLD_COMPLIANCE_RAD:
                raise ValueError(f'{name} 当前实测位置超过软限位，不自动拉回')

        commanded_mask = np.zeros(J, dtype=bool)
        commanded_mask[col_idx] = True
        start_idx = 1 if times_ns[0] == 0 else 0

        if times_ns[0] == 0:
            pos_tol = (np.full(J, 1e-7, dtype=np.float64) if linear
                       else np.array([self.position_tolerance[n] for n in self.joint_names], dtype=np.float64))
            if np.any(np.abs(P[0] - m_pos) > pos_tol):
                raise ValueError('零时刻目标未对齐实测位置，请改用未来路点')
            P[0] = m_pos
            V[0] = m_vel
            if has_accel:
                A[0] = 0.0
            for j, name in enumerate(self.joint_names):
                val = float(V[0, j])
                if not math.isfinite(val):
                    raise ValueError(f'{name} 目标非有限或超过 URDF P/V/E 限位')
                if not -vl[j] <= val <= vl[j]:
                    bounded = -vl[j] if val < -vl[j] else vl[j]
                    if not math.isclose(val, float(bounded), rel_tol=2**-24, abs_tol=2**-150):
                        raise ValueError(f'{name} 目标非有限或超过 URDF P/V/E 限位')
                    V[0, j] = bounded

        for j in range(J):
            if commanded_mask[j]:
                continue
            if m_pos[j] < lo[j] and lo[j] - m_pos[j] <= HOLD_COMPLIANCE_RAD:
                P[start_idx:, j] = lo[j]
            elif m_pos[j] > hi[j] and m_pos[j] - hi[j] <= HOLD_COMPLIANCE_RAD:
                P[start_idx:, j] = hi[j]

        pos_clamped = np.zeros(J, dtype=bool)
        if start_idx < N:
            for j in range(J):
                if not commanded_mask[j]:
                    continue
                for i in range(start_idx, N):
                    val = float(P[i, j])
                    if val < lo[j] or val > hi[j]:
                        bounded = float(lo[j] if val < lo[j] else hi[j])
                        P[i, j] = bounded
                        if not math.isclose(val, bounded, rel_tol=2**-24, abs_tol=2**-150):
                            pos_clamped[j] = True
                            events['pos'].add(self.joint_names[j])
            if not linear:
                for j in range(J):
                    for i in range(start_idx, N):
                        val = float(V[i, j])
                        if abs(val) > vl[j]:
                            bounded = float(-vl[j] if val < -vl[j] else vl[j])
                            V[i, j] = bounded
                            if not math.isclose(val, bounded, rel_tol=2**-24, abs_tol=2**-150):
                                events['vel'].add(self.joint_names[j])

        # 耦合 2D CAD 可动区域：仅对越界路点/段投影，合法对角路径保持原样。
        box_limits = {n: self.limits[n][:2] for n in self.joint_names}
        inf_step = dict.fromkeys(self.joint_names, math.inf)
        for group_name, (joints, lower, step, mask) in self.active_workspace_groups().items():
            j0, j1 = joint_index[joints[0]], joint_index[joints[1]]
            if not commanded_mask[j0] and not commanded_mask[j1]:
                continue
            moving = (P[:, j0] != m_pos[j0]) | (P[:, j1] != m_pos[j1]) | (V[:, j0] != 0.0) | (V[:, j1] != 0.0)
            if not moving.any():
                continue
            o0, o1 = float(lower[0]), float(lower[1])
            h0, h1 = mask.shape
            prev_x = float(min(hi[j0], max(lo[j0], m_pos[j0])))
            prev_y = float(min(hi[j1], max(lo[j1], m_pos[j1])))
            for i in range(start_idx, N):
                tx, ty = float(P[i, j0]), float(P[i, j1])
                c0 = (tx - o0) / step
                c1 = (ty - o1) / step
                pt_ok = (math.isfinite(c0) and math.isfinite(c1)
                         and 0 <= math.floor(c0 + 1e-8) and math.ceil(c0 - 1e-8) < h0
                         and 0 <= math.floor(c1 + 1e-8) and math.ceil(c1 - 1e-8) < h1
                         and bool(mask[math.floor(c0 + 1e-8):math.ceil(c0 - 1e-8) + 1,
                                       math.floor(c1 + 1e-8):math.ceil(c1 - 1e-8) + 1].all()))
                seg_ok = pt_ok and (
                    (prev_x == tx and prev_y == ty)
                    or self._bezier_segment_valid(mask, o0, o1, step, (prev_x, prev_y), (prev_x, prev_y), (tx, ty), (tx, ty))
                )
                if not seg_ok:
                    if i == start_idx:
                        self.workspace.validate({joints[0]: prev_x, joints[1]: prev_y}, groups=[group_name])
                    projected = self.workspace.project_step(
                        box_limits,
                        {joints[0]: prev_x, joints[1]: prev_y},
                        {joints[0]: tx, joints[1]: ty},
                        inf_step,
                        groups=[group_name],
                    )
                    P[i, j0] = projected[joints[0]]
                    P[i, j1] = projected[joints[1]]
                    pos_clamped[j0] = True
                    pos_clamped[j1] = True
                    events['coupled'].add(group_name)
                prev_x, prev_y = float(P[i, j0]), float(P[i, j1])

        # 路点钳位/投影或原切线/加速度导致插值过冲时，局部或按关节消除过冲。
        if not linear and start_idx < N:
            monotone_joints = {j for j in range(J) if pos_clamped[j]}
            if monotone_joints:
                self._recompute_monotone_velocities(times_ns, P, V, m_pos, start_idx, sorted(monotone_joints))
                if has_accel:
                    for j in monotone_joints:
                        A[start_idx:, j] = 0.0

            P_prev_chk = np.vstack([m_pos[None, :], P[:-1]])
            V_prev_chk = np.vstack([m_vel[None, :], V[:-1]])
            A_prev_chk = np.vstack([np.zeros((1, J), dtype=np.float64), A[:-1]])
            dt_chk = np.diff(np.concatenate(([0], times_ns))) / 1e9
            nz_chk = dt_chk > 0
            seg_rows = np.flatnonzero(nz_chk)
            if nz_chk.any():
                p0, p1 = P_prev_chk[nz_chk], P[nz_chk]
                v0, v1 = V_prev_chk[nz_chk], V[nz_chk]
                dt = dt_chk[nz_chk, None]
                lo_tol, hi_tol = lo - 1e-7, hi + 1e-7
                if has_accel:
                    a0, a1 = A_prev_chk[nz_chk], A[nz_chk]
                    overshoot = self._quintic_pos_overshoot(p0, v0, a0, p1, v1, a1, dt, lo_tol, hi_tol)
                    if start_idx == 0 and len(p0):
                        overshoot[0] |= self._cubic_pos_overshoot(
                            p0[:1], v0[:1], p1[:1], v1[:1], dt[:1], lo_tol, hi_tol)[0]
                    # First try zeroing acceleration on offending joints before downgrading velocities.
                    accel_offenders = [
                        j for j in range(J)
                        if commanded_mask[j] and j not in monotone_joints and overshoot[:, j].any()
                        and np.any(A[start_idx:, j] != 0.0)
                    ]
                    if accel_offenders:
                        for j in accel_offenders:
                            A[start_idx:, j] = 0.0
                        A_prev_chk = np.vstack([np.zeros((1, J), dtype=np.float64), A[:-1]])
                        a0, a1 = A_prev_chk[nz_chk], A[nz_chk]
                        overshoot = self._quintic_pos_overshoot(p0, v0, a0, p1, v1, a1, dt, lo_tol, hi_tol)
                        if start_idx == 0 and len(p0):
                            overshoot[0] |= self._cubic_pos_overshoot(
                                p0[:1], v0[:1], p1[:1], v1[:1], dt[:1], lo_tol, hi_tol)[0]
                else:
                    overshoot = self._cubic_pos_overshoot(p0, v0, p1, v1, dt, lo_tol, hi_tol)
                extra_mono = [
                    j for j in range(J)
                    if commanded_mask[j] and j not in monotone_joints and overshoot[:, j].any()
                ]
                if extra_mono:
                    self._recompute_monotone_velocities(times_ns, P, V, m_pos, start_idx, extra_mono)
                    if has_accel:
                        for j in extra_mono:
                            A[start_idx:, j] = 0.0
                        A_prev_chk = np.vstack([np.zeros((1, J), dtype=np.float64), A[:-1]])
                    monotone_joints.update(extra_mono)
                    V_prev_chk = np.vstack([m_vel[None, :], V[:-1]])
                    for j in extra_mono:
                        events['vel'].add(self.joint_names[j])

                # 耦合组若因样条外凸超出 CAD 掩码，仅对超限段的端点局部衰减导数，避免整条轨迹退化为折线。
                for group_name, (joints, lower, step, mask) in self.active_workspace_groups().items():
                    j0, j1 = joint_index[joints[0]], joint_index[joints[1]]
                    if not commanded_mask[j0] and not commanded_mask[j1]:
                        continue
                    moving = (
                        (P[:, j0] != m_pos[j0]) | (P[:, j1] != m_pos[j1])
                        | (V[:, j0] != 0.0) | (V[:, j1] != 0.0)
                        | (has_accel and ((A[:, j0] != 0.0) | (A[:, j1] != 0.0)))
                    )
                    if not moving.any():
                        continue
                    o0, o1 = float(lower[0]), float(lower[1])
                    dt1 = dt_chk[nz_chk]

                    def _failing_segments():
                        x0, y0 = P_prev_chk[nz_chk, j0], P_prev_chk[nz_chk, j1]
                        x3, y3 = P[nz_chk, j0], P[nz_chk, j1]
                        vx0, vy0 = V_prev_chk[nz_chk, j0], V_prev_chk[nz_chk, j1]
                        vx3, vy3 = V[nz_chk, j0], V[nz_chk, j1]
                        if has_accel:
                            ax0, ay0 = A_prev_chk[nz_chk, j0], A_prev_chk[nz_chk, j1]
                            ax3, ay3 = A[nz_chk, j0], A[nz_chk, j1]
                            bx = self._quintic_bezier_1d(x0, vx0, ax0, x3, vx3, ax3, dt1)
                            by = self._quintic_bezier_1d(y0, vy0, ay0, y3, vy3, ay3, dt1)
                            cx1 = x0 + dt1 * vx0 / 3.0
                            cy1 = y0 + dt1 * vy0 / 3.0
                            cx2 = x3 - dt1 * vx3 / 3.0
                            cy2 = y3 - dt1 * vy3 / 3.0
                        else:
                            bx = (x0, x0 + dt1 * vx0 / 3.0, x3 - dt1 * vx3 / 3.0, x3)
                            by = (y0, y0 + dt1 * vy0 / 3.0, y3 - dt1 * vy3 / 3.0, y3)
                        failed = []
                        for k in range(len(dt1)):
                            pts_k = tuple((float(bx[m][k]), float(by[m][k])) for m in range(len(bx)))
                            if all(p == pts_k[0] for p in pts_k[1:]):
                                continue
                            ok = self._bezier_segment_valid(mask, o0, o1, step, *pts_k)
                            if ok and has_accel and k == 0 and start_idx == 0:
                                ok = self._bezier_segment_valid(
                                    mask, o0, o1, step,
                                    (float(x0[0]), float(y0[0])), (float(cx1[0]), float(cy1[0])),
                                    (float(cx2[0]), float(cy2[0])), (float(x3[0]), float(y3[0])),
                                )
                            if not ok:
                                failed.append(k)
                        return failed

                    failing = _failing_segments()
                    if failing:
                        for damp in (0.5, 0.5, 0.0):
                            movable = set()
                            for k in failing:
                                row_end = int(seg_rows[k])
                                if row_end >= start_idx:
                                    movable.add(row_end)
                                if row_end > 0 and row_end - 1 >= start_idx:
                                    movable.add(row_end - 1)
                            if not movable:
                                break
                            changed = False
                            for r in movable:
                                for j in (j0, j1):
                                    if V[r, j] != 0.0:
                                        V[r, j] *= damp
                                        changed = True
                                    if has_accel and A[r, j] != 0.0:
                                        A[r, j] *= (damp * damp)
                                        changed = True
                            if not changed:
                                break
                            V_prev_chk = np.vstack([m_vel[None, :], V[:-1]])
                            if has_accel:
                                A_prev_chk = np.vstack([np.zeros((1, J), dtype=np.float64), A[:-1]])
                            events['coupled'].add(group_name)
                            failing = _failing_segments()
                            if not failing:
                                break

        # 速度超限时按最大超速比全局等比拉长轨迹时间，保持各关节同步。
        for _ in range(3):
            P_prev_v = np.vstack([m_pos[None, :], P[:-1]])
            V_prev_v = np.vstack([m_vel[None, :], V[:-1]])
            A_prev_v = np.vstack([np.zeros((1, J), dtype=np.float64), A[:-1]])
            dt_ns = np.diff(np.concatenate(([0], times_ns)))
            nz_v = dt_ns > 0
            if not nz_v.any():
                break
            p0, p1 = P_prev_v[nz_v], P[nz_v]
            v0, v1 = V_prev_v[nz_v], V[nz_v]
            dt = (dt_ns[nz_v] / 1e9)[:, None]
            if linear:
                peak_vel = np.abs((p1 - p0) / dt)
            elif has_accel:
                a0, a1 = A_prev_v[nz_v], A[nz_v]
                peak_vel = self._quintic_peak_vel(p0, v0, a0, p1, v1, a1, dt, vel_limit=vl)
                if start_idx == 0 and len(p0):
                    peak_vel[0] = np.maximum(
                        peak_vel[0], self._cubic_peak_vel(p0[:1], v0[:1], p1[:1], v1[:1], dt[:1])[0])
            else:
                peak_vel = self._cubic_peak_vel(p0, v0, p1, v1, dt)
            max_ratio = float(np.max(peak_vel / vl))
            if not math.isfinite(max_ratio) or max_ratio <= 1.0 + 1e-7:
                break
            if np.any(np.abs(m_vel) > vl + 1e-7):
                break
            scale = max_ratio * (1.0 + 1e-5)
            new_dt_ns = np.where(nz_v, np.maximum(1, np.ceil(dt_ns * scale).astype(np.int64)), 0)
            new_times_ns = np.cumsum(new_dt_ns)
            if int(new_times_ns[-1]) > 0xFFFFFFFF * 10**6:
                raise ValueError('轨迹降速后总时长超过允许范围')
            times_ns = new_times_ns
            if not linear and start_idx < N:
                V[start_idx:] /= scale
                if has_accel:
                    A[start_idx:] /= (scale * scale)
            events['time_scale'] *= scale

        # 钳制递归层同步校核峰值加速度（<= 3.0 * vel_limit），防止保持->恢复跳变产生过大加速度。
        if _collision_depth > 0 and not linear and np.all(np.abs(m_vel) <= vl + 1e-7):
            accel_lim = vl * 3.0
            for _ in range(3):
                P_prev_a = np.vstack([m_pos[None, :], P[:-1]])
                V_prev_a = np.vstack([m_vel[None, :], V[:-1]])
                A_prev_a = np.vstack([np.zeros((1, J), dtype=np.float64), A[:-1]])
                dt_ns_a = np.diff(np.concatenate(([0], times_ns)))
                nz_a = dt_ns_a > 0
                if not nz_a.any():
                    break
                p0_a, p1_a = P_prev_a[nz_a], P[nz_a]
                v0_a, v1_a = V_prev_a[nz_a], V[nz_a]
                dt_a = (dt_ns_a[nz_a] / 1e9)[:, None]
                dp_a = p1_a - p0_a
                dt2_a = dt_a * dt_a
                if has_accel:
                    a0_a, a1_a = A_prev_a[nz_a], A[nz_a]
                    V0_a, V1_a = v0_a * dt_a, v1_a * dt_a
                    A0_a, A1_a = 0.5 * a0_a * dt2_a, 0.5 * a1_a * dt2_a
                    c2_a = A0_a
                    c3_a = 10.0 * dp_a - 6.0 * V0_a - 4.0 * V1_a - 3.0 * A0_a + A1_a
                    c4_a = -15.0 * dp_a + 8.0 * V0_a + 7.0 * V1_a + 3.0 * A0_a - 2.0 * A1_a
                    c5_a = 6.0 * dp_a - 3.0 * (V0_a + V1_a) - (A0_a - A1_a)
                    peak_acc = np.maximum(np.abs(a0_a), np.abs(a1_a))
                    qa = 10.0 * c5_a
                    qb = 4.0 * c4_a
                    qc = c3_a
                    lin_mask = (np.abs(qa) <= 1e-14) & (np.abs(qb) > 1e-14)
                    if lin_mask.any():
                        u_lin = np.where(lin_mask, -qc / np.where(lin_mask, qb, 1.0), -1.0)
                        valid_l = lin_mask & (u_lin > 0.0) & (u_lin < 1.0)
                        if valid_l.any():
                            acc_l = np.abs(2.0 * c2_a + u_lin * (6.0 * c3_a + u_lin * (12.0 * c4_a + 20.0 * c5_a * u_lin))) / dt2_a
                            peak_acc = np.where(valid_l, np.maximum(peak_acc, acc_l), peak_acc)
                    quad_mask = np.abs(qa) > 1e-14
                    if quad_mask.any():
                        disc = qb * qb - 4.0 * qa * qc
                        pos_d = quad_mask & (disc >= 0.0)
                        if pos_d.any():
                            sd = np.sqrt(np.where(pos_d, disc, 0.0))
                            denom = np.where(pos_d, 2.0 * qa, 1.0)
                            for sign in (-1.0, 1.0):
                                u_q = (-qb + sign * sd) / denom
                                valid_q = pos_d & (u_q > 0.0) & (u_q < 1.0)
                                if valid_q.any():
                                    acc_q = np.abs(2.0 * c2_a + u_q * (6.0 * c3_a + u_q * (12.0 * c4_a + 20.0 * c5_a * u_q))) / dt2_a
                                    peak_acc = np.where(valid_q, np.maximum(peak_acc, acc_q), peak_acc)
                    if start_idx == 0 and len(p0_a):
                        c_a0 = np.abs(6.0 * dp_a[:1] / dt2_a[:1] - (4.0 * v0_a[:1] + 2.0 * v1_a[:1]) / dt_a[:1])
                        c_a1 = np.abs(-6.0 * dp_a[:1] / dt2_a[:1] + (2.0 * v0_a[:1] + 4.0 * v1_a[:1]) / dt_a[:1])
                        peak_acc[0] = np.maximum(peak_acc[0], np.maximum(c_a0[0], c_a1[0]))
                else:
                    c_a0 = np.abs(6.0 * dp_a / dt2_a - (4.0 * v0_a + 2.0 * v1_a) / dt_a)
                    c_a1 = np.abs(-6.0 * dp_a / dt2_a + (2.0 * v0_a + 4.0 * v1_a) / dt_a)
                    peak_acc = np.maximum(c_a0, c_a1)
                max_a_ratio = float(np.max(np.sqrt(peak_acc / accel_lim)))
                if not math.isfinite(max_a_ratio) or max_a_ratio <= 1.0 + 1e-7:
                    break
                scale_a = max_a_ratio * (1.0 + 1e-5)
                new_dt_a = np.where(nz_a, np.maximum(1, np.ceil(dt_ns_a * scale_a).astype(np.int64)), 0)
                new_times_a = np.cumsum(new_dt_a)
                if int(new_times_a[-1]) > 0xFFFFFFFF * 10**6:
                    raise ValueError('轨迹降速后总时长超过允许范围')
                times_ns = new_times_a
                if start_idx < N:
                    V[start_idx:] /= scale_a
                    if has_accel:
                        A[start_idx:] /= (scale_a * scale_a)
                events['time_scale'] *= scale_a

        bad_p = (P < lo) | (P > hi)
        if bad_p.any():
            for i, j in np.argwhere(bad_p):
                bounded = float(lo[j] if P[i, j] < lo[j] else hi[j])
                if (i == 0 and times_ns[0] == 0
                        and abs(float(P[i, j]) - bounded) <= HOLD_COMPLIANCE_RAD
                        and P[i, j] == m_pos[j]):
                    continue
                if not math.isclose(float(P[i, j]), bounded, rel_tol=2**-24, abs_tol=2**-150):
                    raise ValueError(f'{self.joint_names[j]} 目标非有限或超过 URDF P/V/E 限位')
                P[i, j] = bounded
        bad_v = (V < -vl) | (V > vl)
        if bad_v.any():
            for i, j in np.argwhere(bad_v):
                bounded = float(-vl[j] if V[i, j] < -vl[j] else vl[j])
                if not math.isclose(float(V[i, j]), bounded, rel_tol=2**-24, abs_tol=2**-150):
                    raise ValueError(f'{self.joint_names[j]} 目标非有限或超过 URDF P/V/E 限位')
                V[i, j] = bounded

        for group_name, (joints, lower, step, mask) in self.active_workspace_groups().items():
            j0, j1 = joint_index[joints[0]], joint_index[joints[1]]
            if not commanded_mask[j0] and not commanded_mask[j1]:
                continue
            moving = (P[:, j0] != m_pos[j0]) | (P[:, j1] != m_pos[j1]) | (V[:, j0] != 0.0) | (V[:, j1] != 0.0)
            if moving.any():
                c0 = (P[moving, j0] - float(lower[0])) / step
                c1 = (P[moving, j1] - float(lower[1])) / step
                if not (np.isfinite(c0).all() and np.isfinite(c1).all()):
                    raise ValueError(f'{group_name} 两轴组合超出 CAD 可动区域，请先将另一轴移回零位附近')
                lo0 = np.floor(c0 + 1e-8).astype(int)
                hi0 = np.ceil(c0 - 1e-8).astype(int)
                lo1 = np.floor(c1 + 1e-8).astype(int)
                hi1 = np.ceil(c1 - 1e-8).astype(int)
                h0, h1 = mask.shape
                if ((lo0 < 0).any() or (lo1 < 0).any() or (hi0 >= h0).any() or (hi1 >= h1).any()
                        or not (mask[lo0, lo1] & mask[lo0, hi1] & mask[hi0, lo1] & mask[hi0, hi1]).all()):
                    raise ValueError(f'{group_name} 两轴组合超出 CAD 可动区域，请先将另一轴移回零位附近')

        if N > 32:
            stride = max(16, N // 32)
            idx_set = {0, N - 1, *range(0, N, stride)}
            for j in self._coupled_joint_indices:
                if commanded_mask[j]:
                    idx_set.add(int(np.argmin(P[:, j])))
                    idx_set.add(int(np.argmax(P[:, j])))
            check_indices = sorted(idx_set)
        else:
            check_indices = range(N)
        for i in check_indices:
            self.model.joint_to_actuator(
                {name: Axis(float(P[i, j]), float(V[i, j])) for j, name in enumerate(self.joint_names)})

        # If live robot posture already sits inside the 20mm (L1) self-collision cushion, gently stretch
        # segment 0 so escape pull-back runs slowly (<= RECOVERY_MAX_VEL_RAD_S, >= 1.0s).
        # Skip stretching a zero-displacement braking hold when m_vel != 0 (stretching increases
        # Hermite coasting excursion 4/27 * |v0| * dt).
        is_braking_hold = (
            _collision_depth >= 3
            and float(np.max(np.abs(m_vel))) > 1e-6
            and float(np.max(np.abs(P[0] - m_pos))) <= HOLD_COMPLIANCE_RAD + 1e-6
        )
        if self.collision_pusher is not None and times_ns[0] > 0 and not is_braking_hold:
            full_base_start = {**self._last_measured_full, **{n: float(m_pos[j]) for j, n in enumerate(self.joint_names)}}
            d_live_start = self.collision_pusher.min_distance(
                full_base_start, require_full_state=True, adaptive_subset=True,
            )
            if d_live_start < DEFAULT_L1_MARGIN_M - 3e-4:
                max_dp0 = float(np.max(np.abs(P[0] - m_pos)))
                min_dt0_s = max(RECOVERY_MIN_DURATION_S, max_dp0 / RECOVERY_MAX_VEL_RAD_S)
                cur_dt0_s = float(times_ns[0]) * 1e-9
                if cur_dt0_s < min_dt0_s:
                    if np.all(V[0] == 0.0) and (not has_accel or np.all(A[0] == 0.0)):
                        extra_ns = int(math.ceil((min_dt0_s - cur_dt0_s) * 1e9))
                        if int(times_ns[-1]) + extra_ns <= 0xFFFFFFFF * 10**6:
                            times_ns = times_ns + extra_ns
                    else:
                        rec_scale = min_dt0_s / cur_dt0_s
                        dt_ns_rec = np.diff(np.concatenate(([0], times_ns)))
                        new_times_rec = np.cumsum(
                            np.where(dt_ns_rec > 0, np.maximum(1, np.ceil(dt_ns_rec * rec_scale).astype(np.int64)), 0)
                        )
                        if int(new_times_rec[-1]) <= 0xFFFFFFFF * 10**6:
                            times_ns = new_times_rec
                            if not linear and start_idx < N:
                                V[start_idx:] /= rec_scale
                                if has_accel:
                                    A[start_idx:] /= (rec_scale * rec_scale)
                rec_note = '当前处于自碰撞缓冲层内，已降速缓慢拉回安全位置'
                prev_col = events.get('collision', '')
                if not prev_col:
                    events['collision'] = rec_note
                elif rec_note not in prev_col:
                    events['collision'] = f'{rec_note}；{prev_col}'

        P_prev = np.vstack([m_pos[None, :], P[:-1]])
        V_prev = np.vstack([m_vel[None, :], V[:-1]])
        A_prev = np.vstack([np.zeros((1, J), dtype=np.float64), A[:-1]])
        dt_arr = np.diff(np.concatenate(([0], times_ns))) / 1e9
        nz = dt_arr > 0
        if nz.any():
            p0, p1 = P_prev[nz], P[nz]
            v0, v1 = V_prev[nz], V[nz]
            dt = dt_arr[nz, None]
            seg_lo = np.broadcast_to(lo, p0.shape).copy()
            seg_hi = np.broadcast_to(hi, p0.shape).copy()
            if len(p0):
                for j in range(J):
                    if linear:
                        if 0 < lo[j] - m_pos[j] <= HOLD_COMPLIANCE_RAD:
                            seg_lo[0, j] = float(m_pos[j])
                        elif 0 < m_pos[j] - hi[j] <= HOLD_COMPLIANCE_RAD:
                            seg_hi[0, j] = float(m_pos[j])
                    else:
                        if lo[j] - HOLD_COMPLIANCE_RAD <= m_pos[j] <= lo[j] + COMPLIANCE_BULGE_RAD:
                            seg_lo[0, j] = max(
                                float(lo[j] - HOLD_COMPLIANCE_RAD),
                                min(float(m_pos[j]), float(lo[j])) - COMPLIANCE_BULGE_RAD,
                            )
                        if hi[j] - COMPLIANCE_BULGE_RAD <= m_pos[j] <= hi[j] + HOLD_COMPLIANCE_RAD:
                            seg_hi[0, j] = min(
                                float(hi[j] + HOLD_COMPLIANCE_RAD),
                                max(float(m_pos[j]), float(hi[j])) + COMPLIANCE_BULGE_RAD,
                            )
            if linear:
                bad_pos = (p0 < seg_lo) | (p0 > seg_hi) | (p1 < lo) | (p1 > hi)
                if bad_pos.any():
                    _, j = np.argwhere(bad_pos)[0]
                    raise ValueError(f'{self.joint_names[j]} 线性插值越过位置限位')
                speed = (p1 - p0) / dt
                bad_vel = ~np.isfinite(speed) | (np.abs(speed) > vl + 1e-7)
                if bad_vel.any():
                    _, j = np.argwhere(bad_vel)[0]
                    raise ValueError(f'{self.joint_names[j]} 线性插值越过速度限位')
            elif has_accel:
                a0, a1 = A_prev[nz], A[nz]
                lo_tol, hi_tol = seg_lo - 1e-7, seg_hi + 1e-7
                bad_pos = (p1 < lo - 1e-7) | (p1 > hi + 1e-7) | self._quintic_pos_overshoot(
                    p0, v0, a0, p1, v1, a1, dt, lo_tol, hi_tol)
                if start_idx == 0 and len(p0):
                    bad_pos[0] |= self._cubic_pos_overshoot(
                        p0[:1], v0[:1], p1[:1], v1[:1], dt[:1], lo_tol[:1], hi_tol[:1])[0]
                if bad_pos.any():
                    _, j = np.argwhere(bad_pos)[0]
                    raise ValueError(f'{self.joint_names[j]} JTC 插值越过位置限位')

                v_tol = vl + 1e-7
                peak_v = self._quintic_peak_vel(p0, v0, a0, p1, v1, a1, dt, vel_limit=v_tol)
                if start_idx == 0 and len(p0):
                    peak_v[0] = np.maximum(
                        peak_v[0], self._cubic_peak_vel(p0[:1], v0[:1], p1[:1], v1[:1], dt[:1])[0])
                bad_vel = (np.abs(v0) > v_tol) | (np.abs(v1) > v_tol) | (peak_v > v_tol)
                if bad_vel.any():
                    _, j = np.argwhere(bad_vel)[0]
                    raise ValueError(f'{self.joint_names[j]} JTC 插值越过速度限位')
            else:
                lo_tol, hi_tol = seg_lo - 1e-7, seg_hi + 1e-7
                bad_pos = (p1 < lo - 1e-7) | (p1 > hi + 1e-7) | self._cubic_pos_overshoot(
                    p0, v0, p1, v1, dt, lo_tol, hi_tol)
                if bad_pos.any():
                    _, j = np.argwhere(bad_pos)[0]
                    raise ValueError(f'{self.joint_names[j]} JTC 插值越过位置限位')

                v_tol = vl + 1e-7
                peak_v = self._cubic_peak_vel(p0, v0, p1, v1, dt)
                bad_vel = (np.abs(v0) > v_tol) | (np.abs(v1) > v_tol) | (peak_v > v_tol)
                if bad_vel.any():
                    _, j = np.argwhere(bad_vel)[0]
                    raise ValueError(f'{self.joint_names[j]} JTC 插值越过速度限位')

            dt1 = dt_arr[nz]
            for group, (joints, lower, step, mask) in self.active_workspace_groups().items():
                j0, j1 = joint_index[joints[0]], joint_index[joints[1]]
                if not commanded_mask[j0] and not commanded_mask[j1]:
                    continue
                o0, o1 = float(lower[0]), float(lower[1])
                h0, h1 = mask.shape
                x0, y0 = P_prev[nz, j0].copy(), P_prev[nz, j1].copy()
                x3, y3 = P[nz, j0], P[nz, j1]
                if len(x0):
                    if m_pos[j0] < lo[j0] and lo[j0] - m_pos[j0] <= HOLD_COMPLIANCE_RAD:
                        x0[0] = float(lo[j0])
                    elif m_pos[j0] > hi[j0] and m_pos[j0] - hi[j0] <= HOLD_COMPLIANCE_RAD:
                        x0[0] = float(hi[j0])
                    if m_pos[j1] < lo[j1] and lo[j1] - m_pos[j1] <= HOLD_COMPLIANCE_RAD:
                        y0[0] = float(lo[j1])
                    elif m_pos[j1] > hi[j1] and m_pos[j1] - hi[j1] <= HOLD_COMPLIANCE_RAD:
                        y0[0] = float(hi[j1])
                if linear:
                    bx = (x0, x0, x3, x3)
                    by = (y0, y0, y3, y3)
                elif has_accel:
                    bx = self._quintic_bezier_1d(
                        x0, V_prev[nz, j0], A_prev[nz, j0], x3, V[nz, j0], A[nz, j0], dt1)
                    by = self._quintic_bezier_1d(
                        y0, V_prev[nz, j1], A_prev[nz, j1], y3, V[nz, j1], A[nz, j1], dt1)
                else:
                    bx = (x0, x0 + dt1 * V_prev[nz, j0] / 3.0, x3 - dt1 * V[nz, j0] / 3.0, x3)
                    by = (y0, y0 + dt1 * V_prev[nz, j1] / 3.0, y3 - dt1 * V[nz, j1] / 3.0, y3)
                x_min = np.minimum.reduce(bx)
                x_max = np.maximum.reduce(bx)
                y_min = np.minimum.reduce(by)
                y_max = np.maximum.reduce(by)
                lo0 = np.floor((x_min - o0) / step + 1e-8).astype(int)
                hi0 = np.ceil((x_max - o0) / step - 1e-8).astype(int)
                lo1 = np.floor((y_min - o1) / step + 1e-8).astype(int)
                hi1 = np.ceil((y_max - o1) / step - 1e-8).astype(int)
                for k in range(len(dt1)):
                    pts_k = tuple((float(bx[m][k]), float(by[m][k])) for m in range(len(bx)))
                    if all(p == pts_k[0] for p in pts_k[1:]):
                        continue
                    if not (0 <= lo0[k] <= hi0[k] < h0 and 0 <= lo1[k] <= hi1[k] < h1
                            and mask[lo0[k]:hi0[k] + 1, lo1[k]:hi1[k] + 1].all()):
                        if not self._bezier_segment_valid(mask, o0, o1, step, *pts_k):
                            raise ValueError(f'{group} JTC 插值两轴组合超出 CAD 可动区域')
                    if has_accel and k == 0 and start_idx == 0:
                        c_pts = (
                            (float(x0[0]), float(y0[0])),
                            (float(x0[0] + dt1[0] * V_prev[nz, j0][0] / 3.0),
                             float(y0[0] + dt1[0] * V_prev[nz, j1][0] / 3.0)),
                            (float(x3[0] - dt1[0] * V[nz, j0][0] / 3.0),
                             float(y3[0] - dt1[0] * V[nz, j1][0] / 3.0)),
                            (float(x3[0]), float(y3[0])),
                        )
                        if not self._bezier_segment_valid(mask, o0, o1, step, *c_pts):
                            raise ValueError(f'{group} JTC 插值两轴组合超出 CAD 可动区域')

        # Authoritative full-body 200Hz self-collision verification on the final clamped/scaled
        # trajectory (including segment 0 align from measured -> P[0] and every loop segment),
        # using full measured body posture so uncontrolled subset joints never fall back to 0.0.
        # Static pairs (untouched by moving joints) are advisory because they cannot worsen.
        if self.collision_pusher is not None:
            full_base = {**self._last_measured_full, **{n: float(m_pos[j]) for j, n in enumerate(self.joint_names)}}
            verify_margin_m = (
                DEFAULT_L1_MARGIN_M
                if (_accept_floor is None or _accept_floor >= DEFAULT_L1_MARGIN_M)
                else float(_accept_floor) + 3e-4 - 1e-9
            )
            ok_col, worst_d, worst_seg, interior_worst_d, view_key, lever_radius = (
                self.collision_pusher.verify_trajectory_clearance_detailed(
                    m_pos,
                    m_vel,
                    P,
                    V,
                    A if has_accel else None,
                    times_ns.astype(np.float64) * 1e-9,
                    self.joint_names,
                    linear=linear,
                    base_pose=full_base,
                    require_full_state=True,
                    adaptive_subset=True,
                    min_margin_m=verify_margin_m,
                    sample_hz=200.0,
                    ignore_static=True,
                )
            )
            if not ok_col:
                if _collision_depth >= 3:
                    thresh_mm = max(0.0, (verify_margin_m - 3e-4) * 1000.0)
                    raise ValueError(
                        f'轨迹第 {worst_seg} 段存在自碰撞风险（最小间隙 {worst_d * 1000.0:.1f} mm < '
                        f'{thresh_mm:.1f} mm），已拒绝执行'
                    )
                if _collision_depth >= 2:
                    hold_pos = [float(min(hi[c], max(lo[c], m_pos[c]))) for c in col_idx]
                    m_vel_cmd = np.abs(m_vel[col_idx])
                    vl_cmd = np.maximum(vl[col_idx], 1e-6)
                    dp_cmd = np.abs(np.asarray(hold_pos, dtype=np.float64) - m_pos[col_idx])
                    if float(np.max(m_vel_cmd)) > 1e-6:
                        acc_coeff = 6.0 if has_accel else 4.0
                        dt_acc_s = float(np.max(acc_coeff * m_vel_cmd / (3.0 * vl_cmd)))
                        dt_pos_s = float(np.max(2.0 * dp_cmd / vl_cmd)) if float(np.max(dp_cmd)) > 1e-9 else 0.0
                        dt_brake_ns = int(math.ceil(max(0.05, dt_acc_s, dt_pos_s) * 10**9))
                        hold_pts = [
                            JointTrajectoryPoint(
                                positions=hold_pos,
                                velocities=[] if linear else [0.0] * len(names),
                                accelerations=[0.0] * len(names) if has_accel else [],
                                time_from_start=Duration(sec=dt_brake_ns // 10**9, nanosec=dt_brake_ns % 10**9),
                            )
                        ]
                        final_t_ns = max(int(times_ns[-1]), dt_brake_ns)
                        if final_t_ns > dt_brake_ns + 1_000_000:
                            hold_pts.append(
                                JointTrajectoryPoint(
                                    positions=hold_pos,
                                    velocities=[] if linear else [0.0] * len(names),
                                    accelerations=[0.0] * len(names) if has_accel else [],
                                    time_from_start=Duration(sec=final_t_ns // 10**9, nanosec=final_t_ns % 10**9),
                                )
                            )
                    else:
                        hold_t_ns = max(int(times_ns[-1]), int(round(RECOVERY_MIN_DURATION_S * 10**9)))
                        hold_pts = [
                            JointTrajectoryPoint(
                                positions=hold_pos,
                                velocities=[] if linear else [0.0] * len(names),
                                accelerations=[0.0] * len(names) if has_accel else [],
                                time_from_start=Duration(sec=hold_t_ns // 10**9, nanosec=hold_t_ns % 10**9),
                            )
                        ]
                    hold_msg = JointTrajectory(header=message.header, joint_names=names, points=hold_pts)
                    hold_note = '轨迹自碰撞风险已钳位保持当前安全位置'
                    prev_col = events.get('collision', '')
                    if not prev_col:
                        events['collision'] = hold_note
                    elif hold_note not in prev_col:
                        events['collision'] = f'{prev_col}；{hold_note}'
                    return self.joint_trajectory(
                        hold_msg,
                        measured,
                        now_ns,
                        linear=linear,
                        _clamp_events=events,
                        _collision_depth=3,
                        _accept_floor=_accept_floor,
                    )

                held_P, held_mask, floor, _ = self.collision_pusher.ratchet_hold_sequence(
                    P,
                    self.joint_names,
                    start=m_pos,
                    base_pose=full_base,
                    adaptive_subset=True,
                    min_margin_m=DEFAULT_L1_MARGIN_M,
                    check_joints=names,
                )
                # Account for tiny box-compliance nudges (<= HOLD_COMPLIANCE_RAD) when live m_pos
                # sits fractions of a milliradian outside [lo, hi] (e.g. gravity droop / encoder noise).
                m_pos_box = np.clip(m_pos, lo, hi)
                if np.any(m_pos_box != m_pos) and floor < DEFAULT_L1_MARGIN_M:
                    box_pose = {**full_base, **{n: float(m_pos_box[j]) for j, n in enumerate(self.joint_names)}}
                    d_box = self.collision_pusher.min_distance(box_pose, adaptive_subset=True)
                    if math.isfinite(d_box) and d_box > 0.001 and (floor - d_box) <= 0.001:
                        floor = min(floor, float(d_box))
                if start_idx > 0:
                    held_P[0] = m_pos
                    held_mask[0] = False
                V_next = V.copy()
                A_next = A.copy()
                zero_va_mask = held_mask.copy()
                if N > 1:
                    zero_va_mask[:-1] |= held_mask[1:]
                    zero_va_mask[1:] |= held_mask[:-1]
                if not held_mask.any():
                    if worst_seg <= 0:
                        if start_idx < N:
                            zero_va_mask[start_idx] = True
                    else:
                        s_lo = max(start_idx, min(N - 1, int(worst_seg) - 1))
                        s_hi = max(start_idx, min(N - 1, int(worst_seg)))
                        zero_va_mask[s_lo] = True
                        zero_va_mask[s_hi] = True
                        if _collision_depth >= 1:
                            hold_row = m_pos if s_lo == 0 else held_P[s_lo - 1].copy()
                            held_P[s_lo] = hold_row
                            held_P[s_hi] = hold_row
                if start_idx > 0:
                    zero_va_mask[0] = False
                if zero_va_mask.any():
                    V_next[zero_va_mask] = 0.0
                    if has_accel:
                        A_next[zero_va_mask] = 0.0

                held_cnt = int(held_mask.sum())
                if held_cnt > 0:
                    clamp_note = f'轨迹自碰撞风险路点已钳位保持（{held_cnt} 个）'
                elif floor < DEFAULT_L1_MARGIN_M:
                    clamp_note = '轨迹自碰撞缓冲层内已钳位保护'
                else:
                    clamp_note = '轨迹自碰撞插值过冲已钳位平滑'
                prev_col = events.get('collision', '')
                if not prev_col:
                    events['collision'] = clamp_note
                elif clamp_note not in prev_col:
                    events['collision'] = f'{prev_col}；{clamp_note}'

                pts_next = [
                    JointTrajectoryPoint(
                        positions=[float(held_P[i, c]) for c in col_idx],
                        velocities=[] if linear else [float(V_next[i, c]) for c in col_idx],
                        accelerations=[float(A_next[i, c]) for c in col_idx] if has_accel else [],
                        time_from_start=Duration(sec=int(times_ns[i]) // 10**9, nanosec=int(times_ns[i]) % 10**9),
                    )
                    for i in range(N)
                ]
                msg2 = JointTrajectory(header=message.header, joint_names=names, points=pts_next)
                return self.joint_trajectory(
                    msg2,
                    measured,
                    now_ns,
                    linear=linear,
                    _clamp_events=events,
                    _collision_depth=_collision_depth + 1,
                    _accept_floor=floor,
                )
            self.last_trajectory_collision_cert = {
                'interior_worst_d': float(interior_worst_d),
                'view_key': view_key,
                'lever_radius': dict(lever_radius),
                'full_pose': dict(full_base),
            }

        output = JointTrajectory(joint_names=self.joint_names)
        output.header.frame_id = message.header.frame_id
        P_list = P.tolist()
        V_list = [] if linear else V.tolist()
        A_list = A.tolist() if has_accel else []
        times_list = times_ns.tolist()
        output.points = [
            JointTrajectoryPoint(
                positions=P_list[i],
                velocities=[] if linear else V_list[i],
                accelerations=A_list[i] if has_accel else [],
                time_from_start=Duration(sec=t // 10**9, nanosec=t % 10**9),
            )
            for i, t in enumerate(times_list)
        ]
        self.last_clamp_notice = self._format_clamp_notice(events)
        return output

    def _interval(self, before, after, dt, *, linear=False, commanded=None,
                  before_accel=None, after_accel=None):
        # JTC 支持线性、三次 Hermite (P/V) 及五次样条 (P/V/A)；端点合法不足以保证段内合法。
        use_quintic = (not linear) and (before_accel is not None or after_accel is not None)
        for name in self.joint_names:
            p, q = before[name], after[name]
            if dt == 0:
                if abs(p.position - q.position) > 1e-7 or abs(p.velocity - q.velocity) > 1e-7:
                    raise ValueError('零时刻目标必须与实测 P/V 连续')
                continue
            lower, upper, velocity, _ = self.limits[name]
            if linear:
                eff_lo = p.position if (math.isfinite(p.position) and p.position < lower
                                        and lower - p.position <= HOLD_COMPLIANCE_RAD) else lower
                eff_hi = p.position if (math.isfinite(p.position) and p.position > upper
                                        and p.position - upper <= HOLD_COMPLIANCE_RAD) else upper
                if not eff_lo <= p.position <= eff_hi or not lower <= q.position <= upper:
                    raise ValueError(f'{name} 线性插值越过位置限位')
                speed = (q.position - p.position)/dt
                if not math.isfinite(speed) or abs(speed) > velocity+1e-7:
                    raise ValueError(f'{name} 线性插值越过速度限位')
                continue
            eff_lo = (max(lower - HOLD_COMPLIANCE_RAD, min(p.position, lower) - COMPLIANCE_BULGE_RAD)
                      if (math.isfinite(p.position)
                          and lower - HOLD_COMPLIANCE_RAD <= p.position <= lower + COMPLIANCE_BULGE_RAD)
                      else lower)
            eff_hi = (min(upper + HOLD_COMPLIANCE_RAD, max(p.position, upper) + COMPLIANCE_BULGE_RAD)
                      if (math.isfinite(p.position)
                          and upper - COMPLIANCE_BULGE_RAD <= p.position <= upper + HOLD_COMPLIANCE_RAD)
                      else upper)
            if not lower - 1e-7 <= q.position <= upper + 1e-7:
                raise ValueError(f'{name} JTC 插值越过位置限位')
            lo_tol, hi_tol = eff_lo - 1e-7, eff_hi + 1e-7
            v_tol = velocity + 1e-7
            if use_quintic:
                a0_v = float(before_accel.get(name, 0.0)) if before_accel else 0.0
                a1_v = float(after_accel.get(name, 0.0)) if after_accel else 0.0
                p0_arr = np.array([[p.position]], dtype=np.float64)
                p1_arr = np.array([[q.position]], dtype=np.float64)
                v0_arr = np.array([[p.velocity]], dtype=np.float64)
                v1_arr = np.array([[q.velocity]], dtype=np.float64)
                a0_arr = np.array([[a0_v]], dtype=np.float64)
                a1_arr = np.array([[a1_v]], dtype=np.float64)
                dt_arr = np.array([[float(dt)]], dtype=np.float64)
                if self._quintic_pos_overshoot(
                    p0_arr, v0_arr, a0_arr, p1_arr, v1_arr, a1_arr, dt_arr, lo_tol, hi_tol
                )[0, 0]:
                    raise ValueError(f'{name} JTC 插值越过位置限位')
                if float(self._quintic_peak_vel(
                    p0_arr, v0_arr, a0_arr, p1_arr, v1_arr, a1_arr, dt_arr
                )[0, 0]) > v_tol:
                    raise ValueError(f'{name} JTC 插值越过速度限位')
            a = 2*p.position - 2*q.position + dt*(p.velocity + q.velocity)
            b = -3*p.position + 3*q.position - dt*(2*p.velocity + q.velocity)
            c = dt*p.velocity
            position_times = [0., 1.]
            if abs(a) > 1e-14:
                discriminant = 4*b*b - 12*a*c
                if discriminant >= 0:
                    position_times.extend(((-2*b + math.sqrt(discriminant))/(6*a),
                                           (-2*b - math.sqrt(discriminant))/(6*a)))
            elif abs(b) > 1e-14:
                position_times.append(-c/(2*b))
            p0 = p.position
            for s in position_times:
                if 0 <= s <= 1:
                    pos = ((a*s + b)*s + c)*s + p0
                    if not lo_tol <= pos <= hi_tol:
                        raise ValueError(f'{name} JTC 插值越过位置限位')
            velocity_times = [0., 1.] + ([-b/(3*a)] if abs(a) > 1e-14 else [])
            for s in velocity_times:
                if 0 <= s <= 1:
                    if abs((3*a*s*s + 2*b*s + c)/dt) > v_tol:
                        raise ValueError(f'{name} JTC 插值越过速度限位')
        if dt > 0:
            self._workspace_interval(
                before, after, dt, linear=linear, commanded=commanded,
                before_accel=before_accel, after_accel=after_accel)
            if self.collision_pusher is not None:
                p0_arr = np.array([before[n].position for n in self.joint_names], dtype=np.float64)
                v0_arr = np.array([before[n].velocity for n in self.joint_names], dtype=np.float64)
                p1_arr = np.array([after[n].position for n in self.joint_names], dtype=np.float64)
                v1_arr = np.array([after[n].velocity for n in self.joint_names], dtype=np.float64)
                a0_arr = (
                    np.array([float(before_accel.get(n, 0.0)) if before_accel else 0.0 for n in self.joint_names], dtype=np.float64)
                    if use_quintic else None
                )
                a1_arr = (
                    np.array([float(after_accel.get(n, 0.0)) if after_accel else 0.0 for n in self.joint_names], dtype=np.float64)
                    if use_quintic else None
                )
                full_base = {**self._last_measured_full, **{n: float(before[n].position) for n in self.joint_names}}
                ok_col, worst_d = self.collision_pusher.verify_segment_clearance(
                    p0_arr, v0_arr, a0_arr, p1_arr, v1_arr, a1_arr,
                    float(dt), self.joint_names, linear=linear,
                    base_pose=full_base, require_full_state=True,
                    adaptive_subset=True, allow_escape_recovery=True,
                    sample_hz=200.0,
                )
                if ok_col and use_quintic:
                    # Conservative cubic fallback check matching joint_trajectory() segment-0 guard.
                    ok_col, worst_d = self.collision_pusher.verify_segment_clearance(
                        p0_arr, v0_arr, None, p1_arr, v1_arr, None,
                        float(dt), self.joint_names, linear=False,
                        base_pose=full_base, require_full_state=True,
                        adaptive_subset=True, allow_escape_recovery=True,
                        sample_hz=200.0,
                    )
                if not ok_col:
                    raise ValueError(
                        f'轨迹首段对齐存在自碰撞风险（最小间隙 {worst_d * 1000.0:.1f} mm < '
                        f'{DEFAULT_L1_MARGIN_M * 1000.0:.0f} mm），已拒绝执行'
                    )

    def _workspace_interval(self, before, after, dt, *, linear, commanded=None,
                            before_accel=None, after_accel=None):
        use_quintic = (not linear) and (before_accel is not None or after_accel is not None)
        for group, (joints, lower, step, mask) in self.active_workspace_groups().items():
            if commanded is not None and not any(name in commanded for name in joints):
                continue
            j0, j1 = joints
            o0, o1 = float(lower[0]), float(lower[1])
            start = (before[j0].position, before[j1].position)
            end = (after[j0].position, after[j1].position)
            if use_quintic:
                a0_0 = float(before_accel.get(j0, 0.0)) if before_accel else 0.0
                a0_1 = float(before_accel.get(j1, 0.0)) if before_accel else 0.0
                a1_0 = float(after_accel.get(j0, 0.0)) if after_accel else 0.0
                a1_1 = float(after_accel.get(j1, 0.0)) if after_accel else 0.0
                bx = self._quintic_bezier_1d(
                    before[j0].position, before[j0].velocity, a0_0,
                    after[j0].position, after[j0].velocity, a1_0, dt)
                by = self._quintic_bezier_1d(
                    before[j1].position, before[j1].velocity, a0_1,
                    after[j1].position, after[j1].velocity, a1_1, dt)
                q_pts = tuple((float(bx[m]), float(by[m])) for m in range(6))
                if not all(p == q_pts[0] for p in q_pts[1:]):
                    if not self._bezier_segment_valid(mask, o0, o1, step, *q_pts):
                        raise ValueError(f'{group} JTC 插值两轴组合超出 CAD 可动区域')
            control_start = start if linear else (
                before[j0].position + dt * before[j0].velocity / 3,
                before[j1].position + dt * before[j1].velocity / 3)
            control_end = end if linear else (
                after[j0].position - dt * after[j0].velocity / 3,
                after[j1].position - dt * after[j1].velocity / 3)
            if start == end == control_start == control_end:
                continue
            if not self._bezier_segment_valid(mask, o0, o1, step, start, control_start, control_end, end):
                raise ValueError(f'{group} JTC 插值两轴组合超出 CAD 可动区域')


@dataclass
class MotorPlan:
    trajectory_id: int
    target_ids: list
    sync_time_ns: int
    points: list = field(default_factory=list)

