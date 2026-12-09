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
from builtin_interfaces.msg import Duration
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
    analyze_gravity_subset, disabled_config_metadata,
    gravity_excluded_metadata, gravity_ignored_joints, resolve_gravity_urdf,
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
COMPLIANCE_BULGE_RAD = 0.002  # 三次 Hermite 首段因实测初速度产生的轻微减速凸起容差。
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
        if (not self.joint_names or not 0 < len(self.ids) <= 48
                or len(self.names_by_id) != len(self.ids)
                or any(not 1 <= value <= 64 for value in self.ids.values())):
            raise ValueError('模型 motor_id 必须唯一、位于 1..64 且最多 48 台')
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
        self.last_clamp_notice = ''

    @staticmethod
    def _new_clamp_events():
        return {'pos': set(), 'vel': set(), 'eff': set(), 'coupled': set(), 'time_scale': 1.0}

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
        if events['vel']:
            parts.append(f"速度已钳位（{_summarize(events['vel'])}）")
        if events['eff']:
            parts.append(f"力矩已钳位（{_summarize(events['eff'])}）")
        if events['time_scale'] > 1.0 + 1e-6:
            parts.append(f"轨迹已按速度限位降至 {100.0 / events['time_scale']:.1f}%")
        return '；'.join(parts)

    @staticmethod
    def _bezier_segment_valid(mask, o0, o1, step, c0, c1, c2, c3):
        h0, h1 = mask.shape
        pending = [((c0, c1, c2, c3), 0)]
        while pending:
            controls, depth = pending.pop()
            p0, p1, p2, p3 = controls
            bx_min = min(p0[0], p1[0], p2[0], p3[0])
            bx_max = max(p0[0], p1[0], p2[0], p3[0])
            by_min = min(p0[1], p1[1], p2[1], p3[1])
            by_max = max(p0[1], p1[1], p2[1], p3[1])
            blo0 = math.floor((bx_min - o0) / step + 1e-8)
            bhi0 = math.ceil((bx_max - o0) / step - 1e-8)
            blo1 = math.floor((by_min - o1) / step + 1e-8)
            bhi1 = math.ceil((by_max - o1) / step - 1e-8)
            if (0 <= blo0 <= bhi0 < h0 and 0 <= blo1 <= bhi1 < h1
                    and mask[blo0:bhi0 + 1, blo1:bhi1 + 1].all()):
                continue
            if depth == 12:
                return False
            m01x, m01y = (p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5
            m12x, m12y = (p1[0] + p2[0]) * 0.5, (p1[1] + p2[1]) * 0.5
            m23x, m23y = (p2[0] + p3[0]) * 0.5, (p2[1] + p3[1]) * 0.5
            q01x, q01y = (m01x + m12x) * 0.5, (m01y + m12y) * 0.5
            q12x, q12y = (m12x + m23x) * 0.5, (m12y + m23y) * 0.5
            mid = ((q01x + q12x) * 0.5, (q01y + q12y) * 0.5)
            pending.append(((mid, (q12x, q12y), (m23x, m23y), p3), depth + 1))
            pending.append(((p0, (m01x, m01y), (q01x, q01y), mid), depth + 1))
        return True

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

    def feedback(self, message, now_ns):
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
        if not 0 < len(message.targets) <= 48:
            raise ValueError('手动快照数量无效')
        events = self._new_clamp_events()
        values = self._complete(self._motors(message.targets, measured), measured, clamp_events=events)
        self.last_clamp_notice = self._format_clamp_notice(events)
        return [getattr(values[name], channel) for name in self.joint_names for channel in CHANNELS]

    def joint_target(self, message, measured, now_ns, previous=None, *, commanded=None):
        fresh(stamp_ns(message.header.stamp), now_ns)
        names = list(message.name)
        if (not names or len(names) != len(set(names)) or not set(names).issubset(self.joint_names)
                or len(message.position) != len(names) or message.velocity or message.effort):
            raise ValueError('连续目标必须为模型内唯一关节及完整位置，不接受速度/力矩')
        targets = dict(previous or {})
        targets.update({name: Axis(value) for name, value in zip(names, message.position)})
        events = self._new_clamp_events()
        values = self._complete(targets, measured, commanded=commanded, clamp_events=events)
        self.last_clamp_notice = self._format_clamp_notice(events)
        output = JointState(name=self.joint_names, position=[values[n].position for n in self.joint_names])
        output.header.stamp = message.header.stamp
        return output

    def joint_trajectory(self, message, measured, now_ns, *, linear=False, _clamp_events=None):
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
        times_ns = np.empty(N, dtype=np.int64)
        expected_len = len(names)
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
            if point.accelerations:
                raise ValueError('当前 P/V 轨迹入口不支持 acceleration')
            if any(not math.isfinite(e) or e != 0 for e in point.effort):
                raise ValueError('JTC 仅占 P/V；轨迹非零 effort 无执行接口，请使用手动 P/V/E')
            times_ns[index] = t
            previous = t
            P[index, col_idx] = point.positions
            if point.velocities:
                V[index, col_idx] = point.velocities

        lo = np.array([self.limits[n][0] for n in self.joint_names], dtype=np.float64)
        hi = np.array([self.limits[n][1] for n in self.joint_names], dtype=np.float64)
        vl = np.array([self.limits[n][2] for n in self.joint_names], dtype=np.float64)

        if not np.isfinite(P).all():
            i, j = np.argwhere(~np.isfinite(P))[0]
            raise ValueError(f'{self.joint_names[j]} 目标非有限或超过 URDF P/V/E 限位')
        if not np.isfinite(V).all():
            i, j = np.argwhere(~np.isfinite(V))[0]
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

        # 路点钳位/投影或原切线导致 Hermite 过冲时，重算单调切线以消除过冲。
        if not linear and start_idx < N:
            monotone_joints = {j for j in range(J) if pos_clamped[j]}
            if monotone_joints:
                self._recompute_monotone_velocities(times_ns, P, V, m_pos, start_idx, sorted(monotone_joints))

            P_prev_chk = np.vstack([m_pos[None, :], P[:-1]])
            V_prev_chk = np.vstack([m_vel[None, :], V[:-1]])
            dt_chk = np.diff(np.concatenate(([0], times_ns))) / 1e9
            nz_chk = dt_chk > 0
            if nz_chk.any():
                p0, p1 = P_prev_chk[nz_chk], P[nz_chk]
                v0, v1 = V_prev_chk[nz_chk], V[nz_chk]
                dt = dt_chk[nz_chk, None]
                a = 2.0 * p0 - 2.0 * p1 + dt * (v0 + v1)
                b = -3.0 * p0 + 3.0 * p1 - dt * (2.0 * v0 + v1)
                c = dt * v0
                lo_tol, hi_tol = lo - 1e-7, hi + 1e-7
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
                extra_mono = [
                    j for j in range(J)
                    if commanded_mask[j] and j not in monotone_joints and overshoot[:, j].any()
                ]
                if extra_mono:
                    self._recompute_monotone_velocities(times_ns, P, V, m_pos, start_idx, extra_mono)
                    monotone_joints.update(extra_mono)
                    for j in extra_mono:
                        events['vel'].add(self.joint_names[j])

                # 耦合组若因 Hermite 切线外凸超出 CAD 掩码，先尝试单调切线，仍外凸则对指令段切线置零退回直线。
                for group_name, (joints, lower, step, mask) in self.active_workspace_groups().items():
                    j0, j1 = joint_index[joints[0]], joint_index[joints[1]]
                    if not commanded_mask[j0] and not commanded_mask[j1]:
                        continue
                    moving = (P[:, j0] != m_pos[j0]) | (P[:, j1] != m_pos[j1]) | (V[:, j0] != 0.0) | (V[:, j1] != 0.0)
                    if not moving.any():
                        continue
                    o0, o1 = float(lower[0]), float(lower[1])
                    dt1 = dt_chk[nz_chk]
                    def _group_bezier_ok():
                        x0, y0 = P_prev_chk[nz_chk, j0], P_prev_chk[nz_chk, j1]
                        x3, y3 = P[nz_chk, j0], P[nz_chk, j1]
                        x1 = x0 + dt1 * V_prev_chk[nz_chk, j0] / 3.0
                        y1 = y0 + dt1 * V_prev_chk[nz_chk, j1] / 3.0
                        x2 = x3 - dt1 * V[nz_chk, j0] / 3.0
                        y2 = y3 - dt1 * V[nz_chk, j1] / 3.0
                        for k in range(len(dt1)):
                            if x0[k] == x3[k] == x1[k] == x2[k] and y0[k] == y3[k] == y1[k] == y2[k]:
                                continue
                            if not self._bezier_segment_valid(
                                mask, o0, o1, step,
                                (float(x0[k]), float(y0[k])), (float(x1[k]), float(y1[k])),
                                (float(x2[k]), float(y2[k])), (float(x3[k]), float(y3[k])),
                            ):
                                return False
                        return True
                    if not _group_bezier_ok():
                        todo = [j for j in (j0, j1) if j not in monotone_joints]
                        if todo:
                            self._recompute_monotone_velocities(times_ns, P, V, m_pos, start_idx, todo)
                            monotone_joints.update(todo)
                            V_prev_chk = np.vstack([m_vel[None, :], V[:-1]])
                        if not _group_bezier_ok():
                            V[start_idx:, j0] = 0.0
                            V[start_idx:, j1] = 0.0
                            V_prev_chk = np.vstack([m_vel[None, :], V[:-1]])
                            events['coupled'].add(group_name)

        # 速度超限时按最大超速比全局等比拉长轨迹时间，保持各关节同步。
        for _ in range(3):
            P_prev_v = np.vstack([m_pos[None, :], P[:-1]])
            V_prev_v = np.vstack([m_vel[None, :], V[:-1]])
            dt_ns = np.diff(np.concatenate(([0], times_ns)))
            nz_v = dt_ns > 0
            if not nz_v.any():
                break
            p0, p1 = P_prev_v[nz_v], P[nz_v]
            v0, v1 = V_prev_v[nz_v], V[nz_v]
            dt = (dt_ns[nz_v] / 1e9)[:, None]
            if linear:
                peak_vel = np.abs((p1 - p0) / dt)
            else:
                a = 2.0 * p0 - 2.0 * p1 + dt * (v0 + v1)
                b = -3.0 * p0 + 3.0 * p1 - dt * (2.0 * v0 + v1)
                c = dt * v0
                peak_vel = np.maximum(np.abs(v0), np.abs(v1))
                has_a = np.abs(a) > 1e-14
                sv = -b / np.where(has_a, 3.0 * a, 1.0)
                in_seg_v = has_a & (sv >= 0.0) & (sv <= 1.0)
                if in_seg_v.any():
                    vel_sv = np.abs((3.0 * a * sv * sv + 2.0 * b * sv + c) / dt)
                    peak_vel = np.maximum(peak_vel, np.where(in_seg_v, vel_sv, 0.0))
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
            events['time_scale'] *= scale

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

        P_prev = np.vstack([m_pos[None, :], P[:-1]])
        V_prev = np.vstack([m_vel[None, :], V[:-1]])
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
            else:
                a = 2.0 * p0 - 2.0 * p1 + dt * (v0 + v1)
                b = -3.0 * p0 + 3.0 * p1 - dt * (2.0 * v0 + v1)
                c = dt * v0
                lo_tol, hi_tol = seg_lo - 1e-7, seg_hi + 1e-7
                bad_pos = (p0 < lo_tol) | (p0 > hi_tol) | (p1 < lo - 1e-7) | (p1 > hi + 1e-7)
                has_a = np.abs(a) > 1e-14
                disc = 4.0 * b * b - 12.0 * a * c
                has_roots = has_a & (disc >= 0.0)
                sqrt_disc = np.sqrt(np.where(has_roots, disc, 0.0))
                denom_a = np.where(has_a, 6.0 * a, 1.0)
                for s in ((-2.0 * b + sqrt_disc) / denom_a, (-2.0 * b - sqrt_disc) / denom_a):
                    in_seg = has_roots & (s >= 0.0) & (s <= 1.0)
                    if in_seg.any():
                        pos_s = ((a * s + b) * s + c) * s + p0
                        bad_pos |= in_seg & ((pos_s < lo_tol) | (pos_s > hi_tol))
                has_b = (~has_a) & (np.abs(b) > 1e-14)
                sb = -c / np.where(has_b, 2.0 * b, 1.0)
                in_seg_b = has_b & (sb >= 0.0) & (sb <= 1.0)
                if in_seg_b.any():
                    pos_sb = ((a * sb + b) * sb + c) * sb + p0
                    bad_pos |= in_seg_b & ((pos_sb < lo_tol) | (pos_sb > hi_tol))
                if bad_pos.any():
                    _, j = np.argwhere(bad_pos)[0]
                    raise ValueError(f'{self.joint_names[j]} JTC 插值越过位置限位')

                v_tol = vl + 1e-7
                bad_vel = (np.abs(v0) > v_tol) | (np.abs(v1) > v_tol)
                sv = -b / np.where(has_a, 3.0 * a, 1.0)
                in_seg_v = has_a & (sv >= 0.0) & (sv <= 1.0)
                if in_seg_v.any():
                    vel_sv = np.abs((3.0 * a * sv * sv + 2.0 * b * sv + c) / dt)
                    bad_vel |= in_seg_v & (vel_sv > v_tol)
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
                    x1, y1, x2, y2 = x0, y0, x3, y3
                else:
                    x1 = x0 + dt1 * V_prev[nz, j0] / 3.0
                    y1 = y0 + dt1 * V_prev[nz, j1] / 3.0
                    x2 = x3 - dt1 * V[nz, j0] / 3.0
                    y2 = y3 - dt1 * V[nz, j1] / 3.0
                x_min = np.minimum(np.minimum(x0, x1), np.minimum(x2, x3))
                x_max = np.maximum(np.maximum(x0, x1), np.maximum(x2, x3))
                y_min = np.minimum(np.minimum(y0, y1), np.minimum(y2, y3))
                y_max = np.maximum(np.maximum(y0, y1), np.maximum(y2, y3))
                lo0 = np.floor((x_min - o0) / step + 1e-8).astype(int)
                hi0 = np.ceil((x_max - o0) / step - 1e-8).astype(int)
                lo1 = np.floor((y_min - o1) / step + 1e-8).astype(int)
                hi1 = np.ceil((y_max - o1) / step - 1e-8).astype(int)
                for k in range(len(dt1)):
                    if (x0[k] == x3[k] == x1[k] == x2[k]
                            and y0[k] == y3[k] == y1[k] == y2[k]):
                        continue
                    if (0 <= lo0[k] <= hi0[k] < h0 and 0 <= lo1[k] <= hi1[k] < h1
                            and mask[lo0[k]:hi0[k] + 1, lo1[k]:hi1[k] + 1].all()):
                        continue
                    pending = [(((float(x0[k]), float(y0[k])), (float(x1[k]), float(y1[k])),
                                 (float(x2[k]), float(y2[k])), (float(x3[k]), float(y3[k]))), 0)]
                    while pending:
                        controls, depth = pending.pop()
                        c0, c1, c2, c3 = controls
                        bx_min = min(c0[0], c1[0], c2[0], c3[0])
                        bx_max = max(c0[0], c1[0], c2[0], c3[0])
                        by_min = min(c0[1], c1[1], c2[1], c3[1])
                        by_max = max(c0[1], c1[1], c2[1], c3[1])
                        blo0 = math.floor((bx_min - o0) / step + 1e-8)
                        bhi0 = math.ceil((bx_max - o0) / step - 1e-8)
                        blo1 = math.floor((by_min - o1) / step + 1e-8)
                        bhi1 = math.ceil((by_max - o1) / step - 1e-8)
                        if (0 <= blo0 <= bhi0 < h0 and 0 <= blo1 <= bhi1 < h1
                                and mask[blo0:bhi0 + 1, blo1:bhi1 + 1].all()):
                            continue
                        if depth == 12:
                            raise ValueError(f'{group} JTC 插值两轴组合超出 CAD 可动区域')
                        m01x, m01y = (c0[0] + c1[0]) * 0.5, (c0[1] + c1[1]) * 0.5
                        m12x, m12y = (c1[0] + c2[0]) * 0.5, (c1[1] + c2[1]) * 0.5
                        m23x, m23y = (c2[0] + c3[0]) * 0.5, (c2[1] + c3[1]) * 0.5
                        q01x, q01y = (m01x + m12x) * 0.5, (m01y + m12y) * 0.5
                        q12x, q12y = (m12x + m23x) * 0.5, (m12y + m23y) * 0.5
                        mid = ((q01x + q12x) * 0.5, (q01y + q12y) * 0.5)
                        pending.append(((mid, (q12x, q12y), (m23x, m23y), c3), depth + 1))
                        pending.append(((c0, (m01x, m01y), (q01x, q01y), mid), depth + 1))

        output = JointTrajectory(joint_names=self.joint_names)
        output.header.frame_id = message.header.frame_id
        P_list = P.tolist()
        V_list = [] if linear else V.tolist()
        times_list = times_ns.tolist()
        output.points = [
            JointTrajectoryPoint(
                positions=P_list[i],
                velocities=[] if linear else V_list[i],
                time_from_start=Duration(sec=t // 10**9, nanosec=t % 10**9),
            )
            for i, t in enumerate(times_list)
        ]
        self.last_clamp_notice = self._format_clamp_notice(events)
        return output

    def _interval(self, before, after, dt, *, linear=False, commanded=None):
        # JTC P/V 使用三次 Hermite；端点合法还不足以保证段内位置/速度合法。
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
            lo_tol, hi_tol = eff_lo - 1e-7, eff_hi + 1e-7
            p0 = p.position
            for s in position_times:
                if 0 <= s <= 1:
                    pos = ((a*s + b)*s + c)*s + p0
                    if not lo_tol <= pos <= hi_tol:
                        raise ValueError(f'{name} JTC 插值越过位置限位')
            velocity_times = [0., 1.] + ([-b/(3*a)] if abs(a) > 1e-14 else [])
            v_tol = velocity + 1e-7
            for s in velocity_times:
                if 0 <= s <= 1:
                    if abs((3*a*s*s + 2*b*s + c)/dt) > v_tol:
                        raise ValueError(f'{name} JTC 插值越过速度限位')
        if dt > 0:
            self._workspace_interval(before, after, dt, linear=linear, commanded=commanded)

    def _workspace_interval(self, before, after, dt, *, linear, commanded=None):
        for group, (joints, lower, step, mask) in self.active_workspace_groups().items():
            if commanded is not None and not any(name in commanded for name in joints):
                continue
            j0, j1 = joints
            o0, o1 = float(lower[0]), float(lower[1])
            h0, h1 = mask.shape
            start = (before[j0].position, before[j1].position)
            end = (after[j0].position, after[j1].position)
            control_start = start if linear else (
                before[j0].position + dt * before[j0].velocity / 3,
                before[j1].position + dt * before[j1].velocity / 3)
            control_end = end if linear else (
                after[j0].position - dt * after[j0].velocity / 3,
                after[j1].position - dt * after[j1].velocity / 3)
            if start == end == control_start == control_end:
                continue
            # Hermite 转 Bezier 后，控制点的包围框包含整段曲线。
            # 仅当框内全部网格有效才放行，二分收紧框，无法证明合法则拒绝。
            pending = [((start, control_start, control_end, end), 0)]
            while pending:
                controls, depth = pending.pop()
                c0, c1, c2, c3 = controls
                x_min = min(c0[0], c1[0], c2[0], c3[0])
                x_max = max(c0[0], c1[0], c2[0], c3[0])
                y_min = min(c0[1], c1[1], c2[1], c3[1])
                y_max = max(c0[1], c1[1], c2[1], c3[1])
                lo0 = math.floor((x_min - o0) / step + 1e-8)
                hi0 = math.ceil((x_max - o0) / step - 1e-8)
                lo1 = math.floor((y_min - o1) / step + 1e-8)
                hi1 = math.ceil((y_max - o1) / step - 1e-8)
                if (0 <= lo0 <= hi0 < h0 and 0 <= lo1 <= hi1 < h1
                        and mask[lo0:hi0 + 1, lo1:hi1 + 1].all()):
                    continue
                if depth == 12:
                    raise ValueError(f'{group} JTC 插值两轴组合超出 CAD 可动区域')
                m01x, m01y = (c0[0] + c1[0]) * 0.5, (c0[1] + c1[1]) * 0.5
                m12x, m12y = (c1[0] + c2[0]) * 0.5, (c1[1] + c2[1]) * 0.5
                m23x, m23y = (c2[0] + c3[0]) * 0.5, (c2[1] + c3[1]) * 0.5
                q01x, q01y = (m01x + m12x) * 0.5, (m01y + m12y) * 0.5
                q12x, q12y = (m12x + m23x) * 0.5, (m12y + m23y) * 0.5
                rx, ry = (q01x + q12x) * 0.5, (q01y + q12y) * 0.5
                mid = (rx, ry)
                pending.append(((mid, (q12x, q12y), (m23x, m23y), c3), depth + 1))
                pending.append(((c0, (m01x, m01y), (q01x, q01y), mid), depth + 1))

    def motor_trajectory(self, plan, measured, now_ns, *, linear=False):
        fresh(plan.sync_time_ns, now_ns)
        events = self._new_clamp_events()
        message = JointTrajectory(joint_names=self.joint_names)
        frames = {}
        for point in plan.points:
            frames.setdefault(point.time_from_start_ms, []).append(point)
        times = list(frames)
        if (any(not 0 <= t <= 0xFFFFFFFF for t in times)
                or any(b <= a for a, b in zip(times, times[1:]))):
            raise ValueError('轨迹时间必须非负、严格递增且可由状态毫秒表示')
        for t, points in frames.items():
            if any(not math.isfinite(p.velocity) for p in points):
                raise ValueError('轨迹诊断速度包含非有限值')
            # MotorTrajectory 的 velocity 仅诊断；先映射位置，再在关节空间生成切矢。
            targets = [MotorCommandTarget(motor_id=p.motor_id, position=p.position,
                                         velocity=0., effort=p.effort) for p in points]
            values = self._complete(self._motors(targets), measured, clamp_events=events)
            message.points.append(JointTrajectoryPoint(
                positions=[values[n].position for n in self.joint_names],
                velocities=[values[n].velocity for n in self.joint_names],
                effort=[values[n].effort for n in self.joint_names],
                time_from_start=Duration(sec=t // 1000, nanosec=t % 1000 * 10**6)))
        if linear:
            return self.joint_trajectory(message, measured, now_ns, linear=True, _clamp_events=events)
        for index in range(1, len(message.points) - 1):
            before, point, after = message.points[index-1:index+2]
            dt0, dt1 = (times[index] - times[index-1])/1000., (times[index+1] - times[index])/1000.
            w1, w2 = 2*dt1 + dt0, dt1 + 2*dt0
            for joint in range(len(self.joint_names)):
                d0 = (point.positions[joint] - before.positions[joint])/dt0
                d1 = (after.positions[joint] - point.positions[joint])/dt1
                if not math.isfinite(d0) or not math.isfinite(d1):
                    raise ValueError('轨迹差分速度非有限')
                if d0*d1 > 0.:
                    limit = 3*min(abs(d0), abs(d1))
                    point.velocities[joint] = max(-limit, min(limit, (w1+w2)/(w1/d0+w2/d1)))
        return self.joint_trajectory(message, measured, now_ns, _clamp_events=events)


@dataclass
class MotorPlan:
    trajectory_id: int
    target_ids: list
    sync_time_ns: int
    points: list = field(default_factory=list)

