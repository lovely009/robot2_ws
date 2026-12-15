"""工作台控制模式、重力补偿与刚度策略切换混入类。"""
import json
import math
import time

from firmware_msgs.msg import MotorPolicyTarget
from firmware_msgs.srv import SubmitPolicy
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from robot_transmission import Axis
from sensor_msgs.msg import JointState

from .trajectory_planner import (
    CERB_KP_MAX,
    GRAVITY_KD_SCALE,
    POLICY_RETRY_DELAY_S,
    POLICY_RETRY_MAX,
    VAXOR_KP_MAX,
    VAXOR_KP_TO_WIRE,
)


def _default_spring_cap(mapping, mid):
    gains = getattr(mapping, 'policy_defaults', {}).get(mid) or {}
    raw = gains.get('max_spring_torque_nm')
    if type(raw) in (int, float) and math.isfinite(raw) and raw > 0.0:
        return float(raw)
    return MotorPolicyTarget.SPRING_TORQUE_UNLIMITED


class _ControlModeMixin:
    """封装标准姿态回正、使能保持、重力补偿入口与刚度策略切换。"""

    def _parse_return_mode(self, raw_json):
        if not isinstance(raw_json, str) or not raw_json.strip():
            raise ValueError('return_mode_json 必须为非空 JSON 字符串')
        try:
            doc = json.loads(raw_json)
        except json.JSONDecodeError as error:
            raise ValueError(f'return_mode_json 格式无效: {error}') from error
        if not isinstance(doc, dict):
            raise ValueError('return_mode_json 必须为 JSON 对象')
        enabled = doc.get('enabled')
        if type(enabled) is not bool:
            raise ValueError('return_mode.enabled 必须为布尔值')
        def _num(key, lo, hi, *, inclusive_lo=True):
            val = doc.get(key)
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                raise ValueError(f'return_mode.{key} 必须为有限数值')
            fval = float(val)
            if (fval < lo if inclusive_lo else fval <= lo) or fval > hi:
                op = '>=' if inclusive_lo else '>'
                raise ValueError(f'return_mode.{key} 必须满足 {op} {lo} 且 <= {hi}')
            return fval
        max_error_deg = _num('max_error_deg', 0.0, 180.0, inclusive_lo=False)
        max_return_torque_nm = _num('max_return_torque_nm', 0.0, 1000.0)
        kd_scale = _num('kd_scale', 0.0, 1.0)
        raw_groups = doc.get('locked_groups', [])
        if not isinstance(raw_groups, list):
            raise ValueError('return_mode.locked_groups 必须为传动组名数组')
        locked_groups = []
        seen_groups = set()
        for g in raw_groups:
            if not isinstance(g, str) or g not in self.mapping.group_by_name:
                raise ValueError(f'return_mode.locked_groups 包含未知传动组: {g}')
            if g not in seen_groups:
                seen_groups.add(g)
                locked_groups.append(g)
        auto_locked = getattr(self.mapping, 'gravity_excluded_group_names', None)
        if auto_locked is None:
            auto_locked = getattr(self.mapping, 'coupled_group_names', ())
        for g in auto_locked:
            if g not in seen_groups:
                seen_groups.add(g)
                locked_groups.append(g)
        raw_angles = doc.get('standard_angles_rad', {})
        if not isinstance(raw_angles, dict):
            raise ValueError('return_mode.standard_angles_rad 必须为关节角度映射')
        unknown = set(raw_angles) - set(self.mapping.joint_names)
        if unknown:
            raise ValueError(f'return_mode.standard_angles_rad 包含未知关节: {sorted(unknown)[0]}')
        angles = {}
        for name in self.mapping.joint_names:
            val = raw_angles.get(name, 0.0)
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val):
                raise ValueError(f'return_mode.standard_angles_rad.{name} 必须为有限数值')
            angles[name] = float(val)
        if enabled:
            if self._connected_clients == 0 or self._stopping:
                raise ValueError('客户端归零或正在停止，无法开启标准姿态回正')
            if not self._controllers_ready:
                raise ValueError('主机控制器未就绪，无法开启标准姿态回正')
            if not self._policy_enabled_ids:
                raise ValueError('请先开启整机使能')
            if self._gravity_enabled is not True:
                raise ValueError('请先开启重力补偿')
            measured = self._measured()
            msg = JointState(name=list(angles), position=list(angles.values()))
            msg.header.stamp = self.get_clock().now().to_msg()
            follow_active = (
                getattr(self, '_mode', '') in ('follow', 'return')
                or 'follow_controller' in getattr(self, '_active', ())
            )
            self.mapping.joint_target(
                msg, measured, self.get_clock().now().nanoseconds,
                reset_guard=not follow_active, dry_run=True)
        return {
            'enabled': enabled,
            'max_error_deg': max_error_deg,
            'max_return_torque_nm': max_return_torque_nm,
            'kd_scale': kd_scale,
            'locked_groups': locked_groups,
            'standard_angles_rad': angles,
        }

    def _turn_off_gravity_param(self):
        if not self._set_gravity_params.service_is_ready():
            return
        if self._gravity_param_future is not None and not self._gravity_param_future.done():
            return
        request = SetParametersAtomically.Request(parameters=[
            Parameter('enabled', value=False).to_parameter_msg(),
            Parameter('effort_gain', value=0.0).to_parameter_msg(),
        ])
        future = self._set_gravity_params.call_async(request)
        self._gravity_param_future = future
        def done(fut):
            if self._gravity_param_future is fut:
                self._gravity_param_future = None
            try:
                if fut.result().result.successful:
                    self._poll_gravity_params()
            except Exception:
                pass
        future.add_done_callback(self._locked(done))

    def _can_enter_gravity(self, *, ignore_mode=False):
        if (self._gravity_enabled is not True or not self._controllers_ready
                or self._stopping or (not ignore_mode and self._busy)
                or self._connected_clients == 0):
            return False
        if (self._motor_session_id <= 0
                or time.monotonic() - self._motor_state_received > 1.0
                or not self._policy_enabled_ids):
            return False
        if (not self._list.service_is_ready() or not self._switch.service_is_ready()
                or not self._submit_policy.service_is_ready()):
            return False
        try:
            self._measured()
        except ValueError:
            return False
        return True

    def _can_enter_enable_hold(self):
        if (self._gravity_enabled is True or not self._controllers_ready
                or self._stopping or self._busy or self._connected_clients == 0):
            return False
        if (self._motor_session_id <= 0
                or time.monotonic() - self._motor_state_received > 1.0
                or not self._policy_enabled_ids):
            return False
        if not self._list.service_is_ready() or not self._switch.service_is_ready():
            return False
        try:
            self._measured()
        except ValueError:
            return False
        return True

    def _enter_enable_hold(self, *, reason='整机使能位置保持中', reset_follow=False):
        def build(measured, now, *, dry_run=False):
            msg = JointState(
                name=list(self.mapping.joint_names),
                position=[measured[n].position for n in self.mapping.joint_names],
            )
            msg.header.stamp = self.get_clock().now().to_msg()
            follow_active = (
                not reset_follow
                and (
                    getattr(self, '_mode', '') in ('follow', 'return')
                    or 'follow_controller' in getattr(self, '_active', ())
                )
            )
            output = self.mapping.joint_target(
                msg, measured, now, commanded=set(),
                reset_guard=not follow_active, dry_run=dry_run)
            if not dry_run:
                self._follow_targets = {
                    name: Axis(value) for name, value in zip(output.name, output.position)
                }
                self._follow_commanded = set()
            return output
        self._enable_hold = True
        self._enable_hold_reason = reason
        if not self._submit('follow', build, reset_follow=reset_follow):
            self._clear_follow()
            return False
        self._reason = reason
        return True

    def _exit_gravity_to_hold(self, reason='已关闭重力补偿'):
        prev_mode = self._mode
        self._clear_return_mode_state()
        if self._can_enter_enable_hold():
            if self._enter_enable_hold(
                reason=f'{reason}，当前位置保持中',
                reset_follow=(prev_mode == 'return'),
            ):
                return
            self.get_logger().warning(f'{reason}后切入位置保持失败，退回释放保持')
        self._release_hold(reason)

    def _try_enter_idle_mode(self):
        if self._busy or self._stopping or self._reject:
            return
        if (self._mode == 'stopped' or (self._mode == 'follow' and self._enable_hold)) \
                and self._can_enter_gravity():
            self._pending_enable_hold = False
            self._enter_gravity('零重力模式')
        elif self._mode == 'stopped' and self._pending_enable_hold and self._can_enter_enable_hold():
            self._pending_enable_hold = False
            self._enter_enable_hold()

    def _set_gravity_locked_joints(self, locked_joints):
        locked_list = list(locked_joints)
        self._locked_joints = locked_list
        if not hasattr(self, '_set_gravity_params') or not self._set_gravity_params.service_is_ready():
            return
        request = SetParametersAtomically.Request(parameters=[
            Parameter('locked_joints', value=locked_list).to_parameter_msg(),
        ])
        future = self._set_gravity_params.call_async(request)
        self._locked_joints_future = future
        def done(fut):
            if getattr(self, '_locked_joints_future', None) is fut:
                self._locked_joints_future = None
            try:
                if fut.result().result.successful:
                    self._poll_gravity_params()
            except Exception:
                pass
        future.add_done_callback(self._locked(done))

    def _clear_return_mode_state(self):
        if hasattr(self, '_return_mode') and self._return_mode.get('enabled'):
            self._return_mode['enabled'] = False
        self._return_mode_dirty = False
        if getattr(self, '_locked_joints', None):
            self._set_gravity_locked_joints([])

    def _build_policy_request(self, mode):
        request = SubmitPolicy.Request(session_id=self._motor_session_id)
        if self._motor_state_stamp is not None:
            request.header.stamp = self._motor_state_stamp
        eligible_ids = getattr(self.mapping, 'gravity_eligible_motor_ids', None)
        prev_mode = getattr(self, '_policy_mode', 'default')
        gravity_active = mode in ('gravity', 'return') or getattr(self, '_gravity_enabled', None) is True
        return_cfg = getattr(self, '_return_mode', {}) or {}
        locked_groups = set(return_cfg.get('locked_groups') or ())
        max_error_deg = float(return_cfg.get('max_error_deg', 5.0) or 5.0)
        max_return_torque = float(return_cfg.get('max_return_torque_nm', 2.0) or 0.0)
        raw_kd_scale = return_cfg.get('kd_scale', 0.3)
        kd_scale = 0.3 if raw_kd_scale is None else float(raw_kd_scale)
        group_by_mid = getattr(self.mapping, 'group_by_motor_id', {})
        excluded_ids = getattr(self.mapping, 'gravity_excluded_motor_ids', None)
        if excluded_ids is None:
            excluded_ids = getattr(self.mapping, 'coupled_motor_ids', set())
        motor_types = getattr(self.mapping, 'motor_types', {})
        for mid in sorted(self._policy_enabled_ids):
            gains = self.mapping.policy_defaults.get(mid) or {}
            kp_def = float(gains.get('kp', 0.0) or 0.0)
            kd_def = float(gains.get('kd', 0.0) or 0.0)
            is_eligible = eligible_ids is None or mid in eligible_ids
            default_cap = (
                _default_spring_cap(self.mapping, mid)
                if (gravity_active and is_eligible)
                else MotorPolicyTarget.SPRING_TORQUE_UNLIMITED
            )
            if mode == 'return':
                if group_by_mid.get(mid) in locked_groups or mid in excluded_ids:
                    kp = kp_def
                    kd = kd_def
                    spring_cap = (default_cap
                                  if prev_mode == 'return'
                                  else MotorPolicyTarget.SPRING_TORQUE_KEEP)
                elif max_return_torque <= 0.0:
                    kp = 0.0
                    kd = kd_def * kd_scale
                    spring_cap = MotorPolicyTarget.SPRING_TORQUE_UNLIMITED
                else:
                    kp_joint = max_return_torque / math.radians(max_error_deg)
                    if str(motor_types.get(mid, '')).startswith('vaxor'):
                        kp = min(kp_joint * VAXOR_KP_TO_WIRE, VAXOR_KP_MAX)
                    else:
                        kp = min(kp_joint, CERB_KP_MAX)
                    kd = kd_def * kd_scale
                    spring_cap = float(max_return_torque)
            else:
                use_gravity_gains = mode == 'gravity' and is_eligible
                kp = 0.0 if use_gravity_gains else kp_def
                kd = kd_def * GRAVITY_KD_SCALE if use_gravity_gains else kd_def
                spring_cap = default_cap
            request.targets.append(MotorPolicyTarget(
                motor_id=mid, enabled=True, kp=kp, kd=kd, confirm_unprotected=True,
                max_spring_torque_nm=spring_cap))
        return request

    def _switch_policy_gains(self, target_mode, epoch, on_done, on_error=None, *, _attempt=0, force=False):
        want_spring_limited = (
            target_mode in ('gravity', 'return')
            or getattr(self, '_gravity_enabled', None) is True
        )
        if (
            not force
            and target_mode == self._policy_mode
            and getattr(self, '_policy_spring_limited', None) == want_spring_limited
        ):
            on_done()
            return
        if not self._policy_enabled_ids or self._motor_session_id <= 0:
            if target_mode == 'default':
                self._policy_mode = 'default'
                self._policy_spring_limited = False
                on_done()
            else:
                (on_error or self._fail)('电机未使能，无法切换刚度策略')
            return
        if not self._submit_policy.service_is_ready():
            (on_error or self._fail)('电机策略服务 /motor/submit_policy 不可达')
            return
        # Mark spring-limit cache unknown as soon as an RPC is dispatched so an epoch bump
        # (e.g. _cancel() while in flight) can never leave a stale cached state behind.
        self._policy_spring_limited = None
        future = self._submit_policy.call_async(self._build_policy_request(target_mode))
        def late(_result):
            if self._policy_enabled_ids:
                self._policy_mode = 'unknown'
                self._policy_spring_limited = None
        def done(result):
            if not result.accepted:
                reason = result.reason or 'MCU 拒绝刚度策略切换'
                if _attempt < POLICY_RETRY_MAX and 'mailbox' in reason.lower():
                    self.get_logger().warning(
                        f'MCU 策略邮箱忙，{int(POLICY_RETRY_DELAY_S * 1000)}ms 后重试 '
                        f'({_attempt + 1}/{POLICY_RETRY_MAX}): {reason}')
                    self._deferred.append((
                        time.monotonic() + POLICY_RETRY_DELAY_S,
                        epoch,
                        lambda: self._switch_policy_gains(
                            target_mode, epoch, on_done, on_error=on_error, _attempt=_attempt + 1, force=force),
                    ))
                    return
                raise ValueError(reason)
            self._policy_mode = target_mode
            self._policy_spring_limited = want_spring_limited
            self._policy_sync_seq = getattr(self, '_policy_sync_seq', 0) + 1
            if hasattr(self, '_publish_status'):
                self._publish_status(only_if_changed=True)
            on_done()
        self._watch(future, epoch, '切换电机刚度策略', done, late=late, on_error=on_error)
