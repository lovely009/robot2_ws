"""低频工作台客户端；运动周期、插值和重力均由 ros2_control 拥有。"""
from collections import deque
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
from firmware_msgs.msg import (
    MotorMotionStateArray, MotorMotionStateTarget, MotorPolicyTarget,
    MotorSystemState,
)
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


from .control_mode_mixin import _ControlModeMixin, _default_spring_cap
from .self_collision_pusher import DEFAULT_L1_MARGIN_M
from .trajectory_assembly import Run, TrajectoryAssembly, TrajectoryStateSnapshot
from .trajectory_planner import (
    ACTION, ASSEMBLY_TIMEOUT, CERB_KP_MAX, CHANNELS, COMPLIANCE_BULGE_RAD,
    DYNAMIC_LIMIT_EPS, DYNAMIC_STATUS_PERIOD, FRESH_NS, GRAVITY_KD_SCALE,
    HOLD_COMPLIANCE_RAD, POLICY_RETRY_DELAY_S, POLICY_RETRY_MAX,
    RELEASE_HOLD_FRAME_ID, RPC_TIMEOUT, TRAJECTORY_MAX_POINTS,
    UNCONTROLLED_CACHE_TOL_RAD, VAXOR_KP_MAX, VAXOR_KP_TO_WIRE, WorkbenchModel,
    _bounds_close, fresh, stamp_ns,
)


class WorkbenchControl(_ControlModeMixin, Node):
    def __init__(self, **kwargs):
        super().__init__('workbench_control', **kwargs)
        self._lock = threading.RLock()
        immutable = ParameterDescriptor(read_only=True)
        self.config_file = self.declare_parameter('config_file', '', immutable).value
        self.full_config_file = self.declare_parameter('full_config_file', '', immutable).value
        self.urdf_file = self.declare_parameter('urdf_file', '', immutable).value
        self.model_name = self.declare_parameter('model_name', '', immutable).value
        self.joint_limits_file = self.declare_parameter('joint_limits_file', '', immutable).value
        publish_states = self.declare_parameter('publish_joint_states', True, immutable).value
        self._publish_states = bool(publish_states)
        self.mapping = WorkbenchModel(self.config_file, self.urdf_file)
        self._own_joint_names = frozenset(self.mapping.joint_names)
        self._full_model = None
        self._full_can_id_to_actuator: dict[int, str] = {}
        if self.full_config_file and Path(self.full_config_file).is_file():
            try:
                full_m = Model.load(self.full_config_file)
                if not set(full_m.joint_names).issubset(self.mapping.joint_names):
                    for act_name, mid in full_m.actuator_ids.items():
                        self._full_can_id_to_actuator[int(mid)] = act_name
                    self._full_model = full_m
            except Exception as exc:
                self.get_logger().warning(f'加载完整模型配置用于子集全身状态失败: {exc}')
        self._urdf_limits = dict(self.mapping.limits)
        self.declare_parameter('joint_limits_json', '')
        self.declare_parameter('return_mode_json', '')
        self._persisted_limits = {}
        self._runtime_limits_override = False
        if self.joint_limits_file and not self.get_parameter('joint_limits_json').value:
            try:
                self._persisted_limits = load_persisted_joint_limits(
                    self.joint_limits_file, self.model_name, self.mapping.joint_names)
            except (BridgeError, OSError) as error:
                self.get_logger().warning(f'忽略无效持久化关节限位 {self.joint_limits_file}: {error}')
        self._limits_confirmed = not bool(self.get_parameter('joint_limits_json').value)
        self._apply_joint_limits()
        self.add_on_set_parameters_callback(self._validate_joint_limits)
        self.motion_names = ['trajectory_controller', 'gravity_controller', 'follow_controller']
        self._epoch, self._id = 0, 0
        self._busy, self._stopping = False, False
        self._stop_confirmed, self._stop_deadline = False, 0.
        self._connected_clients = None
        self._input_floor_ns = 0
        self._stop_policy_id = 0
        self._feedback = None
        self._feedback_received = 0.
        self._ext_joint_positions: dict[str, tuple[float, int, float]] = {}
        self._ext_motion = None
        self._ext_motion_received = 0.
        self._pending_follow = None
        self._follow_targets = {}
        self._follow_commanded = set()
        self._follow_stamp = 0
        self._pending_follow_targets = None
        self._pending_follow_commanded = None
        self._pending_follow_stamp = 0
        self._last_published_follow_ns = 0
        self._follow_target_history: deque[tuple[int, dict[str, float]]] = deque(maxlen=16)
        self._follow_history_evicted_max_ns = 0
        self._follow_cmd_state_sample = None
        self._follow_cmd_state_received = 0.0
        self._return_hot_seq = 0
        self._last_trajectory_state = TrajectoryStateSnapshot()
        self._waits, self._runs, self._switching = [], [], set()
        self._deferred = []
        self._stop_future = self._poll_future = self._params_future = None
        self._gravity_param_future = None
        self._locked_joints_future = None
        self._motor_session_id = 0
        self._motor_state_stamp = None
        self._motor_state_received = 0.0
        self._policy_enabled_ids = set()
        self._enable_hold = False
        self._enable_hold_reason = '整机使能位置保持中'
        self._pending_enable_hold = False
        self._policy_mode = 'default'
        self._policy_spring_limited = False
        self._policy_sync_seq = 0
        self._gravity_policy_sync_epoch = None
        self._last_stop_reason = ''
        self._last_stop_explicit = False
        self._mode, self._reason, self._reject, self._clamp_notice = 'stopped', '等待新目标', '', ''
        self._gravity_enabled = self._effort_gain = None
        self._collision_enabled = None
        self._collision_configured = None
        self._joint_effort_gains = {}
        self._locked_joints = []
        self._return_mode = {
            'enabled': False,
            'max_error_deg': 5.0,
            'max_return_torque_nm': 2.0,
            'kd_scale': 0.3,
            'locked_groups': [],
            'standard_angles_rad': {},
        }
        self._return_mode_dirty = False
        self._active = []
        self._controllers_ready = False
        self._last_dynamic_check = 0.0
        self._last_status_json = None
        self._last_limit_errors = None
        self._last_dynamic_limits = None
        self._last_configured_limits = None
        self._pending_limit_publish = False
        self._last_publish_mono = 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status_pub = self.create_publisher(String, '/control/status', latched)
        self._transmission_pub = self.create_publisher(String, '/robot_transmission/status', latched)
        self._stop_pub = self.create_publisher(Empty, '/control/stop', 10)
        self._internal_stop_emitted = False

        self._joint_pub = self.create_publisher(JointState, '/joint_states', 10) if publish_states else None
        self._follow_pub = self.create_publisher(JointState, '/host_control/follow_controller/target', 1)
        self._list = self.create_client(ListControllers, '/host_control/controller_manager/list_controllers')
        self._switch = self.create_client(SwitchController, '/host_control/controller_manager/switch_controller')
        self._params = self.create_client(GetParameters, '/host_control/gravity_controller/get_parameters')
        self._set_gravity_params = self.create_client(
            SetParametersAtomically, '/host_control/gravity_controller/set_parameters_atomically')
        self._submit_policy = self.create_client(SubmitPolicy, '/motor/submit_policy')
        self._action = ActionClient(self, FollowJointTrajectory, ACTION)
        self._feedback_lock = threading.Lock()
        self._feedback_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(
            JointState, '/host_control/joint_states', self._on_feedback,
            qos_profile_sensor_data, callback_group=self._feedback_group)
        self.create_subscription(
            JointState, '/host_control/follow_controller/command_state',
            self._on_follow_command_state,
            qos_profile_sensor_data, callback_group=self._feedback_group)
        # 始终监听 /joint_states 以吸收独立子系统（如 neck_controller）或仿真发布的外部关节姿态，供自碰撞单向避让。
        self.create_subscription(
            JointState, '/joint_states', self._on_external_joint_states,
            qos_profile_sensor_data, callback_group=self._feedback_group)
        if self._full_model is not None and self._full_can_id_to_actuator:
            # Under real-hardware motor_ids subsets, decode online uncontrolled CAN motors from bus feedback.
            self.create_subscription(
                MotorMotionStateArray, '/motor/motion', self._on_external_motion,
                qos_profile_sensor_data, callback_group=self._feedback_group)
        self.create_subscription(
            MotorSystemState, '/motor/state', self._locked(self._on_motor_state),
            qos_profile_sensor_data)
        for kind, topic, callback, qos in (
            (JointState, '/control/joint_target', self._on_joint_target, 1),
            (JointTrajectory, '/control/trajectory', self._on_joint_trajectory, 10),
            (Empty, '/control/stop', self._on_stop_topic, 10),
            (Int32, '/client_count', self._on_client_count, latched),
            (DiagnosticArray, '/host_control/follow_controller/diagnostics',
             self._on_follow_diagnostics, 10),
        ):
            self.create_subscription(kind, topic, self._locked(callback), qos)
        self.create_timer(.05, self._locked(self._tick))
        self.create_timer(.25, self._locked(self._poll_gravity_params))
        self.create_timer(1., self._locked(self._poll))
        self._publish_status()

    def _joint_limits(self, value):
        defaults = {name: bounds[:2] for name, bounds in self._urdf_limits.items()}
        if not value and not getattr(self, '_runtime_limits_override', False) and getattr(self, '_persisted_limits', None):
            defaults.update(self._persisted_limits)
        return parse_joint_limits(value, self.model_name, defaults)

    def _sync_hardware_limits(self, limits):
        finite = {name: bounds for name, bounds in limits.items()
                  if all(math.isfinite(value) for value in bounds)}
        if not finite:
            raise ValueError('请先设置有限的关节上下限')
        # 参数回调运行于主执行器；独立临时节点等待硬件确认，避免回调等待自身而死锁。
        client_node = Node('workbench_limit_update', context=self.context,
                           use_global_arguments=False, enable_rosout=False,
                           start_parameter_services=False)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(client_node)
        try:
            client = client_node.create_client(SetParametersAtomically,
                '/micro_ros_system_micro_ros_system/set_parameters_atomically')
            if not client.wait_for_service(timeout_sec=RPC_TIMEOUT):
                raise ValueError('主机硬件限位服务不可达，请重建控制会话')
            request = SetParametersAtomically.Request(parameters=[
                Parameter('position_limit_names', value=list(finite)).to_parameter_msg(),
                Parameter('position_limit_bounds', value=[float(value)
                    for bounds in finite.values() for value in bounds]).to_parameter_msg()])
            future = client.call_async(request)
            executor.spin_until_future_complete(future, timeout_sec=RPC_TIMEOUT)
            if not future.done() or future.exception() is not None:
                self._limits_confirmed = False
                raise ValueError('主机硬件限位更新未确认，暂不能控制；请重新提交限位')
            reply = future.result().result
            if not reply.successful:
                raise ValueError(reply.reason or '主机硬件拒绝更新限位')
            self._limits_confirmed = True
        finally:
            executor.shutdown()
            client_node.destroy_node()

    def _validate_joint_limits(self, parameters):
        with self._lock:
            try:
                for parameter in parameters:
                    if parameter.name == 'joint_limits_json':
                        if len(parameters) != 1:
                            raise ValueError('关节限位需单独原子提交')
                        active_motion = [name for name in self._active if name != 'gravity_controller']
                        if self._busy or self._runs or active_motion or self._return_mode.get('enabled'):
                            raise ValueError('请先停止运动控制器，再修改关节限位（失能或纯重力补偿态可修改）')
                        limits = self._joint_limits(parameter.value)
                        self._sync_hardware_limits(limits)
                        custom = {
                            name: bounds for name, bounds in limits.items()
                            if not _bounds_close(bounds, self._urdf_limits[name][:2])
                        }
                        if self.joint_limits_file:
                            try:
                                save_persisted_joint_limits(
                                    self.joint_limits_file,
                                    self.model_name,
                                    custom,
                                    active_joints=set(self.mapping.joint_names),
                                )
                            except OSError as error:
                                raise ValueError(f'主机软限位持久化保存失败：{error}') from error
                        self._runtime_limits_override = True
                        self.mapping.limits = {
                            name: (*bounds, *self._urdf_limits[name][2:])
                            for name, bounds in limits.items()
                        }
                        self._pending_limit_publish = True
                    elif parameter.name == 'return_mode_json':
                        if len(parameters) != 1:
                            raise ValueError('标准姿态回正参数需单独原子提交')
                        self._return_mode = self._parse_return_mode(parameter.value)
                        self._return_mode_dirty = True
            except (ValueError, BridgeError) as error:
                return SetParametersResult(successful=False, reason=str(error))
            return SetParametersResult(successful=True)

    def _apply_joint_limits(self):
        limits = self._joint_limits(self.get_parameter('joint_limits_json').value)
        self.mapping.limits = {name: (*bounds, *self._urdf_limits[name][2:])
                               for name, bounds in limits.items()}

    def _locked(self, callback):
        def invoke(*args):
            with self._lock:
                return callback(*args)
        return invoke

    def _collect_external_full_positions(self, now_ns):
        """Assemble fresh uncontrolled joint positions from /joint_states (incl. independent neck) or subset /motor/motion."""
        ext_pos: dict[str, float] = {}
        now_mono = time.monotonic()
        max_age_s = FRESH_NS / 10**9
        with self._feedback_lock:
            ext_joint_entries = dict(self._ext_joint_positions)
            ext_mot, ext_mot_rx = self._ext_motion, self._ext_motion_received

        for name, (pos, st_ns, rx_mono) in ext_joint_entries.items():
            if now_mono - rx_mono > max_age_s:
                continue
            try:
                fresh(st_ns, now_ns)
            except ValueError:
                continue
            ext_pos[name] = pos

        if self._full_model is not None:
            act_axes: dict[str, Axis] = {}
            if ext_mot is not None and now_mono - ext_mot_rx <= max_age_s:
                try:
                    fresh(stamp_ns(ext_mot.header.stamp), now_ns)
                except ValueError:
                    ext_mot = None
                if ext_mot is not None:
                    mot_transport_ns = max(
                        0,
                        now_ns - stamp_ns(ext_mot.header.stamp),
                        int((now_mono - ext_mot_rx) * 1e9),
                    )
                    healthy_sources = (
                        MotorMotionStateTarget.TARGET_SOURCE_NONE,
                        MotorMotionStateTarget.TARGET_SOURCE_SNAPSHOT,
                    )
                    for st in ext_mot.states:
                        act = self._full_can_id_to_actuator.get(int(st.motor_id))
                        if act is None or not math.isfinite(st.position):
                            continue
                        if int(st.target_source) not in healthy_sources:
                            continue
                        age_ms = int(st.state_age_ms)
                        if age_ms == 0xFFFFFFFF or mot_transport_ns + age_ms * 1_000_000 > FRESH_NS:
                            continue
                        act_axes[act] = Axis(float(st.position), float(st.velocity), float(st.effort))
            if act_axes:
                complete_groups = [
                    g for g in self._full_model.groups
                    if all(a in act_axes for a in g.actuators)
                ]
                if complete_groups:
                    full_input = {a: act_axes.get(a, Axis()) for a in self._full_model.actuator_ids}
                    decoded = self._full_model.actuator_to_joint(full_input)
                    for g in complete_groups:
                        for jname in g.joints:
                            ax = decoded.get(jname)
                            if ax is not None and math.isfinite(ax.position):
                                ext_pos.setdefault(jname, float(ax.position))
        return ext_pos

    def _measured(self):
        if not self._limits_confirmed:
            raise ValueError('主机硬件限位更新未确认，请重新提交限位')
        self._apply_joint_limits()
        with self._feedback_lock:
            feedback, received = self._feedback, self._feedback_received
        if feedback is None or time.monotonic() - received > FRESH_NS / 10**9:
            raise ValueError('缺少新鲜关节反馈')
        now_ns = self.get_clock().now().nanoseconds
        ext_positions = self._collect_external_full_positions(now_ns)
        try:
            return self.mapping.feedback(feedback, now_ns, external_positions=ext_positions)
        except ValueError as error:
            if str(error) == '输入或反馈时间戳无效、过期或来自未来':
                fb_stamp = stamp_ns(feedback.header.stamp)
                self.get_logger().warning(
                    f'feedback 时间戳拒绝: stamp={fb_stamp} now={now_ns} '
                    f'diff_ms={(now_ns - fb_stamp) / 1e6:+.1f}')
            raise

    def _on_feedback(self, message):
        now = time.monotonic()
        with self._feedback_lock:
            self._feedback, self._feedback_received = message, now
        if self._joint_pub:
            self._joint_pub.publish(message)

    def _on_follow_command_state(self, message):
        if len(message.name) != len(message.position) or len(message.name) != len(message.velocity):
            return
        now = time.monotonic()
        with self._feedback_lock:
            self._follow_cmd_state_sample = message
            self._follow_cmd_state_received = now

    def _follow_controller_state(self, now_ns):
        with self._feedback_lock:
            sample = getattr(self, '_follow_cmd_state_sample', None)
            received = getattr(self, '_follow_cmd_state_received', 0.0)
        if sample is None or (time.monotonic() - received) > 0.15:
            return None
        st_ns = stamp_ns(sample.header.stamp)
        if st_ns <= 0 or st_ns < self._input_floor_ns:
            return None
        # Reject future stamps (>20ms) and stale stamps (>150ms) so the RT rollout window stays bounded.
        if st_ns > now_ns + 20_000_000 or (now_ns - st_ns) > 150_000_000:
            return None
        raw_fid = (sample.header.frame_id or '').strip()
        if raw_fid:
            try:
                applied_target_ns = int(raw_fid)
            except ValueError:
                return None
            if applied_target_ns < 0:
                return None
        else:
            applied_target_ns = 0
        evicted_max_ns = int(getattr(self, '_follow_history_evicted_max_ns', 0) or 0)
        if evicted_max_ns > 0 and applied_target_ns <= evicted_max_ns:
            return None
        pos = {}
        vel = {}
        for name, p, v in zip(sample.name, sample.position, sample.velocity):
            if math.isfinite(p) and math.isfinite(v):
                pos[name] = float(p)
                vel[name] = float(v)
        if not pos:
            return None
        jerk_smoothing_s = 0.05
        eff = getattr(sample, 'effort', None)
        if eff and math.isfinite(eff[0]) and 0.0 <= float(eff[0]) <= 0.5:
            jerk_smoothing_s = float(eff[0])
        synced = (
            self._last_published_follow_ns > 0
            and applied_target_ns == self._last_published_follow_ns
        )
        history = getattr(self, '_follow_target_history', None)
        applied_target = None
        unconfirmed_targets = []
        if history:
            for hist_ns, hist_pose in history:
                if hist_ns == applied_target_ns:
                    applied_target = hist_pose
                elif hist_ns > applied_target_ns:
                    unconfirmed_targets.append(hist_pose)
        return {
            'position': pos,
            'velocity': vel,
            'stamp_s': st_ns * 1e-9,
            'target_stamp_ns': applied_target_ns,
            'synced': synced,
            'applied_target': applied_target,
            'unconfirmed_targets': unconfirmed_targets,
            'jerk_smoothing_s': jerk_smoothing_s,
        }

    def _on_external_joint_states(self, message):
        if len(message.name) != len(message.position) or not message.name:
            return
        own = getattr(self, '_own_joint_names', None)
        if own is None:
            own = frozenset(self.mapping.joint_names)
        if own.issuperset(message.name):
            return
        now = time.monotonic()
        st_ns = stamp_ns(message.header.stamp)
        updates = {}
        for name, pos in zip(message.name, message.position):
            if name not in own and math.isfinite(pos):
                updates[name] = (float(pos), st_ns, now)
        if not updates:
            return
        with self._feedback_lock:
            self._ext_joint_positions.update(updates)

    def _on_external_motion(self, message):
        now = time.monotonic()
        with self._feedback_lock:
            self._ext_motion, self._ext_motion_received = message, now

    def _on_motor_state(self, message):
        had_enabled = bool(self._policy_enabled_ids)
        seen_motor_state = self._motor_state_received > 0.0
        configured_ids = getattr(self, '_configured_motor_ids', None)
        if configured_ids is None:
            configured_ids = frozenset(self.mapping.ids.values())
            self._configured_motor_ids = configured_ids
        enabled_ids = {
            int(s.motor_id) for s in message.motors
            if int(s.motor_id) in configured_ids
            and s.policy_enabled and s.online and s.unified_fault_code == 0
        }
        self._motor_session_id = int(message.session_id)
        self._motor_state_stamp = message.header.stamp
        self._motor_state_received = time.monotonic()
        self._policy_enabled_ids = enabled_ids
        if not had_enabled and self._policy_enabled_ids:
            self._reject = ''
            if seen_motor_state:
                self._pending_enable_hold = True
        if had_enabled and not self._policy_enabled_ids:
            self._pending_enable_hold = False
            self._enable_hold = False
            self._policy_mode = 'default'
            self._policy_spring_limited = False
            self._gravity_policy_sync_epoch = None
            self._clear_return_mode_state()
            if self._gravity_enabled is True:
                self._turn_off_gravity_param()
            if self._mode in ('gravity', 'follow', 'trajectory', 'return') and not self._stopping:
                self._stop('电机已失能', broadcast=False)
            self._publish_status(only_if_changed=True)
        elif self._policy_enabled_ids or self._mode != 'stopped':
            self._try_enter_idle_mode()

    def _on_client_count(self, message):
        self._connected_clients = max(0, message.data)
        if self._connected_clients == 0:
            self._pending_enable_hold = False
            self._stop('客户端归零')

    def _reject_input(self, reason, state=None):
        self._reject = str(reason)
        self._clamp_notice = ''
        self.get_logger().warning('控制输入被拒绝：' + self._reject)
        if state:
            state.active = state.completed = False
            self._receipt(state)
        self._publish_status()

    def _state(self, trajectory_id, total_ms=0):
        return TrajectoryStateSnapshot(trajectory_id=trajectory_id, total_ms=total_ms)

    def _clear_follow(self, *, reset_guard=True):
        self._pending_follow = None
        self._pending_follow_targets = None
        self._pending_follow_commanded = None
        self._pending_follow_stamp = 0
        self._follow_targets = {}
        self._follow_commanded = set()
        self._follow_stamp = 0
        if reset_guard:
            self._last_published_follow_ns = 0
            if hasattr(self, '_follow_target_history'):
                self._follow_target_history.clear()
            self._follow_history_evicted_max_ns = 0
            with self._feedback_lock:
                self._follow_cmd_state_sample = None
                self._follow_cmd_state_received = 0.0
            if getattr(self.mapping, 'follow_collision_guard', None) is not None:
                self.mapping.follow_collision_guard.reset()
        self._return_hot_seq += 1
        self._enable_hold = False
        self._enable_hold_reason = '整机使能位置保持中'

    def _build_follow(self, measured, now, *, dry_run=False):
        if self._pending_follow is None:
            raise ValueError('连续目标已取消')
        follow_active = (
            self._mode in ('follow', 'return')
            or 'follow_controller' in getattr(self, '_active', ())
        )
        ctrl_state = self._follow_controller_state(now) if follow_active else None
        pending_cmd = getattr(self, '_pending_follow_commanded', None)
        cmd_set = pending_cmd if pending_cmd is not None else self._follow_commanded
        return self.mapping.joint_target(
            self._pending_follow, measured, now, commanded=cmd_set,
            reset_guard=not follow_active, dry_run=dry_run,
            controller_state=ctrl_state)

    def _publish_follow(self, output):
        if not self._follow_pub.get_subscription_count():
            raise ValueError('连续跟随控制器订阅不可达')
        pub_now_ns = self.get_clock().now().nanoseconds
        cert_ns = stamp_ns(output.header.stamp)
        if cert_ns <= 0:
            raise ValueError('连续跟随目标缺少认证时间戳')
        if pub_now_ns < cert_ns - 50_000_000 or pub_now_ns - cert_ns > FRESH_NS:
            raise ValueError('连续跟随认证已超出有效时间窗，已拒绝发布')
        guard = getattr(self.mapping, 'follow_collision_guard', None)
        rt_slack_ns = int(getattr(guard, 'last_rt_publish_slack_ns', 0) or 0)
        if rt_slack_ns > 0 and (pub_now_ns - cert_ns) > rt_slack_ns:
            raise ValueError('连续跟随认证已超出实时推演时间窗，已拒绝发布')
        if cert_ns <= self._last_published_follow_ns:
            raise ValueError('连续跟随认证时间戳未严格递增，已拒绝发布')
        # Preserve output.header.stamp bound to this message's own certification timestamp cert_ns
        # (never borrow a shared field or re-stamp forward to pub_now_ns).
        self._follow_pub.publish(output)
        self._last_published_follow_ns = cert_ns
        history = getattr(self, '_follow_target_history', None)
        if history is not None:
            if history.maxlen is not None and len(history) >= history.maxlen:
                evicted_ns = history[0][0]
                prev_evicted = int(getattr(self, '_follow_history_evicted_max_ns', 0) or 0)
                if evicted_ns > prev_evicted:
                    self._follow_history_evicted_max_ns = evicted_ns
            history.append((cert_ns, {n: float(v) for n, v in zip(output.name, output.position)}))
        self._pending_follow = None

    def _on_joint_target(self, message):
        try:
            if self._connected_clients == 0 or self._stopping or (
                    self._busy and self._pending_follow is None):
                raise ValueError('客户端归零或其他控制切换尚未完成')
            stamp = stamp_ns(message.header.stamp)
            last_stamp = max(self._follow_stamp, int(getattr(self, '_pending_follow_stamp', 0) or 0))
            if stamp < self._input_floor_ns or stamp <= last_stamp:
                raise ValueError('连续目标早于停止或已接收目标')
            base_commanded = (
                self._pending_follow_commanded
                if (self._busy and getattr(self, '_pending_follow_commanded', None) is not None)
                else self._follow_commanded
            )
            base_targets = (
                self._pending_follow_targets
                if (self._busy and getattr(self, '_pending_follow_targets', None) is not None)
                else self._follow_targets
            )
            next_commanded = base_commanded | set(message.name)
            direct_publish = (self._mode == 'follow' and not self._busy)
            follow_active = (
                self._mode in ('follow', 'return')
                or 'follow_controller' in getattr(self, '_active', ())
            )
            now_ns = self.get_clock().now().nanoseconds
            ctrl_state = self._follow_controller_state(now_ns) if follow_active else None
            guard = getattr(self.mapping, 'follow_collision_guard', None)
            guard_snap = (
                guard.snapshot()
                if direct_publish and guard is not None and hasattr(guard, 'snapshot')
                else None
            )
            output = self.mapping.joint_target(
                message, self._measured(),
                now_ns,
                base_targets, commanded=next_commanded,
                reset_guard=not follow_active, dry_run=not direct_publish,
                controller_state=ctrl_state)
        except ValueError as error:
            self._reject_input(error)
            return
        if self._mode == 'follow' and not self._busy:
            try:
                self._publish_follow(output)
                self._pending_follow = None
                self._follow_targets = {name: Axis(value) for name, value in zip(output.name, output.position)}
                self._follow_commanded = next_commanded
                self._follow_stamp = stamp
                self._clamp_notice = getattr(self.mapping, 'last_clamp_notice', '')
                if self._clamp_notice:
                    self.get_logger().info(f'关节目标已钳位: {self._clamp_notice}')
                self._enable_hold = False
                self._pending_enable_hold = False
                self._reject = ''
                self._reason = '连续目标跟随中'
                self._publish_status(only_if_changed=True)
            except ValueError as error:
                if guard is not None and guard_snap is not None and hasattr(guard, 'restore'):
                    guard.restore(guard_snap)
                err_text = str(error)
                if '超出有效时间窗' in err_text or '超出实时推演时间窗' in err_text or '未严格递增' in err_text:
                    self._reject_input(error)
                else:
                    self._fail(err_text)
            return
        self._pending_follow = output
        self._pending_follow_targets = {name: Axis(value) for name, value in zip(output.name, output.position)}
        self._pending_follow_commanded = set(next_commanded)
        self._pending_follow_stamp = stamp
        self._clamp_notice = getattr(self.mapping, 'last_clamp_notice', '')
        if self._clamp_notice:
            self.get_logger().info(f'关节目标已钳位: {self._clamp_notice}')
        self._enable_hold = False
        self._pending_enable_hold = False
        if self._busy:
            return  # The in-flight switch will publish only this latest admitted target.
        if self._mode == 'return':
            self._clear_return_mode_state()
        if not self._submit('follow', self._build_follow):
            self._clear_follow()

    def _on_joint_trajectory(self, message):
        if not message.joint_names and not message.points:
            if message.header.frame_id == RELEASE_HOLD_FRAME_ID:
                self._release_hold('已释放保持')
            elif message.header.frame_id.startswith('workbench-trajectory-cancel/'):
                tail = message.header.frame_id.removeprefix('workbench-trajectory-cancel/')
                if tail.isdigit():
                    cancel_tid = int(tail)
                    if any(
                        run.state.trajectory_id == cancel_tid and run.epoch == self._epoch
                        for run in self._runs
                    ):
                        self._cancel()
            else:
                self._cancel()
            return
        identity = message.header.frame_id
        raw_linear = False
        trajectory_id = self._id % 0xFFFFFFFF + 1
        for prefix, is_linear in (('workbench-trajectory-linear/', True), ('workbench-trajectory/', False)):
            if identity.startswith(prefix):
                value = identity.removeprefix(prefix)
                if (not 1 <= len(value) <= 10 or not value.isascii() or not value.isdigit()
                        or not 0 < int(value) <= 0xFFFFFFFF):
                    self._reject_input('关节轨迹播放编号必须为非零 uint32')
                    return
                trajectory_id = int(value)
                raw_linear = is_linear
                if any(run.state.trajectory_id == trajectory_id for run in self._runs):
                    self._reject_input('关节轨迹播放编号正在使用')
                    return
                break
        self._id = trajectory_id
        state = self._state(trajectory_id)
        if not stamp_ns(message.header.stamp) or stamp_ns(message.header.stamp) < self._input_floor_ns:
            self._reject_input('轨迹早于最近一次停止', state)
            return
        received_at_ns = self.get_clock().now().nanoseconds
        in_stamp = stamp_ns(message.header.stamp)
        cached = None
        cached_notice = ''
        commanded_names = set(message.joint_names)
        uncommanded_names = ()

        def build(measured, _now, *, dry_run=False):
            nonlocal cached, cached_notice, uncommanded_names
            if cached is not None:
                output, first_point_values, first_point_accel, first_dt_s, cached_col_cert = cached
                cache_ok = set(measured) == set(self.mapping.joint_names)
                if cache_ok:
                    for name in self.mapping.joint_names:
                        pos = measured[name].position
                        lo_j, hi_j = self.mapping.limits[name][:2]
                        if not math.isfinite(pos) or pos < lo_j - HOLD_COMPLIANCE_RAD or pos > hi_j + HOLD_COMPLIANCE_RAD:
                            cache_ok = False
                            break
                if cache_ok:
                    for name in uncommanded_names:
                        if abs(measured[name].position - first_point_values[name].position) > HOLD_COMPLIANCE_RAD:
                            cache_ok = False
                            break
                if cache_ok and self.mapping.collision_pusher is not None:
                    # Lipschitz-bounded cache reuse for interior segments (1..N-1);
                    # segment 0 is ALWAYS re-verified by _interval() below.
                    if not isinstance(cached_col_cert, dict):
                        cache_ok = False
                    else:
                        pusher = self.mapping.collision_pusher
                        controlled_set = set(self.mapping.joint_names)
                        cur_full = {
                            **self.mapping._last_measured_full,
                            **{n: float(measured[n].position) for n in self.mapping.joint_names},
                        }
                        cur_view_key = pusher.resolve_active_view_key(cur_full, adaptive_subset=True)
                        if cur_view_key != cached_col_cert.get('view_key'):
                            cache_ok = False
                        else:
                            # If live start entered the 20mm (L1) buffer, invalidate cache so joint_trajectory()
                            # stretches segment 0 via RECOVERY_MAX_VEL_RAD_S.
                            d_live_start = pusher.min_distance(
                                cur_full, require_full_state=True, adaptive_subset=True,
                            )
                            if not math.isfinite(d_live_start) or d_live_start < DEFAULT_L1_MARGIN_M - 3e-4:
                                cache_ok = False
                        if cache_ok:
                            cached_pose = cached_col_cert.get('full_pose') or {}
                            lever_radius = cached_col_cert.get('lever_radius') or {}
                            lipschitz_loss = 0.0
                            for name in cur_view_key:
                                if name in controlled_set:
                                    continue
                                prev_v = cached_pose.get(name)
                                cur_v = cur_full.get(name)
                                if (
                                    prev_v is None or cur_v is None
                                    or not math.isfinite(prev_v) or not math.isfinite(cur_v)
                                ):
                                    cache_ok = False
                                    break
                                dq = abs(cur_v - prev_v)
                                if dq > UNCONTROLLED_CACHE_TOL_RAD:
                                    cache_ok = False
                                    break
                                r_j = lever_radius.get(name)
                                if r_j is None or not math.isfinite(r_j) or r_j < 0.0:
                                    cache_ok = False
                                    break
                                lipschitz_loss += float(r_j) * dq
                            if cache_ok:
                                interior_worst_d = float(cached_col_cert.get('interior_worst_d', -math.inf))
                                if math.isfinite(interior_worst_d) and (
                                    interior_worst_d - lipschitz_loss < DEFAULT_L1_MARGIN_M - 3e-4
                                ):
                                    cache_ok = False
                if cache_ok:
                    try:
                        self.mapping._interval(
                            measured, first_point_values, first_dt_s, linear=False,
                            commanded=commanded_names, after_accel=first_point_accel)
                    except ValueError:
                        cache_ok = False
                    else:
                        self.mapping.last_clamp_notice = cached_notice
                        return output
            try:
                output = self.mapping.joint_trajectory(message, measured, received_at_ns)
            except ValueError as error:
                if str(error) == '输入或反馈时间戳无效、过期或来自未来':
                    self.get_logger().warning(
                        f'trajectory input 时间戳拒绝: stamp={in_stamp} now={received_at_ns} '
                        f'diff_ms={(received_at_ns - in_stamp) / 1e6:+.1f}')
                raise
            cached_notice = getattr(self.mapping, 'last_clamp_notice', '')
            if (output.points
                    and stamp_ns(output.points[0].time_from_start) > 0):
                pt0 = output.points[0]
                first_point_values = {
                    name: Axis(pt0.positions[i], pt0.velocities[i] if pt0.velocities else 0.)
                    for i, name in enumerate(output.joint_names)
                }
                first_point_accel = (
                    {name: float(pt0.accelerations[i]) for i, name in enumerate(output.joint_names)}
                    if pt0.accelerations else None
                )
                first_dt_s = stamp_ns(pt0.time_from_start) / 10**9
                uncommanded_names = tuple(
                    name for name in self.mapping.joint_names if name not in commanded_names)
                cached_col_cert = getattr(self.mapping, 'last_trajectory_collision_cert', None)
                cached = (output, first_point_values, first_point_accel, first_dt_s, cached_col_cert)
            return output

        self._pending_enable_hold = False
        self._submit('trajectory', build, state, raw_linear=raw_linear)

    def _submit(self, mode, build, state=None, *, raw_linear=False, reset_follow=False):
        try:
            if self._connected_clients == 0 or self._stopping or self._busy:
                raise ValueError('客户端归零或控制切换尚未完成')
            result = build(self._measured(), self.get_clock().now().nanoseconds, dry_run=True)
            notice = getattr(self.mapping, 'last_clamp_notice', '')
            if notice or mode != 'follow':
                self._clamp_notice = notice
            if self._clamp_notice:
                self.get_logger().info(f'控制输入已钳位: {self._clamp_notice}')
            if state and result.points:
                state.total_ms = stamp_ns(result.points[-1].time_from_start) // 10**6
                state.first_point_ms = stamp_ns(result.points[0].time_from_start) // 10**6
            if not self._list.service_is_ready() or not self._switch.service_is_ready():
                raise RuntimeError('controller manager 服务不可达')
            if mode == 'trajectory' and not self._action.server_is_ready():
                raise RuntimeError('JTC action 服务不可达')
        except ValueError as error:
            self._reject_input(error, state)
            return False
        except RuntimeError as error:
            self._reject_input(error, state)
            self._stop(str(error), str(error))
            return False
        if mode != 'follow':
            # Keep FollowCollisionGuard in-flight profile when switching follow <-> return (follow_controller stays active).
            self._clear_follow(reset_guard=(mode != 'return'))
        if mode != 'return':
            self._clear_return_mode_state()
        self._epoch += 1
        epoch = self._epoch
        self._busy, self._mode, self._reason, self._reject = True, 'switching', '校验并切换控制器', ''
        run = Run(state, epoch, raw_linear=raw_linear) if state else None
        if run:
            self._runs.append(run)
        def ready():
            self._watch(self._list.call_async(ListControllers.Request()), epoch, '查询控制器',
                lambda response: self._prepare(
                    response, mode, build, run, epoch, reset_follow=reset_follow))
        self._cancel_handles(epoch, ready)
        self._publish_status()
        return True

    def _controllers(self, response, mode):
        controllers = {c.name: c for c in response.controller}
        if not set(self.motion_names).issubset(controllers):
            raise ValueError('controller manager 缺少配置的运动控制器')
        desired = (['gravity_controller'] if mode == 'gravity'
                   else ['follow_controller', 'gravity_controller'] if mode in ('follow', 'return')
                   else ['trajectory_controller', 'gravity_controller'])
        for name in desired:
            c = controllers[name]
            if c.state not in ('active', 'inactive'):
                raise ValueError(f'{name} 未配置或不可切换')
            expected = [j + '/' + channel for j in self.mapping.joint_names for channel in
                        (('effort',) if name == 'gravity_controller' else ('position', 'velocity'))]
            if set(c.required_command_interfaces) != set(expected):
                raise ValueError(f'{name} 接口集合与模型不一致')
            if c.state == 'active' and set(c.claimed_interfaces) != set(expected):
                raise ValueError(f'{name} 实际占用接口与配置不一致')
        return controllers, desired

    def _prepare(self, response, mode, build, run, epoch, *, reset_follow=False):
        controllers, desired = self._controllers(response, mode)
        self._active = [name for name in self.motion_names if controllers[name].state == 'active']
        build(self._measured(), self.get_clock().now().nanoseconds, dry_run=True)
        need_reset_follow = (
            reset_follow
            and 'follow_controller' in desired
            and controllers['follow_controller'].state == 'active'
        )
        activate = [n for n in desired if controllers[n].state != 'active']
        if need_reset_follow and 'follow_controller' not in activate:
            activate.append('follow_controller')
        deactivate = [n for n in self.motion_names if n not in desired and controllers[n].state == 'active']
        def confirm(_=None):
            self._watch(self._list.call_async(ListControllers.Request()), epoch, '确认控制器状态',
                lambda result: self._execute(result, mode, build, run, epoch))
        def proceed():
            if not activate and not deactivate:
                confirm()
                return
            request = SwitchController.Request(activate_controllers=activate, deactivate_controllers=deactivate,
                strictness=SwitchController.Request.STRICT, timeout=Duration(sec=1))
            future = self._switch.call_async(request)
            self._switching.add(future)
            def switched(result):
                self._switching.discard(future)
                if not result.ok:
                    raise ValueError('STRICT 控制器切换失败')
                if 'follow_controller' in activate or 'follow_controller' in deactivate:
                    self._last_published_follow_ns = 0
                    if hasattr(self, '_follow_target_history'):
                        self._follow_target_history.clear()
                    if getattr(self.mapping, 'follow_collision_guard', None) is not None:
                        self.mapping.follow_collision_guard.reset()
                confirm()
            def late(_):
                self._switching.discard(future)
                self._request_stop()
            def failed(reason):
                if future.done():
                    self._switching.discard(future)
                self._fail(reason)
            self._watch(future, epoch, '切换控制器', switched, late=late, on_error=failed)
        def switch_gains():
            self._switch_policy_gains('return' if mode == 'return' else 'default',
                                      epoch, proceed, force=(mode == 'return'))
        if need_reset_follow:
            reset_req = SwitchController.Request(
                activate_controllers=[], deactivate_controllers=['follow_controller'],
                strictness=SwitchController.Request.STRICT, timeout=Duration(sec=1))
            reset_future = self._switch.call_async(reset_req)
            self._switching.add(reset_future)
            def follow_deactivated(result):
                self._switching.discard(reset_future)
                if not result.ok:
                    raise ValueError('STRICT 重置跟随控制器失败')
                self._last_published_follow_ns = 0
                if hasattr(self, '_follow_target_history'):
                    self._follow_target_history.clear()
                if getattr(self.mapping, 'follow_collision_guard', None) is not None:
                    self.mapping.follow_collision_guard.reset()
                switch_gains()
            def reset_late(_):
                self._switching.discard(reset_future)
                self._request_stop()
            def reset_failed(reason):
                if reset_future.done():
                    self._switching.discard(reset_future)
                self._fail(reason)
            self._watch(reset_future, epoch, '重置跟随控制器', follow_deactivated,
                        late=reset_late, on_error=reset_failed)
            return
        switch_gains()

    def _execute(self, response, mode, build, run, epoch):
        controllers, desired = self._controllers(response, mode)
        self._active = [name for name in self.motion_names if controllers[name].state == 'active']
        if set(self._active) != set(desired):
            raise ValueError('实际 active 控制器不符合互斥控制模式')
        guard = getattr(self.mapping, 'follow_collision_guard', None)
        guard_snap = (
            guard.snapshot()
            if mode in ('follow', 'return') and guard is not None and hasattr(guard, 'snapshot')
            else None
        )
        output = build(self._measured(), self.get_clock().now().nanoseconds, dry_run=False)
        notice = getattr(self.mapping, 'last_clamp_notice', '')
        if notice or mode != 'follow':
            self._clamp_notice = notice
        if mode in ('follow', 'return'):
            try:
                self._publish_follow(output)
            except ValueError as error:
                if guard is not None and guard_snap is not None and hasattr(guard, 'restore'):
                    guard.restore(guard_snap)
                err_text = str(error)
                if '超出有效时间窗' in err_text or '超出实时推演时间窗' in err_text or '未严格递增' in err_text:
                    self._pending_follow = None
                    self._pending_follow_targets = None
                    self._pending_follow_commanded = None
                    self._pending_follow_stamp = 0
                    self._busy, self._mode = False, mode
                    self._reject_input(error)
                    return
                raise
            if mode == 'follow' and getattr(self, '_pending_follow_targets', None) is not None:
                self._follow_targets = {name: Axis(value) for name, value in zip(output.name, output.position)}
                if getattr(self, '_pending_follow_commanded', None) is not None:
                    self._follow_commanded = set(self._pending_follow_commanded)
                pending_st = int(getattr(self, '_pending_follow_stamp', 0) or 0)
                if pending_st > self._follow_stamp:
                    self._follow_stamp = pending_st
            self._pending_follow_targets = None
            self._pending_follow_commanded = None
            self._pending_follow_stamp = 0
            self._busy, self._mode = False, mode
            self._reason = ('标准姿态回正中' if mode == 'return'
                            else getattr(self, '_enable_hold_reason', '整机使能位置保持中')
                            if self._enable_hold else '连续目标跟随中')
            if mode == 'follow' and self._enable_hold and self._can_enter_gravity():
                self._enter_gravity('零重力模式')
                return
        else:
            if not self._action.server_is_ready():
                raise ValueError('JTC action 服务不可达')
            if run is not None and output.points:
                run.state.total_ms = stamp_ns(output.points[-1].time_from_start) // 10**6
                run.state.first_point_ms = stamp_ns(output.points[0].time_from_start) // 10**6
            run.submitted = True
            goal = FollowJointTrajectory.Goal(trajectory=output)
            if run.raw_linear:
                goal.path_tolerance = [JointTolerance(name=name, position=.2)
                                       for name in output.joint_names]
            future = self._action.send_goal_async(goal,
                feedback_callback=self._locked(lambda msg: self._action_feedback(run, msg)))
            self._watch(future, None, 'JTC goal 受理', lambda handle: self._accepted(run, handle),
                        late=lambda handle: self._accepted(run, handle),
                        on_error=lambda reason: self._goal_error(run, reason))
            self._reason = '等待 JTC goal 受理'
        self._publish_status()

    def _accepted(self, run, handle):
        if handle is None:
            self._goal_error(run, 'JTC goal 受理服务失败，服务端状态未确认')
            return
        if not handle.accepted:
            self._finish(run, False, 'JTC 拒绝 goal', failed=True)
            return
        run.handle = handle
        run.result_future = handle.get_result_async()
        if run.epoch == self._epoch:
            self._busy, self._mode, self._reason = False, 'trajectory', 'JTC goal 已受理'
            run.state.active = True
            self._receipt(run.state)
            self._publish_status()
        self._watch(run.result_future, None, 'JTC 执行结果',
            lambda result: self._action_result(run, result),
            timeout=run.state.total_ms/1000 + RPC_TIMEOUT + 2.,
            late=lambda result: self._action_result(run, result),
            on_error=lambda reason: self._goal_error(run, reason))
        if run.epoch != self._epoch and run in self._runs:
            self._cancel_one(run, self._epoch)

    def _action_feedback(self, run, message):
        if run.epoch == self._epoch and run.handle:
            elapsed = stamp_ns(message.feedback.desired.time_from_start) // 10**6
            run.state.elapsed_ms = min(run.state.total_ms, max(0, elapsed))
            self._receipt(run.state)

    def _action_result(self, run, result):
        if result is None or result.status not in (
                GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
            self._goal_error(run, 'JTC 执行终态未确认')
            return
        success = (result.status == GoalStatus.STATUS_SUCCEEDED
                   and result.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL)
        canceled = result.status == GoalStatus.STATUS_CANCELED or run.epoch != self._epoch
        reason = ('JTC 已取消' if canceled else 'JTC 已完成' if success else
                  f'JTC 中止/失败 {result.result.error_code}: {result.result.error_string}')
        self._finish(run, success and not canceled, reason, failed=not success and not canceled)

    def _enter_gravity(self, reason='零重力模式'):
        if self._stopping or self._connected_clients == 0:
            return
        if not self._list.service_is_ready() or not self._switch.service_is_ready():
            return
        self._pending_enable_hold = False
        self._clear_follow()
        self._clear_return_mode_state()
        self._epoch += 1
        epoch = self._epoch
        self._busy, self._mode, self._reason, self._reject = True, 'switching', '切换至零重力模式', ''
        self._publish_status()
        def execute(result):
            controllers, _ = self._controllers(result, 'gravity')
            self._active = [name for name in self.motion_names if controllers[name].state == 'active']
            if set(self._active) != {'gravity_controller'}:
                raise ValueError('实际 active 控制器不符合零重力模式')
            self._busy, self._mode, self._reason = False, 'gravity', reason
            self._publish_status()
        def confirm(_=None):
            self._watch(self._list.call_async(ListControllers.Request()), epoch, '确认零重力控制器状态', execute)
        def prepare(response):
            controllers, desired = self._controllers(response, 'gravity')
            from_hold = any(controllers[n].state == 'active'
                            for n in ('follow_controller', 'trajectory_controller'))
            activate = [n for n in desired if controllers[n].state != 'active']
            deactivate = [n for n in self.motion_names if n not in desired and controllers[n].state == 'active']
            def switch_controllers():
                if not activate and not deactivate:
                    if from_hold:
                        self._switch_policy_gains('gravity', epoch, confirm)
                    else:
                        confirm()
                    return
                request = SwitchController.Request(
                    activate_controllers=activate, deactivate_controllers=deactivate,
                    strictness=SwitchController.Request.STRICT, timeout=Duration(sec=1))
                future = self._switch.call_async(request)
                self._switching.add(future)
                def switched(result):
                    self._switching.discard(future)
                    if not result.ok:
                        raise ValueError('STRICT 控制器切换失败')
                    if from_hold:
                        self._switch_policy_gains('gravity', epoch, confirm)
                    else:
                        confirm()
                def late(_):
                    self._switching.discard(future)
                    self._request_stop()
                def failed(err):
                    if future.done():
                        self._switching.discard(future)
                    self._fail(err)
                self._watch(future, epoch, '切换零重力控制器', switched, late=late, on_error=failed)
            def abort_idle(err):
                self.get_logger().warning(f'进入零重力失败（保持电机使能）: {err}')
                self._busy, self._mode, self._reason, self._reject = False, 'stopped', '等待新目标', str(err)
                self._publish_status()
            if from_hold:
                switch_controllers()
            else:
                self._switch_policy_gains('gravity', epoch, switch_controllers, on_error=abort_idle)
        def ready():
            self._watch(self._list.call_async(ListControllers.Request()), epoch, '查询控制器', prepare)
        self._cancel_handles(epoch, ready)

    def _release_hold(self, reason='已释放保持'):
        if self._stopping:
            return
        self._pending_enable_hold = False
        self._clear_return_mode_state()
        if self._mode == 'stopped' and not self._busy:
            if self._can_enter_gravity():
                self._enter_gravity('零重力模式')
            return
        if self._mode == 'gravity' and self._gravity_enabled is True and not self._busy:
            return
        self._clear_follow()
        if self._gravity_enabled is True and self._can_enter_gravity(ignore_mode=True):
            self._enter_gravity(reason if '零重力' in reason else '零重力模式')
            return
        if not self._list.service_is_ready() or not self._switch.service_is_ready():
            self._stop(reason, broadcast=False)
            return
        self._epoch += 1
        epoch = self._epoch
        self._busy, self._mode, self._reason, self._reject, self._clamp_notice = True, 'switching', reason, '', ''
        self._publish_status()
        def finish_idle():
            self._busy, self._mode, self._reason = False, 'stopped', reason
            self._publish_status()
        def confirmed(response):
            self._active = [c.name for c in response.controller
                            if c.name in self.motion_names and c.state == 'active']
            if self._active:
                raise ValueError('释放保持后仍有 active 控制器')
            self._switch_policy_gains('default', epoch, finish_idle)
        def ready():
            request = SwitchController.Request(
                deactivate_controllers=self.motion_names,
                strictness=SwitchController.Request.BEST_EFFORT, timeout=Duration(sec=1))
            future = self._switch.call_async(request)
            self._switching.add(future)
            def switched(result):
                self._switching.discard(future)
                if not result.ok:
                    raise ValueError('停用运动控制器失败')
                self._watch(self._list.call_async(ListControllers.Request()), epoch, '确认释放保持', confirmed)
            def late(_):
                self._switching.discard(future)
                self._request_stop()
            def failed(err):
                if future.done():
                    self._switching.discard(future)
                self._fail(err)
            self._watch(future, epoch, '释放保持', switched, late=late, on_error=failed)
        self._cancel_handles(epoch, ready)

    def _finish(self, run, success, reason, failed=False):
        run.state.active, run.state.completed = False, success
        if success:
            run.state.elapsed_ms = run.state.total_ms
        self._receipt(run.state)
        if run in self._runs:
            self._runs.remove(run)
        if run.epoch == self._epoch:
            self._busy, self._reason = False, reason
            if failed:
                self._stop(reason, reason)
            elif success:
                self._publish_status()
                if self._gravity_enabled:
                    self._release_hold('动作完成，已切回零重力')
            else:
                self._publish_status()
        if self._stopping:
            self._complete_stop()

    def _goal_error(self, run, reason):
        if run not in self._runs:
            return
        if self._stopping:
            self._stop_error(reason)
        else:
            self._fail(reason)

    def _cancel_one(self, run, epoch, done=lambda: None):
        terminal = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
        def failed(reason):
            if self._stopping:
                self._stop_error(reason)
            else:
                self._fail(reason)
        def finished(result):
            if result is None or result.status not in terminal:
                raise ValueError('JTC 取消终态未确认')
            done()
        def canceled(response):
            # 服务端可能已终结，客户端 status/结果尚未到达；等同一结果 Future，超时仍停止。
            if not response.goals_canceling and run.handle.status not in terminal:
                self._watch(run.result_future, epoch, '等待 JTC 取消终态', finished,
                            on_error=failed)
                return
            done()
        self._watch(run.handle.cancel_goal_async(), epoch, '取消 JTC goal', canceled,
                    on_error=failed)

    def _cancel_handles(self, epoch, done):
        runs = [run for run in self._runs if run.handle and run.state.active]
        remaining = len(runs)
        def canceled():
            nonlocal remaining
            remaining -= 1
            if remaining == 0:
                done()
        if not runs:
            done()
        for run in runs:
            self._cancel_one(run, epoch, canceled)

    def _cancel(self):
        if self._stopping or not self._runs:
            return
        if self._busy:
            self._stop('切换期间取消轨迹', broadcast=False)
            return
        self._epoch += 1
        self._busy = True
        def done():
            self._busy, self._reason = False, '已请求 JTC 取消并保持'
            self._publish_status()
        self._cancel_handles(self._epoch, done)

    def _on_stop_topic(self, _message):
        if self._internal_stop_emitted:
            self._internal_stop_emitted = False
            return
        self._stop('显式停止', broadcast=False)

    def _apply_return_mode(self):
        rm = dict(self._return_mode)
        if not rm.get('enabled'):
            self._set_gravity_locked_joints([])
            if self._mode == 'return':
                self._release_hold('已退出标准姿态回正')
            return
        locked_groups = rm.get('locked_groups') or []
        locked_joints = [
            j for g in locked_groups for j in self.mapping.group_by_name[g].joints
        ]
        angles = dict(rm.get('standard_angles_rad') or {})
        def build_return_target(measured, now_ns, *, dry_run=False):
            msg = JointState(name=list(angles), position=list(angles.values()))
            msg.header.stamp = self.get_clock().now().to_msg()
            follow_active = (
                self._mode in ('follow', 'return')
                or 'follow_controller' in getattr(self, '_active', ())
            )
            return self.mapping.joint_target(
                msg, measured, now_ns,
                reset_guard=not follow_active, dry_run=dry_run)
        if self._mode == 'return' and not self._busy and not self._stopping:
            try:
                build_return_target(self._measured(), self.get_clock().now().nanoseconds, dry_run=True)
            except ValueError as error:
                self._reject_input(error)
                return
            self._set_gravity_locked_joints(locked_joints)
            epoch = self._epoch
            self._return_hot_seq += 1
            hot_seq = self._return_hot_seq
            def finish_hot():
                if hot_seq != self._return_hot_seq or epoch != self._epoch or self._mode != 'return':
                    return
                try:
                    output = build_return_target(
                        self._measured(), self.get_clock().now().nanoseconds, dry_run=False)
                    self._clamp_notice = getattr(self.mapping, 'last_clamp_notice', '')
                    self._publish_follow(output)
                    self._reject = ''
                    self._reason = '标准姿态回正中'
                    self._publish_status()
                except ValueError as error:
                    self._fail(str(error))
            self._switch_policy_gains('return', epoch, finish_hot, on_error=self._fail, force=True)
            return
        self._set_gravity_locked_joints(locked_joints)
        self._submit('return', build_return_target)

    def _stop(self, reason, reject='', *, broadcast=True):
        self.get_logger().warning(f'停止控制: reason={reason} reject={reject} broadcast={broadcast}')
        self._pending_enable_hold = False
        self._gravity_policy_sync_epoch = None
        self._clear_follow()
        self._clear_return_mode_state()
        if self._policy_mode != 'default' or self._policy_spring_limited:
            self._policy_mode = 'unknown' if self._policy_enabled_ids else 'default'
            self._policy_spring_limited = None if self._policy_enabled_ids else False
        if self._gravity_enabled is True:
            self._turn_off_gravity_param()
        self._input_floor_ns = self.get_clock().now().nanoseconds + 50_000_000
        if not self._stopping:
            self._stop_deadline = time.monotonic() + RPC_TIMEOUT
        self._stop_confirmed = False
        self._epoch += 1
        self._stop_policy_id = self._epoch % 0xFFFFFFFF or 1
        self._last_stop_explicit = bool(not broadcast and not reject and str(reason) == '显式停止')
        self._last_stop_reason = '' if self._last_stop_explicit else str(reject or reason or '')
        self._busy = self._stopping = True
        self._mode, self._reason, self._reject, self._clamp_notice = 'stopping', reason, reject, ''
        for run in list(self._runs):
            if run.handle:
                self._cancel_one(run, self._epoch)
            elif not run.submitted:
                self._finish(run, False, reason)
        self._request_stop()
        self._publish_status()
        if broadcast:
            self._internal_stop_emitted = True
            self._stop_pub.publish(Empty())

    def _request_stop(self):
        if not self._stopping:
            return
        if self._stop_future is not None and not self._stop_future.done():
            return
        if not self._switch.service_is_ready():
            self._stop_error('停止失败：controller manager switch 服务不可达')
            return
        epoch = self._epoch
        self._stop_confirmed = False
        request = SwitchController.Request(deactivate_controllers=self.motion_names,
            strictness=SwitchController.Request.BEST_EFFORT, timeout=Duration(sec=1))
        self._stop_future = self._switch.call_async(request)
        def stopped(response):
            if not response.ok or not self._list.service_is_ready():
                self._stop_error('停止失败或无法确认控制器状态')
                return
            self._watch(self._list.call_async(ListControllers.Request()), epoch, '确认全部停止',
                self._confirm_stopped, on_error=self._stop_error)
        self._watch(self._stop_future, epoch, '停用全部运动控制器', stopped,
                    on_error=self._stop_error, late=lambda _: self._request_stop())

    def _confirm_stopped(self, response):
        if not set(self.motion_names).issubset(c.name for c in response.controller):
            self._stop_error('停止未确认：缺少运动控制器状态')
            return
        self._active = [c.name for c in response.controller
                        if c.name in self.motion_names and c.state == 'active']
        if self._active:
            self._stop_error('停止未确认：仍有 active 运动控制器 ' + ','.join(self._active))
            return
        self._stop_confirmed = True
        self._complete_stop()

    def _complete_stop(self):
        # 受理响应与 cancel ack 都不是终态，旧请求未决时不得重新开放输入。
        if self._stop_confirmed and not self._switching and not self._runs:
            self._busy = self._stopping = False
            self._mode = 'stopped'
            self._reason = '控制器及旧 JTC goal 已确认停止'
        elif self._mode != 'error':
            self._reason = ('停止屏障等待旧 JTC goal 受理或取消终态' if self._runs
                            else '等待控制器停用确认')
        self._publish_status()

    def _stop_error(self, reason):
        self._busy = self._stopping = True
        self._mode, self._reject = 'error', self._reject or str(reason)
        self._reason = str(reason)
        self._publish_status()

    def _watch(self, future, epoch, label, done, timeout=None, late=None, on_error=None):
        record = [future, time.monotonic() + (RPC_TIMEOUT if timeout is None else timeout),
                  epoch, label, False, on_error]
        self._waits.append(record)
        def finish(completed):
            if record in self._waits:
                self._waits.remove(record)
            stale = (epoch is not None and epoch != self._epoch) or record[4]
            try:
                result = completed.result()
            except Exception as error:
                if stale and late:
                    late(None)
                elif not stale:
                    (on_error or self._fail)(f'{label}: {error}')
                return
            try:
                if stale:
                    if late:
                        late(result)
                else:
                    done(result)
            except Exception as error:
                (on_error or self._fail)(f'{label}: {error}')
        future.add_done_callback(self._locked(finish))

    def _fail(self, reason):
        self._stop(reason, reason)

    def _on_follow_diagnostics(self, message):
        stamp = stamp_ns(message.header.stamp)
        reason = next((status.message for status in message.status
                       if status.level == DiagnosticStatus.ERROR and status.message), '')
        if self._mode not in ('follow', 'return') and self._pending_follow is None:
            return
        if self._stopping or not reason:
            return
        if stamp <= 0 or stamp < self._input_floor_ns or stamp > (
                self.get_clock().now().nanoseconds + 50_000_000):
            return
        self._fail('跟随控制器故障：' + reason)

    def _tick(self):
        now = time.monotonic()
        connected = getattr(self, '_connected_clients', 0)
        if (connected and connected > 0
                and callable(getattr(self, 'count_publishers', None))
                and self.count_publishers('/client_count') == 0):
            self._connected_clients = 0
            self._pending_enable_hold = False
            self._stop('仲裁节点离线')
        if self._stopping and self._runs and now >= self._stop_deadline and self._mode != 'error':
            self._stop_error('停止超时：旧 JTC goal 受理或取消终态未确认')
        ready_deferred = [item for item in getattr(self, '_deferred', ()) if now >= item[0]]
        if ready_deferred:
            self._deferred = [item for item in self._deferred if now < item[0]]
            for _, epoch, callback in ready_deferred:
                if epoch == self._epoch and not self._stopping:
                    callback()
        for record in list(self._waits):
            if now >= record[1] and record in self._waits:
                self._waits.remove(record)
                record[4] = True
                if record[2] is None or record[2] == self._epoch:
                    reason = record[3] + '超时'
                    if record[5]:
                        record[5](reason)
                    else:
                        self._stop(reason, reason)
        if getattr(self, '_pending_limit_publish', False):
            self._pending_limit_publish = False
            self._publish_status(only_if_changed=True)
        if self.mapping.dynamic_joint_names and now - self._last_dynamic_check >= DYNAMIC_STATUS_PERIOD:
            self._last_dynamic_check = now
            self._publish_status(only_if_changed=True)
        if getattr(self, '_return_mode_dirty', False):
            self._return_mode_dirty = False
            self._apply_return_mode()

    def _poll_gravity_params(self):
        if self._params.service_is_ready() and (self._params_future is None or self._params_future.done()):
            joint_names = list(self.mapping.joint_names)
            param_names = ['enabled', 'effort_gain', 'locked_joints'] + [
                f'joint_effort_gains.{j}' for j in joint_names
            ] + ['collision_enabled', 'collision_urdf_file']
            self._params_future = self._params.call_async(GetParameters.Request(names=param_names))
            def parameters(response):
                prev_gravity = self._gravity_enabled
                self._gravity_enabled = self._effort_gain = None
                self._collision_enabled = None
                self._collision_configured = None
                overrides = {}
                saw_joint_gains = False
                for pname, val in zip(param_names, response.values):
                    if pname == 'enabled':
                        if val.type == ParameterType.PARAMETER_BOOL:
                            self._gravity_enabled = val.bool_value
                    elif pname == 'effort_gain':
                        if val.type == ParameterType.PARAMETER_DOUBLE and math.isfinite(val.double_value):
                            self._effort_gain = val.double_value
                    elif pname == 'locked_joints':
                        if val.type == ParameterType.PARAMETER_STRING_ARRAY:
                            self._locked_joints = list(val.string_array_value)
                    elif pname.startswith('joint_effort_gains.'):
                        saw_joint_gains = True
                        if (val.type == ParameterType.PARAMETER_DOUBLE
                                and math.isfinite(val.double_value) and val.double_value >= 0.0):
                            overrides[pname[len('joint_effort_gains.'):]] = val.double_value
                    elif pname == 'collision_enabled':
                        if val.type == ParameterType.PARAMETER_BOOL:
                            self._collision_enabled = val.bool_value
                    elif pname == 'collision_urdf_file':
                        if val.type == ParameterType.PARAMETER_STRING:
                            self._collision_configured = bool(val.string_value)
                if saw_joint_gains:
                    self._joint_effort_gains = overrides
                if prev_gravity is not True and self._gravity_enabled is True:
                    self._reject = ''
                self._publish_status(only_if_changed=True)
                if not self._busy and not self._stopping:
                    if self._mode in ('gravity', 'return') and self._gravity_enabled is False:
                        self._exit_gravity_to_hold('已关闭重力补偿')
                    else:
                        self._try_enter_idle_mode()
                        want_spring = self._gravity_enabled is True
                        cur_spring = getattr(self, '_policy_spring_limited', False)
                        # Only sync spring cap while an active motion controller is running;
                        # never send enabled=True policy requests from 'stopped' after an E-stop.
                        need_spring_sync = (
                            self._mode in ('follow', 'trajectory') and cur_spring != want_spring
                        )
                        sync_epoch = getattr(self, '_epoch', 0)
                        if (
                            not self._busy
                            and not self._stopping
                            and getattr(self, '_policy_enabled_ids', None)
                            and getattr(self, '_motor_session_id', 0) > 0
                            and self._gravity_enabled is not None
                            and need_spring_sync
                            and getattr(self, '_gravity_policy_sync_epoch', None) != sync_epoch
                        ):
                            self._gravity_policy_sync_epoch = sync_epoch
                            def _done_sync(expected_epoch=sync_epoch):
                                if getattr(self, '_gravity_policy_sync_epoch', None) == expected_epoch:
                                    self._gravity_policy_sync_epoch = None
                            def _err_sync(err, expected_epoch=sync_epoch):
                                if getattr(self, '_gravity_policy_sync_epoch', None) == expected_epoch:
                                    self._gravity_policy_sync_epoch = None
                                self.get_logger().warning(f'同步重力弹簧限力策略失败: {err}')
                            self._switch_policy_gains(
                                'default', sync_epoch, _done_sync, on_error=_err_sync)
            self._watch(self._params_future, None, '读取重力配置', parameters,
                        on_error=lambda _: self._unknown_parameters())
        elif not self._params.service_is_ready():
            self._unknown_parameters()

    def _poll(self):
        epoch = self._epoch
        if not self._busy and self._list.service_is_ready() and (
                self._poll_future is None or self._poll_future.done()):
            self._poll_future = self._list.call_async(ListControllers.Request())
            def observed(response):
                configured = {c.name for c in response.controller if c.state in ('active', 'inactive')}
                self._controllers_ready = set(self.motion_names).issubset(configured)
                self._active = [c.name for c in response.controller
                                if c.name in self.motion_names and c.state == 'active']
                if self._mode in ('follow', 'trajectory', 'return'):
                    expected_ctrl = 'follow_controller' if self._mode in ('follow', 'return') else 'trajectory_controller'
                    if set(self._active) != {expected_ctrl, 'gravity_controller'}:
                        reason = ('标准姿态回正' if self._mode == 'return'
                                  else '连续跟随' if self._mode == 'follow' else '轨迹') + '控制器意外停止，请检查反馈或控制器日志'
                        self._stop(reason, reason)
                        return
                if self._mode == 'gravity' and set(self._active) != {'gravity_controller'}:
                    reason = '零重力控制器意外停止，请检查反馈或控制器日志'
                    self._stop(reason, reason)
                    return
                if not self._active:
                    self._mode = 'stopped'
                    self._clear_follow()
                elif set(self._active) == {'gravity_controller'}:
                    self._mode = 'gravity'
                    self._clear_follow()
                elif set(self._active) == {'follow_controller', 'gravity_controller'}:
                    if self._mode == 'return' and self._return_mode.get('enabled'):
                        self._mode = 'return'
                    else:
                        self._mode = 'follow'
                elif set(self._active) == {'trajectory_controller', 'gravity_controller'}:
                    self._mode = 'trajectory'
                else:
                    raise ValueError('检测到非互斥的 active 控制器集合')
                self._publish_status(only_if_changed=True)
                if not self._busy and not self._stopping:
                    if self._mode in ('gravity', 'return') and self._gravity_enabled is False:
                        self._exit_gravity_to_hold('已关闭重力补偿')
                    else:
                        self._try_enter_idle_mode()
            self._watch(self._poll_future, epoch, '读取控制器状态', observed)
        self._poll_gravity_params()
        self._publish_status()

    def _unknown_parameters(self):
        self._gravity_enabled = self._effort_gain = None
        self._collision_enabled = None
        self._collision_configured = None
        self._joint_effort_gains = {}
        self._locked_joints = []

    def _receipt(self, state):
        self._last_trajectory_state = TrajectoryStateSnapshot(
            trajectory_id=state.trajectory_id,
            active=state.active,
            completed=state.completed,
            elapsed_ms=state.elapsed_ms,
            total_ms=state.total_ms,
            first_point_ms=state.first_point_ms,
        )

    def _dynamic_limits_changed(self, limits):
        """Return True if any coupled dynamic joint bound shifted beyond deadband."""
        if self._last_dynamic_limits is None:
            return True
        if set(limits) != set(self._last_dynamic_limits):
            return True
        for name in self.mapping.dynamic_joint_names:
            prev = self._last_dynamic_limits.get(name)
            curr = limits.get(name)
            if prev is None or curr is None:
                return True
            for p_val, c_val in zip(prev, curr):
                if math.isnan(p_val) != math.isnan(c_val):
                    return True
                if not math.isnan(c_val) and abs(c_val - p_val) > DYNAMIC_LIMIT_EPS:
                    return True
        return False

    def _publish_status(self, *, only_if_changed=False):
        if getattr(self, '_limits_confirmed', False) and hasattr(self, 'get_parameter'):
            self._apply_joint_limits()
        feedback_error = ''
        try:
            measured = self._measured()
            feedback_fresh = True
        except ValueError as error:
            feedback_fresh = False
            feedback_error = str(error)
        limits = {name: bounds[:2] for name, bounds in self.mapping.limits.items()}
        limit_errors = {}
        positions = {name: axis.position for name, axis in
                     (self._follow_targets or measured).items()} if feedback_fresh else {}
        for group, (joints, _, _, _) in self.mapping.active_workspace_groups().items():
            try:
                if not feedback_fresh:
                    raise ValueError(feedback_error)
                active = self.mapping.active_limits(positions, groups=[group])
                limits.update({name: active[name] for name in joints})
            except ValueError as error:
                limits.update(dict.fromkeys(joints, (math.nan, math.nan)))
                limit_errors.update(dict.fromkeys(joints, str(error)))
        traj = self._last_trajectory_state
        rm = getattr(self, '_return_mode', None)
        return_summary = ({
            'enabled': bool(rm.get('enabled', False)),
            'max_error_deg': rm.get('max_error_deg', 5.0),
            'max_return_torque_nm': rm.get('max_return_torque_nm', 2.0),
            'kd_scale': rm.get('kd_scale', 0.0),
            'locked_groups': list(rm.get('locked_groups', ())),
        } if isinstance(rm, dict) else None)
        status = dict(model=self.model_name, joint_names=self.mapping.joint_names,
            mode=self._mode, reason=self._reason, reject=self._reject,
            clamp_notice=getattr(self, '_clamp_notice', ''),
            output_topic='/motor/command', trajectory_output_topic=ACTION,
            gravity_enabled=self._gravity_enabled, effort_gain=self._effort_gain,
            collision_enabled=getattr(self, '_collision_enabled', None),
            collision_available=(
                bool(self._collision_configured)
                if getattr(self, '_collision_configured', None) is not None
                else (getattr(self.mapping, 'collision_pusher', None) is not None)
            ),
            joint_effort_gains=dict(getattr(self, '_joint_effort_gains', {})),
            locked_joints=list(getattr(self, '_locked_joints', ())),
            return_mode=return_summary,
            gravity_model_error=getattr(self.mapping, 'gravity_model_error', ''),
            gravity_eligible_joints=list(getattr(self.mapping, 'gravity_eligible_joints', self.mapping.joint_names)),
            gravity_skipped_joints=list(getattr(self.mapping, 'gravity_skipped_joints', ())),
            active_controllers=self._active, feedback_fresh=feedback_fresh,
            controllers_ready=self._controllers_ready,
            joint_trajectory_ids=True,
            pending_goal_ids=[run.state.trajectory_id for run in self._runs if run.submitted],
            trajectory_state=dict(
                trajectory_id=traj.trajectory_id,
                active=traj.active,
                completed=traj.completed,
                elapsed_ms=traj.elapsed_ms,
                total_ms=traj.total_ms,
                first_point_ms=traj.first_point_ms,
            ),
            policy_sync_seq=getattr(self, '_policy_sync_seq', 0),
            stop_policy_request_id=self._stop_policy_id,
            stop_reason=getattr(self, '_last_stop_reason', ''),
            stop_explicit=bool(getattr(self, '_last_stop_explicit', False)),
            safety_note=('已请求主机停止；MCU 撤权由桥接层确认，恢复运动前需显式重新使能'
                         if self._stop_policy_id else ''))
        status_json = json.dumps(status, ensure_ascii=False)
        dynamic_limits = {name: limits[name] for name in self.mapping.dynamic_joint_names}
        configured_limits = {
            name: {
                'lower': float(bounds[0]) if math.isfinite(bounds[0]) else None,
                'upper': float(bounds[1]) if math.isfinite(bounds[1]) else None,
            }
            for name, bounds in self.mapping.limits.items()
        }
        urdf_limits = getattr(self, '_urdf_limits', None)
        custom_limit_names = (
            sorted(
                name for name, bounds in self.mapping.limits.items()
                if name in urdf_limits and not _bounds_close(bounds[:2], urdf_limits[name][:2])
            )
            if urdf_limits else []
        )
        now_mono = time.monotonic()
        if (only_if_changed and status_json == self._last_status_json
                and limit_errors == self._last_limit_errors
                and configured_limits == getattr(self, '_last_configured_limits', None)
                and not self._dynamic_limits_changed(dynamic_limits)
                and now_mono - self._last_publish_mono < 1.0):
            return
        self._last_status_json = status_json
        self._last_limit_errors = dict(limit_errors)
        self._last_dynamic_limits = dynamic_limits
        self._last_configured_limits = configured_limits
        self._last_publish_mono = now_mono
        self._status_pub.publish(String(data=status_json))
        self._transmission_pub.publish(String(data=build_transmission_status(
            model=self.model_name,
            driver_file=self.config_file,
            trajectory_enabled=True,
            control_state_source='ros2_control',
            control_service=self.get_fully_qualified_name() + '/set_parameters_atomically',
            joint_names=self.mapping.joint_names,
            joint_limits=limits,
            last_error=self._reject,
            extra={**status,
                   'control_groups': [{
                       'name': group.name,
                       'joints': list(group.joints),
                       'motors': [{'id': self.mapping.model.actuator_ids[name]}
                                  for name in group.actuators],
                   } for group in self.mapping.model.groups],
                   'policy_defaults': self.mapping.policy_defaults,
                   'disabled_groups': self.mapping.disabled_groups,
                   'disabled_motor_ids': self.mapping.disabled_motor_ids,
                   'dynamic_joint_names': self.mapping.dynamic_joint_names,
                   'configured_joint_limits': configured_limits,
                   'custom_joint_limit_names': custom_limit_names,
                   'joint_limit_error': '；'.join(dict.fromkeys(limit_errors.values())),
                   'joint_limit_errors': limit_errors,
                   'joint_velocity_limits': {name: bounds[2] for name, bounds in self.mapping.limits.items()},
                   'trajectory_topic': '/control/trajectory'},
        )))


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        node = WorkbenchControl()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor:
            executor.shutdown()
        if node:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            node._action.destroy()
            node.destroy_node()
        rclpy.try_shutdown()
