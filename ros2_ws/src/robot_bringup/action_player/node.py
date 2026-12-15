"""ROS 2 action_player node: PlayAction Action Server + ListActions & CancelPlayback Services.

Hardened against concurrency, cancel/stop races, Humble Action state transitions,
executor starvation, partial return-to-zero scope expansion, and ROS auto-managed loops.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time
from typing import Any

from ament_index_python.packages import get_package_share_directory
from bench_msgs.action import PlayAction
from bench_msgs.msg import ActionInfo, LeaseState, PlaybackStatus
from bench_msgs.srv import (
    AcquireLease,
    CancelPlayback,
    HeartbeatLease,
    ListActions,
    ReleaseLease,
)
from firmware_msgs.msg import MotorSystemState, NeckServoState
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from bvh_broadcaster.motion_library.actions import list_actions, read_action
from bvh_broadcaster.motion_library.models import model_transmissions
from bvh_broadcaster.motion_library.motion import MotionJobs
from bvh_broadcaster.motion_library.motion_catalog import source_statuses
from bvh_broadcaster.motion_library.motion_playback import _load_trajectory
from robot_transmission.neck_config import NeckConfig, find_neck_config, load_neck_config

from .planner import (
    ALIGN_MS,
    BODY_REGIONS,
    PlannedPoint,
    PlannedTrajectory,
    PlannerError,
    build_bvh_plan,
    build_json_joint_plan,
    build_return_pose_plan,
    build_return_zero_plan,
    load_json_series,
    raw_coupling_error,
    select_active_follow_joints,
    with_align_ms,
)
from .readiness import (
    GateResult,
    check_control_session,
    check_motors_ready,
    check_neck_ready,
    control_groups_for,
)

ROS_MANAGED_OWNER_ID = 'ros:action_player'
MAX_CONCURRENT_GOALS = 2
SETTLE_TIMEOUT_S = 3.0
TRAJ_TIMEOUT_PAD_S = 12.0
CONVERT_MAX_KEEPALIVE_S = 300.0
HEARTBEAT_INTERVAL_S = 1.0


def _stamp_ns_from_dict(data: dict[str, Any] | None) -> int:
    if not isinstance(data, dict):
        return 0
    header = data.get('header')
    if not isinstance(header, dict):
        return 0
    stamp = header.get('stamp')
    if not isinstance(stamp, dict):
        return 0
    return int(stamp.get('sec', 0)) * 1_000_000_000 + int(stamp.get('nanosec', 0))


def _now_ms() -> int:
    return int(time.time() * 1000)


def _to_plain(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, dict):
        return {str(k): _to_plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_plain(v) for v in value]
    if hasattr(value, 'tolist'):
        return _to_plain(value.tolist())
    return str(value)


@dataclass
class _GoalSlot:
    """Registered atomically at goal acceptance so cancel/stop can never miss a preflight goal."""

    goal_uuid: bytes
    run_id: str
    stop_seq_at_start: int
    cancel_event: threading.Event = field(default_factory=threading.Event)
    finished_event: threading.Event = field(default_factory=threading.Event)
    abort_code: str = ''
    abort_message: str = ''
    # Populated once promoted to active run
    owner_id: str = ''
    source: str = ''
    kind: str = ''
    action_name: str = ''
    model: str = ''
    speed: float = 1.0
    loop: bool = False
    return_to_zero: bool = False
    regions: list[str] = field(default_factory=list)
    lease_token: str = ''
    lease_epoch: int = 0
    managed_ros_lease: bool = False
    release_on_finish: bool = False
    motion_job_id: str | None = None
    active_tid: int = 0
    active_has_body: bool = False
    active_has_neck: bool = False
    confirm_unprotected: bool = False
    stop_policy_id_at_start: int | None = None


class ActionPlayerNode(Node):
    """Standalone ROS 2 playback orchestrator (zero FastAPI/Web dependency)."""

    def __init__(self, **kwargs: Any) -> None:
        super().__init__('action_player', **kwargs)
        self._cb_group = ReentrantCallbackGroup()

        default_model_dir = ''
        try:
            default_model_dir = get_package_share_directory('robot_description')
        except Exception:
            pass
        default_actions_dir = ''
        try:
            web_share = Path(get_package_share_directory('web_host'))
            src_candidate = web_share.parents[3] / 'src' / 'web_host' / 'action_library'
            if src_candidate.is_dir():
                default_actions_dir = str(src_candidate)
            else:
                default_actions_dir = str(web_share / 'action_library')
        except Exception:
            pass
        default_data_dir = str(
            Path(os.environ.get('XDG_DATA_HOME', Path.home() / '.local/share')) / 'robot2'
        )

        self._model_dir = str(self.declare_parameter('model_dir', default_model_dir).value or '')
        self._actions_dir = str(self.declare_parameter('actions_dir', default_actions_dir).value or '')
        self._data_dir = str(self.declare_parameter('motion_data_dir', default_data_dir).value or default_data_dir)
        self._default_model = str(self.declare_parameter('default_model', '').value or '')

        models_sub = Path(self._model_dir) / 'models' if self._model_dir else None
        self._models_root: str | None = str(models_sub) if (models_sub and models_sub.is_dir()) else None
        self._web_root_compat = (
            str(Path(self._actions_dir).parent / 'web') if self._actions_dir else ''
        )
        data_root = Path(self._data_dir)
        self._motion_jobs = MotionJobs(
            actions_dir=Path(self._actions_dir) if self._actions_dir else None,
            profiles_dir=data_root / 'motion_mappings',
            models_root=self._models_root,
            cache_dir=data_root / 'motion_results',
        )

        # Latest ROS snapshots guarded by _state_lock
        self._state_lock = threading.RLock()
        self._ctrl_status: dict[str, Any] | None = None
        self._ctrl_status_mono: float = 0.0
        self._ctrl_status_seq: int = 0
        self._watch_tid: int = 0
        self._watch_saw_non_follow: bool = False
        self._tx_status: dict[str, Any] | None = None
        self._tx_status_mono: float = 0.0
        self._motor_state: dict[str, Any] | None = None
        self._motor_state_raw: Any = None
        self._motor_state_mono: float = 0.0
        self._neck_state: dict[str, Any] | None = None
        self._neck_state_raw: Any = None
        self._neck_state_mono: float = 0.0
        self._neck_status: dict[str, Any] | None = None
        self._neck_status_mono: float = 0.0
        self._joint_positions: dict[str, float] = {}
        self._lease_state: dict[str, Any] = {'owner_id': '', 'epoch': 0, 'active_controllers': 0}
        self._model_meta_cache: dict[str, dict[str, Any]] = {}
        self._neck_config_cache: dict[str, NeckConfig | None] = {}
        self._collision_pusher_cache: dict[str, tuple[Any, dict[str, tuple[float, float]], Any]] = {}

        # Active & pending goals guarded by _run_lock
        self._run_lock = threading.RLock()
        self._slots_by_uuid: dict[bytes, _GoalSlot] = {}
        self._active_run: _GoalSlot | None = None
        self._stop_seq: int = 0
        self._tid_seq: int = int(time.time() * 1000) & 0x0FFFFFFF
        self._ros_lease_token: str = ''
        self._ros_lease_epoch: int = 0
        self._last_status = self._make_idle_status()

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(PlaybackStatus, '/playback/status', latched)
        self._traj_pub = self.create_publisher(JointTrajectory, '/control/trajectory', 10)
        self._neck_traj_pub = self.create_publisher(JointTrajectory, '/neck/trajectory', 10)
        self._neck_stop_pub = self.create_publisher(Empty, '/neck/stop', 10)

        self.create_subscription(String, '/control/status', self._on_control_status, latched, callback_group=self._cb_group)
        self.create_subscription(String, '/robot_transmission/status', self._on_tx_status, latched, callback_group=self._cb_group)
        self.create_subscription(String, '/neck/status', self._on_neck_status, latched, callback_group=self._cb_group)
        self.create_subscription(MotorSystemState, '/motor/state', self._on_motor_state, qos_profile_sensor_data, callback_group=self._cb_group)
        self.create_subscription(NeckServoState, '/neck/state', self._on_neck_state, qos_profile_sensor_data, callback_group=self._cb_group)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, qos_profile_sensor_data, callback_group=self._cb_group)
        self.create_subscription(LeaseState, '/control/lease/state', self._on_lease_state, latched, callback_group=self._cb_group)
        self.create_subscription(Empty, '/control/stop', self._on_stop, 10, callback_group=self._cb_group)

        self._cli_acquire = self.create_client(AcquireLease, '/control/lease/acquire', callback_group=self._cb_group)
        self._cli_heartbeat = self.create_client(HeartbeatLease, '/control/lease/heartbeat', callback_group=self._cb_group)
        self._cli_release = self.create_client(ReleaseLease, '/control/lease/release', callback_group=self._cb_group)

        self._srv_list = self.create_service(ListActions, '/playback/list_actions', self._on_list_actions, callback_group=self._cb_group)
        self._srv_cancel = self.create_service(CancelPlayback, '/playback/cancel', self._on_cancel_service, callback_group=self._cb_group)
        self._action_server = ActionServer(
            self,
            PlayAction,
            '/playback/play_action',
            execute_callback=self._execute_play_action,
            goal_callback=self._on_goal,
            handle_accepted_callback=self._on_goal_accepted,
            cancel_callback=self._on_action_cancel,
            callback_group=self._cb_group,
        )

        self._publish_status(self._last_status)
        self.get_logger().info(f'action_player 已就绪 (actions_dir={self._actions_dir or "none"})')

    # ---------------- Subscriptions ----------------

    def _on_control_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self._state_lock:
            self._ctrl_status = data
            self._ctrl_status_mono = time.monotonic()
            self._ctrl_status_seq += 1
            if self._watch_tid > 0 and isinstance(data, dict) and str(data.get('mode') or '') != 'follow':
                self._watch_saw_non_follow = True

    def _on_tx_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self._state_lock:
            self._tx_status = data
            self._tx_status_mono = time.monotonic()

    def _on_motor_state(self, msg: MotorSystemState) -> None:
        # 200 Hz 回调只保存原始 ROS 消息引用，推迟到预检读取时再按需反射转换，避免空载吃满 Python CPU。
        with self._state_lock:
            self._motor_state_raw = msg
            self._motor_state = None
            self._motor_state_mono = time.monotonic()

    def _on_neck_state(self, msg: NeckServoState) -> None:
        with self._state_lock:
            self._neck_state_raw = msg
            self._neck_state = None
            self._neck_state_mono = time.monotonic()

    def _on_neck_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self._state_lock:
            self._neck_status = data
            self._neck_status_mono = time.monotonic()

    def _on_joint_states(self, msg: JointState) -> None:
        with self._state_lock:
            for name, pos in zip(msg.name, msg.position):
                if math.isfinite(pos):
                    self._joint_positions[str(name)] = float(pos)

    def _on_lease_state(self, msg: LeaseState) -> None:
        state = {
            'owner_id': str(msg.owner_id),
            'owner_label': str(msg.owner_label),
            'owner_source': str(msg.owner_source),
            'active_controllers': int(msg.active_controllers),
            'epoch': int(msg.epoch),
        }
        with self._state_lock:
            self._lease_state = state
        cancel_channels: tuple[bool, bool, int] | None = None
        with self._run_lock:
            # Invalidate cached ROS token if arbiter moved past our epoch
            if self._ros_lease_token and (
                state['owner_id'] != ROS_MANAGED_OWNER_ID
                or state['epoch'] != self._ros_lease_epoch
                or state['active_controllers'] == 0
            ):
                self._ros_lease_token = ''
                self._ros_lease_epoch = 0

            for slot in list(self._slots_by_uuid.values()):
                if not slot.owner_id:
                    continue
                if (
                    state['epoch'] != slot.lease_epoch
                    or state['owner_id'] != slot.owner_id
                    or state['active_controllers'] == 0
                ):
                    if not slot.abort_code:
                        slot.abort_code = 'lease_lost'
                        slot.abort_message = '控制权已丢失、过期或被抢占'
                    slot.cancel_event.set()
                    if slot.motion_job_id:
                        self._motion_jobs.cancel(slot.motion_job_id)
                    if slot is self._active_run:
                        cancel_channels = (slot.active_has_body, slot.active_has_neck, slot.active_tid)
        if cancel_channels is not None:
            self._cancel_channels(*cancel_channels)

    def _resolve_stop_reason(
        self,
        tid: int,
        start_ctrl_seq: int,
        start_stop_policy_id: int,
        fallback_msg: str,
        *,
        wait_for_status: bool = True,
    ) -> str:
        """Bind stop attribution to stop_policy_request_id / failed trajectory receipt."""
        deadline = time.monotonic() + (0.08 if wait_for_status else 0.0)
        while True:
            with self._state_lock:
                ctrl = dict(self._ctrl_status) if self._ctrl_status else None
                ctrl_seq = self._ctrl_status_seq
            if ctrl is not None:
                raw_stop_id = ctrl.get('stop_policy_request_id')
                stop_id_advanced = raw_stop_id is not None and int(raw_stop_id) != start_stop_policy_id
                mode = str(ctrl.get('mode') or '')
                tstate = ctrl.get('trajectory_state') or {}
                rec_tid = int(tstate.get('trajectory_id') or 0)
                traj_failed = (
                    rec_tid == tid
                    and not bool(tstate.get('active', False))
                    and not bool(tstate.get('completed', False))
                )
                fresh_status = ctrl_seq > start_ctrl_seq
                if stop_id_advanced or (fresh_status and (mode in ('stopping', 'error') or traj_failed)):
                    if stop_id_advanced:
                        if ctrl.get('stop_explicit') is True:
                            return fallback_msg
                        stop_reason = str(ctrl.get('stop_reason') or '').strip()
                        if stop_reason:
                            return stop_reason
                    reject = str(ctrl.get('reject') or '').strip()
                    reason = str(ctrl.get('reason') or '').strip()
                    if reject and (stop_id_advanced or mode in ('stopping', 'error') or traj_failed):
                        return reject
                    if reason == '显式停止':
                        return fallback_msg
                    if (
                        reason
                        and reason != '控制器及旧 JTC goal 已确认停止'
                        and (stop_id_advanced or mode in ('stopping', 'error') or traj_failed)
                    ):
                        return reason
                    if stop_id_advanced or mode == 'stopped':
                        return fallback_msg
            if time.monotonic() >= deadline:
                return fallback_msg
            time.sleep(0.01)

    def _on_stop(self, _msg: Empty) -> None:
        with self._run_lock:
            self._stop_seq += 1
            for slot in list(self._slots_by_uuid.values()):
                if not slot.abort_code:
                    slot.abort_code = 'stopped'
                    slot.abort_message = '已触发全局软急停 /control/stop'
                slot.cancel_event.set()
                if slot.motion_job_id:
                    self._motion_jobs.cancel(slot.motion_job_id)

    # ---------------- Helpers ----------------

    def _make_idle_status(self) -> PlaybackStatus:
        st = PlaybackStatus()
        st.phase = 'idle'
        st.speed = 1.0
        st.updated_at_ms = _now_ms()
        return st

    def _publish_status(self, status: PlaybackStatus) -> None:
        status.updated_at_ms = _now_ms()
        self._last_status = status
        self._status_pub.publish(status)

    def _call_sync(self, client: Any, req: Any, timeout_s: float = 3.0) -> Any:
        if not client.wait_for_service(timeout_sec=min(1.5, timeout_s)):
            return None
        fut = client.call_async(req)
        ev = threading.Event()
        fut.add_done_callback(lambda _f: ev.set())
        if not ev.wait(timeout=timeout_s):
            return None
        try:
            return fut.result()
        except Exception:
            return None

    def _active_model(self, requested: str = '') -> str:
        req = (requested or '').strip()
        if req:
            return req
        with self._state_lock:
            tx_model = str((self._tx_status or {}).get('model') or '').strip()
            ctrl_model = str((self._ctrl_status or {}).get('model') or '').strip()
            neck_model = str((self._neck_status or {}).get('model') or '').strip()
        return tx_model or ctrl_model or neck_model or self._default_model

    def _get_neck_config(self, model: str) -> NeckConfig | None:
        if not model:
            return None
        with self._state_lock:
            if model in self._neck_config_cache:
                return self._neck_config_cache[model]
        cfg: NeckConfig | None = None
        if self._model_dir:
            neck_path = find_neck_config(self._model_dir, model)
            if neck_path is not None:
                try:
                    cfg = load_neck_config(neck_path)
                except Exception as exc:
                    self.get_logger().warning(f'加载独立颈部配置失败 ({neck_path}): {exc}')
        with self._state_lock:
            self._neck_config_cache[model] = cfg
        return cfg

    def _load_standard_pose(self, model: str) -> dict[str, float]:
        if not self._models_root:
            raise FileNotFoundError(f'模型目录未就绪，无法读取 {model} 的 standing.json')
        path = Path(self._models_root) / model / 'config' / 'standing.json'
        if not path.is_file():
            raise FileNotFoundError(f'模型 {model} 缺少标准姿态配置 standing.json')
        doc = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(doc, dict):
            raise ValueError('standing.json 格式错误（须为关节角度映射对象）')
        out: dict[str, float] = {}
        for k, v in doc.items():
            fv = float(v)
            if not math.isfinite(fv):
                raise ValueError(f'standing.json 关节 {k} 角度非法')
            out[str(k)] = fv
        return out

    def _get_model_meta(self, model: str) -> dict[str, Any] | None:
        if not model:
            return None
        with self._state_lock:
            cached = self._model_meta_cache.get(model)
        if cached is not None:
            return cached
        try:
            meta = model_transmissions(model, self._models_root)
            with self._state_lock:
                self._model_meta_cache[model] = meta
            return meta
        except Exception:
            return None

    def _urdf_text_for_model(self, model: str) -> str:
        if not self._models_root or not model:
            raise FileNotFoundError(f'无法定位模型 {model} 的 URDF')
        path = Path(self._models_root) / model / 'urdf' / f'{model}.urdf'
        if not path.is_file():
            raise FileNotFoundError(f'模型 URDF 不存在: {path}')
        return path.read_text(encoding='utf-8')

    def _get_collision_pusher(self, model: str) -> tuple[Any, dict[str, tuple[float, float]], Any]:
        """Load & cache (SelfCollisionPusher, joint_limits_map, CoupledLimits) for model.

        Fails closed (raises PlannerError) if collision assets are incomplete or invalid;
        returns (None, {}, None) only when a model legitimately defines no collision URDF/SRDF pair.
        """
        if not self._models_root or not model:
            return None, {}, None
        with self._state_lock:
            cached = self._collision_pusher_cache.get(model)
        if cached is not None:
            return cached
        urdf_path = Path(self._models_root) / model / 'urdf' / f'{model}.urdf'
        if not urdf_path.is_file():
            raise PlannerError(f'模型 URDF 不存在: {urdf_path}', code='self_collision')
        try:
            import xml.etree.ElementTree as ET
            import yaml
            from motor_hardware_interface.self_collision_pusher import (
                SelfCollisionPusher,
                resolve_collision_assets,
            )
            from robot_transmission.coupled_limits import CoupledLimits

            col_urdf, col_srdf = resolve_collision_assets(urdf_path)
            if not col_urdf:
                pair: tuple[Any, dict[str, tuple[float, float]], Any] = (None, {}, None)
            else:
                pusher = SelfCollisionPusher(urdf_path, col_urdf, col_srdf)
                lim_map: dict[str, tuple[float, float]] = {}
                root = ET.parse(urdf_path).getroot()
                for j in root.findall('joint'):
                    jname = j.get('name') or ''
                    lim = j.find('limit')
                    if jname and lim is not None and lim.get('lower') is not None and lim.get('upper') is not None:
                        lim_map[jname] = (float(lim.get('lower')), float(lim.get('upper')))
                workspace = None
                cl_path = Path(self._models_root) / model / 'config' / 'coupled_limits.yaml'
                if cl_path.is_file():
                    cl_doc = yaml.safe_load(cl_path.read_text(encoding='utf-8')) or {}
                    for jname, bounds in (cl_doc.get('joint_limits') or {}).items():
                        if jname in lim_map and isinstance(bounds, list) and len(bounds) == 2:
                            lim_map[jname] = (max(lim_map[jname][0], float(bounds[0])),
                                              min(lim_map[jname][1], float(bounds[1])))
                    cl_groups = {
                        gname: gspec
                        for gname, gspec in (cl_doc.get('coupled_limits') or {}).items()
                        if set(gspec.get('joints') or []).issubset(lim_map)
                    }
                    neck_path = Path(self._models_root) / model / 'config' / 'neck.yaml'
                    if neck_path.is_file():
                        neck_doc = (yaml.safe_load(neck_path.read_text(encoding='utf-8')) or {}).get('neck') or {}
                        for jname, bounds in (neck_doc.get('joint_limits') or {}).items():
                            if jname in lim_map and isinstance(bounds, list) and len(bounds) == 2:
                                lim_map[jname] = (max(lim_map[jname][0], float(bounds[0])),
                                                  min(lim_map[jname][1], float(bounds[1])))
                        for gname, gspec in (neck_doc.get('coupled_limits') or {}).items():
                            if set(gspec.get('joints') or []).issubset(lim_map):
                                cl_groups[gname] = gspec
                    if cl_groups:
                        workspace = CoupledLimits(cl_groups, list(lim_map))
                pair = (pusher, lim_map, workspace)
        except PlannerError:
            raise
        except Exception as exc:
            raise PlannerError(f'初始化自碰撞保护失败（{model}）：{exc}', code='self_collision') from exc
        with self._state_lock:
            self._collision_pusher_cache[model] = pair
        return pair

    def _next_tid(self) -> int:
        with self._state_lock:
            pending = set((self._ctrl_status or {}).get('pending_goal_ids') or [])
            traj_st = (self._ctrl_status or {}).get('trajectory_state') or {}
            active_id = int(traj_st.get('trajectory_id') or 0) if traj_st.get('active') else 0
        for _ in range(100):
            self._tid_seq = (self._tid_seq % 0xFFFFFFFE) + 1
            if self._tid_seq not in pending and self._tid_seq != active_id:
                return self._tid_seq
        return self._tid_seq

    def _cancel_body(self, tid: int = 0) -> None:
        msg = JointTrajectory()
        if tid > 0:
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = f'workbench-trajectory-cancel/{int(tid)}'
        self._traj_pub.publish(msg)

    def _cancel_neck(self, tid: int = 0) -> None:
        if tid > 0:
            msg = JointTrajectory()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = f'neck-trajectory/{int(tid)}'
            self._neck_traj_pub.publish(msg)
        else:
            self._neck_stop_pub.publish(Empty())

    def _cancel_channels(self, has_body: bool, has_neck: bool, tid: int = 0) -> None:
        if has_body:
            self._cancel_body(tid)
        if has_neck:
            self._cancel_neck(tid)

    def _publish_empty_trajectory(self) -> None:
        self._cancel_body(0)
        self._cancel_neck(0)

    @staticmethod
    def _split_plan(
        plan: PlannedTrajectory,
        neck_joint_set: set[str],
    ) -> tuple[PlannedTrajectory | None, PlannedTrajectory | None]:
        body_idx = [i for i, n in enumerate(plan.names) if n not in neck_joint_set]
        neck_idx = [i for i, n in enumerate(plan.names) if n in neck_joint_set]

        def _slice(indices: list[int], ids: list[int]) -> PlannedTrajectory | None:
            if not indices:
                return None
            pts = [
                PlannedPoint(
                    positions=[p.positions[i] for i in indices],
                    velocities=[p.velocities[i] for i in indices] if p.velocities else [],
                    time_from_start_ns=p.time_from_start_ns,
                    accelerations=[p.accelerations[i] for i in indices] if p.accelerations else [],
                )
                for p in plan.points
            ]
            return PlannedTrajectory(
                ids=ids,
                names=[plan.names[i] for i in indices],
                points=pts,
                time_scale=plan.time_scale,
                limit_clamped=plan.limit_clamped,
                total_joint_count=len(indices),
                duration_ms=plan.duration_ms,
                raw_linear=plan.raw_linear,
                align_ms=plan.align_ms,
                rounds_per_chunk=plan.rounds_per_chunk,
                round_end_ms=list(plan.round_end_ms),
                chunk_wrap_ms=plan.chunk_wrap_ms,
                collision_clamped=plan.collision_clamped,
            )

        return _slice(body_idx, list(plan.ids)), _slice(neck_idx, [])

    def _publish_body_plan(self, plan: PlannedTrajectory, tid: int, sync_time_ns: int) -> None:
        msg = JointTrajectory()
        msg.header.stamp.sec = int(sync_time_ns // 1_000_000_000)
        msg.header.stamp.nanosec = int(sync_time_ns % 1_000_000_000)
        prefix = 'workbench-trajectory-linear' if plan.raw_linear else 'workbench-trajectory'
        msg.header.frame_id = f'{prefix}/{tid}'
        msg.joint_names = list(plan.names)
        pts: list[JointTrajectoryPoint] = []
        for p in plan.points:
            jp = JointTrajectoryPoint()
            jp.positions = list(p.positions)
            jp.velocities = list(p.velocities)
            if p.accelerations:
                jp.accelerations = list(p.accelerations)
            jp.time_from_start.sec = int(p.time_from_start_ns // 1_000_000_000)
            jp.time_from_start.nanosec = int(p.time_from_start_ns % 1_000_000_000)
            pts.append(jp)
        msg.points = pts
        self._traj_pub.publish(msg)

    def _publish_neck_plan(self, plan: PlannedTrajectory, tid: int) -> None:
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'neck-trajectory/{tid}'
        msg.joint_names = list(plan.names)
        pts: list[JointTrajectoryPoint] = []
        for p in plan.points:
            jp = JointTrajectoryPoint()
            jp.positions = list(p.positions)
            jp.velocities = list(p.velocities)
            if p.accelerations:
                jp.accelerations = list(p.accelerations)
            jp.time_from_start.sec = int(p.time_from_start_ns // 1_000_000_000)
            jp.time_from_start.nanosec = int(p.time_from_start_ns % 1_000_000_000)
            pts.append(jp)
        msg.points = pts
        self._neck_traj_pub.publish(msg)

    @staticmethod
    def _retime_neck_plan(
        neck_plan: PlannedTrajectory,
        *,
        plan_align_ms: int,
        host_align_ms: int,
        interior_scale: float,
        elapsed_ms: int,
    ) -> PlannedTrajectory | None:
        """Map neck_plan waypoints to the stretched body host timebase starting from elapsed_ms."""
        scale = max(1e-3, float(interior_scale))
        rem_pts: list[PlannedPoint] = []
        for p in neck_plan.points:
            orig_ms = p.time_from_start_ns / 1_000_000.0
            if orig_ms <= plan_align_ms + 1e-6:
                mapped_ms = (
                    (orig_ms / plan_align_ms) * host_align_ms
                    if plan_align_ms > 0
                    else float(host_align_ms)
                )
                vel_div = (host_align_ms / plan_align_ms) if (plan_align_ms > 0 and host_align_ms > 0) else 1.0
            else:
                mapped_ms = host_align_ms + (orig_ms - plan_align_ms) * scale
                vel_div = scale
            rem_ms = mapped_ms - float(elapsed_ms)
            if rem_ms <= 5.0:
                continue
            rem_pts.append(
                PlannedPoint(
                    positions=list(p.positions),
                    velocities=[v / vel_div for v in p.velocities] if p.velocities else [],
                    time_from_start_ns=int(round(rem_ms * 1_000_000.0)),
                    accelerations=[a / (vel_div * vel_div) for a in p.accelerations] if p.accelerations else [],
                )
            )
        if not rem_pts and neck_plan.points:
            last = neck_plan.points[-1]
            rem_pts.append(
                PlannedPoint(
                    positions=list(last.positions),
                    velocities=[0.0 for _ in last.positions],
                    time_from_start_ns=50_000_000,
                    accelerations=[0.0 for _ in last.positions] if last.accelerations else [],
                )
            )
        if not rem_pts:
            return None
        return PlannedTrajectory(
            ids=list(neck_plan.ids),
            names=list(neck_plan.names),
            points=rem_pts,
            time_scale=neck_plan.time_scale * scale,
            limit_clamped=neck_plan.limit_clamped,
            total_joint_count=neck_plan.total_joint_count,
            duration_ms=int(rem_pts[-1].time_from_start_ns // 1_000_000),
            raw_linear=neck_plan.raw_linear,
            align_ms=max(0, host_align_ms - elapsed_ms),
            rounds_per_chunk=neck_plan.rounds_per_chunk,
            round_end_ms=list(neck_plan.round_end_ms),
            chunk_wrap_ms=neck_plan.chunk_wrap_ms,
            collision_clamped=neck_plan.collision_clamped,
        )

    def _source_time_ns(self) -> int:
        with self._state_lock:
            raw = self._motor_state_raw
            if raw is not None:
                stamp = getattr(getattr(raw, 'header', None), 'stamp', None)
                if stamp is not None:
                    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
            return _stamp_ns_from_dict(self._motor_state)

    def _wait_workbench_settled(
        self,
        *,
        old_tid: int = 0,
        stop_policy_id_before: int | None = None,
        cancel_event: threading.Event | None = None,
        timeout_s: float = SETTLE_TIMEOUT_S,
    ) -> tuple[bool, str, str]:
        """Wait for /control/status to confirm no switching/stopping and old tid cleared."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if cancel_event is not None and cancel_event.is_set():
                return False, 'canceled', '已取消'
            with self._state_lock:
                ctrl = dict(self._ctrl_status) if self._ctrl_status else None
            if ctrl is None:
                time.sleep(0.05)
                continue
            mode = str(ctrl.get('mode') or '')
            stop_id = ctrl.get('stop_policy_request_id')
            if mode in ('stopping', 'error'):
                return False, 'stopped', f"控制会话处于停止/异常状态（{ctrl.get('reason') or mode}）"
            if (
                stop_policy_id_before is not None
                and stop_id is not None
                and int(stop_id) != int(stop_policy_id_before)
            ):
                return False, 'stopped', '切换期间触发了安全停止策略，需重新使能'
            pending = set(ctrl.get('pending_goal_ids') or [])
            traj_st = ctrl.get('trajectory_state') or {}
            old_still_active = (
                old_tid > 0
                and (
                    old_tid in pending
                    or (int(traj_st.get('trajectory_id') or 0) == old_tid and bool(traj_st.get('active')))
                )
            )
            if mode != 'switching' and not old_still_active:
                return True, '', ''
            time.sleep(0.05)
        return False, 'busy', '等待旧轨迹取消或控制器切换完成超时'

    # ---------------- Services ----------------

    def _on_list_actions(
        self,
        request: ListActions.Request,
        response: ListActions.Response,
    ) -> ListActions.Response:
        model = self._active_model(request.model)
        response.model = model
        items: list[ActionInfo] = []
        try:
            if self._actions_dir and Path(self._actions_dir).is_dir():
                for entry in list_actions(self._web_root_compat):
                    info = ActionInfo()
                    info.name = str(entry.get('name') or '')
                    info.kind = 'json'
                    err = str(entry.get('error') or '')
                    info.ready = not bool(err)
                    info.cached = info.ready
                    info.target_count = int(entry.get('target_count') or 0)
                    info.point_count = int(entry.get('point_count') or 0)
                    info.duration_ms = int(entry.get('duration_ms') or 0)
                    info.error = err
                    items.append(info)
            if self._motion_jobs.sources():
                bvh_status_by_name: dict[str, dict[str, Any]] = {}
                if model:
                    try:
                        urdf_text = self._urdf_text_for_model(model)
                        statuses = source_statuses(
                            self._motion_jobs,
                            {
                                'model': model,
                                'retargeting': 'generic',
                                'up_axis': 'auto',
                                'scale': 0.01,
                                'urdf_text': urdf_text,
                            },
                        )
                        for s in statuses:
                            if isinstance(s, dict) and s.get('name'):
                                bvh_status_by_name[str(s['name'])] = s
                    except Exception as exc:
                        self.get_logger().warning(f'枚举 BVH 状态降级: {exc}')
                for bvh_name in self._motion_jobs.sources():
                    st = bvh_status_by_name.get(bvh_name, {})
                    info = ActionInfo()
                    info.name = bvh_name
                    info.kind = 'bvh'
                    info.ready = bool(st.get('saved', False))
                    info.cached = bool(st.get('result_cached', False))
                    info.error = '' if info.ready else (str(st.get('error') or '') or '未保存骨骼映射')
                    items.append(info)
            response.ok = True
            response.actions = items
            response.error_message = ''
        except Exception as exc:
            response.ok = False
            response.error_message = str(exc)
        return response

    def _on_cancel_service(
        self,
        request: CancelPlayback.Request,
        response: CancelPlayback.Response,
    ) -> CancelPlayback.Response:
        target_id = (request.run_id or '').strip()
        cancel_channels: tuple[bool, bool, int] | None = None
        with self._run_lock:
            slots = list(self._slots_by_uuid.values())
            if target_id:
                matched = [s for s in slots if s.run_id == target_id]
                if not matched:
                    active_id = self._active_run.run_id if self._active_run else ''
                    response.accepted = False
                    response.run_id = active_id
                    response.error_code = 'not_found'
                    response.error_message = f'未找到运行中的任务 {target_id}'
                    return response
                for slot in matched:
                    if not slot.abort_code:
                        slot.abort_code = 'canceled'
                        slot.abort_message = request.reason or '已取消播放'
                    slot.cancel_event.set()
                    if slot.motion_job_id:
                        self._motion_jobs.cancel(slot.motion_job_id)
                    if slot is self._active_run:
                        cancel_channels = (slot.active_has_body, slot.active_has_neck, slot.active_tid)
                canceled_id = target_id
            else:
                # Wildcard cancel cancels BOTH active AND pending preflight goals (Codex #2).
                for slot in slots:
                    if not slot.abort_code:
                        slot.abort_code = 'canceled'
                        slot.abort_message = request.reason or '已取消播放'
                    slot.cancel_event.set()
                    if slot.motion_job_id:
                        self._motion_jobs.cancel(slot.motion_job_id)
                if self._active_run is not None:
                    cancel_channels = (
                        self._active_run.active_has_body,
                        self._active_run.active_has_neck,
                        self._active_run.active_tid,
                    )
                canceled_id = self._active_run.run_id if self._active_run else (slots[0].run_id if slots else '')
        if cancel_channels is not None:
            self._cancel_channels(*cancel_channels)
        response.accepted = True
        response.run_id = canceled_id
        response.error_code = ''
        response.error_message = ''
        return response

    # ---------------- Action Server ----------------

    def _on_goal(self, _goal_request: PlayAction.Goal) -> GoalResponse:
        # Bound concurrent goals to prevent executor starvation (Codex #4).
        with self._run_lock:
            if len(self._slots_by_uuid) >= MAX_CONCURRENT_GOALS:
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_goal_accepted(self, goal_handle: Any) -> None:
        # Register slot atomically BEFORE execute thread starts (Codex #2).
        goal_uuid = bytes(goal_handle.goal_id.uuid)
        run_id = goal_uuid.hex()[:16]
        with self._run_lock:
            self._slots_by_uuid[goal_uuid] = _GoalSlot(
                goal_uuid=goal_uuid,
                run_id=run_id,
                stop_seq_at_start=self._stop_seq,
            )
        goal_handle.execute()

    def _on_action_cancel(self, goal_handle: Any) -> CancelResponse:
        # Associate cancel strictly by goal UUID; never touch unrelated active runs (Codex #3).
        goal_uuid = bytes(goal_handle.goal_id.uuid)
        cancel_channels = None
        with self._run_lock:
            slot = self._slots_by_uuid.get(goal_uuid)
            if slot is None:
                return CancelResponse.REJECT
            if not slot.abort_code:
                slot.abort_code = 'canceled'
                slot.abort_message = '调用方取消 Action'
            slot.cancel_event.set()
            if slot.motion_job_id:
                self._motion_jobs.cancel(slot.motion_job_id)
            if slot is self._active_run:
                cancel_channels = (slot.active_has_body, slot.active_has_neck, slot.active_tid)
        if cancel_channels is not None:
            self._cancel_channels(*cancel_channels)
        return CancelResponse.ACCEPT

    def _resolve_lease(
        self,
        goal: PlayAction.Goal,
    ) -> tuple[bool, str, str, str, str, int, bool]:
        """Return (ok, error_code, error_message, owner_id, token, epoch, managed_ros)."""
        source = (goal.source or 'ros').strip().lower()
        if source not in ('web', 'http', 'ros'):
            return False, 'invalid_argument', f'不支持的 source: {source}', '', '', 0, False

        cid = (goal.client_id or '').strip()
        tok = (goal.token or '').strip()

        if source in ('web', 'http') or cid:
            if not cid or not tok:
                return False, 'lease_required', '缺少控制权凭证 (client_id / token)', '', '', 0, False
            hb = self._call_sync(self._cli_heartbeat, HeartbeatLease.Request(client_id=cid, token=tok))
            if hb is None:
                return False, 'failed', '控制权仲裁服务 /control/lease/heartbeat 不可达', '', '', 0, False
            if not hb.ok:
                return False, 'lease_required', hb.error_message or '未持有控制权或租约已过期', '', '', 0, False
            return True, '', '', cid, tok, int(hb.lease.epoch), False

        # ROS direct caller with auto-managed fixed identity "ros:action_player"
        with self._run_lock:
            cached_tok = self._ros_lease_token
        if cached_tok:
            hb = self._call_sync(
                self._cli_heartbeat,
                HeartbeatLease.Request(client_id=ROS_MANAGED_OWNER_ID, token=cached_tok),
            )
            if hb is not None and hb.ok:
                with self._run_lock:
                    self._ros_lease_epoch = int(hb.lease.epoch)
                return True, '', '', ROS_MANAGED_OWNER_ID, cached_tok, int(hb.lease.epoch), True

        acq_req = AcquireLease.Request(
            client_id=ROS_MANAGED_OWNER_ID,
            label='ROS ActionPlayer',
            source='ros',
            force=bool(goal.force_lease),
            pin=str(goal.pin or ''),
            ttl_s=0.0,
        )
        acq = self._call_sync(self._cli_acquire, acq_req)
        if acq is None:
            return False, 'failed', '控制权仲裁服务 /control/lease/acquire 不可达', '', '', 0, False
        if not acq.ok:
            code = 'lease_required' if acq.error_code in ('conflict', 'invalid_pin') else (acq.error_code or 'lease_required')
            return False, code, acq.error_message or '获取 ROS 托管控制权失败', '', '', 0, False
        with self._run_lock:
            self._ros_lease_token = str(acq.token)
            self._ros_lease_epoch = int(acq.lease.epoch)
        return True, '', '', ROS_MANAGED_OWNER_ID, str(acq.token), int(acq.lease.epoch), True

    def _build_status(
        self,
        slot: _GoalSlot,
        phase: str,
        *,
        round_num: int = 0,
        segment_index: int = 0,
        trajectory_id: int = 0,
        duration_ms: int = 0,
        elapsed_ms: int = 0,
        progress: float = 0.0,
        detail: str = '',
        error_code: str = '',
        error_message: str = '',
        unprotected: tuple[int, ...] = (),
    ) -> PlaybackStatus:
        st = PlaybackStatus()
        st.run_id = slot.run_id
        st.phase = phase
        st.kind = slot.kind
        st.action_name = slot.action_name
        st.source = slot.source
        st.owner_id = slot.owner_id
        st.model = slot.model
        st.speed = float(slot.speed)
        st.loop = bool(slot.loop)
        st.return_to_zero = bool(slot.return_to_zero)
        st.regions = list(slot.regions)
        st.round = int(round_num)
        st.segment_index = int(segment_index)
        st.trajectory_id = int(trajectory_id)
        st.duration_ms = int(duration_ms)
        st.elapsed_ms = int(elapsed_ms)
        st.progress = float(max(0.0, min(1.0, progress)))
        st.detail = detail
        st.error_code = error_code
        st.error_message = error_message
        st.unprotected_motor_ids = [int(i) for i in unprotected]
        st.updated_at_ms = _now_ms()
        return st

    def _finish_result(
        self,
        goal_handle: Any,
        slot: _GoalSlot,
        *,
        ok: bool,
        final_phase: str,
        error_code: str = '',
        error_message: str = '',
        unprotected: tuple[int, ...] = (),
        rounds_completed: int = 0,
        elapsed_ms: int = 0,
        publish_terminal: bool = True,
    ) -> PlayAction.Result:
        with self._run_lock:
            should_publish = publish_terminal and (self._active_run is slot or self._active_run is None)
        if should_publish:
            st = self._build_status(
                slot,
                final_phase,
                round_num=rounds_completed,
                elapsed_ms=elapsed_ms,
                progress=1.0 if final_phase == 'done' else 0.0,
                detail=error_message if not ok else ('播放完成' if slot.kind == 'action' else '已回初始位并保持'),
                error_code=error_code,
                error_message=error_message,
                unprotected=unprotected,
            )
            self._publish_status(st)
        res = PlayAction.Result()
        res.ok = ok
        res.run_id = slot.run_id
        res.final_phase = final_phase
        res.error_code = error_code
        res.error_message = error_message
        res.unprotected_motor_ids = [int(i) for i in unprotected]
        res.rounds_completed = int(rounds_completed)
        res.elapsed_ms = int(elapsed_ms)
        # Humble Action state machine: ONLY call canceled() when goal is actually CANCELING (Codex #3).
        if final_phase == 'done':
            goal_handle.succeed()
        elif final_phase == 'canceled' and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return res

    def _check_hardware_gate(
        self,
        *,
        model: str,
        model_meta: dict[str, Any] | None,
        target_ids: list[int],
        neck_joints: list[str],
        confirm_unprotected: bool,
    ) -> GateResult:
        if not target_ids and not neck_joints:
            return GateResult(False, 'not_ready', '当前所选播放部位没有可控制的关节')
        now = time.monotonic()
        with self._state_lock:
            tx = dict(self._tx_status) if self._tx_status else None
            tx_age = (now - self._tx_status_mono) * 1000.0 if self._tx_status else None
            ctrl = dict(self._ctrl_status) if self._ctrl_status else None
            ctrl_age = (now - self._ctrl_status_mono) * 1000.0 if self._ctrl_status else None
            ms_raw = self._motor_state_raw
            ms = dict(self._motor_state) if self._motor_state else None
            ms_mono = self._motor_state_mono
            ns_raw = self._neck_state_raw
            ns = dict(self._neck_state) if self._neck_state else None
            ns_mono = self._neck_state_mono
            nst = dict(self._neck_status) if self._neck_status else None
            nst_age = (now - self._neck_status_mono) * 1000.0 if self._neck_status else None

        if ms is None and ms_raw is not None:
            ms = _to_plain(message_to_ordereddict(ms_raw))
            with self._state_lock:
                if self._motor_state_raw is ms_raw:
                    self._motor_state = ms
        ms_age = (now - ms_mono) * 1000.0 if ms is not None else None

        if ns is None and ns_raw is not None:
            ns = _to_plain(message_to_ordereddict(ns_raw))
            with self._state_lock:
                if self._neck_state_raw is ns_raw:
                    self._neck_state = ns
        ns_age = (now - ns_mono) * 1000.0 if ns is not None else None

        if target_ids:
            sess = check_control_session(
                model=model,
                model_meta=model_meta,
                tx_data=tx,
                tx_age_ms=tx_age,
                ctrl_data=ctrl,
                ctrl_age_ms=ctrl_age,
            )
            if not sess.ok:
                return sess
            can_res = check_motors_ready(
                target_ids=target_ids,
                motor_state_data=ms,
                motor_state_age_ms=ms_age,
                confirm_unprotected=confirm_unprotected,
            )
            if not can_res.ok:
                return can_res
        if neck_joints:
            neck_res = check_neck_ready(
                neck_joints=neck_joints,
                neck_data=ns,
                neck_age_ms=ns_age,
                neck_status=nst,
                neck_status_age_ms=nst_age,
            )
            if not neck_res.ok:
                return neck_res
        return GateResult(True)

    def _should_heartbeat_run(self, slot: _GoalSlot, now: float, keepalive_deadline: float | None) -> bool:
        """Keepalive policy (Codex #7):
        - ROS auto-managed lease (`managed_ros_lease=True`): heartbeat throughout goal lifetime
          (including loop=true) because caller does not own the internal token.
        - External credentials (`managed_ros_lease=False`): heartbeat ONLY for finite runs
          (`loop=false`) up to `keepalive_deadline`; external `loop=true` requires caller heartbeat.
        """
        if slot.managed_ros_lease:
            return True
        return (not slot.loop) and (keepalive_deadline is not None) and (now < keepalive_deadline)

    def _run_segment(
        self,
        goal_handle: Any,
        slot: _GoalSlot,
        plan: PlannedTrajectory,
        *,
        phase_label: str,
        round_num: int,
        segment_index: int,
        model_meta: dict[str, Any] | None,
        neck_joint_set: set[str],
        keepalive_deadline: float | None,
        last_hb_mono: list[float],
        round_offset: int = 0,
    ) -> tuple[bool, str, str, int, int]:
        body_plan, neck_plan = self._split_plan(plan, neck_joint_set)
        has_body = body_plan is not None
        has_neck = neck_plan is not None
        if not has_body and not has_neck:
            return False, 'invalid_argument', '轨迹不包含可执行关节', 0, 0

        if has_body:
            settled, scode, smsg = self._wait_workbench_settled(
                old_tid=slot.active_tid,
                stop_policy_id_before=slot.stop_policy_id_at_start,
                cancel_event=slot.cancel_event,
            )
            if not settled:
                return False, slot.abort_code or scode, slot.abort_message or smsg, 0, 0

        # Per-segment strict readiness re-check AFTER settle wait, preserving caller's confirm_unprotected
        seg_gate = self._check_hardware_gate(
            model=slot.model,
            model_meta=model_meta,
            target_ids=body_plan.ids if body_plan is not None else [],
            neck_joints=neck_plan.names if neck_plan is not None else [],
            confirm_unprotected=slot.confirm_unprotected,
        )
        if not seg_gate.ok:
            return False, seg_gate.error_code or 'not_ready', seg_gate.error_message, 0, 0

        sync_ns = self._source_time_ns() if has_body else 0
        if has_body and not sync_ns:
            return False, 'not_ready', '尚未收到 MCU 同步源时间，拒绝发送动作', 0, 0

        tid = self._next_tid()
        effective_duration_ms = plan.duration_ms
        round_ends = plan.round_end_ms or [plan.duration_ms]
        rounds_in_chunk = max(1, int(plan.rounds_per_chunk))

        def _host_timing(host_dur: int, host_first_ms: int) -> tuple[int, float]:
            """Map planned waypoint timestamps to exact host times (handles both seg-0 stretch and global scaling)."""
            plan_align = int(plan.align_ms)
            plan_interior = max(0, int(plan.duration_ms) - plan_align)
            if host_first_ms > 0:
                host_align = int(host_first_ms)
                host_interior = max(0, int(host_dur) - host_align)
                interior_scale = (host_interior / plan_interior) if plan_interior > 0 else 1.0
                return host_align, interior_scale
            stretch = max(0, int(host_dur) - int(plan.duration_ms))
            return plan_align + stretch, 1.0

        def _round_and_completed(rec_el: int, host_dur: int, host_first_ms: int) -> tuple[int, int, int]:
            host_align, interior_scale = _host_timing(host_dur, host_first_ms)
            plan_align = int(plan.align_ms)
            done_in_chunk = 0
            for end_ms in round_ends:
                host_end = host_align + max(0, end_ms - plan_align) * interior_scale
                if rec_el >= host_end - 1e-6:
                    done_in_chunk += 1
            active_idx = min(rounds_in_chunk - 1, done_in_chunk)
            return round_offset + active_idx + 1, done_in_chunk, host_align

        def _detail_for(cur_round: int) -> str:
            detail_prefix = f'第{cur_round}轮 · ' if (slot.loop and cur_round > 0) else ''
            if phase_label == 'returning':
                return f'{detail_prefix}平滑回初始位并保持 · {plan.duration_ms}ms'
            if has_body and has_neck:
                mode_tag = f'机身 JTC + 独立颈部同步{"原始线性" if plan.raw_linear else "单调插值"}播放'
            elif has_neck:
                mode_tag = '独立颈部轨迹播放'
            else:
                mode_tag = f'JTC {"原始线性" if plan.raw_linear else "单调插值"}播放'
            return f'{detail_prefix}{mode_tag} · {plan.duration_ms}ms'

        detail = _detail_for(round_num)

        with self._run_lock:
            if slot.cancel_event.is_set() or goal_handle.is_cancel_requested:
                return False, slot.abort_code or 'canceled', slot.abort_message or '已取消播放', 0, 0
            if self._stop_seq != slot.stop_seq_at_start:
                return False, 'stopped', '发送前检测到全局软急停', 0, 0
            with self._state_lock:
                ls = dict(self._lease_state)
            if (
                ls.get('epoch') != slot.lease_epoch
                or ls.get('owner_id') != slot.owner_id
                or int(ls.get('active_controllers') or 0) == 0
            ):
                return False, 'lease_lost', '发送前检测到控制权已变更或失效', 0, 0
            slot.active_tid = tid
            slot.active_has_body = has_body
            slot.active_has_neck = has_neck
            st = self._build_status(
                slot,
                'aligning' if phase_label == 'playing' else phase_label,
                round_num=round_num,
                segment_index=segment_index,
                trajectory_id=tid,
                duration_ms=effective_duration_ms,
                elapsed_ms=0,
                progress=0.0,
                detail=detail,
            )
            with self._state_lock:
                initial_mode = str((self._ctrl_status or {}).get('mode') or '')
                start_ctrl_seq = self._ctrl_status_seq
                raw_start_stop_id = (self._ctrl_status or {}).get('stop_policy_request_id')
                start_stop_policy_id = int(raw_start_stop_id) if raw_start_stop_id is not None else 0
                self._watch_tid = tid if has_body else 0
                self._watch_saw_non_follow = initial_mode != 'follow'
            self._publish_status(st)
            if body_plan is not None:
                self._publish_body_plan(body_plan, tid, sync_ns)
            if neck_plan is not None:
                try:
                    self._publish_neck_plan(neck_plan, tid)
                except Exception as exc:
                    if body_plan is not None:
                        self._cancel_body(tid)
                    return False, 'failed', f'下发颈部轨迹失败，已取消机身轨迹：{exc}', 0, 0

        started = time.monotonic()
        fb = PlayAction.Feedback()
        fb.status = st
        goal_handle.publish_feedback(fb)

        ack_timeout_s = 5.0
        last_emit = started
        last_completed_in_chunk = 0
        body_done = not has_body
        neck_done = not has_neck
        body_acked = not has_body
        neck_acked = not has_neck
        neck_resynced = False
        body_elapsed_final = 0
        neck_elapsed_final = 0
        try:
            while True:
                now = time.monotonic()
                if goal_handle.is_cancel_requested or slot.cancel_event.is_set() or self._stop_seq != slot.stop_seq_at_start:
                    code = slot.abort_code or ('stopped' if self._stop_seq != slot.stop_seq_at_start else 'canceled')
                    msg = slot.abort_message or ('已触发软急停' if code == 'stopped' else '已取消播放')
                    if code == 'stopped' and has_body:
                        msg = self._resolve_stop_reason(tid, start_ctrl_seq, start_stop_policy_id, msg)
                    if code in ('canceled', 'lease_lost'):
                        self._cancel_channels(has_body and not body_done, has_neck and not neck_done, tid)
                    return False, code, msg, int((now - started) * 1000), last_completed_in_chunk

                if self._should_heartbeat_run(slot, now, keepalive_deadline) and now - last_hb_mono[0] >= HEARTBEAT_INTERVAL_S:
                    hb = self._call_sync(
                        self._cli_heartbeat,
                        HeartbeatLease.Request(client_id=slot.owner_id, token=slot.lease_token),
                        timeout_s=1.5,
                    )
                    last_hb_mono[0] = now
                    if hb is None or not hb.ok:
                        self._cancel_channels(has_body and not body_done, has_neck and not neck_done, tid)
                        return False, 'lease_lost', '控制权续期失败或已丢失', int((now - started) * 1000), last_completed_in_chunk

                with self._state_lock:
                    ctrl = dict(self._ctrl_status) if self._ctrl_status else None
                    ctrl_mono = self._ctrl_status_mono
                    saw_non_follow = self._watch_saw_non_follow
                    neck_st = dict(self._neck_status) if self._neck_status else None
                    neck_st_mono = self._neck_status_mono

                if has_neck and not neck_done:
                    if neck_st is None or (now - neck_st_mono) > 2.5:
                        self._cancel_channels(has_body and not body_done, True, tid)
                        return False, 'failed', '颈部控制节点状态失联/超时，已中止播放', int((now - started) * 1000), last_completed_in_chunk
                    nt = neck_st.get('trajectory_state') or {}
                    nt_tid = int(nt.get('trajectory_id') or 0)
                    if nt_tid == tid:
                        neck_acked = True
                        nt_active = bool(nt.get('active', False))
                        nt_completed = bool(nt.get('completed', False))
                        nt_elapsed = int(nt.get('elapsed_ms') or 0)
                        if not nt_active and nt_completed:
                            neck_done = True
                            neck_elapsed_final = nt_elapsed
                        elif not nt_active and not nt_completed:
                            reason = str(neck_st.get('reject') or '颈部轨迹执行中断/失败')
                            if has_body and not body_done:
                                self._cancel_body(tid)
                            return False, 'failed', reason, nt_elapsed, last_completed_in_chunk
                        elif not has_body and now - last_emit >= 0.1:
                            cur_round, done_in_chunk, align_threshold_ms = _round_and_completed(
                                nt_elapsed, effective_duration_ms, 0,
                            )
                            last_completed_in_chunk = done_in_chunk
                            cur_phase = (
                                phase_label
                                if (phase_label == 'returning' or nt_elapsed >= align_threshold_ms)
                                else 'aligning'
                            )
                            prog = (nt_elapsed / effective_duration_ms) if effective_duration_ms > 0 else 0.0
                            st = self._build_status(
                                slot,
                                cur_phase,
                                round_num=cur_round if phase_label == 'playing' else round_num,
                                segment_index=segment_index,
                                trajectory_id=tid,
                                duration_ms=effective_duration_ms,
                                elapsed_ms=nt_elapsed,
                                progress=prog,
                                detail=_detail_for(cur_round if phase_label == 'playing' else round_num),
                            )
                            self._publish_status(st)
                            fb = PlayAction.Feedback()
                            fb.status = st
                            goal_handle.publish_feedback(fb)
                            last_emit = now
                    elif nt_tid > 0 and bool(nt.get('active', False)) and nt_tid != tid:
                        if has_body and not body_done:
                            self._cancel_body(tid)
                        return False, 'preempted_external', f'检测到外部颈部轨迹 {nt_tid} 接管', int((now - started) * 1000), last_completed_in_chunk

                if has_body and not body_done:
                    if ctrl is None or (now - ctrl_mono) > 2.5:
                        self._cancel_channels(True, has_neck and not neck_done, tid)
                        return False, 'failed', '机身控制器状态失联/超时，已中止播放', int((now - started) * 1000), last_completed_in_chunk
                    mode = str(ctrl.get('mode') or '')
                    if mode == 'follow' and saw_non_follow:
                        if has_neck and not neck_done:
                            self._cancel_neck(tid)
                        return False, 'preempted_external', '控制权已被外部跟随模式接管', int((now - started) * 1000), last_completed_in_chunk
                    raw_cur_stop_id = ctrl.get('stop_policy_request_id')
                    stop_id_advanced = raw_cur_stop_id is not None and int(raw_cur_stop_id) != start_stop_policy_id
                    if mode in ('stopping', 'error') or stop_id_advanced:
                        if has_neck and not neck_done:
                            self._cancel_neck(tid)
                        msg = self._resolve_stop_reason(
                            tid,
                            start_ctrl_seq,
                            start_stop_policy_id,
                            '已触发全局软急停 /control/stop',
                            wait_for_status=False,
                        )
                        return False, 'stopped', msg, int((now - started) * 1000), last_completed_in_chunk
                    tstate = ctrl.get('trajectory_state') or {}
                    rec_tid = int(tstate.get('trajectory_id') or 0)
                    if rec_tid == tid:
                        body_acked = True
                        host_total = int(tstate.get('total_ms') or 0)
                        host_first = int(tstate.get('first_point_ms') or 0)
                        if host_total > 0:
                            effective_duration_ms = max(plan.duration_ms, host_total)
                        rec_elapsed = int(tstate.get('elapsed_ms') or 0)
                        if (
                            has_neck
                            and not neck_done
                            and not neck_resynced
                            and neck_plan is not None
                            and (host_total > plan.duration_ms + 20 or (host_first > 0 and host_first > plan.align_ms + 20))
                        ):
                            host_align, interior_scale = _host_timing(effective_duration_ms, host_first)
                            retimed = self._retime_neck_plan(
                                neck_plan,
                                plan_align_ms=int(plan.align_ms),
                                host_align_ms=host_align,
                                interior_scale=interior_scale,
                                elapsed_ms=rec_elapsed,
                            )
                            if retimed is not None:
                                with self._run_lock:
                                    if (
                                        slot is not self._active_run
                                        or slot.cancel_event.is_set()
                                        or goal_handle.is_cancel_requested
                                        or self._stop_seq != slot.stop_seq_at_start
                                    ):
                                        self._cancel_channels(True, True, tid)
                                        return False, slot.abort_code or 'canceled', slot.abort_message or '重定时前已取消或被抢占', int((now - started) * 1000), last_completed_in_chunk
                                    with self._state_lock:
                                        ls_rt = dict(self._lease_state)
                                    if (
                                        ls_rt.get('epoch') != slot.lease_epoch
                                        or ls_rt.get('owner_id') != slot.owner_id
                                        or int(ls_rt.get('active_controllers') or 0) == 0
                                    ):
                                        self._cancel_channels(True, True, tid)
                                        return False, 'lease_lost', '重定时前检测到控制权已变更或失效', int((now - started) * 1000), last_completed_in_chunk
                                    try:
                                        self._publish_neck_plan(retimed, tid)
                                    except Exception as exc:
                                        self._cancel_channels(True, True, tid)
                                        return False, 'failed', f'重定时下发颈部轨迹失败，已取消双路：{exc}', int((now - started) * 1000), last_completed_in_chunk
                            neck_resynced = True
                        rec_active = bool(tstate.get('active', False))
                        rec_completed = bool(tstate.get('completed', False))
                        cur_round, done_in_chunk, align_threshold_ms = _round_and_completed(
                            rec_elapsed, effective_duration_ms, host_first,
                        )
                        last_completed_in_chunk = done_in_chunk
                        if not rec_active and rec_completed and rec_elapsed >= effective_duration_ms:
                            body_done = True
                            body_elapsed_final = rec_elapsed
                        elif not rec_active and not rec_completed:
                            if has_neck and not neck_done:
                                self._cancel_neck(tid)
                            reason = str(ctrl.get('reject') or ctrl.get('reason') or 'JTC 未成功（取消/拒绝/执行失败）')
                            return False, 'failed', reason, rec_elapsed, last_completed_in_chunk
                        elif now - last_emit >= 0.1:
                            cur_phase = (
                                phase_label
                                if (phase_label == 'returning' or rec_elapsed >= align_threshold_ms)
                                else 'aligning'
                            )
                            prog = (rec_elapsed / effective_duration_ms) if effective_duration_ms > 0 else 0.0
                            st = self._build_status(
                                slot,
                                cur_phase,
                                round_num=cur_round if phase_label == 'playing' else round_num,
                                segment_index=segment_index,
                                trajectory_id=tid,
                                duration_ms=effective_duration_ms,
                                elapsed_ms=rec_elapsed,
                                progress=prog,
                                detail=_detail_for(cur_round if phase_label == 'playing' else round_num),
                            )
                            self._publish_status(st)
                            fb = PlayAction.Feedback()
                            fb.status = st
                            goal_handle.publish_feedback(fb)
                            last_emit = now
                    elif rec_tid > 0 and bool(tstate.get('active', False)) and rec_tid != tid:
                        if has_neck and not neck_done:
                            self._cancel_neck(tid)
                        return False, 'preempted_external', f'检测到外部轨迹 {rec_tid} 接管', int((now - started) * 1000), last_completed_in_chunk

                if body_done and neck_done:
                    return True, '', '', max(body_elapsed_final, neck_elapsed_final), rounds_in_chunk

                if (not body_acked or not neck_acked) and (now - started) >= ack_timeout_s:
                    self._cancel_channels(has_body and not body_done, has_neck and not neck_done, tid)
                    missing = []
                    if not body_acked:
                        missing.append('机身控制器')
                    if not neck_acked:
                        missing.append('颈部控制器')
                    return False, 'failed', f'等待{"与".join(missing)}确认轨迹超时', int((now - started) * 1000), last_completed_in_chunk

                if now >= started + (effective_duration_ms / 1000.0) + TRAJ_TIMEOUT_PAD_S:
                    self._cancel_channels(has_body and not body_done, has_neck and not neck_done, tid)
                    return False, 'failed', '等待轨迹执行回执超时', int((now - started) * 1000), last_completed_in_chunk
                time.sleep(0.05)
        finally:
            with self._state_lock:
                if self._watch_tid == tid:
                    self._watch_tid = 0
                    self._watch_saw_non_follow = False

    def _check_aborted_before_active(self, goal_handle: Any, slot: _GoalSlot) -> tuple[bool, str, str]:
        with self._run_lock:
            if slot.cancel_event.is_set() or goal_handle.is_cancel_requested:
                return True, slot.abort_code or 'canceled', slot.abort_message or '预检期间已取消'
            if self._stop_seq != slot.stop_seq_at_start:
                return True, 'stopped', '预检期间检测到全局软急停'
        return False, '', ''

    def _execute_play_action(self, goal_handle: Any) -> PlayAction.Result:
        goal: PlayAction.Goal = goal_handle.request
        goal_uuid = bytes(goal_handle.goal_id.uuid)
        t_start = time.monotonic()

        with self._run_lock:
            slot = self._slots_by_uuid.get(goal_uuid)
            if slot is None:
                slot = _GoalSlot(
                    goal_uuid=goal_uuid,
                    run_id=goal_uuid.hex()[:16],
                    stop_seq_at_start=self._stop_seq,
                )
                self._slots_by_uuid[goal_uuid] = slot

        rounds_completed = 0
        try:
            # Immediate abort check if canceled/stopped before execute even began (Codex #2)
            aborted, acode, amsg = self._check_aborted_before_active(goal_handle, slot)
            if aborted:
                return self._finish_result(
                    goal_handle, slot, ok=False,
                    final_phase='canceled' if acode == 'canceled' else 'error',
                    error_code=acode, error_message=amsg, publish_terminal=True,
                )

            kind = (goal.kind or 'action').strip().lower()
            if kind not in ('action', 'return_to_zero', 'return_to_standard'):
                return self._finish_result(
                    goal_handle, slot, ok=False, final_phase='error',
                    error_code='invalid_argument', error_message=f'不支持的播放类型: {kind}',
                    publish_terminal=False,
                )
            action_name = (goal.action_name or '').strip() if kind == 'action' else ''
            if kind == 'action' and not action_name:
                return self._finish_result(
                    goal_handle, slot, ok=False, final_phase='error',
                    error_code='invalid_argument', error_message='action_name 不能为空',
                    publish_terminal=False,
                )
            speed = float(goal.speed) if goal.speed > 0 else 1.0
            if not math.isfinite(speed) or speed <= 0.0:
                return self._finish_result(
                    goal_handle, slot, ok=False, final_phase='error',
                    error_code='invalid_argument', error_message='播放速度必须为正数',
                    publish_terminal=False,
                )
            loop = bool(goal.loop) if kind == 'action' else False
            return_to_zero = bool(goal.return_to_zero) if kind == 'action' else False
            regions_list = [str(r) for r in (goal.regions or []) if str(r)]
            joint_names_req = [str(j).strip() for j in (getattr(goal, 'joint_names', None) or []) if str(j).strip()]
            if any(r not in BODY_REGIONS for r in regions_list):
                return self._finish_result(
                    goal_handle, slot, ok=False, final_phase='error',
                    error_code='invalid_argument', error_message=f'包含无效部位名: {regions_list}',
                    publish_terminal=False,
                )
            regions_set: set[str] | None = set(regions_list) if regions_list else None

            # 1) Lease validation / auto-managed ROS lease
            ok_l, lcode, lmsg, owner_id, token, lease_epoch, managed_ros = self._resolve_lease(goal)
            if not ok_l:
                return self._finish_result(
                    goal_handle, slot, ok=False, final_phase='error',
                    error_code=lcode, error_message=lmsg, publish_terminal=False,
                )

            # Re-check cancel/stop after lease RPC before touching active run! (Codex #2)
            aborted, acode, amsg = self._check_aborted_before_active(goal_handle, slot)
            if aborted:
                return self._finish_result(
                    goal_handle, slot, ok=False,
                    final_phase='canceled' if acode == 'canceled' else 'error',
                    error_code=acode, error_message=amsg, publish_terminal=True,
                )

            # Populate slot metadata before preemption
            slot.owner_id = owner_id
            slot.source = (goal.source or 'ros').strip().lower()
            slot.kind = kind
            slot.action_name = action_name
            slot.confirm_unprotected = bool(goal.confirm_unprotected)
            slot.speed = speed
            slot.loop = loop
            slot.return_to_zero = return_to_zero
            slot.regions = regions_list
            slot.lease_token = token
            slot.lease_epoch = lease_epoch
            slot.managed_ros_lease = managed_ros
            slot.release_on_finish = bool(goal.release_lease_on_finish)

            # 2) Concurrency / preempt check
            prev_run: _GoalSlot | None = None
            with self._run_lock:
                if self._active_run is not None:
                    if not goal.preempt:
                        return self._finish_result(
                            goal_handle, slot, ok=False, final_phase='error',
                            error_code='busy',
                            error_message=f'动作 {self._active_run.action_name or self._active_run.kind} 正在播放中',
                            publish_terminal=False,
                        )
                    prev_run = self._active_run
                    if not prev_run.abort_code:
                        prev_run.abort_code = 'canceled'
                        prev_run.abort_message = '被新动作打断'
                    prev_run.cancel_event.set()
                    if prev_run.motion_job_id:
                        self._motion_jobs.cancel(prev_run.motion_job_id)
                    self._cancel_channels(
                        prev_run.active_has_body,
                        prev_run.active_has_neck,
                        prev_run.active_tid,
                    )

            if prev_run is not None:
                prev_run.finished_event.wait(timeout=SETTLE_TIMEOUT_S)
                settled, scode, smsg = self._wait_workbench_settled(
                    old_tid=prev_run.active_tid,
                    cancel_event=slot.cancel_event,
                )
                if not settled:
                    return self._finish_result(
                        goal_handle, slot, ok=False,
                        final_phase='canceled' if scode == 'canceled' else 'error',
                        error_code=scode, error_message=smsg, publish_terminal=True,
                    )

            # 3) Promote slot to active run atomically after re-checking cancel/stop
            model = self._active_model(goal.model)
            model_meta = self._get_model_meta(model)
            with self._state_lock:
                tx_snap = dict(self._tx_status) if self._tx_status else None
                ctrl_snap = dict(self._ctrl_status) if self._ctrl_status else None
                stop_policy_id = ctrl_snap.get('stop_policy_request_id') if ctrl_snap else None
            slot.model = model
            slot.stop_policy_id_at_start = int(stop_policy_id) if stop_policy_id is not None else None

            with self._run_lock:
                aborted, acode, amsg = self._check_aborted_before_active(goal_handle, slot)
                if aborted:
                    return self._finish_result(
                        goal_handle, slot, ok=False,
                        final_phase='canceled' if acode == 'canceled' else 'error',
                        error_code=acode, error_message=amsg, publish_terminal=True,
                    )
                if self._active_run is not None:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='busy', error_message='已有其他播放任务正在启动',
                        publish_terminal=False,
                    )
                self._active_run = slot

            last_hb_mono = [time.monotonic()]
            align_ms = round(ALIGN_MS / speed) if speed < 1.0 else ALIGN_MS
            neck_cfg = self._get_neck_config(model)
            neck_joint_names = list(neck_cfg.joints) if neck_cfg is not None else []
            neck_joint_set = set(neck_joint_names)
            groups = control_groups_for(model_meta, tx_snap)
            planning_groups = list(groups)
            if neck_joint_names:
                planning_groups.append({'name': 'neck', 'joints': list(neck_joint_names), 'motors': []})
            body_controlled = list((tx_snap or {}).get('joint_names') or [])
            all_controlled = list(body_controlled) + [j for j in neck_joint_names if j not in body_controlled]
            vel_limits = dict((tx_snap or {}).get('joint_velocity_limits') or {})
            if neck_cfg is not None:
                neck_max_vel = float(neck_cfg.motion_limits.get('max_velocity_rad_s', 1.5))
                for nj in neck_joint_names:
                    vel_limits.setdefault(nj, neck_max_vel)

            # 4) Plan & hardware pre-flight checks
            plan: PlannedTrajectory
            if kind in ('return_to_zero', 'return_to_standard'):
                is_standard = kind == 'return_to_standard'
                pose_label = '标准姿态' if is_standard else '标定零位'
                if not all_controlled:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='not_ready', error_message=f'尚未收到可控关节列表，无法回到{pose_label}',
                    )
                standard_pose: dict[str, float] = {}
                if is_standard:
                    try:
                        standard_pose = self._load_standard_pose(model)
                    except FileNotFoundError as exc:
                        return self._finish_result(
                            goal_handle, slot, ok=False, final_phase='error',
                            error_code='not_found', error_message=str(exc),
                        )
                    except Exception as exc:
                        return self._finish_result(
                            goal_handle, slot, ok=False, final_phase='error',
                            error_code='invalid_argument', error_message=f'读取标准姿态失败: {exc}',
                        )
                cset = set(all_controlled)
                if joint_names_req:
                    # Exact joint selection for partial return (Codex #6)
                    dedup_req = list(dict.fromkeys(joint_names_req))
                    missing = [n for n in dedup_req if n not in cset]
                    if missing:
                        return self._finish_result(
                            goal_handle, slot, ok=False, final_phase='error',
                            error_code='invalid_argument',
                            error_message=f'目标关节未接入当前控制会话: {", ".join(missing)}',
                        )
                    req_set = set(dedup_req)
                    # Reject partial coupled groups (including 3-DoF neck RBF group)
                    for g in planning_groups:
                        g_joints = [str(j) for j in (g.get('joints') or [])]
                        if any(j in req_set for j in g_joints) and not all(j in req_set for j in g_joints):
                            return self._finish_result(
                                goal_handle, slot, ok=False, final_phase='error',
                                error_code='invalid_argument',
                                error_message=f"耦合传动组 {g.get('name', '')} 必须整组回位，不能只选部分关节",
                            )
                    target_names = dedup_req
                elif regions_set is not None:
                    active_groups = [g for g in planning_groups if g.get('joints') and all(j in cset for j in g['joints'])]
                    allowed = set(select_active_follow_joints(active_groups, regions_set))
                    target_names = [n for n in all_controlled if n in allowed]
                    if not target_names:
                        return self._finish_result(
                            goal_handle, slot, ok=False, final_phase='error',
                            error_code='invalid_argument', error_message=f'当前所选播放部位没有可回到{pose_label}的关节',
                        )
                else:
                    target_names = list(all_controlled)
                name_set = set(target_names)
                target_neck = [n for n in target_names if n in neck_joint_set]
                target_ids = sorted({
                    int(m['id'])
                    for g in groups
                    if any(j in name_set for j in (g.get('joints') or []))
                    for m in (g.get('motors') or [])
                    if int(m.get('id', 0)) > 0
                })
                gate = self._check_hardware_gate(
                    model=model, model_meta=model_meta, target_ids=target_ids,
                    neck_joints=target_neck,
                    confirm_unprotected=bool(goal.confirm_unprotected),
                )
                if not gate.ok:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code=gate.error_code, error_message=gate.error_message,
                        unprotected=gate.unprotected_motor_ids,
                    )
                with self._state_lock:
                    cur_pos = [float(self._joint_positions.get(n, 0.0)) for n in target_names]
                if is_standard:
                    target_pos = [float(standard_pose.get(n, 0.0)) for n in target_names]
                    plan = build_return_pose_plan(target_names, target_ids, cur_pos, target_pos)
                else:
                    plan = build_return_zero_plan(target_names, target_ids, cur_pos)
            elif action_name.lower().endswith(('.bvh', '.bhv')):
                if action_name not in self._motion_jobs.sources():
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='not_found', error_message=f'动作库 BVH 不存在: {action_name}',
                    )
                pre_names = list(all_controlled)
                if regions_set is not None and all_controlled:
                    cset = set(all_controlled)
                    active_groups = [g for g in planning_groups if g.get('joints') and all(j in cset for j in g['joints'])]
                    allowed = set(select_active_follow_joints(active_groups, regions_set))
                    pre_names = [n for n in all_controlled if n in allowed]
                pre_name_set = set(pre_names)
                pre_neck = [n for n in pre_names if n in neck_joint_set]
                pre_ids = sorted({
                    int(m['id'])
                    for g in groups
                    if any(j in pre_name_set for j in (g.get('joints') or []))
                    for m in (g.get('motors') or [])
                    if int(m.get('id', 0)) > 0
                })
                gate = self._check_hardware_gate(
                    model=model, model_meta=model_meta, target_ids=pre_ids,
                    neck_joints=pre_neck,
                    confirm_unprotected=bool(goal.confirm_unprotected),
                )
                if not gate.ok:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code=gate.error_code, error_message=gate.error_message,
                        unprotected=gate.unprotected_motor_ids,
                    )
                try:
                    urdf_text = self._urdf_text_for_model(model)
                    job = self._motion_jobs.create({
                        'model': model,
                        'retargeting': 'generic',
                        'up_axis': 'auto',
                        'scale': 0.01,
                        'bvh_source': action_name,
                        'urdf_text': urdf_text,
                    })
                except FileNotFoundError as exc:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='not_found', error_message=str(exc),
                    )
                except Exception as exc:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='failed', error_message=f'BVH 准备失败: {exc}',
                    )

                job_id = str(job['id'])
                slot.motion_job_id = job_id
                if job.get('state') == 'mapping':
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='mapping_required',
                        error_message='该 BVH 动作尚未保存骨骼映射，请先在动作工作台确认映射后再播放',
                    )
                convert_deadline = time.monotonic() + CONVERT_MAX_KEEPALIVE_S
                while job.get('state') == 'running':
                    now = time.monotonic()
                    if goal_handle.is_cancel_requested or slot.cancel_event.is_set() or self._stop_seq != slot.stop_seq_at_start:
                        self._motion_jobs.cancel(job_id)
                        code = slot.abort_code or ('stopped' if self._stop_seq != slot.stop_seq_at_start else 'canceled')
                        return self._finish_result(
                            goal_handle, slot, ok=False,
                            final_phase='canceled' if code == 'canceled' else 'error',
                            error_code=code, error_message=slot.abort_message or '已取消转换',
                            elapsed_ms=int((now - t_start) * 1000),
                        )
                    if self._should_heartbeat_run(slot, now, convert_deadline) and now - last_hb_mono[0] >= HEARTBEAT_INTERVAL_S:
                        hb = self._call_sync(
                            self._cli_heartbeat,
                            HeartbeatLease.Request(client_id=slot.owner_id, token=slot.lease_token),
                            timeout_s=1.5,
                        )
                        last_hb_mono[0] = now
                        if hb is None or not hb.ok:
                            self._motion_jobs.cancel(job_id)
                            return self._finish_result(
                                goal_handle, slot, ok=False, final_phase='error',
                                error_code='lease_lost', error_message='转换期间控制权丢失',
                                elapsed_ms=int((now - t_start) * 1000),
                            )
                    pct = int(job.get('progress') or 0)
                    st = self._build_status(
                        slot, 'converting', progress=pct / 100.0,
                        detail=f'转换 {action_name} · {pct}%',
                    )
                    self._publish_status(st)
                    fb = PlayAction.Feedback()
                    fb.status = st
                    goal_handle.publish_feedback(fb)
                    time.sleep(0.25)
                    job = self._motion_jobs.status(job_id)

                slot.motion_job_id = None
                if job.get('state') != 'done':
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='failed', error_message=str(job.get('error') or 'BVH 动作转换失败'),
                        elapsed_ms=int((time.monotonic() - t_start) * 1000),
                    )
                raw_npz = self._motion_jobs.result(job_id, 'motion.npz')
                motion = _load_trajectory(raw_npz)
                with self._state_lock:
                    base_pose_snap = dict(self._joint_positions)
                now_pre_plan = time.monotonic()
                if (
                    self._should_heartbeat_run(slot, now_pre_plan, convert_deadline)
                    and now_pre_plan - last_hb_mono[0] >= HEARTBEAT_INTERVAL_S
                ):
                    hb = self._call_sync(
                        self._cli_heartbeat,
                        HeartbeatLease.Request(client_id=slot.owner_id, token=slot.lease_token),
                        timeout_s=1.5,
                    )
                    last_hb_mono[0] = now_pre_plan
                    if hb is None or not hb.ok:
                        return self._finish_result(
                            goal_handle, slot, ok=False, final_phase='error',
                            error_code='lease_lost', error_message='规划前控制权续期失败或已丢失',
                            elapsed_ms=int((now_pre_plan - t_start) * 1000),
                        )
                try:
                    col_pusher, col_limits, col_workspace = self._get_collision_pusher(model)
                    plan = build_bvh_plan(
                        motion, all_controlled, planning_groups, vel_limits,
                        align_ms=align_ms, speed=speed, regions=regions_set,
                        collision_pusher=col_pusher,
                        base_pose=base_pose_snap,
                        joint_limits_map=col_limits,
                        workspace=col_workspace,
                        loop=loop,
                    )
                    if plan.collision_clamped:
                        self.get_logger().warning('BVH 自碰撞段已钳位保持')
                except PlannerError as exc:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code=exc.code, error_message=str(exc),
                    )
                except Exception as exc:
                    self.get_logger().error(f'BVH 轨迹规划异常: {exc!r}')
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='failed', error_message=f'BVH 轨迹规划失败：{exc}',
                    )
                now_post_plan = time.monotonic()
                if (
                    self._should_heartbeat_run(slot, now_post_plan, convert_deadline)
                    and now_post_plan - last_hb_mono[0] >= HEARTBEAT_INTERVAL_S
                ):
                    hb = self._call_sync(
                        self._cli_heartbeat,
                        HeartbeatLease.Request(client_id=slot.owner_id, token=slot.lease_token),
                        timeout_s=1.5,
                    )
                    last_hb_mono[0] = now_post_plan
                    if hb is None or not hb.ok:
                        return self._finish_result(
                            goal_handle, slot, ok=False, final_phase='error',
                            error_code='lease_lost', error_message='规划期间控制权续期失败或已丢失',
                            elapsed_ms=int((now_post_plan - t_start) * 1000),
                        )
                plan_neck = [n for n in plan.names if n in neck_joint_set]
                gate2 = self._check_hardware_gate(
                    model=model, model_meta=model_meta, target_ids=plan.ids,
                    neck_joints=plan_neck,
                    confirm_unprotected=bool(goal.confirm_unprotected),
                )
                if not gate2.ok:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code=gate2.error_code, error_message=gate2.error_message,
                        unprotected=gate2.unprotected_motor_ids,
                    )
            else:
                try:
                    raw_text = read_action(self._web_root_compat, action_name)
                    doc = json.loads(raw_text)
                    series = load_json_series(doc)
                except FileNotFoundError:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='not_found', error_message=f'动作文件不存在: {action_name}',
                    )
                except (ValueError, PlannerError) as exc:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='invalid_argument', error_message=str(exc),
                    )
                coupling_err = raw_coupling_error(model_meta, tx_snap, model, series['ids'])
                if coupling_err:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code='invalid_argument', error_message=coupling_err,
                    )
                try:
                    direct_map = (model_meta or {}).get('direct_mapping')
                    plan = build_json_joint_plan(
                        series, groups, direct_map,
                        align_ms=align_ms, speed=speed, regions=regions_set,
                    )
                except PlannerError as exc:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code=exc.code, error_message=str(exc),
                    )
                plan_neck = [n for n in plan.names if n in neck_joint_set]
                gate = self._check_hardware_gate(
                    model=model, model_meta=model_meta, target_ids=plan.ids,
                    neck_joints=plan_neck,
                    confirm_unprotected=bool(goal.confirm_unprotected),
                )
                if not gate.ok:
                    return self._finish_result(
                        goal_handle, slot, ok=False, final_phase='error',
                        error_code=gate.error_code, error_message=gate.error_message,
                        unprotected=gate.unprotected_motor_ids,
                    )

            # 5) Execute rounds
            seg_idx = 0
            planned_total_s = (plan.duration_ms / 1000.0) + (12.0 if return_to_zero else 0.0) + TRAJ_TIMEOUT_PAD_S
            keepalive_deadline = None if loop else (time.monotonic() + planned_total_s)

            if kind in ('return_to_zero', 'return_to_standard'):
                seg_idx += 1
                ok_s, ecode, emsg, _el, _chunk_done = self._run_segment(
                    goal_handle, slot, plan,
                    phase_label='returning', round_num=1, segment_index=seg_idx,
                    model_meta=model_meta, neck_joint_set=neck_joint_set,
                    keepalive_deadline=keepalive_deadline, last_hb_mono=last_hb_mono,
                )
                if not ok_s:
                    return self._finish_result(
                        goal_handle, slot, ok=False,
                        final_phase='canceled' if ecode == 'canceled' else 'error',
                        error_code=ecode, error_message=emsg,
                        rounds_completed=0, elapsed_ms=int((time.monotonic() - t_start) * 1000),
                    )
                rounds_completed = 1
            else:
                continuation_plan = (
                    with_align_ms(plan, plan.chunk_wrap_ms)
                    if (loop and plan.chunk_wrap_ms != plan.align_ms)
                    else plan
                )
                chunk_idx = 0
                while True:
                    chunk_idx += 1
                    seg_idx += 1
                    active_plan = plan if chunk_idx == 1 else continuation_plan
                    ok_s, ecode, emsg, _el, chunk_done = self._run_segment(
                        goal_handle, slot, active_plan,
                        phase_label='playing', round_num=rounds_completed + 1, segment_index=seg_idx,
                        model_meta=model_meta, neck_joint_set=neck_joint_set,
                        keepalive_deadline=keepalive_deadline, last_hb_mono=last_hb_mono,
                        round_offset=rounds_completed,
                    )
                    rounds_completed += chunk_done
                    if not ok_s:
                        return self._finish_result(
                            goal_handle, slot, ok=False,
                            final_phase='canceled' if ecode == 'canceled' else 'error',
                            error_code=ecode, error_message=emsg,
                            rounds_completed=rounds_completed,
                            elapsed_ms=int((time.monotonic() - t_start) * 1000),
                        )
                    if not loop:
                        break

                if return_to_zero and not slot.cancel_event.is_set():
                    last_pos = plan.points[-1].positions if plan.points else []
                    # Post-action auto-return always targets standard starting pose (config/standing.json)
                    # when available; calibration zero (0 rad) is reserved solely for explicit calibration.
                    try:
                        std_map = self._load_standard_pose(model)
                    except (FileNotFoundError, ValueError, OSError):
                        std_map = {}
                    target_pos = [float(std_map.get(n, 0.0)) for n in plan.names]
                    if any(
                        math.isfinite(v) and abs(v - tgt) > 1e-4
                        for v, tgt in zip(last_pos, target_pos)
                    ):
                        return_plan = build_return_pose_plan(plan.names, plan.ids, last_pos, target_pos)
                        seg_idx += 1
                        ok_z, zcode, zmsg, _el, _zd = self._run_segment(
                            goal_handle, slot, return_plan,
                            phase_label='returning', round_num=rounds_completed, segment_index=seg_idx,
                            model_meta=model_meta, neck_joint_set=neck_joint_set,
                            keepalive_deadline=keepalive_deadline, last_hb_mono=last_hb_mono,
                        )
                        if not ok_z:
                            return self._finish_result(
                                goal_handle, slot, ok=False,
                                final_phase='canceled' if zcode == 'canceled' else 'error',
                                error_code=zcode, error_message=zmsg,
                                rounds_completed=rounds_completed,
                                elapsed_ms=int((time.monotonic() - t_start) * 1000),
                            )

            return self._finish_result(
                goal_handle, slot, ok=True, final_phase='done',
                rounds_completed=rounds_completed,
                elapsed_ms=int((time.monotonic() - t_start) * 1000),
            )
        finally:
            if slot.managed_ros_lease and slot.release_on_finish and slot.lease_token:
                self._call_sync(
                    self._cli_release,
                    ReleaseLease.Request(
                        client_id=slot.owner_id,
                        token=slot.lease_token,
                        reason='action_finished',
                    ),
                    timeout_s=2.0,
                )
                with self._run_lock:
                    if self._ros_lease_token == slot.lease_token:
                        self._ros_lease_token = ''
                        self._ros_lease_epoch = 0
            with self._run_lock:
                if self._active_run is slot:
                    self._active_run = None
                self._slots_by_uuid.pop(goal_uuid, None)
            slot.finished_event.set()

    def shutdown(self) -> None:
        self._motion_jobs.close()


def main(args=None) -> int:
    rclpy.init(args=args)
    node = ActionPlayerNode()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)

    def _handle_signal(_signum, _frame):
        rclpy.try_shutdown()

    signal.signal(signal.SIGTERM, _handle_signal)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
