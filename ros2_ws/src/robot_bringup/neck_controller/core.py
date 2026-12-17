"""Pure-Python state machine and RBF motion engine for independent neck_controller."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any
import uuid

from robot_transmission.neck_config import NeckConfig

ALL_SERVOS_MASK = 0xFF
STARTUP_READY = 1
FRESH_WINDOW_S = 0.30
FUTURE_TOLERANCE_S = 0.02
MAX_SERVO_AGE_MS = 300
SEQ_PERSIST_STRIDE = 32
SEQ_RESUME_BUMP = 100


@dataclass
class NeckTrajectoryState:
    trajectory_id: int = 0
    active: bool = False
    completed: bool = False
    elapsed_ms: int = 0
    total_ms: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            'trajectory_id': int(self.trajectory_id),
            'active': bool(self.active),
            'completed': bool(self.completed),
            'elapsed_ms': int(self.elapsed_ms),
            'total_ms': int(self.total_ms),
        }


@dataclass
class NeckCommandOutput:
    session_id: int
    sequence: int
    axis_mask: int
    position_raw: list[int]
    speed: list[int]
    acceleration: list[int]
    torque_limit: list[int]


@dataclass
class _Waypoint:
    time_s: float
    positions: dict[str, float]
    velocities: dict[str, float] | None = None
    accelerations: dict[str, float] | None = None


@dataclass
class _ActiveTrajectory:
    trajectory_id: int
    started_mono: float
    waypoints: list[_Waypoint]
    total_s: float


def _eval_hermite_quintic(
    p0: float,
    v0: float,
    a0: float,
    p1: float,
    v1: float,
    a1: float,
    dt: float,
    t: float,
) -> float:
    if dt <= 1e-9:
        return p1
    u = max(0.0, min(1.0, t / dt))
    u2 = u * u
    u3 = u2 * u
    u4 = u3 * u
    u5 = u4 * u
    h0 = 1.0 - 10.0 * u3 + 15.0 * u4 - 6.0 * u5
    h1 = (u - 6.0 * u3 + 8.0 * u4 - 3.0 * u5) * dt
    h2 = (0.5 * u2 - 1.5 * u3 + 1.5 * u4 - 0.5 * u5) * (dt * dt)
    h3 = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
    h4 = (-4.0 * u3 + 7.0 * u4 - 3.0 * u5) * dt
    h5 = (0.5 * u3 - u4 + 0.5 * u5) * (dt * dt)
    return h0 * p0 + h1 * v0 + h2 * a0 + h3 * p1 + h4 * v1 + h5 * a1


def _eval_hermite_cubic(
    p0: float,
    v0: float,
    p1: float,
    v1: float,
    dt: float,
    t: float,
) -> float:
    if dt <= 1e-9:
        return p1
    u = max(0.0, min(1.0, t / dt))
    u2 = u * u
    u3 = u2 * u
    h00 = 2.0 * u3 - 3.0 * u2 + 1.0
    h10 = (u3 - 2.0 * u2 + u) * dt
    h01 = -2.0 * u3 + 3.0 * u2
    h11 = (u3 - u2) * dt
    return h00 * p0 + h10 * v0 + h01 * p1 + h11 * v1


class NeckControllerCore:
    """Thread-unsafe core state machine; caller guards with a lock."""

    def __init__(
        self,
        config: NeckConfig | None,
        *,
        model_name: str = '',
        seq_store_path: Path | None = None,
    ) -> None:
        self.config = config
        self.model_name = model_name
        self.joints: tuple[str, ...] = config.joints if config is not None else ()
        self._seq_store_path = Path(seq_store_path) if seq_store_path is not None else None

        # Telemetry state
        self._has_state = False
        self._state_mono = 0.0
        self._pose_mono = 0.0
        self._state_stamp_ns = 0
        self._session_id = 0
        self._last_seq = 0
        self._startup_state = 0
        self._fault_latched = False
        self._fault_axis = 0
        self._fault_code = 0
        self._online_mask = 0
        self._enabled_mask = 0
        self._position_valid_mask = 0
        self._current_valid_mask = 0
        self._prev_enabled_mask = 0

        self._measured_pos: dict[str, float] = {}
        self._measured_vel: dict[str, float] = {}
        self._measured_eff: dict[str, float] = {}
        self._prev_meas_pos: dict[str, float] = {}
        self._prev_meas_stamp_ns = 0
        self._last_position_raw: list[int] | None = None
        self._last_raw_mono = 0.0
        self._manifold_reject_active = False

        # Safety latches
        self._estop_latched = False
        self._estop_saw_unload = False
        self._estop_stamp_ns = 0
        self._estop_unload_stamp_ns = 0
        self._estop_unload_session_id = 0
        self._awaiting_post_enable_pose = False
        self._min_accept_mono = 0.0
        self._min_accept_stamp_ns = 0
        self._stop_epoch = 0
        self._boot_id = uuid.uuid4().hex[:12]
        self._was_healthy = False

        # Motion state
        self._mode = 'idle'  # 'idle' | 'target' | 'trajectory' | 'raw_center'
        self._cmd_pos: dict[str, float] = {}
        self._cmd_vel: dict[str, float] = {}
        self._target_goal: dict[str, float] = {}
        self._trajectory: _ActiveTrajectory | None = None
        self._raw_center_start: list[int] | None = None
        self._raw_center_goal: list[int] | None = None
        self._raw_center_started_mono = 0.0
        self._raw_center_duration_s = 0.0
        self._traj_state = NeckTrajectoryState()
        self._last_step_mono = 0.0
        self._last_sent_raw: list[int] | None = None
        self._cmd_seq = 0
        self._persisted_seq = 0
        self._seq_persist_error = ''
        self._reject = ''

    # ---------------- Sequence Persistence ----------------

    def _load_persisted_seq(self, session_id: int) -> int:
        if self._seq_store_path is None or session_id <= 0:
            return 0
        try:
            if not self._seq_store_path.is_file():
                return 0
            data = json.loads(self._seq_store_path.read_text(encoding='utf-8'))
            if int(data.get('session_id', 0)) == int(session_id):
                prev = int(data.get('cmd_seq', 0))
                if prev > 0:
                    bumped = (prev + SEQ_RESUME_BUMP) & 0xFFFFFFFF
                    return bumped if bumped != 0 else 1
        except Exception:
            return 0
        return 0

    def persist_cmd_seq(self, *, force: bool = False) -> bool:
        if self._seq_store_path is None or self._session_id <= 0 or self._cmd_seq <= 0:
            return True
        delta = (self._cmd_seq - self._persisted_seq) & 0xFFFFFFFF
        if not force and self._persisted_seq > 0 and delta < SEQ_PERSIST_STRIDE:
            return True
        try:
            tmp = self._seq_store_path.with_suffix('.tmp')
            payload = json.dumps({'session_id': int(self._session_id), 'cmd_seq': int(self._cmd_seq)})
            tmp.write_text(payload, encoding='utf-8')
            tmp.replace(self._seq_store_path)
            self._persisted_seq = int(self._cmd_seq)
            self._seq_persist_error = ''
            return True
        except Exception as exc:
            self._seq_persist_error = f'颈部命令序号持久化失败: {exc}'
            return False

    # ---------------- Telemetry ----------------

    def on_neck_state(
        self,
        *,
        stamp_ns: int,
        now_ns: int,
        now_mono: float,
        session_id: int,
        sequence: int,
        startup_state: int,
        fault_latched: bool,
        fault_axis: int,
        fault_code: int,
        online_mask: int,
        enabled_mask: int,
        position_valid_mask: int,
        current_valid_mask: int,
        position_raw: list[int],
        position_age_ms: list[int],
        current_raw: list[int],
    ) -> dict[str, tuple[float, float, float]] | None:
        """Ingest /neck/state and return {joint: (pos, vel, eff)} when all 8 servos yield a fresh pose."""
        if self.config is None or sequence == 0:
            return None
        if stamp_ns > 0 and now_ns > 0:
            skew_s = (now_ns - stamp_ns) * 1e-9
            if skew_s < -FUTURE_TOLERANCE_S or skew_s > FRESH_WINDOW_S:
                return None

        session_changed = session_id != self._session_id
        if session_changed:
            prev_session_id = self._session_id
            if self._mode != 'idle':
                self._abort_motion('颈部 MCU 会话切换，已停止当前运动', now_mono=now_mono, stamp_ns=stamp_ns)
            elif prev_session_id > 0:
                self._stop_epoch += 1
                if now_mono > 0.0:
                    self._min_accept_mono = max(self._min_accept_mono, float(now_mono))
                if self._min_accept_stamp_ns > 0 and stamp_ns > 0:
                    self._min_accept_stamp_ns = max(self._min_accept_stamp_ns, int(stamp_ns))
            self._was_healthy = False
            self._session_id = int(session_id)
            self._last_seq = 0
            self._measured_pos.clear()
            self._measured_vel.clear()
            self._measured_eff.clear()
            self._prev_meas_pos.clear()
            self._prev_meas_stamp_ns = 0
            self._last_position_raw = None
            self._last_raw_mono = 0.0
            self._manifold_reject_active = False
            self._raw_center_start = None
            self._raw_center_goal = None
            self._pose_mono = 0.0
            self._cmd_pos.clear()
            self._cmd_vel.clear()
            self._last_sent_raw = None
            self._prev_enabled_mask = 0
            # Keep _estop_latched across session changes; require post-stop unload confirmation in the active session
            self._estop_saw_unload = False
            self._estop_unload_stamp_ns = 0
            self._estop_unload_session_id = 0
            self._awaiting_post_enable_pose = False
            self._cmd_seq = self._load_persisted_seq(self._session_id)
            self._persisted_seq = 0
        elif self._last_seq != 0:
            diff = (int(sequence) - self._last_seq) & 0xFFFFFFFF
            if not (0 < diff < 0x80000000):
                return None

        self._last_seq = int(sequence)
        self._has_state = True
        self._state_mono = now_mono
        self._state_stamp_ns = int(stamp_ns)
        self._startup_state = int(startup_state)
        self._fault_latched = bool(fault_latched)
        self._fault_axis = int(fault_axis)
        self._fault_code = int(fault_code)
        self._online_mask = int(online_mask) & ALL_SERVOS_MASK
        self._enabled_mask = int(enabled_mask) & ALL_SERVOS_MASK
        self._position_valid_mask = int(position_valid_mask) & ALL_SERVOS_MASK
        self._current_valid_mask = int(current_valid_mask) & ALL_SERVOS_MASK

        # Track post-estop unload confirmation strictly by source timestamp (never accept pre-estop frames)
        post_estop_frame = (
            (self._estop_stamp_ns > 0 and stamp_ns >= self._estop_stamp_ns)
            or (self._estop_stamp_ns == 0 and now_mono > self._min_accept_mono)
        )
        if self._estop_latched and self._enabled_mask == 0 and post_estop_frame:
            self._estop_saw_unload = True
            self._estop_unload_stamp_ns = max(int(stamp_ns), self._estop_stamp_ns)
            self._estop_unload_session_id = self._session_id

        # Abort active motion if neck became disabled/faulted/offline, and advance stop_epoch on ANY
        # healthy -> unhealthy transition (even while idle) so pre-fault queued frames cannot start motion.
        unhealthy = (
            self._startup_state != STARTUP_READY
            or self._fault_latched
            or self._enabled_mask != ALL_SERVOS_MASK
            or self._online_mask != ALL_SERVOS_MASK
        )
        was_healthy = self._was_healthy
        self._was_healthy = not unhealthy
        if unhealthy and self._mode != 'idle':
            if self._fault_latched:
                reason = f'颈部锁存故障（axis={self._fault_axis}, code={self._fault_code}）'
            elif self._enabled_mask != ALL_SERVOS_MASK:
                reason = '颈部舵机已卸力/失能'
            else:
                reason = '颈部舵机离线或未就绪'
            self._abort_motion(reason, now_mono=now_mono, stamp_ns=stamp_ns)
        elif was_healthy and unhealthy:
            self._stop_epoch += 1
            if now_mono > 0.0:
                self._min_accept_mono = max(self._min_accept_mono, float(now_mono))
            if self._min_accept_stamp_ns > 0 and stamp_ns > 0:
                self._min_accept_stamp_ns = max(self._min_accept_stamp_ns, int(stamp_ns))

        newly_all_enabled = (
            self._enabled_mask == ALL_SERVOS_MASK
            and self._prev_enabled_mask != ALL_SERVOS_MASK
        )
        self._prev_enabled_mask = self._enabled_mask

        if newly_all_enabled:
            self._awaiting_post_enable_pose = True
            post_unload_frame = (
                self._estop_saw_unload
                and self._session_id == self._estop_unload_session_id
                and post_estop_frame
                and (
                    self._estop_unload_stamp_ns == 0
                    or stamp_ns >= self._estop_unload_stamp_ns
                )
            )
            if self._estop_latched and post_unload_frame and not self._fault_latched:
                self._estop_latched = False
                self._estop_saw_unload = False
                self._estop_stamp_ns = 0
                self._estop_unload_stamp_ns = 0
                self._estop_unload_session_id = 0
                self._reject = ''

        all_pos_fresh = (
            (self._position_valid_mask & ALL_SERVOS_MASK) == ALL_SERVOS_MASK
            and len(position_raw) >= 8
            and len(position_age_ms) >= 8
            and all(0 <= int(position_age_ms[i]) <= MAX_SERVO_AGE_MS for i in range(8))
        )
        if not all_pos_fresh:
            return None

        raw_list = [int(position_raw[i]) for i in range(8)]
        self._last_position_raw = raw_list
        self._last_raw_mono = now_mono

        try:
            q_map = self.config.model.raw_to_joint_positions(raw_list)
        except Exception:
            if not self._estop_latched and self._mode != 'raw_center':
                center = int(round(float(self.config.model.raw_center)))
                worst_idx = max(range(8), key=lambda i: abs(raw_list[i] - center))
                self._reject = (
                    f'舵机位姿偏离 RBF 流形（最大偏离 S{worst_idx + 1}={raw_list[worst_idx]}），'
                    '确认无卡阻后点「8 轴回中」恢复'
                )
                self._manifold_reject_active = True
            return None

        if self._manifold_reject_active:
            self._manifold_reject_active = False
            self._reject = ''

        # Finite-difference joint velocity
        vel_map: dict[str, float] = {}
        dt_s = (
            (stamp_ns - self._prev_meas_stamp_ns) * 1e-9
            if (self._prev_meas_stamp_ns > 0 and stamp_ns > self._prev_meas_stamp_ns)
            else 0.0
        )
        for j in self.joints:
            pos = float(q_map[j])
            if j in self._prev_meas_pos and 0.005 <= dt_s <= 0.25:
                vel_map[j] = (pos - self._prev_meas_pos[j]) / dt_s
            else:
                vel_map[j] = 0.0
        self._prev_meas_pos = {j: float(q_map[j]) for j in self.joints}
        self._prev_meas_stamp_ns = int(stamp_ns)

        # Approximate effort from average valid servo current
        eff_val = 0.0
        if len(current_raw) >= 8 and self._current_valid_mask:
            vals = [
                abs(int(current_raw[i])) * self.config.model.current_scale_a
                for i in range(8)
                if (self._current_valid_mask >> i) & 1
            ]
            if vals:
                eff_val = sum(vals) / len(vals)

        self._measured_pos = {j: float(q_map[j]) for j in self.joints}
        self._measured_vel = vel_map
        self._measured_eff = {j: eff_val for j in self.joints}
        self._pose_mono = now_mono

        if self._awaiting_post_enable_pose and self._enabled_mask == ALL_SERVOS_MASK:
            self._awaiting_post_enable_pose = False
            if self._mode != 'idle' and self._cmd_pos:
                jump_lim = float(self.config.motion_limits.get('late_enable_jump_rad', 0.15))
                for j in self.joints:
                    if abs(self._cmd_pos.get(j, self._measured_pos[j]) - self._measured_pos[j]) > jump_lim:
                        self._abort_motion(f'颈部使能时目标与实测偏差过大 ({j})，已取消运动')
                        break

        return {
            j: (self._measured_pos[j], self._measured_vel[j], self._measured_eff[j])
            for j in self.joints
        }

    # ---------------- Readiness ----------------

    def is_feedback_fresh(self, now_mono: float) -> bool:
        return self._has_state and 0.0 <= (now_mono - self._state_mono) <= FRESH_WINDOW_S

    def is_pose_fresh(self, now_mono: float) -> bool:
        return (
            bool(self._measured_pos)
            and self._pose_mono > 0.0
            and 0.0 <= (now_mono - self._pose_mono) <= FRESH_WINDOW_S
        )

    def is_ready(self, now_mono: float) -> bool:
        return (
            self.config is not None
            and self.is_feedback_fresh(now_mono)
            and self.is_pose_fresh(now_mono)
            and self._startup_state == STARTUP_READY
            and not self._fault_latched
            and not self._estop_latched
            and not self._awaiting_post_enable_pose
            and self._online_mask == ALL_SERVOS_MASK
            and self._enabled_mask == ALL_SERVOS_MASK
        )

    def _ready_error(self, now_mono: float) -> str:
        if self.config is None:
            return '当前模型未配置颈部 (neck.yaml)'
        if not self.is_feedback_fresh(now_mono):
            return '颈部舵机状态未收到或已过期'
        if self._estop_latched:
            return '全局软急停已触发，请确认颈部已卸力并重新使能后继续'
        if self._startup_state != STARTUP_READY:
            return '颈部舵机尚未完成上电自检与就绪'
        if self._fault_latched:
            return f'颈部舵机存在锁存故障（axis={self._fault_axis}, code={self._fault_code}），请先清错'
        if self._online_mask != ALL_SERVOS_MASK:
            return '颈部存在离线舵机'
        if self._enabled_mask != ALL_SERVOS_MASK:
            return '颈部舵机未全部使能，请先使能颈部'
        if self._awaiting_post_enable_pose:
            return '颈部刚使能，正在等待新的有效实测姿态'
        if not self.is_pose_fresh(now_mono):
            return '缺少新鲜的颈部实测姿态'
        return ''

    # ---------------- Commands ----------------

    def set_joint_target(
        self,
        targets: dict[str, float],
        now_mono: float,
        *,
        input_stamp_ns: int = 0,
        expected_stop_epoch: int | None = None,
        expected_boot_id: str | None = None,
    ) -> tuple[bool, str]:
        if self.config is None:
            return False, '当前模型未配置颈部'
        if expected_stop_epoch is not None and (
            isinstance(expected_stop_epoch, bool)
            or int(expected_stop_epoch) != self._stop_epoch
            or not isinstance(expected_boot_id, str)
            or expected_boot_id != self._boot_id
        ):
            self._reject = '忽略早于或跨会话的旧停止代次目标'
            return False, self._reject
        if expected_boot_id is not None and expected_boot_id != self._boot_id:
            self._reject = '忽略跨重启会话的旧颈部目标'
            return False, self._reject
        if now_mono < self._min_accept_mono or (
            self._min_accept_stamp_ns > 0
            and (input_stamp_ns <= 0 or input_stamp_ns < self._min_accept_stamp_ns)
        ):
            self._reject = '忽略早于停止时刻或缺少有效时间戳的旧目标'
            return False, self._reject
        err = self._ready_error(now_mono)
        if err:
            self._reject = err
            return False, err
        unknown = [k for k in targets if k not in self.joints]
        if unknown:
            self._reject = f'未知颈部关节: {", ".join(unknown)}'
            return False, self._reject
        base = dict(self._cmd_pos) if (self._mode != 'idle' and self._cmd_pos) else dict(self._measured_pos)
        merged = dict(base)
        for k, v in targets.items():
            fv = float(v)
            if not math.isfinite(fv):
                self._reject = f'{k} 目标位置非法'
                return False, self._reject
            merged[k] = fv
        try:
            clamped = self.config.clamp_targets(merged, previous=base)
        except ValueError as exc:
            self._reject = str(exc)
            return False, self._reject

        # Preempt any active trajectory cleanly
        if self._trajectory is not None:
            self._trajectory = None
            self._traj_state.active = False
            self._traj_state.completed = False
        if self._mode == 'idle':
            self._cmd_vel = {j: 0.0 for j in self.joints}
        self._cmd_pos = dict(base)
        self._target_goal = clamped
        self._mode = 'target'
        self._last_step_mono = now_mono
        self._last_sent_raw = None
        self._reject = ''
        return True, ''

    def start_trajectory(
        self,
        *,
        trajectory_id: int,
        joint_names: list[str],
        points: list[tuple[float, list[float]] | tuple[float, list[float], list[float], list[float]]],
        now_mono: float,
        input_stamp_ns: int = 0,
    ) -> tuple[bool, str, NeckCommandOutput | None]:
        """Start a synchronized neck trajectory, or cancel if points is empty."""
        if self.config is None:
            return False, '当前模型未配置颈部', None
        if not points:
            hold = self.stop_motion(
                reason='轨迹已取消',
                is_estop=False,
                now_mono=now_mono,
                stop_stamp_ns=input_stamp_ns,
                trajectory_id=trajectory_id,
            )
            return True, '', hold
        if now_mono < self._min_accept_mono or (
            self._min_accept_stamp_ns > 0
            and (input_stamp_ns <= 0 or input_stamp_ns < self._min_accept_stamp_ns)
        ):
            self._reject = '忽略早于停止时刻或缺少有效时间戳的旧轨迹'
            return False, self._reject, None
        err = self._ready_error(now_mono)
        if err:
            self._reject = err
            self._traj_state = NeckTrajectoryState(
                trajectory_id=trajectory_id, active=False, completed=False, elapsed_ms=0, total_ms=0,
            )
            return False, err, None
        if not joint_names or len(joint_names) != len(set(joint_names)):
            self._reject = '颈部轨迹关节名列表无效'
            return False, self._reject, None
        unknown = [j for j in joint_names if j not in self.joints]
        if unknown:
            self._reject = f'颈部轨迹包含未知关节: {", ".join(unknown)}'
            return False, self._reject, None

        same_tid_retime = (
            int(trajectory_id) > 0
            and self._mode == 'trajectory'
            and self._trajectory is not None
            and self._trajectory.trajectory_id == int(trajectory_id)
            and bool(self._cmd_pos)
        )
        start_pose = dict(self._cmd_pos) if same_tid_retime else dict(self._measured_pos)
        start_vel = (
            {j: float(self._cmd_vel.get(j, 0.0)) for j in self.joints}
            if same_tid_retime
            else {j: 0.0 for j in self.joints}
        )
        waypoints: list[_Waypoint] = []
        prev_t = -1.0
        prev_pose = dict(start_pose)
        for pt in points:
            if len(pt) == 2:
                t_s, positions = pt
                velocities: list[float] | None = None
                accelerations: list[float] | None = None
            else:
                t_s, positions, velocities, accelerations = pt
            if not math.isfinite(t_s) or t_s < 0.0 or t_s < prev_t:
                self._reject = '颈部轨迹时间戳非单调递增'
                return False, self._reject, None
            if len(positions) != len(joint_names):
                self._reject = '颈部轨迹点维度与关节数不匹配'
                return False, self._reject, None
            pose = dict(prev_pose)
            for j, val in zip(joint_names, positions):
                fv = float(val)
                if not math.isfinite(fv):
                    self._reject = f'颈部轨迹关节 {j} 包含非有限数值'
                    return False, self._reject, None
                pose[j] = fv
            try:
                pose = self.config.clamp_targets(pose, previous=prev_pose)
            except ValueError as exc:
                self._reject = str(exc)
                return False, self._reject, None

            vel_map: dict[str, float] | None = None
            if velocities is not None and len(velocities) == len(joint_names):
                vel_map = {j: 0.0 for j in self.joints}
                for j, vv in zip(joint_names, velocities):
                    fvv = float(vv)
                    if not math.isfinite(fvv):
                        self._reject = f'颈部轨迹关节 {j} 包含非有限速度'
                        return False, self._reject, None
                    vel_map[j] = fvv

            acc_map: dict[str, float] | None = None
            if accelerations is not None and len(accelerations) == len(joint_names):
                acc_map = {j: 0.0 for j in self.joints}
                for j, aa in zip(joint_names, accelerations):
                    faa = float(aa)
                    if not math.isfinite(faa):
                        self._reject = f'颈部轨迹关节 {j} 包含非有限加速度'
                        return False, self._reject, None
                    acc_map[j] = faa

            waypoints.append(_Waypoint(
                time_s=float(t_s),
                positions=pose,
                velocities=vel_map,
                accelerations=acc_map,
            ))
            prev_t = float(t_s)
            prev_pose = pose

        jump_lim = float(self.config.motion_limits.get('late_enable_jump_rad', 0.15))
        if waypoints[0].time_s <= 1e-6:
            for j in self.joints:
                if abs(waypoints[0].positions[j] - start_pose[j]) > jump_lim:
                    self._reject = f'颈部轨迹起点与实测偏差过大 ({j})，已拒绝'
                    return False, self._reject, None
        else:
            waypoints.insert(
                0,
                _Waypoint(
                    time_s=0.0,
                    positions=dict(start_pose),
                    velocities=dict(start_vel) if waypoints[0].velocities is not None else None,
                    accelerations={j: 0.0 for j in self.joints} if waypoints[0].accelerations is not None else None,
                ),
            )

        total_s = waypoints[-1].time_s
        total_ms = int(round(total_s * 1000.0))
        self._trajectory = _ActiveTrajectory(
            trajectory_id=int(trajectory_id),
            started_mono=now_mono,
            waypoints=waypoints,
            total_s=total_s,
        )
        self._traj_state = NeckTrajectoryState(
            trajectory_id=int(trajectory_id),
            active=True,
            completed=False,
            elapsed_ms=self._traj_state.elapsed_ms if same_tid_retime else 0,
            total_ms=total_ms,
        )
        self._cmd_pos = dict(start_pose)
        self._cmd_vel = dict(start_vel)
        self._mode = 'trajectory'
        self._last_step_mono = now_mono
        self._last_sent_raw = None
        self._reject = ''
        return True, '', None

    def stop_motion(
        self,
        *,
        reason: str = '',
        is_estop: bool = False,
        now_mono: float = 0.0,
        stop_stamp_ns: int = 0,
        trajectory_id: int = 0,
    ) -> NeckCommandOutput | None:
        """Stop active target/trajectory cleanly; /neck/stop emits hold-at-measured command."""
        if not is_estop and trajectory_id > 0:
            if (
                self._mode != 'trajectory'
                or self._trajectory is None
                or self._trajectory.trajectory_id != int(trajectory_id)
            ):
                return None

        self._stop_epoch += 1
        if now_mono > 0.0:
            self._min_accept_mono = max(self._min_accept_mono, float(now_mono))
        if stop_stamp_ns > 0:
            self._min_accept_stamp_ns = max(self._min_accept_stamp_ns, int(stop_stamp_ns))
        if self._trajectory is not None:
            self._traj_state.active = False
            self._traj_state.completed = False
            self._trajectory = None
        self._mode = 'idle'
        self._target_goal = {}
        self._raw_center_start = None
        self._raw_center_goal = None
        self._cmd_vel = {j: 0.0 for j in self.joints}
        self._last_sent_raw = None

        if is_estop:
            self._estop_latched = True
            # Never trust pre-stop cached enabled_mask; require a fresh post-stop unload frame.
            self._estop_saw_unload = False
            self._estop_stamp_ns = int(stop_stamp_ns) if stop_stamp_ns > 0 else int(self._state_stamp_ns)
            self._estop_unload_stamp_ns = 0
            self._estop_unload_session_id = 0
            self._manifold_reject_active = False
            self._reject = reason or '已触发全局软急停 /control/stop'
            return None

        if reason:
            self._manifold_reject_active = False
            self._reject = reason

        check_mono = now_mono if now_mono > 0.0 else self._state_mono
        if (
            self.config is not None
            and self.is_ready(check_mono)
            and self._is_pose_in_workspace(self._measured_pos)
        ):
            try:
                hold_pose = self.config.clamp_targets(dict(self._measured_pos), previous=self._measured_pos)
            except ValueError:
                return None
            self._cmd_pos = dict(hold_pose)
            return self._encode_command(hold_pose, force_emit=True)
        if (
            self.config is not None
            and self._raw_control_ready(check_mono)
            and self._last_position_raw is not None
        ):
            return self._emit_raw_command(list(self._last_position_raw), force_emit=True)
        return None

    def _raw_control_ready(self, now_mono: float) -> bool:
        return (
            self.config is not None
            and self.is_feedback_fresh(now_mono)
            and self._startup_state == STARTUP_READY
            and not self._fault_latched
            and not self._estop_latched
            and self._online_mask == ALL_SERVOS_MASK
            and self._enabled_mask == ALL_SERVOS_MASK
            and self._last_position_raw is not None
            and 0.0 <= (now_mono - self._last_raw_mono) <= FRESH_WINDOW_S
        )

    def _raw_ready_error(self, now_mono: float) -> str:
        if self.config is None:
            return '当前模型未配置颈部 (neck.yaml)'
        if not self.is_feedback_fresh(now_mono):
            return '颈部舵机状态未收到或已过期'
        if self._estop_latched:
            return '全局软急停已触发，请先「8 轴卸力」再「8 轴使能」后继续'
        if self._startup_state != STARTUP_READY:
            return '颈部舵机尚未完成上电自检与就绪'
        if self._fault_latched:
            return f'颈部舵机存在锁存故障（axis={self._fault_axis}, code={self._fault_code}），请先清错'
        if self._online_mask != ALL_SERVOS_MASK:
            return '颈部存在离线舵机'
        if self._enabled_mask != ALL_SERVOS_MASK:
            return '颈部舵机未全部使能，请先使能颈部'
        if self._last_position_raw is None or not (0.0 <= (now_mono - self._last_raw_mono) <= FRESH_WINDOW_S):
            return '缺少新鲜的颈部 8 轴舵机原始位置反馈'
        return ''

    def start_raw_center(self, now_mono: float) -> tuple[bool, str]:
        """Smoothly ramp all 8 servos in actuator raw space back to neutral (0,0,0) pose."""
        if self.config is None:
            return False, '当前模型未配置颈部'
        err = self._raw_ready_error(now_mono)
        if err:
            self._reject = err
            return False, err
        assert self._last_position_raw is not None
        try:
            goal_raw = [int(v) for v in self.config.model.joint_positions_to_raw({j: 0.0 for j in self.joints})]
        except Exception as exc:
            self._reject = f'颈部零位编码失败：{exc}'
            return False, self._reject
        start_raw = list(self._last_position_raw)
        max_delta = max(abs(g - s) for s, g in zip(start_raw, goal_raw))
        duration_s = max(2.0, min(5.0, max_delta / 350.0))

        if self._trajectory is not None:
            self._trajectory = None
            self._traj_state.active = False
            self._traj_state.completed = False
        self._target_goal = {}
        self._cmd_vel = {j: 0.0 for j in self.joints}
        self._raw_center_start = start_raw
        self._raw_center_goal = goal_raw
        self._raw_center_started_mono = now_mono
        self._raw_center_duration_s = duration_s
        self._mode = 'raw_center'
        self._last_step_mono = now_mono
        self._last_sent_raw = None
        self._manifold_reject_active = False
        self._reject = ''
        return True, ''

    def _abort_motion(self, reason: str, *, now_mono: float = 0.0, stamp_ns: int = 0) -> None:
        self._stop_epoch += 1
        if now_mono > 0.0:
            self._min_accept_mono = max(self._min_accept_mono, float(now_mono))
        if self._min_accept_stamp_ns > 0 and stamp_ns > 0:
            self._min_accept_stamp_ns = max(self._min_accept_stamp_ns, int(stamp_ns))
        if self._trajectory is not None:
            self._traj_state.active = False
            self._traj_state.completed = False
            self._trajectory = None
        self._mode = 'idle'
        self._target_goal = {}
        self._raw_center_start = None
        self._raw_center_goal = None
        self._cmd_vel = {j: 0.0 for j in self.joints}
        self._last_sent_raw = None
        self._manifold_reject_active = False
        self._reject = reason

    # ---------------- Periodic Step ----------------

    def _max_acceleration(self) -> float:
        assert self.config is not None
        raw_acc = self.config.motion_limits.get(
            'max_acceleration_rad_s2',
            self.config.motion_limits.get('max_accel_rad_s2', 4.0),
        )
        return max(0.5, float(raw_acc))

    def _validate_full_pose(self, pose: dict[str, float]) -> None:
        assert self.config is not None
        for j in self.joints:
            val = float(pose[j])
            lo, hi = self.config.joint_limits[j]
            if not math.isfinite(val) or val < lo - 1e-9 or val > hi + 1e-9:
                raise ValueError(f'颈部关节 {j}={val:.4f} 超出标量限位 [{lo:.4f}, {hi:.4f}]')
        self.config.coupled_limits.validate(pose)

    def _is_pose_in_workspace(self, pose: dict[str, float]) -> bool:
        if self.config is None or not all(j in pose for j in self.joints):
            return False
        try:
            self._validate_full_pose(pose)
            return True
        except ValueError:
            return False

    def _coupled_braking_bounds(
        self,
        prev: dict[str, float],
        safe_dt: float,
        max_acc: float,
    ) -> dict[str, tuple[float, float]]:
        assert self.config is not None
        try:
            base_bounds = self.config.coupled_limits.active_limits(self.config.joint_limits, prev)
        except ValueError:
            return dict(self.config.joint_limits)

        # Predict each axis's conservative discrete stopping position within base_bounds so
        # coupled neighbors brake early before a 1-deg grid step shrinks the coupled corridor.
        stop_pose = dict(prev)
        for j in self.joints:
            v = float(self._cmd_vel.get(j, 0.0))
            if abs(v) > 1e-9:
                d_stop = abs(v) * safe_dt + (v * v) / (2.0 * max_acc)
                lo_b, hi_b = base_bounds[j]
                stop_pose[j] = min(hi_b, max(lo_b, prev[j] + math.copysign(d_stop, v)))

        eff_bounds = dict(base_bounds)
        for group_name in self.config.coupled_limits.groups:
            try:
                swept = self.config.coupled_limits.active_limits(
                    self.config.joint_limits, prev, groups=[group_name], sweep_from=stop_pose,
                )
            except ValueError:
                continue
            for j in self.config.coupled_limits.groups[group_name][0]:
                b_lo, b_hi = eff_bounds[j]
                s_lo, s_hi = swept[j]
                lo = max(b_lo, s_lo)
                hi = min(b_hi, s_hi)
                if lo <= hi:
                    eff_bounds[j] = (lo, hi)
        return eff_bounds

    def _advance_pose(
        self,
        prev: dict[str, float],
        requested: dict[str, float],
        dt: float,
        *,
        use_braking: bool,
    ) -> dict[str, float] | None:
        assert self.config is not None
        safe_dt = max(0.005, min(0.1, dt))
        max_vel = max(0.05, float(self.config.motion_limits.get('max_velocity_rad_s', 1.5)))
        max_acc = self._max_acceleration()
        a_dt = max_acc * safe_dt
        in_ws_recovery = not self._is_pose_in_workspace(prev)
        # When starting outside the coupled CAD workspace (e.g. gravity droop onto +30 deg stop),
        # _coupled_braking_bounds would pin eff_bounds to the invalid prev pose and stall recovery.
        # Bypass coupled braking bounds only while recovering monotonically back into workspace.
        eff_bounds = (
            dict(self.config.joint_limits)
            if in_ws_recovery
            else self._coupled_braking_bounds(prev, safe_dt, max_acc)
        )

        step_capped: dict[str, float] = {}
        step_lim: dict[str, float] = {}
        v_bounds: dict[str, tuple[float, float]] = {}
        for j in self.joints:
            lo, hi = self.config.joint_limits[j]
            eff_lo, eff_hi = eff_bounds[j]
            req = min(hi, max(lo, float(requested[j])))
            err = req - prev[j]
            v_prev = float(self._cmd_vel.get(j, 0.0))
            v_lo = max(-max_vel, v_prev - a_dt)
            v_hi = min(max_vel, v_prev + a_dt)
            v_bounds[j] = (v_lo, v_hi)

            # Conservative discrete braking bound against both scalar and active coupled limits
            d_hi = max(0.0, eff_hi - prev[j])
            d_lo = max(0.0, prev[j] - eff_lo)
            v_lim_hi = -a_dt + math.sqrt(a_dt * a_dt + 2.0 * max_acc * d_hi)
            v_lim_lo = -(-a_dt + math.sqrt(a_dt * a_dt + 2.0 * max_acc * d_lo))

            v_des = err / safe_dt
            if use_braking:
                v_brake = -a_dt + math.sqrt(a_dt * a_dt + 2.0 * max_acc * abs(err))
                v_des = max(-v_brake, min(v_brake, v_des))
            v_des = max(v_lim_lo, min(v_lim_hi, v_des))
            v_cmd = max(v_lo, min(v_hi, v_des))

            # Only snap directly onto req if BOTH reaching req AND stopping to 0 on the next tick obey max_acc.
            v_snap = err / safe_dt
            if (
                v_lo <= v_snap <= v_hi
                and v_lim_lo <= v_snap <= v_lim_hi
                and abs(v_snap) <= min(max_vel, a_dt) + 1e-9
            ):
                delta = err
            else:
                delta = v_cmd * safe_dt
            nxt_j = prev[j] + delta
            if nxt_j < lo - 1e-9 or nxt_j > hi + 1e-9:
                nxt_j = min(hi, max(lo, nxt_j))
            step_capped[j] = nxt_j
            step_lim[j] = max_vel * safe_dt + 1e-6

        if in_ws_recovery:
            # When the measured/starting pose drifted outside the 2D CAD coupled boundary
            # (e.g. gravity droop onto the +30 deg pitch stop), allow monotonic recovery steps
            # strictly toward a valid in-workspace target without letting coupled axes drift
            # further away from neutral before re-entering the workspace.
            req_clamped = {
                j: min(self.config.joint_limits[j][1], max(self.config.joint_limits[j][0], float(requested[j])))
                for j in self.joints
            }
            if not self._is_pose_in_workspace(req_clamped):
                self._abort_motion('颈部当前姿态超出可动区域且目标无效，请先向零位方向恢复')
                return None
            nxt = dict(step_capped)
            if not self._is_pose_in_workspace(nxt):
                for _gname, (gjoints, _glo, _gstep, _gmask) in self.config.coupled_limits.groups.items():
                    for j in gjoints:
                        # Before re-entering workspace, do not move a coupled axis further from 0 than prev,
                        # while still respecting per-tick acceleration bounds v_bounds[j].
                        if abs(nxt[j]) > abs(prev[j]) + 1e-6:
                            v_lo, v_hi = v_bounds[j]
                            v_hold = max(v_lo, min(v_hi, 0.0))
                            lo_j, hi_j = self.config.joint_limits[j]
                            nxt[j] = min(hi_j, max(lo_j, prev[j] + v_hold * safe_dt))
                    d_prev = sum((prev[j] - req_clamped[j]) ** 2 for j in gjoints)
                    d_next = sum((nxt[j] - req_clamped[j]) ** 2 for j in gjoints)
                    if d_prev > 1e-8 and d_next >= d_prev - 1e-9:
                        self._abort_motion('颈部边界恢复步未向可行域内收敛，已中止运动')
                        return None
            for j in self.joints:
                v_new = (nxt[j] - prev[j]) / safe_dt
                v_lo, v_hi = v_bounds[j]
                if v_new < v_lo - 1e-5 or v_new > v_hi + 1e-5:
                    self._abort_motion(f'颈部边界恢复步超出加速度限制 ({j})，已中止运动')
                    return None
                self._cmd_vel[j] = v_new
            return nxt

        try:
            nxt = self.config.coupled_limits.project_step(
                self.config.joint_limits, prev, step_capped, step_lim,
            )
        except ValueError as exc:
            self._abort_motion(str(exc))
            return None

        # Verify velocity, acceleration, scalar limits, AND coupled limits post-projection across ALL axes
        for j in self.joints:
            lo, hi = self.config.joint_limits[j]
            v_actual = (nxt[j] - prev[j]) / safe_dt
            v_lo, v_hi = v_bounds[j]
            if (
                abs(v_actual) > max_vel + 1e-3
                or v_actual < v_lo - 1e-2
                or v_actual > v_hi + 1e-2
                or nxt[j] < lo - 1e-9
                or nxt[j] > hi + 1e-9
            ):
                clamped_j = min(hi, max(lo, prev[j] + max(v_lo, min(v_hi, v_actual)) * safe_dt))
                trial = dict(nxt)
                trial[j] = clamped_j
                try:
                    self._validate_full_pose(trial)
                    v_trial = (trial[j] - prev[j]) / safe_dt
                    if abs(v_trial) > max_vel + 1e-3 or v_trial < v_lo - 1e-2 or v_trial > v_hi + 1e-2:
                        raise ValueError(f'颈部轴 {j} 投影修正后仍超出加减速包络')
                    nxt = trial
                except ValueError as exc:
                    # If project_step strictly clipped step_capped toward prev against the hard
                    # coupled wall (valid pose, <= max_vel, no overshoot/reversal), keep the
                    # safe boundary-clamped step rather than pushing back out of the CAD workspace.
                    seg_lo = min(prev[j], step_capped[j]) - 1e-9
                    seg_hi = max(prev[j], step_capped[j]) + 1e-9
                    if (
                        lo - 1e-9 <= nxt[j] <= hi + 1e-9
                        and abs(v_actual) <= max_vel + 1e-3
                        and seg_lo <= nxt[j] <= seg_hi
                    ):
                        continue
                    self._abort_motion(f'颈部轴 {j} 投影后越限 ({exc})，已中止运动')
                    return None

        try:
            self._validate_full_pose(nxt)
        except ValueError as exc:
            self._abort_motion(str(exc))
            return None

        for j in self.joints:
            self._cmd_vel[j] = (nxt[j] - prev[j]) / safe_dt
        return nxt

    def _sample_trajectory(self, traj: _ActiveTrajectory, elapsed_s: float) -> dict[str, float]:
        wpts = traj.waypoints
        if elapsed_s >= traj.total_s or len(wpts) == 1:
            return dict(wpts[-1].positions)
        for idx in range(len(wpts) - 1):
            w0 = wpts[idx]
            w1 = wpts[idx + 1]
            if w0.time_s <= elapsed_s <= w1.time_s:
                span = w1.time_s - w0.time_s
                local_t = elapsed_s - w0.time_s
                if span <= 1e-9:
                    return dict(w1.positions)
                if (
                    w0.velocities is not None
                    and w1.velocities is not None
                    and w0.accelerations is not None
                    and w1.accelerations is not None
                ):
                    return {
                        j: _eval_hermite_quintic(
                            w0.positions[j], w0.velocities[j], w0.accelerations[j],
                            w1.positions[j], w1.velocities[j], w1.accelerations[j],
                            span, local_t,
                        )
                        for j in self.joints
                    }
                if w0.velocities is not None and w1.velocities is not None:
                    return {
                        j: _eval_hermite_cubic(
                            w0.positions[j], w0.velocities[j],
                            w1.positions[j], w1.velocities[j],
                            span, local_t,
                        )
                        for j in self.joints
                    }
                alpha = local_t / span
                return {
                    j: w0.positions[j] + (w1.positions[j] - w0.positions[j]) * alpha
                    for j in self.joints
                }
        return dict(wpts[-1].positions)

    def step(self, now_mono: float) -> NeckCommandOutput | None:
        if self.config is None or self._mode == 'idle':
            return None
        if self._mode == 'raw_center':
            if not self._raw_control_ready(now_mono) or self._raw_center_start is None or self._raw_center_goal is None:
                self._abort_motion(self._raw_ready_error(now_mono) or '颈部原始回中中止')
                return None
            elapsed = max(0.0, now_mono - self._raw_center_started_mono)
            dur = max(0.5, self._raw_center_duration_s)
            u = min(1.0, elapsed / dur)
            alpha = 0.5 * (1.0 - math.cos(math.pi * u))
            lo = int(self.config.model.raw_min)
            hi = int(self.config.model.raw_max)
            raw = [
                max(lo, min(hi, int(round(s + (g - s) * alpha))))
                for s, g in zip(self._raw_center_start, self._raw_center_goal)
            ]
            out = self._emit_raw_command(raw, force_emit=(u >= 1.0))
            if u >= 1.0:
                self._mode = 'idle'
                self._raw_center_start = None
                self._raw_center_goal = None
            return out
        if not self.is_ready(now_mono):
            self._abort_motion(self._ready_error(now_mono) or '颈部未就绪')
            return None

        dt = max(0.005, min(0.1, now_mono - self._last_step_mono))
        self._last_step_mono = now_mono
        prev = dict(self._cmd_pos) if self._cmd_pos else dict(self._measured_pos)

        if self._mode == 'target':
            in_ws_recovery = not self._is_pose_in_workspace(prev)
            nxt = self._advance_pose(prev, self._target_goal, dt, use_braking=True)
            if nxt is None:
                return None
            self._cmd_pos = nxt
            max_stop_vel = self._max_acceleration() * dt + 1e-6
            done = all(
                abs(nxt[j] - self._target_goal[j]) <= 1e-4
                and abs(self._cmd_vel.get(j, 0.0)) <= max_stop_vel
                for j in self.joints
            )
            out = self._encode_command(nxt, allow_ws_recovery=in_ws_recovery)
            if self._mode == 'idle':
                return None
            if done:
                self._mode = 'idle'
                self._target_goal = {}
                self._cmd_vel = {j: 0.0 for j in self.joints}
            return out

        if self._mode == 'trajectory' and self._trajectory is not None:
            traj = self._trajectory
            elapsed_s = max(0.0, now_mono - traj.started_mono)
            elapsed_ms = int(round(min(elapsed_s, traj.total_s) * 1000.0))
            self._traj_state.elapsed_ms = elapsed_ms

            desired = self._sample_trajectory(traj, elapsed_s)
            at_end = elapsed_s >= traj.total_s
            in_ws_recovery = not self._is_pose_in_workspace(prev)
            nxt = self._advance_pose(prev, desired, dt, use_braking=at_end)
            if nxt is None:
                return None
            self._cmd_pos = nxt
            out = self._encode_command(nxt, force_emit=at_end, allow_ws_recovery=in_ws_recovery)
            if self._mode == 'idle':
                return None
            max_stop_vel = self._max_acceleration() * dt + 1e-6
            if at_end and all(
                abs(nxt[j] - desired[j]) <= 1e-4
                and abs(self._cmd_vel.get(j, 0.0)) <= max_stop_vel
                for j in self.joints
            ):
                self._traj_state.elapsed_ms = self._traj_state.total_ms
                self._traj_state.active = False
                self._traj_state.completed = True
                self._trajectory = None
                self._mode = 'idle'
                self._cmd_vel = {j: 0.0 for j in self.joints}
            return out

        return None

    def _emit_raw_command(self, raw: list[int], *, force_emit: bool = False) -> NeckCommandOutput | None:
        if self.config is None:
            return None
        if not force_emit and self._last_sent_raw == raw and self._mode in ('target', 'raw_center'):
            return None
        self._last_sent_raw = list(raw)
        self._cmd_seq = (self._cmd_seq + 1) & 0xFFFFFFFF
        if self._cmd_seq == 0:
            self._cmd_seq = 1
        self.persist_cmd_seq(force=(self._persisted_seq == 0))
        spd = int(self.config.command_defaults.get('speed', 0))
        acc = int(self.config.command_defaults.get('acceleration', 0))
        trq = int(self.config.command_defaults.get('torque_limit', 0))
        return NeckCommandOutput(
            session_id=self._session_id,
            sequence=self._cmd_seq,
            axis_mask=ALL_SERVOS_MASK,
            position_raw=raw,
            speed=[spd] * 8,
            acceleration=[acc] * 8,
            torque_limit=[trq] * 8,
        )

    def _encode_command(
        self,
        pose: dict[str, float],
        *,
        force_emit: bool = False,
        allow_ws_recovery: bool = False,
    ) -> NeckCommandOutput | None:
        if self.config is None:
            return None
        try:
            if allow_ws_recovery:
                for j in self.joints:
                    val = float(pose[j])
                    lo, hi = self.config.joint_limits[j]
                    if not math.isfinite(val) or val < lo - 1e-9 or val > hi + 1e-9:
                        raise ValueError(f'颈部关节 {j}={val:.4f} 超出标量限位 [{lo:.4f}, {hi:.4f}]')
            else:
                self._validate_full_pose(pose)
            raw = list(self.config.model.joint_positions_to_raw(pose))
        except Exception as exc:
            self._abort_motion(f'颈部逆解/编码失败，已中止运动：{exc}')
            return None
        return self._emit_raw_command(raw, force_emit=force_emit)

    def status_dict(self, now_mono: float) -> dict[str, Any]:
        fresh = self.is_feedback_fresh(now_mono)
        pose_fresh = self.is_pose_fresh(now_mono)
        return {
            'available': self.config is not None,
            'model': self.model_name,
            'joints': list(self.joints),
            'mode': self._mode,
            'ready': self.is_ready(now_mono),
            'online': fresh and self._online_mask == ALL_SERVOS_MASK,
            'enabled': fresh and self._enabled_mask == ALL_SERVOS_MASK,
            'startup_state': self._startup_state if fresh else 0,
            'fault_latched': self._fault_latched if fresh else False,
            'fault_axis': self._fault_axis if fresh else 0,
            'fault_code': self._fault_code if fresh else 0,
            'online_mask': self._online_mask if fresh else 0,
            'enabled_mask': self._enabled_mask if fresh else 0,
            'feedback_fresh': fresh,
            'pose_fresh': pose_fresh,
            'pose_in_workspace': pose_fresh and self._is_pose_in_workspace(self._measured_pos),
            'estop_latched': self._estop_latched,
            'stop_epoch': self._stop_epoch,
            'boot_id': self._boot_id,
            'seq_persist_error': self._seq_persist_error,
            'reject': self._reject,
            'trajectory_state': self._traj_state.to_dict(),
        }
