"""Pure trajectory planning & region filtering ported 1:1 from frontend playback.ts / bvh_playback.ts.

Validated against golden vectors generated directly from the TypeScript implementation.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import re
from typing import Any, Iterable

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.signal import butter, sosfiltfilt

ALIGN_MS = 2500
RETURN_ZERO_SPEED_RAD_S = 0.4
RETURN_ZERO_MIN_MS = 2000
RETURN_ZERO_MAX_MS = 10000
ZERO_EPS_RAD = 0.005
TRAJ_MAX_MOTORS = 37
TRAJ_MAX_PLAN_POINTS = 200000
UINT32_MAX = 0xFFFFFFFF
BVH_SMOOTH_CUTOFF_HZ = 5.0
BVH_SMOOTH_ORDER = 2
BVH_ACCEL_LIMIT_FACTOR = 3.0

BODY_REGIONS = ('left_arm', 'right_arm', 'waist_hips', 'left_leg', 'right_leg', 'other')

_RE_LEFT_ARM = re.compile(r'^left_(scapula|shoulder|elbow|forearm|wrist)', re.IGNORECASE)
_RE_RIGHT_ARM = re.compile(r'^right_(scapula|shoulder|elbow|forearm|wrist)', re.IGNORECASE)
_RE_WAIST_HIPS = re.compile(r'^(waist|pelvis|torso|spine|hips)_', re.IGNORECASE)
_RE_LEFT_LEG = re.compile(r'^left_(hip|knee|shank|ankle|leg|foot)', re.IGNORECASE)
_RE_RIGHT_LEG = re.compile(r'^right_(hip|knee|shank|ankle|leg|foot)', re.IGNORECASE)


class PlannerError(ValueError):
    """Raised on invalid action data, limits, coupling, or region selection."""

    def __init__(self, message: str, *, code: str = 'invalid_argument') -> None:
        super().__init__(message)
        self.code = code


@dataclass(slots=True)
class PlannedPoint:
    positions: list[float]
    velocities: list[float]
    time_from_start_ns: int
    accelerations: list[float] = field(default_factory=list)


@dataclass(slots=True)
class PlannedTrajectory:
    ids: list[int]
    names: list[str]
    points: list[PlannedPoint]
    time_scale: float
    limit_clamped: bool
    total_joint_count: int
    duration_ms: int
    raw_linear: bool = False


def _js_round(x: float) -> int:
    """JavaScript Math.round semantics: half towards +infinity."""
    return math.floor(x + 0.5)


def classify_joint_region(joint_name: str) -> str:
    if _RE_LEFT_ARM.match(joint_name):
        return 'left_arm'
    if _RE_RIGHT_ARM.match(joint_name):
        return 'right_arm'
    if _RE_WAIST_HIPS.match(joint_name):
        return 'waist_hips'
    if _RE_LEFT_LEG.match(joint_name):
        return 'left_leg'
    if _RE_RIGHT_LEG.match(joint_name):
        return 'right_leg'
    return 'other'


def select_active_follow_joints(
    ready_groups: Iterable[dict[str, Any]],
    selected_regions: set[str],
) -> list[str]:
    joints: list[str] = []
    for group in ready_groups:
        g_joints = group.get('joints') or []
        if g_joints and all(classify_joint_region(j) in selected_regions for j in g_joints):
            joints.extend(str(j) for j in g_joints)
    return joints


def compute_return_zero_duration_ms(
    positions: Iterable[float],
    target_positions: Iterable[float] | None = None,
) -> int:
    max_abs = 0.0
    if target_positions is None:
        for val in positions:
            f = float(val)
            if math.isfinite(f):
                max_abs = max(max_abs, abs(f))
    else:
        for cur, tgt in zip(positions, target_positions):
            c = float(cur)
            t = float(tgt)
            if math.isfinite(c) and math.isfinite(t):
                max_abs = max(max_abs, abs(c - t))
    if max_abs < ZERO_EPS_RAD:
        return 1000
    raw = math.ceil((max_abs / RETURN_ZERO_SPEED_RAD_S) * 1000.0)
    return min(RETURN_ZERO_MAX_MS, max(RETURN_ZERO_MIN_MS, int(raw)))


def build_return_pose_plan(
    names: list[str],
    ids: list[int],
    from_positions: list[float],
    target_positions: list[float],
) -> PlannedTrajectory:
    targets = [float(v) if math.isfinite(float(v)) else 0.0 for v in target_positions]
    duration_ms = compute_return_zero_duration_ms(from_positions, targets)
    return PlannedTrajectory(
        ids=list(ids),
        names=list(names),
        points=[
            PlannedPoint(
                positions=targets,
                velocities=[0.0] * len(names),
                time_from_start_ns=duration_ms * 1_000_000,
            ),
        ],
        time_scale=1.0,
        limit_clamped=False,
        total_joint_count=len(names),
        duration_ms=duration_ms,
        raw_linear=False,
    )


def build_return_zero_plan(
    names: list[str],
    ids: list[int],
    from_positions: list[float],
) -> PlannedTrajectory:
    return build_return_pose_plan(names, ids, from_positions, [0.0] * len(names))


def load_json_series(document: Any) -> dict[str, Any]:
    if not isinstance(document, dict):
        raise PlannerError('不是 JSON 对象')
    interpolation = document.get('interpolation', 'monotone')
    if interpolation not in ('monotone', 'linear'):
        raise PlannerError('动作插值模式只能为 monotone 或 linear')
    raw_ids = document.get('target_ids') or []
    ids: list[int] = []
    seen: set[int] = set()
    for raw in raw_ids:
        mid = int(raw)
        if mid not in seen:
            seen.add(mid)
            ids.append(mid)
    if not ids:
        raise PlannerError('动作缺 target_ids')
    id_set = set(ids)
    buckets: dict[int, dict[int, tuple[float, float, float]]] = {}
    for point in document.get('points') or []:
        if not isinstance(point, dict):
            continue
        mid = int(point['motor_id'])
        if mid not in id_set:
            continue
        raw_t = float(point.get('time_from_start_ms', float('nan')))
        if not math.isfinite(raw_t):
            raise PlannerError('路点缺 time_from_start_ms')
        t = _js_round(raw_t)
        effort = point['effort'] if point.get('effort') is not None else point.get('torque', 0.0)
        buckets.setdefault(t, {})[mid] = (
            float(point['position']),
            float(point.get('velocity') or 0.0),
            float(effort),
        )
    zero = {mid: (0.0, 0.0, 0.0) for mid in ids}
    steps: list[dict[str, Any]] = []
    for t in sorted(buckets.keys()):
        vals = dict(steps[-1]['vals'] if steps else zero)
        vals.update(buckets[t])
        steps.append({'t': t, 'vals': vals})
    if not steps:
        raise PlannerError('动作没有路点')
    return {'ids': ids, 'steps': steps, 'interpolation': interpolation}


def _validate_raw_plan_bounds(steps: list[dict[str, Any]], ids: list[int]) -> None:
    if len(ids) < 1 or len(ids) > TRAJ_MAX_MOTORS:
        raise PlannerError(f'动作电机数量须在 1～{TRAJ_MAX_MOTORS}')
    if len(steps) * len(ids) > TRAJ_MAX_PLAN_POINTS:
        raise PlannerError(f'动作最多 {TRAJ_MAX_PLAN_POINTS} 个电机路点，请缩减采样后重试')
    t0 = steps[0]['t']
    for index, step in enumerate(steps):
        t_ms = ALIGN_MS + step['t'] - t0
        if t_ms <= 0 or t_ms > UINT32_MAX:
            raise PlannerError('轨迹路点须为有限值，时间须为正毫秒且不超过 uint32')
        for mid in ids:
            pos, vel, eff = step['vals'][mid]
            vel_use = 0.0 if index == 0 else vel
            eff_use = 0.0 if index == 0 else eff
            if not (math.isfinite(pos) and math.isfinite(vel_use) and math.isfinite(eff_use)):
                raise PlannerError('轨迹路点须为有限值，时间须为正毫秒且不超过 uint32')


def raw_coupling_error(
    model_meta: dict[str, Any] | None,
    runtime_transmission: dict[str, Any] | None,
    model: str,
    ids: list[int],
) -> str:
    if not ids:
        return ''
    id_set = {int(i) for i in ids}
    if model_meta and model_meta.get('model') == model and model_meta.get('hardware_ready') is False:
        hil_groups = (runtime_transmission or {}).get('control_groups')
        if not isinstance(hil_groups, list) or not hil_groups:
            return str(model_meta.get('hardware_block_reason') or '传动参数待标定')
        hil_motor_ids = {
            int(m['id']) for g in hil_groups for m in (g.get('motors') or []) if m.get('id') is not None
        }
        for mid in ids:
            if int(mid) not in hil_motor_ids:
                return f'm{mid} 不属于当前 HIL 控制传动组'
        for g in list(model_meta.get('groups') or []) + list(hil_groups):
            motors = g.get('motors') or []
            joints = g.get('joints') or []
            if (len(motors) > 1 or len(joints) > 1) and any(int(m['id']) in id_set for m in motors):
                return f"传动组 {g.get('name', '')} 必须使用关节目标；原始电机命令不执行混控"
        return ''
    if not model_meta or model_meta.get('model') != model or not isinstance(model_meta.get('groups'), list):
        return '当前模型传动配置未就绪，拒绝原始运动下发'
    groups = model_meta['groups']
    known = {int(m['id']) for g in groups for m in (g.get('motors') or []) if m.get('id') is not None}
    for mid in ids:
        if int(mid) not in known:
            return f'm{mid} 不属于当前模型传动组'
    for g in groups:
        motors = g.get('motors') or []
        joints = g.get('joints') or []
        if (len(motors) > 1 or len(joints) > 1) and any(int(m['id']) in id_set for m in motors):
            return f"传动组 {g.get('name', '')} 必须使用关节目标；原始电机命令不执行混控"
    return ''


def motor_joint_map(
    groups: list[dict[str, Any]] | None,
    direct_mapping: dict[str, str] | None = None,
) -> dict[int, str]:
    mapping: dict[int, str] = {}
    for g in groups or []:
        motors = g.get('motors') or []
        joints = g.get('joints') or []
        if len(motors) == 1 and len(joints) == 1:
            mapping[int(motors[0]['id'])] = str(joints[0])
    if isinstance(direct_mapping, dict):
        for raw_id, name in direct_mapping.items():
            mid = int(raw_id)
            if mid not in mapping:
                mapping[mid] = str(name)
    return mapping


def _compute_scale_permille(speed: float, min_limit_scale: float = 0.0) -> tuple[int, bool]:
    requested_scale = 1.0 / speed
    limit_clamped = min_limit_scale > requested_scale
    exact_req_permille = requested_scale * 1000.0
    rounded_req_permille = _js_round(exact_req_permille)
    if limit_clamped:
        scale_permille = math.ceil(min_limit_scale * (1.0 + 1e-6) * 1000.0)
    elif (
        abs(exact_req_permille - rounded_req_permille) < 1e-9
        and rounded_req_permille >= 1
        and min_limit_scale <= rounded_req_permille / 1000.0
    ):
        scale_permille = rounded_req_permille
    else:
        scale_permille = max(1, math.ceil(requested_scale * (1.0 + 1e-6) * 1000.0))
    return int(scale_permille), limit_clamped


def build_json_joint_plan(
    series: dict[str, Any],
    groups: list[dict[str, Any]],
    direct_mapping: dict[str, str] | None = None,
    *,
    align_ms: int = ALIGN_MS,
    speed: float = 1.0,
    regions: set[str] | None = None,
) -> PlannedTrajectory:
    if not math.isfinite(speed) or speed <= 0.0:
        raise PlannerError('播放速度必须为正数')
    steps = series['steps']
    raw_ids = series['ids']
    _validate_raw_plan_bounds(steps, raw_ids)
    jmap = motor_joint_map(groups, direct_mapping)
    resolved: list[tuple[int, str]] = []
    for mid in raw_ids:
        jname = jmap.get(mid)
        if not jname:
            raise PlannerError('缺少电机到关节的映射')
        resolved.append((mid, jname))
    entries = [
        (mid, name)
        for mid, name in resolved
        if regions is None or classify_joint_region(name) in regions
    ]
    if not entries:
        raise PlannerError('该动作在当前所选播放部位中没有可播放关节')
    ids = [mid for mid, _ in entries]
    names = [name for _, name in entries]
    scale_permille, _ = _compute_scale_permille(speed)
    time_scale = scale_permille / 1000.0
    t0 = steps[0]['t']
    is_linear = series['interpolation'] == 'linear'
    points: list[PlannedPoint] = []
    for index, step in enumerate(steps):
        ns = align_ms * 1_000_000 + (step['t'] - t0) * scale_permille * 1000
        if ns > UINT32_MAX * 1_000_000:
            raise PlannerError('动作调速后总时长超过 uint32 毫秒范围')
        pos = [float(step['vals'][mid][0]) for mid in ids]
        vel = [] if is_linear else [
            0.0 if index == 0 else float(step['vals'][mid][1]) / time_scale
            for mid in ids
        ]
        points.append(PlannedPoint(positions=pos, velocities=vel, time_from_start_ns=int(ns)))
    last_ns = points[-1].time_from_start_ns
    return PlannedTrajectory(
        ids=ids,
        names=names,
        points=points,
        time_scale=time_scale,
        limit_clamped=False,
        total_joint_count=len(raw_ids),
        duration_ms=int(last_ns // 1_000_000),
        raw_linear=is_linear,
    )


def _smooth_bvh_positions(
    positions: np.ndarray,
    frame_time: float,
    cutoff_hz: float,
) -> np.ndarray:
    """Zero-phase Butterworth low-pass smoothing with original per-joint range clamping."""
    n_pts = positions.shape[0]
    if cutoff_hz <= 0.0 or n_pts < 6:
        return positions
    nyq = 0.5 / frame_time
    wn = cutoff_hz / nyq
    if not (0.0 < wn < 0.9):
        return positions
    sos = butter(BVH_SMOOTH_ORDER, wn, btype='low', output='sos')
    padlen = min(3 * (2 * sos.shape[0] + 1), n_pts - 1)
    smoothed = sosfiltfilt(sos, positions, axis=0, padtype='odd', padlen=padlen)
    raw_min = np.min(positions, axis=0)
    raw_max = np.max(positions, axis=0)
    return np.clip(smoothed, raw_min, raw_max)


def _quintic_peak_vel_and_acc(
    p0: np.ndarray,
    v0: np.ndarray,
    a0: np.ndarray,
    p1: np.ndarray,
    v1: np.ndarray,
    a1: np.ndarray,
    dt: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Exact per-segment peak |velocity| and |acceleration| for quintic Hermite segments."""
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

    peak_v = np.maximum(np.abs(v0), np.abs(v1))
    peak_a = np.maximum(np.abs(a0), np.abs(a1))

    # Degree-5 Bezier control points -> degree-4 velocity & degree-3 acceleration hull bounds
    b0 = p0
    b1 = p0 + 0.2 * V0
    b2 = p0 + 0.4 * V0 + 0.1 * A0
    b3 = p1 - 0.4 * V1 + 0.1 * A1
    b4 = p1 - 0.2 * V1
    b5 = p1

    # Acceleration extrema: quadratic 60*c5*u^2 + 24*c4*u + 6*c3 = 0 (u in (0, 1))
    qa = 60.0 * c5
    qb = 24.0 * c4
    qc = 6.0 * c3
    inv_dt2 = 1.0 / (dt * dt)
    has_qa = np.abs(qa) > 1e-14
    disc_a = qb * qb - 4.0 * qa * qc
    has_roots_a = has_qa & (disc_a >= 0.0)
    sqrt_disc_a = np.sqrt(np.where(has_roots_a, disc_a, 0.0))
    denom_qa = np.where(has_qa, 2.0 * qa, 1.0)
    for u in ((-qb + sqrt_disc_a) / denom_qa, (-qb - sqrt_disc_a) / denom_qa):
        in_seg = has_roots_a & (u > 0.0) & (u < 1.0)
        if in_seg.any():
            acc_u = np.abs((2.0 * c2 + (6.0 * c3 + (12.0 * c4 + 20.0 * c5 * u) * u) * u) * inv_dt2)
            peak_a = np.maximum(peak_a, np.where(in_seg, acc_u, 0.0))
    lin_a = (~has_qa) & (np.abs(qb) > 1e-14)
    if lin_a.any():
        ua = -qc / np.where(lin_a, qb, 1.0)
        in_seg = lin_a & (ua > 0.0) & (ua < 1.0)
        if in_seg.any():
            acc_u = np.abs((2.0 * c2 + (6.0 * c3 + 12.0 * c4 * ua) * ua) * inv_dt2)
            peak_a = np.maximum(peak_a, np.where(in_seg, acc_u, 0.0))

    # Velocity extrema: cubic 20*c5*u^3 + 12*c4*u^2 + 6*c3*u + 2*c2 = 0
    inv_dt = 1.0 / dt
    vel_hull = np.maximum.reduce([
        np.abs((b1 - b0) * 5.0 * inv_dt),
        np.abs((b2 - b1) * 5.0 * inv_dt),
        np.abs((b3 - b2) * 5.0 * inv_dt),
        np.abs((b4 - b3) * 5.0 * inv_dt),
        np.abs((b5 - b4) * 5.0 * inv_dt),
    ])
    need_v = vel_hull > peak_v + 1e-12
    if need_v.any():
        # Fast closed-form for pure cubic interior segments (c4 == c5 == 0)
        pure_cubic = need_v & (np.abs(c5) <= 1e-12) & (np.abs(c4) <= 1e-12) & (np.abs(c3) > 1e-14)
        if pure_cubic.any():
            uv = -c2 / np.where(pure_cubic, 3.0 * c3, 1.0)
            in_seg = pure_cubic & (uv > 0.0) & (uv < 1.0)
            if in_seg.any():
                vel_u = np.abs((c1 + (2.0 * c2 + 3.0 * c3 * uv) * uv) * inv_dt)
                peak_v = np.maximum(peak_v, np.where(in_seg, vel_u, 0.0))
        general_v = need_v & (~pure_cubic)
        if general_v.any():
            for i, j in np.argwhere(general_v):
                coeffs = (
                    20.0 * float(c5[i, j]),
                    12.0 * float(c4[i, j]),
                    6.0 * float(c3[i, j]),
                    2.0 * float(c2[i, j]),
                )
                first_nz = next((k for k, v in enumerate(coeffs) if abs(v) > 1e-14), None)
                if first_nz is None or first_nz >= 3:
                    continue
                roots = np.roots(coeffs[first_nz:])
                h = float(dt[i, 0])
                c1v, c2v, c3v, c4v, c5v = (
                    float(c1[i, j]), float(c2[i, j]), float(c3[i, j]),
                    float(c4[i, j]), float(c5[i, j]),
                )
                pv = float(peak_v[i, j])
                for r in roots:
                    if abs(r.imag) <= 1e-9:
                        u = float(r.real)
                        if 0.0 < u < 1.0:
                            vel_u = abs((c1v + (2.0 * c2v + (3.0 * c3v + (4.0 * c4v + 5.0 * c5v * u) * u) * u) * u) / h)
                            if vel_u > pv:
                                pv = vel_u
                peak_v[i, j] = pv

    return peak_v, peak_a


def build_bvh_plan(
    motion: dict[str, Any],
    all_controlled: list[str],
    groups: list[dict[str, Any]],
    velocity_limits_map: dict[str, float],
    *,
    align_ms: int = ALIGN_MS,
    speed: float = 1.0,
    regions: set[str] | None = None,
    smooth_cutoff_hz: float = BVH_SMOOTH_CUTOFF_HZ,
    accel_limit_factor: float = BVH_ACCEL_LIMIT_FACTOR,
    collision_pusher: Any = None,
    base_pose: dict[str, float] | None = None,
    joint_limits_map: dict[str, tuple[float, float]] | None = None,
    workspace: Any = None,
    l2_margin_m: float = 0.015,
    l1_margin_m: float = 0.010,
) -> PlannedTrajectory:
    if not math.isfinite(speed) or speed <= 0.0:
        raise PlannerError('播放速度必须为正数')
    if not math.isfinite(smooth_cutoff_hz) or smooth_cutoff_hz < 0.0:
        raise PlannerError('BVH 平滑截止频率必须为非负有限值')
    if not math.isfinite(accel_limit_factor) or accel_limit_factor < 0.0:
        raise PlannerError('BVH 加速度限位系数必须为非负有限值')
    source_names = motion.get('joint_names')
    positions = motion.get('positions')
    frame_time = motion.get('frame_time')
    if (
        not isinstance(source_names, list)
        or not source_names
        or any(not isinstance(n, str) or not n for n in source_names)
        or len(set(source_names)) != len(source_names)
        or not isinstance(frame_time, (int, float))
        or isinstance(frame_time, bool)
        or not math.isfinite(frame_time)
        or frame_time <= 0
        or not isinstance(positions, list)
        or not positions
        or any(
            not isinstance(row, list)
            or len(row) != len(source_names)
            or any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in row)
            for row in positions
        )
    ):
        raise PlannerError('BVH 关节轨迹格式无效')

    valid_groups = [g for g in (groups or []) if g.get('joints')]
    names = list(all_controlled)
    if regions is not None:
        controlled_set = set(all_controlled)
        active_groups = [
            g for g in valid_groups if all(j in controlled_set for j in g['joints'])
        ]
        allowed = set(select_active_follow_joints(active_groups, regions))
        names = [n for n in all_controlled if n in allowed]
        if not names:
            raise PlannerError('当前所选播放部位没有可控制的关节')

    source_index = {n: idx for idx, n in enumerate(source_names)}
    indices: list[int] = []
    vel_limits: list[float] = []
    for name in names:
        if name not in source_index:
            raise PlannerError(f'BVH 转换结果缺少当前控制关节 {name}')
        indices.append(source_index[name])
        lim = velocity_limits_map.get(name)
        if lim is None or not math.isfinite(lim) or lim <= 0.0:
            raise PlannerError(f'{name} 缺少主机速度限位回读，请更新主机控制程序')
        vel_limits.append(float(lim))

    name_set = set(names)
    ids_seen: set[int] = set()
    ids: list[int] = []
    for g in valid_groups:
        if any(j in name_set for j in g.get('joints') or []):
            for m in g.get('motors') or []:
                mid = int(m['id'])
                if mid not in ids_seen:
                    ids_seen.add(mid)
                    ids.append(mid)

    n_pts = len(positions)
    n_j = len(names)
    align_ns = int(align_ms) * 1_000_000
    raw_rel_ns = [_js_round(idx * frame_time * 1_000_000_000.0) for idx in range(n_pts)]
    if (
        align_ns + raw_rel_ns[-1] > UINT32_MAX * 1_000_000
        or any(raw_rel_ns[i] <= raw_rel_ns[i - 1] for i in range(1, n_pts))
    ):
        raise PlannerError('BVH 采样时间须严格递增且不超过 uint32 毫秒范围')

    raw_pos = np.asarray([[float(row[c]) for c in indices] for row in positions], dtype=np.float64)
    pt_pos = _smooth_bvh_positions(raw_pos, float(frame_time), float(smooth_cutoff_hz))
    t_sec = np.asarray(raw_rel_ns, dtype=np.float64) * 1e-9

    def _fit_and_scale(pos_arr: np.ndarray):
        vel_arr = np.zeros((n_pts, n_j), dtype=np.float64)
        acc_arr = np.zeros((n_pts, n_j), dtype=np.float64)
        if n_pts >= 3:
            # Clamped C2 cubic spline yields continuous velocities & accelerations across interior knots,
            # while zeroing boundary accelerations gives jerk-smooth quintic ease-in/ease-out segments.
            cs = CubicSpline(t_sec, pos_arr, axis=0, bc_type='clamped')
            vel_arr = cs(t_sec, 1)
            acc_arr = cs(t_sec, 2)
            vel_arr[0, :] = 0.0
            vel_arr[-1, :] = 0.0
            acc_arr[0, :] = 0.0
            acc_arr[-1, :] = 0.0
        min_scale = 0.0
        if n_pts >= 2:
            dt = np.diff(t_sec)[:, None]
            peak_v, peak_a = _quintic_peak_vel_and_acc(
                pos_arr[:-1], vel_arr[:-1], acc_arr[:-1],
                pos_arr[1:], vel_arr[1:], acc_arr[1:],
                dt,
            )
            if not (np.isfinite(peak_v).all() and np.isfinite(peak_a).all()):
                raise PlannerError('BVH 插值速度或加速度必须为有限值')
            vl_arr = np.asarray(vel_limits, dtype=np.float64)[None, :]
            min_scale = float(np.max(peak_v / vl_arr))
            if accel_limit_factor > 0.0:
                al_arr = vl_arr * float(accel_limit_factor)
                acc_scale = float(np.max(np.sqrt(peak_a / al_arr)))
                min_scale = max(min_scale, acc_scale)
        sp, clamped = _compute_scale_permille(speed, min_scale)
        ts = sp / 1000.0
        inv_s = 1.0 / ts
        inv_s2 = inv_s * inv_s
        ns = [align_ns + (rel_ns * sp + 500) // 1000 for rel_ns in raw_rel_ns]
        if (
            any(x > UINT32_MAX * 1_000_000 for x in ns)
            or any(ns[i] <= ns[i - 1] for i in range(1, n_pts))
        ):
            raise PlannerError('BVH 降速后总时长超过 uint32 毫秒范围')
        return vel_arr * inv_s, acc_arr * inv_s2, ns, ts, clamped

    if collision_pusher is not None:
        lim_map = dict(joint_limits_map or {})
        verified = False
        worst_d = math.inf
        adaptive_bvh = base_pose is not None
        for attempt_margin in (float(l2_margin_m), float(l2_margin_m) + 0.005):
            pushed_pos, pushed_ok, _ = collision_pusher.push_bvh_sequence(
                pt_pos,
                names,
                lim_map,
                base_pose=base_pose,
                workspace=workspace,
                frame_time=float(frame_time),
                l2_margin_m=attempt_margin,
                l1_margin_m=float(l1_margin_m),
                smooth_cutoff_hz=float(smooth_cutoff_hz),
                adaptive_subset=adaptive_bvh,
            )
            s_vel, s_acc, nanoseconds, time_scale, limit_clamped = _fit_and_scale(pushed_pos)
            scaled_t = np.asarray(nanoseconds, dtype=np.float64) * 1e-9
            ok_dense, worst_d, _ = collision_pusher.verify_quintic_clearance(
                pushed_pos,
                s_vel,
                s_acc,
                scaled_t,
                names,
                base_pose=base_pose,
                adaptive_subset=adaptive_bvh,
                min_margin_m=float(l1_margin_m),
                sample_hz=200.0,
            )
            if pushed_ok and ok_dense:
                pt_pos = pushed_pos
                verified = True
                break
        if not verified:
            raise PlannerError(
                f'BVH 轨迹存在自碰撞风险（最小间隙 {worst_d * 1000.0:.1f} mm < {l1_margin_m * 1000.0:.0f} mm），已拒绝播放',
                code='self_collision',
            )
    else:
        s_vel, s_acc, nanoseconds, time_scale, limit_clamped = _fit_and_scale(pt_pos)

    scaled_vel = s_vel.tolist()
    scaled_acc = s_acc.tolist()
    pos_list = pt_pos.tolist()
    points = [
        PlannedPoint(
            positions=pos_list[i],
            velocities=scaled_vel[i],
            accelerations=scaled_acc[i],
            time_from_start_ns=int(nanoseconds[i]),
        )
        for i in range(n_pts)
    ]
    return PlannedTrajectory(
        ids=ids,
        names=names,
        points=points,
        time_scale=time_scale,
        limit_clamped=limit_clamped,
        total_joint_count=len(all_controlled),
        duration_ms=int(nanoseconds[-1] // 1_000_000),
        raw_linear=False,
    )
