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
from scipy.ndimage import gaussian_filter1d, maximum_filter1d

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
BVH_MAX_PLAN_HZ = 60.0
_GAUSSIAN_3DB_SIGMA_COEFF = 0.132505  # sqrt(ln(2)/2) / (2*pi) -> exact -3 dB cutoff at fc Hz
SEAMLESS_WRAP_POS_RAD = 0.05
LOOP_CHUNK_MAX_S = 18.0
LOOP_CHUNK_MAX_POINTS = 4000
LOOP_WRAP_MIN_MS = 400
LOOP_SEAM_LIMIT_UTIL = 0.70
_MIN_JERK_PEAK_VEL_COEFF = 1.875
_MIN_JERK_PEAK_ACC_COEFF = 5.773502691896258  # 10 / sqrt(3)

BODY_REGIONS = ('left_arm', 'right_arm', 'waist_hips', 'left_leg', 'right_leg', 'neck', 'other')

_RE_LEFT_ARM = re.compile(r'^left_(scapula|shoulder|elbow|forearm|wrist)', re.IGNORECASE)
_RE_RIGHT_ARM = re.compile(r'^right_(scapula|shoulder|elbow|forearm|wrist)', re.IGNORECASE)
_RE_WAIST_HIPS = re.compile(r'^(waist|pelvis|torso|spine|hips)_', re.IGNORECASE)
_RE_LEFT_LEG = re.compile(r'^left_(hip|knee|shank|ankle|leg|foot)', re.IGNORECASE)
_RE_RIGHT_LEG = re.compile(r'^right_(hip|knee|shank|ankle|leg|foot)', re.IGNORECASE)
_RE_NECK = re.compile(r'^(neck|head)_', re.IGNORECASE)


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
    align_ms: int = ALIGN_MS
    rounds_per_chunk: int = 1
    round_end_ms: list[int] = field(default_factory=list)
    chunk_wrap_ms: int = ALIGN_MS
    collision_clamped: bool = False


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
    if _RE_NECK.match(joint_name):
        return 'neck'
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
        align_ms=duration_ms,
        rounds_per_chunk=1,
        round_end_ms=[duration_ms],
        chunk_wrap_ms=duration_ms,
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
    duration_ms = int(last_ns // 1_000_000)
    return PlannedTrajectory(
        ids=ids,
        names=names,
        points=points,
        time_scale=time_scale,
        limit_clamped=False,
        total_joint_count=len(raw_ids),
        duration_ms=duration_ms,
        raw_linear=is_linear,
        align_ms=int(align_ms),
        rounds_per_chunk=1,
        round_end_ms=[duration_ms],
        chunk_wrap_ms=int(align_ms),
    )


def _smooth_bvh_positions(
    positions: np.ndarray,
    frame_time: float,
    cutoff_hz: float,
) -> np.ndarray:
    """Zero-phase, zero-overshoot Gaussian low-pass smoothing.

    Unlike IIR Butterworth + hard np.clip (which clips Gibbs undershoot flat at joint limits
    and creates C0 corners with huge spurious second derivatives), a Gaussian kernel has
    strictly non-negative convex weights so it never overshoots [min, max] and stays C-inf.
    """
    n_pts = positions.shape[0]
    if cutoff_hz <= 0.0 or n_pts < 6:
        return positions
    nyq = 0.5 / frame_time
    if not (0.0 < cutoff_hz < 0.9 * nyq):
        return positions
    sigma_frames = max(0.95, (_GAUSSIAN_3DB_SIGMA_COEFF / float(cutoff_hz)) / float(frame_time))
    smoothed = gaussian_filter1d(positions, sigma=sigma_frames, axis=0, mode='nearest')
    # Only guard floating-point rounding drift without introducing hard-clip kinks.
    raw_min = np.min(positions, axis=0)
    raw_max = np.max(positions, axis=0)
    return np.clip(smoothed, raw_min, raw_max)


def _resample_high_rate_bvh(
    positions: np.ndarray,
    frame_time: float,
    max_hz: float = BVH_MAX_PLAN_HZ,
) -> tuple[np.ndarray, float]:
    """Anti-aliased uniform downsampling for high-rate (>65 Hz) BVH clips to <=60 Hz waypoints.

    Preserves exact start/end poses and uniform frame spacing while preventing tiny 4ms dt
    from squaring minor IK/collision-push residuals into massive acceleration spikes.
    """
    n_pts = positions.shape[0]
    if n_pts < 6 or frame_time <= 0.0 or max_hz <= 0.0:
        return positions, frame_time
    fps = 1.0 / frame_time
    if fps <= max_hz + 5.0:
        return positions, frame_time
    total_s = (n_pts - 1) * frame_time
    new_pts = max(6, int(round(total_s * max_hz)) + 1)
    if new_pts >= n_pts:
        return positions, frame_time
    # Light zero-overshoot anti-alias filter (0.25 * max_hz = 15 Hz) before resampling to 60 Hz
    aa_cutoff_hz = 0.25 * max_hz
    sigma_aa = (_GAUSSIAN_3DB_SIGMA_COEFF / aa_cutoff_hz) / frame_time
    filtered = (
        gaussian_filter1d(positions, sigma=sigma_aa, axis=0, mode='nearest')
        if sigma_aa >= 0.25
        else positions
    )
    t_old = np.arange(n_pts, dtype=np.float64) * frame_time
    t_new = np.linspace(0.0, total_s, new_pts, dtype=np.float64)
    out = np.empty((new_pts, positions.shape[1]), dtype=np.float64)
    for col in range(positions.shape[1]):
        out[:, col] = np.interp(t_new, t_old, filtered[:, col])
    out[0, :] = positions[0, :]
    out[-1, :] = positions[-1, :]
    return out, total_s / float(new_pts - 1)


def _ease_bvh_boundaries(
    positions: np.ndarray,
    frame_time: float,
    vel_limits: list[float],
    accel_limit_factor: float,
) -> np.ndarray:
    """Apply C2 smoothstep velocity ramp-in / ramp-out at chunk boundaries.

    Avoids artificial 1-frame acceleration spikes (and 5-10x global slowdowns) when a BVH clip
    starts from a T-pose ramp or ends mid-motion while preserving uniform frame spacing,
    zero boundary velocity/acceleration, and original per-joint excursion bounds.
    """
    n_pts = positions.shape[0]
    if n_pts < 12 or accel_limit_factor <= 0.0:
        return positions
    k_cap = min(30, n_pts // 10, max(0, int(round(0.5 / frame_time))))
    if k_cap < 2:
        return positions
    t = np.arange(n_pts, dtype=np.float64) * frame_time
    cs = CubicSpline(t, positions, axis=0, bc_type='not-a-knot')
    v_nat = cs(t, 1)
    al = np.maximum(np.asarray(vel_limits, dtype=np.float64) * float(accel_limit_factor), 1e-6)

    v_start = np.max(np.abs(v_nat[:min(3, n_pts)]), axis=0)
    t_in_req = float(np.max(1.6 * v_start / al))
    k_in = min(int(math.ceil(t_in_req / frame_time)) if t_in_req > 1.5 * frame_time else 0, k_cap)

    v_end = np.max(np.abs(v_nat[max(0, n_pts - 3):]), axis=0)
    t_out_req = float(np.max(1.6 * v_end / al))
    k_out = min(int(math.ceil(t_out_req / frame_time)) if t_out_req > 1.5 * frame_time else 0, k_cap)

    if k_in < 2 and k_out < 2:
        return positions

    out = positions.copy()
    if k_in >= 2:
        s = np.linspace(0.0, 1.0, k_in + 1)
        w = (s * s * (3.0 - 2.0 * s))[:, None]
        v_eased = w * v_nat[:k_in + 1]
        steps = 0.5 * (v_eased[:-1] + v_eased[1:]) * frame_time
        out[:k_in] = out[k_in] - np.cumsum(steps[::-1], axis=0)[::-1]
    if k_out >= 2:
        idx0 = n_pts - 1 - k_out
        s = np.linspace(1.0, 0.0, k_out + 1)
        w = (s * s * (3.0 - 2.0 * s))[:, None]
        v_eased = w * v_nat[idx0:]
        steps = 0.5 * (v_eased[:-1] + v_eased[1:]) * frame_time
        out[idx0 + 1:] = out[idx0] + np.cumsum(steps, axis=0)
    raw_min = np.min(positions, axis=0)
    raw_max = np.max(positions, axis=0)
    return np.clip(out, raw_min, raw_max)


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


def compute_min_jerk_transition_ms(
    delta_positions: np.ndarray | Iterable[float],
    vel_limits: np.ndarray | Iterable[float],
    accel_limit_factor: float = BVH_ACCEL_LIMIT_FACTOR,
    *,
    utilization: float = LOOP_SEAM_LIMIT_UTIL,
    min_ms: int = LOOP_WRAP_MIN_MS,
) -> int:
    """Minimum zero-to-zero min-jerk duration (ms) respecting peak velocity & acceleration limits."""
    deltas = np.abs(np.asarray(list(delta_positions) if not isinstance(delta_positions, np.ndarray) else delta_positions, dtype=np.float64))
    vlims = np.asarray(list(vel_limits) if not isinstance(vel_limits, np.ndarray) else vel_limits, dtype=np.float64)
    if deltas.size == 0 or float(np.max(deltas)) < ZERO_EPS_RAD:
        return int(min_ms)
    u = max(0.1, min(0.95, float(utilization)))
    eff_v = np.maximum(vlims * u, 1e-6)
    t_vel = float(np.max((_MIN_JERK_PEAK_VEL_COEFF * deltas) / eff_v))
    t_acc = 0.0
    if accel_limit_factor > 0.0:
        eff_a = np.maximum(vlims * float(accel_limit_factor) * u, 1e-6)
        t_acc = float(np.max(np.sqrt((_MIN_JERK_PEAK_ACC_COEFF * deltas) / eff_a)))
    t_req_ms = int(math.ceil(max(t_vel, t_acc) * 1000.0))
    return max(int(min_ms), t_req_ms)


def with_align_ms(plan: PlannedTrajectory, new_align_ms: int) -> PlannedTrajectory:
    """Return a shallow-shifted copy of `plan` with segment 0 duration replaced by `new_align_ms`."""
    target_ms = max(1, int(new_align_ms))
    if target_ms == plan.align_ms or not plan.points:
        return plan
    delta_ns = (target_ms - int(plan.align_ms)) * 1_000_000
    shifted_points = [
        PlannedPoint(
            positions=p.positions,
            velocities=p.velocities,
            accelerations=p.accelerations,
            time_from_start_ns=int(p.time_from_start_ns + delta_ns),
        )
        for p in plan.points
    ]
    if shifted_points[0].time_from_start_ns <= 0 or shifted_points[-1].time_from_start_ns > UINT32_MAX * 1_000_000:
        raise PlannerError('循环衔接时长超出合法范围')
    delta_ms = target_ms - int(plan.align_ms)
    shifted_round_ends = [int(t + delta_ms) for t in plan.round_end_ms]
    return PlannedTrajectory(
        ids=list(plan.ids),
        names=list(plan.names),
        points=shifted_points,
        time_scale=plan.time_scale,
        limit_clamped=plan.limit_clamped,
        total_joint_count=plan.total_joint_count,
        duration_ms=int(shifted_points[-1].time_from_start_ns // 1_000_000),
        raw_linear=plan.raw_linear,
        align_ms=target_ms,
        rounds_per_chunk=plan.rounds_per_chunk,
        round_end_ms=shifted_round_ends,
        chunk_wrap_ms=plan.chunk_wrap_ms,
        collision_clamped=plan.collision_clamped,
    )


def _min_jerk_bridge_frames(p_end: np.ndarray, p_start: np.ndarray, n_seam: int) -> np.ndarray:
    if n_seam <= 0:
        return np.empty((0, p_end.shape[0]), dtype=np.float64)
    u = np.arange(1, n_seam + 1, dtype=np.float64)[:, None] / float(n_seam + 1)
    s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
    return p_end[None, :] + s * (p_start - p_end)[None, :]


def _select_loop_seam_frames(
    single_pos: np.ndarray,
    frame_time: float,
    vel_limits: list[float],
    effective_speed: float,
    accel_limit_factor: float,
    *,
    max_seam_budget: int = 600,
) -> tuple[np.ndarray, bool]:
    """Select internal loop seam frames `(seam_pos, drop_dup_start)` bounded by effective speed & point budget."""
    n_pts = single_pos.shape[0]
    p_end = single_pos[-1]
    p_start = single_pos[0]
    wrap_delta = np.abs(p_start - p_end)
    max_wrap = float(np.max(wrap_delta))
    vl_arr = np.asarray(vel_limits, dtype=np.float64)[None, :]
    al_arr = vl_arr * float(accel_limit_factor) if accel_limit_factor > 0.0 else None

    # Exact duplicate endpoint on a closed loop -> drop duplicate start frame on round 2+
    if max_wrap < 1e-4 and n_pts >= 3:
        return np.empty((0, single_pos.shape[1]), dtype=np.float64), True

    cap = max(0, min(int(max_seam_budget), 600))
    if cap == 0:
        return np.empty((0, single_pos.shape[1]), dtype=np.float64), False

    eff_spd = max(1e-6, float(effective_speed))
    # Initial candidate seam count using limit-clamped effective speed and strict cap
    if max_wrap <= SEAMLESS_WRAP_POS_RAD:
        n_seam = 0
    else:
        t_seam_ms = compute_min_jerk_transition_ms(
            wrap_delta,
            vel_limits,
            accel_limit_factor,
            utilization=LOOP_SEAM_LIMIT_UTIL,
            min_ms=250,
        )
        n_seam = min(cap, max(1, int(math.ceil((t_seam_ms / 1000.0) * eff_spd / frame_time)) - 1))

    # Verify the local C2 spline across [tail_context, seam, head_context] meets vel/acc limits at `eff_spd`
    ctx = min(4, n_pts)
    tail_ctx = single_pos[-ctx:]
    head_ctx = single_pos[:ctx]
    max_seam_frames = min(cap, max(60, int(math.ceil(ALIGN_MS / 1000.0 * max(eff_spd, 1.0) / frame_time)) * 2))

    for _ in range(24):
        seam = _min_jerk_bridge_frames(p_end, p_start, n_seam)
        window = np.vstack([tail_ctx, seam, head_ctx])
        m = window.shape[0]
        if m < 3:
            break
        t_win = np.arange(m, dtype=np.float64) * (frame_time / eff_spd)
        cs = CubicSpline(t_win, window, axis=0, bc_type='clamped')
        v_win = cs(t_win, 1)
        a_win = cs(t_win, 2)
        lo_i = max(0, ctx - 2)
        hi_i = min(m - 1, ctx + n_seam + 1)
        dt_w = np.diff(t_win[lo_i:hi_i + 1])[:, None]
        pv, pa = _quintic_peak_vel_and_acc(
            window[lo_i:hi_i], v_win[lo_i:hi_i], a_win[lo_i:hi_i],
            window[lo_i + 1:hi_i + 1], v_win[lo_i + 1:hi_i + 1], a_win[lo_i + 1:hi_i + 1],
            dt_w,
        )
        v_ratio = float(np.max(pv / vl_arr)) if pv.size else 0.0
        a_ratio = float(np.max(np.sqrt(pa / al_arr))) if (al_arr is not None and pa.size) else 0.0
        worst_ratio = max(v_ratio, a_ratio)
        if worst_ratio <= 0.95 or n_seam >= max_seam_frames:
            return seam, False
        step_inc = max(1, int(math.ceil((n_seam + 1) * (worst_ratio / 0.90 - 1.0))))
        n_seam = min(max_seam_frames, n_seam + step_inc)

    return _min_jerk_bridge_frames(p_end, p_start, n_seam), False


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
    l2_margin_m: float = 0.025,
    l1_margin_m: float = 0.020,
    loop: bool = False,
    max_chunk_s: float = LOOP_CHUNK_MAX_S,
    max_chunk_points: int = LOOP_CHUNK_MAX_POINTS,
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

    raw_single = np.asarray([[float(row[c]) for c in indices] for row in positions], dtype=np.float64)
    ft = float(frame_time)
    raw_single, ft = _resample_high_rate_bvh(raw_single, ft)
    single_pts = raw_single.shape[0]
    n_j = len(names)
    align_ns = int(align_ms) * 1_000_000

    # Determine adaptive seamless loop chunking when loop=True
    rounds_per_chunk = 1
    seam_raw = np.empty((0, n_j), dtype=np.float64)
    drop_dup_start = False
    if loop and single_pts >= 2:
        # 1) Estimate single-round effective time scale FIRST (clamped by real vel/acc limits)
        #    so seam allocation & chunk sizing NEVER blow up on extreme requested `speed`.
        single_smooth = _ease_bvh_boundaries(
            _smooth_bvh_positions(raw_single, ft, float(smooth_cutoff_hz)),
            ft,
            vel_limits,
            float(accel_limit_factor),
        )
        t_one = np.arange(single_pts, dtype=np.float64) * ft
        v_one = np.zeros((single_pts, n_j), dtype=np.float64)
        a_one = np.zeros((single_pts, n_j), dtype=np.float64)
        if single_pts >= 3:
            cs_one = CubicSpline(t_one, single_smooth, axis=0, bc_type='clamped')
            v_one = cs_one(t_one, 1)
            a_one = cs_one(t_one, 2)
            v_one[0, :] = 0.0
            v_one[-1, :] = 0.0
            a_one[0, :] = 0.0
            a_one[-1, :] = 0.0
        pv_one, pa_one = _quintic_peak_vel_and_acc(
            single_smooth[:-1], v_one[:-1], a_one[:-1],
            single_smooth[1:], v_one[1:], a_one[1:],
            np.diff(t_one)[:, None],
        )
        vl_one = np.asarray(vel_limits, dtype=np.float64)[None, :]
        est_min_scale = float(np.max(pv_one / vl_one)) if pv_one.size else 0.0
        if accel_limit_factor > 0.0 and pa_one.size:
            est_min_scale = max(est_min_scale, float(np.max(np.sqrt(pa_one / (vl_one * float(accel_limit_factor))))))
        est_sp, _ = _compute_scale_permille(speed, est_min_scale)
        est_time_scale = est_sp / 1000.0
        eff_speed = 1.0 / max(est_time_scale, 1e-6)

        # 2) Only allocate seam frames if at least 2 rounds can fit within `max_chunk_points`.
        seam_budget = int(max_chunk_points) - 2 * single_pts
        if seam_budget >= 0 or (float(np.max(np.abs(raw_single[0] - raw_single[-1]))) < 1e-4 and (2 * single_pts - 1) <= int(max_chunk_points)):
            seam_raw, drop_dup_start = _select_loop_seam_frames(
                raw_single,
                ft,
                vel_limits,
                eff_speed,
                accel_limit_factor,
                max_seam_budget=max(0, seam_budget),
            )
            n_seam = seam_raw.shape[0]
            stride_pts = (single_pts - 1) if drop_dup_start else (single_pts + n_seam)
            first_round_s = (single_pts - 1) * ft * est_time_scale
            extra_round_s = stride_pts * ft * est_time_scale
            avail_extra_s = float(max_chunk_s) - (int(align_ms) / 1000.0) - first_round_s
            max_by_time = (
                1 + max(0, int(avail_extra_s // max(extra_round_s, 1e-6)))
                if (avail_extra_s > 0.0 and extra_round_s > 0.0)
                else 1
            )
            max_by_pts = (
                1 + max(0, (int(max_chunk_points) - single_pts) // max(stride_pts, 1))
                if single_pts <= int(max_chunk_points)
                else 1
            )
            rounds_per_chunk = max(1, min(max_by_time, max_by_pts))

    def _tile_chunk(one_round: np.ndarray, one_seam: np.ndarray, n_rounds: int) -> tuple[np.ndarray, list[int]]:
        if n_rounds <= 1:
            return one_round, [one_round.shape[0] - 1]
        parts: list[np.ndarray] = [one_round]
        end_indices: list[int] = [one_round.shape[0] - 1]
        cur_len = one_round.shape[0]
        for _ in range(1, n_rounds):
            if drop_dup_start:
                parts.append(one_round[1:])
                cur_len += one_round.shape[0] - 1
            else:
                if one_seam.shape[0] > 0:
                    parts.append(one_seam)
                    cur_len += one_seam.shape[0]
                parts.append(one_round)
                cur_len += one_round.shape[0]
            end_indices.append(cur_len - 1)
        return np.vstack(parts), end_indices

    def _clamp_box_limits(pos_arr: np.ndarray) -> np.ndarray:
        if not joint_limits_map:
            return pos_arr
        lo_arr = np.full(n_j, -math.inf, dtype=np.float64)
        hi_arr = np.full(n_j, math.inf, dtype=np.float64)
        any_finite = False
        for j_idx, j_name in enumerate(names):
            bounds = joint_limits_map.get(j_name)
            if bounds is None or len(bounds) < 2:
                continue
            lo_v, hi_v = float(bounds[0]), float(bounds[1])
            if not (math.isfinite(lo_v) and math.isfinite(hi_v) and hi_v > lo_v):
                continue
            lo_arr[j_idx] = lo_v
            hi_arr[j_idx] = hi_v
            any_finite = True
        if not any_finite:
            return pos_arr
        return np.clip(pos_arr, lo_arr[None, :], hi_arr[None, :])

    def _clamp_interior_limits(pos_arr: np.ndarray, zero_va_mask: np.ndarray | None = None) -> np.ndarray:
        if not joint_limits_map:
            return pos_arr
        lo_arr = np.full(n_j, -math.inf, dtype=np.float64)
        hi_arr = np.full(n_j, math.inf, dtype=np.float64)
        any_finite = False
        for j_idx, j_name in enumerate(names):
            bounds = joint_limits_map.get(j_name)
            if bounds is None or len(bounds) < 2:
                continue
            lo_v, hi_v = float(bounds[0]), float(bounds[1])
            if not (math.isfinite(lo_v) and math.isfinite(hi_v) and hi_v > lo_v):
                continue
            # Keep 1e-4 rad (0.0057 deg) interior inset so JTC quintic spline ringing never crosses [lo, hi]
            inset = min(1e-4, 0.05 * (hi_v - lo_v))
            lo_arr[j_idx] = lo_v + inset
            hi_arr[j_idx] = hi_v - inset
            any_finite = True
        if not any_finite:
            return pos_arr
        clamped = np.clip(pos_arr, lo_arr[None, :], hi_arr[None, :])
        if zero_va_mask is not None and np.any(zero_va_mask):
            box_clamped = _clamp_box_limits(pos_arr)
            clamped[zero_va_mask] = box_clamped[zero_va_mask]
        return clamped

    def _fit_and_scale(
        pos_arr: np.ndarray,
        raw_rel_ns_arr: list[int],
        t_sec_arr: np.ndarray,
        zero_va_mask: np.ndarray | None = None,
    ):
        pos_arr = _clamp_interior_limits(pos_arr, zero_va_mask=zero_va_mask)
        cnt = pos_arr.shape[0]
        vel_arr = np.zeros((cnt, n_j), dtype=np.float64)
        acc_arr = np.zeros((cnt, n_j), dtype=np.float64)
        if cnt >= 3:
            cs = CubicSpline(t_sec_arr, pos_arr, axis=0, bc_type='clamped')
            vel_arr = cs(t_sec_arr, 1)
            acc_arr = cs(t_sec_arr, 2)
            vel_arr[0, :] = 0.0
            vel_arr[-1, :] = 0.0
            acc_arr[0, :] = 0.0
            acc_arr[-1, :] = 0.0
            if zero_va_mask is not None and np.any(zero_va_mask):
                vel_arr[zero_va_mask, :] = 0.0
                acc_arr[zero_va_mask, :] = 0.0
        min_scale = 0.0
        seg_req = None
        vl_arr = np.asarray(vel_limits, dtype=np.float64)[None, :]
        al_arr = vl_arr * float(accel_limit_factor) if accel_limit_factor > 0.0 else None
        if cnt >= 2:
            dt = np.diff(t_sec_arr)[:, None]
            peak_v, peak_a = _quintic_peak_vel_and_acc(
                pos_arr[:-1], vel_arr[:-1], acc_arr[:-1],
                pos_arr[1:], vel_arr[1:], acc_arr[1:],
                dt,
            )
            if not (np.isfinite(peak_v).all() and np.isfinite(peak_a).all()):
                raise PlannerError('BVH 插值速度或加速度必须为有限值')
            seg_v = np.max(peak_v / vl_arr, axis=1)
            seg_a = np.max(np.sqrt(peak_a / al_arr), axis=1) if al_arr is not None else np.zeros_like(seg_v)
            seg_req = np.maximum(seg_v, seg_a)
            min_scale = float(np.max(seg_req))
        sp, clamped = _compute_scale_permille(speed, min_scale)
        ts = sp / 1000.0

        # Local smooth C2 time-reparameterization: when a few local spikes force limit clamping,
        # dilate time smoothly around the spike neighborhoods instead of slowing the entire clip.
        requested_scale = 1.0 / float(speed)
        if (
            clamped
            and cnt >= 16
            and seg_req is not None
            and t_sec_arr[-1] > 1e-6
            and float(np.max(seg_req)) > max(requested_scale, float(np.median(seg_req))) * 1.25
        ):
            dt_raw = np.diff(t_sec_arr)
            dt_nom = max(float(np.median(dt_raw)), 1e-4)
            s_seg = np.maximum(requested_scale, seg_req)
            sigma_seg = max(2.0, 0.15 / dt_nom)
            win = max(3, int(round(0.06 / dt_nom)) * 2 + 1)
            t_w = None
            v_w = None
            a_w = None
            resid_max = math.inf
            for _ in range(4):
                s_env = maximum_filter1d(s_seg, size=win, mode='nearest')
                s_smooth = np.maximum(
                    gaussian_filter1d(s_env, sigma=sigma_seg, mode='nearest'),
                    requested_scale,
                )
                t_cand = np.concatenate(([0.0], np.cumsum(dt_raw * s_smooth)))
                cs_w = CubicSpline(t_cand, pos_arr, axis=0, bc_type='clamped')
                v_cand = cs_w(t_cand, 1)
                a_cand = cs_w(t_cand, 2)
                v_cand[0, :] = 0.0
                v_cand[-1, :] = 0.0
                a_cand[0, :] = 0.0
                a_cand[-1, :] = 0.0
                if zero_va_mask is not None and np.any(zero_va_mask):
                    v_cand[zero_va_mask, :] = 0.0
                    a_cand[zero_va_mask, :] = 0.0
                pv_w, pa_w = _quintic_peak_vel_and_acc(
                    pos_arr[:-1], v_cand[:-1], a_cand[:-1],
                    pos_arr[1:], v_cand[1:], a_cand[1:],
                    np.diff(t_cand)[:, None],
                )
                if not (np.isfinite(pv_w).all() and np.isfinite(pa_w).all()):
                    t_w = None
                    break
                r_v = np.max(pv_w / vl_arr, axis=1)
                r_a = np.max(np.sqrt(pa_w / al_arr), axis=1) if al_arr is not None else np.zeros_like(r_v)
                resid = np.maximum(r_v, r_a)
                resid_max = float(np.max(resid))
                t_w, v_w, a_w = t_cand, v_cand, a_cand
                if resid_max <= 1.005:
                    break
                s_seg = s_smooth * np.maximum(1.0, resid * 1.02)

            if t_w is not None and v_w is not None and a_w is not None:
                final_mul = max(1.0, resid_max)
                t_final = t_w * final_mul
                if t_final[-1] < t_sec_arr[-1] * ts * 0.90:
                    ns_w = [align_ns + int(round(float(x) * 1_000_000_000.0)) for x in t_final]
                    if (
                        ns_w[-1] <= UINT32_MAX * 1_000_000
                        and all(ns_w[i] > ns_w[i - 1] for i in range(1, cnt))
                    ):
                        eff_ts = round(float(t_final[-1] / t_sec_arr[-1]), 3)
                        inv_m = 1.0 / final_mul
                        return v_w * inv_m, a_w * (inv_m * inv_m), ns_w, eff_ts, True

        inv_s = 1.0 / ts
        inv_s2 = inv_s * inv_s
        ns = [align_ns + (rel_ns * sp + 500) // 1000 for rel_ns in raw_rel_ns_arr]
        if (
            any(x > UINT32_MAX * 1_000_000 for x in ns)
            or any(ns[i] <= ns[i - 1] for i in range(1, cnt))
        ):
            raise PlannerError('BVH 降速后总时长超过 uint32 毫秒范围')
        return vel_arr * inv_s, acc_arr * inv_s2, ns, ts, clamped

    # Build final chunk, shrinking rounds_per_chunk down to 1 if post-scale duration/points
    # exceed `max_chunk_s` / `max_chunk_points` for either initial or continuation chunks.
    max_chunk_ms = int(math.floor(float(max_chunk_s) * 1000.0))
    while True:
        raw_chunk, round_end_indices = _tile_chunk(raw_single, seam_raw, rounds_per_chunk)
        n_pts = raw_chunk.shape[0]
        raw_rel_ns = [_js_round(idx * ft * 1_000_000_000.0) for idx in range(n_pts)]
        if (
            align_ns + raw_rel_ns[-1] > UINT32_MAX * 1_000_000
            or any(raw_rel_ns[i] <= raw_rel_ns[i - 1] for i in range(1, n_pts))
        ):
            raise PlannerError('BVH 采样时间须严格递增且不超过 uint32 毫秒范围')

        pt_pos = _smooth_bvh_positions(raw_chunk, ft, float(smooth_cutoff_hz))
        if rounds_per_chunk <= 1:
            pt_pos = _ease_bvh_boundaries(pt_pos, ft, vel_limits, float(accel_limit_factor))
        t_sec = np.asarray(raw_rel_ns, dtype=np.float64) * 1e-9

        collision_clamped = False
        if collision_pusher is not None:
            lim_map = dict(joint_limits_map or {})
            verified = False
            worst_d = math.inf
            best_worst_d = -math.inf
            best_pushed: np.ndarray | None = None
            adaptive_bvh = base_pose is not None
            for attempt_margin in (float(l2_margin_m), float(l2_margin_m) + 0.005):
                if rounds_per_chunk > 1:
                    one_round = pt_pos[:single_pts]
                    one_seam = (
                        pt_pos[single_pts:single_pts + seam_raw.shape[0]]
                        if (not drop_dup_start and seam_raw.shape[0] > 0)
                        else np.empty((0, n_j), dtype=np.float64)
                    )
                    unit = np.vstack([one_round, one_seam]) if one_seam.shape[0] > 0 else one_round
                    pushed_unit, pushed_ok, _ = collision_pusher.push_bvh_sequence(
                        unit,
                        names,
                        lim_map,
                        base_pose=base_pose,
                        workspace=workspace,
                        frame_time=ft,
                        l2_margin_m=attempt_margin,
                        l1_margin_m=float(l1_margin_m),
                        smooth_cutoff_hz=float(smooth_cutoff_hz),
                        adaptive_subset=adaptive_bvh,
                    )
                    pushed_round = pushed_unit[:single_pts]
                    pushed_seam = pushed_unit[single_pts:] if one_seam.shape[0] > 0 else one_seam
                    pushed_pos, _ = _tile_chunk(pushed_round, pushed_seam, rounds_per_chunk)
                    pushed_pos = _ease_bvh_boundaries(pushed_pos, ft, vel_limits, float(accel_limit_factor))
                else:
                    pushed_pos, pushed_ok, _ = collision_pusher.push_bvh_sequence(
                        pt_pos,
                        names,
                        lim_map,
                        base_pose=base_pose,
                        workspace=workspace,
                        frame_time=ft,
                        l2_margin_m=attempt_margin,
                        l1_margin_m=float(l1_margin_m),
                        smooth_cutoff_hz=float(smooth_cutoff_hz),
                        adaptive_subset=adaptive_bvh,
                    )
                pushed_pos = _clamp_interior_limits(pushed_pos)
                s_vel, s_acc, nanoseconds, time_scale, limit_clamped = _fit_and_scale(pushed_pos, raw_rel_ns, t_sec)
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
                    ignore_static=True,
                )
                if worst_d > best_worst_d:
                    best_worst_d = worst_d
                    best_pushed = pushed_pos
                if pushed_ok and ok_dense:
                    pt_pos = pushed_pos
                    verified = True
                    break
            if not verified:
                cand = _clamp_interior_limits(best_pushed if best_pushed is not None else pt_pos)
                has_full_base = bool(base_pose) and all(
                    n in base_pose and math.isfinite(float(base_pose[n])) for n in names
                )
                start_vec = np.array(
                    [
                        float(base_pose[n])
                        if (base_pose and n in base_pose and math.isfinite(float(base_pose[n])))
                        else float(cand[0, j])
                        for j, n in enumerate(names)
                    ],
                    dtype=np.float64,
                )
                cand, held_mask, floor, _ = collision_pusher.ratchet_hold_sequence(
                    cand,
                    names,
                    start=start_vec,
                    base_pose=base_pose,
                    adaptive_subset=adaptive_bvh,
                    min_margin_m=float(l1_margin_m),
                    allow_buffer_floor=has_full_base,
                    check_joints=names,
                )
                # Allow tiny compliance nudge (<= 1mm, staying > 1mm clear) when a live joint
                # sits fractions of a milliradian outside [lo, hi] (encoder noise / gravity droop).
                start_box = _clamp_box_limits(start_vec[None, :])[0]
                if np.any(start_box != start_vec) and floor < float(l1_margin_m):
                    box_pose = dict(base_pose or {})
                    for j, n in enumerate(names):
                        box_pose[n] = float(start_box[j])
                    d_box = collision_pusher.min_distance(box_pose, adaptive_subset=adaptive_bvh)
                    if math.isfinite(d_box) and d_box > 0.001 and (floor - d_box) <= 0.001:
                        floor = min(floor, float(d_box))
                verify_margin = (
                    float(l1_margin_m)
                    if floor >= float(l1_margin_m)
                    else float(floor) + 3e-4 - 1e-9
                )
                clamped_ok = False
                for _ in range(8):
                    zero_va_mask = held_mask.copy()
                    if n_pts > 1:
                        zero_va_mask[:-1] |= held_mask[1:]
                        zero_va_mask[1:] |= held_mask[:-1]
                    cand_clamped = _clamp_interior_limits(cand, zero_va_mask=zero_va_mask)
                    s_vel, s_acc, nanoseconds, time_scale, limit_clamped = _fit_and_scale(
                        cand_clamped, raw_rel_ns, t_sec, zero_va_mask=zero_va_mask,
                    )
                    scaled_t = np.asarray(nanoseconds, dtype=np.float64) * 1e-9
                    ok_c, _, bad_seg = collision_pusher.verify_quintic_clearance(
                        cand_clamped,
                        s_vel,
                        s_acc,
                        scaled_t,
                        names,
                        base_pose=base_pose,
                        adaptive_subset=adaptive_bvh,
                        min_margin_m=verify_margin,
                        sample_hz=200.0,
                        ignore_static=True,
                    )
                    if ok_c:
                        pt_pos = cand_clamped
                        clamped_ok = True
                        break
                    if bad_seg <= 0:
                        cand[0] = start_vec
                        held_mask[0] = True
                    else:
                        idx_hi = min(n_pts - 1, int(bad_seg))
                        idx_lo = max(0, idx_hi - 1)
                        hold_row = start_vec if idx_lo == 0 else cand[idx_lo - 1].copy()
                        cand[idx_lo] = hold_row
                        cand[idx_hi] = hold_row
                        held_mask[idx_lo] = True
                        held_mask[idx_hi] = True
                    cand, r_held, floor_next, _ = collision_pusher.ratchet_hold_sequence(
                        cand,
                        names,
                        start=start_vec,
                        base_pose=base_pose,
                        adaptive_subset=adaptive_bvh,
                        min_margin_m=float(l1_margin_m),
                        allow_buffer_floor=has_full_base,
                        check_joints=names,
                    )
                    held_mask = held_mask | r_held
                    floor = min(floor, floor_next)
                    verify_margin = (
                        float(l1_margin_m)
                        if floor >= float(l1_margin_m)
                        else float(floor) + 3e-4 - 1e-9
                    )
                if not clamped_ok:
                    all_zero = np.ones(n_pts, dtype=bool)
                    cand_hold = _clamp_box_limits(np.broadcast_to(start_vec, (n_pts, n_j)).copy())
                    s_vel, s_acc, nanoseconds, time_scale, limit_clamped = _fit_and_scale(
                        cand_hold, raw_rel_ns, t_sec, zero_va_mask=all_zero,
                    )
                    scaled_t = np.asarray(nanoseconds, dtype=np.float64) * 1e-9
                    ok_hold, hold_d, _ = collision_pusher.verify_quintic_clearance(
                        cand_hold,
                        s_vel,
                        s_acc,
                        scaled_t,
                        names,
                        base_pose=base_pose,
                        adaptive_subset=adaptive_bvh,
                        min_margin_m=verify_margin,
                        sample_hz=200.0,
                        ignore_static=True,
                    )
                    if not ok_hold:
                        raise PlannerError(
                            f'BVH 轨迹起始姿态或限位约束下无法安全钳制（最小间隙 {hold_d * 1000.0:.1f} mm），已拒绝播放',
                            code='self_collision',
                        )
                    pt_pos = cand_hold
                collision_clamped = True
        else:
            if rounds_per_chunk > 1:
                pt_pos = _ease_bvh_boundaries(pt_pos, ft, vel_limits, float(accel_limit_factor))
            pt_pos = _clamp_interior_limits(pt_pos)
            s_vel, s_acc, nanoseconds, time_scale, limit_clamped = _fit_and_scale(pt_pos, raw_rel_ns, t_sec)

        duration_ms = int(nanoseconds[-1] // 1_000_000)
        chunk_wrap_ms = (
            compute_min_jerk_transition_ms(
                np.abs(pt_pos[0] - pt_pos[-1]),
                vel_limits,
                accel_limit_factor,
                utilization=LOOP_SEAM_LIMIT_UTIL,
                min_ms=LOOP_WRAP_MIN_MS,
            )
            if loop
            else int(align_ms)
        )
        cont_duration_ms = duration_ms + (chunk_wrap_ms - int(align_ms))
        if rounds_per_chunk > 1 and (
            n_pts > int(max_chunk_points)
            or duration_ms > max_chunk_ms
            or cont_duration_ms > max_chunk_ms
        ):
            rounds_per_chunk -= 1
            continue
        break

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
    round_end_ms = [int(nanoseconds[idx] // 1_000_000) for idx in round_end_indices]
    return PlannedTrajectory(
        ids=ids,
        names=names,
        points=points,
        time_scale=time_scale,
        limit_clamped=limit_clamped,
        total_joint_count=len(all_controlled),
        duration_ms=duration_ms,
        raw_linear=False,
        align_ms=int(align_ms),
        rounds_per_chunk=int(rounds_per_chunk),
        round_end_ms=round_end_ms,
        chunk_wrap_ms=int(chunk_wrap_ms),
        collision_clamped=collision_clamped,
    )
