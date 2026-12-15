"""Layer 2 whole-body elastic self-collision soft position push-out (Pinocchio + coal).

Complements the 200 Hz C++ RT repulsive torque field (L1, 20 mm margin) by gently pushing
commanded BVH playback trajectories and continuous follow targets outside a wider L2
inflation margin (default 25 mm), preventing MIT position springs from fighting L1 torque.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Iterable

import numpy as np
import pinocchio as pin
from scipy.ndimage import gaussian_filter1d

DEFAULT_L1_MARGIN_M = 0.020  # 20 mm (2 cm) L1 RT elastic layer
DEFAULT_L2_MARGIN_M = 0.025  # 25 mm (2.5 cm) L2 planning/follow cushion (> L1 to avoid chatter)
DEFAULT_HYSTERESIS_M = 0.002
RECOVERY_WORSEN_TOL_M = 0.0015  # 1.5 mm non-worsening slack when escaping from <1cm buffer
RECOVERY_CONTACT_FLOOR_M = 0.001  # Never allow physical contact when starting >1mm clear
REQUIRED_COLLISION_MODELS = frozenset({'robot2'})


def _escape_recovery_floor(d_start: float) -> float:
    """Strict non-worsening clearance floor when live pose already sits inside the 1cm buffer."""
    if d_start > RECOVERY_CONTACT_FLOOR_M:
        return max(RECOVERY_CONTACT_FLOOR_M, d_start - RECOVERY_WORSEN_TOL_M)
    return d_start - RECOVERY_WORSEN_TOL_M


def resolve_collision_assets(urdf_file: str | Path) -> tuple[str, str]:
    """Auto-resolve sibling primitive collision URDF (<model>.rl.urdf) and SRDF (<model>.srdf).

    Fails closed if only one of the pair exists, OR if a required model (e.g. robot2)
    is missing its collision URDF/SRDF assets.
    """
    if not urdf_file:
        return '', ''
    path = Path(urdf_file).resolve()
    stem = path.name
    for suffix in ('.standalone.urdf', '.standing.urdf', '.hil.urdf', '.rl.urdf', '.urdf'):
        if stem.endswith(suffix):
            stem = stem[:-len(suffix)]
            break
    col_urdf = path.with_name(f'{stem}.rl.urdf')
    srdf = path.with_name(f'{stem}.srdf')
    has_col = col_urdf.is_file()
    has_srdf = srdf.is_file()
    if has_col and has_srdf:
        return str(col_urdf), str(srdf)
    if has_col != has_srdf or stem in REQUIRED_COLLISION_MODELS:
        raise ValueError(
            f'模型 {stem} 碰撞资产缺失或不完整：{col_urdf.name}({"存在" if has_col else "缺失"}) / '
            f'{srdf.name}({"存在" if has_srdf else "缺失"})'
        )
    return '', ''


class _CollisionView:
    """Cached GeometryModel/GeometryData & lever-arm bounds for an active joint subset."""

    __slots__ = ('geom_model', 'geom_data', 'active_pair_joints', 'joint_lever_radius')

    def __init__(
        self,
        geom_model: pin.GeometryModel,
        geom_data: pin.GeometryData,
        active_pair_joints: set[str],
        joint_lever_radius: dict[str, float],
    ) -> None:
        self.geom_model = geom_model
        self.geom_data = geom_data
        self.active_pair_joints = active_pair_joints
        self.joint_lever_radius = joint_lever_radius


class SelfCollisionPusher:
    """Pinocchio + coal self-collision distance checker & projected-gradient soft pusher."""

    def __init__(
        self,
        kinematic_urdf_path: str | Path,
        collision_urdf_path: str | Path,
        srdf_path: str | Path = '',
        *,
        neutral_assert_margin_m: float = DEFAULT_L1_MARGIN_M,
        active_joints: Iterable[str] | None = None,
    ) -> None:
        kin_path = Path(kinematic_urdf_path)
        col_path = Path(collision_urdf_path)
        if not kin_path.is_file():
            raise ValueError(f'运动学 URDF 不存在: {kin_path}')
        if not col_path.is_file():
            raise ValueError(f'碰撞 URDF 不存在: {col_path}')
        srdf_str = str(srdf_path) if srdf_path else ''
        if srdf_str and not Path(srdf_str).is_file():
            raise ValueError(f'碰撞排除 SRDF 不存在: {srdf_str}')

        self.model = pin.buildModelFromUrdf(str(kin_path))
        col_model = pin.buildModelFromUrdf(str(col_path))
        src_geom = pin.buildGeomFromUrdf(col_model, str(col_path), pin.GeometryType.COLLISION)
        if not src_geom.geometryObjects:
            raise ValueError(f'碰撞 URDF 不含碰撞几何体: {col_path}')

        self.geom_model = pin.GeometryModel()
        for src_obj in src_geom.geometryObjects:
            src_frame = col_model.frames[src_obj.parentFrame]
            link_name = src_frame.name
            if not self.model.existFrame(link_name, pin.FrameType.BODY):
                raise ValueError(f'碰撞体连杆在运动学 URDF 中缺失: {link_name}')
            target_fid = self.model.getFrameId(link_name, pin.FrameType.BODY)
            target_frame = self.model.frames[target_fid]
            m_link_geom = src_frame.placement.inverse() * src_obj.placement
            transferred = src_obj.copy()
            transferred.parentFrame = target_fid
            transferred.parentJoint = target_frame.parentJoint
            transferred.placement = target_frame.placement * m_link_geom
            self.geom_model.addGeometryObject(transferred)

        self.geom_model.addAllCollisionPairs()
        if srdf_str:
            pin.removeCollisionPairs(self.model, self.geom_model, srdf_str)

        to_remove = []
        for cp in self.geom_model.collisionPairs:
            j1 = self.geom_model.geometryObjects[cp.first].parentJoint
            j2 = self.geom_model.geometryObjects[cp.second].parentJoint
            if j1 == j2 or self.model.parents[j1] == j2 or self.model.parents[j2] == j1:
                to_remove.append(pin.CollisionPair(int(cp.first), int(cp.second)))
        for cp in to_remove:
            self.geom_model.removeCollisionPair(cp)

        self.data = self.model.createData()
        self.geom_data = pin.GeometryData(self.geom_model)

        self.joint_to_q: dict[str, int] = {}
        self.joint_to_v: dict[str, int] = {}
        self._jid_to_name: dict[int, str] = {}
        for jid in range(1, self.model.njoints):
            j = self.model.joints[jid]
            if j.nq == 1 and j.nv == 1:
                name = self.model.names[jid]
                self.joint_to_q[name] = j.idx_q
                self.joint_to_v[name] = j.idx_v
                self._jid_to_name[jid] = name

        # Precompute per-geometry ancestor scalar joint chain and exact worst-case lever-arm
        # contribution R_j for Lipschitz-certified clearance bounds:
        # |d(q2) - d(q1)| <= sum_j R_j * |q2_j - q1_j| (1.0 for prismatic; for revolute, max chain
        # length + downstream prismatic strokes + geom radius, or inf if any downstream prismatic is unbounded).
        has_child_joint = [False] * int(self.model.njoints)
        for jid in range(1, int(self.model.njoints)):
            p_jid = int(self.model.parents[jid])
            if p_jid > 0:
                has_child_joint[p_jid] = True

        self._geom_chains: list[frozenset[str]] = []
        self._geom_required_chains: list[frozenset[str]] = []
        self._geom_lever_contrib: list[dict[str, float]] = []
        for go in self.geom_model.geometryObjects:
            go.geometry.computeLocalAABB()
            lo_a = np.asarray(go.geometry.aabb_local.min_, dtype=np.float64)
            hi_a = np.asarray(go.geometry.aabb_local.max_, dtype=np.float64)
            r_geom = float(np.linalg.norm(np.maximum(np.abs(lo_a), np.abs(hi_a))))
            dist_from_joint = float(np.linalg.norm(go.placement.translation)) + r_geom
            chain_names: set[str] = set()
            contrib: dict[str, float] = {}
            cur = int(go.parentJoint)
            while cur > 0:
                jname = self._jid_to_name.get(cur)
                jobj = self.model.joints[cur]
                is_prismatic = 'P' in jobj.shortname()
                if jname:
                    chain_names.add(jname)
                    if is_prismatic:
                        contrib[jname] = max(contrib.get(jname, 0.0), 1.0)
                    else:
                        contrib[jname] = max(contrib.get(jname, 0.0), dist_from_joint)
                # Propagate downstream prismatic max travel into ancestor revolute lever-arm bounds.
                if is_prismatic:
                    lo_p = float(self.model.lowerPositionLimit[jobj.idx_q])
                    hi_p = float(self.model.upperPositionLimit[jobj.idx_q])
                    if math.isfinite(lo_p) and math.isfinite(hi_p):
                        dist_from_joint += max(abs(lo_p), abs(hi_p))
                    else:
                        dist_from_joint = math.inf
                dist_from_joint += float(np.linalg.norm(self.model.jointPlacements[cur].translation))
                cur = int(self.model.parents[cur])
            chain_fs = frozenset(chain_names)
            self._geom_chains.append(chain_fs)
            # If a geometry hangs off a terminal leaf joint (no child joints, has an online parent
            # limb — e.g. foot sole on offline left_ankle_roll while left_ankle_pitch is online),
            # keep it active at nominal 0.0 when ONLY that leaf joint is offline so the physically
            # mounted distal body still triggers self-collision protection. Multi-joint offline
            # branches (e.g. disconnected neck or wrist) remain excluded ("不在就不参与").
            parent_jid = int(go.parentJoint)
            parent_name = self._jid_to_name.get(parent_jid)
            if (
                parent_jid > 0
                and parent_name
                and not has_child_joint[parent_jid]
                and int(self.model.parents[parent_jid]) > 0
            ):
                req_fs = chain_fs - {parent_name}
            else:
                req_fs = chain_fs
            self._geom_required_chains.append(req_fs)
            self._geom_lever_contrib.append(contrib)

        # Optional static session pruning (mirrors C++ L1 SelfCollisionField joint_active_fk_mask):
        # any geometry whose required ancestor chain is not in active_joints does not participate.
        static_active_set: frozenset[str] | None = None
        if active_joints is not None:
            static_active_set = frozenset(active_joints)
            inactive_pairs = [
                pin.CollisionPair(int(cp.first), int(cp.second))
                for cp in self.geom_model.collisionPairs
                if not (
                    self._geom_required_chains[cp.first] <= static_active_set
                    and self._geom_required_chains[cp.second] <= static_active_set
                )
            ]
            for cp in inactive_pairs:
                self.geom_model.removeCollisionPair(cp)
            self.geom_data = pin.GeometryData(self.geom_model)

        self.active_pair_joints, self.joint_lever_radius = self._compute_pair_metadata(
            self.geom_model, present_joints=static_active_set
        )
        self._full_view = _CollisionView(
            self.geom_model, self.geom_data, self.active_pair_joints, self.joint_lever_radius
        )
        self._view_cache: dict[frozenset[str], _CollisionView] = {}
        self._moving_view_cache: dict[tuple[int, frozenset[str]], tuple[_CollisionView, list[int]]] = {}

        self._q_neutral = pin.neutral(self.model)
        # Warm-up & neutral-pose clearance assertion
        min_d = self.min_distance_for_q(self._q_neutral)
        if (
            self.geom_model.collisionPairs
            and neutral_assert_margin_m > 0.0
            and (not math.isfinite(min_d) or min_d <= neutral_assert_margin_m)
        ):
            raise ValueError(
                f'模型零位自碰撞间隙不足（{min_d * 1000.0:.1f} mm <= {neutral_assert_margin_m * 1000.0:.1f} mm）'
            )

    def _compute_pair_metadata(
        self,
        geom_model: pin.GeometryModel,
        *,
        present_joints: frozenset[str] | None = None,
    ) -> tuple[set[str], dict[str, float]]:
        active_gids: set[int] = set()
        for cp in geom_model.collisionPairs:
            active_gids.add(int(cp.first))
            active_gids.add(int(cp.second))
        active_joints: set[str] = set()
        lever_radius: dict[str, float] = {}
        for gid in active_gids:
            chain = self._geom_chains[gid] if present_joints is None else (self._geom_chains[gid] & present_joints)
            active_joints.update(chain)
            for jname, r_val in self._geom_lever_contrib[gid].items():
                if present_joints is not None and jname not in present_joints:
                    continue
                if r_val > lever_radius.get(jname, 0.0):
                    lever_radius[jname] = r_val
        return active_joints, lever_radius

    def _present_joints(self, pose: dict[str, float]) -> frozenset[str]:
        return frozenset(
            name for name, val in pose.items()
            if name in self.joint_to_q and math.isfinite(val)
        )

    def _resolve_view(
        self,
        present_joints: frozenset[str] | None = None,
        *,
        adaptive_subset: bool = False,
    ) -> _CollisionView:
        if not adaptive_subset or present_joints is None or not self.geom_model.collisionPairs:
            return self._full_view
        key = present_joints & self.active_pair_joints
        if len(key) == len(self.active_pair_joints):
            return self._full_view
        cached = self._view_cache.get(key)
        if cached is not None:
            return cached
        sub_gm = pin.GeometryModel()
        for go in self.geom_model.geometryObjects:
            sub_gm.addGeometryObject(go.copy())
        for cp in self.geom_model.collisionPairs:
            if (
                self._geom_required_chains[cp.first] <= key
                and self._geom_required_chains[cp.second] <= key
            ):
                sub_gm.addCollisionPair(cp)
        sub_gd = pin.GeometryData(sub_gm)
        active_joints, lever_radius = self._compute_pair_metadata(sub_gm, present_joints=key)
        view = _CollisionView(sub_gm, sub_gd, active_joints, lever_radius)
        if len(self._view_cache) >= 64:
            self._view_cache.clear()
        self._view_cache[key] = view
        return view

    @property
    def active_pair_count(self) -> int:
        return len(self.geom_model.collisionPairs)

    def active_pair_count_for(self, present_joints: Iterable[str]) -> int:
        """Number of collision pairs whose both links have complete ancestor chains in present_joints."""
        view = self._resolve_view(frozenset(present_joints), adaptive_subset=True)
        return len(view.geom_model.collisionPairs)

    def resolve_active_view_key(
        self,
        pose: dict[str, float],
        *,
        adaptive_subset: bool = True,
    ) -> frozenset[str]:
        """Return the exact active-pair joint set selected for `pose`."""
        if not self.geom_model.collisionPairs:
            return frozenset()
        if not adaptive_subset:
            return frozenset(self.active_pair_joints)
        return self._present_joints(pose) & self.active_pair_joints

    def _dict_to_q(
        self,
        pose: dict[str, float],
        *,
        require_full_state: bool = False,
        view: _CollisionView | None = None,
    ) -> np.ndarray:
        req_joints = view.active_pair_joints if view is not None else self.active_pair_joints
        if require_full_state and req_joints:
            missing = sorted(
                name for name in req_joints
                if name not in pose or not math.isfinite(pose[name])
            )
            if missing:
                preview = ', '.join(missing[:3]) + (f' 等{len(missing)}轴' if len(missing) > 3 else '')
                raise ValueError(f'缺少全身实时关节状态，无法执行自碰撞校验（缺失：{preview}）')
        q = self._q_neutral.copy()
        for name, val in pose.items():
            idx = self.joint_to_q.get(name)
            if idx is not None and math.isfinite(val):
                q[idx] = float(val)
        return q

    def min_distance_for_q(self, q: np.ndarray, *, view: _CollisionView | None = None) -> float:
        v = view if view is not None else self._full_view
        if not v.geom_model.collisionPairs:
            return math.inf
        pin.computeDistances(self.model, self.data, v.geom_model, v.geom_data, q)
        min_d = math.inf
        for r in v.geom_data.distanceResults:
            d = float(r.min_distance)
            if not math.isfinite(d):
                raise ValueError('自碰撞距离计算返回非有限值')
            if d < min_d:
                min_d = d
        return min_d

    def min_distance(
        self,
        pose: dict[str, float],
        *,
        require_full_state: bool = False,
        adaptive_subset: bool = False,
    ) -> float:
        view = self._resolve_view(
            self._present_joints(pose) if adaptive_subset else None,
            adaptive_subset=adaptive_subset,
        )
        return self.min_distance_for_q(
            self._dict_to_q(pose, require_full_state=require_full_state, view=view),
            view=view,
        )

    def min_linear_segment_distance(
        self,
        pose_a: dict[str, float],
        pose_b: dict[str, float],
        *,
        samples: int = 8,
        require_full_state: bool = False,
        adaptive_subset: bool = False,
        check_axis_corners: bool = False,
    ) -> float:
        """Check minimum clearance along pose_a -> pose_b (and optionally independent-axis corners)."""
        present = (self._present_joints(pose_a) & self._present_joints(pose_b)) if adaptive_subset else None
        view = self._resolve_view(present, adaptive_subset=adaptive_subset)
        if not view.geom_model.collisionPairs:
            return math.inf
        qa = self._dict_to_q(pose_a, require_full_state=require_full_state, view=view)
        qb = self._dict_to_q(pose_b, require_full_state=require_full_state, view=view)
        min_d = math.inf
        steps = max(1, int(samples))
        for k in range(1, steps + 1):
            u = k / steps
            d = self.min_distance_for_q(qa + u * (qb - qa), view=view)
            if d < min_d:
                min_d = d
        if check_axis_corners:
            moved_cols = [idx for idx in range(len(qa)) if abs(float(qb[idx] - qa[idx])) > 1e-4]
            if len(moved_cols) >= 2:
                # Independent per-axis PositionProfiles can finish one axis before others;
                # sample both legs of each single-axis-ahead L-path (qa -> q_corner -> qb)
                # so orthogonal profile drift cannot cut across an obstacle between corners.
                edge_us = (0.25, 0.5, 0.75, 1.0) if len(moved_cols) <= 8 else (0.5, 1.0)
                tail_us = (0.25, 0.5, 0.75) if len(moved_cols) <= 8 else (0.5,)
                for col in moved_cols:
                    q_corner = qa.copy()
                    q_corner[col] = qb[col]
                    for u in edge_us:
                        q_leg1 = qa.copy()
                        q_leg1[col] = qa[col] + u * (qb[col] - qa[col])
                        d_c = self.min_distance_for_q(q_leg1, view=view)
                        if d_c < min_d:
                            min_d = d_c
                    for u in tail_us:
                        q_leg2 = q_corner + u * (qb - q_corner)
                        d_c = self.min_distance_for_q(q_leg2, view=view)
                        if d_c < min_d:
                            min_d = d_c
        return min_d

    @staticmethod
    def _position_profile_plan(
        pos: float, vel: float, target: float, vmax: float
    ) -> tuple[tuple[float, float, float], tuple[float, float, float], float]:
        """Exact mirror of C++ PositionProfile(vmax, 2 * vmax) in position_profile.hpp."""
        amax = 2.0 * vmax
        stopping = pos + vel * abs(vel) / (2.0 * amax)
        direction = 1.0 if target >= stopping else -1.0
        distance = direction * (target - pos)
        speed = direction * vel
        peak = min(vmax, math.sqrt(max(0.0, amax * distance + 0.5 * speed * speed)))
        t0 = max(0.0, (peak - speed) / amax)
        t1 = max(0.0, (distance - (2.0 * peak * peak - speed * speed) / (2.0 * amax)) / vmax)
        t2 = peak / amax
        return (t0, t1, t2), (direction * amax, 0.0, -direction * amax), t0 + t1 + t2

    @staticmethod
    def _position_profile_eval_pv(
        pos: float,
        vel: float,
        target: float,
        rem: tuple[float, float, float],
        acc: tuple[float, float, float],
        t: float,
    ) -> tuple[float, float]:
        """Exact mirror of PositionProfile::advance(t) returning (position, velocity)."""
        p, v, s = pos, vel, max(0.0, t)
        for r_i, a_i in zip(rem, acc):
            dt = min(s, r_i)
            p += v * dt + 0.5 * a_i * dt * dt
            v += a_i * dt
            s -= dt
            if r_i - dt > 0.0:
                return p, v
        return target, 0.0

    @classmethod
    def _position_profile_eval(
        cls,
        pos: float,
        vel: float,
        target: float,
        rem: tuple[float, float, float],
        acc: tuple[float, float, float],
        t: float,
    ) -> float:
        return cls._position_profile_eval_pv(pos, vel, target, rem, acc, t)[0]

    def _min_profile_distance_certified_pair(
        self,
        start_pose: dict[str, float],
        start_vel: dict[str, float] | None,
        target_pose: dict[str, float],
        velocity_limits: dict[str, float] | None = None,
        *,
        threshold_m: float = DEFAULT_L1_MARGIN_M,
        require_full_state: bool = False,
        adaptive_subset: bool = False,
        min_half_dt_s: float = 0.0005,
        max_evals: int = 256,
    ) -> tuple[float, float]:
        """Return (certified_lower_bound, min_sampled_distance) over continuous rollout [0, D].

        Uses exact per-joint speed bound v_bound = max(|v0|, peak) and kinematic lever-arm R_j so
        |d(q(t)) - d(q(t_mid))| <= L_local * |t - t_mid| across every sub-interval [t_a, t_b].
        certified_lower_bound >= threshold_m ONLY when the ENTIRE continuous rollout [0, D]
        is mathematically certified >= threshold_m; otherwise certified_lower_bound < threshold_m.
        """
        present = (self._present_joints(start_pose) & self._present_joints(target_pose)) if adaptive_subset else None
        view = self._resolve_view(present, adaptive_subset=adaptive_subset)
        if not view.geom_model.collisionPairs:
            return math.inf, math.inf
        qa = self._dict_to_q(start_pose, require_full_state=require_full_state, view=view)
        qb = self._dict_to_q(target_pose, require_full_state=require_full_state, view=view)
        vel_map = start_vel or {}
        vmax_map = velocity_limits or {}

        plans: list[
            tuple[int, float, float, float, tuple[float, float, float], tuple[float, float, float], float, float]
        ] = []
        total_dur = 0.0
        for name, q_idx in self.joint_to_q.items():
            p0 = float(qa[q_idx])
            p1 = float(qb[q_idx])
            v0 = float(vel_map.get(name, 0.0))
            if not math.isfinite(v0):
                v0 = 0.0
            if abs(p1 - p0) <= 1e-6 and abs(v0) <= 1e-6:
                continue
            vmax = float(vmax_map.get(name, 1.0))
            if not math.isfinite(vmax) or vmax <= 0.0:
                vmax = 1.0
            rem, acc, dur = self._position_profile_plan(p0, v0, p1, vmax)
            v_peak = max(abs(v0), abs(acc[2]) * rem[2])
            r_j = view.joint_lever_radius.get(name, 0.0)
            lip_j = math.inf if (not math.isfinite(r_j) and v_peak > 0.0) else (r_j * v_peak)
            plans.append((q_idx, p0, v0, p1, rem, acc, dur, lip_j))
            if dur > total_dur:
                total_dur = dur

        if not plans or total_dur <= 1e-9:
            d0 = self.min_distance_for_q(qb, view=view)
            return d0, d0

        q_buf = qa.copy()

        def _eval_at(t: float) -> float:
            for q_idx, p0, v0, p1, rem, acc, _dur, _lip in plans:
                q_buf[q_idx] = self._position_profile_eval(p0, v0, p1, rem, acc, t)
            return self.min_distance_for_q(q_buf, view=view)

        d_start = _eval_at(0.0)
        d_end = _eval_at(total_dur)
        min_sampled = min(d_start, d_end)
        best_lb = min_sampled
        if min_sampled < threshold_m:
            return min_sampled, min_sampled

        evals = 2
        stack: list[tuple[float, float]] = [(0.0, total_dur)]
        while stack:
            ta, tb = stack.pop()
            tm = 0.5 * (ta + tb)
            h = 0.5 * (tb - ta)
            d = _eval_at(tm)
            evals += 1
            if d < min_sampled:
                min_sampled = d
            if d < threshold_m:
                return d, min_sampled
            l_local = sum(lip for *_rest, dur_j, lip in plans if dur_j > ta)
            if not math.isfinite(l_local):
                return -math.inf, min_sampled  # Unbounded kinematic lever-arm -> fail closed
            lb = d - l_local * h
            if lb >= threshold_m:
                if lb < best_lb:
                    best_lb = lb
                continue
            if h <= min_half_dt_s or evals >= max_evals:
                return min(best_lb, lb), min_sampled  # Fail closed (< threshold_m)
            stack.append((tm, tb))
            stack.append((ta, tm))
        return best_lb, min_sampled

    def min_profile_distance_certified(
        self,
        start_pose: dict[str, float],
        start_vel: dict[str, float] | None,
        target_pose: dict[str, float],
        velocity_limits: dict[str, float] | None = None,
        *,
        threshold_m: float = DEFAULT_L1_MARGIN_M,
        require_full_state: bool = False,
        adaptive_subset: bool = False,
        min_half_dt_s: float = 0.0005,
        max_evals: int = 256,
    ) -> float:
        """Lipschitz-certified continuous rollout of PositionProfile(vmax, 2*vmax)."""
        lb, _ = self._min_profile_distance_certified_pair(
            start_pose, start_vel, target_pose, velocity_limits,
            threshold_m=threshold_m, require_full_state=require_full_state,
            adaptive_subset=adaptive_subset,
            min_half_dt_s=min_half_dt_s, max_evals=max_evals,
        )
        return lb

    def min_profile_distance(
        self,
        start_pose: dict[str, float],
        start_vel: dict[str, float] | None,
        target_pose: dict[str, float],
        velocity_limits: dict[str, float] | None = None,
        *,
        require_full_state: bool = False,
        adaptive_subset: bool = False,
        dt_s: float = 0.01,
        max_steps: int = 200,
    ) -> float:
        """Roll out exact per-axis PositionProfile(vmax, 2*vmax) matching JointFollowController."""
        present = (self._present_joints(start_pose) & self._present_joints(target_pose)) if adaptive_subset else None
        view = self._resolve_view(present, adaptive_subset=adaptive_subset)
        if not view.geom_model.collisionPairs:
            return math.inf
        qa = self._dict_to_q(start_pose, require_full_state=require_full_state, view=view)
        qb = self._dict_to_q(target_pose, require_full_state=require_full_state, view=view)
        vel_map = start_vel or {}
        vmax_map = velocity_limits or {}

        plans: list[tuple[int, float, float, float, tuple[float, float, float], tuple[float, float, float]]] = []
        total_dur = 0.0
        for name, q_idx in self.joint_to_q.items():
            p0 = float(qa[q_idx])
            p1 = float(qb[q_idx])
            v0 = float(vel_map.get(name, 0.0))
            if not math.isfinite(v0):
                v0 = 0.0
            if abs(p1 - p0) <= 1e-6 and abs(v0) <= 1e-6:
                continue
            vmax = float(vmax_map.get(name, 1.0))
            if not math.isfinite(vmax) or vmax <= 0.0:
                vmax = 1.0
            rem, acc, dur = self._position_profile_plan(p0, v0, p1, vmax)
            plans.append((q_idx, p0, v0, p1, rem, acc))
            if dur > total_dur:
                total_dur = dur

        if not plans or total_dur <= 1e-9:
            return self.min_distance_for_q(qb, view=view)

        n_steps = min(max(8, int(math.ceil(total_dur / max(dt_s, 1e-4)))), max_steps)
        q_buf = qa.copy()
        min_d = math.inf
        for k in range(1, n_steps + 1):
            t = total_dur * (k / n_steps)
            for q_idx, p0, v0, p1, rem, acc in plans:
                q_buf[q_idx] = self._position_profile_eval(p0, v0, p1, rem, acc, t)
            d = self.min_distance_for_q(q_buf, view=view)
            if d < min_d:
                min_d = d
        return min_d

    def _active_set_step(
        self,
        q: np.ndarray,
        movable_names: list[str],
        lo_arr: np.ndarray,
        hi_arr: np.ndarray,
        margin_m: float,
        max_step_rad: float,
        damping_sq: float = 1e-4,
        *,
        view: _CollisionView | None = None,
    ) -> tuple[float, np.ndarray, bool]:
        """Compute one damped Gauss-Newton push-out step masked to active movable joints."""
        v = view if view is not None else self._full_view
        pin.computeJointJacobians(self.model, self.data, q)
        pin.updateGeometryPlacements(self.model, self.data, v.geom_model, v.geom_data)
        pin.computeDistances(v.geom_model, v.geom_data)

        min_dist = math.inf
        v_indices = [self.joint_to_v[n] for n in movable_names]
        q_indices = [self.joint_to_q[n] for n in movable_names]
        q_sub = np.array([q[idx] for idx in q_indices], dtype=np.float64)
        total_step = np.zeros(len(movable_names), dtype=np.float64)
        any_active = False

        for idx, cp in enumerate(v.geom_model.collisionPairs):
            res = v.geom_data.distanceResults[idx]
            d = float(res.min_distance)
            if not math.isfinite(d):
                raise ValueError('自碰撞距离计算返回非有限值')
            if d < min_dist:
                min_dist = d
            if d >= margin_m:
                continue
            n = np.asarray(res.normal, dtype=np.float64)
            n_norm = float(np.linalg.norm(n))
            if not np.isfinite(n_norm) or n_norm < 0.5:
                raise ValueError('自碰撞法向量退化或非有限')
            n /= n_norm
            any_active = True

            j1 = v.geom_model.geometryObjects[cp.first].parentJoint
            j2 = v.geom_model.geometryObjects[cp.second].parentJoint
            p1 = np.asarray(res.getNearestPoint1(), dtype=np.float64)
            p2 = np.asarray(res.getNearestPoint2(), dtype=np.float64)
            if not (np.isfinite(p1).all() and np.isfinite(p2).all()):
                raise ValueError('自碰撞最近点坐标非有限')

            # Exact gradient of signed distance d w.r.t. q: grad = (J2(p2) - J1(p1))^T n
            grad_full = np.zeros(self.model.nv, dtype=np.float64)
            if j2 > 0:
                J2 = pin.getJointJacobian(self.model, self.data, j2, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
                r2 = p2 - self.data.oMi[j2].translation
                w2 = np.concatenate([n, np.cross(r2, n)])
                grad_full += J2.T @ w2
            if j1 > 0:
                J1 = pin.getJointJacobian(self.model, self.data, j1, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
                r1 = p1 - self.data.oMi[j1].translation
                w1 = np.concatenate([-n, np.cross(r1, -n)])
                grad_full += J1.T @ w1

            g = grad_full[v_indices]
            # Active-set limit pinning: zero gradient components pushing into already-pinned bounds.
            at_lo = (q_sub <= lo_arr + 1e-6) & (g < 0.0)
            at_hi = (q_sub >= hi_arr - 1e-6) & (g > 0.0)
            g = np.where(at_lo | at_hi, 0.0, g)
            g_norm_sq = float(np.dot(g, g))
            if g_norm_sq < 1e-10:
                continue
            delta_d = margin_m - d
            total_step += (delta_d / (g_norm_sq + damping_sq)) * g

        if any_active:
            total_step = np.clip(total_step, -max_step_rad, max_step_rad)
        return min_dist, total_step, any_active

    def push_pose(
        self,
        pose: dict[str, float],
        movable_joints: Iterable[str],
        limits: dict[str, tuple[float, float]],
        *,
        workspace: Any = None,
        margin_m: float = DEFAULT_L2_MARGIN_M,
        min_accept_margin_m: float = DEFAULT_L1_MARGIN_M,
        warm_delta: dict[str, float] | None = None,
        max_iters: int = 16,
        max_step_rad: float = 0.06,
        adaptive_subset: bool = False,
    ) -> tuple[dict[str, float], bool, float]:
        """Push a pose out of the L2 inflation margin while respecting box & coupled limits.

        Returns (pushed_pose, converged_above_min_accept, final_min_distance_m).
        """
        view = self._resolve_view(
            self._present_joints(pose) if adaptive_subset else None,
            adaptive_subset=adaptive_subset,
        )
        movable = [n for n in movable_joints if n in self.joint_to_q and n in pose]
        if not movable or not view.geom_model.collisionPairs:
            d0 = self.min_distance_for_q(self._dict_to_q(pose, view=view), view=view)
            return dict(pose), d0 >= min_accept_margin_m, d0

        lo_arr = np.array([limits[n][0] if n in limits else -math.inf for n in movable], dtype=np.float64)
        hi_arr = np.array([limits[n][1] if n in limits else math.inf for n in movable], dtype=np.float64)
        box_limits = {n: (limits[n][0], limits[n][1]) for n in limits}
        inf_step = dict.fromkeys(pose, math.inf)

        cur_pose = dict(pose)
        # Check raw pose first if no warm_delta is needed
        if not warm_delta:
            d_raw = self.min_distance_for_q(self._dict_to_q(cur_pose, view=view), view=view)
            if d_raw >= margin_m:
                return cur_pose, True, d_raw
        else:
            # Apply warm-start delta (clamped to limits) to keep consistent medial-plane side
            prev_valid = dict(cur_pose)
            for idx, name in enumerate(movable):
                delta_v = warm_delta.get(name, 0.0)
                if delta_v:
                    cur_pose[name] = float(np.clip(cur_pose[name] + delta_v, lo_arr[idx], hi_arr[idx]))
            if workspace is not None:
                cur_pose = self._project_coupled(cur_pose, prev_valid, box_limits, inf_step, workspace)

        q = self._dict_to_q(cur_pose, view=view)
        min_d = math.inf
        for _ in range(max_iters):
            min_d, step, any_active = self._active_set_step(
                q, movable, lo_arr, hi_arr, margin_m, max_step_rad, view=view
            )
            if not any_active or min_d >= margin_m - 3e-4:
                return cur_pose, min_d >= min_accept_margin_m - 3e-4, min_d
            if float(np.max(np.abs(step))) < 1e-6:
                break
            prev_pose = dict(cur_pose)
            for idx, name in enumerate(movable):
                cur_pose[name] = float(np.clip(cur_pose[name] + float(step[idx]), lo_arr[idx], hi_arr[idx]))
            if workspace is not None:
                cur_pose = self._project_coupled(cur_pose, prev_pose, box_limits, inf_step, workspace)
            q = self._dict_to_q(cur_pose, view=view)

        final_d = self.min_distance_for_q(q, view=view)
        return cur_pose, final_d >= min_accept_margin_m - 3e-4, final_d

    @staticmethod
    def _project_coupled(
        candidate: dict[str, float],
        prev_valid: dict[str, float],
        box_limits: dict[str, tuple[float, float]],
        inf_step: dict[str, float],
        workspace: Any,
    ) -> dict[str, float]:
        groups = getattr(workspace, 'groups', None)
        if not groups:
            return candidate
        out = dict(candidate)
        for group_name, spec in groups.items():
            group_joints = spec[0]
            if not all(
                j in out and j in prev_valid and j in box_limits and j in inf_step
                and math.isfinite(out[j]) and math.isfinite(prev_valid[j])
                for j in group_joints
            ):
                continue
            try:
                workspace.validate(out, groups=[group_name])
            except ValueError:
                try:
                    proj = workspace.project_step(box_limits, prev_valid, out, inf_step, groups=[group_name])
                    for jname in group_joints:
                        out[jname] = proj[jname]
                except ValueError:
                    for jname in group_joints:
                        out[jname] = prev_valid[jname]
        return out

    def push_bvh_sequence(
        self,
        positions: np.ndarray,
        joint_names: list[str],
        limits: dict[str, tuple[float, float]],
        *,
        base_pose: dict[str, float] | None = None,
        workspace: Any = None,
        frame_time: float = 1.0 / 60.0,
        l2_margin_m: float = DEFAULT_L2_MARGIN_M,
        l1_margin_m: float = DEFAULT_L1_MARGIN_M,
        smooth_cutoff_hz: float = 5.0,
        adaptive_subset: bool = False,
    ) -> tuple[np.ndarray, bool, float]:
        """Warm-started BVH sequence push-out with zero-phase correction smoothing & clearance preservation."""
        n_pts, n_j = positions.shape
        if n_pts == 0 or not self.geom_model.collisionPairs:
            return positions.copy(), True, math.inf

        base = dict(base_pose or {})
        for j, name in enumerate(joint_names):
            base.setdefault(name, 0.0)
        view = self._resolve_view(
            self._present_joints(base) if adaptive_subset else None,
            adaptive_subset=adaptive_subset,
        )
        if not view.geom_model.collisionPairs:
            return positions.copy(), True, math.inf

        # Fast path: scan raw sequence first; if already >= l2_margin everywhere, return untouched.
        q_buf = self._dict_to_q(base, view=view)
        q_cols = [self.joint_to_q.get(name, -1) for name in joint_names]
        raw_dists = np.empty(n_pts, dtype=np.float64)
        min_raw = math.inf
        for i in range(n_pts):
            for j, q_idx in enumerate(q_cols):
                if q_idx >= 0:
                    q_buf[q_idx] = float(positions[i, j])
            d = self.min_distance_for_q(q_buf, view=view)
            raw_dists[i] = d
            if d < min_raw:
                min_raw = d
        if min_raw >= l2_margin_m:
            return positions.copy(), True, min_raw

        # Pass 1: warm-started frame-by-frame push-out (prevents medial-plane side flipping)
        pushed = positions.copy()
        deltas = np.zeros_like(positions)
        warm_delta: dict[str, float] | None = None
        all_ok = True
        worst_d = math.inf
        for i in range(n_pts):
            if warm_delta is None and raw_dists[i] >= l2_margin_m:
                d_i = float(raw_dists[i])
                if d_i < worst_d:
                    worst_d = d_i
                continue
            pose_i = dict(base)
            for j, name in enumerate(joint_names):
                pose_i[name] = float(positions[i, j])
            res_pose, ok_i, d_i = self.push_pose(
                pose_i,
                joint_names,
                limits,
                workspace=workspace,
                margin_m=l2_margin_m,
                min_accept_margin_m=l1_margin_m,
                warm_delta=warm_delta,
                adaptive_subset=adaptive_subset,
            )
            row_delta = {}
            for j, name in enumerate(joint_names):
                pushed[i, j] = res_pose[name]
                dv = res_pose[name] - float(positions[i, j])
                deltas[i, j] = dv
                if abs(dv) > 1e-6:
                    row_delta[name] = dv
            warm_delta = row_delta if row_delta else None
            all_ok = all_ok and ok_i
            worst_d = min(worst_d, d_i)

        # Pass 2: zero-overshoot Gaussian smoothing of correction deltas with iterative smooth
        # residual lifting, eliminating C0 envelope kinks and unsmoothed per-frame polish steps.
        if smooth_cutoff_hz > 0.0 and n_pts >= 6:
            nyq = 0.5 / frame_time
            if 0.0 < smooth_cutoff_hz < 0.9 * nyq:
                base_sigma = (0.132505 / float(smooth_cutoff_hz)) / float(frame_time)
                lo_vec = np.array([limits[n][0] if n in limits else -math.inf for n in joint_names])
                hi_vec = np.array([limits[n][1] if n in limits else math.inf for n in joint_names])
                total_deltas = deltas.copy()
                sigma_cur = max(0.25, base_sigma)
                l1_safe_floor = float(l1_margin_m) + 0.001

                for refine_iter in range(3):
                    smooth_deltas = gaussian_filter1d(
                        total_deltas, sigma=sigma_cur, axis=0, mode='nearest',
                    )
                    pushed = np.clip(positions + smooth_deltas, lo_vec[None, :], hi_vec[None, :])
                    q_buf = self._dict_to_q(base, view=view)
                    post_dists = np.empty(n_pts, dtype=np.float64)
                    for i in range(n_pts):
                        for j, q_idx in enumerate(q_cols):
                            if q_idx >= 0:
                                q_buf[q_idx] = float(pushed[i, j])
                        post_dists[i] = self.min_distance_for_q(q_buf, view=view)
                    worst_d = float(np.min(post_dists))
                    need_thresh = float(l2_margin_m) if refine_iter == 0 else l1_safe_floor
                    if worst_d >= need_thresh:
                        all_ok = True
                        break
                    # Lift under-cleared frames with warm-started residual, then re-smooth cleanly
                    lift_target = float(l2_margin_m) + 0.002
                    residual = np.zeros_like(total_deltas)
                    warm_res: dict[str, float] | None = None
                    any_lifted = False
                    for i in range(n_pts):
                        if post_dists[i] >= need_thresh:
                            warm_res = None
                            continue
                        pose_i = dict(base)
                        for j, name in enumerate(joint_names):
                            pose_i[name] = float(pushed[i, j])
                        res_pose, _, _ = self.push_pose(
                            pose_i,
                            joint_names,
                            limits,
                            workspace=workspace,
                            margin_m=lift_target,
                            min_accept_margin_m=l1_margin_m,
                            warm_delta=warm_res,
                            adaptive_subset=adaptive_subset,
                        )
                        row_res = {}
                        for j, name in enumerate(joint_names):
                            dv = res_pose[name] - float(pushed[i, j])
                            residual[i, j] = dv
                            if abs(dv) > 1e-6:
                                row_res[name] = dv
                                any_lifted = True
                        warm_res = row_res if row_res else None
                    if not any_lifted:
                        break
                    total_deltas = smooth_deltas + residual
                    sigma_cur = max(0.35, sigma_cur * 0.65)

                # Hard safety floor fallback ONLY for extreme frames still below l1_margin_m
                all_ok = True
                worst_d = math.inf
                q_buf = self._dict_to_q(base, view=view)
                warm_fb: dict[str, float] | None = None
                for i in range(n_pts):
                    for j, q_idx in enumerate(q_cols):
                        if q_idx >= 0:
                            q_buf[q_idx] = float(pushed[i, j])
                    d_pre = self.min_distance_for_q(q_buf, view=view)
                    if d_pre >= l1_margin_m:
                        warm_fb = None
                        if d_pre < worst_d:
                            worst_d = d_pre
                        continue
                    pose_i = dict(base)
                    for j, name in enumerate(joint_names):
                        pose_i[name] = float(pushed[i, j])
                    res_pose, ok_i, d_i = self.push_pose(
                        pose_i,
                        joint_names,
                        limits,
                        workspace=workspace,
                        margin_m=l2_margin_m,
                        min_accept_margin_m=l1_margin_m,
                        warm_delta=warm_fb,
                        adaptive_subset=adaptive_subset,
                    )
                    row_fb = {}
                    for j, name in enumerate(joint_names):
                        dv = res_pose[name] - float(pushed[i, j])
                        pushed[i, j] = res_pose[name]
                        if abs(dv) > 1e-6:
                            row_fb[name] = dv
                    warm_fb = row_fb if row_fb else None
                    all_ok = all_ok and ok_i
                    worst_d = min(worst_d, d_i)

        return pushed, all_ok, worst_d

    @staticmethod
    def _segment_bezier_controls(
        p0: np.ndarray,
        v0: np.ndarray,
        a0: np.ndarray | None,
        p1: np.ndarray,
        v1: np.ndarray,
        a1: np.ndarray | None,
        dt: float,
        *,
        linear: bool,
    ) -> np.ndarray:
        """Exact Bernstein/Bezier control polygon for a linear, cubic Hermite, or quintic segment."""
        if linear:
            return np.stack((p0, p1), axis=0)
        if a0 is not None and a1 is not None:
            dt2 = dt * dt
            return np.stack(
                (
                    p0,
                    p0 + 0.2 * dt * v0,
                    p0 + 0.4 * dt * v0 + 0.05 * dt2 * a0,
                    p1 - 0.4 * dt * v1 + 0.05 * dt2 * a1,
                    p1 - 0.2 * dt * v1,
                    p1,
                ),
                axis=0,
            )
        third_dt = dt / 3.0
        return np.stack(
            (
                p0,
                p0 + third_dt * v0,
                p1 - third_dt * v1,
                p1,
            ),
            axis=0,
        )

    @staticmethod
    def _split_bezier_midpoint(ctrl: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Exact de Casteljau subdivision of a Bezier curve at u = 0.5."""
        deg = ctrl.shape[0] - 1
        left = np.empty_like(ctrl)
        right = np.empty_like(ctrl)
        work = ctrl
        left[0] = work[0]
        right[deg] = work[-1]
        for r in range(1, deg + 1):
            work = 0.5 * (work[:-1] + work[1:])
            left[r] = work[0]
            right[deg - r] = work[-1]
        return left, right

    def _pair_distances_for_q(self, q: np.ndarray, *, view: _CollisionView) -> np.ndarray:
        n_pairs = len(view.geom_model.collisionPairs)
        if n_pairs == 0:
            return np.empty(0, dtype=np.float64)
        pin.computeDistances(self.model, self.data, view.geom_model, view.geom_data, q)
        dists = np.fromiter(
            (r.min_distance for r in view.geom_data.distanceResults),
            dtype=np.float64,
            count=n_pairs,
        )
        if not np.isfinite(dists).all():
            raise ValueError('自碰撞距离计算返回非有限值')
        return dists

    def _resolve_moving_view(
        self,
        view: _CollisionView,
        moving_joints: frozenset[str],
    ) -> tuple[_CollisionView, list[int]]:
        """Split `view` into pairs affected by `moving_joints` and indices of static pairs."""
        key = (id(view), moving_joints)
        cached = self._moving_view_cache.get(key)
        if cached is not None:
            return cached
        static_indices: list[int] = []
        moving_pairs: list[pin.CollisionPair] = []
        for idx, cp in enumerate(view.geom_model.collisionPairs):
            c1 = self._geom_chains[cp.first]
            c2 = self._geom_chains[cp.second]
            # Symmetric difference: common ancestors move both links rigidly together (zero relative motion).
            if (c1 ^ c2) & moving_joints:
                moving_pairs.append(cp)
            else:
                static_indices.append(idx)
        if not static_indices:
            res = (view, [])
        else:
            sub_gm = pin.GeometryModel()
            for go in view.geom_model.geometryObjects:
                sub_gm.addGeometryObject(go.copy())
            for cp in moving_pairs:
                sub_gm.addCollisionPair(cp)
            sub_gd = pin.GeometryData(sub_gm)
            sub_view = _CollisionView(sub_gm, sub_gd, view.active_pair_joints, view.joint_lever_radius)
            res = (sub_view, static_indices)
        if len(self._moving_view_cache) >= 64:
            self._moving_view_cache.clear()
        self._moving_view_cache[key] = res
        return res

    def _pair_lever_matrix(
        self,
        joint_names: list[str],
        view: _CollisionView,
    ) -> tuple[np.ndarray, bool]:
        """Exact per-pair, per-joint Lipschitz lever-arm matrix (shape: n_pairs x n_joints).

        Common ancestors of both bodies in a pair apply an identical rigid transform and contribute 0.0.
        """
        n_pairs = len(view.geom_model.collisionPairs)
        n_j = len(joint_names)
        mat = np.zeros((n_pairs, n_j), dtype=np.float64)
        for k, cp in enumerate(view.geom_model.collisionPairs):
            c1 = self._geom_lever_contrib[cp.first]
            c2 = self._geom_lever_contrib[cp.second]
            for j, name in enumerate(joint_names):
                in1 = name in c1
                in2 = name in c2
                if in1 == in2:
                    continue
                r = c1[name] if in1 else c2[name]
                if not math.isfinite(r) or r < 0.0:
                    return mat, False
                mat[k, j] = float(r)
        return mat, True

    def _eval_vec_pair_distances(
        self,
        vec: np.ndarray,
        q_buf: np.ndarray,
        q_cols: list[int],
        view: _CollisionView,
    ) -> np.ndarray:
        for j, q_idx in enumerate(q_cols):
            if q_idx >= 0:
                q_buf[q_idx] = float(vec[j])
        return self._pair_distances_for_q(q_buf, view=view)

    def _verify_segment_with_view(
        self,
        p0: np.ndarray,
        v0: np.ndarray,
        a0: np.ndarray | None,
        p1: np.ndarray,
        v1: np.ndarray,
        a1: np.ndarray | None,
        dt: float,
        *,
        linear: bool,
        view: _CollisionView,
        q_buf: np.ndarray,
        q_cols: list[int],
        pair_lever: np.ndarray,
        lipschitz_ok: bool,
        allow_escape_recovery: bool = False,
        min_margin_m: float = DEFAULT_L1_MARGIN_M,
        sample_hz: float = 200.0,
        pair_d_start_known: np.ndarray | None = None,
        pair_d_end_known: np.ndarray | None = None,
    ) -> tuple[bool, float, np.ndarray]:
        """Verify one segment with exact per-pair Lipschitz-certified Bezier subdivision.

        Returns `(ok, worst_d, pair_d_end)`. Falls back to dense `sample_hz` stepping when any active
        joint has an unbounded lever arm.
        """
        margin_thresh = min_margin_m - 3e-4
        n_steps = max(2, int(math.ceil(dt * sample_hz)))
        if len(view.geom_model.collisionPairs) == 0:
            return True, math.inf, np.empty(0, dtype=np.float64)

        if not lipschitz_ok:
            use_quintic = (not linear) and (a0 is not None and a1 is not None)
            if use_quintic:
                dp = p1 - p0
                V0, V1 = v0 * dt, v1 * dt
                A0, A1 = 0.5 * a0 * dt * dt, 0.5 * a1 * dt * dt
                c1, c2 = V0, A0
                c3 = 10.0 * dp - 6.0 * V0 - 4.0 * V1 - 3.0 * A0 + A1
                c4 = -15.0 * dp + 8.0 * V0 + 7.0 * V1 + 3.0 * A0 - 2.0 * A1
                c5 = 6.0 * dp - 3.0 * (V0 + V1) - (A0 - A1)
            elif not linear:
                ca = 2.0 * p0 - 2.0 * p1 + dt * (v0 + v1)
                cb = -3.0 * p0 + 3.0 * p1 - dt * (2.0 * v0 + v1)
                cc = dt * v0
            path_floor = margin_thresh
            in_recovery = False
            worst_d = math.inf
            last_pair_d = np.empty(0, dtype=np.float64)
            last_d = math.inf
            for s_idx in range(0, n_steps + 1):
                if s_idx == 0 and pair_d_start_known is not None:
                    pair_d = pair_d_start_known
                elif s_idx == n_steps and pair_d_end_known is not None:
                    pair_d = pair_d_end_known
                else:
                    u = s_idx / n_steps
                    if linear:
                        vec = p0 + u * (p1 - p0)
                    elif use_quintic:
                        vec = p0 + (c1 + (c2 + (c3 + (c4 + c5 * u) * u) * u) * u) * u
                    else:
                        vec = ((ca * u + cb) * u + cc) * u + p0
                    pair_d = self._eval_vec_pair_distances(vec, q_buf, q_cols, view)
                d = float(np.min(pair_d))
                last_pair_d = pair_d
                last_d = d
                if s_idx == 0 and allow_escape_recovery and d < margin_thresh:
                    in_recovery = True
                    path_floor = _escape_recovery_floor(d)
                if d < worst_d:
                    worst_d = d
                if d < path_floor:
                    return False, worst_d, last_pair_d
            if in_recovery and last_d < margin_thresh:
                return False, last_d, last_pair_d
            return True, worst_d, last_pair_d

        pair_d0 = (
            pair_d_start_known
            if pair_d_start_known is not None
            else self._eval_vec_pair_distances(p0, q_buf, q_cols, view)
        )
        d0 = float(np.min(pair_d0))
        in_recovery = allow_escape_recovery and d0 < margin_thresh
        path_floor = _escape_recovery_floor(d0) if in_recovery else margin_thresh
        if d0 < path_floor:
            return False, d0, pair_d0

        pair_d1 = (
            pair_d_end_known
            if pair_d_end_known is not None
            else self._eval_vec_pair_distances(p1, q_buf, q_cols, view)
        )
        d1 = float(np.min(pair_d1))
        worst_d = d0 if d0 < d1 else d1
        if d1 < path_floor:
            return False, worst_d, pair_d1
        if in_recovery and d1 < margin_thresh:
            return False, d1, pair_d1

        ctrl0 = self._segment_bezier_controls(p0, v0, a0, p1, v1, a1, dt, linear=linear)
        min_du = 1.0 / float(n_steps)
        tight_prune_floor = margin_thresh + 0.0045
        stack: list[tuple[np.ndarray, np.ndarray, float, np.ndarray, float, float]] = [
            (ctrl0, pair_d0, d0, pair_d1, d1, 1.0)
        ]
        while stack:
            ctrl, pda, da, pdb, db, du = stack.pop()
            span_a = np.max(np.abs(ctrl - ctrl[0]), axis=0)
            span_b = np.max(np.abs(ctrl - ctrl[-1]), axis=0)
            lb_a = pda - (pair_lever @ span_a)
            lb_b = pdb - (pair_lever @ span_b)
            d_lb = float(np.min(np.maximum(lb_a, lb_b)))
            min_end = da if da < db else db
            if d_lb >= path_floor and (d_lb >= min_end - 0.004 or d_lb >= tight_prune_floor):
                if d_lb < worst_d:
                    worst_d = d_lb
                continue
            if du <= min_du:
                continue
            left, right = self._split_bezier_midpoint(ctrl)
            pair_d_mid = self._eval_vec_pair_distances(left[-1], q_buf, q_cols, view)
            d_mid = float(np.min(pair_d_mid))
            if d_mid < worst_d:
                worst_d = d_mid
            if d_mid < path_floor:
                return False, worst_d, pair_d1
            half_du = 0.5 * du
            stack.append((right, pair_d_mid, d_mid, pdb, db, half_du))
            stack.append((left, pda, da, pair_d_mid, d_mid, half_du))
        return True, worst_d, pair_d1

    def verify_segment_clearance(
        self,
        p0: np.ndarray,
        v0: np.ndarray,
        a0: np.ndarray | None,
        p1: np.ndarray,
        v1: np.ndarray,
        a1: np.ndarray | None,
        dt: float,
        joint_names: list[str],
        *,
        linear: bool = False,
        base_pose: dict[str, float] | None = None,
        require_full_state: bool = False,
        adaptive_subset: bool = False,
        allow_escape_recovery: bool = False,
        min_margin_m: float = DEFAULT_L1_MARGIN_M,
        sample_hz: float = 200.0,
    ) -> tuple[bool, float]:
        """Verify a single linear, cubic Hermite, or quintic segment using Lipschitz-certified pruning."""
        if dt <= 0.0 or not self.geom_model.collisionPairs:
            return True, math.inf
        full_seed = dict(base_pose or {})
        for j, name in enumerate(joint_names):
            full_seed[name] = float(p0[j])
        view = self._resolve_view(
            self._present_joints(full_seed) if adaptive_subset else None,
            adaptive_subset=adaptive_subset,
        )
        if not view.geom_model.collisionPairs:
            return True, math.inf
        q_buf = self._dict_to_q(full_seed, require_full_state=require_full_state, view=view)
        q_cols = [self.joint_to_q.get(name, -1) for name in joint_names]
        pair_lever, lipschitz_ok = self._pair_lever_matrix(joint_names, view)
        ok, worst_d, _ = self._verify_segment_with_view(
            p0, v0, a0, p1, v1, a1, dt,
            linear=linear,
            view=view,
            q_buf=q_buf,
            q_cols=q_cols,
            pair_lever=pair_lever,
            lipschitz_ok=lipschitz_ok,
            allow_escape_recovery=allow_escape_recovery,
            min_margin_m=min_margin_m,
            sample_hz=sample_hz,
        )
        return ok, worst_d

    def verify_trajectory_clearance_detailed(
        self,
        start_pos: np.ndarray,
        start_vel: np.ndarray,
        positions: np.ndarray,
        velocities: np.ndarray,
        accelerations: np.ndarray | None,
        times_s: np.ndarray,
        joint_names: list[str],
        *,
        linear: bool = False,
        base_pose: dict[str, float] | None = None,
        require_full_state: bool = False,
        adaptive_subset: bool = False,
        min_margin_m: float = DEFAULT_L1_MARGIN_M,
        sample_hz: float = 200.0,
    ) -> tuple[bool, float, int, float, frozenset[str], dict[str, float]]:
        """Verify full-body trajectory and also return interior_worst_d + view metadata for cache bounds."""
        if not self.geom_model.collisionPairs:
            return True, math.inf, -1, math.inf, frozenset(), {}
        pose_for_view = dict(base_pose or {})
        for j, name in enumerate(joint_names):
            pose_for_view[name] = float(start_pos[j])
        present = self._present_joints(pose_for_view)
        view = self._resolve_view(present, adaptive_subset=adaptive_subset)
        view_key = (present & self.active_pair_joints) if adaptive_subset else frozenset(self.active_pair_joints)
        lever_radius = dict(view.joint_lever_radius)

        n_pts = positions.shape[0]
        if n_pts == 0 or not view.geom_model.collisionPairs:
            return True, math.inf, -1, math.inf, view_key, lever_radius
        q_buf = self._dict_to_q(pose_for_view, require_full_state=require_full_state, view=view)
        q_cols = [self.joint_to_q.get(name, -1) for name in joint_names]
        has_accel = (not linear) and (accelerations is not None)

        # Identify actually moving joints so completely static collision pairs are checked once at start_pos.
        moving_mask = (
            np.any(positions != start_pos[None, :], axis=0)
            | (start_vel != 0.0)
            | np.any(velocities != 0.0, axis=0)
        )
        if has_accel and accelerations is not None:
            moving_mask = moving_mask | np.any(accelerations != 0.0, axis=0)
        moving_joints = frozenset(name for j, name in enumerate(joint_names) if bool(moving_mask[j]))
        moving_view, static_indices = self._resolve_moving_view(view, moving_joints)

        margin_thresh = min_margin_m - 3e-4
        static_min_d = math.inf
        if static_indices:
            full_start_d = self._eval_vec_pair_distances(start_pos, q_buf, q_cols, view)
            static_min_d = float(np.min(full_start_d[static_indices]))
            if static_min_d < margin_thresh:
                return False, static_min_d, 0, static_min_d, view_key, lever_radius

        pair_lever, lipschitz_ok = self._pair_lever_matrix(joint_names, moving_view)

        zero_a = np.zeros_like(start_pos)
        worst_d = static_min_d
        worst_seg = 0 if math.isfinite(static_min_d) else -1
        interior_worst_d = static_min_d
        pair_d_prev_end: np.ndarray | None = None

        # Segment 0: measured start -> P[0] (when times_s[0] > 0); allow non-worsening escape recovery
        # if live pose already drifted inside the 1cm cushion (e.g. gravity droop while disabled).
        if float(times_s[0]) > 0.0:
            ok0, d0, pair_d_p0 = self._verify_segment_with_view(
                start_pos, start_vel, zero_a if has_accel else None,
                positions[0], velocities[0], accelerations[0] if has_accel else None,
                float(times_s[0]),
                linear=linear, view=moving_view, q_buf=q_buf, q_cols=q_cols,
                pair_lever=pair_lever, lipschitz_ok=lipschitz_ok,
                allow_escape_recovery=True,
                min_margin_m=min_margin_m, sample_hz=sample_hz,
            )
            if d0 < worst_d:
                worst_d, worst_seg = d0, 0
            if not ok0:
                return False, worst_d, 0, interior_worst_d, view_key, lever_radius
            pair_d_prev_end = pair_d_p0
            # Conservatively also verify cubic on segment 0 when quintic (matches JTC fallback guard)
            if has_accel:
                ok0_c, d0_c, _ = self._verify_segment_with_view(
                    start_pos, start_vel, None,
                    positions[0], velocities[0], None,
                    float(times_s[0]),
                    linear=False, view=moving_view, q_buf=q_buf, q_cols=q_cols,
                    pair_lever=pair_lever, lipschitz_ok=lipschitz_ok,
                    allow_escape_recovery=True,
                    min_margin_m=min_margin_m, sample_hz=sample_hz,
                    pair_d_end_known=pair_d_p0,
                )
                if d0_c < worst_d:
                    worst_d, worst_seg = d0_c, 0
                if not ok0_c:
                    return False, worst_d, 0, interior_worst_d, view_key, lever_radius

        if len(moving_view.geom_model.collisionPairs) == 0:
            return True, worst_d, worst_seg, interior_worst_d, view_key, lever_radius

        anchor_vec: np.ndarray | None = positions[0] if pair_d_prev_end is not None else None
        anchor_pair_d: np.ndarray | None = pair_d_prev_end
        anchor_d: float = float(np.min(anchor_pair_d)) if anchor_pair_d is not None else -math.inf
        anchor_floor = margin_thresh + 0.0045

        for seg in range(n_pts - 1):
            dt = float(times_s[seg + 1] - times_s[seg])
            if dt <= 0.0:
                continue
            p_a = positions[seg]
            v_a = velocities[seg]
            a_a = accelerations[seg] if has_accel else None
            p_b = positions[seg + 1]
            v_b = velocities[seg + 1]
            a_b = accelerations[seg + 1] if has_accel else None

            if lipschitz_ok and anchor_vec is not None and anchor_pair_d is not None:
                ctrl = self._segment_bezier_controls(p_a, v_a, a_a, p_b, v_b, a_b, dt, linear=linear)
                span_anchor = np.max(np.abs(ctrl - anchor_vec), axis=0)
                d_lb = float(np.min(anchor_pair_d - (pair_lever @ span_anchor)))
                if d_lb >= max(anchor_floor, 0.5 * anchor_d):
                    if d_lb < interior_worst_d:
                        interior_worst_d = d_lb
                    if d_lb < worst_d:
                        worst_d, worst_seg = d_lb, seg + 1
                    pair_d_prev_end = None
                    continue

            ok_s, d_s, pair_d_end = self._verify_segment_with_view(
                p_a, v_a, a_a, p_b, v_b, a_b, dt,
                linear=linear, view=moving_view, q_buf=q_buf, q_cols=q_cols,
                pair_lever=pair_lever, lipschitz_ok=lipschitz_ok,
                min_margin_m=min_margin_m, sample_hz=sample_hz,
                pair_d_start_known=pair_d_prev_end,
            )
            if d_s < interior_worst_d:
                interior_worst_d = d_s
            if d_s < worst_d:
                worst_d, worst_seg = d_s, seg + 1
            if not ok_s:
                return False, worst_d, seg + 1, interior_worst_d, view_key, lever_radius
            pair_d_prev_end = pair_d_end
            anchor_vec = p_b
            anchor_pair_d = pair_d_end
            anchor_d = float(np.min(pair_d_end))

        return True, worst_d, worst_seg, interior_worst_d, view_key, lever_radius

    def verify_trajectory_clearance(
        self,
        start_pos: np.ndarray,
        start_vel: np.ndarray,
        positions: np.ndarray,
        velocities: np.ndarray,
        accelerations: np.ndarray | None,
        times_s: np.ndarray,
        joint_names: list[str],
        *,
        linear: bool = False,
        base_pose: dict[str, float] | None = None,
        require_full_state: bool = False,
        adaptive_subset: bool = False,
        min_margin_m: float = DEFAULT_L1_MARGIN_M,
        sample_hz: float = 200.0,
    ) -> tuple[bool, float, int]:
        """Densely verify full-body trajectory including segment 0 (align from start_pos -> P[0])."""
        ok, worst_d, worst_seg, _, _, _ = self.verify_trajectory_clearance_detailed(
            start_pos,
            start_vel,
            positions,
            velocities,
            accelerations,
            times_s,
            joint_names,
            linear=linear,
            base_pose=base_pose,
            require_full_state=require_full_state,
            adaptive_subset=adaptive_subset,
            min_margin_m=min_margin_m,
            sample_hz=sample_hz,
        )
        return ok, worst_d, worst_seg

    def verify_quintic_clearance(
        self,
        positions: np.ndarray,
        velocities: np.ndarray,
        accelerations: np.ndarray,
        times_s: np.ndarray,
        joint_names: list[str],
        *,
        base_pose: dict[str, float] | None = None,
        adaptive_subset: bool = False,
        min_margin_m: float = DEFAULT_L1_MARGIN_M,
        sample_hz: float = 200.0,
    ) -> tuple[bool, float, int]:
        """Verify a C2 quintic trajectory (plus align segment if base_pose provided) with Lipschitz pruning."""
        n_pts = positions.shape[0]
        if n_pts == 0 or not self.geom_model.collisionPairs:
            return True, math.inf, -1

        base = dict(base_pose or {})
        pose_for_view = dict(base)
        for j, name in enumerate(joint_names):
            pose_for_view.setdefault(name, float(positions[0, j]))
        view = self._resolve_view(
            self._present_joints(pose_for_view) if adaptive_subset else None,
            adaptive_subset=adaptive_subset,
        )
        if not view.geom_model.collisionPairs:
            return True, math.inf, -1
        q_buf = self._dict_to_q(pose_for_view, view=view)
        q_cols = [self.joint_to_q.get(name, -1) for name in joint_names]
        moving_view, static_indices = self._resolve_moving_view(view, frozenset(joint_names))

        margin_thresh = min_margin_m - 3e-4
        static_min_d = math.inf
        if static_indices:
            p_ref = (
                np.array([float(base.get(n, positions[0, j])) for j, n in enumerate(joint_names)], dtype=np.float64)
                if base else positions[0]
            )
            full_start_d = self._eval_vec_pair_distances(p_ref, q_buf, q_cols, view)
            static_min_d = float(np.min(full_start_d[static_indices]))
            if static_min_d < margin_thresh:
                return False, static_min_d, 0

        pair_lever, lipschitz_ok = self._pair_lever_matrix(joint_names, moving_view)

        worst_d = static_min_d
        worst_seg = 0 if math.isfinite(static_min_d) else -1
        pair_d_prev_end: np.ndarray | None = None

        # Verify align segment from base_pose -> positions[0] whenever base_pose has controlled joints & times_s[0] > 0
        if base and float(times_s[0]) > 0.0 and any(n in base for n in joint_names):
            p_start = np.array([float(base.get(n, positions[0, j])) for j, n in enumerate(joint_names)], dtype=np.float64)
            z = np.zeros(len(joint_names), dtype=np.float64)
            ok0, d0, pair_d_p0 = self._verify_segment_with_view(
                p_start, z, z, positions[0], velocities[0], accelerations[0],
                float(times_s[0]),
                linear=False, view=moving_view, q_buf=q_buf, q_cols=q_cols,
                pair_lever=pair_lever, lipschitz_ok=lipschitz_ok,
                allow_escape_recovery=True,
                min_margin_m=min_margin_m, sample_hz=sample_hz,
            )
            if d0 < worst_d:
                worst_d, worst_seg = d0, 0
            if not ok0:
                return False, worst_d, 0
            pair_d_prev_end = pair_d_p0

        if len(moving_view.geom_model.collisionPairs) == 0:
            return True, worst_d, worst_seg

        anchor_vec: np.ndarray | None = positions[0] if pair_d_prev_end is not None else None
        anchor_pair_d: np.ndarray | None = pair_d_prev_end
        anchor_d: float = float(np.min(anchor_pair_d)) if anchor_pair_d is not None else -math.inf
        anchor_floor = margin_thresh + 0.0045

        for seg in range(n_pts - 1):
            dt = float(times_s[seg + 1] - times_s[seg])
            if dt <= 0.0:
                continue
            p_a, v_a, a_a = positions[seg], velocities[seg], accelerations[seg]
            p_b, v_b, a_b = positions[seg + 1], velocities[seg + 1], accelerations[seg + 1]

            if lipschitz_ok and anchor_vec is not None and anchor_pair_d is not None:
                ctrl = self._segment_bezier_controls(p_a, v_a, a_a, p_b, v_b, a_b, dt, linear=False)
                span_anchor = np.max(np.abs(ctrl - anchor_vec), axis=0)
                d_lb = float(np.min(anchor_pair_d - (pair_lever @ span_anchor)))
                if d_lb >= max(anchor_floor, 0.5 * anchor_d):
                    if d_lb < worst_d:
                        worst_d, worst_seg = d_lb, seg + 1
                    pair_d_prev_end = None
                    continue

            ok_s, d_s, pair_d_end = self._verify_segment_with_view(
                p_a, v_a, a_a, p_b, v_b, a_b, dt,
                linear=False, view=moving_view, q_buf=q_buf, q_cols=q_cols,
                pair_lever=pair_lever, lipschitz_ok=lipschitz_ok,
                min_margin_m=min_margin_m, sample_hz=sample_hz,
                pair_d_start_known=pair_d_prev_end,
            )
            if d_s < worst_d:
                worst_d, worst_seg = d_s, seg + 1
            if not ok_s:
                return False, worst_d, seg + 1
            pair_d_prev_end = pair_d_end
            anchor_vec = p_b
            anchor_pair_d = pair_d_end
            anchor_d = float(np.min(pair_d_end))

        return True, worst_d, worst_seg


class FollowCollisionGuard:
    """Stateful Layer-2 continuous follow guard with hysteresis, warm-start, sweep check, delta cap & fail-closed hold."""

    def __init__(
        self,
        pusher: SelfCollisionPusher,
        *,
        l2_margin_m: float = DEFAULT_L2_MARGIN_M,
        l1_margin_m: float = DEFAULT_L1_MARGIN_M,
        hysteresis_m: float = DEFAULT_HYSTERESIS_M,
        max_call_delta_rad: float = 0.08,
    ) -> None:
        self.pusher = pusher
        self.l2_margin_m = l2_margin_m
        self.l1_margin_m = l1_margin_m
        self.hysteresis_m = hysteresis_m
        self.max_call_delta_rad = max_call_delta_rad
        self._active = False
        self._last_safe: dict[str, float] | None = None
        self._last_delta: dict[str, float] | None = None
        # Mirror JointFollowController's internal per-axis PositionProfile(vmax, 2*vmax) state
        # as (p0, v0, tgt, rem, acc, dur_j, vmax_j), plus certified initial-state uncertainty (ep_j, ev_j)
        # propagated inductively across mid-flight multi-target retargets (reset to 0 once settled).
        self._active_profile: dict[
            str, tuple[float, float, float, tuple[float, float, float], tuple[float, float, float], float, float]
        ] | None = None
        self._active_profile_dur: float = 0.0
        self._active_profile_max_dur: float = 0.0
        self._active_profile_t_s: float | None = None
        self._profile_init_ep: dict[str, float] = {}
        self._profile_init_ev: dict[str, float] = {}

    def reset(self) -> None:
        self._active = False
        self._last_safe = None
        self._last_delta = None
        self._active_profile = None
        self._active_profile_dur = 0.0
        self._active_profile_max_dur = 0.0
        self._active_profile_t_s = None
        self._profile_init_ep = {}
        self._profile_init_ev = {}

    @staticmethod
    def _perturbed_max_duration(
        p0: float, v0: float, tgt: float, vmax: float, ep: float, ev: float
    ) -> float:
        """Closed-form upper bound on PositionProfile settling time from (p0 +/- ep, v0 +/- ev)."""
        if ep <= 0.0 and ev <= 0.0:
            _, _, dur = SelfCollisionPusher._position_profile_plan(p0, v0, tgt, vmax)
            return dur
        amax = 2.0 * vmax
        v_opp = min(vmax, abs(v0) + ev)
        t_brake = v_opp / amax
        d_brake = 0.5 * v_opp * v_opp / amax
        d_max = abs(tgt - p0) + ep + d_brake
        _, _, dur_zero = SelfCollisionPusher._position_profile_plan(0.0, 0.0, d_max, vmax)
        return t_brake + dur_zero

    def _window_deviation_bounds(
        self,
        t_lo: float,
        t_hi: float,
        p_nom_map: dict[str, float],
        v_nom_map: dict[str, float],
        live_base: dict[str, float],
    ) -> tuple[dict[str, float], dict[str, float]]:
        """Compute exact upper bounds (ep_new, ev_new) on state deviation over [t_lo, t_hi] vs nominal."""
        if not self._active_profile:
            return {}, {}
        n_grid = 16
        step = (t_hi - t_lo) / n_grid if t_hi > t_lo else 0.0
        ep_out: dict[str, float] = {}
        ev_out: dict[str, float] = {}
        for name, (p0, v0, tgt, rem, acc, dur_j, vmax_j) in self._active_profile.items():
            prev_ep = self._profile_init_ep.get(name, 0.0)
            prev_ev = self._profile_init_ev.get(name, 0.0)
            max_dur_j = self._perturbed_max_duration(p0, v0, tgt, vmax_j, prev_ep, prev_ev)
            if t_lo >= max_dur_j:
                continue  # Guaranteed settled at tgt with v=0
            p_nom = p_nom_map.get(name, tgt)
            v_nom = v_nom_map.get(name, 0.0)
            max_dp = 0.0
            max_dv = 0.0
            for k in range(n_grid + 1):
                sk = t_lo + step * k
                pk, vk = SelfCollisionPusher._position_profile_eval_pv(p0, v0, tgt, rem, acc, sk)
                dp = abs(pk - p_nom)
                dv = abs(vk - v_nom)
                if dp > max_dp:
                    max_dp = dp
                if dv > max_dv:
                    max_dv = dv
            # Add exact inter-grid Lipschitz slack (half-step * vmax for pos, half-step * amax for vel)
            max_dp += 0.5 * step * vmax_j
            max_dv += 0.5 * step * (2.0 * vmax_j)
            # Propagate prior initial-state uncertainty via proven |dq(t)| <= 2*ep + ev bound
            prior_dp = 2.0 * prev_ep + prev_ev
            v_peak_poss = min(
                vmax_j,
                math.sqrt(max(0.0, 2.0 * vmax_j * (abs(tgt - p0) + prev_ep) + 0.5 * (abs(v0) + prev_ev) ** 2)),
            ) if (prev_ep > 0.0 or prev_ev > 0.0) else 0.0
            prior_dv = min(2.0 * vmax_j, 2.0 * v_peak_poss) if (prev_ep > 0.0 or prev_ev > 0.0) else 0.0
            ep_j = prior_dp + max_dp
            ev_j = min(2.0 * vmax_j, prior_dv + max_dv)
            if ep_j > 1e-9 or ev_j > 1e-9:
                ep_out[name] = ep_j
                ev_out[name] = ev_j
        return ep_out, ev_out

    def _compute_init_uncertainty_pad_m(
        self,
        t_lo: float,
        candidate: dict[str, float],
        *,
        view: _CollisionView | None = None,
    ) -> float:
        """Certified Cartesian safety pad required by active profile's initial-state uncertainty (ep, ev)."""
        if not self._active_profile or (not self._profile_init_ep and not self._profile_init_ev):
            return 0.0
        lever_radius = view.joint_lever_radius if view is not None else self.pusher.joint_lever_radius
        pad = 0.0
        for name, (p0, v0, tgt, _rem, _acc, _dur_j, vmax_j) in self._active_profile.items():
            ep = self._profile_init_ep.get(name, 0.0)
            ev = self._profile_init_ev.get(name, 0.0)
            if ep <= 0.0 and ev <= 0.0:
                continue
            max_dur_j = self._perturbed_max_duration(p0, v0, tgt, vmax_j, ep, ev)
            if t_lo >= max_dur_j:
                continue  # Guaranteed settled before retarget can occur
            r_j = lever_radius.get(name, 0.0)
            if r_j <= 0.0:
                continue
            if not math.isfinite(r_j):
                return math.inf
            # Before retargeting: |p_true(s) - p_nom(s)| <= 2*ep + ev, and velocity differs by at most
            # 2*v_peak_poss; after retargeting to candidate, amplification is at most 2*ep_s + ev_s.
            ep_s = 2.0 * ep + ev
            v_peak_poss = min(
                vmax_j,
                math.sqrt(max(0.0, 2.0 * vmax_j * (abs(tgt - p0) + ep) + 0.5 * (abs(v0) + ev) ** 2)),
            )
            ev_s = min(2.0 * vmax_j, 2.0 * v_peak_poss)
            pad += r_j * (2.0 * ep_s + ev_s)
        return pad

    def _eval_active_profile_state(
        self,
        t_elapsed: float,
        base_pose: dict[str, float],
    ) -> tuple[dict[str, float], dict[str, float]]:
        pos = dict(base_pose)
        vel: dict[str, float] = {}
        if not self._active_profile:
            return pos, vel
        for name, (p0, v0, tgt, rem, acc, _dur_j, _vmax_j) in self._active_profile.items():
            p_t, v_t = SelfCollisionPusher._position_profile_eval_pv(p0, v0, tgt, rem, acc, t_elapsed)
            pos[name] = p_t
            vel[name] = v_t
        return pos, vel

    def _build_active_profile(
        self,
        start_pose: dict[str, float],
        start_vel: dict[str, float] | None,
        target_pose: dict[str, float],
        velocity_limits: dict[str, float] | None,
    ) -> tuple[
        dict[str, tuple[float, float, float, tuple[float, float, float], tuple[float, float, float], float, float]],
        float,
    ]:
        vel_map = start_vel or {}
        vmax_map = velocity_limits or {}
        prof: dict[
            str, tuple[float, float, float, tuple[float, float, float], tuple[float, float, float], float, float]
        ] = {}
        total_dur = 0.0
        for name in self.pusher.joint_to_q:
            if name not in start_pose or name not in target_pose:
                continue
            p0 = float(start_pose[name])
            p1 = float(target_pose[name])
            v0 = float(vel_map.get(name, 0.0))
            if not math.isfinite(v0):
                v0 = 0.0
            vmax = float(vmax_map.get(name, 1.0))
            if not math.isfinite(vmax) or vmax <= 0.0:
                vmax = 1.0
            rem, acc, dur = SelfCollisionPusher._position_profile_plan(p0, v0, p1, vmax)
            prof[name] = (p0, v0, p1, rem, acc, dur, vmax)
            if dur > total_dur:
                total_dur = dur
        return prof, total_dur

    def _verify_inflight_window_certified(
        self,
        t_lo: float,
        t_hi: float,
        t_nom: float | None,
        live_base: dict[str, float],
        candidate: dict[str, float],
        velocity_limits: dict[str, float] | None,
        threshold_m: float,
        require_full_state: bool,
        *,
        adaptive_subset: bool = False,
        view: _CollisionView | None = None,
        min_half_ds_s: float = 0.0005,
        max_evals: int = 192,
    ) -> float:
        """Lipschitz-certified branch-and-bound over the entire reachable retarget interval [t_lo, t_hi].

        For PositionProfile(vmax, 2*vmax), shifting the retarget instant by ds shifts any joint's
        subsequent wall-clock trajectory by at most 4 * vmax * |ds| (exact analytical worst case
        during full -amax -> +amax reversal). Multiplying by kinematic lever-arm R_j yields a provable
        Lipschitz bound L_s on rollout clearance across [s_a, s_b]. Every continuous sub-interval must
        either be certified (d_roll(s_mid) - L_s * h >= threshold_m) or subdivide; if resolution/budget
        exhausts without certification, returns the conservative lower bound (< threshold_m, fail-closed).
        """
        if self._active_profile is None:
            return math.inf
        lever_radius = view.joint_lever_radius if view is not None else self.pusher.joint_lever_radius
        if view is not None and not view.geom_model.collisionPairs:
            return math.inf

        def _eval_retarget_at(s_val: float) -> tuple[float, dict[str, float]]:
            cmd_p, cmd_v = self._eval_active_profile_state(s_val, live_base)
            d_val = self.pusher.min_profile_distance_certified(
                cmd_p, cmd_v, candidate, velocity_limits,
                threshold_m=threshold_m, require_full_state=require_full_state,
                adaptive_subset=adaptive_subset,
            )
            return d_val, cmd_v

        best_lb = math.inf
        # Fast-reject at key points (t_nom, t_lo, t_hi) before adaptive subdivision
        key_pts = [t_lo]
        if t_hi - t_lo > 1e-9:
            key_pts.append(t_hi)
        if t_nom is not None and t_lo < t_nom < t_hi:
            key_pts.insert(0, t_nom)
        for kp in key_pts:
            dk, _ = _eval_retarget_at(kp)
            if dk < threshold_m:
                return dk
            if dk < best_lb:
                best_lb = dk

        if t_hi - t_lo <= 1e-9:
            return best_lb

        evals = len(key_pts)
        vmax_map = velocity_limits or {}
        stack: list[tuple[float, float]] = [(t_lo, t_hi)]
        while stack:
            sa, sb = stack.pop()
            sm = 0.5 * (sa + sb)
            h = 0.5 * (sb - sa)
            cmd_p_m, cmd_v_m = self._eval_active_profile_state(sm, live_base)
            # Exact retarget Lipschitz constant across [sa, sb]:
            # Only joints with dur_j > sa move in [sa, sb], with effective speed bounded by
            # v_eff = min(vmax_j, max(v_peak_prev, v_peak_retarget_mid) + amax_j * h).
            l_s = 0.0
            for name, (_p0, v0_prev, _tgt, rem_prev, acc_prev, dur_j, vmax_j) in self._active_profile.items():
                if dur_j <= sa:
                    continue
                r_j = lever_radius.get(name, 0.0)
                if r_j <= 0.0:
                    continue
                if not math.isfinite(r_j):
                    return -math.inf  # Unbounded kinematic lever-arm -> fail closed
                v_peak1 = max(abs(v0_prev), abs(acc_prev[2]) * rem_prev[2])
                p_m = float(cmd_p_m.get(name, 0.0))
                v_m = float(cmd_v_m.get(name, 0.0))
                p_tgt = float(candidate.get(name, p_m))
                vmax_r = float(vmax_map.get(name, vmax_j))
                if not math.isfinite(vmax_r) or vmax_r <= 0.0:
                    vmax_r = vmax_j
                rem_r, acc_r, _ = SelfCollisionPusher._position_profile_plan(p_m, v_m, p_tgt, vmax_r)
                v_peak2 = max(abs(v_m), abs(acc_r[2]) * rem_r[2])
                v_eff = min(max(vmax_j, vmax_r), max(v_peak1, v_peak2) + 2.0 * max(vmax_j, vmax_r) * h)
                l_s += r_j * 4.0 * v_eff
            # Certify inner rollout directly against threshold_m + l_s * h so outer Lipschitz subtraction
            # never double-counts inner slack.
            inner_thresh = threshold_m + l_s * h
            lb_inner, min_sampled = self.pusher._min_profile_distance_certified_pair(
                cmd_p_m, cmd_v_m, candidate, velocity_limits,
                threshold_m=inner_thresh, require_full_state=require_full_state,
                adaptive_subset=adaptive_subset,
            )
            evals += 1
            if min_sampled < threshold_m:
                return min_sampled
            lb_outer = lb_inner - l_s * h
            if lb_outer >= threshold_m:
                if lb_outer < best_lb:
                    best_lb = lb_outer
                continue
            if h <= min_half_ds_s or evals >= max_evals:
                return min(best_lb, lb_outer)  # Fail closed (< threshold_m)
            stack.append((sm, sb))
            stack.append((sa, sm))
        return best_lb

    def guard(
        self,
        requested: dict[str, float],
        movable_joints: Iterable[str],
        limits: dict[str, tuple[float, float]],
        *,
        workspace: Any = None,
        measured_pose: dict[str, float] | None = None,
        measured_vel: dict[str, float] | None = None,
        velocity_limits: dict[str, float] | None = None,
        now_s: float | None = None,
        require_full_state: bool = False,
        adaptive_subset: bool = False,
        recovery_joints: Iterable[str] | None = None,
        dry_run: bool = False,
    ) -> tuple[dict[str, float], bool, bool]:
        """Filter a continuous follow target through the 1cm+ elastic cushion.

        Tracks JointFollowController's internal per-axis PositionProfile(vmax, 2*vmax) commanded (P, V)
        across retargets and verifies retarget rollouts over the ENTIRE continuous reachable timing
        interval [t_nom - 0.55, t_nom + 0.55] with a provable Lipschitz error bound (branch-and-bound,
        fail-closed), plus live measured_pose and last_safe certified rollouts & sweeps.
        """
        movable_list = list(movable_joints)
        refs = [p for p in (measured_pose, self._last_safe) if p is not None]
        live_base = measured_pose if measured_pose is not None else requested

        # Exact reachable timing interval [t_lo, t_hi] of the currently executing PositionProfile
        # under JointFollowController's [-50ms, +500ms] stamp acceptance window (both prev & next targets).
        nom_cmd_state: tuple[dict[str, float], dict[str, float]] | None = None
        inflight_window: tuple[float, float, float | None] | None = None
        if self._active_profile is not None:
            dur = self._active_profile_dur
            max_dur = max(dur, self._active_profile_max_dur)
            if now_s is not None and self._active_profile_t_s is not None:
                t_nom = max(0.0, float(now_s) - self._active_profile_t_s)
                nom_cmd_state = self._eval_active_profile_state(t_nom, live_base)
                t_lo = max(0.0, min(max_dur, t_nom - 0.55))
                t_hi = max(0.0, min(max_dur, t_nom + 0.55))
                inflight_window = (t_lo, t_hi, min(t_nom, dur))
            else:
                inflight_window = (0.0, max_dur, None)

        def _commit_profile(safe_pose: dict[str, float]) -> None:
            # Resending the exact same target is a no-op in PositionProfile: keep the original
            # in-flight profile & window intact so a late-arriving Call #1 can never be erased!
            if (
                self._active_profile is not None
                and self._last_safe is not None
                and all(
                    abs(safe_pose.get(n, 0.0) - self._last_safe.get(n, 0.0)) <= 1e-6
                    for n in self.pusher.joint_to_q
                    if n in safe_pose or n in self._last_safe
                )
            ):
                return
            new_ep: dict[str, float] = {}
            new_ev: dict[str, float] = {}
            if nom_cmd_state is not None:
                start_p, start_v = nom_cmd_state
                if inflight_window is not None:
                    t_lo_w, t_hi_w, _ = inflight_window
                    if t_lo_w < self._active_profile_max_dur:
                        new_ep, new_ev = self._window_deviation_bounds(
                            t_lo_w, t_hi_w, start_p, start_v, live_base
                        )
            elif self._last_safe is not None:
                start_p, start_v = self._last_safe, None
                if self._active_profile is not None and inflight_window is not None:
                    t_lo_w, t_hi_w, _ = inflight_window
                    if t_lo_w < self._active_profile_max_dur:
                        new_ep, new_ev = self._window_deviation_bounds(
                            t_lo_w, t_hi_w, start_p, {}, live_base
                        )
            elif measured_pose is not None:
                start_p, start_v = measured_pose, None
            else:
                start_p, start_v = safe_pose, None
            prof, dur = self._build_active_profile(start_p, start_v, safe_pose, velocity_limits)
            max_dur = dur
            for name, (p0, v0, tgt, _rem, _acc, _dj, vmax_j) in prof.items():
                dj_max = self._perturbed_max_duration(
                    p0, v0, tgt, vmax_j, new_ep.get(name, 0.0), new_ev.get(name, 0.0)
                )
                if dj_max > max_dur:
                    max_dur = dj_max
            self._active_profile = prof
            self._active_profile_dur = dur
            self._active_profile_max_dur = max_dur
            self._active_profile_t_s = float(now_s) if now_s is not None else None
            self._profile_init_ep = new_ep
            self._profile_init_ev = new_ev

        accept_thresh = self.l1_margin_m - 3e-4
        d_meas = (
            self.pusher.min_distance(
                measured_pose, require_full_state=require_full_state, adaptive_subset=adaptive_subset
            )
            if measured_pose is not None else math.inf
        )
        in_recovery = d_meas < accept_thresh
        recovery_floor = _escape_recovery_floor(d_meas) if in_recovery else accept_thresh

        def _sweep_ok(candidate: dict[str, float], endpoint_thresh: float) -> bool:
            if (
                self.pusher.min_distance(
                    candidate, require_full_state=require_full_state, adaptive_subset=adaptive_subset
                )
                < endpoint_thresh
            ):
                return False
            for ref in refs:
                seg_thresh = recovery_floor if (in_recovery and ref is measured_pose) else endpoint_thresh
                if (
                    self.pusher.min_linear_segment_distance(
                        ref, candidate, samples=8,
                        require_full_state=require_full_state,
                        adaptive_subset=adaptive_subset,
                        check_axis_corners=True,
                    )
                    < seg_thresh
                ):
                    return False
                if (
                    self.pusher.min_profile_distance_certified(
                        ref, None, candidate, velocity_limits,
                        threshold_m=seg_thresh, require_full_state=require_full_state,
                        adaptive_subset=adaptive_subset,
                    )
                    < seg_thresh
                ):
                    return False
            if measured_pose is not None and measured_vel:
                vel_thresh = recovery_floor if in_recovery else endpoint_thresh
                if (
                    self.pusher.min_profile_distance_certified(
                        measured_pose, measured_vel, candidate, velocity_limits,
                        threshold_m=vel_thresh, require_full_state=require_full_state,
                        adaptive_subset=adaptive_subset,
                    )
                    < vel_thresh
                ):
                    return False
            if inflight_window is not None:
                win_thresh = recovery_floor if in_recovery else endpoint_thresh
                t_lo_w, t_hi_w, t_nom_w = inflight_window
                win_view = (
                    self.pusher._resolve_view(
                        self.pusher._present_joints(live_base) & self.pusher._present_joints(candidate),
                        adaptive_subset=True,
                    )
                    if adaptive_subset else None
                )
                init_pad = self._compute_init_uncertainty_pad_m(t_lo_w, candidate, view=win_view)
                if not math.isfinite(init_pad):
                    return False
                d_win = self._verify_inflight_window_certified(
                    min(t_lo_w, self._active_profile_dur),
                    min(t_hi_w, self._active_profile_dur),
                    t_nom_w, live_base, candidate, velocity_limits,
                    win_thresh + init_pad, require_full_state,
                    adaptive_subset=adaptive_subset, view=win_view,
                ) - init_pad
                if d_win < win_thresh:
                    return False
            return True

        req_d = self.pusher.min_distance(
            requested, require_full_state=require_full_state, adaptive_subset=adaptive_subset
        )

        if not self._active:
            if req_d >= self.l2_margin_m and _sweep_ok(requested, self.l2_margin_m):
                safe_req = dict(requested)
                if not dry_run:
                    _commit_profile(safe_req)
                    self._last_safe = safe_req
                    self._last_delta = None
                return dict(safe_req), False, False
            if not dry_run:
                self._active = True
        else:
            if (
                req_d >= self.l2_margin_m + self.hysteresis_m
                and _sweep_ok(requested, self.l2_margin_m - 3e-4)
            ):
                safe_req = dict(requested)
                if not dry_run:
                    self._active = False
                    _commit_profile(safe_req)
                    self._last_safe = safe_req
                    self._last_delta = None
                return dict(safe_req), False, False

        pushed, ok, _ = self.pusher.push_pose(
            requested,
            movable_list,
            limits,
            workspace=workspace,
            margin_m=self.l2_margin_m,
            min_accept_margin_m=self.l1_margin_m,
            warm_delta=self._last_delta,
            adaptive_subset=adaptive_subset,
        )
        # Verify BOTH measured_pose -> pushed, last_safe -> pushed, and full reachable in-flight window!
        if ok and (refs or inflight_window is not None):
            if not _sweep_ok(pushed, accept_thresh):
                ok = False

        # When live robot posture already drifted inside the 1cm buffer (e.g. gravity droop while
        # disabled, or an uncommanded limb sagging), allow gentle whole-body push-out across
        # recovery_joints so enable-hold / follow can pull back safely instead of deadlocking.
        if not ok and in_recovery and recovery_joints is not None:
            rec_list = list(recovery_joints)
            if rec_list and set(rec_list) != set(movable_list):
                pushed_rec, ok_rec, _ = self.pusher.push_pose(
                    requested,
                    rec_list,
                    limits,
                    workspace=workspace,
                    margin_m=self.l2_margin_m,
                    min_accept_margin_m=self.l1_margin_m,
                    warm_delta=self._last_delta,
                    adaptive_subset=adaptive_subset,
                )
                if ok_rec and (not (refs or inflight_window is not None) or _sweep_ok(pushed_rec, accept_thresh)):
                    pushed = pushed_rec
                    ok = True
                    movable_list = rec_list

        if not ok:
            if self._last_safe is not None:
                # Re-verify holding _last_safe merged with live uncontrolled joints is safe from measured_pose
                movable_set = set(movable_list)
                hold_pose = dict(self._last_safe)
                if measured_pose is not None:
                    for k, v in measured_pose.items():
                        if k not in movable_set:
                            hold_pose[k] = v
                hold_seg_thresh = recovery_floor if in_recovery else accept_thresh
                hold_ok = (
                    self.pusher.min_distance(
                        hold_pose, require_full_state=require_full_state, adaptive_subset=adaptive_subset
                    )
                    >= accept_thresh
                )
                if hold_ok and measured_pose is not None:
                    hold_ok = (
                        self.pusher.min_linear_segment_distance(
                            measured_pose, hold_pose, samples=8,
                            require_full_state=require_full_state,
                            adaptive_subset=adaptive_subset,
                            check_axis_corners=True,
                        ) >= hold_seg_thresh
                        and self.pusher.min_profile_distance_certified(
                            measured_pose, measured_vel, hold_pose, velocity_limits,
                            threshold_m=hold_seg_thresh, require_full_state=require_full_state,
                            adaptive_subset=adaptive_subset,
                        ) >= hold_seg_thresh
                        and self.pusher.min_profile_distance_certified(
                            measured_pose, None, hold_pose, velocity_limits,
                            threshold_m=hold_seg_thresh, require_full_state=require_full_state,
                            adaptive_subset=adaptive_subset,
                        ) >= hold_seg_thresh
                    )
                if hold_ok and inflight_window is not None:
                    t_lo_w, t_hi_w, t_nom_w = inflight_window
                    hold_view = (
                        self.pusher._resolve_view(
                            self.pusher._present_joints(live_base) & self.pusher._present_joints(hold_pose),
                            adaptive_subset=True,
                        )
                        if adaptive_subset else None
                    )
                    init_pad = self._compute_init_uncertainty_pad_m(t_lo_w, hold_pose, view=hold_view)
                    if not math.isfinite(init_pad):
                        hold_ok = False
                    else:
                        hold_ok = (
                            self._verify_inflight_window_certified(
                                min(t_lo_w, self._active_profile_dur),
                                min(t_hi_w, self._active_profile_dur),
                                t_nom_w, live_base, hold_pose, velocity_limits,
                                hold_seg_thresh + init_pad, require_full_state,
                                adaptive_subset=adaptive_subset, view=hold_view,
                            ) - init_pad >= hold_seg_thresh
                        )
                if hold_ok:
                    return hold_pose, True, True
            raise ValueError('连续跟随目标存在自碰撞风险且无法推离（低于 1cm 膨胀层），已拒绝')

        # Limit per-call delta from last safe pose, preserving coupled workspace & segment clearance
        if self._last_safe is not None and self.max_call_delta_rad > 0.0:
            limited = dict(pushed)
            clamped_any = False
            for name in movable_list:
                if name in limited and name in self._last_safe:
                    prev_v = self._last_safe[name]
                    delta_v = limited[name] - prev_v
                    if abs(delta_v) > self.max_call_delta_rad:
                        limited[name] = prev_v + math.copysign(self.max_call_delta_rad, delta_v)
                        clamped_any = True
            if clamped_any:
                if workspace is not None:
                    box_limits = {n: (limits[n][0], limits[n][1]) for n in limits}
                    limited = SelfCollisionPusher._project_coupled(
                        limited, self._last_safe, box_limits, dict.fromkeys(limited, math.inf), workspace
                    )
                if _sweep_ok(limited, accept_thresh):
                    pushed = limited

        if not dry_run:
            self._last_delta = {
                name: pushed[name] - requested[name]
                for name in movable_list
                if name in pushed and name in requested and abs(pushed[name] - requested[name]) > 1e-6
            } or None
            _commit_profile(pushed)
            self._last_safe = dict(pushed)
        return pushed, True, False
