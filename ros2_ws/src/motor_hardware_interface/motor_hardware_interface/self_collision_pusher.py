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
RECOVERY_WORSEN_TOL_M = 0.0015  # 1.5 mm non-worsening slack when escaping from <20mm (L1) buffer
RECOVERY_CONTACT_FLOOR_M = 0.001  # Never allow physical contact when starting >1mm clear
REQUIRED_COLLISION_MODELS = frozenset({'robot2'})


def _escape_recovery_floor(d_start: float) -> float:
    """Strict non-worsening clearance floor when live pose already sits inside the 20mm (L1) buffer."""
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
        view: _CollisionView | None = None,
    ) -> float:
        resolved_view = view if view is not None else self._resolve_view(
            self._present_joints(pose) if adaptive_subset else None,
            adaptive_subset=adaptive_subset,
        )
        return self.min_distance_for_q(
            self._dict_to_q(pose, require_full_state=require_full_state, view=resolved_view),
            view=resolved_view,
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
        view: _CollisionView | None = None,
    ) -> float:
        """Check minimum clearance along pose_a -> pose_b (and optionally independent-axis corners)."""
        if view is None:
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
        view: _CollisionView | None = None,
        min_half_dt_s: float = 0.0005,
        max_evals: int = 256,
    ) -> tuple[float, float]:
        """Return (certified_lower_bound, min_sampled_distance) over continuous rollout [0, D].

        Uses exact per-joint speed bound v_bound = max(|v0|, peak) and kinematic lever-arm R_j so
        |d(q(t)) - d(q(t_mid))| <= L_local * |t - t_mid| across every sub-interval [t_a, t_b].
        certified_lower_bound >= threshold_m ONLY when the ENTIRE continuous rollout [0, D]
        is mathematically certified >= threshold_m; otherwise certified_lower_bound < threshold_m.
        """
        if view is None:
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
        view: _CollisionView | None = None,
        min_half_dt_s: float = 0.0005,
        max_evals: int = 256,
    ) -> float:
        """Lipschitz-certified continuous rollout of PositionProfile(vmax, 2*vmax)."""
        lb, _ = self._min_profile_distance_certified_pair(
            start_pose, start_vel, target_pose, velocity_limits,
            threshold_m=threshold_m, require_full_state=require_full_state,
            adaptive_subset=adaptive_subset, view=view,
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
        view: _CollisionView | None = None,
    ) -> tuple[dict[str, float], bool, float]:
        """Push a pose out of the L2 inflation margin while respecting box & coupled limits.

        Returns (pushed_pose, converged_above_min_accept, final_min_distance_m).
        """
        if view is None:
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

    def ratchet_hold_sequence(
        self,
        positions: np.ndarray,
        joint_names: list[str],
        *,
        start: np.ndarray,
        base_pose: dict[str, float] | None = None,
        adaptive_subset: bool = False,
        min_margin_m: float = DEFAULT_L1_MARGIN_M,
        sample_hz: float = 200.0,
        allow_buffer_floor: bool = True,
        check_joints: Iterable[str] | None = None,
    ) -> tuple[np.ndarray, np.ndarray, float, float]:
        """Hold-last-safe ratchet: replace any waypoint whose certified linear segment from
        the last accepted waypoint dips below the strict non-worsening acceptance floor.

        When `start` is already inside `min_margin_m` (and `allow_buffer_floor=True`),
        the floor equals `d0` with zero downward slack so successive clamped trajectories
        cannot creep the safety margin down toward contact.

        Returns `(held_positions, held_mask, accept_floor, worst_d)`.
        """
        pos_arr = np.asarray(positions, dtype=np.float64)
        start_arr = np.asarray(start, dtype=np.float64).reshape(-1)
        n_pts = pos_arr.shape[0]
        held_mask = np.zeros(n_pts, dtype=bool)
        if n_pts == 0 or not self.geom_model.collisionPairs:
            return pos_arr.copy(), held_mask, float(min_margin_m), math.inf

        pose_for_view = dict(base_pose or {})
        for j, name in enumerate(joint_names):
            pose_for_view[name] = float(start_arr[j])
        present = self._present_joints(pose_for_view) if adaptive_subset else None
        view = self._resolve_view(present, adaptive_subset=adaptive_subset)
        if not view.geom_model.collisionPairs:
            return pos_arr.copy(), held_mask, float(min_margin_m), math.inf

        q_buf = self._dict_to_q(pose_for_view, view=view)
        q_cols = [self.joint_to_q.get(name, -1) for name in joint_names]
        active_joints = (
            frozenset(check_joints) if check_joints is not None else frozenset(joint_names)
        )
        moving_view, _ = self._resolve_moving_view(view, active_joints)
        if not moving_view.geom_model.collisionPairs:
            return pos_arr.copy(), held_mask, float(min_margin_m), math.inf

        pair_d_prev = self._eval_vec_pair_distances(start_arr, q_buf, q_cols, moving_view)
        d0 = float(np.min(pair_d_prev))
        can_use_buffer = bool(allow_buffer_floor) or (bool(base_pose) and d0 > RECOVERY_CONTACT_FLOOR_M)
        if d0 >= float(min_margin_m) - 3e-4 or not can_use_buffer:
            accept_floor = float(min_margin_m)
            verify_margin_m = float(min_margin_m)
        else:
            accept_floor = float(d0)
            verify_margin_m = float(d0) + 3e-4 - 1e-9

        pair_lever, lipschitz_ok = self._pair_lever_matrix(joint_names, moving_view)
        out = pos_arr.copy()
        prev = start_arr.copy()
        z = np.zeros(len(joint_names), dtype=np.float64)
        worst_d = d0

        for i in range(n_pts):
            cand = out[i]
            if float(np.max(np.abs(cand - prev))) <= 1e-12:
                continue
            ok_seg, d_seg, pair_d_end = self._verify_segment_with_view(
                prev, z, None, cand, z, None, 1.0,
                linear=True,
                view=moving_view,
                q_buf=q_buf,
                q_cols=q_cols,
                pair_lever=pair_lever,
                lipschitz_ok=lipschitz_ok,
                allow_escape_recovery=False,
                min_margin_m=verify_margin_m,
                sample_hz=sample_hz,
                pair_d_start_known=pair_d_prev,
            )
            if ok_seg:
                prev = cand.copy()
                pair_d_prev = pair_d_end
                if d_seg < worst_d:
                    worst_d = d_seg
            else:
                out[i] = prev
                held_mask[i] = True

        return out, held_mask, accept_floor, worst_d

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
        ignore_static: bool = False,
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
        if static_indices and not ignore_static:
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
        # if live pose already drifted inside the 20mm (L1) cushion (e.g. gravity droop while disabled).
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
        ignore_static: bool = False,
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
        if static_indices and not ignore_static:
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
        # as (p0, v0, tgt, rem, acc, dur_j, vmax_j), plus exact per-joint reachable state boxes
        # (p_lo, p_hi, v_lo, v_hi, tgt, t_commit_s, settle_dur_s) across mid-flight retargets.
        self._active_profile: dict[
            str, tuple[float, float, float, tuple[float, float, float], tuple[float, float, float], float, float]
        ] | None = None
        self._active_profile_dur: float = 0.0
        self._active_profile_t_s: float | None = None
        self._profile_ambiguous: bool = False
        self._reachable_box: dict[str, tuple[float, float, float, float, float, float | None, float]] = {}
        self._active_profile_floor: float = math.inf

    def reset(self) -> None:
        self._active = False
        self._last_safe = None
        self._last_delta = None
        self._active_profile = None
        self._active_profile_dur = 0.0
        self._active_profile_t_s = None
        self._profile_ambiguous = False
        self._reachable_box = {}
        self._active_profile_floor = math.inf

    @staticmethod
    def _profile_box_after_target(
        p_lo: float, p_hi: float, v_lo: float, v_hi: float, tgt: float, vmax: float
    ) -> tuple[float, float, float, float, float]:
        """Exact invariant reachable (p, v) box and max settling time from [p_lo,p_hi] x [v_lo,v_hi] to tgt."""
        amax = 2.0 * vmax
        s_lo = p_lo + (v_lo * abs(v_lo)) / (2.0 * amax)
        s_hi = p_hi + (v_hi * abs(v_hi)) / (2.0 * amax)
        q_lo = min(p_lo, tgt, s_lo)
        q_hi = max(p_hi, tgt, s_hi)
        v_abs_max = max(abs(v_lo), abs(v_hi))
        if tgt > s_lo + 1e-12:
            v_pos = min(
                vmax,
                math.sqrt(max(0.0, amax * max(0.0, tgt - p_lo) + 0.5 * v_abs_max * v_abs_max)),
            )
            vn_hi = max(v_hi, v_pos, 0.0)
        else:
            vn_hi = max(v_hi, 0.0)
        if tgt < s_hi - 1e-12:
            v_neg = -min(
                vmax,
                math.sqrt(max(0.0, amax * max(0.0, p_hi - tgt) + 0.5 * v_abs_max * v_abs_max)),
            )
            vn_lo = min(v_lo, v_neg, 0.0)
        else:
            vn_lo = min(v_lo, 0.0)
        t_brake = v_abs_max / amax
        d_brake = 0.5 * v_abs_max * v_abs_max / amax
        d_max = max(abs(tgt - p_lo), abs(tgt - p_hi)) + d_brake
        _, _, dur_zero = SelfCollisionPusher._position_profile_plan(0.0, 0.0, d_max, vmax)
        return q_lo, q_hi, vn_lo, vn_hi, t_brake + dur_zero

    @staticmethod
    def _single_profile_window_box(
        p0: float,
        v0: float,
        tgt: float,
        rem: tuple[float, float, float],
        acc: tuple[float, float, float],
        vmax: float,
        t_lo: float,
        t_hi: float,
    ) -> tuple[float, float, float, float]:
        """Exact window [p_lo, p_hi, v_lo, v_hi] over [t_lo, t_hi] of a single PositionProfile."""
        n_grid = 16
        t_a = max(0.0, t_lo)
        t_b = max(t_a, t_hi)
        step = (t_b - t_a) / n_grid if t_b > t_a else 0.0
        p_lo_g = math.inf
        p_hi_g = -math.inf
        v_lo_g = math.inf
        v_hi_g = -math.inf
        for k in range(n_grid + 1):
            pk, vk = SelfCollisionPusher._position_profile_eval_pv(p0, v0, tgt, rem, acc, t_a + step * k)
            if pk < p_lo_g:
                p_lo_g = pk
            if pk > p_hi_g:
                p_hi_g = pk
            if vk < v_lo_g:
                v_lo_g = vk
            if vk > v_hi_g:
                v_hi_g = vk
        p_slack = 0.5 * step * vmax
        v_slack = 0.5 * step * (2.0 * vmax)
        all_plo, all_phi, all_vlo, all_vhi, _ = FollowCollisionGuard._profile_box_after_target(
            p0, p0, v0, v0, tgt, vmax
        )
        return (
            max(all_plo, p_lo_g - p_slack),
            min(all_phi, p_hi_g + p_slack),
            max(all_vlo, v_lo_g - v_slack),
            min(all_vhi, v_hi_g + v_slack),
        )

    def _pruned_state(
        self, now_s: float | None
    ) -> tuple[
        dict[str, tuple[float, float, float, tuple[float, float, float], tuple[float, float, float], float, float]] | None,
        float,
        float | None,
        bool,
        dict[str, tuple[float, float, float, float, float, float | None, float]],
        float,
    ]:
        prof = self._active_profile
        prof_dur = self._active_profile_dur
        prof_t_s = self._active_profile_t_s
        ambig = self._profile_ambiguous
        box = dict(self._reachable_box)
        floor = self._active_profile_floor
        if now_s is not None:
            t_now = float(now_s)
            box = {
                name: entry
                for name, entry in box.items()
                if not (entry[5] is not None and (t_now - entry[5]) >= 0.55 + entry[6])
            }
            if prof is not None and prof_t_s is not None and (t_now - prof_t_s) - 0.55 >= prof_dur:
                prof = None
                prof_dur = 0.0
                prof_t_s = None
        if prof is None and not box:
            ambig = False
            floor = math.inf
        return prof, prof_dur, prof_t_s, ambig, box, floor

    def _prune_settled_box(self, now_s: float | None) -> None:
        (
            self._active_profile,
            self._active_profile_dur,
            self._active_profile_t_s,
            self._profile_ambiguous,
            self._reachable_box,
            self._active_profile_floor,
        ) = self._pruned_state(now_s)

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
                adaptive_subset=adaptive_subset, view=view,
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
                adaptive_subset=adaptive_subset, view=view,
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

    def _verify_reachable_box_certified(
        self,
        reachable_box: dict[str, tuple[float, float, float, float, float, float | None, float]],
        live_base: dict[str, float],
        candidate: dict[str, float],
        velocity_limits: dict[str, float] | None,
        threshold_m: float,
        require_full_state: bool,
        *,
        view: _CollisionView,
        movable_set: frozenset[str] | None = None,
        cmd_pos: dict[str, float] | None = None,
        max_evals: int = 256,
        min_cart_half_m: float = 0.0005,
    ) -> float:
        """Lipschitz branch-and-bound over the exact multi-retarget reachable joint box."""
        if not view.geom_model.collisionPairs:
            return math.inf
        vmax_map = velocity_limits or {}
        box_joints: list[str] = []
        lo_list: list[float] = []
        hi_list: list[float] = []
        for name in self.pusher.joint_to_q:
            vmax_j = float(vmax_map.get(name, 1.0))
            if not math.isfinite(vmax_j) or vmax_j <= 0.0:
                vmax_j = 1.0
            if name in reachable_box:
                p_lo, p_hi, v_lo, v_hi, _prev_tgt, _tc, _sd = reachable_box[name]
                p_tgt = float(candidate.get(name, p_lo))
                q_lo, q_hi, _, _, _ = self._profile_box_after_target(
                    p_lo, p_hi, v_lo, v_hi, p_tgt, vmax_j
                )
            elif self._last_safe is not None and name in self._last_safe:
                p_prev = float(self._last_safe[name])
                p_tgt = float(candidate.get(name, p_prev))
                if abs(p_tgt - p_prev) <= 1e-6:
                    continue
                if cmd_pos is not None and name in cmd_pos:
                    q_lo = min(float(cmd_pos[name]), p_prev, p_tgt)
                    q_hi = max(float(cmd_pos[name]), p_prev, p_tgt)
                else:
                    q_lo = min(p_prev, p_tgt)
                    q_hi = max(p_prev, p_tgt)
            elif movable_set is not None and name not in movable_set:
                p_ref = float(cmd_pos[name]) if (cmd_pos is not None and name in cmd_pos) else float(live_base.get(name, 0.0))
                p_tgt = float(candidate.get(name, p_ref))
                tol = 1e-5 if (cmd_pos is not None and name in cmd_pos) else 0.02
                if abs(p_tgt - p_ref) <= tol:
                    continue
                q_lo = min(p_ref, p_tgt)
                q_hi = max(p_ref, p_tgt)
            else:
                if cmd_pos is not None and name in cmd_pos:
                    p_refs = [float(cmd_pos[name])]
                else:
                    p_refs = [float(live_base.get(name, 0.0))]
                p_tgt = float(candidate.get(name, p_refs[0]))
                q_lo = min(*p_refs, p_tgt)
                q_hi = max(*p_refs, p_tgt)
            if q_hi - q_lo > 1e-9:
                box_joints.append(name)
                lo_list.append(q_lo)
                hi_list.append(q_hi)

        if not box_joints:
            return self.pusher.min_distance(
                candidate, require_full_state=require_full_state, view=view
            )

        box_view, _ = self.pusher._resolve_moving_view(view, frozenset(box_joints))
        if not box_view.geom_model.collisionPairs:
            return math.inf

        q_buf = self.pusher._dict_to_q(
            live_base, require_full_state=require_full_state, view=box_view
        )
        q_cols = [self.pusher.joint_to_q[n] for n in box_joints]
        pair_lever, lipschitz_ok = self.pusher._pair_lever_matrix(box_joints, box_view)
        if not lipschitz_ok:
            return -math.inf

        max_lever = np.max(pair_lever, axis=0)
        lo_arr = np.asarray(lo_list, dtype=np.float64)
        hi_arr = np.asarray(hi_list, dtype=np.float64)
        best_lb = math.inf
        evals = 0
        stack: list[tuple[np.ndarray, np.ndarray]] = [(lo_arr, hi_arr)]
        while stack:
            b_lo, b_hi = stack.pop()
            mid = 0.5 * (b_lo + b_hi)
            half = 0.5 * (b_hi - b_lo)
            pair_d = self.pusher._eval_vec_pair_distances(mid, q_buf, q_cols, box_view)
            evals += 1
            d_mid = float(np.min(pair_d))
            if d_mid < threshold_m:
                return d_mid
            d_lb = float(np.min(pair_d - (pair_lever @ half)))
            if d_lb >= threshold_m:
                if d_lb < best_lb:
                    best_lb = d_lb
                continue
            cart_half = half * max_lever
            split_ax = int(np.argmax(cart_half))
            if float(cart_half[split_ax]) <= min_cart_half_m or evals >= max_evals:
                return min(best_lb, d_lb)
            lo_r = b_lo.copy()
            hi_l = b_hi.copy()
            lo_r[split_ax] = mid[split_ax]
            hi_l[split_ax] = mid[split_ax]
            stack.append((lo_r, b_hi))
            stack.append((b_lo, hi_l))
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
        controller_state: dict[str, Any] | None = None,
    ) -> tuple[dict[str, float], bool, bool]:
        """Filter a continuous follow target through the elastic self-collision cushion.

        Tracks JointFollowController's internal per-axis PositionProfile(vmax, 2*vmax) commanded (P, V)
        across retargets: anchors to live RT command_state feedback when available, falls back to exact
        1D time branch-and-bound / per-joint reachable-box branch-and-bound, and scopes collision views
        strictly to actively moving joints so static encoder sag never pulls in unrelated body pairs.
        """
        movable_list = list(movable_joints)
        movable_set = frozenset(movable_list)
        refs = [p for p in (measured_pose, self._last_safe) if p is not None]
        live_base = measured_pose if measured_pose is not None else requested
        cmd_pos: dict[str, float] | None = None
        cmd_vel: dict[str, float] | None = None
        cmd_synced = False
        cmd_age_s = 0.05
        if controller_state:
            raw_cp = controller_state.get('position')
            raw_cv = controller_state.get('velocity')
            if isinstance(raw_cp, dict) and raw_cp:
                cmd_pos = raw_cp
            if isinstance(raw_cv, dict) and raw_cv:
                cmd_vel = raw_cv
            cmd_synced = bool(controller_state.get('synced', False)) and cmd_pos is not None and cmd_vel is not None
            raw_stamp = controller_state.get('stamp_s')
            if now_s is not None and isinstance(raw_stamp, (int, float)) and math.isfinite(raw_stamp):
                cmd_age_s = max(0.02, min(0.15, float(now_s) - float(raw_stamp) + 0.03))

        if dry_run:
            (
                active_profile,
                active_profile_dur,
                active_profile_t_s,
                profile_ambiguous,
                active_reachable_box,
                active_profile_floor,
            ) = self._pruned_state(now_s)
        else:
            self._prune_settled_box(now_s)
            active_profile = self._active_profile
            active_profile_dur = self._active_profile_dur
            active_profile_t_s = self._active_profile_t_s
            profile_ambiguous = self._profile_ambiguous
            active_reachable_box = self._reachable_box
            active_profile_floor = self._active_profile_floor

        # When JointFollowController's live ~/command_state confirms it has already applied our
        # last published target, re-anchor the in-flight reachable box to exact RT (cmd_pos, cmd_vel)
        # instead of carrying stale multi-retarget ambiguity or blind 0.55s uncertainty windows.
        if cmd_synced and active_reachable_box:
            vmax_sync = velocity_limits or {}
            tightened: dict[str, tuple[float, float, float, float, float, float | None, float]] = {}
            for jname, entry in active_reachable_box.items():
                if jname in cmd_pos and jname in cmd_vel:
                    cp = float(cmd_pos[jname])
                    cv = float(cmd_vel[jname])
                    prev_tgt = entry[4]
                    if abs(cv) <= 1e-4 and abs(cp - prev_tgt) <= 1e-4:
                        continue
                    vmax_j = float(vmax_sync.get(jname, 1.0))
                    if not math.isfinite(vmax_j) or vmax_j <= 0.0:
                        vmax_j = 1.0
                    amax_j = 2.0 * vmax_j
                    p_slack = min(vmax_j * cmd_age_s, abs(prev_tgt - cp) + 0.5 * amax_j * cmd_age_s * cmd_age_s)
                    v_slack = min(vmax_j, amax_j * cmd_age_s)
                    w_plo = cp - p_slack
                    w_phi = cp + p_slack
                    w_vlo = max(-vmax_j, cv - v_slack)
                    w_vhi = min(vmax_j, cv + v_slack)
                    q_lo, q_hi, vn_lo, vn_hi, sd = self._profile_box_after_target(
                        w_plo, w_phi, w_vlo, w_vhi, prev_tgt, vmax_j
                    )
                    tightened[jname] = (q_lo, q_hi, vn_lo, vn_hi, prev_tgt, entry[5], min(entry[6], sd))
                else:
                    tightened[jname] = entry
            active_reachable_box = tightened
            if not active_reachable_box:
                active_profile = None
                active_profile_dur = 0.0
                active_profile_t_s = None
                profile_ambiguous = False
                active_profile_floor = math.inf
            if not dry_run:
                self._reachable_box = active_reachable_box
                if not active_reachable_box:
                    self._active_profile = None
                    self._active_profile_dur = 0.0
                    self._active_profile_t_s = None
                    self._profile_ambiguous = False
                    self._active_profile_floor = math.inf

        if adaptive_subset:
            present = self.pusher._present_joints(live_base) & self.pusher._present_joints(requested)
            if self._last_safe is not None:
                present = present & self.pusher._present_joints(self._last_safe)
            base_view = self.pusher._resolve_view(present, adaptive_subset=True)
        else:
            base_view = self.pusher._full_view

        if require_full_state:
            self.pusher._dict_to_q(live_base, require_full_state=True, view=base_view)

        # Exact reachable timing interval [t_lo, t_hi] of the currently executing single PositionProfile
        # under JointFollowController's [-50ms, +500ms] stamp acceptance window (both prev & next targets).
        nom_cmd_state: tuple[dict[str, float], dict[str, float]] | None = None
        inflight_window: tuple[float, float, float | None] | None = None
        if active_profile is not None:
            dur = active_profile_dur
            if now_s is not None and active_profile_t_s is not None:
                t_nom = max(0.0, float(now_s) - active_profile_t_s)
                nom_cmd_state = self._eval_active_profile_state(t_nom, live_base)
                t_lo = max(0.0, min(dur, t_nom - 0.55))
                t_hi = max(0.0, min(dur, t_nom + 0.55))
                inflight_window = (t_lo, t_hi, min(t_nom, dur))
            else:
                inflight_window = (0.0, dur, None)

        def _view_and_moving(cand: dict[str, float]) -> tuple[_CollisionView, frozenset[str]]:
            if not movable_list and not active_reachable_box and active_profile is None:
                return base_view, frozenset()
            t_lo_chk = inflight_window[0] if inflight_window is not None else 0.0
            moving: set[str] = set()
            for j in self.pusher.joint_to_q:
                if self._last_safe is not None:
                    # Once initialized, a joint is moving only if its commanded setpoint changed,
                    # it is in flight, or it has real velocity (ignore static encoder sag even for
                    # previously-commanded joints still in movable_set).
                    if abs(cand.get(j, 0.0) - self._last_safe.get(j, 0.0)) > 1e-5:
                        moving.add(j)
                        continue
                elif j in movable_set:
                    if abs(cand.get(j, live_base.get(j, 0.0)) - live_base.get(j, 0.0)) > 1e-5:
                        moving.add(j)
                        continue
                else:
                    ref_v = float(cmd_pos[j]) if (cmd_pos is not None and j in cmd_pos) else float(live_base.get(j, 0.0))
                    tol_v = 1e-5 if (cmd_pos is not None and j in cmd_pos) else 0.02
                    if abs(cand.get(j, ref_v) - ref_v) > tol_v:
                        moving.add(j)
                        continue
                if j in active_reachable_box:
                    moving.add(j)
                    continue
                if active_profile is not None and j in active_profile and active_profile[j][5] > t_lo_chk:
                    moving.add(j)
                    continue
                if (
                    cmd_vel is not None
                    and j in cmd_vel
                    and math.isfinite(cmd_vel[j])
                    and abs(float(cmd_vel[j])) > 1e-3
                ):
                    moving.add(j)
                    continue
                if (
                    measured_vel is not None
                    and j in measured_vel
                    and math.isfinite(measured_vel[j])
                    and abs(float(measured_vel[j])) > 0.05
                ):
                    moving.add(j)
            if not moving:
                moving = {n for n in movable_list if n in self.pusher.joint_to_q}
            if not moving:
                return base_view, frozenset()
            if adaptive_subset:
                cand_present = self.pusher._present_joints(live_base) & self.pusher._present_joints(cand)
                cand_base = self.pusher._resolve_view(cand_present, adaptive_subset=True)
            else:
                cand_base = base_view
            moving_frozen = frozenset(moving)
            mv, _ = self.pusher._resolve_moving_view(cand_base, moving_frozen)
            return mv, moving_frozen

        def _view_for_candidate(cand: dict[str, float]) -> _CollisionView:
            return _view_and_moving(cand)[0]

        def _pin_stationary(pose: dict[str, float], moving_set: frozenset[str]) -> dict[str, float]:
            if not moving_set:
                return pose
            pinned = dict(live_base)
            for j in moving_set:
                if j in pose:
                    pinned[j] = pose[j]
            return pinned

        def _commit_profile(safe_pose: dict[str, float], commit_floor: float) -> None:
            # Resending the exact same target is a no-op in PositionProfile: keep the original
            # in-flight profile & box intact so a late-arriving Call #1 can never be erased!
            if (
                (self._active_profile is not None or self._reachable_box)
                and self._last_safe is not None
                and all(
                    abs(safe_pose.get(n, 0.0) - self._last_safe.get(n, 0.0)) <= 1e-6
                    for n in self.pusher.joint_to_q
                    if n in safe_pose or n in self._last_safe
                )
            ):
                return

            t_now = float(now_s) if now_s is not None else None
            vmax_map = velocity_limits or {}

            # Case A: Starting from settled state (or RT command_state is synced & settled/known)
            if not self._profile_ambiguous and self._active_profile is None and not self._reachable_box:
                start_p: dict[str, float] = {}
                for name in self.pusher.joint_to_q:
                    if name not in safe_pose:
                        continue
                    if cmd_pos is not None and name in cmd_pos:
                        start_p[name] = float(cmd_pos[name])
                    elif self._last_safe is not None and name in self._last_safe:
                        start_p[name] = float(self._last_safe[name])
                    elif name in movable_set or not movable_set:
                        start_p[name] = float(live_base.get(name, safe_pose[name]))
                    else:
                        # Uncommanded joint without command_state: only launch profile if requested delta exceeds static encoder sag.
                        lv = float(live_base.get(name, safe_pose[name]))
                        start_p[name] = lv if abs(float(safe_pose[name]) - lv) > 0.02 else float(safe_pose[name])
                start_v = cmd_vel if cmd_synced else None
                prof, dur = self._build_active_profile(start_p, start_v, safe_pose, velocity_limits)
                init_box: dict[str, tuple[float, float, float, float, float, float | None, float]] = {}
                for name, (p0, v0, tgt, _rem, _acc, dur_j, vmax_j) in prof.items():
                    if dur_j <= 1e-9:
                        continue
                    q_lo, q_hi, vn_lo, vn_hi, _ = self._profile_box_after_target(
                        p0, p0, v0, v0, tgt, vmax_j
                    )
                    init_box[name] = (q_lo, q_hi, vn_lo, vn_hi, tgt, t_now, dur_j)
                self._active_profile = prof
                self._active_profile_dur = dur
                self._active_profile_t_s = t_now
                self._profile_ambiguous = False
                self._reachable_box = init_box
                self._active_profile_floor = commit_floor
                return

            # Case B: Retargeting while in flight -> propagate exact per-joint reachable boxes
            new_box: dict[str, tuple[float, float, float, float, float, float | None, float]] = {}
            t_lo_w = inflight_window[0] if inflight_window is not None else 0.0
            t_hi_w = inflight_window[1] if inflight_window is not None else 0.0
            for name in self.pusher.joint_to_q:
                if name not in safe_pose:
                    continue
                tgt_new = float(safe_pose[name])
                vmax_j = float(vmax_map.get(name, 1.0))
                if not math.isfinite(vmax_j) or vmax_j <= 0.0:
                    vmax_j = 1.0

                if cmd_synced and name in cmd_pos and name in cmd_vel:
                    cp = float(cmd_pos[name])
                    cv = float(cmd_vel[name])
                    if abs(tgt_new - cp) <= 1e-6 and abs(cv) <= 1e-4:
                        continue
                    amax_j = 2.0 * vmax_j
                    p_slack = min(vmax_j * cmd_age_s, abs(tgt_new - cp) + 0.5 * amax_j * cmd_age_s * cmd_age_s)
                    v_slack = min(vmax_j, amax_j * cmd_age_s)
                    q_lo, q_hi, vn_lo, vn_hi, sd = self._profile_box_after_target(
                        cp - p_slack, cp + p_slack,
                        max(-vmax_j, cv - v_slack), min(vmax_j, cv + v_slack),
                        tgt_new, vmax_j,
                    )
                    new_box[name] = (q_lo, q_hi, vn_lo, vn_hi, tgt_new, t_now, sd)
                elif not self._profile_ambiguous and self._active_profile is not None and name in self._active_profile:
                    p0, v0, prev_tgt, rem, acc, dur_j, prof_vmax = self._active_profile[name]
                    if dur_j <= 1e-9 or (inflight_window is not None and t_lo_w >= dur_j):
                        if abs(tgt_new - prev_tgt) > 1e-9:
                            q_lo, q_hi, vn_lo, vn_hi, sd = self._profile_box_after_target(
                                prev_tgt, prev_tgt, 0.0, 0.0, tgt_new, vmax_j
                            )
                            new_box[name] = (q_lo, q_hi, vn_lo, vn_hi, tgt_new, t_now, sd)
                    else:
                        w_lo_t = min(t_lo_w, dur_j)
                        w_hi_t = min(t_hi_w, dur_j) if inflight_window is not None else dur_j
                        w_plo, w_phi, w_vlo, w_vhi = self._single_profile_window_box(
                            p0, v0, prev_tgt, rem, acc, prof_vmax, w_lo_t, w_hi_t
                        )
                        if abs(tgt_new - prev_tgt) <= 1e-6:
                            q_lo, q_hi, vn_lo, vn_hi, sd = self._profile_box_after_target(
                                w_plo, w_phi, w_vlo, w_vhi, prev_tgt, vmax_j
                            )
                            tc_keep = self._active_profile_t_s
                            new_box[name] = (q_lo, q_hi, vn_lo, vn_hi, prev_tgt, tc_keep, max(dur_j, sd))
                        else:
                            q_lo, q_hi, vn_lo, vn_hi, sd = self._profile_box_after_target(
                                w_plo, w_phi, w_vlo, w_vhi, tgt_new, vmax_j
                            )
                            new_box[name] = (q_lo, q_hi, vn_lo, vn_hi, tgt_new, t_now, sd)
                elif name in self._reachable_box:
                    p_lo, p_hi, v_lo, v_hi, prev_tgt, prev_tc, prev_sd = self._reachable_box[name]
                    if abs(tgt_new - prev_tgt) <= 1e-6:
                        new_box[name] = (p_lo, p_hi, v_lo, v_hi, prev_tgt, prev_tc, prev_sd)
                    else:
                        q_lo, q_hi, vn_lo, vn_hi, sd = self._profile_box_after_target(
                            p_lo, p_hi, v_lo, v_hi, tgt_new, vmax_j
                        )
                        new_box[name] = (q_lo, q_hi, vn_lo, vn_hi, tgt_new, t_now, sd)
                else:
                    if self._last_safe is not None and name in self._last_safe:
                        p_cur = float(self._last_safe[name])
                    elif name in movable_set or not movable_set:
                        p_cur = float(live_base.get(name, tgt_new))
                    else:
                        p_cur = tgt_new
                    if abs(tgt_new - p_cur) > 1e-9:
                        q_lo, q_hi, vn_lo, vn_hi, sd = self._profile_box_after_target(
                            p_cur, p_cur, 0.0, 0.0, tgt_new, vmax_j
                        )
                        new_box[name] = (q_lo, q_hi, vn_lo, vn_hi, tgt_new, t_now, sd)

            self._active_profile = None
            self._active_profile_dur = 0.0
            self._active_profile_t_s = t_now
            self._profile_ambiguous = True
            self._reachable_box = new_box
            self._active_profile_floor = min(self._active_profile_floor, commit_floor)

        req_view = _view_for_candidate(requested)
        accept_thresh = self.l1_margin_m - 3e-4
        d_meas = (
            self.pusher.min_distance(
                measured_pose, require_full_state=require_full_state,
                adaptive_subset=adaptive_subset, view=req_view,
            )
            if measured_pose is not None else math.inf
        )
        in_recovery = d_meas < accept_thresh
        recovery_floor = _escape_recovery_floor(d_meas) if in_recovery else accept_thresh
        commit_floor = recovery_floor if in_recovery else math.inf

        def _check_inflight(
            cand: dict[str, float],
            win_thresh: float,
            cand_view: _CollisionView,
        ) -> bool:
            eff_win_thresh = min(win_thresh, active_profile_floor)
            if active_profile is not None and not profile_ambiguous and inflight_window is not None:
                t_lo_w, t_hi_w, t_nom_w = inflight_window
                d_win = self._verify_inflight_window_certified(
                    min(t_lo_w, active_profile_dur),
                    min(t_hi_w, active_profile_dur),
                    t_nom_w, live_base, cand, velocity_limits,
                    eff_win_thresh, require_full_state,
                    adaptive_subset=adaptive_subset, view=cand_view,
                )
                return d_win >= eff_win_thresh
            if active_reachable_box:
                d_box = self._verify_reachable_box_certified(
                    active_reachable_box, live_base, cand, velocity_limits,
                    eff_win_thresh, require_full_state, view=cand_view,
                    movable_set=movable_set if movable_list else None,
                    cmd_pos=cmd_pos,
                )
                return d_box >= eff_win_thresh
            return True

        def _sweep_ok(candidate: dict[str, float], endpoint_thresh: float) -> bool:
            cand_view, cand_moving = _view_and_moving(candidate)
            cand_sw = _pin_stationary(candidate, cand_moving)
            if (
                self.pusher.min_distance(
                    cand_sw, require_full_state=require_full_state,
                    adaptive_subset=adaptive_subset, view=cand_view,
                )
                < endpoint_thresh
            ):
                return False
            for ref in refs:
                ref_sw = _pin_stationary(ref, cand_moving)
                seg_thresh = recovery_floor if (in_recovery and ref is measured_pose) else endpoint_thresh
                if (
                    self.pusher.min_linear_segment_distance(
                        ref_sw, cand_sw, samples=8,
                        require_full_state=require_full_state,
                        adaptive_subset=adaptive_subset,
                        check_axis_corners=True,
                        view=cand_view,
                    )
                    < seg_thresh
                ):
                    return False
                if (
                    self.pusher.min_profile_distance_certified(
                        ref_sw, None, cand_sw, velocity_limits,
                        threshold_m=seg_thresh, require_full_state=require_full_state,
                        adaptive_subset=adaptive_subset, view=cand_view,
                    )
                    < seg_thresh
                ):
                    return False
            if measured_pose is not None and measured_vel:
                meas_sw = _pin_stationary(measured_pose, cand_moving)
                vel_sw = (
                    {j: measured_vel[j] for j in cand_moving if j in measured_vel}
                    if cand_moving else measured_vel
                )
                vel_thresh = recovery_floor if in_recovery else endpoint_thresh
                if vel_sw and (
                    self.pusher.min_profile_distance_certified(
                        meas_sw, vel_sw, cand_sw, velocity_limits,
                        threshold_m=vel_thresh, require_full_state=require_full_state,
                        adaptive_subset=adaptive_subset, view=cand_view,
                    )
                    < vel_thresh
                ):
                    return False
            win_thresh = recovery_floor if in_recovery else endpoint_thresh
            if not _check_inflight(cand_sw, win_thresh, cand_view):
                return False
            return True

        req_d = self.pusher.min_distance(
            requested, require_full_state=require_full_state,
            adaptive_subset=adaptive_subset, view=req_view,
        )

        if not self._active:
            if req_d >= self.l2_margin_m and _sweep_ok(requested, self.l2_margin_m):
                safe_req = dict(requested)
                if not dry_run:
                    _commit_profile(safe_req, commit_floor)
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
                    _commit_profile(safe_req, commit_floor)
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
            view=req_view,
        )
        # Verify BOTH measured_pose -> pushed, last_safe -> pushed, and full reachable in-flight state!
        if ok and (refs or active_profile is not None or active_reachable_box):
            if not _sweep_ok(pushed, accept_thresh):
                ok = False

        # When live robot posture already drifted inside the buffer (e.g. gravity droop while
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
                if ok_rec and (
                    not (refs or active_profile is not None or active_reachable_box)
                    or _sweep_ok(pushed_rec, accept_thresh)
                ):
                    pushed = pushed_rec
                    ok = True
                    movable_list = rec_list

        if not ok:
            movable_set = set(movable_list)
            # 1) When starting inside buffer (in_recovery, even if conservative primitive URDF
            #    reports <= 1mm overlap), accept any strictly clearance-improving push that
            #    never dips below recovery_floor along the path.
            if in_recovery:
                rec_cands = [requested, pushed]
                if recovery_joints is not None and 'pushed_rec' in locals():
                    rec_cands.append(pushed_rec)
                best_imp = None
                best_imp_d = d_meas + 1e-4
                imp_thresh = min(accept_thresh, recovery_floor)
                for cand_imp in rec_cands:
                    imp_view = _view_for_candidate(cand_imp)
                    d_imp = self.pusher.min_distance(
                        cand_imp, require_full_state=require_full_state,
                        adaptive_subset=adaptive_subset, view=imp_view,
                    )
                    if d_imp > best_imp_d and _sweep_ok(cand_imp, imp_thresh):
                        best_imp = cand_imp
                        best_imp_d = d_imp
                if best_imp is not None:
                    pushed = best_imp
                    ok = True

        if not ok:
            movable_set = set(movable_list)
            hold_pose: dict[str, float] | None = None
            hold_ok = False
            if self._last_safe is not None:
                # Re-verify holding _last_safe merged with live uncontrolled joints is safe from measured_pose
                hold_pose = dict(self._last_safe)
                if measured_pose is not None:
                    for k, v in measured_pose.items():
                        if k not in movable_set:
                            hold_pose[k] = v
                hold_view = _view_for_candidate(hold_pose)
                hold_seg_thresh = recovery_floor if in_recovery else accept_thresh
                hold_ok = (
                    self.pusher.min_distance(
                        hold_pose, require_full_state=require_full_state,
                        adaptive_subset=adaptive_subset, view=hold_view,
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
                            view=hold_view,
                        ) >= hold_seg_thresh
                        and self.pusher.min_profile_distance_certified(
                            measured_pose, measured_vel, hold_pose, velocity_limits,
                            threshold_m=hold_seg_thresh, require_full_state=require_full_state,
                            adaptive_subset=adaptive_subset, view=hold_view,
                        ) >= hold_seg_thresh
                        and self.pusher.min_profile_distance_certified(
                            measured_pose, None, hold_pose, velocity_limits,
                            threshold_m=hold_seg_thresh, require_full_state=require_full_state,
                            adaptive_subset=adaptive_subset, view=hold_view,
                        ) >= hold_seg_thresh
                    )
                if hold_ok:
                    hold_ok = _check_inflight(hold_pose, hold_seg_thresh, hold_view)

                if hold_ok:
                    return hold_pose, True, True

            # 2) Build a box-clipped measured hold candidate whenever measured_pose is available
            hold_meas: dict[str, float] | None = None
            hold_meas_ok = False
            if measured_pose is not None:
                hm = dict(measured_pose)
                for name in movable_list:
                    if name in hm and name in limits:
                        lo_j, hi_j = limits[name]
                        hm[name] = float(np.clip(hm[name], lo_j, hi_j))
                if workspace is not None:
                    box_limits = {n: (limits[n][0], limits[n][1]) for n in limits}
                    hm = SelfCollisionPusher._project_coupled(
                        hm, measured_pose, box_limits, dict.fromkeys(hm, math.inf), workspace
                    )
                hm_view = _view_for_candidate(hm)
                d_hm = self.pusher.min_distance(
                    hm, require_full_state=require_full_state,
                    adaptive_subset=adaptive_subset, view=hm_view,
                )
                # Non-worsening floor for holding measured_pose: allow <= 1mm box-compliance nudge
                # and use recovery_floor (1.5mm braking slack) for measured_vel/inflight checks so
                # tiny real-encoder velocity noise (~0.005 rad/s) never rejects a stationary hold.
                if d_meas >= accept_thresh:
                    hm_thresh = accept_thresh
                    hm_ok = d_hm >= accept_thresh
                elif (d_meas - d_hm) <= 0.001:
                    hm_thresh = min(recovery_floor, d_hm - 0.0015)
                    hm_ok = True
                else:
                    hm_thresh = accept_thresh
                    hm_ok = False
                if hm_ok and measured_vel:
                    hm_ok = (
                        self.pusher.min_profile_distance_certified(
                            measured_pose, measured_vel, hm, velocity_limits,
                            threshold_m=hm_thresh, require_full_state=require_full_state,
                            adaptive_subset=adaptive_subset, view=hm_view,
                        ) >= hm_thresh
                    )
                if hm_ok:
                    hm_ok = _check_inflight(hm, hm_thresh, hm_view)
                if hm_ok:
                    hold_meas = hm
                    hold_meas_ok = True

            # 3) Bisect along hold_meas -> requested (movable joints only) to clamp smoothly at the wall
            if (
                hold_meas_ok
                and hold_meas is not None
                and movable_list
                and all(
                    abs(requested.get(k, hold_meas[k]) - hold_meas[k]) <= 1e-6
                    for k in hold_meas
                    if k not in movable_set and k in requested
                )
            ):
                bisect_thresh = accept_thresh if not in_recovery else min(accept_thresh, d_meas - 1e-6)
                lo_a, hi_a = 0.0, 1.0
                best_bisect: dict[str, float] | None = None
                box_limits = {n: (limits[n][0], limits[n][1]) for n in limits}
                inf_step = dict.fromkeys(hold_meas, math.inf)
                for _ in range(6):
                    mid_a = 0.5 * (lo_a + hi_a)
                    cand_b = dict(hold_meas)
                    for name in movable_list:
                        if name in hold_meas and name in requested:
                            v_b = hold_meas[name] + mid_a * (requested[name] - hold_meas[name])
                            if name in limits:
                                v_b = float(np.clip(v_b, limits[name][0], limits[name][1]))
                            cand_b[name] = v_b
                    if workspace is not None:
                        cand_b = SelfCollisionPusher._project_coupled(
                            cand_b, hold_meas, box_limits, inf_step, workspace
                        )
                    if _sweep_ok(cand_b, bisect_thresh):
                        best_bisect = cand_b
                        lo_a = mid_a
                    else:
                        hi_a = mid_a
                if best_bisect is not None and any(
                    abs(best_bisect.get(n, 0.0) - hold_meas.get(n, 0.0)) > 1e-5 for n in movable_list
                ):
                    pushed = best_bisect
                    ok = True

            if not ok:
                if hold_meas_ok and hold_meas is not None:
                    if not dry_run and self._last_safe is None and d_meas >= accept_thresh:
                        _commit_profile(hold_meas, commit_floor)
                        self._last_safe = dict(hold_meas)
                    return hold_meas, True, True
                raise ValueError(
                    f'连续跟随目标存在自碰撞风险且无法推离（低于 {self.l1_margin_m * 1000.0:.0f}mm 膨胀层），已拒绝'
                )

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
            _commit_profile(pushed, commit_floor)
            self._last_safe = dict(pushed)
        return pushed, True, False
