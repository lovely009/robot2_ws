"""Layer 2 whole-body elastic self-collision soft position push-out (Pinocchio + coal).

Complements the 200 Hz C++ RT repulsive torque field (L1, 20 mm margin) by gently pushing
commanded BVH playback trajectories and continuous follow targets outside a wider L2
inflation margin (default 25 mm), preventing MIT position springs from fighting L1 torque.
"""
from __future__ import annotations

import ctypes
import math
from pathlib import Path
import time
from typing import Any, Iterable

import numpy as np
import pinocchio as pin
from scipy.ndimage import gaussian_filter1d

_C_DBL_P = ctypes.POINTER(ctypes.c_double)
_C_I32_P = ctypes.POINTER(ctypes.c_int32)
_C_U8_P = ctypes.POINTER(ctypes.c_uint8)
_C_I8_P = ctypes.POINTER(ctypes.c_int8)
_NATIVE_ABI_VERSION = 2
_NATIVE_LIB_LOADED = False
_NATIVE_LIB: ctypes.CDLL | None = None


def _load_follow_collision_native() -> ctypes.CDLL | None:
    """Lazy-load libfollow_collision_native.so (pure C ABI Pinocchio+coal accelerator)."""
    global _NATIVE_LIB_LOADED, _NATIVE_LIB
    if _NATIVE_LIB_LOADED:
        return _NATIVE_LIB
    _NATIVE_LIB_LOADED = True
    candidates: list[Path] = []
    try:
        from ament_index_python.packages import get_package_prefix
        candidates.append(Path(get_package_prefix('motor_hardware_interface')) / 'lib' / 'libfollow_collision_native.so')
    except Exception:
        pass
    here = Path(__file__).resolve()
    for parent in here.parents:
        for rel in (
            'lib/libfollow_collision_native.so',
            'install/motor_hardware_interface/lib/libfollow_collision_native.so',
            'build/motor_hardware_interface/libfollow_collision_native.so',
        ):
            p = parent / rel
            if p.is_file():
                candidates.append(p)
    def _try_open_and_check_abi(target: str) -> ctypes.CDLL | None:
        try:
            cand = ctypes.CDLL(target)
        except OSError:
            return None
        abi_fn = getattr(cand, 'fc_abi_version', None)
        if abi_fn is None:
            return None
        abi_fn.argtypes = []
        abi_fn.restype = ctypes.c_int
        try:
            if int(abi_fn()) != _NATIVE_ABI_VERSION:
                return None
        except Exception:
            return None
        return cand

    lib: ctypes.CDLL | None = None
    for path in candidates:
        if not path.is_file():
            continue
        lib = _try_open_and_check_abi(str(path))
        if lib is not None:
            break
    if lib is None:
        lib = _try_open_and_check_abi('libfollow_collision_native.so')
    if lib is None:
        return None

    lib.fc_create.argtypes = [
        ctypes.c_char_p, ctypes.c_char_p, _C_I32_P, _C_I32_P, ctypes.c_int, _C_DBL_P, ctypes.c_int,
    ]
    lib.fc_create.restype = ctypes.c_void_p
    lib.fc_destroy.argtypes = [ctypes.c_void_p]
    lib.fc_destroy.restype = None
    lib.fc_model_nq.argtypes = [ctypes.c_void_p]
    lib.fc_model_nq.restype = ctypes.c_int
    lib.fc_model_ngeoms.argtypes = [ctypes.c_void_p]
    lib.fc_model_ngeoms.restype = ctypes.c_int

    lib.fc_min_profile_distance_certified_pair.argtypes = [
        ctypes.c_void_p,
        _C_DBL_P, _C_DBL_P, _C_DBL_P, _C_DBL_P, _C_DBL_P, _C_DBL_P,
        ctypes.c_int, _C_I32_P, ctypes.c_int, _C_U8_P, ctypes.c_int, _C_DBL_P,
        ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_int,
        _C_DBL_P, _C_DBL_P,
    ]
    lib.fc_min_profile_distance_certified_pair.restype = ctypes.c_int

    lib.fc_verify_rt_envelope_certified.argtypes = [
        ctypes.c_void_p,
        ctypes.c_double,
        _C_DBL_P, _C_DBL_P, _C_DBL_P, _C_U8_P,
        _C_DBL_P, _C_DBL_P, _C_I8_P, _C_DBL_P, _C_DBL_P,
        _C_I32_P, ctypes.c_int, _C_U8_P, ctypes.c_int,
        ctypes.c_double, ctypes.c_double,
        ctypes.c_double, ctypes.c_int, ctypes.c_double, ctypes.c_int,
        _C_DBL_P,
    ]
    lib.fc_verify_rt_envelope_certified.restype = ctypes.c_int

    lib.fc_min_linear_segment_distance.argtypes = [
        ctypes.c_void_p,
        _C_DBL_P, _C_DBL_P, _C_I32_P, ctypes.c_int,
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_double,
        _C_DBL_P,
    ]
    lib.fc_min_linear_segment_distance.restype = ctypes.c_int

    _NATIVE_LIB = lib
    return _NATIVE_LIB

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

    __slots__ = (
        'geom_model', 'geom_data', 'active_pair_joints', 'joint_lever_radius',
        'lever_cache', 'moving_cache', 'full_pair_ids', 'active_joint_mask', 'owner',
    )

    def __init__(
        self,
        geom_model: pin.GeometryModel,
        geom_data: pin.GeometryData,
        active_pair_joints: set[str],
        joint_lever_radius: dict[str, float],
        full_pair_ids: np.ndarray | None = None,
        active_joint_mask: np.ndarray | None = None,
        owner: Any = None,
    ) -> None:
        self.geom_model = geom_model
        self.geom_data = geom_data
        self.active_pair_joints = active_pair_joints
        self.joint_lever_radius = joint_lever_radius
        self.lever_cache: dict[tuple[str, ...], tuple[np.ndarray, bool]] = {}
        self.moving_cache: dict[frozenset[str], tuple[_CollisionView, list[int]]] = {}
        self.full_pair_ids = full_pair_ids
        self.active_joint_mask = active_joint_mask
        self.owner = owner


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
        self._full_pair_keys: tuple[tuple[int, int], ...] = tuple(
            (int(cp.first), int(cp.second)) for cp in self.geom_model.collisionPairs
        )
        full_pair_ids = np.arange(len(self.geom_model.collisionPairs), dtype=np.int32)
        self._full_view = _CollisionView(
            self.geom_model, self.geom_data, self.active_pair_joints, self.joint_lever_radius,
            full_pair_ids=full_pair_ids,
            active_joint_mask=self._make_active_joint_mask(self.active_pair_joints),
            owner=self,
        )
        self._view_cache: dict[frozenset[str], _CollisionView] = {}

        self._native_lib: ctypes.CDLL | None = None
        self._native_handle: int | None = None
        self._use_native: bool = True
        self._q_items: list[tuple[str, int]] = list(self.joint_to_q.items())
        self._init_native(kin_path, col_path)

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

    def _init_native(self, kin_path: Path, col_path: Path) -> None:
        n_pairs = len(self.geom_model.collisionPairs)
        if n_pairs <= 0:
            return
        lib = _load_follow_collision_native()
        if lib is None:
            return
        nq = int(self.model.nq)
        pair_first = np.fromiter(
            (int(cp.first) for cp in self.geom_model.collisionPairs),
            dtype=np.int32, count=n_pairs,
        )
        pair_second = np.fromiter(
            (int(cp.second) for cp in self.geom_model.collisionPairs),
            dtype=np.int32, count=n_pairs,
        )
        full_lever = np.zeros((n_pairs, nq), dtype=np.float64)
        for k, cp in enumerate(self.geom_model.collisionPairs):
            c1 = self._geom_lever_contrib[cp.first]
            c2 = self._geom_lever_contrib[cp.second]
            for jname, q_idx in self._q_items:
                in1 = jname in c1
                in2 = jname in c2
                if in1 == in2:
                    continue
                r = c1[jname] if in1 else c2[jname]
                full_lever[k, q_idx] = float(r)
        handle = lib.fc_create(
            str(kin_path).encode('utf-8'),
            str(col_path).encode('utf-8'),
            pair_first.ctypes.data_as(_C_I32_P),
            pair_second.ctypes.data_as(_C_I32_P),
            n_pairs,
            full_lever.ctypes.data_as(_C_DBL_P),
            nq,
        )
        if not handle:
            return
        if (
            lib.fc_model_nq(handle) != nq
            or lib.fc_model_ngeoms(handle) != len(self.geom_model.geometryObjects)
        ):
            lib.fc_destroy(handle)
            return
        self._native_lib = lib
        self._native_handle = int(handle)

    def _make_active_joint_mask(self, active_joints: Iterable[str]) -> np.ndarray:
        mask = np.zeros(int(self.model.nq), dtype=np.uint8)
        for name in active_joints:
            q_idx = self.joint_to_q.get(name)
            if q_idx is not None:
                mask[q_idx] = 1
        return mask

    def _validate_view(self, view: _CollisionView) -> None:
        if not isinstance(view, _CollisionView) or view.owner is not self:
            raise ValueError('自碰撞视图归属不匹配')
        n_pairs = len(view.geom_model.collisionPairs)
        pids = view.full_pair_ids
        if (
            not isinstance(pids, np.ndarray)
            or pids.ndim != 1
            or pids.dtype != np.int32
            or not pids.flags['C_CONTIGUOUS']
            or len(pids) != n_pairs
        ):
            raise ValueError('自碰撞视图碰撞对编号数组无效')
        mask = view.active_joint_mask
        if (
            not isinstance(mask, np.ndarray)
            or mask.ndim != 1
            or mask.dtype != np.uint8
            or not mask.flags['C_CONTIGUOUS']
            or len(mask) != int(self.model.nq)
        ):
            raise ValueError('自碰撞视图活动关节掩码无效')
        n_full = len(self._full_pair_keys)
        full_keys = self._full_pair_keys
        for i, cp in enumerate(view.geom_model.collisionPairs):
            pid = int(pids[i])
            if pid < 0 or pid >= n_full or full_keys[pid] != (int(cp.first), int(cp.second)):
                raise ValueError('自碰撞视图碰撞对映射与主模型不一致')

    def _can_use_native_view(self, view: _CollisionView) -> bool:
        self._validate_view(view)
        return self.native_accelerated

    @property
    def native_accelerated(self) -> bool:
        return bool(self._use_native and self._native_handle and self._native_lib is not None)

    def __del__(self) -> None:
        handle = getattr(self, '_native_handle', None)
        lib = getattr(self, '_native_lib', None)
        if handle and lib is not None:
            self._native_handle = None
            try:
                lib.fc_destroy(handle)
            except Exception:
                pass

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
        kept_ids: list[int] = []
        for idx_cp, cp in enumerate(self.geom_model.collisionPairs):
            if (
                self._geom_required_chains[cp.first] <= key
                and self._geom_required_chains[cp.second] <= key
            ):
                sub_gm.addCollisionPair(cp)
                kept_ids.append(idx_cp)
        sub_gd = pin.GeometryData(sub_gm)
        active_joints, lever_radius = self._compute_pair_metadata(sub_gm, present_joints=key)
        view = _CollisionView(
            sub_gm, sub_gd, active_joints, lever_radius,
            full_pair_ids=np.ascontiguousarray(kept_ids, dtype=np.int32),
            active_joint_mask=self._make_active_joint_mask(active_joints),
            owner=self,
        )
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
        self._validate_view(v)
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
        self._validate_view(resolved_view)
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
        threshold_m: float | None = None,
    ) -> float:
        """Check minimum clearance along pose_a -> pose_b (and optionally independent-axis corners)."""
        if view is None:
            present = (self._present_joints(pose_a) & self._present_joints(pose_b)) if adaptive_subset else None
            view = self._resolve_view(present, adaptive_subset=adaptive_subset)
        self._validate_view(view)
        if not view.geom_model.collisionPairs:
            return math.inf
        qa = np.ascontiguousarray(self._dict_to_q(pose_a, require_full_state=require_full_state, view=view), dtype=np.float64)
        qb = np.ascontiguousarray(self._dict_to_q(pose_b, require_full_state=require_full_state, view=view), dtype=np.float64)
        if self._can_use_native_view(view):
            pids = view.full_pair_ids
            assert pids is not None
            out_min = ctypes.c_double(0.0)
            rc = self._native_lib.fc_min_linear_segment_distance(  # type: ignore[union-attr]
                self._native_handle,
                qa.ctypes.data_as(_C_DBL_P),
                qb.ctypes.data_as(_C_DBL_P),
                pids.ctypes.data_as(_C_I32_P),
                int(len(pids)),
                max(1, int(samples)),
                1 if check_axis_corners else 0,
                1 if threshold_m is not None else 0,
                float(threshold_m) if threshold_m is not None else 0.0,
                ctypes.byref(out_min),
            )
            if rc == 0:
                return float(out_min.value)
            if rc == -1:
                raise ValueError('自碰撞距离计算返回非有限值')
            raise ValueError('原生自碰撞线性段校验参数无效')
        # Fast exact Lipschitz certification: every point on the linear segment and every
        # axis-aligned L-path corner lies inside [min(qa, qb), max(qa, qb)]. When the single
        # midpoint lower bound already exceeds threshold_m, all sampled points & corners are
        # mathematically proven >= threshold_m in 1 FCL evaluation instead of O(N) evaluations.
        failing_cols: set[int] | None = None
        eval_pids: np.ndarray | None = None
        min_certified_ok = math.inf
        if threshold_m is not None:
            moved_names = [
                name for name, q_idx in self.joint_to_q.items()
                if abs(float(qb[q_idx] - qa[q_idx])) > 1e-9
            ]
            if not moved_names:
                return self.min_distance_for_q(qb, view=view)
            pair_lever, lip_ok = self._pair_lever_matrix(moved_names, view)
            if lip_ok:
                mid_q = 0.5 * (qa + qb)
                half_dq = np.array(
                    [0.5 * abs(float(qb[self.joint_to_q[n]] - qa[self.joint_to_q[n]])) for n in moved_names],
                    dtype=np.float64,
                )
                pair_d_mid = self._pair_distances_for_q(mid_q, view=view)
                pair_lb = pair_d_mid - (pair_lever @ half_dq)
                d_lb = float(np.min(pair_lb))
                if d_lb >= threshold_m:
                    return d_lb
                # Only pairs with pair_lb < threshold_m can violate threshold_m inside [min(qa,qb), max(qa,qb)];
                # certified-safe pairs need not be re-evaluated along segment samples or L-path corners.
                fail_mask = pair_lb < threshold_m
                ok_mask = ~fail_mask
                if np.any(ok_mask):
                    min_certified_ok = float(np.min(pair_lb[ok_mask]))
                eval_pids = np.flatnonzero(fail_mask)
                active_j = np.any(pair_lever[fail_mask] > 0.0, axis=0)
                failing_cols = {
                    self.joint_to_q[moved_names[j]]
                    for j in range(len(moved_names))
                    if bool(active_j[j])
                }

        def _min_d_eval(q_vec: np.ndarray) -> float:
            if eval_pids is None:
                return self.min_distance_for_q(q_vec, view=view)
            return float(np.min(self._pair_distances_for_q(q_vec, view=view, pair_indices=eval_pids)))

        min_d = min_certified_ok
        steps = max(1, int(samples))
        for k in range(1, steps + 1):
            u = k / steps
            d = _min_d_eval(qa + u * (qb - qa))
            if d < min_d:
                min_d = d
            if threshold_m is not None and min_d < threshold_m:
                return min_d
        if check_axis_corners:
            moved_cols = [
                idx for idx in range(len(qa))
                if abs(float(qb[idx] - qa[idx])) > 1e-4
                and (failing_cols is None or idx in failing_cols)
            ]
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
                        d_c = _min_d_eval(q_leg1)
                        if d_c < min_d:
                            min_d = d_c
                        if threshold_m is not None and min_d < threshold_m:
                            return min_d
                    for u in tail_us:
                        q_leg2 = q_corner + u * (qb - q_corner)
                        d_c = _min_d_eval(q_leg2)
                        if d_c < min_d:
                            min_d = d_c
                        if threshold_m is not None and min_d < threshold_m:
                            return min_d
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

    @staticmethod
    def _position_profile_eval_batch(
        p0: np.ndarray,
        v0: np.ndarray,
        tgt: np.ndarray,
        r0: np.ndarray,
        r1: np.ndarray,
        r2: np.ndarray,
        a0: np.ndarray,
        a2: np.ndarray,
        total_r: np.ndarray,
        t: float,
    ) -> np.ndarray:
        """Vectorized exact mirror of PositionProfile::advance(t) for all planned joints."""
        s = max(0.0, float(t))
        dt0 = np.minimum(s, r0)
        p = p0 + v0 * dt0 + 0.5 * a0 * (dt0 * dt0)
        v = v0 + a0 * dt0
        rem = s - dt0
        dt1 = np.minimum(rem, r1)
        p = p + v * dt1
        rem = rem - dt1
        dt2 = np.minimum(rem, r2)
        p = p + v * dt2 + 0.5 * a2 * (dt2 * dt2)
        return np.where(s >= total_r, tgt, p)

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
        extra_margin_pairs: np.ndarray | None = None,
        start_pose_hi: dict[str, float] | None = None,
        start_vel_hi: dict[str, float] | None = None,
        jerk_smoothing_s: float = 0.0,
        min_half_dt_s: float = 0.0005,
        max_evals: int = 256,
    ) -> tuple[float, float]:
        """Return (certified_lower_bound, min_sampled_distance) over continuous rollout [0, D].

        Uses exact per-joint speed bound v_bound = max(|v0|, peak), per-pair kinematic lever
        matrix pair_lever, vectorized profile evaluation, per-interval active-pair pruning,
        optional exact 2-corner (p_lo, v_lo)-(p_hi, v_hi) monotonic envelope bracketing for
        uncertain initial RT state, and exact boxcar S-curve smoothing remainder amax * Ts^2 / 24.
        certified_lower_bound >= threshold_m ONLY when the ENTIRE continuous smoothed rollout is
        mathematically certified >= threshold_m; otherwise < threshold_m.
        """
        if view is None:
            present = (self._present_joints(start_pose) & self._present_joints(target_pose)) if adaptive_subset else None
            view = self._resolve_view(present, adaptive_subset=adaptive_subset)
        self._validate_view(view)
        n_pairs = len(view.geom_model.collisionPairs)
        vel_map = start_vel or {}
        has_hi = (start_pose_hi is not None) or (start_vel_hi is not None)
        vel_hi_map = start_vel_hi if start_vel_hi is not None else vel_map
        for name in self.joint_to_q:
            if name in vel_map and vel_map[name] is not None:
                if not math.isfinite(float(vel_map[name])):
                    raise ValueError(f'关节 {name} 速度包含非有限值')
            if has_hi and name in vel_hi_map and vel_hi_map[name] is not None:
                if not math.isfinite(float(vel_hi_map[name])):
                    raise ValueError(f'关节 {name} 上界速度包含非有限值')
        if n_pairs == 0:
            if extra_margin_pairs is not None:
                extra_arr0 = np.ascontiguousarray(extra_margin_pairs, dtype=np.float64)
                if extra_arr0.ndim != 1 or len(extra_arr0) != 0:
                    raise ValueError('自碰撞附加安全余量维度不匹配')
            return math.inf, math.inf
        qa = np.ascontiguousarray(self._dict_to_q(start_pose, require_full_state=require_full_state, view=view), dtype=np.float64)
        qb = np.ascontiguousarray(self._dict_to_q(target_pose, require_full_state=require_full_state, view=view), dtype=np.float64)
        vmax_map = velocity_limits or {}
        qa_hi = (
            np.ascontiguousarray(self._dict_to_q(start_pose_hi, require_full_state=require_full_state, view=view), dtype=np.float64)
            if start_pose_hi is not None else qa
        )
        ts_sm = max(0.0, float(jerk_smoothing_s)) if math.isfinite(jerk_smoothing_s) else 0.0

        extra_arr: np.ndarray | None = None
        if extra_margin_pairs is not None:
            extra_arr = np.ascontiguousarray(extra_margin_pairs, dtype=np.float64)
            if extra_arr.ndim != 1 or len(extra_arr) != n_pairs:
                raise ValueError('自碰撞附加安全余量维度不匹配')
            if not np.isfinite(extra_arr).all() or bool((extra_arr < 0.0).any()):
                raise ValueError('自碰撞附加安全余量非有限或为负')

        if self._can_use_native_view(view):
            nq = int(self.model.nq)
            va_arr = np.zeros(nq, dtype=np.float64)
            va_hi_arr = np.zeros(nq, dtype=np.float64) if has_hi else va_arr
            vmax_arr = np.ones(nq, dtype=np.float64)
            for name, q_idx in self._q_items:
                raw_v0 = vel_map.get(name, 0.0)
                va_arr[q_idx] = 0.0 if raw_v0 is None else float(raw_v0)
                if has_hi:
                    raw_v0h = vel_hi_map.get(name, va_arr[q_idx])
                    va_hi_arr[q_idx] = va_arr[q_idx] if raw_v0h is None else float(raw_v0h)
                vm = float(vmax_map.get(name, 1.0))
                vmax_arr[q_idx] = vm if (math.isfinite(vm) and vm > 0.0) else 1.0
            pids = view.full_pair_ids
            assert pids is not None
            act_mask = view.active_joint_mask
            assert act_mask is not None
            out_lb = ctypes.c_double(0.0)
            out_ms = ctypes.c_double(0.0)
            rc = self._native_lib.fc_min_profile_distance_certified_pair(  # type: ignore[union-attr]
                self._native_handle,
                qa.ctypes.data_as(_C_DBL_P),
                va_arr.ctypes.data_as(_C_DBL_P),
                qa_hi.ctypes.data_as(_C_DBL_P) if has_hi else None,
                va_hi_arr.ctypes.data_as(_C_DBL_P) if has_hi else None,
                qb.ctypes.data_as(_C_DBL_P),
                vmax_arr.ctypes.data_as(_C_DBL_P),
                1 if has_hi else 0,
                pids.ctypes.data_as(_C_I32_P),
                int(len(pids)),
                act_mask.ctypes.data_as(_C_U8_P),
                int(len(act_mask)),
                extra_arr.ctypes.data_as(_C_DBL_P) if extra_arr is not None else None,
                float(ts_sm),
                float(threshold_m),
                float(min_half_dt_s),
                int(max_evals),
                ctypes.byref(out_lb),
                ctypes.byref(out_ms),
            )
            if rc == 0:
                return float(out_lb.value), float(out_ms.value)
            if rc == -1:
                raise ValueError('自碰撞距离计算返回非有限值')
            raise ValueError('原生自碰撞轮廓校验参数无效')
        extra_margin_pairs = extra_arr

        plans: list[
            tuple[
                int,
                float, float, float, tuple[float, float, float], tuple[float, float, float], float, float,
                float, float, tuple[float, float, float], tuple[float, float, float], float, float,
                bool, float,
            ]
        ] = []
        plan_names: list[str] = []
        total_dur = 0.0
        for name, q_idx in self.joint_to_q.items():
            p0 = float(qa[q_idx])
            p0_hi = float(qa_hi[q_idx])
            p1 = float(qb[q_idx])
            raw_v0 = vel_map.get(name, 0.0)
            v0 = 0.0 if raw_v0 is None else float(raw_v0)
            raw_v0h = vel_hi_map.get(name, v0)
            v0_hi = v0 if raw_v0h is None else float(raw_v0h)
            if p0 > p0_hi:
                p0, p0_hi = p0_hi, p0
            if v0 > v0_hi:
                v0, v0_hi = v0_hi, v0
            is_env = (p0_hi - p0) > 1e-9 or (v0_hi - v0) > 1e-9
            vmax = float(vmax_map.get(name, 1.0))
            if not math.isfinite(vmax) or vmax <= 0.0:
                vmax = 1.0
            # PositionProfile assumes |v0| <= vmax; overspeed causes a terminal snap discontinuity
            # and invalidates the C^1 boxcar smoothing bound amax * Ts^2 / 24 -> fail closed.
            if abs(v0) > vmax + 1e-9 or (is_env and abs(v0_hi) > vmax + 1e-9):
                q_ov = 0.5 * (qa + qa_hi) if has_hi else qa
                return -math.inf, float(self._pair_distances_for_q(q_ov, view=view).min())
            if (
                not is_env
                and abs(p1 - p0) <= 1e-6
                and abs(v0) <= 1e-6
            ):
                continue
            rem_lo, acc_lo, dur_lo = self._position_profile_plan(p0, v0, p1, vmax)
            v_peak_lo = max(abs(v0), abs(acc_lo[2]) * rem_lo[2])
            if is_env:
                rem_hi, acc_hi, dur_hi = self._position_profile_plan(p0_hi, v0_hi, p1, vmax)
                v_peak_hi = max(abs(v0_hi), abs(acc_hi[2]) * rem_hi[2])
            else:
                rem_hi, acc_hi, dur_hi, v_peak_hi = rem_lo, acc_lo, dur_lo, v_peak_lo
            dur_j = max(dur_lo, dur_hi)
            # Exact boxcar FIR smoothing remainder: |q_smooth(t) - q_raw(t - Ts/2)| <= amax * Ts^2 / 24
            smooth_j = (2.0 * vmax) * (ts_sm * ts_sm) / 24.0 if ts_sm > 0.0 else 0.0
            plans.append((
                q_idx,
                p0, v0, p1, rem_lo, acc_lo, dur_lo, v_peak_lo,
                p0_hi, v0_hi, rem_hi, acc_hi, dur_hi, v_peak_hi,
                is_env, smooth_j,
            ))
            plan_names.append(name)
            if dur_j > total_dur:
                total_dur = dur_j

        if not plans or total_dur <= 1e-9:
            pair_d0 = self._pair_distances_for_q(qb, view=view)
            m0 = extra_margin_pairs
            if ts_sm > 0.0:
                sm_names = plan_names if plan_names else list(view.active_pair_joints)
                if sm_names:
                    sm_lever, sm_ok = self._pair_lever_matrix(sm_names, view)
                    if not sm_ok:
                        return -math.inf, float(np.min(pair_d0))
                    sm_vals = np.array(
                        [
                            (2.0 * (float(vmax_map.get(n, 1.0)) if math.isfinite(float(vmax_map.get(n, 1.0))) and float(vmax_map.get(n, 1.0)) > 0.0 else 1.0))
                            * (ts_sm * ts_sm) / 24.0
                            for n in sm_names
                        ],
                        dtype=np.float64,
                    )
                    sm_pairs0 = sm_lever @ sm_vals
                    m0 = sm_pairs0 if m0 is None else (m0 + sm_pairs0)
            if m0 is not None:
                d0 = float(np.min(pair_d0 - m0))
                return d0, float(np.min(pair_d0))
            d0 = float(np.min(pair_d0))
            return d0, d0

        pair_lever, lipschitz_ok = self._pair_lever_matrix(plan_names, view)
        v_peaks = np.array([max(entry[7], entry[13]) for entry in plans], dtype=np.float64)
        durs = np.array([max(entry[6], entry[12]) for entry in plans], dtype=np.float64)
        smooth_vec = np.array([entry[15] for entry in plans], dtype=np.float64)
        any_env = any(entry[14] for entry in plans)
        base_margin: np.ndarray | None = extra_margin_pairs
        if ts_sm > 0.0:
            if not lipschitz_ok:
                return -math.inf, float(np.min(self._pair_distances_for_q(qa, view=view)))
            sm_pairs = pair_lever @ smooth_vec
            base_margin = sm_pairs if base_margin is None else (base_margin + sm_pairs)

        # Pack per-joint profile parameters into contiguous NumPy arrays for vectorized evaluation.
        q_idx_arr = np.array([entry[0] for entry in plans], dtype=np.intp)
        p0_lo_arr = np.array([entry[1] for entry in plans], dtype=np.float64)
        v0_lo_arr = np.array([entry[2] for entry in plans], dtype=np.float64)
        tgt_arr = np.array([entry[3] for entry in plans], dtype=np.float64)
        r0_lo_arr = np.array([entry[4][0] for entry in plans], dtype=np.float64)
        r1_lo_arr = np.array([entry[4][1] for entry in plans], dtype=np.float64)
        r2_lo_arr = np.array([entry[4][2] for entry in plans], dtype=np.float64)
        a0_lo_arr = np.array([entry[5][0] for entry in plans], dtype=np.float64)
        a2_lo_arr = np.array([entry[5][2] for entry in plans], dtype=np.float64)
        tot_lo_arr = r0_lo_arr + r1_lo_arr + r2_lo_arr
        if any_env:
            p0_hi_arr = np.array([entry[8] for entry in plans], dtype=np.float64)
            v0_hi_arr = np.array([entry[9] for entry in plans], dtype=np.float64)
            r0_hi_arr = np.array([entry[10][0] for entry in plans], dtype=np.float64)
            r1_hi_arr = np.array([entry[10][1] for entry in plans], dtype=np.float64)
            r2_hi_arr = np.array([entry[10][2] for entry in plans], dtype=np.float64)
            a0_hi_arr = np.array([entry[11][0] for entry in plans], dtype=np.float64)
            a2_hi_arr = np.array([entry[11][2] for entry in plans], dtype=np.float64)
            tot_hi_arr = r0_hi_arr + r1_hi_arr + r2_hi_arr
            env_mask = np.array([entry[14] for entry in plans], dtype=bool)
        q_buf = 0.5 * (qa + qa_hi) if has_hi else qa.copy()

        def _eval_at(
            t: float,
            act_pids: np.ndarray | None = None,
        ) -> tuple[np.ndarray, np.ndarray | None]:
            q_lo_vec = self._position_profile_eval_batch(
                p0_lo_arr, v0_lo_arr, tgt_arr,
                r0_lo_arr, r1_lo_arr, r2_lo_arr, a0_lo_arr, a2_lo_arr, tot_lo_arr, t,
            )
            if not any_env:
                q_buf[q_idx_arr] = q_lo_vec
                pd = self._pair_distances_for_q(q_buf, view=view, pair_indices=act_pids)
                if base_margin is None:
                    return pd, None
                return pd, (base_margin if act_pids is None else base_margin[act_pids])
            q_hi_vec = self._position_profile_eval_batch(
                p0_hi_arr, v0_hi_arr, tgt_arr,
                r0_hi_arr, r1_hi_arr, r2_hi_arr, a0_hi_arr, a2_hi_arr, tot_hi_arr, t,
            )
            q_mid_vec = np.where(env_mask, 0.5 * (q_lo_vec + q_hi_vec), q_lo_vec)
            env_half_vec = np.where(env_mask, 0.5 * np.abs(q_hi_vec - q_lo_vec), 0.0)
            q_buf[q_idx_arr] = q_mid_vec
            pd = self._pair_distances_for_q(q_buf, view=view, pair_indices=act_pids)
            lever_sub = pair_lever if act_pids is None else pair_lever[act_pids]
            env_pairs = lever_sub @ env_half_vec
            if base_margin is None:
                tot_margin = env_pairs
            else:
                bm_sub = base_margin if act_pids is None else base_margin[act_pids]
                tot_margin = bm_sub + env_pairs
            return pd, tot_margin

        if any_env and not lipschitz_ok:
            return -math.inf, float(self._pair_distances_for_q(q_buf, view=view).min())

        p_start, m_start = _eval_at(0.0)
        d_start = float((p_start - m_start).min()) if m_start is not None else float(p_start.min())
        min_sampled = float(p_start.min())
        if d_start < threshold_m:
            return d_start, min_sampled

        if not lipschitz_ok:
            p_end, m_end = _eval_at(total_dur)
            min_sampled = min(min_sampled, float(p_end.min()))
            return -math.inf, min_sampled

        # Exact t=0 global excursion pruning using piecewise-quadratic segment extrema
        # (evaluates segment left-limits directly before any terminal target snap).
        q_mid0 = 0.5 * (p0_lo_arr + p0_hi_arr) if any_env else p0_lo_arr
        max_disp0 = np.zeros(len(plans), dtype=np.float64)
        for idx_p, entry in enumerate(plans):
            p0_j, v0_j, p1_j, rem_l, acc_l, dur_l = entry[1], entry[2], entry[3], entry[4], entry[5], entry[6]
            q_lo_j = min(p0_j, p1_j)
            q_hi_j = max(p0_j, p1_j)
            pc = p0_j
            vc = v0_j
            for r_s, a_s in zip(rem_l, acc_l):
                if r_s > 0.0:
                    if abs(a_s) > 1e-12:
                        dtz = -vc / a_s
                        if 0.0 < dtz < r_s:
                            pz = pc + vc * dtz + 0.5 * a_s * dtz * dtz
                            if pz < q_lo_j:
                                q_lo_j = pz
                            if pz > q_hi_j:
                                q_hi_j = pz
                    pc += vc * r_s + 0.5 * a_s * r_s * r_s
                    vc += a_s * r_s
                    if pc < q_lo_j:
                        q_lo_j = pc
                    if pc > q_hi_j:
                        q_hi_j = pc
            if entry[14]:
                p0_h, v0_h, rem_h, acc_h = entry[8], entry[9], entry[10], entry[11]
                q_lo_j = min(q_lo_j, p0_h)
                q_hi_j = max(q_hi_j, p0_h)
                pc = p0_h
                vc = v0_h
                for r_s, a_s in zip(rem_h, acc_h):
                    if r_s > 0.0:
                        if abs(a_s) > 1e-12:
                            dtz = -vc / a_s
                            if 0.0 < dtz < r_s:
                                pz = pc + vc * dtz + 0.5 * a_s * dtz * dtz
                                if pz < q_lo_j:
                                    q_lo_j = pz
                                if pz > q_hi_j:
                                    q_hi_j = pz
                        pc += vc * r_s + 0.5 * a_s * r_s * r_s
                        vc += a_s * r_s
                        if pc < q_lo_j:
                            q_lo_j = pc
                        if pc > q_hi_j:
                            q_hi_j = pc
            qm_j = float(q_mid0[idx_p])
            max_disp0[idx_p] = max(abs(q_lo_j - qm_j), abs(q_hi_j - qm_j))
        base_eff0 = (p_start - base_margin) if base_margin is not None else p_start
        global_pair_lb = base_eff0 - (pair_lever @ max_disp0)
        init_bad_mask = global_pair_lb < threshold_m
        if not init_bad_mask.any():
            return min(d_start, float(global_pair_lb.min())), min_sampled
        best_lb = d_start
        init_ok_mask = ~init_bad_mask
        if init_ok_mask.any():
            ok0 = float(global_pair_lb[init_ok_mask].min())
            if ok0 < best_lb:
                best_lb = ok0
        init_pids = np.flatnonzero(init_bad_mask)

        p_end, m_end = _eval_at(total_dur, init_pids)
        d_end = float((p_end - m_end).min()) if m_end is not None else float(p_end.min())
        min_sampled = min(min_sampled, float(p_end.min()))
        if d_end < best_lb:
            best_lb = d_end
        if best_lb < threshold_m:
            return best_lb, min_sampled

        evals = 2
        stack: list[tuple[float, float, np.ndarray]] = [(0.0, total_dur, init_pids)]
        while stack:
            ta, tb, act_pids = stack.pop()
            tm = 0.5 * (ta + tb)
            h = 0.5 * (tb - ta)
            pair_d, tot_margin = _eval_at(tm, act_pids)
            evals += 1
            d_raw = float(pair_d.min())
            if d_raw < min_sampled:
                min_sampled = d_raw
            pair_eff = (pair_d - tot_margin) if tot_margin is not None else pair_d
            d_eff = float(pair_eff.min())
            if d_eff < threshold_m:
                return d_eff, min_sampled
            active_v = np.where(durs > ta, v_peaks, 0.0)
            pair_lb = pair_eff - (pair_lever[act_pids] @ active_v) * h
            bad_mask = pair_lb < threshold_m
            if not bad_mask.any():
                lb = float(pair_lb.min())
                if lb < best_lb:
                    best_lb = lb
                continue
            ok_mask = ~bad_mask
            if ok_mask.any():
                ok_lb = float(pair_lb[ok_mask].min())
                if ok_lb < best_lb:
                    best_lb = ok_lb
            if h <= min_half_dt_s or evals >= max_evals:
                return min(best_lb, float(pair_lb.min())), min_sampled  # Fail closed (< threshold_m)
            next_pids = act_pids[bad_mask]
            stack.append((tm, tb, next_pids))
            stack.append((ta, tm, next_pids))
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
        jerk_smoothing_s: float = 0.0,
        min_half_dt_s: float = 0.0005,
        max_evals: int = 256,
    ) -> float:
        """Lipschitz-certified continuous rollout of PositionProfile(vmax, 2*vmax)."""
        lb, _ = self._min_profile_distance_certified_pair(
            start_pose, start_vel, target_pose, velocity_limits,
            threshold_m=threshold_m, require_full_state=require_full_state,
            adaptive_subset=adaptive_subset, view=view,
            jerk_smoothing_s=jerk_smoothing_s,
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
        deadline_s: float | None = None,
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
        for it_idx in range(max_iters):
            if it_idx > 0 and deadline_s is not None and time.perf_counter() >= deadline_s:
                break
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

    def _pair_distances_for_q(
        self,
        q: np.ndarray,
        *,
        view: _CollisionView,
        pair_indices: np.ndarray | None = None,
    ) -> np.ndarray:
        self._validate_view(view)
        n_pairs = len(view.geom_model.collisionPairs)
        if n_pairs == 0:
            return np.empty(0, dtype=np.float64)
        if pair_indices is not None:
            n_sub = len(pair_indices)
            if n_sub == 0:
                return np.empty(0, dtype=np.float64)
            if n_sub * 5 < n_pairs * 3:
                gm = view.geom_model
                gd = view.geom_data
                pin.updateGeometryPlacements(self.model, self.data, gm, gd, q)
                res_list = gd.distanceResults
                dists = np.empty(n_sub, dtype=np.float64)
                for idx_i, pid in enumerate(pair_indices):
                    pid_int = int(pid)
                    pin.computeDistance(gm, gd, pid_int)
                    dists[idx_i] = res_list[pid_int].min_distance
                if not np.isfinite(dists).all():
                    raise ValueError('自碰撞距离计算返回非有限值')
                return dists
        pin.computeDistances(self.model, self.data, view.geom_model, view.geom_data, q)
        dists = np.fromiter(
            (r.min_distance for r in view.geom_data.distanceResults),
            dtype=np.float64,
            count=n_pairs,
        )
        if not np.isfinite(dists).all():
            raise ValueError('自碰撞距离计算返回非有限值')
        return dists if pair_indices is None else dists[pair_indices]

    def _resolve_moving_view(
        self,
        view: _CollisionView,
        moving_joints: frozenset[str],
    ) -> tuple[_CollisionView, list[int]]:
        """Split `view` into pairs affected by `moving_joints` and indices of static pairs.

        Cached directly on the live `_CollisionView` instance (never keyed by `id(view)`),
        eliminating stale cache hits after `_view_cache` eviction and memory address reuse.
        """
        cache = view.moving_cache
        cached = cache.get(moving_joints)
        if cached is not None:
            return cached
        static_indices: list[int] = []
        moving_pairs: list[pin.CollisionPair] = []
        moving_full_ids: list[int] = []
        src_full_ids = view.full_pair_ids
        for idx, cp in enumerate(view.geom_model.collisionPairs):
            c1 = self._geom_chains[cp.first]
            c2 = self._geom_chains[cp.second]
            # Symmetric difference: common ancestors move both links rigidly together (zero relative motion).
            if (c1 ^ c2) & moving_joints:
                moving_pairs.append(cp)
                if src_full_ids is not None:
                    moving_full_ids.append(int(src_full_ids[idx]))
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
            sub_view = _CollisionView(
                sub_gm, sub_gd, view.active_pair_joints, view.joint_lever_radius,
                full_pair_ids=(np.ascontiguousarray(moving_full_ids, dtype=np.int32) if src_full_ids is not None else None),
                active_joint_mask=view.active_joint_mask,
                owner=view.owner,
            )
            res = (sub_view, static_indices)
        if len(cache) >= 64:
            cache.clear()
        cache[moving_joints] = res
        return res

    def _pair_lever_matrix(
        self,
        joint_names: list[str],
        view: _CollisionView,
    ) -> tuple[np.ndarray, bool]:
        """Exact per-pair, per-joint Lipschitz lever-arm matrix (shape: n_pairs x n_joints).

        Common ancestors of both bodies in a pair apply an identical rigid transform and contribute 0.0.
        Cached directly on the live _CollisionView instance (zero id() reuse hazard after GC).
        """
        cache = view.lever_cache
        key = tuple(joint_names)
        cached = cache.get(key)
        if cached is not None:
            return cached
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
                    res = (mat, False)
                    if len(cache) >= 32:
                        cache.clear()
                    cache[key] = res
                    return res
                mat[k, j] = float(r)
        res = (mat, True)
        if len(cache) >= 32:
            cache.clear()
        cache[key] = res
        return res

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
        self._rt_unconfirmed_drop_possible: bool = False
        self.last_rt_publish_slack_ns: int = 0
        self.last_rt_max_age_ns: int = 0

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
        self._rt_unconfirmed_drop_possible = False
        self.last_rt_publish_slack_ns = 0
        self.last_rt_max_age_ns = 0

    def snapshot(self) -> dict[str, Any]:
        """Capture mutable guard state so a rejected follow publish can roll back atomically."""
        return {
            'active': self._active,
            'last_safe': None if self._last_safe is None else dict(self._last_safe),
            'last_delta': None if self._last_delta is None else dict(self._last_delta),
            'active_profile': None if self._active_profile is None else dict(self._active_profile),
            'active_profile_dur': self._active_profile_dur,
            'active_profile_t_s': self._active_profile_t_s,
            'profile_ambiguous': self._profile_ambiguous,
            'reachable_box': dict(self._reachable_box),
            'active_profile_floor': self._active_profile_floor,
            'rt_unconfirmed_drop_possible': self._rt_unconfirmed_drop_possible,
            'last_rt_publish_slack_ns': self.last_rt_publish_slack_ns,
            'last_rt_max_age_ns': self.last_rt_max_age_ns,
        }

    def restore(self, snap: dict[str, Any] | None) -> None:
        """Restore guard state previously captured by `snapshot()`."""
        if not snap:
            return
        self._active = bool(snap['active'])
        self._last_safe = None if snap['last_safe'] is None else dict(snap['last_safe'])
        self._last_delta = None if snap['last_delta'] is None else dict(snap['last_delta'])
        self._active_profile = None if snap['active_profile'] is None else dict(snap['active_profile'])
        self._active_profile_dur = float(snap['active_profile_dur'])
        self._active_profile_t_s = snap['active_profile_t_s']
        self._profile_ambiguous = bool(snap['profile_ambiguous'])
        self._reachable_box = dict(snap['reachable_box'])
        self._active_profile_floor = float(snap['active_profile_floor'])
        self._rt_unconfirmed_drop_possible = bool(snap.get('rt_unconfirmed_drop_possible', False))
        self.last_rt_publish_slack_ns = int(snap['last_rt_publish_slack_ns'])
        self.last_rt_max_age_ns = int(snap.get('last_rt_max_age_ns', 0))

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
        if (
            now_s is not None
            and not isinstance(now_s, bool)
            and isinstance(now_s, (int, float))
            and math.isfinite(float(now_s))
            and not self._rt_unconfirmed_drop_possible
        ):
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

    def _eval_profile_state(
        self,
        profile: dict[
            str, tuple[float, float, float, tuple[float, float, float], tuple[float, float, float], float, float]
        ] | None,
        t_elapsed: float,
        base_pose: dict[str, float],
    ) -> tuple[dict[str, float], dict[str, float]]:
        pos = dict(base_pose)
        vel: dict[str, float] = {}
        if not profile:
            return pos, vel
        for name, (p0, v0, tgt, rem, acc, _dur_j, _vmax_j) in profile.items():
            p_t, v_t = SelfCollisionPusher._position_profile_eval_pv(p0, v0, tgt, rem, acc, t_elapsed)
            pos[name] = p_t
            vel[name] = v_t
        return pos, vel

    def _eval_active_profile_state(
        self,
        t_elapsed: float,
        base_pose: dict[str, float],
    ) -> tuple[dict[str, float], dict[str, float]]:
        return self._eval_profile_state(self._active_profile, t_elapsed, base_pose)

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

    @staticmethod
    def _reachable_pv_on_interval(
        p0: float,
        v0: float,
        t_min: float,
        t_max: float,
        vmax: float,
        ta: float,
        tb: float,
        rem_lo: tuple[float, float, float],
        acc_lo: tuple[float, float, float],
        rem_hi: tuple[float, float, float],
        acc_hi: tuple[float, float, float],
        seq_order: int = 0,
    ) -> tuple[float, float, float, float]:
        """Exact sound (p_lo, p_hi, v_lo, v_hi) over ALL t in [ta, tb] and ALL ordered FIFO target
        switches in [t_min, t_max] (seq_order: +1 non-decreasing, -1 non-increasing, 0 mixed)."""
        amax = 2.0 * vmax

        def _seg_range(
            tgt: float,
            rem: tuple[float, float, float],
            acc: tuple[float, float, float],
            t_start: float = ta,
            t_stop: float = tb,
        ) -> tuple[float, float, float, float]:
            pts = [t_start]
            if t_stop > t_start + 1e-12:
                pts.append(t_stop)
            t_cur = 0.0
            p_cur = p0
            v_cur = v0
            for r, a in zip(rem, acc):
                t_end = t_cur + r
                if t_start < t_end < t_stop:
                    pts.append(t_end)
                if abs(a) > 1e-12:
                    tz = t_cur - v_cur / a
                    if max(t_start, t_cur) < tz < min(t_stop, t_end):
                        pts.append(tz)
                p_cur += v_cur * r + 0.5 * a * r * r
                v_cur += a * r
                t_cur = t_end
            p_lo_s = math.inf
            p_hi_s = -math.inf
            v_lo_s = math.inf
            v_hi_s = -math.inf
            for tt in pts:
                pe, ve = SelfCollisionPusher._position_profile_eval_pv(p0, v0, tgt, rem, acc, tt)
                if pe < p_lo_s:
                    p_lo_s = pe
                if pe > p_hi_s:
                    p_hi_s = pe
                if ve < v_lo_s:
                    v_lo_s = ve
                if ve > v_hi_s:
                    v_hi_s = ve
            return p_lo_s, p_hi_s, v_lo_s, v_hi_s

        pl1, ph1, vl1, vh1 = _seg_range(t_min, rem_lo, acc_lo)
        if abs(t_max - t_min) <= 1e-12:
            return pl1, ph1, vl1, vh1
        pl2, ph2, vl2, vh2 = _seg_range(t_max, rem_hi, acc_hi)
        p_lo = min(pl1, pl2)
        p_hi = max(ph1, ph2)

        # If t_min and t_max have identical acceleration schedule across [0, tb], every
        # intermediate target in [t_min, t_max] follows the exact same trajectory on [0, tb].
        t_left = tb
        same_sched = True
        for i in range(3):
            if t_left <= 1e-12:
                break
            d_lo = min(t_left, rem_lo[i])
            d_hi = min(t_left, rem_hi[i])
            if abs(d_lo - d_hi) > 1e-12 or (d_lo > 0.0 and abs(acc_lo[i] - acc_hi[i]) > 1e-12):
                same_sched = False
                break
            t_left -= d_lo
        if same_sched:
            return p_lo, p_hi, min(vl1, vl2), max(vh1, vh2)

        # Velocity energy bounds MUST use full [0, tb] position extrema (p_lo_0, p_hi_0), not just
        # [ta, tb], so an overshoot before ta cannot underbound a late target-switch return speed.
        if ta > 1e-12:
            pl1_0, ph1_0, _, _ = _seg_range(t_min, rem_lo, acc_lo, 0.0, tb)
            pl2_0, ph2_0, _, _ = _seg_range(t_max, rem_hi, acc_hi, 0.0, tb)
            p_lo_0 = min(pl1_0, pl2_0)
            p_hi_0 = max(ph1_0, ph2_0)
        else:
            p_lo_0, p_hi_0 = p_lo, p_hi

        # Sound velocity envelope across [ta, tb] under ordered FIFO switches during [0, tb].
        v_kin_lo = max(-vmax, v0 - amax * tb)
        v_kin_hi = min(vmax, v0 + amax * tb)
        if seq_order > 0:
            # Non-decreasing FIFO sequence (T_0 <= T_1 <= ... <= T_k): RT can never switch back to a
            # smaller target after advancing, so velocity cannot drop below min(vl1, vl2).
            v_lo = max(v_kin_lo, min(vl1, vl2))
            v_peak_hi = max(
                math.sqrt(max(0.0, amax * max(0.0, t_max - p_lo_0))),
                math.sqrt(max(0.0, amax * max(0.0, t_max - p0) + 0.5 * (max(0.0, v0) ** 2))),
            )
            v_hi = min(v_kin_hi, max(vh1, vh2, v_peak_hi, v0))
            return p_lo, p_hi, v_lo, v_hi
        if seq_order < 0:
            # Non-increasing FIFO sequence (T_0 >= T_1 >= ... >= T_k): RT can never switch back to a
            # larger target after advancing, so velocity cannot exceed max(vh1, vh2).
            v_hi = min(v_kin_hi, max(vh1, vh2))
            v_peak_lo = -max(
                math.sqrt(max(0.0, amax * max(0.0, p_hi_0 - t_min))),
                math.sqrt(max(0.0, amax * max(0.0, p0 - t_min) + 0.5 * (min(0.0, v0) ** 2))),
            )
            v_lo = max(v_kin_lo, min(vl1, vl2, v_peak_lo, v0))
            return p_lo, p_hi, v_lo, v_hi
        # Mixed (non-monotone) sequence: allow switching in either direction within [t_min, t_max].
        v_peak_hi = max(
            math.sqrt(max(0.0, amax * max(0.0, t_max - p_lo_0))),
            math.sqrt(max(0.0, amax * max(0.0, t_max - p0) + 0.5 * (max(0.0, v0) ** 2))),
        )
        v_peak_lo = -max(
            math.sqrt(max(0.0, amax * max(0.0, p_hi_0 - t_min))),
            math.sqrt(max(0.0, amax * max(0.0, p0 - t_min) + 0.5 * (min(0.0, v0) ** 2))),
        )
        v_hi = min(v_kin_hi, max(vh1, vh2, v_peak_hi, v0))
        v_lo = max(v_kin_lo, min(vl1, vl2, v_peak_lo, v0))
        return p_lo, p_hi, v_lo, v_hi

    def _verify_rt_envelope_certified(
        self,
        cmd_age_s: float,
        cmd_pos: dict[str, float],
        cmd_vel: dict[str, float],
        target_min: dict[str, float],
        target_max: dict[str, float],
        live_base: dict[str, float],
        candidate: dict[str, float],
        velocity_limits: dict[str, float] | None,
        threshold_m: float,
        require_full_state: bool,
        *,
        adaptive_subset: bool = False,
        view: _CollisionView,
        required_rt_joints: frozenset[str] = frozenset(),
        target_order: dict[str, int] | None = None,
        jerk_smoothing_s: float = 0.05,
        min_outer_dt_s: float = 0.001,
        max_outer_evals: int = 256,
    ) -> float:
        """Velocity-sensitive 2-corner certified verification over [0, cmd_age_s] and all target switches.

        On each outer interval [sa, sb] subset [0, cmd_age_s], computes the exact multi-switch
        reachable box (p_lo, p_hi, v_lo, v_hi) for every joint, then certifies the entire continuous
        smoothed rollout to `candidate` via the exact 2-corner monotonicity bracket
        Q(p_lo, v_lo -> cand)(t') <= Q(p, v -> cand)(t') <= Q(p_hi, v_hi -> cand)(t').
        """
        self.pusher._validate_view(view)
        if not view.geom_model.collisionPairs:
            return math.inf
        vmax_map = velocity_limits or {}
        order_map = target_order or {}

        if self.pusher._can_use_native_view(view):
            q_base = np.ascontiguousarray(self.pusher._dict_to_q(live_base, require_full_state=require_full_state, view=view), dtype=np.float64)
            q_cand = np.ascontiguousarray(self.pusher._dict_to_q(candidate, require_full_state=require_full_state, view=view), dtype=np.float64)
            nq = int(self.pusher.model.nq)
            cpos_arr = np.zeros(nq, dtype=np.float64)
            cvel_arr = np.zeros(nq, dtype=np.float64)
            has_cmd_arr = np.zeros(nq, dtype=np.uint8)
            tmin_arr = np.zeros(nq, dtype=np.float64)
            tmax_arr = np.zeros(nq, dtype=np.float64)
            tord_arr = np.zeros(nq, dtype=np.int8)
            vmax_arr = np.ones(nq, dtype=np.float64)
            for name, q_idx in self.pusher._q_items:
                vm = float(vmax_map.get(name, 1.0))
                vmax_arr[q_idx] = vm if (math.isfinite(vm) and vm > 0.0) else 1.0
                if name not in cmd_pos or name not in cmd_vel:
                    if name in required_rt_joints:
                        return -math.inf
                    continue
                p0 = float(cmd_pos[name])
                v0 = float(cmd_vel[name])
                if not math.isfinite(p0) or not math.isfinite(v0) or abs(v0) > vmax_arr[q_idx] + 1e-9:
                    return -math.inf
                has_cmd_arr[q_idx] = 1
                cpos_arr[q_idx] = p0
                cvel_arr[q_idx] = v0
                tmin_arr[q_idx] = float(target_min.get(name, p0))
                tmax_arr[q_idx] = float(target_max.get(name, p0))
                tord_arr[q_idx] = int(order_map.get(name, 0))
            pids = view.full_pair_ids
            assert pids is not None
            act_mask = view.active_joint_mask
            assert act_mask is not None
            out_lb = ctypes.c_double(0.0)
            rc = self.pusher._native_lib.fc_verify_rt_envelope_certified(  # type: ignore[union-attr]
                self.pusher._native_handle,
                float(cmd_age_s),
                q_base.ctypes.data_as(_C_DBL_P),
                cpos_arr.ctypes.data_as(_C_DBL_P),
                cvel_arr.ctypes.data_as(_C_DBL_P),
                has_cmd_arr.ctypes.data_as(_C_U8_P),
                tmin_arr.ctypes.data_as(_C_DBL_P),
                tmax_arr.ctypes.data_as(_C_DBL_P),
                tord_arr.ctypes.data_as(_C_I8_P),
                q_cand.ctypes.data_as(_C_DBL_P),
                vmax_arr.ctypes.data_as(_C_DBL_P),
                pids.ctypes.data_as(_C_I32_P),
                int(len(pids)),
                act_mask.ctypes.data_as(_C_U8_P),
                int(len(act_mask)),
                float(jerk_smoothing_s),
                float(threshold_m),
                float(min_outer_dt_s),
                int(max_outer_evals),
                0.0005,
                256,
                ctypes.byref(out_lb),
            )
            if rc == 0:
                return float(out_lb.value)
            if rc == -1:
                raise ValueError('自碰撞距离计算返回非有限值')
            raise ValueError('原生自碰撞实时包络校验参数无效')

        plans_outer: list[
            tuple[
                str, float, float, float, float, float,
                tuple[float, float, float], tuple[float, float, float],
                tuple[float, float, float], tuple[float, float, float],
                int,
            ]
        ] = []
        max_dur = 0.0
        all_single_target = True
        for name in self.pusher.joint_to_q:
            if name not in cmd_pos or name not in cmd_vel:
                if name in required_rt_joints:
                    return -math.inf  # Fail closed on partial RT state for moving/commanded joints
                continue
            p0 = float(cmd_pos[name])
            v0 = float(cmd_vel[name])
            if not math.isfinite(p0) or not math.isfinite(v0):
                return -math.inf
            t_lo = float(target_min.get(name, p0))
            t_hi = float(target_max.get(name, p0))
            if t_lo > t_hi:
                t_lo, t_hi = t_hi, t_lo
            vmax = float(vmax_map.get(name, 1.0))
            if not math.isfinite(vmax) or vmax <= 0.0:
                vmax = 1.0
            if abs(v0) > vmax + 1e-9:
                return -math.inf
            rem_lo, acc_lo, dur_lo = SelfCollisionPusher._position_profile_plan(p0, v0, t_lo, vmax)
            if abs(t_hi - t_lo) <= 1e-12:
                rem_hi, acc_hi, dur_hi = rem_lo, acc_lo, dur_lo
            else:
                all_single_target = False
                rem_hi, acc_hi, dur_hi = SelfCollisionPusher._position_profile_plan(p0, v0, t_hi, vmax)
            seq_ord = int(order_map.get(name, 0))
            plans_outer.append((name, p0, v0, t_lo, t_hi, vmax, rem_lo, acc_lo, rem_hi, acc_hi, seq_ord))
            d_j = max(dur_lo, dur_hi)
            if d_j > max_dur:
                max_dur = d_j

        # Only cap by max_dur when every joint has a single fixed target (no unconfirmed switches);
        # with multiple targets in flight, a late switch before cmd_age_s can keep moving past max_dur.
        t_end = min(cmd_age_s, max_dur) if all_single_target else cmd_age_s
        outer_names = [entry[0] for entry in plans_outer]
        outer_lever, outer_lip_ok = self.pusher._pair_lever_matrix(outer_names, view)
        best_lb = math.inf
        evals = 0
        stack: list[tuple[float, float]] = [(0.0, t_end)]
        while stack:
            sa, sb = stack.pop()
            p_lo_map = dict(live_base)
            p_hi_map = dict(live_base)
            p_mid_map = dict(live_base)
            v_lo_map: dict[str, float] = {}
            v_hi_map: dict[str, float] = {}
            half_vec = np.zeros(len(plans_outer), dtype=np.float64)
            for idx_o, (name, p0, v0, t_lo, t_hi, vmax, rem_lo, acc_lo, rem_hi, acc_hi, seq_ord) in enumerate(plans_outer):
                pl, ph, vl, vh = self._reachable_pv_on_interval(
                    p0, v0, t_lo, t_hi, vmax, sa, sb, rem_lo, acc_lo, rem_hi, acc_hi, seq_ord,
                )
                p_lo_map[name] = pl
                p_hi_map[name] = ph
                p_mid_map[name] = 0.5 * (pl + ph)
                v_lo_map[name] = vl
                v_hi_map[name] = vh
                half_vec[idx_o] = 0.5 * (ph - pl)

            # Cheap 1-eval pre-check at t'=0: if outer interval width [sa, sb] alone prevents
            # certification, bisect [sa, sb] immediately without paying full inner rollout cost.
            if outer_lip_ok and (sb - sa) > min_outer_dt_s:
                q_mid0 = self.pusher._dict_to_q(p_mid_map, require_full_state=require_full_state, view=view)
                pd0 = self.pusher._pair_distances_for_q(q_mid0, view=view)
                if float(np.min(pd0)) < threshold_m:
                    return float(np.min(pd0))
                pre_lb = float(np.min(pd0 - (outer_lever @ half_vec)))
                if pre_lb < threshold_m:
                    evals += 1
                    if evals >= max_outer_evals:
                        return min(best_lb, pre_lb)
                    sm = 0.5 * (sa + sb)
                    stack.append((sm, sb))
                    stack.append((sa, sm))
                    continue

            lb_val, min_sampled = self.pusher._min_profile_distance_certified_pair(
                p_lo_map, v_lo_map, candidate, velocity_limits,
                threshold_m=threshold_m, require_full_state=require_full_state,
                adaptive_subset=adaptive_subset, view=view,
                start_pose_hi=p_hi_map, start_vel_hi=v_hi_map,
                jerk_smoothing_s=jerk_smoothing_s,
            )
            evals += 1
            if min_sampled < threshold_m:
                return min_sampled
            if lb_val >= threshold_m:
                if lb_val < best_lb:
                    best_lb = lb_val
                continue
            if (sb - sa) <= min_outer_dt_s or evals >= max_outer_evals:
                return min(best_lb, lb_val)  # Fail closed (< threshold_m)
            sm = 0.5 * (sa + sb)
            stack.append((sm, sb))
            stack.append((sa, sm))
        return best_lb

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
        profile: dict[
            str, tuple[float, float, float, tuple[float, float, float], tuple[float, float, float], float, float]
        ] | None = None,
        extra_margin_pairs: np.ndarray | None = None,
        jerk_smoothing_s: float = 0.0,
        min_half_ds_s: float = 0.0005,
        max_evals: int = 192,
    ) -> float:
        """Lipschitz-certified 1D branch-and-bound over the reachable retarget interval [t_lo, t_hi].

        Uses per-pair kinematic lever matrices so 18-37 DOF synchronized motion stays O(log N)
        in 1D time without cross-limb Lipschitz inflation or N-dimensional box blowup.
        """
        prof = self._active_profile if profile is None else profile
        if prof is None:
            return math.inf
        resolved_view = view
        if resolved_view is None:
            present = (
                self.pusher._present_joints(live_base) & self.pusher._present_joints(candidate)
                if adaptive_subset else None
            )
            resolved_view = self.pusher._resolve_view(present, adaptive_subset=adaptive_subset)
        if not resolved_view.geom_model.collisionPairs:
            return math.inf

        prof_names = list(prof.keys())
        pair_lever, lipschitz_ok = self.pusher._pair_lever_matrix(prof_names, resolved_view)

        def _eval_retarget_at(s_val: float) -> float:
            cmd_p, cmd_v = self._eval_profile_state(prof, s_val, live_base)
            lb_val, _ = self.pusher._min_profile_distance_certified_pair(
                cmd_p, cmd_v, candidate, velocity_limits,
                threshold_m=threshold_m, require_full_state=require_full_state,
                adaptive_subset=adaptive_subset, view=resolved_view,
                extra_margin_pairs=extra_margin_pairs,
                jerk_smoothing_s=jerk_smoothing_s,
            )
            return lb_val

        best_lb = math.inf
        key_pts = [t_lo]
        if t_hi - t_lo > 1e-9:
            key_pts.append(t_hi)
        if t_nom is not None and t_lo < t_nom < t_hi:
            key_pts.insert(0, t_nom)
        for kp in key_pts:
            dk = _eval_retarget_at(kp)
            if dk < threshold_m:
                return dk
            if dk < best_lb:
                best_lb = dk

        if t_hi - t_lo <= 1e-9:
            return best_lb
        if not lipschitz_ok:
            return -math.inf

        evals = len(key_pts)
        vmax_map = velocity_limits or {}
        stack: list[tuple[float, float]] = [(t_lo, t_hi)]
        while stack:
            sa, sb = stack.pop()
            sm = 0.5 * (sa + sb)
            h = 0.5 * (sb - sa)
            cmd_p_m, cmd_v_m = self._eval_profile_state(prof, sm, live_base)
            v_shift = np.zeros(len(prof_names), dtype=np.float64)
            for idx_j, name in enumerate(prof_names):
                _p0, v0_prev, _tgt, rem_prev, acc_prev, dur_j, vmax_j = prof[name]
                if dur_j <= sa:
                    continue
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
                v_shift[idx_j] = 4.0 * v_eff
            shift_pairs = (pair_lever @ v_shift) * h
            combined_margin = (
                shift_pairs if extra_margin_pairs is None else (extra_margin_pairs + shift_pairs)
            )
            # Cheap 1-eval precheck at cmd_p_m: if outer shift margin alone prevents certification
            # at this interval width h, subdivide immediately instead of spending dozens of inner evals.
            q_m = self.pusher._dict_to_q(cmd_p_m, require_full_state=require_full_state, view=resolved_view)
            pair_d_m = self.pusher._pair_distances_for_q(q_m, view=resolved_view)
            if float(np.min(pair_d_m)) < threshold_m:
                return float(np.min(pair_d_m))
            pre_lb = float(np.min(pair_d_m - combined_margin))
            if pre_lb < threshold_m:
                evals += 1
                if h <= min_half_ds_s or evals >= max_evals:
                    return min(best_lb, pre_lb)
                stack.append((sm, sb))
                stack.append((sa, sm))
                continue
            lb_outer, min_sampled = self.pusher._min_profile_distance_certified_pair(
                cmd_p_m, cmd_v_m, candidate, velocity_limits,
                threshold_m=threshold_m, require_full_state=require_full_state,
                adaptive_subset=adaptive_subset, view=resolved_view,
                extra_margin_pairs=combined_margin,
                jerk_smoothing_s=jerk_smoothing_s,
            )
            evals += 1
            if min_sampled < threshold_m:
                return min_sampled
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
        self.pusher._validate_view(view)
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
        if now_s is not None:
            if isinstance(now_s, bool) or not isinstance(now_s, (int, float)) or not math.isfinite(float(now_s)):
                raise ValueError('自碰撞校验时间戳 now_s 非有限或类型无效')
            now_s = float(now_s)
        movable_list = list(movable_joints)
        movable_set = frozenset(movable_list)
        vmax_guard = velocity_limits or {}
        if measured_vel is not None:
            for jname, jvel in measured_vel.items():
                if jname in self.pusher.joint_to_q and jvel is not None:
                    if not math.isfinite(float(jvel)):
                        raise ValueError(f'关节 {jname} 实测速度包含非有限值')
        refs = [p for p in (measured_pose, self._last_safe) if p is not None]
        live_base = measured_pose if measured_pose is not None else requested
        cmd_pos: dict[str, float] | None = None
        cmd_vel: dict[str, float] | None = None
        cmd_synced = False
        cmd_age_s = 0.10
        rt_publish_slack_s = 0.06
        rt_delivery_slack_s = 0.02
        cmd_applied_target: dict[str, float] | None = None
        cmd_unconfirmed: list[dict[str, float]] = []
        cmd_jerk_smoothing_s = 0.05
        cmd_stamp_fresh = False
        if controller_state:
            raw_jsm = controller_state.get('jerk_smoothing_s')
            if isinstance(raw_jsm, (int, float)) and not isinstance(raw_jsm, bool) and math.isfinite(raw_jsm) and 0.0 <= float(raw_jsm) <= 0.5:
                cmd_jerk_smoothing_s = float(raw_jsm)
            raw_stamp = controller_state.get('stamp_s')
            stamp_valid = (
                now_s is not None
                and not isinstance(now_s, bool)
                and math.isfinite(float(now_s))
                and isinstance(raw_stamp, (int, float))
                and not isinstance(raw_stamp, bool)
                and math.isfinite(float(raw_stamp))
            )
            if stamp_valid:
                raw_age_s = float(now_s) - float(raw_stamp)
                # Never trust missing, non-finite, stale (>150ms), or future (>20ms) command_state snapshots.
                if -0.02 <= raw_age_s <= 0.15:
                    cmd_stamp_fresh = True
                    cmd_age_s = max(0.015, max(0.0, raw_age_s) + rt_publish_slack_s + rt_delivery_slack_s)
            if cmd_stamp_fresh:
                raw_cp = controller_state.get('position')
                raw_cv = controller_state.get('velocity')
                if isinstance(raw_cp, dict) and raw_cp:
                    cmd_pos = raw_cp
                if isinstance(raw_cv, dict) and raw_cv:
                    cmd_vel = raw_cv
                cmd_synced = bool(controller_state.get('synced', False)) and cmd_pos is not None and cmd_vel is not None
                raw_applied = controller_state.get('applied_target')
                if isinstance(raw_applied, dict) and raw_applied:
                    cmd_applied_target = raw_applied
                raw_unconf = controller_state.get('unconfirmed_targets')
                if isinstance(raw_unconf, (list, tuple)):
                    cmd_unconfirmed = [t for t in raw_unconf if isinstance(t, dict) and t]

        # Fresh RT anchor: exact raw (cmd_pos, cmd_vel) snapshot from ~/command_state with either
        # 0 unconfirmed targets (cmd_synced) or all recent in-flight targets accounted for in history.
        cmd_target_stamp_ns = (
            int(controller_state.get('target_stamp_ns') or 0)
            if isinstance(controller_state, dict) else 0
        )
        # Only synthesize activation hold (applied_target = cmd_pos) when RT is truly stationary
        # on its activation pose at stamp_s (target_stamp_ns == 0 and zero velocity); any
        # unconfirmed targets sent since activation are still explicitly bounded via cmd_unconfirmed.
        if (
            cmd_stamp_fresh
            and cmd_applied_target is None
            and cmd_pos is not None
            and cmd_vel is not None
            and cmd_target_stamp_ns == 0
            and len(cmd_unconfirmed) <= 16
            and all(math.isfinite(float(v)) and abs(float(v)) <= 1e-4 for v in cmd_vel.values())
        ):
            cmd_applied_target = dict(cmd_pos)
        base_rt_tgt = cmd_applied_target or self._last_safe
        has_rt_anchor = (
            cmd_stamp_fresh
            and cmd_pos is not None
            and cmd_vel is not None
            and base_rt_tgt is not None
            and (cmd_synced or (cmd_applied_target is not None and 0 < len(cmd_unconfirmed) <= 16))
        )
        if not dry_run:
            self.last_rt_publish_slack_ns = int(round(rt_publish_slack_s * 1e9)) if has_rt_anchor else 0
            self.last_rt_max_age_ns = (
                int(round((rt_publish_slack_s + rt_delivery_slack_s) * 1e9))
                if has_rt_anchor else 0
            )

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

        # Build sound 2-corner RT envelope target bounds [target_min, target_max] and FIFO monotonicity
        # when ~/command_state is fresh so multi-joint continuous follow stays fast AND mathematically sound.
        rt_target_bounds: tuple[dict[str, float], dict[str, float], dict[str, int]] | None = None
        if has_rt_anchor:
            assert cmd_pos is not None and cmd_vel is not None and base_rt_tgt is not None
            all_tgts = [base_rt_tgt, *cmd_unconfirmed]
            t_min_map: dict[str, float] = {}
            t_max_map: dict[str, float] = {}
            t_ord_map: dict[str, int] = {}
            for jname in self.pusher.joint_to_q:
                if jname not in cmd_pos:
                    continue
                cp_j = float(cmd_pos[jname])
                vals = [float(t.get(jname, cp_j)) for t in all_tgts]
                t_min_map[jname] = min(vals)
                t_max_map[jname] = max(vals)
                if len(vals) <= 1 or (t_max_map[jname] - t_min_map[jname]) <= 1e-12:
                    t_ord_map[jname] = 0
                elif all(vals[k] <= vals[k + 1] + 1e-12 for k in range(len(vals) - 1)):
                    t_ord_map[jname] = 1
                elif all(vals[k] >= vals[k + 1] - 1e-12 for k in range(len(vals) - 1)):
                    t_ord_map[jname] = -1
                else:
                    t_ord_map[jname] = 0
            rt_target_bounds = (t_min_map, t_max_map, t_ord_map)

            # Prune settled joints from active_reachable_box using fresh RT state
            if active_reachable_box:
                still_moving: dict[str, tuple[float, float, float, float, float, float | None, float]] = {}
                for jname, entry in active_reachable_box.items():
                    if jname in cmd_pos and jname in cmd_vel:
                        cp = float(cmd_pos[jname])
                        cv = float(cmd_vel[jname])
                        if abs(cv) <= 1e-4 and all(abs(cp - float(t.get(jname, cp))) <= 1e-4 for t in all_tgts):
                            continue
                    still_moving[jname] = entry
                active_reachable_box = still_moving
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
                        self._rt_unconfirmed_drop_possible = False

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
                    ref_v = float(cmd_pos[j]) if (cmd_stamp_fresh and cmd_pos is not None and j in cmd_pos) else float(live_base.get(j, 0.0))
                    tol_v = 1e-5 if (cmd_stamp_fresh and cmd_pos is not None and j in cmd_pos) else 0.02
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
                    and measured_vel[j] is not None
                ):
                    mv_j = abs(float(measured_vel[j]))
                    vm_raw = float(vmax_guard.get(j, 1.0))
                    vm_j = vm_raw if (math.isfinite(vm_raw) and vm_raw > 0.0) else 1.0
                    if mv_j > min(0.05, 0.5 * vm_j) or mv_j > vm_j + 1e-9:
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

            # Case A-RT: Fresh RT anchor publishes a new unconfirmed target with bounded max_age_ns.
            # Because the new target may EITHER be applied within max_age_ns OR expire and be dropped
            # (leaving RT executing base_rt_tgt / cmd_unconfirmed), retain the FULL union reachable box
            # covering both branches until a later fresh command_state confirms settling.
            if has_rt_anchor:
                assert cmd_pos is not None and cmd_vel is not None and base_rt_tgt is not None
                all_rt_tgts = [base_rt_tgt, *cmd_unconfirmed]
                rt_box: dict[str, tuple[float, float, float, float, float, float | None, float]] = {}
                for name in self.pusher.joint_to_q:
                    vmax_j = float(vmax_map.get(name, 1.0))
                    if not math.isfinite(vmax_j) or vmax_j <= 0.0:
                        vmax_j = 1.0
                    if name in cmd_pos and name in cmd_vel:
                        cp = float(cmd_pos[name])
                        cv = float(cmd_vel[name])
                        tgt_new = float(safe_pose[name]) if name in safe_pose else cp
                        moving_or_pending = (
                            abs(cv) > 1e-4
                            or abs(tgt_new - cp) > 1e-6
                            or any(abs(float(t.get(name, cp)) - cp) > 1e-6 for t in all_rt_tgts)
                        )
                        if not moving_or_pending:
                            continue
                        hist_dev = (
                            min(
                                vmax_j * cmd_jerk_smoothing_s,
                                abs(cv) * cmd_jerk_smoothing_s + vmax_j * cmd_jerk_smoothing_s * cmd_jerk_smoothing_s,
                            )
                            if cmd_jerk_smoothing_s > 0.0 else 0.0
                        )
                        p_lo = cp - hist_dev
                        p_hi = cp + hist_dev
                        v_lo = cv
                        v_hi = cv
                        max_sd = 0.0
                        # Branch 1 (dropped new target): RT executes base_rt_tgt and any prior unconfirmed targets.
                        for t_map in all_rt_tgts:
                            t_k = float(t_map.get(name, cp))
                            ql, qh, vl, vh, sd_k = self._profile_box_after_target(
                                p_lo, p_hi, v_lo, v_hi, t_k, vmax_j
                            )
                            p_lo = min(p_lo, ql)
                            p_hi = max(p_hi, qh)
                            v_lo = min(v_lo, vl)
                            v_hi = max(v_hi, vh)
                            max_sd += sd_k
                        # Branch 2 (applied new target): RT switches from any state in Branch 1 to safe_pose.
                        ql, qh, vl, vh, sd_n = self._profile_box_after_target(
                            p_lo, p_hi, v_lo, v_hi, tgt_new, vmax_j
                        )
                        p_lo = min(p_lo, ql)
                        p_hi = max(p_hi, qh)
                        v_lo = min(v_lo, vl)
                        v_hi = max(v_hi, vh)
                        max_sd += sd_n
                        rt_box[name] = (
                            p_lo, p_hi, v_lo, v_hi, tgt_new, t_now, max_sd + cmd_jerk_smoothing_s
                        )
                    elif name in self._reachable_box:
                        rt_box[name] = self._reachable_box[name]
                self._active_profile = None
                self._active_profile_dur = 0.0
                self._active_profile_t_s = t_now
                self._profile_ambiguous = bool(rt_box)
                self._reachable_box = rt_box
                self._active_profile_floor = min(self._active_profile_floor, commit_floor)
                self._rt_unconfirmed_drop_possible = bool(rt_box)
                return

            # Case A: Starting from settled state without RT anchor -> keep clean 1D profile!
            if not self._profile_ambiguous and self._active_profile is None and not self._reachable_box:
                start_p: dict[str, float] = {}
                for name in self.pusher.joint_to_q:
                    if name not in safe_pose:
                        continue
                    if cmd_stamp_fresh and cmd_pos is not None and name in cmd_pos:
                        start_p[name] = float(cmd_pos[name])
                    elif self._last_safe is not None and name in self._last_safe:
                        start_p[name] = float(self._last_safe[name])
                    elif name in movable_set or not movable_set:
                        start_p[name] = float(live_base.get(name, safe_pose[name]))
                    else:
                        # Uncommanded joint without command_state: only launch profile if requested delta exceeds static encoder sag.
                        lv = float(live_base.get(name, safe_pose[name]))
                        start_p[name] = lv if abs(float(safe_pose[name]) - lv) > 0.02 else float(safe_pose[name])
                prof, dur = self._build_active_profile(start_p, None, safe_pose, velocity_limits)
                init_box: dict[str, tuple[float, float, float, float, float, float | None, float]] = {}
                for name, (p0, v0, tgt, _rem, _acc, dur_j, vmax_j) in prof.items():
                    if dur_j <= 1e-9:
                        continue
                    if abs(tgt - p0) <= 1e-6 and abs(v0) <= 1e-4:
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

                if not self._profile_ambiguous and self._active_profile is not None and name in self._active_profile:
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

        eff_jerk_smoothing_s = cmd_jerk_smoothing_s if controller_state is not None else 0.0

        def _check_inflight(
            cand: dict[str, float],
            win_thresh: float,
            cand_view: _CollisionView,
            cand_moving: frozenset[str] = frozenset(),
        ) -> bool:
            eff_win_thresh = min(win_thresh, active_profile_floor)
            if has_rt_anchor:
                if rt_target_bounds is None or cmd_pos is None or cmd_vel is None:
                    return False  # Fail closed
                t_min_map, t_max_map, t_ord_map = rt_target_bounds
                # Only controller-managed joints (present in `limits` or `movable_set`) appear in
                # ~/command_state; external subsystem joints (e.g. independent neck_*) are anchored
                # at live_base and must not fail-closed the RT envelope when they move.
                controller_managed = frozenset(limits.keys()) | movable_set
                d_rt = self._verify_rt_envelope_certified(
                    cmd_age_s, cmd_pos, cmd_vel, t_min_map, t_max_map,
                    live_base, cand, velocity_limits,
                    eff_win_thresh, require_full_state,
                    adaptive_subset=adaptive_subset, view=cand_view,
                    required_rt_joints=cand_moving & controller_managed,
                    target_order=t_ord_map,
                    jerk_smoothing_s=cmd_jerk_smoothing_s,
                )
                return d_rt >= eff_win_thresh
            if active_profile is not None and not profile_ambiguous and inflight_window is not None:
                t_lo_w, t_hi_w, t_nom_w = inflight_window
                d_win = self._verify_inflight_window_certified(
                    min(t_lo_w, active_profile_dur),
                    min(t_hi_w, active_profile_dur),
                    t_nom_w, live_base, cand, velocity_limits,
                    eff_win_thresh, require_full_state,
                    adaptive_subset=adaptive_subset, view=cand_view,
                    jerk_smoothing_s=eff_jerk_smoothing_s,
                )
                return d_win >= eff_win_thresh
            if active_reachable_box:
                d_box = self._verify_reachable_box_certified(
                    active_reachable_box, live_base, cand, velocity_limits,
                    eff_win_thresh, require_full_state, view=cand_view,
                    movable_set=movable_set if movable_list else None,
                    cmd_pos=(cmd_pos if cmd_stamp_fresh else None),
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
                        threshold_m=seg_thresh,
                    )
                    < seg_thresh
                ):
                    return False
                if (
                    self.pusher.min_profile_distance_certified(
                        ref_sw, None, cand_sw, velocity_limits,
                        threshold_m=seg_thresh, require_full_state=require_full_state,
                        adaptive_subset=adaptive_subset, view=cand_view,
                        jerk_smoothing_s=eff_jerk_smoothing_s,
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
                        jerk_smoothing_s=eff_jerk_smoothing_s,
                    )
                    < vel_thresh
                ):
                    return False
            win_thresh = recovery_floor if in_recovery else endpoint_thresh
            if not _check_inflight(cand_sw, win_thresh, cand_view, cand_moving):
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

        slow_deadline_s = time.perf_counter() + 0.020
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
            deadline_s=slow_deadline_s - 0.008,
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
                hold_view, hold_moving = _view_and_moving(hold_pose)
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
                            threshold_m=hold_seg_thresh,
                        ) >= hold_seg_thresh
                        and self.pusher.min_profile_distance_certified(
                            measured_pose, measured_vel, hold_pose, velocity_limits,
                            threshold_m=hold_seg_thresh, require_full_state=require_full_state,
                            adaptive_subset=adaptive_subset, view=hold_view,
                            jerk_smoothing_s=eff_jerk_smoothing_s,
                        ) >= hold_seg_thresh
                        and self.pusher.min_profile_distance_certified(
                            measured_pose, None, hold_pose, velocity_limits,
                            threshold_m=hold_seg_thresh, require_full_state=require_full_state,
                            adaptive_subset=adaptive_subset, view=hold_view,
                            jerk_smoothing_s=eff_jerk_smoothing_s,
                        ) >= hold_seg_thresh
                    )
                if hold_ok:
                    hold_ok = _check_inflight(hold_pose, hold_seg_thresh, hold_view, hold_moving)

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
                            jerk_smoothing_s=eff_jerk_smoothing_s,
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
                    if time.perf_counter() >= slow_deadline_s:
                        break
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
