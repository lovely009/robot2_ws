"""Unit and integration tests for Layer 2 self-collision soft position push-out."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from action_player.planner import ALIGN_MS, PlannerError, build_bvh_plan
from motor_hardware_interface.self_collision_pusher import (
    DEFAULT_L1_MARGIN_M,
    DEFAULT_L2_MARGIN_M,
    FollowCollisionGuard,
    SelfCollisionPusher,
    resolve_collision_assets,
)
from motor_hardware_interface.trajectory_planner import WorkbenchModel


TWO_SPHERE_URDF = """<robot name="two_sphere">
  <link name="base_link">
    <inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0 0 0"/><geometry><sphere radius="0.05"/></geometry></collision>
  </link>
  <link name="mid_link">
    <inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <link name="probe_link">
    <inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0.15 0 0"/><geometry><sphere radius="0.05"/></geometry></collision>
  </link>
  <joint name="j1" type="prismatic">
    <parent link="base_link"/><child link="mid_link"/>
    <axis xyz="1 0 0"/><limit lower="-0.2" upper="0.2" effort="5" velocity="2"/>
  </joint>
  <joint name="j2" type="prismatic">
    <parent link="mid_link"/><child link="probe_link"/>
    <axis xyz="0 1 0"/><limit lower="-0.2" upper="0.2" effort="5" velocity="2"/>
  </joint>
</robot>
"""


def _robot2_paths() -> tuple[Path, Path, Path]:
    src_root = Path(__file__).resolve().parents[2]
    model_dir = src_root / 'robot_description' / 'models' / 'robot2'
    return (
        model_dir / 'config' / 'motor_driver.yaml',
        model_dir / 'urdf' / 'robot2.urdf',
        model_dir / 'urdf' / 'robot2.srdf',
    )


def test_resolve_and_load_robot2_150_pairs():
    _, urdf, srdf = _robot2_paths()
    if not urdf.is_file() or not srdf.is_file():
        pytest.skip('robot2 assets not available')
    col_urdf, col_srdf = resolve_collision_assets(urdf)
    assert Path(col_urdf).name == 'robot2.rl.urdf'
    assert Path(col_srdf).name == 'robot2.srdf'

    pusher = SelfCollisionPusher(urdf, col_urdf, col_srdf)
    assert pusher.active_pair_count == 204
    assert pusher.min_distance({}) > 0.05


def test_push_pose_resolves_penetration_and_respects_active_set_limits(tmp_path: Path):
    urdf = tmp_path / 'two_sphere.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    assert pusher.active_pair_count == 1

    # Raw pose at j1 = -0.048 -> surface distance = 2 mm (< 15 mm L2 margin)
    limits = {'j1': (-0.2, 0.2), 'j2': (-0.2, 0.2)}
    pushed, ok, d_final = pusher.push_pose(
        {'j1': -0.048, 'j2': 0.0},
        ['j1', 'j2'],
        limits,
        margin_m=DEFAULT_L2_MARGIN_M,
        min_accept_margin_m=DEFAULT_L1_MARGIN_M,
    )
    assert ok is True
    assert d_final >= DEFAULT_L2_MARGIN_M - 5e-4
    # Must push j1 positively away from obstacle (to >= -0.035)
    assert pushed['j1'] >= -0.0355

    # Active-set limit pinning: pin j1 upper bound at -0.046 (cannot move +X), so j2 slides around +Y or fails cleanly
    pinned_limits = {'j1': (-0.2, -0.046), 'j2': (-0.2, 0.2)}
    pushed_p, ok_p, d_p = pusher.push_pose(
        {'j1': -0.048, 'j2': 0.01},
        ['j1', 'j2'],
        pinned_limits,
        margin_m=DEFAULT_L2_MARGIN_M,
        min_accept_margin_m=DEFAULT_L1_MARGIN_M,
    )
    assert pushed_p['j1'] <= -0.046 + 1e-9
    assert ok_p is True
    assert d_p >= DEFAULT_L1_MARGIN_M - 5e-4
    assert pushed_p['j2'] > 0.01  # slid smoothly along j2!


def test_follow_collision_guard_hysteresis_and_hold_last_safe(tmp_path: Path):
    urdf = tmp_path / 'two_sphere.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    guard = FollowCollisionGuard(
        pusher, l2_margin_m=0.015, l1_margin_m=0.010, hysteresis_m=0.002, max_call_delta_rad=0.05
    )
    limits = {'j1': (-0.2, 0.2), 'j2': (-0.2, 0.2)}

    # 1) Safe target (d = 30mm) passes through unmodified and records last_safe
    p0, mod0, held0 = guard.guard({'j1': -0.02, 'j2': 0.0}, ['j1'], limits, now_s=0.0)
    assert not mod0 and not held0 and p0['j1'] == pytest.approx(-0.02)

    # 2) Target enters 15mm margin (d = 5mm) -> smoothly pushed to >= 15mm
    p1, mod1, held1 = guard.guard({'j1': -0.045, 'j2': 0.0}, ['j1'], limits, now_s=1.0)
    assert mod1 and not held1
    assert pusher.min_distance(p1) >= 0.0145

    # 3) Hysteresis: target at d = 16mm (between 15mm and 15+2=17mm) stays guarded
    p2, mod2, held2 = guard.guard({'j1': -0.034, 'j2': 0.0}, ['j1'], limits, now_s=2.0)
    assert mod2 and not held2
    # Target beyond 17mm (d = 20mm) releases guard cleanly
    p3, mod3, held3 = guard.guard({'j1': -0.030, 'j2': 0.0}, ['j1'], limits, now_s=3.0)
    assert not mod3 and not held3 and p3['j1'] == pytest.approx(-0.030)

    # 4) Unconverged target (movable joint pinned in deep collision) holds last_safe!
    trapped_limits = {'j1': (-0.08, -0.06), 'j2': (-0.2, 0.2)}
    p_hold, mod_h, held_h = guard.guard({'j1': -0.07, 'j2': 0.0}, ['j1'], trapped_limits, now_s=4.0)
    assert mod_h and held_h
    assert p_hold['j1'] == pytest.approx(-0.030)

    # 5) First-call unconverged deep collision (-20mm overlap) MUST fail closed (never pass through!)
    fresh_guard = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010)
    with pytest.raises(ValueError, match='自碰撞风险'):
        fresh_guard.guard({'j1': -0.07, 'j2': 0.0}, ['j1'], trapped_limits)

    # 6) Clean endpoints sweeping straight through obstacle (j1: +0.0 -> -0.30, passing -0.15!) must be caught!
    sweep_guard = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010)
    wide_lim = {'j1': (-0.35, 0.2), 'j2': (-0.2, 0.2)}
    sweep_guard.guard({'j1': 0.0, 'j2': 0.0}, ['j1'], wide_lim)
    p_sw, mod_sw, held_sw = sweep_guard.guard({'j1': -0.30, 'j2': 0.0}, ['j1'], wide_lim)
    assert mod_sw and held_sw
    assert p_sw['j1'] == pytest.approx(0.0)


def test_align_segment_through_obstacle_is_held_and_partial_assets_fail_closed(tmp_path: Path):
    urdf = tmp_path / 'two_sphere_wide.urdf'
    urdf.write_text(TWO_SPHERE_URDF.replace('lower="-0.2"', 'lower="-0.35"'), encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    groups = [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['j1']}]

    # Start base_pose at j1=0.0 (+50mm clearance), BVH waypoint at j1=-0.30 (+50mm clearance on far side):
    # Align segment would sweep through j1=-0.15 (-100mm overlap) -> MUST clamp/hold at base without blocking!
    motion = {'joint_names': ['j1'], 'frame_time': 0.1, 'positions': [[-0.30], [-0.30]]}
    plan = build_bvh_plan(
        motion,
        ['j1'],
        groups,
        {'j1': 2.0},
        align_ms=ALIGN_MS,
        speed=1.0,
        collision_pusher=pusher,
        base_pose={'j1': 0.0, 'j2': 0.0},
        joint_limits_map={'j1': (-0.35, 0.2)},
    )
    assert plan.collision_clamped is True
    for pt in plan.points:
        assert pt.positions[0] == pytest.approx(0.0)
    pos_arr = np.array([pt.positions for pt in plan.points], dtype=np.float64)
    vel_arr = np.array([pt.velocities for pt in plan.points], dtype=np.float64)
    acc_arr = np.array([pt.accelerations for pt in plan.points], dtype=np.float64)
    t_arr = np.array([pt.time_from_start_ns * 1e-9 for pt in plan.points], dtype=np.float64)
    ok_q, _, _ = pusher.verify_quintic_clearance(
        pos_arr, vel_arr, acc_arr, t_arr, ['j1'],
        base_pose={'j1': 0.0, 'j2': 0.0}, adaptive_subset=True, ignore_static=True,
    )
    assert ok_q is True

    # Incomplete collision asset pair (.rl.urdf without .srdf) MUST raise ValueError (fail closed)
    (tmp_path / 'broken.urdf').write_text(TWO_SPHERE_URDF, encoding='utf-8')
    (tmp_path / 'broken.rl.urdf').write_text(TWO_SPHERE_URDF, encoding='utf-8')
    with pytest.raises(ValueError, match='碰撞资产'):
        resolve_collision_assets(tmp_path / 'broken.urdf')

    # Required model (robot2) missing BOTH .rl.urdf and .srdf MUST also fail closed
    req_dir = tmp_path / 'missing_robot2'
    req_dir.mkdir()
    (req_dir / 'robot2.urdf').write_text(TWO_SPHERE_URDF, encoding='utf-8')
    with pytest.raises(ValueError, match='碰撞资产'):
        resolve_collision_assets(req_dir / 'robot2.urdf')


def test_bvh_plan_pushes_out_collision_and_clamps_when_trapped(tmp_path: Path):
    urdf = tmp_path / 'two_sphere.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    groups = [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['j1']}]

    # 30Hz BVH dipping into collision (j1 reaches -0.048 -> d=2mm) then returning to 0.0
    n_pts = 30
    ft = 1.0 / 30.0
    pos = [[-0.048 * math.sin(math.pi * i / (n_pts - 1))] for i in range(n_pts)]
    motion = {'joint_names': ['j1'], 'frame_time': ft, 'positions': pos}
    plan = build_bvh_plan(
        motion,
        ['j1'],
        groups,
        {'j1': 2.0},
        align_ms=ALIGN_MS,
        speed=1.0,
        collision_pusher=pusher,
        base_pose={'j2': 0.0},
        joint_limits_map={'j1': (-0.2, 0.2)},
    )
    # Dense 200Hz quintic verification passed -> every waypoint stays >= 2cm clear!
    for pt in plan.points:
        assert pusher.min_distance({'j1': pt.positions[0], 'j2': 0.0}) >= DEFAULT_L1_MARGIN_M - 5e-4

    # Trapped limits (j1 upper bound pinned at -0.042 -> 8mm inside buffer): MUST clamp without blocking,
    # stay inside box limits, and strictly preserve clearance (>= 8.0mm, zero downward creep).
    plan_trapped = build_bvh_plan(
        motion,
        ['j1'],
        groups,
        {'j1': 2.0},
        align_ms=ALIGN_MS,
        speed=1.0,
        collision_pusher=pusher,
        base_pose={'j1': -0.042, 'j2': 0.0},
        joint_limits_map={'j1': (-0.2, -0.042)},
    )
    assert plan_trapped.collision_clamped is True
    for pt in plan_trapped.points:
        assert pt.positions[0] <= -0.042 + 1e-9
        assert pusher.min_distance({'j1': pt.positions[0], 'j2': 0.0}) >= 0.008 - 1e-4
    ok_trapped, d_trapped, _ = pusher.verify_quintic_clearance(
        np.array([pt.positions for pt in plan_trapped.points], dtype=np.float64),
        np.array([pt.velocities for pt in plan_trapped.points], dtype=np.float64),
        np.array([pt.accelerations for pt in plan_trapped.points], dtype=np.float64),
        np.array([pt.time_from_start_ns * 1e-9 for pt in plan_trapped.points], dtype=np.float64),
        ['j1'],
        base_pose={'j1': -0.042, 'j2': 0.0},
        adaptive_subset=True,
        min_margin_m=0.008 + 3e-4 - 1e-9,
        ignore_static=True,
    )
    assert ok_trapped is True and d_trapped >= 0.008 - 1e-4

    # Pathological cases where box limits force physical penetration (out-of-box start or missing base_pose joint)
    # MUST NOT return an uncertified penetrating trajectory!
    with pytest.raises(PlannerError) as exc_outbox:
        build_bvh_plan(
            {'joint_names': ['j1'], 'frame_time': 0.1, 'positions': [[-0.06], [-0.06]]},
            ['j1'],
            groups,
            {'j1': 2.0},
            align_ms=ALIGN_MS,
            speed=1.0,
            collision_pusher=pusher,
            base_pose={'j1': -0.038, 'j2': 0.0},
            joint_limits_map={'j1': (-0.2, -0.05)},
        )
    assert exc_outbox.value.code == 'self_collision'

    with pytest.raises(PlannerError) as exc_missing:
        build_bvh_plan(
            motion,
            ['j1'],
            groups,
            {'j1': 2.0},
            align_ms=ALIGN_MS,
            speed=1.0,
            collision_pusher=pusher,
            base_pose={'j2': 0.0},
            joint_limits_map={'j1': (-0.2, -0.055)},
        )
    assert exc_missing.value.code == 'self_collision'


def test_workbench_model_robot2_auto_loads_follow_collision_guard():
    driver, urdf, srdf = _robot2_paths()
    if not driver.is_file() or not urdf.is_file() or not srdf.is_file():
        pytest.skip('robot2 assets not available')
    wm = WorkbenchModel(str(driver), str(urdf))
    assert wm.collision_pusher is not None
    assert wm.follow_collision_guard is not None
    assert wm.collision_pusher.active_pair_count == 204

    # Push a colliding robot2 pose (right arm swung tightly into torso/pelvis) out of 15mm cushion
    box_lim = {n: (wm.limits[n][0], wm.limits[n][1]) for n in wm.joint_names}
    pose = {n: 0.0 for n in wm.joint_names}
    pose['right_shoulder_pitch'] = -0.35
    pose['right_shoulder_roll'] = 0.08
    pose['right_shoulder_yaw'] = -0.8
    pose['right_elbow_pitch'] = -1.2
    raw_d = wm.collision_pusher.min_distance(pose)
    if raw_d < DEFAULT_L2_MARGIN_M:
        pushed, ok, final_d = wm.collision_pusher.push_pose(
            pose,
            ['right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow_pitch'],
            box_lim,
            workspace=wm.workspace,
        )
        assert ok is True
        assert final_d >= DEFAULT_L1_MARGIN_M - 5e-4
        assert final_d > raw_d


def test_host_trajectory_launch_collision_parameters():
    import importlib.util
    launch_path = Path(__file__).resolve().parents[1] / 'launch' / 'host_trajectory.launch.py'
    spec = importlib.util.spec_from_file_location('host_trajectory_launch', launch_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    _, urdf, srdf = _robot2_paths()
    if not urdf.is_file() or not srdf.is_file():
        pytest.skip('robot2 assets not available')
    col_urdf, col_srdf = resolve_collision_assets(urdf)
    params = mod.controller_parameters(
        ['left_shoulder_pitch'], str(urdf),
        collision_urdf=col_urdf, collision_srdf=col_srdf, collision_enabled=False,
    )
    gp = params['/host_control/gravity_controller']['ros__parameters']
    assert gp['collision_urdf_file'] == col_urdf
    assert gp['collision_srdf_file'] == col_srdf
    assert gp['collision_margin_m'] == pytest.approx(0.02)
    assert gp['collision_enabled'] is False


def test_subset_motor_ids_uses_full_measured_posture_and_fails_closed_if_missing(tmp_path: Path):
    from builtin_interfaces.msg import Duration, Time
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from motor_hardware_interface.control_subset import materialize_control_subset

    driver, urdf, srdf = _robot2_paths()
    if not driver.is_file() or not urdf.is_file() or not srdf.is_file():
        pytest.skip('robot2 assets not available')

    # Materialize a real right-arm-only subset using production control_subset helper
    full_wm = WorkbenchModel(str(driver), str(urdf))
    right_arm_joints = {'right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow_pitch'}
    subset_ids = sorted({
        full_wm.model.actuator_ids[act]
        for g in full_wm.model.groups if set(g.joints) <= right_arm_joints for act in g.actuators
    })
    sub_driver = materialize_control_subset(str(driver), ','.join(map(str, subset_ids)), str(tmp_path))

    sub_wm = WorkbenchModel(str(sub_driver), str(urdf))
    assert 'waist_roll' not in sub_wm.joint_names
    assert sub_wm.collision_pusher is not None

    # Find a right_shoulder_roll angle that is >15mm clear at neutral waist_roll=0,
    # yet collides (<10mm) when real waist_roll=0.261799 rad (15 deg) leans into the right arm!
    waist_tilt = 0.261799
    target_roll = None
    target_pitch = 0.0
    for pitch in (0.0, -0.2, 0.2):
        for cand in np.linspace(-0.35, 0.35, 71):
            pose_neutral = {n: 0.0 for n in full_wm.joint_names}
            pose_neutral['right_shoulder_pitch'] = float(pitch)
            pose_neutral['right_shoulder_roll'] = float(cand)
            pose_tilted = dict(pose_neutral)
            pose_tilted['waist_roll'] = waist_tilt
            if (
                sub_wm.collision_pusher.min_distance(pose_neutral) >= 0.015
                and sub_wm.collision_pusher.min_distance(pose_tilted) < 0.0
            ):
                target_roll = float(cand)
                target_pitch = float(pitch)
                break
        if target_roll is not None:
            break
    assert target_roll is not None, 'expected waist_roll tilt collision configuration on robot2'

    now_ns = 10_000_000_000
    stamp = Time(sec=10, nanosec=0)

    # Case A: Feedback missing uncontrolled joints (waist_roll / scapula absent) adaptively
    # excludes links downstream of absent joints ("不在就不参与") without blocking online joints!
    partial_js = JointState()
    partial_js.header.stamp = stamp
    partial_js.name = list(sub_wm.joint_names)
    partial_js.position = [0.0] * len(sub_wm.joint_names)
    partial_js.velocity = [0.0] * len(sub_wm.joint_names)
    partial_js.effort = [0.0] * len(sub_wm.joint_names)
    measured_partial = sub_wm.feedback(partial_js, now_ns)
    target_msg = JointState()
    target_msg.header.stamp = stamp
    target_msg.name = ['right_shoulder_roll']
    target_msg.position = [0.0]
    out_partial = sub_wm.joint_target(target_msg, measured_partial, now_ns)
    assert out_partial.position[sub_wm.joint_names.index('right_shoulder_roll')] == pytest.approx(0.0)

    # Case B: Full /joint_states feedback with real waist_roll=0.261799 is preserved and rejects colliding move!
    full_js = JointState()
    full_js.header.stamp = stamp
    full_js.name = list(full_wm.joint_names)
    full_js.position = [waist_tilt if n == 'waist_roll' else 0.0 for n in full_wm.joint_names]
    full_js.velocity = [0.0] * len(full_wm.joint_names)
    full_js.effort = [0.0] * len(full_wm.joint_names)
    measured_full = sub_wm.feedback(full_js, now_ns)

    traj = JointTrajectory()
    traj.header.stamp = stamp
    traj.joint_names = ['right_shoulder_pitch', 'right_shoulder_roll']
    traj.points = [
        JointTrajectoryPoint(
            positions=[target_pitch, target_roll],
            velocities=[0.0, 0.0],
            time_from_start=Duration(sec=1, nanosec=0),
        ),
    ]
    out_clamped = sub_wm.joint_trajectory(traj, measured_full, now_ns)
    idx_pitch = out_clamped.joint_names.index('right_shoulder_pitch')
    idx_roll = out_clamped.joint_names.index('right_shoulder_roll')
    assert out_clamped.points[-1].positions[idx_pitch] == pytest.approx(0.0)
    assert out_clamped.points[-1].positions[idx_roll] == pytest.approx(0.0)
    assert '自碰撞' in sub_wm.last_clamp_notice


def test_follow_guard_catches_lagged_measured_sweep_and_independent_axis_l_path(tmp_path: Path):
    urdf = tmp_path / 'two_sphere_wide2.urdf'
    urdf.write_text(
        TWO_SPHERE_URDF.replace('lower="-0.2"', 'lower="-0.35"').replace('upper="0.2"', 'upper="0.35"'),
        encoding='utf-8',
    )
    pusher = SelfCollisionPusher(urdf, urdf)
    wide_lim = {'j1': (-0.35, 0.35), 'j2': (-0.35, 0.35)}

    # Case A: Call #2 when robot live measured_pose lagged behind _last_safe.
    # Call #1: measured=(0.0, 0.35) -> target=(-0.30, 0.35) (clear along top!).
    # Call #2: robot lagged at measured=(0.0, 0.0), target=(-0.30, 0.0).
    # _last_safe -> target is clear ((-0.30, 0.35)->(-0.30, 0.0)), BUT live measured -> target sweeps -100mm!
    guard = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010, max_call_delta_rad=0.5)
    p1, mod1, held1 = guard.guard(
        {'j1': -0.30, 'j2': 0.35}, ['j1', 'j2'], wide_lim,
        measured_pose={'j1': 0.0, 'j2': 0.35},
    )
    assert not mod1 and not held1 and p1 == {'j1': -0.30, 'j2': 0.35}
    with pytest.raises(ValueError, match='自碰撞风险'):
        # Both pushed and holding _last_safe (-0.30, 0.35) from (0,0) have an L-path leg through (-0.15, 0)!
        guard.guard(
            {'j1': -0.30, 'j2': 0.0}, ['j1', 'j2'], wide_lim,
            measured_pose={'j1': 0.0, 'j2': 0.0},
        )

    # Case B: Independent per-axis PositionProfile L-path drift.
    # measured=(-0.30, 0.35) -> requested=(0.0, 0.02):
    # Closest point on diagonal to (-0.15, 0) has surface clearance > +20mm and both corners are > +50mm clear,
    # YET L-path leg (-0.30, 0.02) -> (0, 0.02) passes straight through (-0.15, 0.02) (-80mm overlap)!
    d_diag_only = pusher.min_linear_segment_distance(
        {'j1': -0.30, 'j2': 0.35}, {'j1': 0.0, 'j2': 0.02}, samples=8, check_axis_corners=False
    )
    d_with_l_path = pusher.min_linear_segment_distance(
        {'j1': -0.30, 'j2': 0.35}, {'j1': 0.0, 'j2': 0.02}, samples=8, check_axis_corners=True
    )
    assert d_diag_only > 0.02
    assert d_with_l_path < -0.05


def test_cached_interval_rejects_cubic_fallback_collision_when_quintic_clears(tmp_path: Path):
    from motor_hardware_interface.trajectory_planner import Axis

    urdf = tmp_path / 'two_sphere_interval.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)

    # Construct a minimal WorkbenchModel shell around two_sphere to test _interval() directly
    wm = object.__new__(WorkbenchModel)
    wm.joint_names = ['j1', 'j2']
    wm.limits = {'j1': (-0.2, 0.2, 2.0, 5.0), 'j2': (-0.2, 0.2, 2.0, 5.0)}
    wm.workspace = None
    wm.active_workspace_groups = lambda groups=None: {}
    wm.collision_pusher = pusher
    wm._last_measured_full = {}

    # Symmetric curve around u=0.5: p0 = p1 = -0.022 (d=28mm), v0 = -0.06, v1 = +0.06, dt = 1.0:
    # Cubic Hermite midpoint = -0.022 + (v0 - v1)/8 = -0.037 (d = 13mm < 20mm)!
    # With a0 = +0.8, a1 = +0.8 -> quintic stays >= 25mm everywhere while cubic dips to 13mm (< 20mm)!
    before = {'j1': Axis(-0.022, -0.06, 0.0), 'j2': Axis(0.0, 0.0, 0.0)}
    after = {'j1': Axis(-0.022, 0.06, 0.0), 'j2': Axis(0.0, 0.0, 0.0)}
    before_a = {'j1': 0.8, 'j2': 0.0}
    after_a = {'j1': 0.8, 'j2': 0.0}

    ok_q, d_q = pusher.verify_segment_clearance(
        np.array([-0.022, 0.0]), np.array([-0.06, 0.0]), np.array([0.8, 0.0]),
        np.array([-0.022, 0.0]), np.array([0.06, 0.0]), np.array([0.8, 0.0]),
        1.0, ['j1', 'j2'], linear=False, sample_hz=200.0,
    )
    ok_c, d_c = pusher.verify_segment_clearance(
        np.array([-0.022, 0.0]), np.array([-0.06, 0.0]), None,
        np.array([-0.022, 0.0]), np.array([0.06, 0.0]), None,
        1.0, ['j1', 'j2'], linear=False, sample_hz=200.0,
    )
    assert ok_q is True and d_q >= 0.024
    assert ok_c is False and d_c < DEFAULT_L1_MARGIN_M

    with pytest.raises(ValueError, match='自碰撞风险'):
        wm._interval(before, after, 1.0, linear=False, before_accel=before_a, after_accel=after_a)


def test_follow_guard_catches_exact_position_profile_penetration_when_diagonal_and_l_paths_clear(
    tmp_path: Path,
):
    urdf = tmp_path / 'two_sphere_profile.urdf'
    urdf.write_text(
        TWO_SPHERE_URDF.replace('lower="-0.2"', 'lower="-0.5"').replace('upper="0.2"', 'upper="0.5"'),
        encoding='utf-8',
    )
    pusher = SelfCollisionPusher(urdf, urdf)
    # Obstacle at (-0.15, 0.0) with combined sphere radius 0.10m.
    # Start=(-0.35, -0.15) -> Target=(0.45, 0.15):
    # - Straight diagonal passes j1=-0.15 at j2=-0.075? Shift start to (-0.30, -0.18), target=(0.30, 0.06)?
    # Even simpler: start=(-0.30, -0.16), target=(0.30, 0.16):
    #   j1 delta = +0.60, j2 delta = +0.32.
    #   Diagonal midpoint at j1=-0.15 is u=0.25 -> j2=-0.08 -> dist to (-0.15,0) = 0.08 < 0.10.
    # Instead use asymmetric velocity limits so diagonal & both L-paths stay > 45mm clear,
    # while faster j2 reaches 0.0 right as slower j1 reaches -0.15!
    # Start = (-0.30, -0.16), Target = (0.0, 0.16)? Wait: diagonal passes (-0.15, 0.0)!
    # Move Target to (0.05, -0.16) no; use Start = (-0.35, -0.20), Target = (0.35, 0.0):
    # Let's place Start = (-0.30, 0.25), Target = (0.20, -0.25)? Diagonal at j1=-0.15 has u=0.3 -> j2=0.10 (d=0).
    # Place Start = (-0.30, 0.30), Target = (0.30, -0.15):
    #   - Diagonal at j1=-0.15 is u=0.25 -> j2 = 0.30 - 0.1125 = +0.1875 (surface d >= +80mm!)
    #   - L-path 1 (j1 first): (-0.30, 0.30)->(0.30, 0.30)->(0.30, -0.15) -> min surface d >= +200mm!
    #   - L-path 2 (j2 first): (-0.30, 0.30)->(-0.30, -0.15)->(0.30, -0.15) -> min surface d >= +50mm!
    #   - NOW run PositionProfile with vmax_j1 = 0.4, vmax_j2 = 0.8 (amax = 2*vmax):
    #     j2 finishes 0.45m much faster than j1 finishes 0.60m, crossing j2=0.0 right as j1 crosses -0.15!
    start = {'j1': -0.30, 'j2': 0.30}
    target = {'j1': 0.30, 'j2': -0.15}
    vel_lim = {'j1': 0.4, 'j2': 1.2}
    # Check exact timing: at t where j1(t) = -0.15 (dist=0.15, a=0.8, v_max=0.4 -> t_accel=0.5 gives d=0.10, +0.125s -> t=0.625s):
    # Pick vmax_j2 so j2(0.625) = 0.0 (dist=0.30 in 0.625s, with a=2*v -> v ~ 0.85)!
    # Tune vel_lim['j2'] precisely so j2 passes ~0.0 right when j1 passes -0.15:
    vel_lim = {'j1': 0.4, 'j2': 0.72}
    d_lin_l = pusher.min_linear_segment_distance(start, target, samples=8, check_axis_corners=True)
    d_prof = pusher.min_profile_distance(start, None, target, vel_lim)
    assert d_lin_l >= 0.045, f'expected diagonal & L-paths clear (>=45mm), got {d_lin_l}'
    assert d_prof < -0.05, f'expected exact PositionProfile penetration (<-50mm), got {d_prof}'

    # FollowCollisionGuard MUST clamp/hold at safe start instead of passing through penetration or rejecting!
    guard = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010, max_call_delta_rad=1.0)
    limits = {'j1': (-0.5, 0.5), 'j2': (-0.5, 0.5)}
    out_prof, mod_prof, held_prof = guard.guard(
        target, ['j1'], limits,
        measured_pose=start, velocity_limits=vel_lim,
    )
    assert mod_prof and held_prof
    assert out_prof == start
    assert pusher.min_profile_distance(start, None, out_prof, vel_lim) >= 0.010 - 3e-4


def test_workbench_control_cached_trajectory_revalidates_all_segments_when_uncontrolled_joint_moves(
    tmp_path: Path,
):
    """Reproduces controller-switch delay where uncontrolled j2 shifts 0.17 -> 0.0 before cached build #2."""
    from builtin_interfaces.msg import Duration, Time
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from motor_hardware_interface.trajectory_planner import Axis, HOLD_COMPLIANCE_RAD

    urdf = tmp_path / 'two_sphere_cache.urdf'
    urdf.write_text(
        TWO_SPHERE_URDF.replace('lower="-0.2"', 'lower="-0.35"').replace('upper="0.2"', 'upper="0.35"'),
        encoding='utf-8',
    )
    drv = tmp_path / 'two_sphere_cache_driver.yaml'
    drv.write_text(
        'motor_hardware:\n'
        '  motors:\n'
        '    m1: {id: 1, joint: j1, command: {kp: 20, kd: 1}}\n',
        encoding='utf-8',
    )
    pusher = SelfCollisionPusher(urdf, urdf)

    # Real WorkbenchModel controlling ONLY j1 while j2 is uncontrolled
    wm = WorkbenchModel(str(drv), str(urdf))
    wm.collision_pusher = pusher
    wm._last_measured_full = {'j1': 0.0, 'j2': 0.17}

    # 2-segment trajectory: P[0] = j1=0.0 (safe), P[1] = j1=-0.15 (safe at j2=0.17, -100mm at j2=0.0!)
    now_ns = 10_000_000_000
    msg = JointTrajectory()
    msg.header.stamp = Time(sec=10, nanosec=0)
    msg.joint_names = ['j1']
    msg.points = [
        JointTrajectoryPoint(positions=[0.0], velocities=[0.0], time_from_start=Duration(sec=0, nanosec=500_000_000)),
        JointTrajectoryPoint(positions=[-0.15], velocities=[0.0], time_from_start=Duration(sec=1, nanosec=500_000_000)),
    ]

    # Exercise the exact cache closure pattern from WorkbenchControl._on_joint_trajectory
    from motor_hardware_interface.workbench_control import WorkbenchControl
    ctrl = object.__new__(WorkbenchControl)
    ctrl.mapping = wm
    ctrl._id = 0
    ctrl._runs = []
    ctrl._input_floor_ns = 0
    ctrl._pending_enable_hold = False

    captured = {}

    class _FakeClock:
        def now(self):
            class _T:
                nanoseconds = now_ns
            return _T()

    ctrl.get_clock = lambda: _FakeClock()
    ctrl._state = lambda tid: None
    ctrl._reject_input = lambda reason, state=None: captured.setdefault('reject', str(reason))
    ctrl._submit = lambda mode, build, state=None, raw_linear=False: captured.setdefault('build', build)

    ctrl._on_joint_trajectory(msg)
    build = captured['build']

    # Call #1: j2 = 0.17 -> both segments clear, trajectory cached
    measured = {'j1': Axis(0.0, 0.0, 0.0)}
    out1 = build(measured, now_ns)
    assert len(out1.points) == 2

    # Controller switching delay: uncontrolled j2 shifts from 0.17 -> 0.0!
    wm._last_measured_full = {'j1': 0.0, 'j2': 0.0}
    # Call #2 MUST invalidate cache and clamp segment 2 (hold at j1=0.0 instead of reaching -0.15)!
    out2 = build(measured, now_ns)
    assert len(out2.points) == 2
    for pt in out2.points:
        assert pt.positions[0] == pytest.approx(0.0)
    ok_out2, d_out2, _, _, _, _ = pusher.verify_trajectory_clearance_detailed(
        np.array([0.0], dtype=np.float64),
        np.array([0.0], dtype=np.float64),
        np.array([pt.positions for pt in out2.points], dtype=np.float64),
        np.array([pt.velocities for pt in out2.points], dtype=np.float64),
        None,
        np.array([pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in out2.points], dtype=np.float64),
        ['j1'],
        base_pose={'j1': 0.0, 'j2': 0.0},
        adaptive_subset=True,
        ignore_static=True,
    )
    assert ok_out2 is True and d_out2 >= DEFAULT_L1_MARGIN_M - 3e-4
    assert '自碰撞' in wm.last_clamp_notice
    # Call #3 with unchanged posture reuses the clamped cache entry safely and preserves the notice
    out3 = build(measured, now_ns)
    assert [pt.positions[0] for pt in out3.points] == [pytest.approx(0.0), pytest.approx(0.0)]
    assert '自碰撞' in wm.last_clamp_notice


def test_workbench_control_subset_reads_production_external_full_state_sources(tmp_path: Path):
    """Verifies BOTH production subset full-body state sources on robot2 motor_ids=17 (HIL /joint_states & real HW /motor/motion+/neck/state)."""
    import time
    import yaml
    from builtin_interfaces.msg import Time
    from firmware_msgs.msg import MotorMotionStateArray, MotorMotionStateTarget, NeckServoState
    from sensor_msgs.msg import JointState
    from robot_transmission import Axis, Model
    from motor_hardware_interface.control_subset import materialize_control_subset
    from motor_hardware_interface.workbench_control import WorkbenchControl

    driver, urdf, srdf = _robot2_paths()
    if not driver.is_file() or not urdf.is_file() or not srdf.is_file():
        pytest.skip('robot2 assets not available')

    full_model = Model.load(str(driver))
    sub_driver = materialize_control_subset(str(driver), '17', str(tmp_path))
    sub_wm = WorkbenchModel(str(sub_driver), str(urdf))
    assert len(sub_wm.joint_names) == 1

    now_ns = 10_000_000_000
    stamp = Time(sec=10, nanosec=0)
    ctrl_js = JointState()
    ctrl_js.header.stamp = stamp
    ctrl_js.name = list(sub_wm.joint_names)
    ctrl_js.position = [0.0]
    ctrl_js.velocity = [0.0]
    ctrl_js.effort = [0.0]

    # Build lightweight WorkbenchControl instance to exercise _collect_external_full_positions + _measured
    import threading
    ctrl = object.__new__(WorkbenchControl)
    ctrl._feedback_lock = threading.Lock()
    ctrl._limits_confirmed = True
    ctrl._apply_joint_limits = lambda: None
    ctrl.mapping = sub_wm
    ctrl._feedback = ctrl_js
    ctrl._feedback_received = time.monotonic()
    ctrl._ext_joint_positions = {}
    ctrl._ext_motion = None
    ctrl._ext_motion_received = 0.0

    class _FakeClock:
        def now(self):
            class _T:
                nanoseconds = now_ns
            return _T()

    ctrl.get_clock = lambda: _FakeClock()

    # Path A: HIL / Simulation / independent neck /joint_states source
    ctrl._full_model = None
    ctrl._full_can_id_to_actuator = {}
    ext_js = JointState()
    ext_js.header.stamp = stamp
    ext_js.name = list(full_model.joint_names) + ['neck_yaw', 'neck_pitch', 'neck_roll']
    ext_js.position = [0.0] * len(ext_js.name)
    ctrl._on_external_joint_states(ext_js)

    measured_hil = ctrl._measured()
    target_msg = JointState()
    target_msg.header.stamp = stamp
    target_msg.name = list(sub_wm.joint_names)
    target_msg.position = [0.05]
    out_hil = sub_wm.joint_target(target_msg, measured_hil, now_ns)
    assert out_hil.position[0] == pytest.approx(0.05)

    # Path B: Real HW motor_ids=17 with full_config_file decoding CAN /motor/motion + independent /joint_states neck
    ctrl._ext_joint_positions = {}
    ctrl._full_model = full_model
    for act_name, mid in full_model.actuator_ids.items():
        ctrl._full_can_id_to_actuator[int(mid)] = act_name

    mot_msg = MotorMotionStateArray()
    mot_msg.header.stamp = stamp
    mot_msg.seq = 1
    mot_msg.states = [
        MotorMotionStateTarget(motor_id=mid, position=0.0, velocity=0.0, effort=0.0, state_age_ms=2)
        for mid in sorted(ctrl._full_can_id_to_actuator)
    ]
    neck_js = JointState()
    neck_js.header.stamp = stamp
    neck_js.name = ['neck_yaw', 'neck_pitch', 'neck_roll']
    neck_js.position = [0.0, 0.0, 0.0]
    ctrl._on_external_motion(mot_msg)
    ctrl._on_external_joint_states(neck_js)

    measured_hw = ctrl._measured()
    out_hw = sub_wm.joint_target(target_msg, measured_hw, now_ns)
    assert out_hw.position[0] == pytest.approx(0.05)

    # Path C: Stale CAN state_age_ms=10000 is NEVER trusted as real posture; stale/offline
    # uncontrolled motors are dropped from _last_measured_full and adaptively excluded.
    stale_mot = MotorMotionStateArray()
    stale_mot.header.stamp = stamp
    stale_mot.seq = 2
    stale_mot.states = [
        MotorMotionStateTarget(motor_id=mid, position=0.0, velocity=0.0, effort=0.0, state_age_ms=10000)
        for mid in sorted(ctrl._full_can_id_to_actuator)
    ]
    ctrl._on_external_motion(stale_mot)
    measured_stale = ctrl._measured()
    assert 'waist_roll' not in sub_wm._last_measured_full
    out_stale = sub_wm.joint_target(target_msg, measured_stale, now_ns)
    assert out_stale.position[0] == pytest.approx(0.05)


def test_follow_guard_tracks_inflight_commanded_position_profile_when_measured_lags(tmp_path: Path):
    """Reproduces two-target lagged-measured retarget where internal C++ PositionProfile penetrates ~99mm."""
    urdf = tmp_path / 'two_sphere_retarget.urdf'
    urdf.write_text(
        TWO_SPHERE_URDF.replace('lower="-0.2"', 'lower="-0.5"').replace('upper="0.2"', 'upper="0.5"'),
        encoding='utf-8',
    )
    pusher = SelfCollisionPusher(urdf, urdf)
    limits = {'j1': (-0.5, 0.5), 'j2': (-0.5, 0.5)}
    vel_lim = {'j1': 0.5, 'j2': 1.0}
    guard = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010, max_call_delta_rad=1.0)

    # Call #1 at t=0.0s: start=(0.0, 0.25) -> T1=(-0.30, 0.25) (completely clear above obstacle at (-0.15, 0)!)
    start = {'j1': 0.0, 'j2': 0.25}
    t1 = {'j1': -0.30, 'j2': 0.25}
    out1, mod1, held1 = guard.guard(
        t1, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_lim, now_s=0.0,
    )
    assert not mod1 and not held1 and out1 == t1

    # Call #2 at t=0.40s: physical measured_pose STILL lagged at (0.0, 0.25), while internal C++
    # PositionProfile has advanced j1 to -0.08 with velocity -0.40 (braking slides right to -0.16)!
    # Request T2=(0.0, -0.25):
    # - From measured=(0.0, 0.25) -> (0.0, -0.25): clear (+50mm)
    # - From internal in-flight (cmd_p=(-0.08, 0.25), cmd_v=(-0.40, 0)): retargeting to (0.0, -0.25)
    #   drops j2 straight through 0.0 right as j1 brakes over -0.15 -> ~ -95mm penetration!
    t2 = {'j1': 0.0, 'j2': -0.25}
    # Confirm internal profile rollout indeed penetrates deeply
    cmd_p, cmd_v = guard._eval_active_profile_state(0.40, start)
    d_retarget = pusher.min_profile_distance(cmd_p, cmd_v, t2, vel_lim)
    assert d_retarget < -0.08, f'expected deep retarget penetration, got {d_retarget}'

    # FollowCollisionGuard MUST NOT pass through T2 (holds T1 safely instead)!
    out2, mod2, held2 = guard.guard(
        t2, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_lim, now_s=0.40,
    )
    assert mod2 and held2
    assert out2 == t1

    # After Call #1 profile has finished (t=5.0s >> dur + 0.55s) and robot reaches T1,
    # moving cleanly down along j1=-0.30 to (-0.30, -0.25) is NOT blocked by stale history!
    t3 = {'j1': -0.30, 'j2': -0.25}
    out3, mod3, held3 = guard.guard(
        t3, ['j1', 'j2'], limits, measured_pose=t1, velocity_limits=vel_lim, now_s=5.0,
    )
    assert not mod3 and not held3 and out3 == t3

    # Narrow-window counterexample (460ms delayed Call #1, Call #2 at 720ms -> true elapsed 260ms
    # falls right between coarse fixed samples, yet Lipschitz branch-and-bound MUST catch it!).
    guard2 = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010, max_call_delta_rad=1.0)
    vel_fast = {'j1': 0.8, 'j2': 1.2}
    # Call #1 at t=0.0s: (0.0, 0.25) -> (-0.30, 0.25) (dur ~ 0.775s)
    g1_out, g1_mod, g1_held = guard2.guard(
        t1, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_fast, now_s=0.0,
    )
    assert not g1_mod and not g1_held and g1_out == t1
    # Confirm 260ms (when Call #1 arrived late by 460ms and Call #2 arrives at 720ms) penetrates deeply
    cmd_p260, cmd_v260 = guard2._eval_active_profile_state(0.260, start)
    d260 = pusher.min_profile_distance(cmd_p260, cmd_v260, t2, vel_fast)
    assert d260 < -0.02, f'expected penetration at 260ms elapsed, got {d260}'
    # Even at t=0.720s (where nominal 720ms is nearly finished at -0.30), [0.170, dur] covers 260ms!
    g2_out, g2_mod, g2_held = guard2.guard(
        t2, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_fast, now_s=0.720,
    )
    assert g2_mod and g2_held
    assert g2_out == t1

    # 3-target resend counterexample: Call #1 at 0ms (late arrival 460ms), Call #2 at 650ms resends
    # IDENTICAL target T1, Call #3 at 720ms sends T2 -> resending T1 must NOT erase Call #1's window!
    guard3 = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010, max_call_delta_rad=1.0)
    r1_out, r1_mod, r1_held = guard3.guard(
        t1, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_fast, now_s=0.0,
    )
    assert not r1_mod and not r1_held and r1_out == t1
    r2_out, r2_mod, r2_held = guard3.guard(
        t1, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_fast, now_s=0.650,
    )
    assert not r2_mod and not r2_held and r2_out == t1
    r3_out, r3_mod, r3_held = guard3.guard(
        t2, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_fast, now_s=0.720,
    )
    assert r3_mod and r3_held
    assert r3_out == t1

    # 3-target mid-flight perturbed target counterexample: Call #2 at 650ms sends T1' != T1 while Call #1
    # could still be executing -> exact reachable-box tracking MUST still block unsafe T2 by safely holding T1'!
    guard4 = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010, max_call_delta_rad=1.0)
    guard4.guard(t1, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_fast, now_s=0.0)
    t1_perturbed = {'j1': -0.295, 'j2': 0.25}
    guard4.guard(t1_perturbed, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_fast, now_s=0.650)
    out4, mod4, held4 = guard4.guard(
        t2, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_fast, now_s=0.720,
    )
    assert mod4 and held4 and out4 == t1_perturbed

    # When holding T1' is ALSO unsafe (Call #2 moved j2 toward obstacle and measured lagged on obstacle side),
    # multi-retarget reachable-box guard MUST fail closed with ValueError.
    guard5 = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010, max_call_delta_rad=1.0)
    guard5.guard(t1, ['j1', 'j2'], limits, measured_pose=start, velocity_limits=vel_fast, now_s=0.0)
    guard5.guard(
        {'j1': -0.295, 'j2': 0.116}, ['j1', 'j2'], limits,
        measured_pose=start, velocity_limits=vel_fast, now_s=0.650,
    )
    with pytest.raises(ValueError, match='自碰撞风险'):
        guard5.guard(
            t2, ['j1', 'j2'], limits,
            measured_pose={'j1': 0.0, 'j2': 0.05}, velocity_limits=vel_fast, now_s=0.720,
        )


def test_revolute_plus_downstream_prismatic_lever_arm_bound_prevents_sweep_penetration(tmp_path: Path):
    """Reproduces revolute joint + downstream 0.60m prismatic stroke missing from lever-arm bound."""
    rev_prism_urdf = """<robot name="rev_prism">
  <link name="base_link">
    <inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0 0.70 0"/><geometry><sphere radius="0.05"/></geometry></collision>
  </link>
  <link name="rot_link">
    <inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <link name="tip_link">
    <inertial><mass value="1"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0.10 0 0"/><geometry><sphere radius="0.05"/></geometry></collision>
  </link>
  <joint name="rev_j" type="revolute">
    <parent link="base_link"/><child link="rot_link"/>
    <axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14" effort="10" velocity="2"/>
  </joint>
  <joint name="prism_j" type="prismatic">
    <parent link="rot_link"/><child link="tip_link"/>
    <axis xyz="1 0 0"/><limit lower="0.0" upper="0.60" effort="10" velocity="2"/>
  </joint>
</robot>
"""
    u = tmp_path / 'rev_prism.urdf'
    u.write_text(rev_prism_urdf, encoding='utf-8')
    pusher = SelfCollisionPusher(u, u)
    # Lever-arm of rev_j MUST include 0.60m downstream prismatic stroke (+ 0.10 offset + sqrt(3)*0.05 geom radius)
    assert pusher.joint_lever_radius['rev_j'] >= 0.75

    # Extended prism_j = 0.60m -> tip at radius 0.70m sweeps from rev_j=0 (+X) to rev_j=pi (-X),
    # passing straight through obstacle at (0, 0.70, 0) at rev_j=pi/2 (-100mm penetration)!
    start = {'rev_j': 0.0, 'prism_j': 0.60}
    target = {'rev_j': math.pi, 'prism_j': 0.60}
    d_cert = pusher.min_profile_distance_certified(
        start, None, target, {'rev_j': 2.0, 'prism_j': 2.0}, threshold_m=0.015
    )
    assert d_cert < 0.0

    guard = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010, max_call_delta_rad=4.0)
    out_rev, mod_rev, _ = guard.guard(
        target, ['rev_j'], {'rev_j': (-3.14, 3.14), 'prism_j': (0.0, 0.60)},
        measured_pose=start, velocity_limits={'rev_j': 2.0, 'prism_j': 2.0}, now_s=0.0,
    )
    assert mod_rev is True
    assert out_rev['rev_j'] < math.pi / 2.0
    assert pusher.min_profile_distance_certified(
        start, None, out_rev, {'rev_j': 2.0, 'prism_j': 2.0}, threshold_m=0.010 - 3e-4
    ) >= 0.010 - 3e-4


def test_publish_follow_binds_controller_stamp_to_certification_time_and_rejects_expired(tmp_path: Path):
    """Reproduces 20ms cert -> 210ms publish re-stamp drift: published stamp MUST stay at 20ms cert_ns."""
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import JointState
    from motor_hardware_interface.trajectory_planner import Axis
    from motor_hardware_interface.workbench_control import WorkbenchControl

    urdf = tmp_path / 'two_sphere_stamp.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    drv = tmp_path / 'two_sphere_stamp_driver.yaml'
    drv.write_text(
        'motor_hardware:\n'
        '  motors:\n'
        '    m1: {id: 1, joint: j1, command: {kp: 20, kd: 1}}\n'
        '    m2: {id: 2, joint: j2, command: {kp: 20, kd: 1}}\n',
        encoding='utf-8',
    )
    wm = WorkbenchModel(str(drv), str(urdf))
    wm.collision_pusher = SelfCollisionPusher(urdf, urdf)
    wm.follow_collision_guard = FollowCollisionGuard(wm.collision_pusher)
    wm._last_measured_full = {'j1': 0.0, 'j2': 0.0}

    # Certify at cert_ns = 10.020s (20ms into second 10)
    cert_ns = 10_020_000_000
    msg = JointState()
    msg.header.stamp = Time(sec=10, nanosec=20_000_000)
    msg.name = ['j1']
    msg.position = [0.02]
    measured = {'j1': Axis(0.0, 0.0, 0.0), 'j2': Axis(0.0, 0.0, 0.0)}
    out = wm.joint_target(msg, measured, cert_ns)
    assert out.header.stamp.sec * 10**9 + out.header.stamp.nanosec == cert_ns

    published: list[JointState] = []

    class _FakePub:
        def get_subscription_count(self):
            return 1

        def publish(self, m):
            published.append(m)

    clock_ns = [10_210_000_000]  # 210ms (190ms after cert_ns — still within 500ms window)

    class _FakeClock:
        def now(self):
            class _T:
                nanoseconds = clock_ns[0]

                def to_msg(self):
                    return Time(sec=clock_ns[0] // 10**9, nanosec=clock_ns[0] % 10**9)
            return _T()

    ctrl = object.__new__(WorkbenchControl)
    ctrl.mapping = wm
    ctrl._follow_pub = _FakePub()
    ctrl._pending_follow = out
    ctrl._last_published_follow_ns = 0
    ctrl._return_hot_seq = 0
    ctrl.get_clock = lambda: _FakeClock()

    ctrl._publish_follow(out)
    assert len(published) == 1
    # Published header.stamp MUST remain bound to cert_ns (10.020s), NOT re-stamped to 10.210s!
    pub_stamp_ns = published[0].header.stamp.sec * 10**9 + published[0].header.stamp.nanosec
    assert pub_stamp_ns == cert_ns

    # If publishing happens AFTER cert_ns + 500ms (e.g., 10.550s), _publish_follow MUST fail closed!
    cert_ns2 = 11_020_000_000
    msg2 = JointState()
    msg2.header.stamp = Time(sec=11, nanosec=20_000_000)
    msg2.name = ['j1']
    msg2.position = [0.03]
    out2 = wm.joint_target(msg2, measured, cert_ns2, previous={'j1': Axis(0.02), 'j2': Axis(0.0)})
    clock_ns[0] = 11_550_000_000  # 530ms > 500ms FRESH_NS
    with pytest.raises(ValueError, match='超出有效时间窗'):
        ctrl._publish_follow(out2)

    # Async return-mode hot-update race: A certified at 12.020s, B certified at 12.210s,
    # A's stale callback runs at 12.700s -> MUST NOT publish A (neither borrow B's stamp nor supersede B)!
    published.clear()
    ctrl._last_published_follow_ns = 0
    ctrl._epoch = 1
    ctrl._mode = 'return'
    ctrl._busy = False
    ctrl._stopping = False
    ctrl._reject = ''
    ctrl._reason = ''
    ctrl._measured = lambda: measured
    ctrl._set_gravity_locked_joints = lambda _lj: None
    ctrl._publish_status = lambda *a, **kw: None
    ctrl._fail = lambda reason: pytest.fail(f'unexpected _fail: {reason}')
    ctrl._reject_input = lambda err: pytest.fail(f'unexpected _reject_input: {err}')
    callbacks = []
    ctrl._switch_policy_gains = lambda mode, epoch, cb, **kw: callbacks.append(cb)

    # Hot-update A at 12.020s
    clock_ns[0] = 12_020_000_000
    ctrl._return_mode = {'enabled': True, 'locked_groups': [], 'standard_angles_rad': {'j1': 0.01, 'j2': 0.0}}
    ctrl._apply_return_mode()
    # Hot-update B at 12.210s
    clock_ns[0] = 12_210_000_000
    ctrl._return_mode = {'enabled': True, 'locked_groups': [], 'standard_angles_rad': {'j1': 0.04, 'j2': 0.0}}
    ctrl._apply_return_mode()
    assert len(callbacks) == 2

    # Stale callback A fires at 12.700s -> superseded by _return_hot_seq, publishes NOTHING!
    clock_ns[0] = 12_700_000_000
    callbacks[0]()
    assert len(published) == 0

    # Callback B fires at 12.700s -> certifies fresh at 12.700s & publishes B with its own 12.700s stamp!
    callbacks[1]()
    assert len(published) == 1
    assert published[0].position[0] == pytest.approx(0.04)
    assert published[0].header.stamp.sec * 10**9 + published[0].header.stamp.nanosec == 12_700_000_000


def test_return_mode_json_parameter_preflight_is_side_effect_free_and_preserves_inflight_guard(
    tmp_path: Path,
):
    """Reproduces return_mode_json parameter preflight resetting FollowCollisionGuard before hot-update."""
    import json
    import threading
    from builtin_interfaces.msg import Time
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import JointState
    from motor_hardware_interface.trajectory_planner import Axis
    from motor_hardware_interface.workbench_control import WorkbenchControl

    urdf = tmp_path / 'two_sphere_ret_param.urdf'
    urdf.write_text(
        TWO_SPHERE_URDF.replace('lower="-0.2"', 'lower="-0.5"')
        .replace('upper="0.2"', 'upper="0.5"')
        .replace('velocity="2"', 'velocity="0.5"', 1)
        .replace('velocity="2"', 'velocity="1.0"', 1),
        encoding='utf-8',
    )
    drv = tmp_path / 'two_sphere_ret_param_driver.yaml'
    drv.write_text(
        'motor_hardware:\n'
        '  motors:\n'
        '    m1: {id: 1, joint: j1, command: {kp: 20, kd: 1}}\n'
        '    m2: {id: 2, joint: j2, command: {kp: 20, kd: 1}}\n',
        encoding='utf-8',
    )
    wm = WorkbenchModel(str(drv), str(urdf))
    wm.collision_pusher = SelfCollisionPusher(urdf, urdf)
    wm.follow_collision_guard = FollowCollisionGuard(wm.collision_pusher, max_call_delta_rad=1.0)
    wm._last_measured_full = {'j1': 0.0, 'j2': 0.25}

    measured = {'j1': Axis(0.0, 0.0, 0.0), 'j2': Axis(0.25, 0.0, 0.0)}
    published: list[JointState] = []

    class _FakePub:
        def get_subscription_count(self):
            return 1

        def publish(self, m):
            published.append(m)

    clock_ns = [10_000_000_000]  # t = 0.0s

    class _FakeClock:
        def now(self):
            class _T:
                nanoseconds = clock_ns[0]

                def to_msg(self):
                    return Time(sec=clock_ns[0] // 10**9, nanosec=clock_ns[0] % 10**9)
            return _T()

    ctrl = object.__new__(WorkbenchControl)
    ctrl._lock = threading.RLock()
    ctrl.mapping = wm
    ctrl._follow_pub = _FakePub()
    ctrl._pending_follow = None
    ctrl._last_published_follow_ns = 0
    ctrl._return_hot_seq = 0
    ctrl._epoch = 1
    ctrl._mode = 'return'
    ctrl._active = ['follow_controller', 'gravity_controller']
    ctrl._busy = False
    ctrl._stopping = False
    ctrl._connected_clients = 1
    ctrl._controllers_ready = True
    ctrl._policy_enabled_ids = {1, 2}
    ctrl._gravity_enabled = True
    ctrl._reject = ''
    ctrl._reason = ''
    ctrl._return_mode = {}
    ctrl._return_mode_dirty = False
    ctrl._measured = lambda: measured
    ctrl._set_gravity_locked_joints = lambda _lj: None
    ctrl._publish_status = lambda *a, **kw: None
    ctrl._fail = lambda reason: pytest.fail(f'unexpected _fail: {reason}')
    ctrl._reject_input = lambda err: pytest.fail(f'unexpected _reject_input: {err}')
    ctrl._switch_policy_gains = lambda mode, epoch, cb, **kw: cb()
    ctrl.get_clock = lambda: _FakeClock()

    # Step 1 at t=0.0s: enter return mode with safe T1 = (-0.30, 0.25)
    t1_msg = JointState(name=['j1', 'j2'], position=[-0.30, 0.25])
    t1_msg.header.stamp = ctrl.get_clock().now().to_msg()
    out1 = wm.joint_target(t1_msg, measured, clock_ns[0], reset_guard=True)
    ctrl._publish_follow(out1)
    assert published[-1].position[0] == pytest.approx(-0.30)
    assert published[-1].position[1] == pytest.approx(0.25)
    guard_t_before = wm.follow_collision_guard._active_profile_t_s
    guard_last_safe_before = dict(wm.follow_collision_guard._last_safe)

    # Step 2 at t=0.40s: robot measured STILL lagged at (0.0, 0.25); send unsafe T2=(0.0, -0.25)
    # via the REAL production return_mode_json parameter entry (_validate_joint_limits -> _parse_return_mode)!
    clock_ns[0] = 10_400_000_000
    payload = json.dumps({
        'enabled': True,
        'max_error_deg': 5.0,
        'max_return_torque_nm': 2.0,
        'kd_scale': 0.3,
        'locked_groups': [],
        'standard_angles_rad': {'j1': 0.0, 'j2': -0.25},
    })
    res = ctrl._validate_joint_limits([Parameter('return_mode_json', value=payload)])
    assert res.successful
    # Preflight MUST be 100% side-effect free (in-flight profile & _last_safe untouched!)
    assert wm.follow_collision_guard._active_profile_t_s == guard_t_before
    assert wm.follow_collision_guard._last_safe == guard_last_safe_before

    # Step 3: _apply_return_mode() executes hot-update -> MUST hold safe T1=(-0.30, 0.25), NEVER publish (0.0, -0.25)!
    ctrl._apply_return_mode()
    assert len(published) == 2
    assert published[-1].position[0] == pytest.approx(-0.30)
    assert published[-1].position[1] == pytest.approx(0.25)


def test_adaptive_subset_excludes_offline_joints_while_protecting_online_limbs(tmp_path: Path):
    """Offline/absent axes (e.g. left_ankle_roll, neck_*) do not block online joints, while online limbs stay protected."""
    from builtin_interfaces.msg import Duration, Time
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from motor_hardware_interface.control_subset import materialize_control_subset

    driver, urdf, srdf = _robot2_paths()
    if not driver.is_file() or not urdf.is_file() or not srdf.is_file():
        pytest.skip('robot2 assets not available')

    full_wm = WorkbenchModel(str(driver), str(urdf))
    offline_joints = {
        'left_ankle_roll', 'right_ankle_roll',
        'neck_yaw', 'neck_pitch', 'neck_roll',
        'left_wrist_pitch', 'left_wrist_roll',
    }
    online_ids = sorted({
        full_wm.model.actuator_ids[act]
        for g in full_wm.model.groups
        if not (set(g.joints) & offline_joints)
        for act in g.actuators
    })
    sub_driver = materialize_control_subset(str(driver), ','.join(map(str, online_ids)), str(tmp_path))
    sub_wm = WorkbenchModel(str(sub_driver), str(urdf))
    assert not (set(sub_wm.joint_names) & offline_joints)
    assert sub_wm.collision_pusher is not None

    # Adaptive pair count drops pairs referencing disconnected branches (neck/left_wrist),
    # yet keeps torso/arms/legs AND online-limb leaf feet (left/right_ankle_roll) active!
    active_cnt = sub_wm.collision_pusher.active_pair_count_for(sub_wm.joint_names)
    assert 0 < active_cnt < 185

    # 33-axis robot2 with offline left/right_ankle_roll MUST still catch ankle_pitch housing and
    # staggered/toed-in foot overlaps instead of letting the feet slice through each other!
    for label, degs in (
        ('staggered_feet', {'right_hip_pitch': -6.0, 'left_hip_roll': -8.0, 'right_hip_roll': 8.0}),
        ('adducted_ankles', {'left_hip_roll': -8.0, 'right_hip_roll': 7.0}),
        ('toed_in_feet', {'left_hip_roll': -7.0, 'right_hip_roll': 7.0, 'left_hip_yaw': -30.0, 'right_hip_yaw': 30.0}),
    ):
        leg_pose = {n: 0.0 for n in sub_wm.joint_names}
        for jn, deg in degs.items():
            leg_pose[jn] = math.radians(deg)
        d_leg = sub_wm.collision_pusher.min_distance(leg_pose, require_full_state=True, adaptive_subset=True)
        assert d_leg < 0.0, f'{label} expected penetration (<0), got {d_leg * 1000.0:.2f} mm'

    # Static active_joints constructor pruning matches dynamic adaptive pair count exactly.
    col_urdf, col_srdf = resolve_collision_assets(urdf)
    static_pusher = SelfCollisionPusher(urdf, col_urdf, col_srdf, active_joints=sub_wm.joint_names)
    assert static_pusher.active_pair_count == active_cnt

    # Explicit strict mode (require_full_state=True, adaptive_subset=False) still raises if requested directly.
    with pytest.raises(ValueError, match='缺少全身实时关节状态'):
        sub_wm.collision_pusher.min_distance(
            {n: 0.0 for n in sub_wm.joint_names},
            require_full_state=True,
            adaptive_subset=False,
        )

    now_ns = 10_000_000_000
    stamp = Time(sec=10, nanosec=0)
    js = JointState()
    js.header.stamp = stamp
    js.name = list(sub_wm.joint_names)
    js.position = [0.0] * len(sub_wm.joint_names)
    js.velocity = [0.0] * len(sub_wm.joint_names)
    js.effort = [0.0] * len(sub_wm.joint_names)
    measured = sub_wm.feedback(js, now_ns)

    # 1) Safe move on online joint succeeds with 7 axes absent (no bogus full-body reject!).
    safe_target = JointState()
    safe_target.header.stamp = stamp
    safe_target.name = ['right_shoulder_pitch']
    safe_target.position = [0.05]
    out_safe = sub_wm.joint_target(safe_target, measured, now_ns)
    assert out_safe.position[sub_wm.joint_names.index('right_shoulder_pitch')] == pytest.approx(0.05)

    # 2) Colliding move between online limbs (right arm into tilted waist) is STILL rejected!
    waist_tilt = 0.261799
    js_tilted = JointState()
    js_tilted.header.stamp = stamp
    js_tilted.name = list(sub_wm.joint_names)
    js_tilted.position = [waist_tilt if n == 'waist_roll' else 0.0 for n in sub_wm.joint_names]
    js_tilted.velocity = [0.0] * len(sub_wm.joint_names)
    js_tilted.effort = [0.0] * len(sub_wm.joint_names)
    measured_tilted = sub_wm.feedback(js_tilted, now_ns)

    target_roll = None
    target_pitch = 0.0
    for pitch in (0.0, -0.2, 0.2):
        for cand in np.linspace(-0.35, 0.35, 71):
            pose_t = {n: (waist_tilt if n == 'waist_roll' else 0.0) for n in sub_wm.joint_names}
            pose_t['right_shoulder_pitch'] = float(pitch)
            pose_t['right_shoulder_roll'] = float(cand)
            if sub_wm.collision_pusher.min_distance(pose_t, adaptive_subset=True) < 0.0:
                target_roll = float(cand)
                target_pitch = float(pitch)
                break
        if target_roll is not None:
            break
    assert target_roll is not None
    traj = JointTrajectory()
    traj.header.stamp = stamp
    traj.joint_names = ['right_shoulder_pitch', 'right_shoulder_roll']
    traj.points = [
        JointTrajectoryPoint(
            positions=[target_pitch, target_roll],
            velocities=[0.0, 0.0],
            time_from_start=Duration(sec=1, nanosec=0),
        ),
    ]
    out_sub = sub_wm.joint_trajectory(traj, measured_tilted, now_ns)
    idx_pitch = out_sub.joint_names.index('right_shoulder_pitch')
    idx_roll = out_sub.joint_names.index('right_shoulder_roll')
    assert out_sub.points[-1].positions[idx_pitch] == pytest.approx(0.0)
    assert out_sub.points[-1].positions[idx_roll] == pytest.approx(0.0)
    assert '自碰撞' in sub_wm.last_clamp_notice

    # 3) BVH push_pose / push_bvh_sequence with FULL-URDF CoupledLimits workspace (containing offline
    #    right_wrist_pitch/right_wrist_roll) MUST skip offline coupled groups without KeyError!
    offline_real = {
        'right_wrist_pitch', 'right_wrist_roll',
        'left_ankle_roll', 'right_ankle_roll',
        'neck_yaw', 'neck_pitch', 'neck_roll',
    }
    online_33 = [n for n in full_wm.joint_names if n not in offline_real]
    arm_movable = ['right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow_pitch']
    pose_33 = {n: 0.0 for n in online_33}
    pose_33['right_shoulder_pitch'] = -0.35
    pose_33['right_shoulder_roll'] = 0.08
    pose_33['right_shoulder_yaw'] = -0.8
    pose_33['right_elbow_pitch'] = -1.2
    full_box_lim = {n: (full_wm.limits[n][0], full_wm.limits[n][1]) for n in full_wm.joint_names}
    pushed_33, ok_33, d_33 = full_wm.collision_pusher.push_pose(
        pose_33,
        arm_movable,
        full_box_lim,
        workspace=full_wm.workspace,
        adaptive_subset=True,
    )
    assert 'right_wrist_pitch' not in pushed_33
    assert ok_33 is True
    assert d_33 >= DEFAULT_L1_MARGIN_M - 5e-4


def test_escape_recovery_slow_pullback_from_inside_buffer_and_scapula_stiffness(tmp_path: Path):
    """When live pose already sits inside 1cm buffer (e.g. 5mm), allow slow non-worsening escape & enable-hold, still reject deepening."""
    from builtin_interfaces.msg import Duration, Time
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from motor_hardware_interface.trajectory_planner import RECOVERY_MAX_VEL_RAD_S, RECOVERY_MIN_DURATION_S

    # 1) Verify robot2 scapula coupled motors (6, 7, 15, 16) stiffness raised to kp=60, kd=2
    driver, urdf_r2, srdf_r2 = _robot2_paths()
    if driver.is_file() and urdf_r2.is_file() and srdf_r2.is_file():
        wm_r2 = WorkbenchModel(str(driver), str(urdf_r2))
        for mid in (6, 7, 15, 16):
            assert wm_r2.policy_defaults[mid]['kp'] == pytest.approx(60.0)
            assert wm_r2.policy_defaults[mid]['kd'] == pytest.approx(2.0)

    # 2) Controlled two-sphere model starting inside 1cm buffer: j1 = -0.045 -> d_start = 5.0 mm (< 10 mm)
    urdf = tmp_path / 'two_sphere_rec.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    drv = tmp_path / 'two_sphere_rec_driver.yaml'
    drv.write_text(
        'motor_hardware:\n'
        '  motors:\n'
        '    m1: {id: 1, joint: j1, command: {kp: 20, kd: 1}}\n'
        '    m2: {id: 2, joint: j2, command: {kp: 20, kd: 1}}\n',
        encoding='utf-8',
    )
    wm = WorkbenchModel(str(drv), str(urdf))
    wm.collision_pusher = SelfCollisionPusher(urdf, urdf)
    wm.follow_collision_guard = FollowCollisionGuard(wm.collision_pusher)

    now_ns = 10_000_000_000
    stamp = Time(sec=10, nanosec=0)
    fb = JointState(name=['j1', 'j2'], position=[-0.045, 0.0], velocity=[0.0, 0.0], effort=[0.0, 0.0])
    fb.header.stamp = stamp
    measured = wm.feedback(fb, now_ns)
    assert wm.collision_pusher.min_distance({'j1': -0.045, 'j2': 0.0}) == pytest.approx(0.005, abs=1e-4)

    # 2a) Enable-hold (commanded=set(), target == measured) pulls out smoothly to >= 15mm instead of deadlocking!
    hold_msg = JointState(name=['j1', 'j2'], position=[-0.045, 0.0])
    hold_msg.header.stamp = stamp
    out_hold = wm.joint_target(hold_msg, measured, now_ns, commanded=set(), reset_guard=True)
    assert wm.collision_pusher.min_distance({'j1': out_hold.position[0], 'j2': out_hold.position[1]}) >= 0.0145

    # 2b) Direct follow escape target (j1 = 0.05 -> d = 100mm) passes without rejecting at t=0!
    esc_msg = JointState(name=['j1'], position=[0.05])
    esc_msg.header.stamp = stamp
    out_esc = wm.joint_target(esc_msg, measured, now_ns, reset_guard=True)
    assert out_esc.position[0] == pytest.approx(0.05)

    # 2c) Trajectory escaping from j1=-0.045 (5mm) -> j1=+0.155 (205mm, delta=0.20m) in fast 0.2s
    #     is allowed AND automatically slowed down to <= RECOVERY_MAX_VEL_RAD_S (>= 1.0s)!
    traj_esc = JointTrajectory()
    traj_esc.header.stamp = stamp
    traj_esc.joint_names = ['j1']
    traj_esc.points = [
        JointTrajectoryPoint(positions=[0.155], velocities=[0.0], time_from_start=Duration(sec=0, nanosec=200_000_000)),
    ]
    out_traj = wm.joint_trajectory(traj_esc, measured, now_ns)
    dt0_s = out_traj.points[0].time_from_start.sec + out_traj.points[0].time_from_start.nanosec * 1e-9
    assert dt0_s >= max(RECOVERY_MIN_DURATION_S, 0.20 / RECOVERY_MAX_VEL_RAD_S) - 1e-3
    assert '缓慢拉回' in wm.last_clamp_notice

    # 2d) Trajectory moving DEEPER into collision from 5mm -> -0.048 (2mm < recovery floor 3.5mm)
    #     is clamped/held at measured start (-0.045) without blocking playback!
    traj_deep = JointTrajectory()
    traj_deep.header.stamp = stamp
    traj_deep.joint_names = ['j1']
    traj_deep.points = [
        JointTrajectoryPoint(positions=[-0.048], velocities=[0.0], time_from_start=Duration(sec=1, nanosec=0)),
    ]
    out_deep = wm.joint_trajectory(traj_deep, measured, now_ns)
    assert out_deep.points[0].positions[0] == pytest.approx(-0.045)
    assert '自碰撞' in wm.last_clamp_notice
    assert wm.collision_pusher.min_distance(
        {'j1': out_deep.points[0].positions[0], 'j2': 0.0}
    ) >= 0.005 - 1e-4


def test_lipschitz_trajectory_verification_catches_mid_segment_and_static_collisions_fast(tmp_path: Path):
    import time

    # 1) Narrow mid-segment dip between two safe waypoints MUST still be rejected by adaptive subdivision
    urdf = tmp_path / 'two_sphere_lip.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)

    # Waypoints at j1 = 0.0 (50mm clear) -> j1 = -0.022 (28mm clear) -> j1 = -0.022 (28mm clear),
    # with cubic Hermite velocities (-0.06 -> +0.06 over dt=1.0s) dipping to j1 = -0.037 (13mm < 20mm) at midpoint!
    start_pos = np.array([0.0, 0.0], dtype=np.float64)
    start_vel = np.array([0.0, 0.0], dtype=np.float64)
    positions = np.array([[-0.022, 0.0], [-0.022, 0.0]], dtype=np.float64)
    velocities = np.array([[-0.06, 0.0], [0.06, 0.0]], dtype=np.float64)
    times_s = np.array([1.0, 2.0], dtype=np.float64)
    ok_dip, d_dip, seg_dip, _, _, _ = pusher.verify_trajectory_clearance_detailed(
        start_pos, start_vel, positions, velocities, None, times_s, ['j1', 'j2'],
        linear=False, sample_hz=200.0,
    )
    assert ok_dip is False
    assert seg_dip == 1
    assert d_dip < DEFAULT_L1_MARGIN_M

    # 2) Static colliding pair must still reject even when only an unrelated joint moves
    ok_static, d_static, _, _, _, _ = pusher.verify_trajectory_clearance_detailed(
        np.array([-0.046, 0.0], dtype=np.float64),
        np.array([0.0, 0.0], dtype=np.float64),
        np.array([[-0.046, 0.0], [-0.046, 0.0]], dtype=np.float64),
        np.array([[0.0, 0.0], [0.0, 0.0]], dtype=np.float64),
        None,
        np.array([0.5, 1.0], dtype=np.float64),
        ['j1', 'j2'],
        linear=True,
        sample_hz=200.0,
    )
    assert ok_static is False
    assert d_static < 0.010

    # 3) Long stretched robot2 dual-arm trajectory (1500 frames over 150s) must verify well under 500ms
    #    (regression guard against fixed-200Hz wall-clock sampling blocking WorkbenchControl > ack_timeout_s)
    driver, urdf_r2, srdf_r2 = _robot2_paths()
    if driver.is_file() and urdf_r2.is_file() and srdf_r2.is_file():
        wm_r2 = WorkbenchModel(str(driver), str(urdf_r2))
        n_pts = 1500
        j_names = list(wm_r2.joint_names)
        idx_l = j_names.index('left_shoulder_pitch')
        idx_r = j_names.index('right_shoulder_pitch')
        t_s = np.linspace(2.5, 152.5, n_pts, dtype=np.float64)
        pos = np.zeros((n_pts, len(j_names)), dtype=np.float64)
        vel = np.zeros_like(pos)
        acc = np.zeros_like(pos)
        omega = 2.0 * math.pi / 30.0
        pos[:, idx_l] = 0.25 * np.sin(omega * (t_s - 2.5))
        vel[:, idx_l] = 0.25 * omega * np.cos(omega * (t_s - 2.5))
        acc[:, idx_l] = -0.25 * omega * omega * np.sin(omega * (t_s - 2.5))
        pos[:, idx_r] = -0.25 * np.sin(omega * (t_s - 2.5))
        vel[:, idx_r] = -0.25 * omega * np.cos(omega * (t_s - 2.5))
        acc[:, idx_r] = 0.25 * omega * omega * np.sin(omega * (t_s - 2.5))
        start_p = np.zeros(len(j_names), dtype=np.float64)
        start_v = np.zeros(len(j_names), dtype=np.float64)
        base_pose = {n: 0.0 for n in j_names}

        t0 = time.monotonic()
        ok_r2, worst_d, _, _, _, _ = wm_r2.collision_pusher.verify_trajectory_clearance_detailed(
            start_p, start_v, pos, vel, acc, t_s, j_names,
            linear=False, base_pose=base_pose, require_full_state=True, adaptive_subset=True, sample_hz=200.0,
        )
        elapsed_ms = (time.monotonic() - t0) * 1000.0
        assert ok_r2 is True
        assert worst_d >= 0.010
        assert elapsed_ms < 500.0, f'1500-frame stretched trajectory verification too slow: {elapsed_ms:.1f}ms'


def test_ratchet_hold_sequence_holds_and_resumes(tmp_path: Path):
    urdf = tmp_path / 'two_sphere_ratchet.urdf'
    urdf.write_text(TWO_SPHERE_URDF.replace('lower="-0.2"', 'lower="-0.35"'), encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)

    seq = np.array([[0.0], [-0.30], [-0.30], [0.05]], dtype=np.float64)
    held_pos, held_mask, accept_floor, _ = pusher.ratchet_hold_sequence(
        seq,
        ['j1'],
        start=np.array([0.0], dtype=np.float64),
        base_pose={'j1': 0.0, 'j2': 0.0},
        adaptive_subset=True,
    )
    assert accept_floor == pytest.approx(DEFAULT_L1_MARGIN_M)
    assert held_mask.tolist() == [False, True, True, False]
    assert held_pos[0, 0] == pytest.approx(0.0)
    assert held_pos[1, 0] == pytest.approx(0.0)
    assert held_pos[2, 0] == pytest.approx(0.0)
    assert held_pos[3, 0] == pytest.approx(0.05)


def test_clamped_trajectories_no_margin_creep_accel_bound_and_nonzero_velocity_braking(tmp_path: Path):
    """Regression suite for dual-review findings: zero margin creep across trajectories,
    clamped peak acceleration scaling, non-zero initial velocity short braking hold,
    and depth-3 fail-closed when fast velocity physically drives deeper penetration.
    """
    from builtin_interfaces.msg import Duration, Time
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    urdf = tmp_path / 'two_sphere_reg.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    drv = tmp_path / 'two_sphere_reg_driver.yaml'
    drv.write_text(
        'motor_hardware:\n'
        '  motors:\n'
        '    m1: {id: 1, joint: j1, command: {kp: 20, kd: 1}}\n'
        '    m2: {id: 2, joint: j2, command: {kp: 20, kd: 1}}\n',
        encoding='utf-8',
    )
    wm = WorkbenchModel(str(drv), str(urdf))
    wm.collision_pusher = SelfCollisionPusher(urdf, urdf)
    now_ns = 10_000_000_000
    stamp = Time(sec=10, nanosec=0)

    # 1) Zero margin creep over 12 successive clamped trajectories starting at 19.6mm (j1=-0.0304)
    cur_j1 = -0.0304
    d_initial = wm.collision_pusher.min_distance({'j1': cur_j1, 'j2': 0.0})
    assert d_initial == pytest.approx(0.0196, abs=1e-4)
    for _ in range(12):
        fb = JointState(name=['j1', 'j2'], position=[cur_j1, 0.0], velocity=[0.0, 0.0], effort=[0.0, 0.0])
        fb.header.stamp = stamp
        measured = wm.feedback(fb, now_ns)
        traj = JointTrajectory()
        traj.header.stamp = stamp
        traj.joint_names = ['j1']
        traj.points = [
            JointTrajectoryPoint(positions=[cur_j1 - 0.001], velocities=[0.0], time_from_start=Duration(sec=0, nanosec=500_000_000)),
            JointTrajectoryPoint(positions=[-0.048], velocities=[0.0], time_from_start=Duration(sec=1, nanosec=0)),
        ]
        out = wm.joint_trajectory(traj, measured, now_ns)
        cur_j1 = float(out.points[-1].positions[0])
        assert wm.collision_pusher.min_distance({'j1': cur_j1, 'j2': 0.0}) >= d_initial - 1e-5

    # 2) Held waypoint -> resume jump must scale time so quintic peak accel <= 3.0 * vel_limit (6.0 rad/s^2)
    fb_acc = JointState(name=['j1', 'j2'], position=[-0.029, 0.0], velocity=[0.0, 0.0], effort=[0.0, 0.0])
    fb_acc.header.stamp = stamp
    meas_acc = wm.feedback(fb_acc, now_ns)
    traj_acc = JointTrajectory()
    traj_acc.header.stamp = stamp
    traj_acc.joint_names = ['j1', 'j2']
    traj_acc.points = [
        JointTrajectoryPoint(
            positions=[-0.031, 0.01], velocities=[0.0, 0.0], accelerations=[0.0, 0.0],
            time_from_start=Duration(sec=0, nanosec=100_000_000),
        ),
        JointTrajectoryPoint(
            positions=[-0.030, 0.02], velocities=[0.0, 0.0], accelerations=[0.0, 0.0],
            time_from_start=Duration(sec=0, nanosec=200_000_000),
        ),
    ]
    out_acc = wm.joint_trajectory(traj_acc, meas_acc, now_ns)
    assert len(out_acc.points) == 2
    t0 = out_acc.points[0].time_from_start.sec + out_acc.points[0].time_from_start.nanosec * 1e-9
    t1 = out_acc.points[1].time_from_start.sec + out_acc.points[1].time_from_start.nanosec * 1e-9
    dt_seg = t1 - t0
    dp_j2 = abs(out_acc.points[1].positions[1] - out_acc.points[0].positions[1])
    # Min-jerk (zero V/A) peak accel = (10 / sqrt(3)) * dp / dt^2 <= 3.0 * vl (6.0)
    peak_a_j2 = (10.0 / math.sqrt(3.0)) * dp_j2 / (dt_seg * dt_seg)
    assert peak_a_j2 <= 3.0 * wm.limits['j2'][2] + 1e-2

    # 3) Non-zero initial velocity moving toward obstacle uses short braking hold without blocking
    fb_vel = JointState(name=['j1', 'j2'], position=[-0.025, 0.0], velocity=[-0.05, 0.0], effort=[0.0, 0.0])
    fb_vel.header.stamp = stamp
    meas_vel = wm.feedback(fb_vel, now_ns)
    traj_vel = JointTrajectory()
    traj_vel.header.stamp = stamp
    traj_vel.joint_names = ['j1']
    traj_vel.points = [
        JointTrajectoryPoint(positions=[-0.06], velocities=[0.0], time_from_start=Duration(sec=1, nanosec=0)),
    ]
    out_vel = wm.joint_trajectory(traj_vel, meas_vel, now_ns)
    dt_brake = out_vel.points[0].time_from_start.sec + out_vel.points[0].time_from_start.nanosec * 1e-9
    assert dt_brake <= 0.2
    assert out_vel.points[0].positions[0] == pytest.approx(-0.025)
    assert '自碰撞' in wm.last_clamp_notice

    # 4) Depth-3 fail-closed when robot is already near contact and fast measured velocity forces deeper penetration
    fb_fast = JointState(name=['j1', 'j2'], position=[-0.048, 0.0], velocity=[-1.0, 0.0], effort=[0.0, 0.0])
    fb_fast.header.stamp = stamp
    meas_fast = wm.feedback(fb_fast, now_ns)
    traj_fast = JointTrajectory()
    traj_fast.header.stamp = stamp
    traj_fast.joint_names = ['j1']
    traj_fast.points = [
        JointTrajectoryPoint(positions=[-0.06], velocities=[0.0], time_from_start=Duration(sec=1, nanosec=0)),
    ]
    with pytest.raises(ValueError, match='自碰撞风险'):
        wm.joint_trajectory(traj_fast, meas_fast, now_ns)

    # 5) Live pose inside buffer (13.7mm) with (a) partial base_pose missing an optional joint
    #    and (b) tiny compliance overshoot (0.0002 rad above box limit) MUST clamp cleanly without rejecting
    urdf_w = tmp_path / 'two_sphere_13_7.urdf'
    urdf_w.write_text(TWO_SPHERE_URDF.replace('lower="-0.2"', 'lower="-0.35"'), encoding='utf-8')
    pusher_w = SelfCollisionPusher(urdf_w, urdf_w)
    groups_w = [{'name': 'g1', 'motors': [{'id': 1}, {'id': 2}], 'joints': ['j1', 'j2']}]
    motion_w = {'joint_names': ['j1', 'j2'], 'frame_time': 0.1, 'positions': [[-0.30, 0.0], [-0.30, 0.0]]}
    plan_partial = build_bvh_plan(
        motion_w, ['j1', 'j2'], groups_w, {'j1': 2.0, 'j2': 2.0},
        collision_pusher=pusher_w,
        base_pose={'j1': -0.0363},
        joint_limits_map={'j1': (-0.35, 0.2), 'j2': (-0.2, 0.2)},
    )
    assert plan_partial.collision_clamped is True
    assert all(pt.positions[0] == pytest.approx(-0.0363) for pt in plan_partial.points)

    plan_comp = build_bvh_plan(
        motion_w, ['j1', 'j2'], groups_w, {'j1': 2.0, 'j2': 2.0},
        collision_pusher=pusher_w,
        base_pose={'j1': -0.0363, 'j2': 0.0},
        joint_limits_map={'j1': (-0.35, -0.0365), 'j2': (-0.2, 0.2)},
    )
    assert plan_comp.collision_clamped is True
    assert all(pt.positions[0] == pytest.approx(-0.0365) for pt in plan_comp.points)

    # 6) FollowCollisionGuard first-call inside buffer (trapped limits + tiny encoder vel noise + primitive overlap)
    #    holds measured_pose or accepts strictly-improving escape without rejecting
    fg_trap = FollowCollisionGuard(pusher_w, l2_margin_m=0.025, l1_margin_m=0.020)
    out_fg, mod_fg, held_fg = fg_trap.guard(
        {'j1': -0.045, 'j2': 0.0},
        ['j1'],
        {'j1': (-0.35, -0.0363), 'j2': (-0.2, 0.2)},
        measured_pose={'j1': -0.0363, 'j2': 0.0},
        measured_vel={'j1': -0.005, 'j2': 0.0},
        velocity_limits={'j1': 2.0, 'j2': 2.0},
    )
    assert mod_fg is True and held_fg is True
    assert out_fg['j1'] == pytest.approx(-0.0363)

    # Primitive overlap (d_meas = -5mm) with user moving toward safety (-0.055 -> -0.040, +15mm gain) is accepted!
    fg_ov = FollowCollisionGuard(pusher_w, l2_margin_m=0.025, l1_margin_m=0.020)
    out_ov, mod_ov, held_ov = fg_ov.guard(
        {'j1': -0.040, 'j2': 0.0},
        ['j1'],
        {'j1': (-0.35, -0.040), 'j2': (-0.2, 0.2)},
        measured_pose={'j1': -0.055, 'j2': 0.0},
        measured_vel={'j1': 0.0, 'j2': 0.0},
        velocity_limits={'j1': 2.0, 'j2': 2.0},
    )
    assert mod_ov is True and held_ov is False
    assert out_ov['j1'] == pytest.approx(-0.040)

    # Primitive overlap (d_meas = -5mm) pinned at limit holds safely without rejecting
    fg_ov_hold = FollowCollisionGuard(pusher_w, l2_margin_m=0.025, l1_margin_m=0.020)
    out_ov_h, mod_ov_h, held_ov_h = fg_ov_hold.guard(
        {'j1': -0.060, 'j2': 0.0},
        ['j1'],
        {'j1': (-0.35, -0.055), 'j2': (-0.2, 0.2)},
        measured_pose={'j1': -0.055, 'j2': 0.0},
        measured_vel={'j1': -0.002, 'j2': 0.0},
        velocity_limits={'j1': 2.0, 'j2': 2.0},
    )
    assert mod_ov_h is True and held_ov_h is True
    assert out_ov_h['j1'] == pytest.approx(-0.055)


def test_robot2_wrist_follow_20hz_slider_static_isolation_and_gains():
    import yaml
    from robot_transmission import Axis
    from robot_transmission.coupled_limits import CoupledLimits

    driver, urdf, srdf = _robot2_paths()
    if not driver.is_file() or not urdf.is_file() or not srdf.is_file():
        pytest.skip('robot2 assets not available')

    wm = WorkbenchModel(str(driver), str(urdf))
    cl_doc = yaml.safe_load((driver.parent / 'coupled_limits.yaml').read_text(encoding='utf-8'))
    coupled = CoupledLimits(cl_doc['coupled_limits'], wm.joint_names)
    for mid in (13, 14, 22, 23):
        assert wm.policy_defaults[mid]['kp'] == pytest.approx(0.004)
        assert wm.policy_defaults[mid]['kd'] == pytest.approx(0.5)

    assert wm.follow_velocity_limits['left_wrist_pitch'] == pytest.approx(0.85)
    assert wm.follow_velocity_limits['right_wrist_pitch'] == pytest.approx(0.85)
    assert wm.follow_velocity_limits['left_wrist_roll'] == pytest.approx(1.6)
    assert wm.follow_velocity_limits['right_wrist_roll'] == pytest.approx(1.6)

    # Confirm peak Vaxor 2550 actuator velocity stays <= 4.189 rad/s across the coupled wrist workspace
    for j_pitch, j_roll, a_pair in (
        ('left_wrist_pitch', 'left_wrist_roll', ('motor_13', 'motor_14')),
        ('right_wrist_pitch', 'right_wrist_roll', ('motor_22', 'motor_23')),
    ):
        vp = wm.follow_velocity_limits[j_pitch]
        vr = wm.follow_velocity_limits[j_roll]
        eps = 1e-4
        lo_p, hi_p = cl_doc['joint_limits'][j_pitch]
        lo_r, hi_r = cl_doc['joint_limits'][j_roll]
        for q_p in np.linspace(lo_p, hi_p, 11):
            for q_r in np.linspace(lo_r, hi_r, 11):
                pose = {n: 0.0 for n in wm.joint_names}
                pose[j_pitch], pose[j_roll] = float(q_p), float(q_r)
                try:
                    coupled.validate(pose, groups=['left_wrist' if 'left' in j_pitch else 'right_wrist'])
                except ValueError:
                    continue
                for jn, v_cmd in ((j_pitch, vp), (j_roll, vr)):
                    qp = {n: Axis(pose[n]) for n in wm.joint_names}
                    qm = {n: Axis(pose[n]) for n in wm.joint_names}
                    qp[jn] = Axis(pose[jn] + eps)
                    qm[jn] = Axis(pose[jn] - eps)
                    ap, am = wm.model.joint_to_actuator(qp), wm.model.joint_to_actuator(qm)
                    for an in a_pair:
                        motor_vel = abs(ap[an].position - am[an].position) / (2.0 * eps) * v_cmd
                        assert motor_vel <= 4.189 + 1e-3, (jn, q_p, q_r, an, motor_vel)

    guard = wm.follow_collision_guard
    assert guard is not None
    box_lim = {n: (wm.limits[n][0], wm.limits[n][1]) for n in wm.joint_names}
    vel_lim = {n: wm.follow_velocity_limits.get(n, wm.limits[n][2]) for n in wm.joint_names}

    # 1) Continuous 20 Hz multi-step slider sweeps in free space MUST never trigger init_pad blow-up
    free_base = {
        n: 0.0
        for n in wm.joint_names
        if wm.collision_pusher and n in wm.collision_pusher.active_pair_joints
    }
    for n in wm.joint_names:
        free_base.setdefault(n, 0.0)
    free_base['left_shoulder_roll'] = 0.5
    free_base['right_shoulder_roll'] = -0.5
    for jn, targets in (
        ('left_wrist_pitch', np.linspace(0.02, 0.36, 18)),
        ('left_wrist_roll', np.linspace(-0.75, 0.60, 18)),
        ('right_wrist_pitch', np.linspace(-0.36, 0.36, 18)),
        ('left_elbow_pitch', np.linspace(-0.05, -1.20, 20)),
    ):
        guard.reset()
        meas = dict(free_base)
        for step_idx, tgt_v in enumerate(targets):
            req = dict(meas)
            req[jn] = float(tgt_v)
            out, mod, held = guard.guard(
                req, [jn], box_lim, workspace=wm.workspace,
                measured_pose=meas, velocity_limits=vel_lim,
                now_s=step_idx * 0.05, require_full_state=True, adaptive_subset=True,
                recovery_joints=wm.joint_names,
            )
            assert not mod and not held, (jn, step_idx, tgt_v, out[jn])
            # Simulate realistic partial physical lag (~35% toward latest target)
            meas[jn] = meas[jn] + 0.35 * (out[jn] - meas[jn])

    # 2) Static-pair isolation: unrelated resting pair < 5 mm on left arm must NOT block right wrist drags!
    static_tight = dict(free_base)
    static_tight['left_shoulder_roll'] = 0.0
    static_tight['left_scapula_roll'] = -0.15
    static_tight['pelvis_pitch'] = -0.25
    assert 0.001 <= wm.collision_pusher.min_distance(static_tight) < 0.005

    guard.reset()
    meas_iso = dict(static_tight)
    for step_idx, (rwp, rwr) in enumerate(zip(np.linspace(-0.32, 0.32, 16), np.linspace(-0.55, 0.55, 16))):
        req_iso = dict(meas_iso)
        req_iso['right_wrist_pitch'] = float(rwp)
        req_iso['right_wrist_roll'] = float(rwr)
        out_iso, mod_iso, held_iso = guard.guard(
            req_iso, ['right_wrist_pitch', 'right_wrist_roll'], box_lim, workspace=wm.workspace,
            measured_pose=meas_iso, velocity_limits=vel_lim,
            now_s=step_idx * 0.05, require_full_state=True, adaptive_subset=True,
            recovery_joints=wm.joint_names,
        )
        assert not mod_iso and not held_iso
        assert out_iso['left_shoulder_roll'] == pytest.approx(meas_iso['left_shoulder_roll'])
        assert out_iso['left_forearm_yaw'] == pytest.approx(meas_iso['left_forearm_yaw'])
        meas_iso['right_wrist_pitch'] += 0.3 * (out_iso['right_wrist_pitch'] - meas_iso['right_wrist_pitch'])
        meas_iso['right_wrist_roll'] += 0.3 * (out_iso['right_wrist_roll'] - meas_iso['right_wrist_roll'])


def test_follow_guard_monotonic_recovery_escape_20hz(tmp_path: Path):
    urdf = tmp_path / 'two_sphere_escape.urdf'
    urdf.write_text(TWO_SPHERE_URDF.replace('lower="-0.2"', 'lower="-0.35"'), encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    guard = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020, max_call_delta_rad=1.0)
    vel_lim = {'j1': 1.0, 'j2': 1.0}

    # Step outward through progressive box limits at 20 Hz from 5 mm -> 10 mm -> 15 mm -> 25 mm
    steps = [
        (-0.045, -0.040, (-0.35, -0.040), -0.040),  # 5mm -> 10mm
        (-0.043, -0.035, (-0.35, -0.035), -0.035),  # -> 15mm
        (-0.039, -0.025, (-0.35, 0.20), -0.025),    # -> 25mm
    ]
    for idx, (m_j1, req_j1, lim_j1, exp_j1) in enumerate(steps):
        out, _mod, held = guard.guard(
            {'j1': req_j1, 'j2': 0.0},
            ['j1'],
            {'j1': lim_j1, 'j2': (-0.2, 0.2)},
            measured_pose={'j1': m_j1, 'j2': 0.0},
            velocity_limits=vel_lim,
            now_s=idx * 0.05,
        )
        assert not held
        assert out['j1'] == pytest.approx(exp_j1, abs=1e-4)

    # Attempting to drag DEEPER mid-escape while earlier poses sit in flight is blocked safely
    out_b, mod_b, held_b = guard.guard(
        {'j1': -0.042, 'j2': 0.0},
        ['j1'],
        {'j1': (-0.35, 0.20), 'j2': (-0.2, 0.2)},
        measured_pose={'j1': -0.030, 'j2': 0.0},
        velocity_limits=vel_lim,
        now_s=0.15,
    )
    assert out_b['j1'] >= -0.030 - 1e-4
    assert not mod_b or not held_b or out_b['j1'] >= -0.030 - 1e-4


def test_follow_guard_37dof_encoder_sag_no_box_blowup_and_fast():
    """Real 37-DOF pose with static pelvis<->forearm < 20mm and 1.5mrad encoder jitter on all joints
    must keep _reachable_box scoped to the 1 dragged wrist joint and run in a few milliseconds."""
    import time
    robot2_urdf = (
        Path(__file__).resolve().parents[2]
        / 'robot_description/models/robot2/urdf/robot2.standalone.urdf'
    )
    if not robot2_urdf.is_file():
        pytest.skip('robot2 standalone URDF not present')
    col_urdf, col_srdf = resolve_collision_assets(robot2_urdf)
    pusher = SelfCollisionPusher(robot2_urdf, col_urdf, col_srdf)
    guard = FollowCollisionGuard(pusher)

    base = {
        'waist_yaw': -0.0108, 'left_shoulder_roll': 0.0195, 'left_forearm_yaw': 0.0307,
        'right_shoulder_pitch': 0.0234, 'pelvis_pitch': -0.2531, 'right_ankle_roll': -0.0224,
        'right_wrist_roll': -0.0009, 'left_scapula_roll': -0.1464, 'left_wrist_roll': -0.0006,
        'left_scapula_yaw': 0.144, 'left_wrist_pitch': 0.0011, 'left_hip_roll': -0.0028,
        'right_forearm_yaw': -0.0312, 'right_scapula_yaw': -0.1956, 'right_wrist_pitch': 0.0006,
        'left_shoulder_yaw': -0.0456, 'waist_roll': -0.0019, 'left_elbow_pitch': 0.0029,
        'pelvis_roll': -0.0031, 'waist_pitch': 0.0784, 'right_scapula_roll': 0.1466,
        'right_shoulder_roll': 0.0125, 'left_hip_pitch': 0.2253, 'right_ankle_pitch': -0.0422,
        'right_knee_pitch': 0.0262, 'right_shank_yaw': -0.0288, 'right_hip_yaw': -0.004,
        'right_hip_roll': 0.0189, 'left_knee_pitch': 0.0454, 'right_hip_pitch': 0.2418,
        'left_hip_yaw': -0.0174, 'right_shoulder_yaw': 0.044, 'left_ankle_roll': -0.0177,
        'left_shoulder_pitch': 0.0038, 'left_ankle_pitch': -0.0569, 'left_shank_yaw': 0.0282,
        'right_elbow_pitch': -0.0311,
    }
    limits = {k: (-3.0, 3.0) for k in base}
    vlim = {k: 1.0 for k in base}
    vlim['left_wrist_pitch'] = 0.85

    hold = dict(base)
    t_sim = 100.0
    max_dt_ms = 0.0
    for step in range(8):
        t_sim += 0.05
        meas = {k: v + 0.0015 * ((step % 3) - 1) for k, v in base.items()}
        req = dict(hold)
        req['left_wrist_pitch'] = base['left_wrist_pitch'] + 0.05 * (step + 1)
        # Include a previously-commanded stationary joint ('left_forearm_yaw') after step 0
        movable = ['left_wrist_pitch'] if step == 0 else ['left_forearm_yaw', 'left_wrist_pitch']
        t0 = time.perf_counter()
        out, clamped, held = guard.guard(
            req, movable, limits,
            measured_pose=meas, measured_vel={k: 0.0 for k in base},
            velocity_limits=vlim, now_s=t_sim,
        )
        max_dt_ms = max(max_dt_ms, (time.perf_counter() - t0) * 1000.0)
        assert not clamped and not held
        assert out['left_wrist_pitch'] == pytest.approx(req['left_wrist_pitch'])
        assert set(guard._reachable_box) == {'left_wrist_pitch'}
        hold = dict(out)
    assert max_dt_ms < 50.0


def test_follow_guard_controller_state_reanchors_and_prunes_settled(tmp_path: Path):
    """Synced RT ~/command_state feedback immediately prunes settled joints from _reachable_box."""
    urdf = tmp_path / 'two_sphere_sync.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    guard = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020, max_call_delta_rad=1.0)
    limits = {'j1': (-0.2, 0.2), 'j2': (-0.2, 0.2)}
    vlim = {'j1': 1.0, 'j2': 1.0}

    out1, mod1, held1 = guard.guard(
        {'j1': 0.05, 'j2': 0.0}, ['j1'], limits,
        measured_pose={'j1': 0.0, 'j2': 0.0}, velocity_limits=vlim, now_s=1.0,
    )
    assert not mod1 and not held1
    assert 'j1' in guard._reachable_box

    # Controller reports synced and settled at j1=0.05, v=0.0 -> box is pruned before moving j2
    ctrl_state = {
        'position': {'j1': 0.05, 'j2': 0.0},
        'velocity': {'j1': 0.0, 'j2': 0.0},
        'stamp_s': 1.04,
        'target_stamp_ns': 1_000_000_000,
        'synced': True,
    }
    out2, mod2, held2 = guard.guard(
        {'j1': 0.05, 'j2': 0.04}, ['j1', 'j2'], limits,
        measured_pose={'j1': 0.049, 'j2': 0.0}, velocity_limits=vlim, now_s=1.05,
        controller_state=ctrl_state,
    )
    assert not mod2 and not held2
    assert out2['j2'] == pytest.approx(0.04)
    assert set(guard._reachable_box) == {'j2'}


def test_workbench_transient_stale_cert_rejects_without_dropping_control(tmp_path: Path):
    """Transient certification-window expiry on a single slider tick rejects input instead of calling _fail()."""
    from types import SimpleNamespace
    import threading
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import JointState
    from motor_hardware_interface import workbench_control as wc

    ctrl = wc.WorkbenchControl.__new__(wc.WorkbenchControl)
    ctrl._connected_clients = 1
    ctrl._stopping = False
    ctrl._busy = False
    ctrl._pending_follow = None
    ctrl._mode = 'follow'
    ctrl._active = ['follow_controller']
    ctrl._input_floor_ns = 0
    ctrl._follow_stamp = 0
    ctrl._follow_targets = {}
    ctrl._follow_commanded = set()
    ctrl._enable_hold = False
    ctrl._enable_hold_reason = ''
    ctrl._pending_enable_hold = False
    ctrl._clamp_notice = ''
    ctrl._reject = ''
    ctrl._feedback_lock = threading.Lock()
    ctrl._follow_cmd_state_sample = None
    ctrl._follow_cmd_state_received = 0.0
    ctrl._last_published_follow_ns = 0
    ctrl.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000))
    ctrl._measured = lambda: {'j1': wc.Axis(0.0)}
    out_msg = JointState(name=['j1'], position=[0.05])
    out_msg.header.stamp = Time(sec=9, nanosec=0)
    ctrl.mapping = SimpleNamespace(
        joint_target=lambda *a, **kw: out_msg,
        last_clamp_notice='',
    )
    rejected = []
    failed = []
    ctrl._reject_input = lambda err: rejected.append(str(err))
    ctrl._fail = lambda err: failed.append(str(err))
    ctrl._publish_status = lambda **kw: None

    # 1) Transient stale cert window -> _reject_input (control stays active, no _fail)
    ctrl._publish_follow = lambda _out: (_ for _ in ()).throw(
        ValueError('连续跟随认证已超出有效时间窗，已拒绝发布')
    )
    req = JointState(name=['j1'], position=[0.05])
    req.header.stamp = Time(sec=10, nanosec=0)
    ctrl._on_joint_target(req)
    assert len(rejected) == 1 and '超出有效时间窗' in rejected[0]
    assert not failed

    # 2) Structural subscriber loss -> still calls _fail (fail-closed)
    ctrl._publish_follow = lambda _out: (_ for _ in ()).throw(
        ValueError('连续跟随控制器订阅不可达')
    )
    req2 = JointState(name=['j1'], position=[0.06])
    req2.header.stamp = Time(sec=10, nanosec=50_000_000)
    ctrl._on_joint_target(req2)
    assert len(failed) == 1 and '订阅不可达' in failed[0]


def test_follow_guard_18dof_40hz_rt_anchored_and_1frame_lag_no_false_lockup():
    """18-DOF dual-arm 40 Hz realtime follow with fresh RT command_state (lag=0 and lag=1)
    must stay in 1D timeline verification with zero false clamps and fast execution."""
    import time
    from motor_hardware_interface.trajectory_planner import WorkbenchModel
    from robot_transmission import Axis
    from builtin_interfaces.msg import Time as RosTime
    from sensor_msgs.msg import JointState

    models_dir = Path(__file__).resolve().parents[2] / 'robot_description/models/robot2'
    cfg = models_dir / 'config/motor_driver.yaml'
    urdf = models_dir / 'urdf/robot2.urdf'
    if not cfg.is_file() or not urdf.is_file():
        pytest.skip('robot2 assets not present')

    wm0 = WorkbenchModel(str(cfg), str(urdf))
    arm18 = [
        j for j in wm0.joint_names
        if j.startswith((
            'left_scapula', 'left_shoulder', 'left_elbow', 'left_forearm', 'left_wrist',
            'right_scapula', 'right_shoulder', 'right_elbow', 'right_forearm', 'right_wrist',
        ))
    ]
    assert len(arm18) == 18

    for lag in (0, 1):
        wm = WorkbenchModel(str(cfg), str(urdf))
        pose40 = {n: 0.0 for n in list(wm.joint_names) + ['neck_yaw', 'neck_pitch', 'neck_roll']}
        now_ns = 1_750_000_000_000_000_000

        def _meas(pdict, ts_ns):
            m = JointState(
                name=list(wm.joint_names),
                position=[pdict[n] for n in wm.joint_names],
                velocity=[0.0] * len(wm.joint_names),
                effort=[0.0] * len(wm.joint_names),
            )
            m.header.stamp = RosTime(sec=ts_ns // 10**9, nanosec=ts_ns % 10**9)
            return wm.feedback(m, ts_ns, external_positions={'neck_yaw': 0.0, 'neck_pitch': 0.0, 'neck_roll': 0.0})

        hold = JointState(name=list(wm.joint_names), position=[0.0] * len(wm.joint_names))
        hold.header.stamp = RosTime(sec=now_ns // 10**9, nanosec=now_ns % 10**9)
        out0 = wm.joint_target(hold, _meas(pose40, now_ns), now_ns, commanded=set(), reset_guard=True, dry_run=False)
        history = [{n: v for n, v in zip(out0.name, out0.position)}]
        cur = dict(pose40)
        dts_ms = []

        for idx in range(1, 21):
            now_ns += 25_000_000  # 40 Hz
            frac = idx / 20.0
            # Outward dual-arm motion (away from torso) across all 18 arm DOFs
            goal_map = {
                'left_shoulder_pitch': -0.35 * frac,
                'left_shoulder_roll': 0.25 * frac,
                'left_shoulder_yaw': 0.15 * frac,
                'left_elbow_pitch': -0.30 * frac,
                'left_forearm_yaw': 0.15 * frac,
                'left_wrist_pitch': 0.10 * frac,
                'left_wrist_roll': 0.10 * frac,
                'right_shoulder_pitch': -0.35 * frac,
                'right_shoulder_roll': -0.25 * frac,
                'right_shoulder_yaw': -0.15 * frac,
                'right_elbow_pitch': -0.30 * frac,
                'right_forearm_yaw': -0.15 * frac,
                'right_wrist_pitch': 0.10 * frac,
                'right_wrist_roll': -0.10 * frac,
            }
            pos = [goal_map.get(j, 0.0) for j in arm18]
            msg = JointState(name=arm18, position=pos)
            msg.header.stamp = RosTime(sec=now_ns // 10**9, nanosec=now_ns % 10**9)
            applied_idx = max(0, len(history) - 1 - lag)
            unconf = history[applied_idx + 1:]
            ctrl_state = {
                'position': dict(cur),
                'velocity': {n: 0.0 for n in wm.joint_names},
                'stamp_s': (now_ns - 10_000_000) * 1e-9,
                'target_stamp_ns': now_ns - (lag + 1) * 25_000_000,
                'synced': len(unconf) == 0,
                'applied_target': history[applied_idx],
                'unconfirmed_targets': unconf,
            }
            t0 = time.perf_counter()
            out = wm.joint_target(
                msg, _meas(cur, now_ns), now_ns,
                {n: Axis(v) for n, v in history[-1].items()},
                commanded=set(arm18), reset_guard=False, dry_run=False,
                controller_state=ctrl_state,
            )
            dts_ms.append((time.perf_counter() - t0) * 1000.0)
            assert wm.last_clamp_notice == '', f'lag={lag} f{idx}: unexpected clamp {wm.last_clamp_notice}'
            om = dict(zip(out.name, out.position))
            history.append(om)
            for j in arm18:
                cur[j] = cur[j] + 0.5 * (om[j] - cur[j])

        assert abs(cur['right_shoulder_pitch'] - (-0.35)) < 0.03
        assert abs(cur['left_shoulder_pitch'] - (-0.35)) < 0.03
        if lag == 0:
            assert (sum(dts_ms) / len(dts_ms)) < 35.0


def test_rt_envelope_encloses_velocity_different_unconfirmed_switch_and_scurve_smoothing():
    """Verify P0-1/P0-2/P1-2/P1-3 fixes:
    1) _reachable_pv_on_interval + 2-corner rollout strictly encloses DeepSeek's velocity-different reversal counterexample.
    2) jerk_smoothing_s boxcar bound encloses C++ S-curve smoothing error amax*Ts^2/24.
    3) _CollisionView.lever_cache lives on the view instance (no id() reuse hazard).
    """
    vmax = 2.6787
    p0, v0 = 0.05380, 0.91136
    base_tgt, unconf_u, cand = 0.48828, -0.49399, -0.48139
    t_sw = 0.005
    t_tot = 0.13693

    # True RT trajectory: execute base_tgt for 5ms, switch to unconf_u until t_tot, then switch to cand.
    r_b, a_b, _ = SelfCollisionPusher._position_profile_plan(p0, v0, base_tgt, vmax)
    p5, v5 = SelfCollisionPusher._position_profile_eval_pv(p0, v0, base_tgt, r_b, a_b, t_sw)
    r_u, a_u, _ = SelfCollisionPusher._position_profile_plan(p5, v5, unconf_u, vmax)
    p_true, v_true = SelfCollisionPusher._position_profile_eval_pv(p5, v5, unconf_u, r_u, a_u, t_tot - t_sw)
    r_tr_c, a_tr_c, d_tr = SelfCollisionPusher._position_profile_plan(p_true, v_true, cand, vmax)

    t_lo, t_hi = min(base_tgt, unconf_u), max(base_tgt, unconf_u)
    rem_lo, acc_lo, _ = SelfCollisionPusher._position_profile_plan(p0, v0, t_lo, vmax)
    rem_hi, acc_hi, _ = SelfCollisionPusher._position_profile_plan(p0, v0, t_hi, vmax)
    p_lo, p_hi, v_lo, v_hi = FollowCollisionGuard._reachable_pv_on_interval(
        p0, v0, t_lo, t_hi, vmax, t_tot, t_tot, rem_lo, acc_lo, rem_hi, acc_hi,
    )
    assert p_lo - 1e-9 <= p_true <= p_hi + 1e-9
    assert v_lo - 1e-9 <= v_true <= v_hi + 1e-9

    # 2-corner rollout bracket Q(p_lo, v_lo -> cand) .. Q(p_hi, v_hi -> cand) MUST enclose Q(p_true, v_true -> cand) for all t'.
    r_lo, a_lo, d_lo = SelfCollisionPusher._position_profile_plan(p_lo, v_lo, cand, vmax)
    r_hi, a_hi, d_hi = SelfCollisionPusher._position_profile_plan(p_hi, v_hi, cand, vmax)
    for k in range(201):
        tp = max(d_lo, d_hi, d_tr) * k / 200.0
        qt = SelfCollisionPusher._position_profile_eval(p_true, v_true, cand, r_tr_c, a_tr_c, tp)
        qlo = SelfCollisionPusher._position_profile_eval(p_lo, v_lo, cand, r_lo, a_lo, tp)
        qhi = SelfCollisionPusher._position_profile_eval(p_hi, v_hi, cand, r_hi, a_hi, tp)
        assert qlo - 1e-9 <= qt <= qhi + 1e-9

    # Exact boxcar S-curve remainder: |q_smooth(t) - q_raw(max(0, t - Ts/2))| <= amax * Ts^2 / 24
    vmax2 = 2.5621
    amax2 = 2.0 * vmax2
    ts = 0.05
    p0_2, tgt_2 = -0.78466, 1.93970
    r2, a2, d2 = SelfCollisionPusher._position_profile_plan(p0_2, 0.0, tgt_2, vmax2)
    bound2 = amax2 * ts * ts / 24.0
    for k in range(101):
        t = (d2 + ts) * k / 100.0
        us = np.linspace(t - ts, t, 101)
        qs = [
            p0_2 if u <= 0.0 else SelfCollisionPusher._position_profile_eval(p0_2, 0.0, tgt_2, r2, a2, float(u))
            for u in us
        ]
        q_sm = float(np.trapz(qs, us) / ts)
        t_mid = max(0.0, t - 0.5 * ts)
        q_ref = p0_2 if t_mid <= 0.0 else SelfCollisionPusher._position_profile_eval(p0_2, 0.0, tgt_2, r2, a2, t_mid)
        assert abs(q_sm - q_ref) <= bound2 + 1e-5


def test_follow_guard_external_moving_neck_does_not_fail_rt_anchor():
    """External subsystem joints (neck_*) moving via /joint_states are absent from follow_controller
    command_state; moving neck must stay in collision view without triggering partial-RT fail-closed."""
    driver_yaml, urdf, srdf = _robot2_paths()
    if not urdf.is_file() or not srdf.is_file():
        pytest.skip('robot2 assets not available')
    col_urdf, col_srdf = resolve_collision_assets(urdf)
    pusher = SelfCollisionPusher(urdf, col_urdf, col_srdf)
    model = WorkbenchModel(str(driver_yaml), str(urdf))
    body_joints = list(model.joint_names)
    limits = {n: (model.limits[n][0], model.limits[n][1]) for n in body_joints}
    vlims = {n: model.follow_velocity_limits.get(n, float(model.limits[n][2])) for n in body_joints}
    assert 'neck_pitch' in pusher.joint_to_q and 'neck_pitch' not in limits

    guard = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010)
    base_body = {n: 0.0 for n in body_joints}
    base_body['left_shoulder_roll'] = 0.25
    base_body['right_shoulder_roll'] = -0.25
    ext_pose = {'neck_yaw': 0.0, 'neck_pitch': 0.40, 'neck_roll': 0.0}

    # Frame 1: establish _last_safe with initial neck pose
    meas1 = {**base_body, **ext_pose}
    req1 = dict(meas1)
    req1['left_shoulder_roll'] = 0.28
    cs1 = {
        'position': dict(base_body),
        'velocity': {n: 0.0 for n in body_joints},
        'stamp_s': 10.0,
        'target_stamp_ns': 0,
        'synced': True,
        'applied_target': dict(base_body),
        'unconfirmed_targets': [],
        'jerk_smoothing_s': 0.05,
    }
    safe1, mod1, held1 = guard.guard(
        req1, ['left_shoulder_roll'], limits,
        measured_pose=meas1, velocity_limits=vlims, now_s=10.01,
        require_full_state=True, adaptive_subset=True, controller_state=cs1,
    )
    assert not mod1 and not held1

    # Frame 2: independent neck_controller moves neck_pitch by 0.05 rad while arm streams forward
    ext_pose2 = {'neck_yaw': 0.02, 'neck_pitch': 0.35, 'neck_roll': 0.0}
    meas2 = {**base_body, **ext_pose2}
    meas2['left_shoulder_roll'] = 0.26
    req2 = dict(meas2)
    req2['left_shoulder_roll'] = 0.31
    cs2 = {
        'position': {**base_body, 'left_shoulder_roll': 0.26},
        'velocity': {**{n: 0.0 for n in body_joints}, 'left_shoulder_roll': 0.20},
        'stamp_s': 10.025,
        'target_stamp_ns': 1,
        'synced': True,
        'applied_target': {k: safe1[k] for k in body_joints},
        'unconfirmed_targets': [],
        'jerk_smoothing_s': 0.05,
    }
    safe2, mod2, held2 = guard.guard(
        req2, ['left_shoulder_roll'], limits,
        measured_pose=meas2, velocity_limits=vlims, now_s=10.035,
        require_full_state=True, adaptive_subset=True, controller_state=cs2,
    )
    assert not mod2 and not held2
    assert safe2['left_shoulder_roll'] == pytest.approx(0.31)


def test_rt_envelope_overshoot_subinterval_and_late_switch_horizon(tmp_path: Path):
    """Regression tests for P0-1(a) [0, tb] velocity-energy bound and New P1 multi-target horizon."""
    # 1) P0-1(a): halving leaf [0.219140625, 0.22] after pre-ta overshoot with seq_order=-1
    vmax = 3.0
    p0, v0 = -0.05224088, 0.59953829
    t_max, t_min = -0.05061629415953234, -0.06374179850729274
    r_lo, a_lo, _ = SelfCollisionPusher._position_profile_plan(p0, v0, t_min, vmax)
    r_hi, a_hi, _ = SelfCollisionPusher._position_profile_plan(p0, v0, t_max, vmax)
    pl, ph, vl, vh = FollowCollisionGuard._reachable_pv_on_interval(
        p0, v0, t_min, t_max, vmax, 0.219140625, 0.22, r_lo, a_lo, r_hi, a_hi, -1,
    )
    p1, v1 = SelfCollisionPusher._position_profile_eval_pv(p0, v0, t_max, r_hi, a_hi, 0.18784741)
    r2, a2, _ = SelfCollisionPusher._position_profile_plan(p1, v1, t_min, vmax)
    pt, vt = SelfCollisionPusher._position_profile_eval_pv(p1, v1, t_min, r2, a2, 0.21974743 - 0.18784741)
    assert pl - 1e-9 <= pt <= ph + 1e-9
    assert vl - 1e-9 <= vt <= vh + 1e-9

    # 2) New P1: late switch inside cmd_age_s=0.22 when max_dur=0.1414 < cmd_age_s
    # True state at t=0.206 (switch at 0.121 to 0.01) is (p=0.00682, v=0.11284).
    # Verify _verify_rt_envelope_certified actually inspects past max_dur=0.1414 up to cmd_age_s=0.22!
    urdf = tmp_path / 'two_sphere_horizon.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    guard = FollowCollisionGuard(pusher, l2_margin_m=0.015, l1_margin_m=0.010)
    # Place j1 at -0.036 (d = 14mm < 15mm) ONLY reachable if late switch to -0.036 happens after max_dur
    # Start at p0=-0.030 (d=20mm), base=-0.030, unconf=-0.036 (max_dur = sqrt(2*0.006/1.0)=0.1095s < 0.22s),
    # cand=-0.020: envelope MUST catch the late switch to -0.036 reaching d=14mm < 15mm!
    d_env = guard._verify_rt_envelope_certified(
        0.22,
        {'j1': -0.030, 'j2': 0.0},
        {'j1': 0.0, 'j2': 0.0},
        {'j1': -0.036, 'j2': 0.0},
        {'j1': -0.030, 'j2': 0.0},
        {'j1': -0.030, 'j2': 0.0},
        {'j1': -0.020, 'j2': 0.0},
        {'j1': 1.0, 'j2': 1.0},
        0.015,
        True,
        view=pusher._full_view,
        required_rt_joints=frozenset({'j1'}),
        target_order={'j1': -1, 'j2': 0},
    )
    assert d_env < 0.015


def test_follow_guard_snapshot_restore_and_smoothing_parity(tmp_path: Path):
    """Guard snapshot/restore rolls back rejected publishes cleanly, and jerk smoothing applies to certified profiles."""
    urdf = tmp_path / 'two_sphere_snap.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    guard = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020)
    limits = {'j1': (-0.5, 0.5), 'j2': (-0.5, 0.5)}
    vlims = {'j1': 2.0, 'j2': 2.0}

    p0 = {'j1': 0.02, 'j2': 0.0}
    safe1, mod1, held1 = guard.guard(
        {'j1': 0.05, 'j2': 0.0}, ['j1'], limits,
        measured_pose=p0, velocity_limits=vlims, now_s=1.0,
    )
    assert not mod1 and not held1
    assert safe1['j1'] == pytest.approx(0.05)

    snap = guard.snapshot()
    safe2, mod2, held2 = guard.guard(
        {'j1': 0.12, 'j2': 0.0}, ['j1'], limits,
        measured_pose={'j1': 0.05, 'j2': 0.0}, velocity_limits=vlims, now_s=1.025,
    )
    assert not mod2 and not held2
    assert guard._last_safe is not None and guard._last_safe['j1'] == pytest.approx(0.12)

    guard.restore(snap)
    assert guard._last_safe is not None and guard._last_safe['j1'] == pytest.approx(0.05)

    # Smoothing remainder amax * Ts^2 / 24 strictly lowers the certified lower bound when jerk_smoothing_s > 0.
    lb_raw = pusher.min_profile_distance_certified(
        {'j1': 0.0, 'j2': 0.0}, {'j1': 0.0, 'j2': 0.0}, {'j1': 0.05, 'j2': 0.0},
        vlims, threshold_m=0.020, jerk_smoothing_s=0.0,
    )
    lb_smooth = pusher.min_profile_distance_certified(
        {'j1': 0.0, 'j2': 0.0}, {'j1': 0.0, 'j2': 0.0}, {'j1': 0.05, 'j2': 0.0},
        vlims, threshold_m=0.020, jerk_smoothing_s=0.10,
    )
    assert lb_smooth < lb_raw - 1e-3


def test_vectorized_profile_and_active_pair_pruning_match_exact_eval(tmp_path: Path):
    """Vectorized PositionProfile batch eval and active-pair pruning must match scalar/full evaluation exactly."""
    urdf = tmp_path / 'two_sphere_vec.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)

    # 1) Vectorized batch evaluator matches scalar _position_profile_eval across all 3 segments + settled tail.
    cases = [
        (0.0, 0.0, 0.4, 2.0),
        (0.2, 1.5, -0.3, 1.8),
        (-0.1, -0.8, -0.05, 1.2),
        (0.05, 0.0, 0.05, 2.0),
    ]
    plans = [SelfCollisionPusher._position_profile_plan(*c) for c in cases]
    p0 = np.array([c[0] for c in cases], dtype=np.float64)
    v0 = np.array([c[1] for c in cases], dtype=np.float64)
    tgt = np.array([c[2] for c in cases], dtype=np.float64)
    r0 = np.array([pl[0][0] for pl in plans], dtype=np.float64)
    r1 = np.array([pl[0][1] for pl in plans], dtype=np.float64)
    r2 = np.array([pl[0][2] for pl in plans], dtype=np.float64)
    a0 = np.array([pl[1][0] for pl in plans], dtype=np.float64)
    a2 = np.array([pl[1][2] for pl in plans], dtype=np.float64)
    tot = r0 + r1 + r2
    for t in (0.0, 0.01, 0.05, 0.15, 0.35, 1.0, 5.0):
        vec = SelfCollisionPusher._position_profile_eval_batch(p0, v0, tgt, r0, r1, r2, a0, a2, tot, t)
        for i, (cp0, cv0, ctgt, _vmax) in enumerate(cases):
            rem_i, acc_i, _dur_i = plans[i]
            scalar = SelfCollisionPusher._position_profile_eval(cp0, cv0, ctgt, rem_i, acc_i, t)
            assert vec[i] == pytest.approx(scalar, abs=1e-12)

    # 2) Pair-subset FCL evaluation matches full _pair_distances_for_q on robot2 if assets exist.
    driver, urdf_r2, srdf_r2 = _robot2_paths()
    if driver.is_file() and urdf_r2.is_file() and srdf_r2.is_file():
        wm_r2 = WorkbenchModel(str(driver), str(urdf_r2))
        p_r2 = wm_r2.collision_pusher
        assert p_r2 is not None
        q_test = p_r2._q_neutral.copy()
        full_d = p_r2._pair_distances_for_q(q_test, view=p_r2._full_view)
        sub_idx = np.array([0, 3, 7, 15, len(full_d) - 1], dtype=np.intp)
        sub_d = p_r2._pair_distances_for_q(q_test, view=p_r2._full_view, pair_indices=sub_idx)
        assert np.allclose(sub_d, full_d[sub_idx], atol=1e-6)


def test_native_cpp_accelerator_matches_python_reference_exactly(tmp_path: Path):
    """C++ libfollow_collision_native must load and match Python certification on safe, boundary & envelope cases."""
    urdf = tmp_path / 'two_sphere_native.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    assert pusher.native_accelerated, 'libfollow_collision_native.so should be active in ROS build'

    guard = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020)
    vlims = {'j1': 2.0, 'j2': 2.0}

    # 1) Compare linear segment (with axis corners), certified profile pair, and RT envelope (safe + colliding)
    for cand_j1 in (0.05, -0.025, -0.036):
        pa = {'j1': 0.0, 'j2': 0.0}
        pb = {'j1': cand_j1, 'j2': 0.02}
        pusher._use_native = True
        d_lin_cpp = pusher.min_linear_segment_distance(pa, pb, check_axis_corners=True, threshold_m=0.020)
        lb_prof_cpp, ms_prof_cpp = pusher._min_profile_distance_certified_pair(
            pa, {'j1': 0.3, 'j2': 0.0}, pb, vlims, threshold_m=0.020, jerk_smoothing_s=0.05,
        )
        lb_env_cpp = guard._verify_rt_envelope_certified(
            0.12, pa, {'j1': 0.2, 'j2': 0.0}, {'j1': min(0.0, cand_j1), 'j2': 0.0},
            {'j1': max(0.0, cand_j1), 'j2': 0.02}, pa, pb, vlims, 0.020, True,
            view=pusher._full_view, required_rt_joints=frozenset({'j1'}),
            target_order={'j1': -1 if cand_j1 < 0 else 1, 'j2': 1}, jerk_smoothing_s=0.05,
        )

        pusher._use_native = False
        d_lin_py = pusher.min_linear_segment_distance(pa, pb, check_axis_corners=True, threshold_m=0.020)
        lb_prof_py, ms_prof_py = pusher._min_profile_distance_certified_pair(
            pa, {'j1': 0.3, 'j2': 0.0}, pb, vlims, threshold_m=0.020, jerk_smoothing_s=0.05,
        )
        lb_env_py = guard._verify_rt_envelope_certified(
            0.12, pa, {'j1': 0.2, 'j2': 0.0}, {'j1': min(0.0, cand_j1), 'j2': 0.0},
            {'j1': max(0.0, cand_j1), 'j2': 0.02}, pa, pb, vlims, 0.020, True,
            view=pusher._full_view, required_rt_joints=frozenset({'j1'}),
            target_order={'j1': -1 if cand_j1 < 0 else 1, 'j2': 1}, jerk_smoothing_s=0.05,
        )
        pusher._use_native = True

        assert (d_lin_cpp >= 0.020) == (d_lin_py >= 0.020)
        assert d_lin_cpp == pytest.approx(d_lin_py, abs=1e-5)
        assert (lb_prof_cpp >= 0.020) == (lb_prof_py >= 0.020)
        assert lb_prof_cpp == pytest.approx(lb_prof_py, abs=1e-5)
        assert ms_prof_cpp == pytest.approx(ms_prof_py, abs=1e-5)
        assert (lb_env_cpp >= 0.020) == (lb_env_py >= 0.020)
        assert lb_env_cpp == pytest.approx(lb_env_py, abs=1e-5)


def test_codex_review_soundness_and_defensive_regressions(tmp_path: Path):
    """Regression suite locking every P0/P1/P2 counterexample from strict C++/safety review."""
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import JointState

    urdf = tmp_path / 'two_sphere_codex.urdf'
    urdf.write_text(TWO_SPHERE_URDF, encoding='utf-8')
    pusher = SelfCollisionPusher(urdf, urdf)
    assert pusher.native_accelerated
    guard = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020)

    # 1) P0: Overspeed |v0| > vmax must fail closed (-inf) in both C++ & Python (original & shifted cases).
    for start_j1, tgt_j1 in ((0.02, -0.021), (0.08, 0.039)):
        for use_native in (True, False):
            pusher._use_native = use_native
            lb_os, _ = pusher._min_profile_distance_certified_pair(
                {'j1': start_j1, 'j2': 0.0},
                {'j1': -0.09, 'j2': 0.0},
                {'j1': tgt_j1, 'j2': 0.0},
                {'j1': 0.05, 'j2': 0.05},
                threshold_m=0.020,
                jerk_smoothing_s=0.05,
            )
            assert math.isinf(lb_os) and lb_os < 0.0, (
                f'use_native={use_native} start={start_j1} failed to reject overspeed: lb={lb_os}'
            )
            guard.reset()
            with pytest.raises(ValueError, match='自碰撞'):
                guard.guard(
                    {'j1': tgt_j1, 'j2': 0.0},
                    ['j1'],
                    {'j1': (-0.5, 0.5), 'j2': (-0.5, 0.5)},
                    measured_pose={'j1': start_j1, 'j2': 0.0},
                    measured_vel={'j1': -0.09, 'j2': 0.0},
                    velocity_limits={'j1': 0.05, 'j2': 0.05},
                    now_s=1.0,
                )
    pusher._use_native = True

    # 2) P0: Measured pose/velocity drift must NOT be bypassed when RT command_state is stationary.
    limits = {'j1': (-0.5, 0.5), 'j2': (-0.5, 0.5)}
    vlims = {'j1': 0.5, 'j2': 0.5}
    cs = {
        'position': {'j1': -0.01, 'j2': 0.0},
        'velocity': {'j1': 0.0, 'j2': 0.0},
        'stamp_s': 10.0,
        'target_stamp_ns': 1,
        'synced': True,
        'applied_target': {'j1': -0.01, 'j2': 0.0},
        'unconfirmed_targets': [],
        'jerk_smoothing_s': 0.05,
    }
    guard.reset()
    with pytest.raises(ValueError, match='自碰撞'):
        guard.guard(
            {'j1': 0.0, 'j2': 0.0},
            ['j1'],
            limits,
            measured_pose={'j1': -0.023, 'j2': 0.0},
            measured_vel={'j1': -0.14, 'j2': 0.0},
            velocity_limits=vlims,
            now_s=10.005,
            controller_state=cs,
        )

    # 3) P1: Passing only start_vel_hi (without start_pose_hi) must enable 2-corner envelope in C++.
    pusher._use_native = True
    lb_vhi_cpp, _ = pusher._min_profile_distance_certified_pair(
        {'j1': 0.0, 'j2': 0.0}, {'j1': 0.0, 'j2': 0.0}, {'j1': 0.0, 'j2': 0.0},
        {'j1': 1.0, 'j2': 1.0}, threshold_m=0.020,
        start_vel_hi={'j1': -0.7, 'j2': 0.0},
    )
    pusher._use_native = False
    lb_vhi_py, _ = pusher._min_profile_distance_certified_pair(
        {'j1': 0.0, 'j2': 0.0}, {'j1': 0.0, 'j2': 0.0}, {'j1': 0.0, 'j2': 0.0},
        {'j1': 1.0, 'j2': 1.0}, threshold_m=0.020,
        start_vel_hi={'j1': -0.7, 'j2': 0.0},
    )
    pusher._use_native = True
    assert lb_vhi_cpp < 0.0 and lb_vhi_py < 0.0
    assert lb_vhi_cpp == pytest.approx(lb_vhi_py, abs=1e-5)

    # 4) P1: Short, negative, or NaN extra_margin_pairs must raise ValueError (never OOB or +inf).
    for bad_margin in (np.array([], dtype=np.float64), np.array([math.nan]), np.array([-0.01])):
        for use_native in (True, False):
            pusher._use_native = use_native
            with pytest.raises(ValueError, match='余量'):
                pusher._min_profile_distance_certified_pair(
                    {'j1': -0.06, 'j2': 0.0}, None, {'j1': -0.06, 'j2': 0.0},
                    {'j1': 1.0, 'j2': 1.0}, threshold_m=0.020,
                    extra_margin_pairs=bad_margin,
                )
    pusher._use_native = True

    # 5) P2: Zero-duration smoothing remainder on statically pruned subset matches Python exactly.
    pusher_sub = SelfCollisionPusher(urdf, urdf, active_joints=['j1'])
    if pusher_sub.active_pair_count > 0:
        p_zero = {'j1': 0.0, 'j2': 0.0}
        pusher_sub._use_native = True
        lb_z_cpp, ms_z_cpp = pusher_sub._min_profile_distance_certified_pair(
            p_zero, None, p_zero, {'j1': 2.0, 'j2': 2.0}, threshold_m=0.020, jerk_smoothing_s=0.05,
        )
        pusher_sub._use_native = False
        lb_z_py, ms_z_py = pusher_sub._min_profile_distance_certified_pair(
            p_zero, None, p_zero, {'j1': 2.0, 'j2': 2.0}, threshold_m=0.020, jerk_smoothing_s=0.05,
        )
        pusher_sub._use_native = True
        assert lb_z_cpp == pytest.approx(lb_z_py, abs=1e-9)
        assert ms_z_cpp == pytest.approx(ms_z_py, abs=1e-9)

    # 6) P0: WorkbenchModel.joint_target binds RT max_age_ns into output.header.frame_id.
    drv = tmp_path / 'two_sphere_codex_drv.yaml'
    drv.write_text(
        'motor_hardware:\n'
        '  motors:\n'
        '    m1: {id: 1, joint: j1, command: {kp: 20, kd: 1}}\n'
        '    m2: {id: 2, joint: j2, command: {kp: 20, kd: 1}}\n',
        encoding='utf-8',
    )
    wm = WorkbenchModel(str(drv), str(urdf))
    wm.collision_pusher = pusher
    wm.follow_collision_guard = FollowCollisionGuard(pusher)
    now_ns = 10_000_000_000
    fb = JointState(name=['j1', 'j2'], position=[0.05, 0.0], velocity=[0.0, 0.0], effort=[0.0, 0.0])
    fb.header.stamp = Time(sec=10, nanosec=0)
    meas = wm.feedback(fb, now_ns)
    tgt_msg = JointState(name=['j1'], position=[0.06])
    tgt_msg.header.stamp = Time(sec=10, nanosec=0)
    out = wm.joint_target(
        tgt_msg, meas, now_ns, commanded={'j1'}, reset_guard=False, dry_run=False,
        controller_state={
            'position': {'j1': 0.05, 'j2': 0.0},
            'velocity': {'j1': 0.0, 'j2': 0.0},
            'stamp_s': 9.995,
            'target_stamp_ns': 0,
            'synced': False,
            'applied_target': {'j1': 0.05, 'j2': 0.0},
            'unconfirmed_targets': [{'j1': 0.05, 'j2': 0.0}],
            'jerk_smoothing_s': 0.05,
        },
    )
    assert out.header.frame_id == 'max_age_ns:80000000'

    # 7) P0 (re-review): Dropped 80ms RT target B + stale feedback (>150ms) must NOT erase executing target A.
    for use_native in (True, False):
        pusher._use_native = use_native
        g_drop = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020, max_call_delta_rad=1.0)
        lim_d = {'j1': (-0.2, 0.2), 'j2': (-0.2, 0.2)}
        vlim_d = {'j1': 0.5, 'j2': 0.5}
        p_init = {'j1': 0.0, 'j2': 0.14}
        t_a = {'j1': -0.12, 'j2': 0.14}
        t_b = {'j1': 0.0, 'j2': 0.14}
        t_c = {'j1': -0.02, 'j2': 0.0}
        out_a, mod_a, held_a = g_drop.guard(
            t_a, ['j1', 'j2'], lim_d, measured_pose=p_init, velocity_limits=vlim_d, now_s=1.000,
        )
        assert not mod_a and not held_a and out_a['j1'] == pytest.approx(-0.12)
        cs_a_fresh = {
            'position': dict(p_init),
            'velocity': {'j1': 0.0, 'j2': 0.0},
            'stamp_s': 1.000,
            'target_stamp_ns': 1_000_000_000,
            'synced': True,
            'applied_target': dict(t_a),
            'unconfirmed_targets': [],
            'jerk_smoothing_s': 0.05,
        }
        out_b, mod_b, held_b = g_drop.guard(
            t_b, ['j1', 'j2'], lim_d, measured_pose=p_init, velocity_limits=vlim_d,
            now_s=1.005, controller_state=cs_a_fresh,
        )
        assert not mod_b and not held_b and g_drop.last_rt_max_age_ns == 80_000_000
        # Suppose B expired (>80ms) and was dropped by RT while feedback went stale (>150ms):
        # At t=1.160s without fresh anchor, C=(-0.02, 0.0) MUST NOT pass unmodified!
        try:
            out_c, mod_c, held_c = g_drop.guard(
                t_c, ['j1', 'j2'], lim_d, measured_pose=p_init, velocity_limits=vlim_d,
                now_s=1.160, controller_state=cs_a_fresh,
            )
            assert mod_c or held_c or out_c['j2'] > 0.05, (
                f'use_native={use_native} passed unsafe C after dropped B: out_c={out_c}'
            )
        except ValueError:
            pass
    pusher._use_native = True

    # 8) P1 (re-review): Foreign empty view, tampered full_pair_ids, short active_joint_mask, NaN velocity, ABI check.
    import pinocchio as pin
    from motor_hardware_interface.self_collision_pusher import _CollisionView, _NATIVE_ABI_VERSION
    pusher2 = SelfCollisionPusher(urdf, urdf)
    empty_gm = pin.GeometryModel()
    empty_gd = pin.GeometryData(empty_gm)
    foreign_empty = _CollisionView(
        empty_gm, empty_gd, set(), {},
        full_pair_ids=np.empty(0, dtype=np.int32),
        active_joint_mask=np.zeros(pusher2.model.nq, dtype=np.uint8),
        owner=pusher2,
    )
    with pytest.raises(ValueError, match='归属'):
        pusher._min_profile_distance_certified_pair(
            {'j1': 0.0, 'j2': 0.0}, None, {'j1': 0.0, 'j2': 0.0}, view=foreign_empty,
        )
    with pytest.raises(ValueError, match='归属'):
        pusher.min_distance({'j1': 0.0, 'j2': 0.0}, view=foreign_empty)

    short_mask_view = _CollisionView(
        pusher._full_view.geom_model, pusher._full_view.geom_data,
        pusher._full_view.active_pair_joints, pusher._full_view.joint_lever_radius,
        full_pair_ids=pusher._full_view.full_pair_ids.copy(),
        active_joint_mask=np.ones(1, dtype=np.uint8),  # shorter than nq=2
        owner=pusher,
    )
    with pytest.raises(ValueError, match='掩码'):
        pusher._min_profile_distance_certified_pair(
            {'j1': 0.0, 'j2': 0.0}, None, {'j1': 0.0, 'j2': 0.0}, view=short_mask_view,
        )

    # Explicit NaN velocity must raise ValueError in both C++ and Python (never treated as 0.0).
    for use_native in (True, False):
        pusher._use_native = use_native
        with pytest.raises(ValueError, match='非有限'):
            pusher._min_profile_distance_certified_pair(
                {'j1': -0.023, 'j2': 0.0}, {'j1': float('nan'), 'j2': 0.0},
                {'j1': 0.0, 'j2': 0.0}, {'j1': 0.5, 'j2': 0.5},
            )
        guard.reset()
        with pytest.raises(ValueError, match='非有限'):
            guard.guard(
                {'j1': 0.0, 'j2': 0.0}, ['j1'], limits,
                measured_pose={'j1': -0.023, 'j2': 0.0},
                measured_vel={'j1': float('nan'), 'j2': 0.0},
                velocity_limits=vlims, now_s=10.005, controller_state=cs,
            )
    pusher._use_native = True

    # Native ABI version symbol must match Python expectation.
    assert pusher._native_lib is not None
    assert int(pusher._native_lib.fc_abi_version()) == _NATIVE_ABI_VERSION

    # Tampered full_pair_ids mapping on multi-pair robot2 must raise ValueError.
    _, r2_urdf, r2_srdf = _robot2_paths()
    if r2_urdf.is_file() and r2_srdf.is_file():
        r2_col, r2_srdf_res = resolve_collision_assets(r2_urdf)
        r2_pusher = SelfCollisionPusher(r2_urdf, r2_col, r2_srdf_res, neutral_assert_margin_m=0.0)
        bad_pids_view = _CollisionView(
            r2_pusher._full_view.geom_model, r2_pusher._full_view.geom_data,
            r2_pusher._full_view.active_pair_joints, r2_pusher._full_view.joint_lever_radius,
            full_pair_ids=np.full(len(r2_pusher._full_view.geom_model.collisionPairs), 0, dtype=np.int32),
            active_joint_mask=r2_pusher._full_view.active_joint_mask.copy(),
            owner=r2_pusher,
        )
        with pytest.raises(ValueError, match='映射'):
            r2_pusher._min_profile_distance_certified_pair({}, None, {}, view=bad_pids_view)

    # 9) P0 (round-2 re-review): Low-vmax overspeed axis (|v| <= 0.05 but |v| > vmax) must NOT be
    #    filtered out by _view_and_moving when another axis moves.
    for use_native in (True, False):
        pusher._use_native = use_native
        g_low = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020)
        cs_low = {
            'position': {'j1': -0.023, 'j2': 0.0},
            'velocity': {'j1': 0.0, 'j2': 0.0},
            'stamp_s': 10.0,
            'target_stamp_ns': 1,
            'synced': True,
            'applied_target': {'j1': -0.023, 'j2': 0.0},
            'unconfirmed_targets': [],
            'jerk_smoothing_s': 0.05,
        }
        with pytest.raises(ValueError, match='自碰撞'):
            g_low.guard(
                {'j1': -0.023, 'j2': 0.001},
                ['j1', 'j2'],
                {'j1': (-0.5, 0.5), 'j2': (-0.5, 0.5)},
                measured_pose={'j1': -0.023, 'j2': 0.0},
                measured_vel={'j1': -0.049, 'j2': 0.0},
                velocity_limits={'j1': 0.01, 'j2': 0.5},
                now_s=10.005,
                controller_state=cs_low,
            )
    pusher._use_native = True

    # 10) P0 (round-2 re-review): Stale controller_state (synced=True, age > 150ms) in Case B must NOT
    #     overwrite the existing reachable box from A=(-.12, .14) when committing B=(0, .145).
    for use_native in (True, False):
        pusher._use_native = use_native
        g_stale = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020, max_call_delta_rad=1.0)
        lim_s = {'j1': (-0.2, 0.2), 'j2': (-0.2, 0.2)}
        vlim_s = {'j1': 0.5, 'j2': 0.5}
        p_init = {'j1': 0.0, 'j2': 0.14}
        t_a = {'j1': -0.12, 'j2': 0.14}
        t_b = {'j1': 0.0, 'j2': 0.145}
        t_c = {'j1': -0.02, 'j2': 0.0}
        out_a, mod_a, held_a = g_stale.guard(
            t_a, ['j1', 'j2'], lim_s, measured_pose=p_init, velocity_limits=vlim_s, now_s=1.000,
        )
        assert not mod_a and not held_a
        stale_cs = {
            'position': dict(p_init),
            'velocity': {'j1': 0.0, 'j2': 0.0},
            'stamp_s': 1.000,
            'target_stamp_ns': 1_000_000_000,
            'synced': True,
            'applied_target': dict(t_a),
            'unconfirmed_targets': [],
            'jerk_smoothing_s': 0.05,
        }
        g_stale.guard(
            t_b, ['j1', 'j2'], lim_s, measured_pose=p_init, velocity_limits=vlim_s,
            now_s=1.160, controller_state=stale_cs,
        )
        try:
            out_c, mod_c, held_c = g_stale.guard(
                t_c, ['j1', 'j2'], lim_s, measured_pose=p_init, velocity_limits=vlim_s,
                now_s=1.185, controller_state=None,
            )
            assert mod_c or held_c or out_c['j2'] > 0.05, (
                f'use_native={use_native} passed unsafe C after stale synced snapshot: out_c={out_c}'
            )
        except ValueError:
            pass
    pusher._use_native = True

    # 11) P1 (round-3 re-review): Missing or NaN stamp_s in controller_state must NOT be trusted to
    #     prune in-flight joints or bypass reachable-box protection.
    for bad_stamp_mode in ('missing', 'nan'):
        for use_native in (True, False):
            pusher._use_native = use_native
            g_nostamp = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020, max_call_delta_rad=1.0)
            lim_ns = {'j1': (-0.2, 0.2), 'j2': (-0.2, 0.2)}
            vlim_ns = {'j1': 0.5, 'j2': 0.5}
            p_init = {'j1': 0.0, 'j2': 0.14}
            t_a = {'j1': -0.12, 'j2': 0.14}
            t_b = {'j1': 0.0, 'j2': 0.145}
            t_c = {'j1': -0.02, 'j2': 0.0}
            out_a, mod_a, held_a = g_nostamp.guard(
                t_a, ['j1', 'j2'], lim_ns, measured_pose=p_init, velocity_limits=vlim_ns, now_s=0.975,
            )
            assert not mod_a and not held_a
            bad_cs = {
                'position': dict(p_init),
                'velocity': {'j1': 0.0, 'j2': 0.0},
                'target_stamp_ns': 1,
                'synced': True,
                'applied_target': dict(p_init),
                'unconfirmed_targets': [],
                'jerk_smoothing_s': 0.05,
            }
            if bad_stamp_mode == 'nan':
                bad_cs['stamp_s'] = float('nan')
            g_nostamp.guard(
                t_b, ['j1', 'j2'], lim_ns, measured_pose=p_init, velocity_limits=vlim_ns,
                now_s=1.160, controller_state=bad_cs,
            )
            assert 'j1' in g_nostamp._reachable_box, f'{bad_stamp_mode}/{use_native} wrongly pruned j1'
            try:
                out_c, mod_c, held_c = g_nostamp.guard(
                    t_c, ['j1', 'j2'], lim_ns, measured_pose=p_init, velocity_limits=vlim_ns,
                    now_s=1.185, controller_state=None,
                )
                assert mod_c or held_c or out_c['j2'] > 0.05, (
                    f'{bad_stamp_mode}/{use_native} passed unsafe C after unstamped snapshot: {out_c}'
                )
            except ValueError:
                pass
    pusher._use_native = True

    # 12) P1 (round-4 re-review): Non-finite, bool, or non-numeric now_s must be rejected at guard()
    #     entry before any state mutation / pruning (never prune reachable_box with now_s=inf).
    for bad_now in (float('inf'), float('-inf'), float('nan'), True, 'bad'):
        for use_native in (True, False):
            pusher._use_native = use_native
            g_bn = FollowCollisionGuard(pusher, l2_margin_m=0.025, l1_margin_m=0.020, max_call_delta_rad=1.0)
            lim_bn = {'j1': (-0.2, 0.2), 'j2': (-0.2, 0.2)}
            vlim_bn = {'j1': 0.5, 'j2': 0.5}
            p_init = {'j1': 0.0, 'j2': 0.14}
            g_bn.guard({'j1': -0.12, 'j2': 0.14}, ['j1', 'j2'], lim_bn, measured_pose=p_init, velocity_limits=vlim_bn, now_s=0.975)
            assert 'j1' in g_bn._reachable_box
            with pytest.raises(ValueError, match='now_s'):
                g_bn.guard(
                    {'j1': -0.02, 'j2': 0.0}, ['j1', 'j2'], lim_bn,
                    measured_pose=p_init, velocity_limits=vlim_bn, now_s=bad_now, controller_state=None,  # type: ignore[arg-type]
                )
            assert 'j1' in g_bn._reachable_box, 'invalid now_s mutated reachable_box before raising'
    pusher._use_native = True










