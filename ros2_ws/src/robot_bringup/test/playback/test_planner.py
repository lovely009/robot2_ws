"""Planner golden-vector & safety readiness tests for action_player."""
from __future__ import annotations

import math
import pytest

from action_player.planner import (
    ALIGN_MS,
    PlannerError,
    build_bvh_plan,
    build_json_joint_plan,
    build_return_zero_plan,
    classify_joint_region,
    compute_return_zero_duration_ms,
    load_json_series,
    raw_coupling_error,
)
from action_player.readiness import check_control_session, check_motors_ready, check_neck_ready


def test_classify_joint_region_matches_frontend():
    assert classify_joint_region('left_shoulder_pitch') == 'left_arm'
    assert classify_joint_region('right_elbow_pitch') == 'right_arm'
    assert classify_joint_region('waist_yaw') == 'waist_hips'
    assert classify_joint_region('left_knee_pitch') == 'left_leg'
    assert classify_joint_region('right_ankle_roll') == 'right_leg'
    assert classify_joint_region('neck_yaw') == 'neck'
    assert classify_joint_region('neck_pitch') == 'neck'
    assert classify_joint_region('custom_joint') == 'other'


def test_return_zero_duration_golden():
    assert compute_return_zero_duration_ms([0.001, -0.004]) == 1000
    assert compute_return_zero_duration_ms([0.5]) == 2000  # 0.5/0.4=1250 -> clamped to 2000
    assert compute_return_zero_duration_ms([1.2]) == 3000  # 1.2/0.4=3000
    assert compute_return_zero_duration_ms([10.0]) == 10000  # clamped to 10000


def test_json_monotone_and_linear_plan_golden():
    doc = {
        'target_ids': [1, 2],
        'interpolation': 'monotone',
        'points': [
            {'time_from_start_ms': 100, 'motor_id': 1, 'position': 0.1, 'velocity': 0.5, 'effort': 0.0},
            {'time_from_start_ms': 100, 'motor_id': 2, 'position': -0.2, 'velocity': -0.3, 'effort': 0.0},
            {'time_from_start_ms': 600, 'motor_id': 1, 'position': 0.4, 'velocity': 0.2, 'effort': 0.0},
            {'time_from_start_ms': 600, 'motor_id': 2, 'position': 0.1, 'velocity': 0.4, 'effort': 0.0},
        ],
    }
    groups = [
        {'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']},
        {'name': 'g2', 'motors': [{'id': 2}], 'joints': ['right_shoulder_pitch']},
    ]
    series = load_json_series(doc)
    plan = build_json_joint_plan(series, groups, align_ms=ALIGN_MS, speed=2.0)
    assert plan.names == ['left_shoulder_pitch', 'right_shoulder_pitch']
    assert plan.ids == [1, 2]
    assert plan.time_scale == pytest.approx(0.5)
    assert plan.points[0].time_from_start_ns == 2_500_000_000
    assert plan.points[0].velocities == [0.0, 0.0]  # index 0 velocities zeroed
    assert plan.points[1].time_from_start_ns == 2_750_000_000
    assert plan.points[1].velocities == pytest.approx([0.4, 0.8])
    assert plan.duration_ms == 2750

    # Region filter
    left_only = build_json_joint_plan(series, groups, align_ms=ALIGN_MS, speed=1.0, regions={'left_arm'})
    assert left_only.names == ['left_shoulder_pitch']
    assert left_only.ids == [1]

    # Linear mode omits velocities
    doc_lin = {**doc, 'interpolation': 'linear'}
    plan_lin = build_json_joint_plan(load_json_series(doc_lin), groups, align_ms=ALIGN_MS, speed=1.0)
    assert plan_lin.raw_linear is True
    assert all(p.velocities == [] for p in plan_lin.points)


def test_bvh_monotone_tangents_and_velocity_clamping_golden():
    motion = {
        'joint_names': ['left_shoulder_pitch', 'right_shoulder_pitch'],
        'frame_time': 0.1,
        'positions': [
            [0.0, 0.0],
            [0.3, 0.1],
            [0.8, 0.25],
            [1.0, 0.3],
        ],
    }
    groups = [
        {'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']},
        {'name': 'g2', 'motors': [{'id': 2}], 'joints': ['right_shoulder_pitch']},
    ]
    # Tight velocity limit on left_shoulder_pitch forces slowdown (limit_clamped=True)
    plan = build_bvh_plan(
        motion,
        ['left_shoulder_pitch', 'right_shoulder_pitch'],
        groups,
        {'left_shoulder_pitch': 1.0, 'right_shoulder_pitch': 5.0},
        align_ms=ALIGN_MS,
        speed=1.0,
    )
    assert plan.limit_clamped is True
    assert plan.time_scale > 1.0
    assert plan.points[0].velocities == [0.0, 0.0]
    assert plan.points[-1].velocities == [0.0, 0.0]
    # Interior tangents are positive (monotone increasing) and scaled by time_scale
    assert 0.0 < plan.points[1].velocities[0] <= 1.0 + 1e-6
    assert 0.0 < plan.points[2].velocities[0] <= 1.0 + 1e-6
    assert plan.duration_ms > ALIGN_MS + 300


def test_raw_coupling_error_blocks_coupled_groups():
    meta = {
        'model': 'robot2',
        'hardware_ready': True,
        'groups': [
            {'name': 'wrist', 'motors': [{'id': 5}, {'id': 6}], 'joints': ['left_wrist_pitch', 'left_wrist_roll']},
            {'name': 'elbow', 'motors': [{'id': 4}], 'joints': ['left_elbow_pitch']},
        ],
    }
    assert raw_coupling_error(meta, None, 'robot2', [4]) == ''
    assert '必须使用关节目标' in raw_coupling_error(meta, None, 'robot2', [5])
    assert '不属于' in raw_coupling_error(meta, None, 'robot2', [99])


def test_readiness_gates_explicit_enable_and_unprotected():
    meta = {'model': 'robot2', 'hardware_ready': True, 'groups': [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']}]}
    tx = {'model': 'robot2', 'trajectory_enabled': True, 'joint_names': ['left_shoulder_pitch']}
    ctrl = {
        'model': 'robot2',
        'output_topic': '/motor/command',
        'trajectory_output_topic': '/host_control/trajectory_controller/follow_joint_trajectory',
        'feedback_fresh': True,
        'controllers_ready': True,
        'joint_trajectory_ids': True,
    }
    assert check_control_session(
        model='robot2', model_meta=meta, tx_data=tx, tx_age_ms=50.0, ctrl_data=ctrl, ctrl_age_ms=50.0,
    ).ok

    # Disabled motor must fail with not_enabled (never auto-enable)
    ms_disabled = {
        'motors': [{
            'motor_id': 1, 'online': True, 'control_lifecycle': 2, 'policy_enabled': False,
            'unified_fault_code': 0, 'vendor_fault_code': 0, 'state_age_ms': 10,
            'device_protect_known': True, 'device_protect_enabled': True,
        }],
    }
    r1 = check_motors_ready(
        target_ids=[1],
        motor_state_data=ms_disabled, motor_state_age_ms=20.0,
        confirm_unprotected=False,
    )
    assert not r1.ok and r1.error_code == 'not_enabled'

    # Enabled but unprotected motor must fail with unprotected_motors + ids unless confirmed
    ms_unprot = {
        'motors': [{
            'motor_id': 1, 'online': True, 'control_lifecycle': 3, 'policy_enabled': True,
            'unified_fault_code': 0, 'vendor_fault_code': 0, 'state_age_ms': 10,
            'device_protect_known': True, 'device_protect_enabled': False,
        }],
    }
    r2 = check_motors_ready(
        target_ids=[1],
        motor_state_data=ms_unprot, motor_state_age_ms=20.0,
        confirm_unprotected=False,
    )
    assert not r2.ok and r2.error_code == 'unprotected_motors' and r2.unprotected_motor_ids == (1,)

    r3 = check_motors_ready(
        target_ids=[1],
        motor_state_data=ms_unprot, motor_state_age_ms=20.0,
        confirm_unprotected=True,
    )
    assert r3.ok

    # Empty target_ids MUST fail readiness (Codex #6)
    r_empty = check_motors_ready(
        target_ids=[],
        motor_state_data=ms_unprot, motor_state_age_ms=20.0,
        confirm_unprotected=True,
    )
    assert not r_empty.ok and r_empty.error_code == 'not_ready'

    # Independent neck readiness gate: strict fail with hint when status missing/not-ready/offline/disabled
    rn_no_status = check_neck_ready(
        neck_joints=['neck_yaw', 'neck_pitch', 'neck_roll'],
        neck_data={'startup_state': 1, 'fault_latched': False, 'online_mask': 0xFF, 'enabled_mask': 0xFF},
        neck_age_ms=20.0,
    )
    assert not rn_no_status.ok and rn_no_status.error_code == 'not_ready' and '取消勾选' in rn_no_status.error_message
    rn_not_ready = check_neck_ready(
        neck_joints=['neck_yaw', 'neck_pitch', 'neck_roll'],
        neck_data={'startup_state': 1, 'fault_latched': False, 'online_mask': 0xFF, 'enabled_mask': 0xFF},
        neck_age_ms=20.0,
        neck_status={'available': True, 'ready': False, 'reject': '急停锁存'},
        neck_status_age_ms=20.0,
    )
    assert not rn_not_ready.ok and rn_not_ready.error_code == 'not_ready'
    rn_off = check_neck_ready(
        neck_joints=['neck_yaw', 'neck_pitch', 'neck_roll'],
        neck_data={'startup_state': 1, 'fault_latched': False, 'online_mask': 0xFF, 'enabled_mask': 0x00},
        neck_age_ms=20.0,
        neck_status={'available': True, 'ready': True},
        neck_status_age_ms=20.0,
    )
    assert not rn_off.ok and rn_off.error_code == 'not_enabled' and '取消勾选' in rn_off.error_message
    rn_ok = check_neck_ready(
        neck_joints=['neck_yaw', 'neck_pitch', 'neck_roll'],
        neck_data={'startup_state': 1, 'fault_latched': False, 'online_mask': 0xFF, 'enabled_mask': 0xFF},
        neck_age_ms=20.0,
        neck_status={'available': True, 'ready': True},
        neck_status_age_ms=20.0,
    )
    assert rn_ok.ok


def test_bvh_zero_phase_smoothing_suppresses_jitter_and_uses_exact_ns():
    # 60 Hz BVH: smooth 1 Hz sine + 20 Hz high-frequency mocap jitter
    frame_time = 1.0 / 60.0
    n_pts = 90
    raw_clean = [0.6 * math.sin(2.0 * math.pi * 1.0 * i * frame_time) for i in range(n_pts)]
    raw_noisy = [
        raw_clean[i] + 0.03 * math.sin(2.0 * math.pi * 20.0 * i * frame_time)
        for i in range(n_pts)
    ]
    motion = {
        'joint_names': ['left_shoulder_pitch'],
        'frame_time': frame_time,
        'positions': [[v] for v in raw_noisy],
    }
    groups = [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']}]
    plan = build_bvh_plan(
        motion,
        ['left_shoulder_pitch'],
        groups,
        {'left_shoulder_pitch': 5.0},
        align_ms=ALIGN_MS,
        speed=1.0,
    )
    smoothed = [p.positions[0] for p in plan.points]
    # Clamped strictly within original raw joint excursion
    assert min(smoothed) >= min(raw_noisy) - 1e-12
    assert max(smoothed) <= max(raw_noisy) + 1e-12
    # High-frequency jitter RMS is dramatically reduced vs raw noisy signal
    raw_err = math.sqrt(sum((a - b) ** 2 for a, b in zip(raw_noisy[10:-10], raw_clean[10:-10])) / (n_pts - 20))
    smooth_err = math.sqrt(sum((a - b) ** 2 for a, b in zip(smoothed[10:-10], raw_clean[10:-10])) / (n_pts - 20))
    assert smooth_err < raw_err * 0.35

    # Exact nanosecond spacing (no 16/17ms sawtooth jitter)
    dts = [
        plan.points[i].time_from_start_ns - plan.points[i - 1].time_from_start_ns
        for i in range(1, len(plan.points))
    ]
    assert max(dts) - min(dts) <= 1000  # sub-microsecond uniformity


def test_bvh_c2_quintic_derivatives_and_accel_limit_scaling():
    frame_time = 1.0 / 30.0
    n_pts = 45
    # Fast 2 Hz wave with high peak acceleration (~95 rad/s^2) but moderate speed
    motion = {
        'joint_names': ['left_shoulder_pitch'],
        'frame_time': frame_time,
        'positions': [[0.6 * math.sin(2.0 * math.pi * 2.0 * i * frame_time)] for i in range(n_pts)],
    }
    groups = [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']}]
    # High velocity limit (20 rad/s) so only acceleration limit (factor=1.0 -> 20 rad/s^2) triggers slowdown
    plan = build_bvh_plan(
        motion,
        ['left_shoulder_pitch'],
        groups,
        {'left_shoulder_pitch': 20.0},
        align_ms=ALIGN_MS,
        speed=1.0,
        accel_limit_factor=1.0,
    )
    assert plan.limit_clamped is True
    assert plan.time_scale > 1.0
    assert all(len(p.accelerations) == 1 for p in plan.points)
    # Soft S-curve boundary conditions: zero velocity and zero acceleration at start and end
    assert plan.points[0].velocities == [0.0]
    assert plan.points[-1].velocities == [0.0]
    assert plan.points[0].accelerations == [0.0]
    assert plan.points[-1].accelerations == [0.0]


def test_bvh_seamless_loop_close_wrap_splices_with_continuous_velocity():
    from action_player.planner import LOOP_WRAP_MIN_MS, with_align_ms

    # Closed periodic sine wave (3 seconds @ 30 Hz, P[0] == P[-1] == 0.0, high enough limit to run at 1.0x)
    frame_time = 1.0 / 30.0
    n_pts = 91
    motion = {
        'joint_names': ['left_shoulder_pitch'],
        'frame_time': frame_time,
        'positions': [[0.5 * math.sin(2.0 * math.pi * i / (n_pts - 1))] for i in range(n_pts)],
    }
    groups = [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']}]
    plan = build_bvh_plan(
        motion,
        ['left_shoulder_pitch'],
        groups,
        {'left_shoulder_pitch': 40.0},
        align_ms=ALIGN_MS,
        speed=1.0,
        loop=True,
        max_chunk_s=15.0,
    )
    # 15s cap - 2.5s align = 12.5s -> 4 rounds of 3s fit in one chunk
    assert plan.rounds_per_chunk == 4
    assert len(plan.round_end_ms) == 4
    assert plan.round_end_ms[-1] == plan.duration_ms
    assert plan.duration_ms <= 15_500
    assert plan.chunk_wrap_ms == LOOP_WRAP_MIN_MS
    # Chunk boundaries are zero-vel/zero-acc, while internal round seam (index 90) carries non-zero velocity!
    assert plan.points[0].velocities == [0.0]
    assert plan.points[-1].velocities == [0.0]
    seam_vel = abs(plan.points[n_pts - 1].velocities[0])
    assert seam_vel > 0.5, f'expected continuous non-zero velocity across loop seam, got {seam_vel}'

    # When tight limits slow down the clip (~3x), rounds_per_chunk shrinks to respect max_chunk_s!
    slow_plan = build_bvh_plan(
        motion,
        ['left_shoulder_pitch'],
        groups,
        {'left_shoulder_pitch': 0.35},
        align_ms=ALIGN_MS,
        speed=1.0,
        loop=True,
        max_chunk_s=15.0,
    )
    assert slow_plan.limit_clamped is True
    assert slow_plan.rounds_per_chunk == 1
    assert slow_plan.duration_ms <= 15_000

    # Continuation chunk shifts align_ms from 2500 ms -> 400 ms while preserving interior dts
    cont = with_align_ms(plan, plan.chunk_wrap_ms)
    assert cont.align_ms == LOOP_WRAP_MIN_MS
    assert cont.points[0].time_from_start_ns == LOOP_WRAP_MIN_MS * 1_000_000
    assert cont.duration_ms == plan.duration_ms - (ALIGN_MS - LOOP_WRAP_MIN_MS)
    assert cont.round_end_ms[-1] == cont.duration_ms
    orig_dts = [plan.points[i].time_from_start_ns - plan.points[i - 1].time_from_start_ns for i in range(1, len(plan.points))]
    cont_dts = [cont.points[i].time_from_start_ns - cont.points[i - 1].time_from_start_ns for i in range(1, len(cont.points))]
    assert orig_dts == cont_dts


def test_bvh_loop_large_wrap_inserts_limit_safe_seam_without_slowing_clip():
    from action_player.planner import compute_min_jerk_transition_ms

    # Slow 2-second monotonic move from 0.0 -> 1.0 rad (clip peak vel ~0.75 rad/s < 2.0 rad/s limit)
    frame_time = 1.0 / 30.0
    n_pts = 61
    pos = []
    for i in range(n_pts):
        u = i / (n_pts - 1)
        s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
        pos.append([1.0 * s])
    motion = {'joint_names': ['left_shoulder_pitch'], 'frame_time': frame_time, 'positions': pos}
    groups = [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']}]
    v_lim = 2.0

    plan = build_bvh_plan(
        motion,
        ['left_shoulder_pitch'],
        groups,
        {'left_shoulder_pitch': v_lim},
        align_ms=ALIGN_MS,
        speed=1.0,
        loop=True,
        max_chunk_s=12.0,
    )
    assert plan.rounds_per_chunk >= 2
    # Seam frames must satisfy velocity/accel limits WITHOUT forcing global slowdown of the clip
    assert plan.limit_clamped is False
    assert plan.time_scale == pytest.approx(1.0)
    assert all(abs(p.velocities[0]) <= v_lim + 1e-6 for p in plan.points)
    # Chunk wrap duration obeys exact min-jerk bound: 1.875 * 1.0 / (0.7 * 2.0) ~= 1.34s
    expected_wrap = compute_min_jerk_transition_ms([1.0], [v_lim])
    assert expected_wrap >= 1339
    assert plan.chunk_wrap_ms >= expected_wrap - 25


def test_bvh_non_loop_unchanged_defaults():
    motion = {
        'joint_names': ['left_shoulder_pitch'],
        'frame_time': 0.1,
        'positions': [[0.0], [0.2], [0.4], [0.5]],
    }
    groups = [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']}]
    plan = build_bvh_plan(
        motion, ['left_shoulder_pitch'], groups, {'left_shoulder_pitch': 4.0},
        align_ms=ALIGN_MS, speed=1.0, loop=False,
    )
    assert plan.rounds_per_chunk == 1
    assert plan.round_end_ms == [plan.duration_ms]
    assert plan.align_ms == ALIGN_MS
    assert plan.chunk_wrap_ms == ALIGN_MS


def test_bvh_loop_extreme_speed_and_chunk_caps_stay_strictly_bounded():
    from action_player.planner import with_align_ms

    # Codex P1 #2 repro: 1 rad jump at 30 Hz, v_lim = 2.0 rad/s, extreme speed = 1e6
    frame_time = 1.0 / 30.0
    n_pts = 61
    pos = [[1.0 * (i / (n_pts - 1))] for i in range(n_pts)]
    motion = {'joint_names': ['left_shoulder_pitch'], 'frame_time': frame_time, 'positions': pos}
    groups = [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']}]

    plan = build_bvh_plan(
        motion,
        ['left_shoulder_pitch'],
        groups,
        {'left_shoulder_pitch': 2.0},
        align_ms=ALIGN_MS,
        speed=1e6,
        loop=True,
        max_chunk_s=18.0,
        max_chunk_points=4000,
    )
    assert len(plan.points) <= 4000
    assert plan.duration_ms <= 18_000
    cont = with_align_ms(plan, plan.chunk_wrap_ms)
    assert cont.duration_ms <= 18_000
    assert all(abs(p.velocities[0]) <= 2.0 + 1e-6 for p in plan.points)


    # All scaled waypoint accelerations respect the acceleration limit
    assert max(abs(p.accelerations[0]) for p in plan.points) <= 20.0 + 1e-4
    # Interior points have smooth non-zero accelerations
    assert any(abs(p.accelerations[0]) > 0.1 for p in plan.points[1:-1])


def test_bvh_boundary_easing_avoids_tpose_start_and_cutoff_end_slowdown():
    # 60 Hz linear ramp starting/ending mid-motion at 2.5 rad/s (mimics T-pose jump & trimmed ending)
    frame_time = 1.0 / 60.0
    n_pts = 300
    pos = [[2.5 * i * frame_time] for i in range(n_pts)]
    motion = {'joint_names': ['left_shoulder_pitch'], 'frame_time': frame_time, 'positions': pos}
    groups = [{'name': 'g1', 'motors': [{'id': 1}], 'joints': ['left_shoulder_pitch']}]
    plan = build_bvh_plan(
        motion,
        ['left_shoulder_pitch'],
        groups,
        {'left_shoulder_pitch': 3.14},
        align_ms=ALIGN_MS,
        speed=1.0,
    )
    # Without boundary easing, forcing v=0,a=0 in 16.7ms blew time_scale up to ~6.5x!
    assert plan.time_scale <= 1.25
    assert plan.points[0].velocities == [0.0]
    assert plan.points[-1].velocities == [0.0]
    assert plan.points[0].accelerations == [0.0]
    assert plan.points[-1].accelerations == [0.0]
    dts = [
        plan.points[i].time_from_start_ns - plan.points[i - 1].time_from_start_ns
        for i in range(1, len(plan.points))
    ]
    assert max(dts) - min(dts) <= 1000


def test_bvh_high_rate_240hz_clamped_ramp_avoids_clip_kink_and_resamples_to_60hz():
    # Mimics real 240Hz BVH hitting a hard joint limit at 3.14 rad/s then sitting flat on the stop:
    # Old Butterworth + np.clip clipped Gibbs undershoot flat, causing ~180 rad/s^2 spike & ~7x slowdown.
    frame_time = 1.0 / 240.0
    n_pts = 961  # 4.0 s @ 240 Hz
    pos = []
    for i in range(n_pts):
        t = i * frame_time
        if t < 0.5:
            val = 0.0
        elif t < 0.7:
            val = -0.3665 * ((t - 0.5) / 0.2)
        elif t < 2.5:
            val = -0.3665  # hard limit stop
        elif t < 2.7:
            val = -0.3665 * (1.0 - (t - 2.5) / 0.2)
        else:
            val = 0.0
        pos.append([val])
    motion = {'joint_names': ['right_wrist_pitch'], 'frame_time': frame_time, 'positions': pos}
    groups = [{'name': 'w', 'motors': [{'id': 1}], 'joints': ['right_wrist_pitch']}]
    plan = build_bvh_plan(
        motion,
        ['right_wrist_pitch'],
        groups,
        {'right_wrist_pitch': 2.07},
        align_ms=ALIGN_MS,
        speed=1.0,
    )
    # Resampled uniformly from 961 (240Hz) -> ~241 (60Hz) waypoints
    assert 235 <= len(plan.points) <= 245
    assert plan.points[0].positions[0] == pytest.approx(0.0, abs=1e-6)
    assert plan.points[-1].positions[0] == pytest.approx(0.0, abs=1e-6)
    # Zero overshoot past original [-0.3665, 0.0] range
    vals = [p.positions[0] for p in plan.points]
    assert min(vals) >= -0.3665 - 1e-12
    assert max(vals) <= 0.0 + 1e-12
    # No catastrophic ~7x clip-kink slowdown; local warping keeps effective time_scale compact!
    assert plan.time_scale < 1.75
    dts = [
        plan.points[i].time_from_start_ns - plan.points[i - 1].time_from_start_ns
        for i in range(1, len(plan.points))
    ]
    assert all(dt > 0 for dt in dts)
    # Exact velocity and acceleration limits remain strictly satisfied everywhere
    assert max(abs(p.velocities[0]) for p in plan.points) <= 2.07 + 1e-4
    assert max(abs(p.accelerations[0]) for p in plan.points) <= 2.07 * 3.0 + 1e-3


def test_bvh_local_time_warp_only_slows_spike_window_not_whole_clip():
    # 6s @ 60Hz clip: gentle 0.5 rad/s motion for 5.5s + one brief fast 0.25s wrist flick
    frame_time = 1.0 / 60.0
    n_pts = 361
    pos = []
    for i in range(n_pts):
        t = i * frame_time
        # Slow base wave + narrow localized Gaussian pulse at t=3.0s
        val = 0.2 * math.sin(2.0 * math.pi * 0.25 * t) + 0.35 * math.exp(-((t - 3.0) / 0.08) ** 2)
        pos.append([val])
    motion = {'joint_names': ['right_wrist_pitch'], 'frame_time': frame_time, 'positions': pos}
    groups = [{'name': 'w', 'motors': [{'id': 1}], 'joints': ['right_wrist_pitch']}]
    plan = build_bvh_plan(
        motion,
        ['right_wrist_pitch'],
        groups,
        {'right_wrist_pitch': 1.5},
        align_ms=ALIGN_MS,
        speed=1.0,
    )
    assert plan.limit_clamped is True
    # Global slowdown would stretch 6s to >15s (>2.5x); local smooth warp keeps effective stretch < 1.75x!
    assert plan.time_scale < 1.75
    # Verify strict quintic limit compliance across all waypoints
    assert max(abs(p.velocities[0]) for p in plan.points) <= 1.5 + 1e-4
    assert max(abs(p.accelerations[0]) for p in plan.points) <= 4.5 + 1e-3
    # Calm region runs at ~1.0x nominal 16.7ms spacing, spike region is locally dilated
    dts_ms = [
        (plan.points[i].time_from_start_ns - plan.points[i - 1].time_from_start_ns) / 1e6
        for i in range(1, len(plan.points))
    ]
    assert min(dts_ms) < 20.0
    assert max(dts_ms) > min(dts_ms) * 1.4


def test_bvh_joint_limits_interior_inset_prevents_quintic_boundary_overshoot():
    # Joint approaches exact upper limit 0.08726646 rad and holds flat; with joint_limits_map,
    # interior inset keeps dense quintic Hermite strictly inside [lo, hi] everywhere.
    frame_time = 1.0 / 60.0
    hi = 0.08726646
    lo = -2.792527
    pos = [[0.0] for _ in range(30)] + [[hi * (i / 20.0)] for i in range(1, 21)] + [[hi] for _ in range(40)] + [[hi * (1.0 - i / 20.0)] for i in range(1, 21)]
    motion = {'joint_names': ['right_shoulder_roll'], 'frame_time': frame_time, 'positions': pos}
    groups = [{'name': 'r', 'motors': [{'id': 1}], 'joints': ['right_shoulder_roll']}]
    plan = build_bvh_plan(
        motion,
        ['right_shoulder_roll'],
        groups,
        {'right_shoulder_roll': 3.14},
        joint_limits_map={'right_shoulder_roll': (lo, hi)},
        align_ms=ALIGN_MS,
        speed=1.0,
    )
    for i in range(len(plan.points) - 1):
        p0, p1 = plan.points[i].positions[0], plan.points[i + 1].positions[0]
        v0, v1 = plan.points[i].velocities[0], plan.points[i + 1].velocities[0]
        a0, a1 = plan.points[i].accelerations[0], plan.points[i + 1].accelerations[0]
        dt = (plan.points[i + 1].time_from_start_ns - plan.points[i].time_from_start_ns) * 1e-9
        V0, V1 = v0 * dt, v1 * dt
        A0, A1 = 0.5 * a0 * dt * dt, 0.5 * a1 * dt * dt
        dp = p1 - p0
        c3 = 10.0 * dp - 6.0 * V0 - 4.0 * V1 - 3.0 * A0 + A1
        c4 = -15.0 * dp + 8.0 * V0 + 7.0 * V1 + 3.0 * A0 - 2.0 * A1
        c5 = 6.0 * dp - 3.0 * (V0 + V1) - (A0 - A1)
        for k in range(21):
            u = k / 20.0
            val = p0 + u * (V0 + u * (A0 + u * (c3 + u * (c4 + u * c5))))
            assert lo <= val <= hi




