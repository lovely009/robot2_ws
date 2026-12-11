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
from action_player.readiness import check_control_session, check_motors_ready


def test_classify_joint_region_matches_frontend():
    assert classify_joint_region('left_shoulder_pitch') == 'left_arm'
    assert classify_joint_region('right_elbow_pitch') == 'right_arm'
    assert classify_joint_region('waist_yaw') == 'waist_hips'
    assert classify_joint_region('left_knee_pitch') == 'left_leg'
    assert classify_joint_region('right_ankle_roll') == 'right_leg'
    assert classify_joint_region('neck_yaw') == 'other'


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
        model='robot2', model_meta=meta, target_ids=[1],
        motor_state_data=ms_disabled, motor_state_age_ms=20.0,
        neck_data=None, neck_age_ms=None, confirm_unprotected=False,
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
        model='robot2', model_meta=meta, target_ids=[1],
        motor_state_data=ms_unprot, motor_state_age_ms=20.0,
        neck_data=None, neck_age_ms=None, confirm_unprotected=False,
    )
    assert not r2.ok and r2.error_code == 'unprotected_motors' and r2.unprotected_motor_ids == (1,)

    r3 = check_motors_ready(
        model='robot2', model_meta=meta, target_ids=[1],
        motor_state_data=ms_unprot, motor_state_age_ms=20.0,
        neck_data=None, neck_age_ms=None, confirm_unprotected=True,
    )
    assert r3.ok

    # Empty target_ids MUST fail readiness (Codex #6)
    r_empty = check_motors_ready(
        model='robot2', model_meta=meta, target_ids=[],
        motor_state_data=ms_unprot, motor_state_age_ms=20.0,
        neck_data=None, neck_age_ms=None, confirm_unprotected=True,
    )
    assert not r_empty.ok and r_empty.error_code == 'not_ready'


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
    # All scaled waypoint accelerations respect the acceleration limit
    assert max(abs(p.accelerations[0]) for p in plan.points) <= 20.0 + 1e-4
    # Interior points have smooth non-zero accelerations
    assert any(abs(p.accelerations[0]) > 0.1 for p in plan.points[1:-1])
