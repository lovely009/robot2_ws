"""Unit tests for independent NeckControllerCore (no ROS spin required)."""

from __future__ import annotations

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from neck_controller.core import NeckControllerCore
from robot_transmission.neck_config import load_neck_config


def _load_core(*, seq_store_path: Path | None = None) -> NeckControllerCore:
    neck_yaml = Path(get_package_share_directory('robot_description')) / 'models' / 'robot2' / 'config' / 'neck.yaml'
    return NeckControllerCore(load_neck_config(neck_yaml), model_name='robot2', seq_store_path=seq_store_path)


def _feed_state(
    core: NeckControllerCore,
    *,
    seq: int,
    now_mono: float,
    now_ns: int = 10_000_000_000,
    session_id: int = 42,
    startup_state: int = 1,
    fault_latched: bool = False,
    online_mask: int = 0xFF,
    enabled_mask: int = 0xFF,
    position_valid_mask: int = 0xFF,
    position_raw: list[int] | None = None,
    position_age_ms: list[int] | None = None,
):
    raw = position_raw if position_raw is not None else [2048] * 8
    ages = position_age_ms if position_age_ms is not None else [2] * 8
    return core.on_neck_state(
        stamp_ns=now_ns - 5_000_000,
        now_ns=now_ns,
        now_mono=now_mono,
        session_id=session_id,
        sequence=seq,
        startup_state=startup_state,
        fault_latched=fault_latched,
        fault_axis=0,
        fault_code=0,
        online_mask=online_mask,
        enabled_mask=enabled_mask,
        position_valid_mask=position_valid_mask,
        current_valid_mask=0xFF,
        position_raw=raw,
        position_age_ms=ages,
        current_raw=[10] * 8,
    )


def test_neck_core_fk_target_and_all_axis_rate_limit():
    core = _load_core()
    t0 = 100.0
    joints = _feed_state(core, seq=1, now_mono=t0)
    assert joints is not None
    assert set(joints) == {'neck_yaw', 'neck_pitch', 'neck_roll'}
    assert core.is_ready(t0)

    # P0 #1: uncoupled neck_yaw jump (0.5 rad) MUST be rate-limited within 10ms (<= max_vel * dt)
    ok, err = core.set_joint_target({'neck_yaw': 0.5, 'neck_pitch': math.radians(30.0), 'neck_roll': math.radians(25.0)}, t0)
    assert ok, err
    cmd = core.step(t0 + 0.01)
    assert cmd is not None
    assert cmd.axis_mask == 0xFF
    assert len(cmd.position_raw) == 8
    assert all(0 <= r <= 4095 for r in cmd.position_raw)
    step_pose = core.config.model.raw_to_joint_positions(cmd.position_raw)
    assert abs(step_pose['neck_yaw'] - joints['neck_yaw'][0]) <= 0.025


def test_neck_core_trajectory_lifecycle_quintic_and_scoped_cancel():
    core = _load_core()
    t0 = 200.0
    _feed_state(core, seq=1, now_mono=t0)
    ok, err, _ = core.start_trajectory(
        trajectory_id=77,
        joint_names=['neck_yaw', 'neck_pitch', 'neck_roll'],
        points=[
            (0.0, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
            (0.6, [0.15, -0.1, 0.05], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
        ],
        now_mono=t0,
    )
    assert ok, err
    assert core.status_dict(t0)['trajectory_state']['active'] is True

    # Scoped cancel for ANOTHER tid must NOT stop tid 77
    ok_c, _, hold_other = core.start_trajectory(trajectory_id=99, joint_names=[], points=[], now_mono=t0 + 0.05)
    assert ok_c and hold_other is None
    assert core.status_dict(t0 + 0.05)['trajectory_state']['active'] is True

    # Midpoint + completion stepping smoothly
    t = t0
    seq = 1
    for _ in range(65):
        t += 0.01
        seq += 1
        _feed_state(core, seq=seq, now_mono=t, now_ns=int(10_000_000_000 + (t - t0) * 1e9))
        core.step(t)
    st = core.status_dict(t)
    assert st['mode'] == 'idle'
    assert st['trajectory_state']['trajectory_id'] == 77
    assert st['trajectory_state']['active'] is False
    assert st['trajectory_state']['completed'] is True


def test_neck_core_stale_pose_session_change_estop_and_hold():
    core = _load_core()
    t0 = 300.0
    _feed_state(core, seq=1, now_mono=t0)
    assert core.is_ready(t0)

    # P0 #2a: Fresh state frame with stale servo position (position_age_ms > 300) must NOT keep old pose ready past 300ms
    _feed_state(core, seq=2, now_mono=t0 + 0.5, now_ns=10_500_000_000, position_age_ms=[500] * 8)
    assert core.is_feedback_fresh(t0 + 0.5)
    assert not core.is_pose_fresh(t0 + 0.5)
    assert not core.is_ready(t0 + 0.5)

    # Restore valid pose
    t1 = t0 + 0.6
    _feed_state(core, seq=3, now_mono=t1, now_ns=10_600_000_000)
    assert core.is_ready(t1)

    # /neck/stop emits immediate hold command at measured pose and rejects older input timestamps
    ok, _ = core.set_joint_target({'neck_yaw': 0.2}, t1)
    assert ok
    hold = core.stop_motion(reason='manual stop', is_estop=False, now_mono=t1 + 0.05)
    assert hold is not None
    ok_old, _ = core.set_joint_target({'neck_yaw': 0.1}, t1 + 0.02)
    assert not ok_old

    # /control/stop latches estop until confirmed unload (enabled_mask == 0) + re-enable + valid pose
    t2 = t1 + 0.1
    _feed_state(core, seq=4, now_mono=t2, now_ns=10_700_000_000)
    core.stop_motion(is_estop=True, now_mono=t2)
    assert not core.is_ready(t2)
    # Still enabled frame right after stop must NOT clear estop latch
    _feed_state(core, seq=5, now_mono=t2 + 0.02, now_ns=10_720_000_000, enabled_mask=0xFF)
    assert not core.is_ready(t2 + 0.02)
    # Confirmed unload
    _feed_state(core, seq=6, now_mono=t2 + 0.04, now_ns=10_740_000_000, enabled_mask=0x00)
    assert not core.is_ready(t2 + 0.04)
    # Re-enable with invalid pose must wait for valid pose
    _feed_state(core, seq=7, now_mono=t2 + 0.06, now_ns=10_760_000_000, enabled_mask=0xFF, position_valid_mask=0x00)
    assert not core.is_ready(t2 + 0.06)
    # Valid pose arrives -> ready again
    _feed_state(core, seq=8, now_mono=t2 + 0.08, now_ns=10_780_000_000, enabled_mask=0xFF)
    assert core.is_ready(t2 + 0.08)

    # Session change clears active motion
    ok, _ = core.set_joint_target({'neck_yaw': 0.1}, t2 + 0.08)
    assert ok
    _feed_state(core, seq=1, now_mono=t2 + 0.10, now_ns=10_800_000_000, session_id=99)
    assert core.status_dict(t2 + 0.10)['mode'] == 'idle'


def test_neck_core_aborts_on_disable_and_persists_cmd_seq(tmp_path: Path):
    seq_file = tmp_path / 'neck_seq.json'
    core = _load_core(seq_store_path=seq_file)
    t0 = 400.0
    _feed_state(core, seq=1, now_mono=t0, session_id=777)
    ok, _, _ = core.start_trajectory(
        trajectory_id=88,
        joint_names=['neck_yaw', 'neck_pitch', 'neck_roll'],
        points=[(0.0, [0.0, 0.0, 0.0]), (1.0, [0.2, 0.0, 0.0])],
        now_mono=t0,
    )
    assert ok
    cmd1 = core.step(t0 + 0.02)
    assert cmd1 is not None
    core.persist_cmd_seq(force=True)

    # Servos unload mid-trajectory
    _feed_state(core, seq=2, now_mono=t0 + 0.1, now_ns=10_100_000_000, session_id=777, enabled_mask=0x00)
    st = core.status_dict(t0 + 0.1)
    assert st['mode'] == 'idle'
    assert st['trajectory_state']['active'] is False
    assert st['trajectory_state']['completed'] is False
    assert '卸力' in st['reject'] or '失能' in st['reject']

    # P1 #8: Restarting neck_controller in the SAME session resumes strictly above prior cmd_seq
    core2 = _load_core(seq_store_path=seq_file)
    _feed_state(core2, seq=3, now_mono=t0 + 0.2, now_ns=10_200_000_000, session_id=777, enabled_mask=0xFF)
    ok2, _ = core2.set_joint_target({'neck_yaw': 0.05}, t0 + 0.2)
    assert ok2
    cmd2 = core2.step(t0 + 0.22)
    assert cmd2 is not None
    assert cmd2.sequence > cmd1.sequence


def test_neck_core_accel_limit_retime_continuity_and_estop_across_session(tmp_path: Path):
    seq_file = tmp_path / 'wrap_seq.json'
    core = _load_core(seq_store_path=seq_file)
    t0 = 500.0
    _feed_state(core, seq=1, now_mono=t0, now_ns=20_000_000_000, session_id=50)

    # 1) Full ramp to neck_yaw=0.35 rad must respect neck.yaml max_acceleration_rad_s2 = 4.0 every tick
    ok, err = core.set_joint_target({'neck_yaw': 0.35}, t0, input_stamp_ns=20_000_000_000)
    assert ok, err
    prev_pos = 0.0
    prev_vel = 0.0
    t = t0
    seq = 1
    dt = 0.01
    for _ in range(120):
        t += dt
        seq += 1
        _feed_state(core, seq=seq, now_mono=t, now_ns=int(20_000_000_000 + (t - t0) * 1e9), session_id=50)
        cmd = core.step(t)
        if cmd is None and core.status_dict(t)['mode'] == 'idle':
            # Verify first hold frame transition to v=0 also obeys max_acceleration_rad_s2 = 4.0
            assert abs((0.0 - prev_vel) / dt) <= 4.0 + 5e-2
            break
        cur_pos = core._cmd_pos['neck_yaw']
        cur_vel = (cur_pos - prev_pos) / dt
        cur_acc = (cur_vel - prev_vel) / dt
        assert abs(cur_vel) <= 1.5 + 1e-3
        assert abs(cur_acc) <= 4.0 + 5e-2
        prev_pos = cur_pos
        prev_vel = cur_vel
    assert core.status_dict(t)['mode'] == 'idle'
    assert abs(core._cmd_pos['neck_yaw'] - 0.35) <= 1e-3

    # 2) Same-tid retime preserves _cmd_pos/_cmd_vel even when measured feedback lags at 0.0
    t_rt = t + 0.02
    seq += 1
    _feed_state(core, seq=seq, now_mono=t_rt, now_ns=int(20_000_000_000 + (t_rt - t0) * 1e9), session_id=50)
    ok_t, err_t, _ = core.start_trajectory(
        trajectory_id=303,
        joint_names=['neck_yaw', 'neck_pitch', 'neck_roll'],
        points=[(0.0, [0.0, 0.0, 0.0]), (0.5, [0.25, 0.0, 0.0])],
        now_mono=t_rt,
        input_stamp_ns=int(20_000_000_000 + (t_rt - t0) * 1e9),
    )
    assert ok_t, err_t
    # Advance halfway so _cmd_pos['neck_yaw'] > 0.12 while measured stays at 0.0
    for _ in range(25):
        t_rt += dt
        seq += 1
        _feed_state(core, seq=seq, now_mono=t_rt, now_ns=int(20_000_000_000 + (t_rt - t0) * 1e9), session_id=50)
        core.step(t_rt)
    cmd_before = core._cmd_pos['neck_yaw']
    assert cmd_before > 0.08
    # Retime same tid=303: next step MUST continue from cmd_before, NOT jump back toward 0.0
    ok_r, err_r, _ = core.start_trajectory(
        trajectory_id=303,
        joint_names=['neck_yaw', 'neck_pitch', 'neck_roll'],
        points=[(0.4, [0.25, 0.0, 0.0])],
        now_mono=t_rt,
        input_stamp_ns=int(20_000_000_000 + (t_rt - t0) * 1e9),
    )
    assert ok_r, err_r
    t_rt += dt
    seq += 1
    _feed_state(core, seq=seq, now_mono=t_rt, now_ns=int(20_000_000_000 + (t_rt - t0) * 1e9), session_id=50)
    core.step(t_rt)
    assert abs(core._cmd_pos['neck_yaw'] - cmd_before) <= 0.025

    # 3) Stop sets source-timestamp floor; queued older message rejected even at later mono
    stop_ns = int(20_000_000_000 + (t_rt - t0) * 1e9) + 50_000_000
    core.stop_motion(is_estop=False, now_mono=t_rt, stop_stamp_ns=stop_ns)
    ok_old, _ = core.set_joint_target({'neck_yaw': 0.1}, t_rt + 0.05, input_stamp_ns=stop_ns - 10_000_000)
    assert not ok_old

    # 4) Estop latch MUST survive session switch until fresh post-stop unload + re-enable + pose
    core.stop_motion(is_estop=True, now_mono=t_rt + 0.05, stop_stamp_ns=stop_ns + 10_000_000)
    assert not core.is_ready(t_rt + 0.05)
    t_sw = t_rt + 0.08
    _feed_state(core, seq=1, now_mono=t_sw, now_ns=stop_ns + 30_000_000, session_id=51, enabled_mask=0xFF)
    assert not core.is_ready(t_sw)
    _feed_state(core, seq=2, now_mono=t_sw + 0.02, now_ns=stop_ns + 50_000_000, session_id=51, enabled_mask=0x00)
    _feed_state(core, seq=3, now_mono=t_sw + 0.04, now_ns=stop_ns + 70_000_000, session_id=51, enabled_mask=0xFF)
    assert core.is_ready(t_sw + 0.04)

    # 5) uint32 wraparound persistence
    core._persisted_seq = 0xFFFFFFF0
    core._cmd_seq = 0x00000020
    assert core.persist_cmd_seq(force=False) is True
    assert core._persisted_seq == 0x00000020


def test_neck_core_boundary_braking_near_limit_and_pre_estop_stale_states():
    core = _load_core()
    t0 = 600.0
    base_ns = 30_000_000_000
    _feed_state(core, seq=1, now_mono=t0, now_ns=base_ns, session_id=60)

    # P0 #1 replay: 100Hz single-point linear trajectory from 0 to yaw=0.52 rad in 0.5s (near 0.523599 limit)
    ok, err, _ = core.start_trajectory(
        trajectory_id=404,
        joint_names=['neck_yaw', 'neck_pitch', 'neck_roll'],
        points=[(0.5, [0.52, 0.0, 0.0])],
        now_mono=t0,
        input_stamp_ns=base_ns,
    )
    assert ok, err
    yaw_lo, yaw_hi = core.config.joint_limits['neck_yaw']
    t = t0
    seq = 1
    dt = 0.01
    prev_pos = 0.0
    prev_vel = 0.0
    for _ in range(100):
        t += dt
        seq += 1
        _feed_state(core, seq=seq, now_mono=t, now_ns=int(base_ns + (t - t0) * 1e9), session_id=60)
        cmd = core.step(t)
        if cmd is None and core.status_dict(t)['mode'] == 'idle':
            assert abs((0.0 - prev_vel) / dt) <= 4.0 + 5e-2
            break
        cur_pos = core._cmd_pos['neck_yaw']
        assert yaw_lo - 1e-9 <= cur_pos <= yaw_hi + 1e-9
        cur_vel = (cur_pos - prev_pos) / dt
        cur_acc = (cur_vel - prev_vel) / dt
        assert abs(cur_vel) <= 1.5 + 1e-3
        assert abs(cur_acc) <= 4.0 + 5e-2
        prev_pos = cur_pos
        prev_vel = cur_vel
    st = core.status_dict(t)
    assert st['mode'] == 'idle'
    assert st['trajectory_state']['completed'] is True
    assert abs(core._cmd_pos['neck_yaw'] - 0.52) <= 1e-3

    # P0 #3 replay: estop at 1.10s; pre-stop state frames (stamp 1.05s unload, 1.08s re-enable)
    # arriving at 1.11s/1.12s MUST NOT clear _estop_latched!
    estop_ns = int(base_ns + 1_100_000_000)
    t_estop = t0 + 1.10
    core.stop_motion(is_estop=True, now_mono=t_estop, stop_stamp_ns=estop_ns)
    assert not core.is_ready(t_estop)

    # Pre-stop unload (stamp 1.05s < 1.10s) arriving at 1.11s
    seq += 1
    core.on_neck_state(
        stamp_ns=int(base_ns + 1_050_000_000),
        now_ns=int(base_ns + 1_110_000_000),
        now_mono=t0 + 1.11,
        session_id=60,
        sequence=seq,
        startup_state=1,
        fault_latched=False,
        fault_axis=0,
        fault_code=0,
        online_mask=0xFF,
        enabled_mask=0x00,
        position_valid_mask=0xFF,
        current_valid_mask=0xFF,
        position_raw=[2048] * 8,
        position_age_ms=[2] * 8,
        current_raw=[0] * 8,
    )
    # Pre-stop enable (stamp 1.08s < 1.10s) arriving at 1.12s
    seq += 1
    core.on_neck_state(
        stamp_ns=int(base_ns + 1_080_000_000),
        now_ns=int(base_ns + 1_120_000_000),
        now_mono=t0 + 1.12,
        session_id=60,
        sequence=seq,
        startup_state=1,
        fault_latched=False,
        fault_axis=0,
        fault_code=0,
        online_mask=0xFF,
        enabled_mask=0xFF,
        position_valid_mask=0xFF,
        current_valid_mask=0xFF,
        position_raw=[2048] * 8,
        position_age_ms=[2] * 8,
        current_raw=[0] * 8,
    )
    assert not core.is_ready(t0 + 1.12)
    ok_bad, _ = core.set_joint_target({'neck_yaw': 0.1}, t0 + 1.12, input_stamp_ns=int(base_ns + 1_120_000_000))
    assert not ok_bad

    # Genuine post-stop unload (1.13s >= 1.10s) then re-enable (1.15s >= 1.13s) unlocks cleanly
    seq += 1
    _feed_state(core, seq=seq, now_mono=t0 + 1.13, now_ns=int(base_ns + 1_135_000_000), session_id=60, enabled_mask=0x00)
    seq += 1
    _feed_state(core, seq=seq, now_mono=t0 + 1.15, now_ns=int(base_ns + 1_155_000_000), session_id=60, enabled_mask=0xFF)
    assert core.is_ready(t0 + 1.15)
    assert core.status_dict(t0 + 1.15)['reject'] == ''


def test_off_manifold_reports_reason_and_recovers_via_raw_center(tmp_path):
    core = _load_core(seq_store_path=tmp_path / 'seq.json')
    t0 = 200.0
    base_ns = int(1_700_000_000_000_000_000)
    off_raw = [1995, 2115, 1974, 2094, 2305, 1816, 2015, 2829]

    # Off-manifold pose is rejected by RBF forward kinematics, but must surface readable S8 reason
    joints = _feed_state(
        core, seq=1, now_mono=t0, now_ns=base_ns, session_id=70, enabled_mask=0xFF, position_raw=off_raw
    )
    assert joints is None
    st = core.status_dict(t0)
    assert not st['pose_fresh']
    assert not st['ready']
    assert 'S8=2829' in st['reject']

    # Raw-space centering works even when off-manifold and smoothly ramps S1..S8 to 2048
    ok, err = core.start_raw_center(t0 + 0.01)
    assert ok and err == ''
    assert core.status_dict(t0 + 0.01)['mode'] == 'raw_center'

    cmd_mid = None
    for k in range(1, 260):
        t = t0 + 0.01 + k * 0.01
        _feed_state(
            core,
            seq=1 + k,
            now_mono=t,
            now_ns=base_ns + k * 10_000_000,
            session_id=70,
            enabled_mask=0xFF,
            position_raw=off_raw,
        )
        cmd = core.step(t)
        if k == 110:
            cmd_mid = cmd
        if core.status_dict(t)['mode'] == 'idle':
            assert cmd is not None
            assert cmd.position_raw == [2048] * 8
            break
    assert cmd_mid is not None
    assert 2048 < cmd_mid.position_raw[7] < 2829
    assert core.status_dict(t0 + 3.0)['mode'] == 'idle'

    # Once servos return to 2048, RBF pose recovers and clears reject banner
    joints_ok = _feed_state(
        core,
        seq=500,
        now_mono=t0 + 3.05,
        now_ns=base_ns + 3_050_000_000,
        session_id=70,
        enabled_mask=0xFF,
        position_raw=[2048] * 8,
    )
    assert joints_ok is not None
    assert core.is_ready(t0 + 3.05)
    assert core.status_dict(t0 + 3.05)['reject'] == ''
    assert core.status_dict(t0 + 3.05)['pose_in_workspace'] is True


def test_coupled_boundary_braking_targets_and_trajectories():
    """Moving to/along the coupled (neck_pitch, neck_roll) CAD boundary must brake smoothly without aborting."""
    base_ns = 40_000_000_000

    # 1) Single-target moves where coupled limits open only as the other axis nears 0 deg
    for start_deg, goal_deg in (
        ((0.0, 10.0, 10.0), (0.0, 0.0, 25.0)),
        ((0.0, 10.0, 15.0), (0.0, 30.0, 0.0)),
        ((0.0, -25.0, -5.0), (0.0, 0.0, 25.0)),
        ((0.0, 15.0, 20.0), (0.0, 0.0, 25.0)),
    ):
        core = _load_core()
        raw0 = list(core.config.model.joint_positions_to_raw({
            'neck_yaw': math.radians(start_deg[0]),
            'neck_pitch': math.radians(start_deg[1]),
            'neck_roll': math.radians(start_deg[2]),
        }))
        t0 = 700.0
        _feed_state(core, seq=1, now_mono=t0, now_ns=base_ns, session_id=71, position_raw=raw0)
        ok, err = core.set_joint_target({
            'neck_yaw': math.radians(goal_deg[0]),
            'neck_pitch': math.radians(goal_deg[1]),
            'neck_roll': math.radians(goal_deg[2]),
        }, t0, input_stamp_ns=base_ns)
        assert ok, err
        t = t0
        seq = 1
        for _ in range(300):
            t += 0.01
            seq += 1
            _feed_state(
                core, seq=seq, now_mono=t, now_ns=int(base_ns + (t - t0) * 1e9),
                session_id=71, position_raw=raw0,
            )
            core.step(t)
            st = core.status_dict(t)
            assert st['reject'] == '', f'{start_deg}->{goal_deg}: {st["reject"]}'
            core.config.coupled_limits.validate(core._cmd_pos)
            if st['mode'] == 'idle':
                break
        assert core.status_dict(t)['mode'] == 'idle'
        assert abs(math.degrees(core._cmd_pos['neck_pitch']) - goal_deg[1]) <= 0.1
        assert abs(math.degrees(core._cmd_pos['neck_roll']) - goal_deg[2]) <= 0.1

    # 2) Fast trajectories skirting the coupled CAD boundary
    for points_deg in (
        [(0.0, [0, 0, 0]), (0.4, [0, 20, 0]), (0.8, [0, 20, 20]), (1.2, [0, 0, 20])],
        [(0.0, [0, 0, 0]), (0.2, [0, 10, 20]), (0.4, [0, 25, 10])],
    ):
        core = _load_core()
        t0 = 800.0
        _feed_state(core, seq=1, now_mono=t0, now_ns=base_ns, session_id=72)
        pts = [(ts, [math.radians(x) for x in degs]) for ts, degs in points_deg]
        ok, err, _ = core.start_trajectory(
            trajectory_id=707,
            joint_names=['neck_yaw', 'neck_pitch', 'neck_roll'],
            points=pts,
            now_mono=t0,
            input_stamp_ns=base_ns,
        )
        assert ok, err
        t = t0
        seq = 1
        for _ in range(400):
            t += 0.01
            seq += 1
            _feed_state(core, seq=seq, now_mono=t, now_ns=int(base_ns + (t - t0) * 1e9), session_id=72)
            core.step(t)
            st = core.status_dict(t)
            assert st['reject'] == '', st['reject']
            core.config.coupled_limits.validate(core._cmd_pos)
            if st['mode'] == 'idle':
                break
        st = core.status_dict(t)
        assert st['mode'] == 'idle'
        assert st['trajectory_state']['completed'] is True

    # 3) On-manifold pose slightly outside 1-deg coupled grid reports pose_in_workspace=False
    core_out = _load_core()
    raw_out = list(core_out.config.model.joint_positions_to_raw({
        'neck_yaw': 0.0,
        'neck_pitch': math.radians(15.0),
        'neck_roll': math.radians(22.0),
    }))
    _feed_state(core_out, seq=1, now_mono=900.0, now_ns=base_ns, session_id=73, position_raw=raw_out)
    st_out = core_out.status_dict(900.0)
    assert st_out['pose_fresh'] is True
    assert st_out['pose_in_workspace'] is False

    # 4) From an out-of-workspace boundary pose, commanding a valid in-workspace target must
    # smoothly recover back into the coupled CAD workspace without aborting.
    ok, err = core_out.set_joint_target(
        {'neck_yaw': 0.2, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        900.01,
        input_stamp_ns=base_ns + 10_000_000,
    )
    assert ok, err
    t = 900.01
    seq = 2
    for _ in range(150):
        t += 0.01
        seq += 1
        _feed_state(
            core_out, seq=seq, now_mono=t, now_ns=int(base_ns + (t - 900.0) * 1e9),
            session_id=73, position_raw=raw_out,
        )
        core_out.step(t)
        st = core_out.status_dict(t)
        assert st['reject'] == '', st['reject']
        if st['mode'] == 'idle':
            break
    assert core_out.status_dict(t)['mode'] == 'idle'
    assert abs(core_out._cmd_pos['neck_yaw'] - 0.2) < 1e-3
    assert abs(core_out._cmd_pos['neck_pitch']) < 1e-3
    assert abs(core_out._cmd_pos['neck_roll']) < 1e-3
    core_out.config.coupled_limits.validate(core_out._cmd_pos)

    # 5) P1-1 regression: coupled boundary pose where _group_bounds returns degenerate point
    # (pitch=25deg, roll=17deg -> out of workspace) must NOT stall; must monotonically recover to (0.2, 0, 0).
    core_deg = _load_core()
    raw_deg = list(core_deg.config.model.joint_positions_to_raw({
        'neck_yaw': 0.0,
        'neck_pitch': math.radians(25.0),
        'neck_roll': math.radians(17.0),
    }))
    _feed_state(core_deg, seq=1, now_mono=950.0, now_ns=base_ns, session_id=74, position_raw=raw_deg)
    assert core_deg.status_dict(950.0)['pose_in_workspace'] is False
    ok_d, err_d = core_deg.set_joint_target(
        {'neck_yaw': 0.2, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        950.01,
        input_stamp_ns=base_ns + 10_000_000,
    )
    assert ok_d, err_d
    t = 950.01
    seq = 2
    for _ in range(250):
        t += 0.01
        seq += 1
        _feed_state(
            core_deg, seq=seq, now_mono=t, now_ns=int(base_ns + (t - 950.0) * 1e9),
            session_id=74, position_raw=raw_deg,
        )
        core_deg.step(t)
        st = core_deg.status_dict(t)
        assert st['reject'] == '', st['reject']
        if st['mode'] == 'idle':
            break
    assert core_deg.status_dict(t)['mode'] == 'idle'
    assert abs(core_deg._cmd_pos['neck_yaw'] - 0.2) < 1e-3
    assert abs(core_deg._cmd_pos['neck_pitch']) < 1e-3
    assert abs(core_deg._cmd_pos['neck_roll']) < 1e-3
    core_deg.config.coupled_limits.validate(core_deg._cmd_pos)


def test_stop_during_out_of_workspace_recovery_holds_measured_raw_without_snap():
    """P0 regression: stopping mid-recovery from out-of-workspace pose must hold measured raw, not snap to CAD boundary."""
    core = _load_core()
    base_ns = 40_000_000_000
    raw_out = list(core.config.model.joint_positions_to_raw({
        'neck_yaw': 0.0,
        'neck_pitch': 0.52,
        'neck_roll': 0.40,
    }))
    _feed_state(core, seq=1, now_mono=1000.0, now_ns=base_ns, session_id=80, position_raw=raw_out)
    assert core.status_dict(1000.0)['pose_in_workspace'] is False
    ok, err = core.set_joint_target(
        {'neck_yaw': 0.0, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        1000.01,
        input_stamp_ns=base_ns + 10_000_000,
    )
    assert ok, err
    _feed_state(core, seq=2, now_mono=1000.02, now_ns=base_ns + 20_000_000, session_id=80, position_raw=raw_out)
    core.step(1000.02)

    stop_cmd = core.stop_motion(is_estop=False, now_mono=1000.02, stop_stamp_ns=base_ns + 20_000_000)
    assert stop_cmd is not None
    # Emitted raw hold must match measured raw_out (no sudden projection jump to pitch=0.19 rad!)
    assert list(stop_cmd.position_raw) == raw_out
    assert core.status_dict(1000.02)['stop_epoch'] == 1

    # Direct ROS stop incremented stop_epoch to 1 -> queued target carrying old epoch 0 (or missing boot_id) is rejected!
    raw_zero = list(core.config.model.joint_positions_to_raw({'neck_yaw': 0.0, 'neck_pitch': 0.0, 'neck_roll': 0.0}))
    _feed_state(core, seq=3, now_mono=1000.05, now_ns=base_ns + 50_000_000, session_id=80, position_raw=raw_zero)
    bid = core.status_dict(1000.05)['boot_id']
    ok_old_ep, err_old_ep = core.set_joint_target(
        {'neck_yaw': 0.1, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        1000.05,
        input_stamp_ns=base_ns + 60_000_000,
        expected_stop_epoch=0,
        expected_boot_id=bid,
    )
    assert not ok_old_ep and '代次' in err_old_ep
    ok_no_boot, _ = core.set_joint_target(
        {'neck_yaw': 0.1, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        1000.05,
        input_stamp_ns=base_ns + 60_000_000,
        expected_stop_epoch=1,
        expected_boot_id=None,
    )
    assert not ok_no_boot
    ok_new_ep, err_new_ep = core.set_joint_target(
        {'neck_yaw': 0.1, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        1000.05,
        input_stamp_ns=base_ns + 60_000_000,
        expected_stop_epoch=1,
        expected_boot_id=bid,
    )
    assert ok_new_ep, err_new_ep

    # Cross-restart boot_id mismatch (even when stop_epoch numerically matches 1 == 1) MUST be rejected!
    ok_bad_boot, _ = core.set_joint_target(
        {'neck_yaw': 0.15, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        1000.06,
        input_stamp_ns=base_ns + 70_000_000,
        expected_stop_epoch=1,
        expected_boot_id='deadbeef0000',
    )
    assert not ok_bad_boot

    # Fault abort while active advances stop_epoch to 2; recovering rejects epoch=1.
    _feed_state(
        core, seq=4, now_mono=1000.07, now_ns=base_ns + 80_000_000,
        session_id=80, position_raw=raw_zero, fault_latched=True,
    )
    assert core.status_dict(1000.07)['stop_epoch'] == 2
    _feed_state(
        core, seq=5, now_mono=1000.09, now_ns=base_ns + 100_000_000,
        session_id=80, position_raw=raw_zero, fault_latched=False,
    )
    ok_post_fault, _ = core.set_joint_target(
        {'neck_yaw': 0.2, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        1000.09,
        input_stamp_ns=base_ns + 110_000_000,
        expected_stop_epoch=1,
        expected_boot_id=bid,
    )
    assert not ok_post_fault

    # Idle-state fault (enabled_mask stays 0xFF!) MUST ALSO advance stop_epoch (2 -> 3) so queued epoch=2 is rejected!
    assert core.status_dict(1000.09)['mode'] == 'idle'
    _feed_state(
        core, seq=6, now_mono=1000.11, now_ns=base_ns + 120_000_000,
        session_id=80, position_raw=raw_zero, fault_latched=True, enabled_mask=0xFF,
    )
    assert core.status_dict(1000.11)['stop_epoch'] == 3
    _feed_state(
        core, seq=7, now_mono=1000.13, now_ns=base_ns + 140_000_000,
        session_id=80, position_raw=raw_zero, fault_latched=False, enabled_mask=0xFF,
    )
    ok_idle_fault, _ = core.set_joint_target(
        {'neck_yaw': 0.2, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        1000.13,
        input_stamp_ns=base_ns + 150_000_000,
        expected_stop_epoch=2,
        expected_boot_id=bid,
    )
    assert not ok_idle_fault

    # Idle-state MCU session change (80 -> 81) MUST ALSO advance stop_epoch (3 -> 4)!
    _feed_state(
        core, seq=1, now_mono=1000.15, now_ns=base_ns + 160_000_000,
        session_id=81, position_raw=raw_zero, fault_latched=False, enabled_mask=0xFF,
    )
    assert core.status_dict(1000.15)['stop_epoch'] == 4
    ok_post_sess, _ = core.set_joint_target(
        {'neck_yaw': 0.2, 'neck_pitch': 0.0, 'neck_roll': 0.0},
        1000.15,
        input_stamp_ns=base_ns + 170_000_000,
        expected_stop_epoch=3,
        expected_boot_id=bid,
    )
    assert not ok_post_sess

    # Unicode superscript digit in frame_id ('neck_epoch:²') must be rejected cleanly without raising ValueError!
    from types import SimpleNamespace
    from neck_controller.node import NeckControllerNode
    node_stub = NeckControllerNode.__new__(NeckControllerNode)
    node_stub._lock = __import__('threading').Lock()
    node_stub._core = core
    warnings = []
    node_stub.get_logger = lambda: SimpleNamespace(warning=lambda msg: warnings.append(msg))
    node_stub._publish_status = lambda **kw: None
    bad_msg = SimpleNamespace(
        header=SimpleNamespace(frame_id='neck_epoch:²', stamp=SimpleNamespace(sec=40, nanosec=120_000_000)),
        name=['neck_yaw'],
        position=[0.1],
    )
    node_stub._on_joint_target(bad_msg)
    assert warnings and 'neck_epoch:²' in warnings[0]
