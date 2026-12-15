"""Real ROS 2 integration tests for ControlArbiterNode + ActionPlayerNode."""
from __future__ import annotations

import json
from pathlib import Path
import threading
import time

import pytest


def test_action_player_real_ros_json_play_cancel_and_gates(tmp_path: Path):
    rclpy = pytest.importorskip('rclpy')
    from action_player.node import ActionPlayerNode
    from bench_msgs.action import PlayAction
    from bench_msgs.msg import PlaybackStatus
    from bench_msgs.srv import CancelPlayback, ListActions
    from control_arbiter.node import ControlArbiterNode
    from firmware_msgs.msg import MotorState, MotorSystemState
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory

    # Prepare temp action_library + minimal model_dir
    actions_dir = tmp_path / 'action_library'
    actions_dir.mkdir()
    (actions_dir / 'wave.json').write_text(
        json.dumps({
            'target_ids': [1],
            'interpolation': 'monotone',
            'points': [
                {'time_from_start_ms': 0, 'motor_id': 1, 'position': 0.1, 'velocity': 0.0, 'effort': 0.0},
                {'time_from_start_ms': 200, 'motor_id': 1, 'position': 0.3, 'velocity': 0.0, 'effort': 0.0},
            ],
        }),
        encoding='utf-8',
    )
    cfg = tmp_path / 'models' / 'demo' / 'config'
    cfg.mkdir(parents=True)
    (cfg / 'motor_driver.yaml').write_text(
        'motor_hardware:\n'
        '  transmissions_file: transmissions.yaml\n'
        '  motors:\n'
        '    m1:\n'
        '      id: 1\n'
        '      joint: left_shoulder_pitch\n'
        '      command: {kp: 30, kd: 1}\n',
        encoding='utf-8',
    )
    (cfg / 'transmissions.yaml').write_text(
        'transmissions:\n'
        '  direct_m1:\n'
        '    plugin: transmission_interface/SimpleTransmission\n'
        '    actuators: [m1]\n'
        '    joints: [left_shoulder_pitch]\n'
        '    actuator_reduction: [1]\n'
        '    joint_reduction: [1]\n',
        encoding='utf-8',
    )
    (cfg / 'standing.json').write_text(
        json.dumps({'left_shoulder_pitch': 0.25}),
        encoding='utf-8',
    )

    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    arbiter = ControlArbiterNode.__new__(ControlArbiterNode)
    # Use standard constructors bound to isolated context
    from rclpy.node import Node
    from bench_msgs.msg import LeaseState as RosLeaseState
    from bench_msgs.srv import AcquireLease, HeartbeatLease, ReleaseLease
    from std_msgs.msg import Empty, Int32
    from control_arbiter.core import ControlArbiterCore

    Node.__init__(arbiter, 'control_arbiter_it', context=ctx)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    arbiter._lease_pub = arbiter.create_publisher(RosLeaseState, '/control/lease/state', latched)
    arbiter._client_count_pub = arbiter.create_publisher(Int32, '/client_count', latched)
    arbiter._stop_pub = arbiter.create_publisher(Empty, '/control/stop', 10)
    arbiter.core = ControlArbiterCore(
        default_ttl_s=5.0,
        on_active_count_changed=arbiter._publish_client_count,
        on_stop_requested=arbiter._publish_stop,
        on_state_changed=arbiter._publish_state,
    )
    arbiter._srv_acquire = arbiter.create_service(AcquireLease, '/control/lease/acquire', arbiter._on_acquire)
    arbiter._srv_heartbeat = arbiter.create_service(HeartbeatLease, '/control/lease/heartbeat', arbiter._on_heartbeat)
    arbiter._srv_release = arbiter.create_service(ReleaseLease, '/control/lease/release', arbiter._on_release)
    arbiter._watchdog = arbiter.create_timer(0.1, arbiter._on_watchdog)
    arbiter._publish_client_count(0)
    arbiter._publish_state(arbiter.core.snapshot())

    player = ActionPlayerNode(
        context=ctx,
        parameter_overrides=[
            Parameter('model_dir', value=str(tmp_path)),
            Parameter('actions_dir', value=str(actions_dir)),
            Parameter('motion_data_dir', value=str(tmp_path / 'data')),
            Parameter('default_model', value='demo'),
        ],
    )
    harness = rclpy.create_node('playback_it_harness', context=ctx)

    tx_pub = harness.create_publisher(String, '/robot_transmission/status', latched)
    ctrl_pub = harness.create_publisher(String, '/control/status', latched)
    motor_pub = harness.create_publisher(MotorSystemState, '/motor/state', qos_profile_sensor_data)

    received_trajs: list[JointTrajectory] = []
    statuses: list[PlaybackStatus] = []
    harness.create_subscription(PlaybackStatus, '/playback/status', statuses.append, latched)

    ctrl_state = {
        'model': 'demo',
        'mode': 'idle',
        'output_topic': '/motor/command',
        'trajectory_output_topic': '/host_control/trajectory_controller/follow_joint_trajectory',
        'feedback_fresh': True,
        'controllers_ready': True,
        'joint_trajectory_ids': True,
        'joint_names': ['left_shoulder_pitch'],
        'pending_goal_ids': [],
        'trajectory_state': {'trajectory_id': 0, 'active': False, 'completed': False, 'elapsed_ms': 0, 'total_ms': 0},
    }

    def _on_traj(msg: JointTrajectory):
        received_trajs.append(msg)
        if not msg.joint_names and not msg.points:
            return
        fid = msg.header.frame_id
        tid = int(fid.split('/')[-1]) if '/' in fid else 1
        total_ms = int(msg.points[-1].time_from_start.sec * 1000 + msg.points[-1].time_from_start.nanosec // 1_000_000)
        ctrl_state['trajectory_state'] = {
            'trajectory_id': tid, 'active': False, 'completed': True,
            'elapsed_ms': total_ms, 'total_ms': total_ms,
        }
        ctrl_pub.publish(String(data=json.dumps(ctrl_state)))

    traj_sub = harness.create_subscription(JointTrajectory, '/control/trajectory', _on_traj, 10)

    list_cli = harness.create_client(ListActions, '/playback/list_actions')
    cancel_cli = harness.create_client(CancelPlayback, '/playback/cancel')
    action_cli = ActionClient(harness, PlayAction, '/playback/play_action')

    executor = MultiThreadedExecutor(num_threads=4, context=ctx)
    executor.add_node(arbiter)
    executor.add_node(player)
    executor.add_node(harness)

    stop_ev = threading.Event()
    spin_thread = threading.Thread(
        target=lambda: [executor.spin_once(timeout_sec=0.02) for _ in iter(lambda: stop_ev.is_set() or not ctx.ok(), True)],
        daemon=True,
    )
    spin_thread.start()

    motor_enabled = [False]
    motor_protected = [False]

    def _pub_telemetry():
        while not stop_ev.is_set():
            tx_pub.publish(String(data=json.dumps({
                'model': 'demo',
                'trajectory_enabled': True,
                'joint_names': ['left_shoulder_pitch'],
                'joint_velocity_limits': {'left_shoulder_pitch': 2.0},
            })))
            ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
            ms = MotorSystemState()
            ns = time.time_ns()
            ms.header.stamp.sec = ns // 1_000_000_000
            ms.header.stamp.nanosec = ns % 1_000_000_000
            m1 = MotorState()
            m1.motor_id = 1
            m1.online = True
            m1.control_lifecycle = 3 if motor_enabled[0] else 2
            m1.policy_enabled = motor_enabled[0]
            m1.state_age_ms = 5
            m1.device_protect_known = True
            m1.device_protect_enabled = motor_protected[0]
            ms.motors = [m1]
            motor_pub.publish(ms)
            time.sleep(0.05)

    pub_thread = threading.Thread(target=_pub_telemetry, daemon=True)
    pub_thread.start()

    try:
        assert list_cli.wait_for_service(timeout_sec=3.0)
        assert action_cli.wait_for_server(timeout_sec=3.0)
        time.sleep(0.2)

        # 1) ListActions finds wave.json
        lfut = list_cli.call_async(ListActions.Request(model='demo'))
        deadline = time.monotonic() + 3.0
        while not lfut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert lfut.result().ok is True
        assert [a.name for a in lfut.result().actions] == ['wave.json']

        def _send_and_wait(goal: PlayAction.Goal):
            sfut = action_cli.send_goal_async(goal)
            end = time.monotonic() + 5.0
            while not sfut.done() and time.monotonic() < end:
                time.sleep(0.02)
            gh = sfut.result()
            assert gh.accepted
            rfut = gh.get_result_async()
            while not rfut.done() and time.monotonic() < end:
                time.sleep(0.02)
            return rfut.result().result

        # 2) Disabled motor -> rejected with not_enabled (never auto-enables)
        r_dis = _send_and_wait(PlayAction.Goal(kind='action', action_name='wave.json', model='demo', source='ros'))
        assert r_dis.ok is False and r_dis.error_code == 'not_enabled'

        # 3) Enabled but unprotected -> rejected with unprotected_motors + ids=[1]
        motor_enabled[0] = True
        time.sleep(0.15)
        r_unp = _send_and_wait(PlayAction.Goal(kind='action', action_name='wave.json', model='demo', source='ros'))
        assert r_unp.ok is False and r_unp.error_code == 'unprotected_motors'
        assert list(r_unp.unprotected_motor_ids) == [1]

        # 4) Confirmed unprotected -> plays and completes with auto-managed ROS lease reused!
        r_ok = _send_and_wait(PlayAction.Goal(
            kind='action', action_name='wave.json', model='demo', source='ros', confirm_unprotected=True,
        ))
        assert r_ok.ok is True and r_ok.final_phase == 'done' and r_ok.rounds_completed == 1
        assert len(received_trajs) >= 1
        assert received_trajs[-1].joint_names == ['left_shoulder_pitch']

        # 5) Lease-free CancelPlayback succeeds even when idle
        assert cancel_cli.wait_for_service(timeout_sec=2.0)
        cfut = cancel_cli.call_async(CancelPlayback.Request(run_id='', reason='test'))
        end = time.monotonic() + 2.0
        while not cfut.done() and time.monotonic() < end:
            time.sleep(0.02)
        assert cfut.result().accepted is True

        # 6) Exact joint_names return_to_zero (Codex #6): unknown joint rejected, valid exact joint succeeds
        r_bad_rz = _send_and_wait(PlayAction.Goal(
            kind='return_to_zero', model='demo', source='ros',
            joint_names=['nonexistent_joint'], confirm_unprotected=True,
        ))
        assert r_bad_rz.ok is False and r_bad_rz.error_code == 'invalid_argument'

        r_exact_rz = _send_and_wait(PlayAction.Goal(
            kind='return_to_zero', model='demo', source='ros',
            joint_names=['left_shoulder_pitch'], confirm_unprotected=True,
        ))
        assert r_exact_rz.ok is True and r_exact_rz.final_phase == 'done'
        assert received_trajs[-1].joint_names == ['left_shoulder_pitch']
        assert abs(received_trajs[-1].points[-1].positions[0] - 0.0) < 1e-6

        # 6b) return_to_standard loads config/standing.json target positions
        r_std = _send_and_wait(PlayAction.Goal(
            kind='return_to_standard', model='demo', source='ros',
            joint_names=['left_shoulder_pitch'], confirm_unprotected=True,
        ))
        assert r_std.ok is True and r_std.final_phase == 'done'
        assert received_trajs[-1].joint_names == ['left_shoulder_pitch']
        assert abs(received_trajs[-1].points[-1].positions[0] - 0.25) < 1e-6

        # 6c) Post-action auto-return (return_to_zero=True) smoothly returns to standing.json (standard pose)
        r_auto = _send_and_wait(PlayAction.Goal(
            kind='action', action_name='wave.json', model='demo', source='ros',
            return_to_zero=True, confirm_unprotected=True,
        ))
        assert r_auto.ok is True and r_auto.final_phase == 'done'
        assert abs(received_trajs[-1].points[-1].positions[0] - 0.25) < 1e-6

        # 7) In-flight CancelPlayback during active loop (Codex #3 & #7):
        #    Switch fake workbench to hold trajectory active so we can cancel mid-flight cleanly.
        hold_active = [True]
        orig_on_traj = _on_traj

        def _holding_traj(msg: JointTrajectory):
            received_trajs.append(msg)
            if not msg.joint_names and not msg.points:
                return
            fid = msg.header.frame_id
            tid = int(fid.split('/')[-1]) if '/' in fid else 1
            total_ms = int(msg.points[-1].time_from_start.sec * 1000 + msg.points[-1].time_from_start.nanosec // 1_000_000)
            ctrl_state['trajectory_state'] = {
                'trajectory_id': tid, 'active': hold_active[0], 'completed': not hold_active[0],
                'elapsed_ms': 100 if hold_active[0] else total_ms, 'total_ms': total_ms,
            }
            ctrl_pub.publish(String(data=json.dumps(ctrl_state)))

        # Replace callback by updating mode flag via second subscription? Even cleaner: test via short-TTL loop + CancelPlayback!
        # Start a loop goal; wait until playing feedback arrives, then cancel via /playback/cancel service.
        sfut = action_cli.send_goal_async(PlayAction.Goal(
            kind='action', action_name='wave.json', model='demo', source='ros',
            loop=True, confirm_unprotected=True,
        ))
        end = time.monotonic() + 3.0
        while not sfut.done() and time.monotonic() < end:
            time.sleep(0.02)
        gh_loop = sfut.result()
        assert gh_loop.accepted
        time.sleep(0.25)
        cfut2 = cancel_cli.call_async(CancelPlayback.Request(run_id='', reason='mid_loop_cancel'))
        end = time.monotonic() + 3.0
        while not cfut2.done() and time.monotonic() < end:
            time.sleep(0.02)
        assert cfut2.result().accepted is True
        rfut2 = gh_loop.get_result_async()
        while not rfut2.done() and time.monotonic() < end:
            time.sleep(0.02)
        res_loop = rfut2.result().result
        assert res_loop.ok is False and res_loop.final_phase == 'canceled' and res_loop.error_code == 'canceled'

        # 8) Starting playback from pre-existing mode='follow' (e.g. enable-hold) must NOT
        #    false-trigger preempted_external; delayed switch to trajectory completes cleanly,
        #    while genuine follow preemption AFTER switching still triggers preempted_external.
        traj_behavior = ['delayed_from_follow']

        def _on_traj_follow_scenarios(msg: JointTrajectory):
            if not msg.joint_names and not msg.points:
                return
            fid = msg.header.frame_id
            tid = int(fid.split('/')[-1]) if '/' in fid else 1
            total_ms = int(msg.points[-1].time_from_start.sec * 1000 + msg.points[-1].time_from_start.nanosec // 1_000_000)
            mode_kind = traj_behavior[0]
            if mode_kind == 'delayed_from_follow':
                def _run():
                    # Keep stale mode='follow' briefly to simulate async workbench switch
                    time.sleep(0.12)
                    ctrl_state['mode'] = 'switching'
                    ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
                    time.sleep(0.05)
                    ctrl_state['mode'] = 'trajectory'
                    ctrl_state['trajectory_state'] = {
                        'trajectory_id': tid, 'active': False, 'completed': True,
                        'elapsed_ms': total_ms, 'total_ms': total_ms,
                    }
                    ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
                threading.Thread(target=_run, daemon=True).start()
            elif mode_kind == 'reject_while_follow':
                ctrl_state['reject'] = '关节速度超限'
                ctrl_state['trajectory_state'] = {
                    'trajectory_id': tid, 'active': False, 'completed': False,
                    'elapsed_ms': 0, 'total_ms': total_ms,
                }
                ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
            elif mode_kind == 'preempt_after_start':
                def _run():
                    ctrl_state['mode'] = 'trajectory'
                    ctrl_state['trajectory_state'] = {
                        'trajectory_id': tid, 'active': True, 'completed': False,
                        'elapsed_ms': 20, 'total_ms': total_ms,
                    }
                    ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
                    time.sleep(0.10)
                    ctrl_state['mode'] = 'follow'
                    ctrl_state['trajectory_state'] = {
                        'trajectory_id': tid, 'active': False, 'completed': False,
                        'elapsed_ms': 40, 'total_ms': total_ms,
                    }
                    ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
                threading.Thread(target=_run, daemon=True).start()
            elif mode_kind == 'jtc_abort_broadcast_stop':
                def _run():
                    ctrl_state['mode'] = 'trajectory'
                    ctrl_state['reject'] = ''
                    ctrl_state['reason'] = 'JTC goal 已受理'
                    ctrl_state['trajectory_state'] = {
                        'trajectory_id': tid, 'active': True, 'completed': False,
                        'elapsed_ms': 20, 'total_ms': total_ms,
                    }
                    ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
                    time.sleep(0.05)
                    # Simulate worst-case DDS race: /control/stop arrives BEFORE /control/status carrying JTC error.
                    arbiter._stop_pub.publish(Empty())
                    time.sleep(0.015)
                    jtc_err = 'JTC 中止/失败 -5: Aborted due to goal_time_tolerance exceeding by 1.003499 seconds'
                    ctrl_state['mode'] = 'stopping'
                    ctrl_state['reason'] = jtc_err
                    ctrl_state['reject'] = jtc_err
                    ctrl_state['stop_policy_request_id'] = int(ctrl_state.get('stop_policy_request_id', 0)) + 1
                    ctrl_state['stop_reason'] = jtc_err
                    ctrl_state['stop_explicit'] = False
                    ctrl_state['trajectory_state'] = {
                        'trajectory_id': tid, 'active': False, 'completed': False,
                        'elapsed_ms': 20, 'total_ms': total_ms,
                    }
                    ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
                threading.Thread(target=_run, daemon=True).start()
            elif mode_kind == 'external_estop':
                def _run():
                    ctrl_state['mode'] = 'trajectory'
                    # Simulate an unrelated mid-trajectory reject BEFORE external /control/stop arrives,
                    # and fast transition to 'stopped' ('控制器及旧 JTC goal 已确认停止').
                    ctrl_state['reject'] = '不相关的并发输入拒绝'
                    ctrl_state['reason'] = 'JTC goal 已受理'
                    ctrl_state['trajectory_state'] = {
                        'trajectory_id': tid, 'active': True, 'completed': False,
                        'elapsed_ms': 20, 'total_ms': total_ms,
                    }
                    ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
                    time.sleep(0.05)
                    arbiter._stop_pub.publish(Empty())
                    time.sleep(0.01)
                    ctrl_state['mode'] = 'stopped'
                    ctrl_state['reason'] = '控制器及旧 JTC goal 已确认停止'
                    ctrl_state['reject'] = ''
                    ctrl_state['stop_policy_request_id'] = int(ctrl_state.get('stop_policy_request_id', 0)) + 1
                    ctrl_state['stop_reason'] = ''
                    ctrl_state['stop_explicit'] = True
                    ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
                threading.Thread(target=_run, daemon=True).start()

        # Replace initial auto-complete callback with scenario-driven handler
        harness.destroy_subscription(traj_sub)
        traj_sub = harness.create_subscription(JointTrajectory, '/control/trajectory', _on_traj_follow_scenarios, 10)

        # 8a) Pre-existing follow (enable-hold) -> delayed switch -> completes cleanly
        ctrl_state['mode'] = 'follow'
        ctrl_state['reject'] = ''
        ctrl_state['trajectory_state'] = {
            'trajectory_id': 0, 'active': False, 'completed': False, 'elapsed_ms': 0, 'total_ms': 0,
        }
        ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
        time.sleep(0.10)
        r_from_follow = _send_and_wait(PlayAction.Goal(
            kind='action', action_name='wave.json', model='demo', source='ros', confirm_unprotected=True,
        ))
        assert r_from_follow.ok is True and r_from_follow.final_phase == 'done'

        # 8b) Rejected while in follow -> reports real reject reason, NOT preempted_external
        traj_behavior[0] = 'reject_while_follow'
        ctrl_state['mode'] = 'follow'
        ctrl_state['reject'] = ''
        ctrl_state['trajectory_state'] = {
            'trajectory_id': 0, 'active': False, 'completed': False, 'elapsed_ms': 0, 'total_ms': 0,
        }
        ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
        time.sleep(0.10)
        r_rej_follow = _send_and_wait(PlayAction.Goal(
            kind='action', action_name='wave.json', model='demo', source='ros', confirm_unprotected=True,
        ))
        assert r_rej_follow.ok is False and r_rej_follow.error_code == 'failed'
        assert '关节速度超限' in r_rej_follow.error_message

        # 8c) Genuine external follow preemption AFTER trajectory started -> preempted_external
        traj_behavior[0] = 'preempt_after_start'
        ctrl_state['mode'] = 'follow'
        ctrl_state['reject'] = ''
        ctrl_state['trajectory_state'] = {
            'trajectory_id': 0, 'active': False, 'completed': False, 'elapsed_ms': 0, 'total_ms': 0,
        }
        ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
        time.sleep(0.10)
        r_preempt = _send_and_wait(PlayAction.Goal(
            kind='action', action_name='wave.json', model='demo', source='ros', confirm_unprotected=True,
        ))
        assert r_preempt.ok is False and r_preempt.error_code == 'preempted_external'

        # 8d) JTC abort triggers workbench_control._stop(broadcast=True): must surface real JTC error even if /control/stop arrives first
        traj_behavior[0] = 'jtc_abort_broadcast_stop'
        ctrl_state['mode'] = 'stopped'
        ctrl_state['reject'] = ''
        ctrl_state['reason'] = '等待新目标'
        ctrl_state['trajectory_state'] = {
            'trajectory_id': 0, 'active': False, 'completed': False, 'elapsed_ms': 0, 'total_ms': 0,
        }
        ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
        time.sleep(0.08)
        r_jtc_abort = _send_and_wait(PlayAction.Goal(
            kind='action', action_name='wave.json', model='demo', source='ros', confirm_unprotected=True,
        ))
        assert r_jtc_abort.ok is False and r_jtc_abort.error_code == 'stopped'
        assert 'JTC 中止/失败 -5' in r_jtc_abort.error_message

        # 8e) Genuine external /control/stop with generic '显式停止' still reports '/control/stop'
        traj_behavior[0] = 'external_estop'
        ctrl_state['mode'] = 'stopped'
        ctrl_state['reject'] = ''
        ctrl_state['reason'] = '等待新目标'
        ctrl_state['trajectory_state'] = {
            'trajectory_id': 0, 'active': False, 'completed': False, 'elapsed_ms': 0, 'total_ms': 0,
        }
        ctrl_pub.publish(String(data=json.dumps(ctrl_state)))
        time.sleep(0.08)
        r_estop = _send_and_wait(PlayAction.Goal(
            kind='action', action_name='wave.json', model='demo', source='ros', confirm_unprotected=True,
        ))
        assert r_estop.ok is False and r_estop.error_code == 'stopped'
        assert '/control/stop' in r_estop.error_message
    finally:
        stop_ev.set()
        pub_thread.join(timeout=2.0)
        spin_thread.join(timeout=2.0)
        player.shutdown()
        executor.shutdown()
        harness.destroy_node()
        player.destroy_node()
        arbiter.destroy_node()
        ctx.try_shutdown()
