"""公开转换接口及隔离 ROS 图；不启动 Agent、设备或运行服务。"""
import copy
import json
import math
from pathlib import Path
import sys
import threading
import time
from types import MethodType, SimpleNamespace

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from firmware_msgs.msg import MotorState, MotorSystemState
from firmware_msgs.srv import SubmitPolicy
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, Int32, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from motor_hardware_interface import workbench_control as wc

NOW = 10_000_000_000


@pytest.fixture
def files(tmp_path):
    driver = tmp_path / 'motors.yaml'
    driver.write_text('motor_hardware:\n  motors:\n    a: {id: 8}\n    b: {id: 9}\n'
                      '    c: {id: 10, joint: elbow}\n')
    (tmp_path / 'transmissions.yaml').write_text(
        'transmissions:\n  wrist:\n'
        '    plugin: transmission_interface/DifferentialTransmission\n'
        '    actuators: [a, b]\n    joints: [yaw, pitch]\n')
    urdf = tmp_path / 'test.urdf'
    urdf.write_text('<robot name="test"><link name="base"/>' + ''.join(
        f'<link name="{name}_link"/><joint name="{name}" type="revolute">'
        f'<parent link="base"/><child link="{name}_link"/>'
        '<limit lower="-1" upper="1" velocity="2" effort="10"/></joint>'
        for name in ('yaw', 'pitch', 'elbow')) + '</robot>')
    return str(driver), str(urdf)


def configure_coupled_limits(files):
    driver = Path(files[0])
    limits = {
        'joint_limits': {'yaw': [-1., 1.], 'pitch': [-1., 1.]},
        'coupled_limits': {'wrist': {
            'joints': ['yaw', 'pitch'], 'lower': [-1., -1.], 'step': .5,
            'valid_rows': ['00100', '01110', '11111', '01110', '00100'],
        }},
    }
    (driver.parent / 'coupled.yaml').write_text(yaml.safe_dump(limits))
    config = yaml.safe_load(driver.read_text())
    config['motor_hardware']['coupled_limits_file'] = 'coupled.yaml'
    driver.write_text(yaml.safe_dump(config))


def add_second_coupled_group(files):
    driver = Path(files[0])
    config = yaml.safe_load(driver.read_text())
    config['motor_hardware']['motors']['d'] = {'id': 11, 'joint': 'other'}
    driver.write_text(yaml.safe_dump(config))
    urdf = Path(files[1])
    urdf.write_text(urdf.read_text().replace('</robot>',
        '<link name="other_link"/><joint name="other" type="revolute">'
        '<parent link="base"/><child link="other_link"/>'
        '<limit lower="-1" upper="1" velocity="2" effort="10"/></joint></robot>'))
    path = driver.parent / 'coupled.yaml'
    config = yaml.safe_load(path.read_text())
    config['joint_limits'].update(elbow=[-1., 1.], other=[-1., 1.])
    config['coupled_limits']['second'] = {
        **config['coupled_limits']['wrist'], 'joints': ['elbow', 'other']}
    path.write_text(yaml.safe_dump(config))


@pytest.fixture
def coupled_files(files):
    configure_coupled_limits(files)
    return files


def test_coupled_limits_follow_pose_and_reject_invalid_combined_target(coupled_files):
    model = wc.WorkbenchModel(*coupled_files)
    positions = {'yaw': 0., 'pitch': 0., 'elbow': .3}
    assert model.active_limits(positions)['pitch'] == (-1., 1.)
    assert model.active_limits(positions | {'yaw': .5})['pitch'] == (-.5, .5)
    assert model.active_limits(positions | {'yaw': 1.})['pitch'] == (0., 0.)
    measured = model.feedback(feedback(), NOW)
    target = JointState(name=['yaw', 'pitch'], position=[.5, 0.])
    target.header.stamp = feedback().header.stamp
    result = model.joint_target(target, measured, NOW)
    assert list(result.position) == [.5, 0., .3]
    target.position = [.5, .6]
    clamped = model.joint_target(target, measured, NOW)
    assert list(clamped.position) == [.5, .5, .3]
    assert '耦合关节已投影至可行域' in model.last_clamp_notice
    traj_clamped = model.joint_trajectory(JointTrajectory(joint_names=['yaw', 'pitch'], points=[
        JointTrajectoryPoint(positions=[.5, .6], time_from_start=wc.Duration(sec=1)),
    ]), measured, NOW)
    assert list(traj_clamped.points[-1].positions) == [.5, .5, .3]
    assert '耦合关节已投影至可行域' in model.last_clamp_notice


def test_coupled_limits_invalid_feedback_does_not_return_static_bounds(coupled_files):
    model = wc.WorkbenchModel(*coupled_files)
    for yaw in (1.1, float('nan'), float('inf')):
        with pytest.raises(ValueError):
            model.active_limits({'yaw': yaw, 'pitch': 0., 'elbow': .3})


def test_joint_trajectory_rejects_coupled_interpolation_outside_valid_endpoints(coupled_files):
    model = wc.WorkbenchModel(*coupled_files)
    state = feedback()
    state.position = [.5, .5, .3]
    state.velocity = [.4, .4, 0.]
    measured = model.feedback(state, NOW)
    message = JointTrajectory(joint_names=['yaw', 'pitch'], points=[
        JointTrajectoryPoint(positions=[.5, .5], velocities=[-.4, -.4],
                             time_from_start=wc.Duration(sec=1)),
    ])
    with pytest.raises(ValueError, match='插值.*组合超出'):
        model.joint_trajectory(message, measured, NOW)


@pytest.mark.parametrize('linear', [False, True])
def test_joint_trajectory_accepts_valid_coupled_path_with_invalid_bounding_corner(coupled_files, linear):
    model = wc.WorkbenchModel(*coupled_files)
    model.workspace.groups['wrist'][3][1, 3] = False
    state = feedback()
    state.position = [-.5, -.5, .3]
    state.velocity = [0., 0., 0.]
    message = JointTrajectory(joint_names=['yaw', 'pitch'], points=[
        JointTrajectoryPoint(positions=[.5, .5], velocities=[0., 0.],
                             time_from_start=wc.Duration(sec=2)),
    ])
    result = model.joint_trajectory(message, model.feedback(state, NOW), NOW, linear=linear)
    assert list(result.points[-1].positions) == [.5, .5, .3]


@pytest.mark.parametrize('linear', [False, True])
def test_joint_trajectory_projects_coupled_path_crossing_invalid_grid(coupled_files, linear):
    model = wc.WorkbenchModel(*coupled_files)
    model.workspace.groups['wrist'][3][2, 2] = False
    state = feedback()
    state.position = [-.5, -.5, .3]
    state.velocity = [0., 0., 0.]
    message = JointTrajectory(joint_names=['yaw', 'pitch'], points=[
        JointTrajectoryPoint(positions=[.5, .5], velocities=[0., 0.],
                             time_from_start=wc.Duration(sec=2)),
    ])
    result = model.joint_trajectory(message, model.feedback(state, NOW), NOW, linear=linear)
    model.workspace.validate({'yaw': result.points[-1].positions[0], 'pitch': result.points[-1].positions[1]})
    assert '耦合关节已投影至可行域' in model.last_clamp_notice


def test_joint_trajectory_holds_invalid_coupled_group_while_other_joint_moves(coupled_files):
    model = wc.WorkbenchModel(*coupled_files)
    state = feedback()
    state.position = [.7, .7, .3]
    state.velocity = [0., 0., 0.]
    message = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[.4], velocities=[0.],
                             time_from_start=wc.Duration(sec=1)),
    ])
    result = model.joint_trajectory(message, model.feedback(state, NOW), NOW)
    assert list(result.points[-1].positions) == [.7, .7, .4]


def test_coupled_feedback_normalizes_wire_rounding_without_relaxing_targets(coupled_files):
    model = wc.WorkbenchModel(*coupled_files)
    message = feedback()
    message.position = [.5 + model.position_tolerance['yaw'] / 2, .5, .3]
    measured = model.feedback(message, NOW)
    assert measured['yaw'].position == .5
    assert model.active_limits({name: axis.position for name, axis in measured.items()})['pitch'] == (-.5, .5)
    target = JointState(name=['elbow'], position=[.4], header=message.header)
    assert list(model.joint_target(target, measured, NOW).position) == [.5, .5, .4]
    target = JointState(name=['yaw'], position=[message.position[0]], header=message.header)
    projected = model.joint_target(target, measured, NOW)
    assert list(projected.position) == [.5, .5, .3]
    assert '耦合关节已投影至可行域' in model.last_clamp_notice
    message.position[0] = .5 + 10 * model.position_tolerance['yaw']
    measured = model.feedback(message, NOW)
    with pytest.raises(ValueError, match='组合超出'):
        model.active_limits({name: axis.position for name, axis in measured.items()})


def test_custom_limits_override_cad_coupled_workspace_for_that_group(coupled_files):
    add_second_coupled_group(coupled_files)
    model = wc.WorkbenchModel(*coupled_files)
    assert set(model.dynamic_joint_names) == {'yaw', 'pitch', 'elbow', 'other'}
    model.limits['yaw'] = (-0.8, 0.8, *model.limits['yaw'][2:])
    model.limits['pitch'] = (-0.8, 0.8, *model.limits['pitch'][2:])
    assert model.dynamic_joint_names == ['elbow', 'other']
    positions = {'yaw': 0.5, 'pitch': 0.6, 'elbow': 0.0, 'other': 0.0}
    active = model.active_limits(positions)
    assert active['yaw'] == (-0.8, 0.8)
    assert active['pitch'] == (-0.8, 0.8)
    assert active['other'] == (-1.0, 1.0)
    message = JointState(name=['yaw', 'pitch', 'elbow', 'other'],
                         position=[0.5, 0.6, 0.0, 0.0], velocity=[0.] * 4, effort=[0.] * 4)
    message.header.stamp.sec = 10
    measured = model.feedback(message, NOW)
    target = JointState(name=['yaw', 'pitch'], position=[0.6, 0.7], header=message.header)
    result = model.joint_target(target, measured, NOW)
    assert list(result.position) == [0.6, 0.7, 0.0, 0.0]
    assert '耦合关节已投影' not in model.last_clamp_notice
    clamped = model.joint_target(JointState(name=['yaw'], position=[0.9], header=message.header), measured, NOW)
    assert list(clamped.position) == [0.8, 0.6, 0.0, 0.0]
    traj = model.joint_trajectory(JointTrajectory(joint_names=['yaw', 'pitch'], points=[
        JointTrajectoryPoint(positions=[0.6, 0.7], time_from_start=wc.Duration(sec=1)),
    ]), measured, NOW)
    assert list(traj.points[-1].positions) == [0.6, 0.7, 0.0, 0.0]
    with pytest.raises(ValueError, match='组合超出'):
        model.active_limits({'yaw': 0.5, 'pitch': 0.6, 'elbow': 0.7, 'other': 0.7})


def test_invalid_coupled_group_can_hold_while_another_group_moves(coupled_files):
    add_second_coupled_group(coupled_files)
    model = wc.WorkbenchModel(*coupled_files)
    message = JointState(name=['yaw', 'pitch', 'elbow', 'other'],
                         position=[.7, .7, 0., 0.], velocity=[0.] * 4, effort=[0.] * 4)
    message.header.stamp.sec = 10
    measured = model.feedback(message, NOW)
    target = JointState(name=['elbow'], position=[.3], header=message.header)
    result = model.joint_target(target, measured, NOW)
    output = dict(zip(result.name, result.position))
    assert output == {'yaw': .7, 'pitch': .7, 'elbow': .3, 'other': 0.}
    target = JointState(name=['yaw'], position=[.8], header=message.header)
    with pytest.raises(ValueError, match='组合超出'):
        model.joint_target(target, measured, NOW)


def test_follow_build_preserves_commanded_set_when_uncommanded_coupled_group_sags(coupled_files):
    model = wc.WorkbenchModel(*coupled_files)
    # Uncommanded coupled group sagged slightly past box limit (within HOLD_COMPLIANCE_RAD)
    # and sits in an invalid coupled cell (.7, .7).
    message = JointState(name=['yaw', 'pitch', 'elbow'],
                         position=[.7, 1.0 + wc.HOLD_COMPLIANCE_RAD / 2, 0.],
                         velocity=[0.] * 3, effort=[0.] * 3)
    message.header.stamp.sec = 10
    measured = model.feedback(message, NOW)
    first = model.joint_target(
        JointState(name=['elbow'], position=[.3], header=message.header),
        measured, NOW, {}, commanded={'elbow'})
    # Simulating _build_follow() re-evaluating the full 37-joint _pending_follow message:
    rebuilt = model.joint_target(first, measured, NOW, commanded={'elbow'})
    output = dict(zip(rebuilt.name, rebuilt.position))
    assert output['elbow'] == pytest.approx(.3)
    assert output['pitch'] == pytest.approx(1.0)
    with pytest.raises(ValueError, match='组合超出'):
        model.joint_target(
            JointState(name=['yaw'], position=[.8], header=message.header),
            measured, NOW, commanded={'elbow', 'yaw'})


def test_invalid_coupled_group_does_not_clear_other_dynamic_ranges(coupled_files):
    add_second_coupled_group(coupled_files)
    model = wc.WorkbenchModel(*coupled_files)
    measured = {name: wc.Axis(position) for name, position in
                {'yaw': .7, 'pitch': .7, 'elbow': 0., 'other': 0.}.items()}
    messages = []
    gateway = SimpleNamespace(
        mapping=model, _measured=lambda: measured, _follow_targets={},
        model_name='test', _mode='stopped', _reason='', _reject='', _gravity_enabled=False,
        _effort_gain=0., _active=[], _controllers_ready=True, _runs=[], _stop_policy_id=0,
        _last_trajectory_state=wc.TrajectoryStateSnapshot(),
        config_file=coupled_files[0], get_fully_qualified_name=lambda: '/workbench_control',
        _status_pub=SimpleNamespace(publish=lambda _: None),
        _transmission_pub=SimpleNamespace(publish=lambda message: messages.append(json.loads(message.data))),
    )
    wc.WorkbenchControl._publish_status(gateway)
    status = messages[-1]
    assert status['joint_limits']['yaw'] == {'lower': None, 'upper': None}
    assert status['joint_limits']['elbow'] == {'lower': -1., 'upper': 1.}
    assert set(status['joint_limit_errors']) == {'yaw', 'pitch'}


@pytest.mark.parametrize('fresh', [True, False])
def test_published_status_json_contract_including_unknown_gravity_and_null_limits(coupled_files, fresh):
    model = wc.WorkbenchModel(*coupled_files)
    model.limits['elbow'] = (math.nan, math.nan, *model.limits['elbow'][2:])
    messages = [[], []]

    def measured():
        if not fresh:
            raise ValueError('反馈过期')
        return {name: wc.Axis(position) for name, position in
                {'yaw': 0., 'pitch': 0., 'elbow': .3}.items()}

    gateway = SimpleNamespace(
        mapping=model, _measured=measured, _follow_targets={}, model_name='test',
        _mode='stopped', _reason='', _reject='', _gravity_enabled=None, _effort_gain=None,
        _active=[], _controllers_ready=False, _runs=[], _stop_policy_id=0,
        _last_trajectory_state=wc.TrajectoryStateSnapshot(),
        config_file=coupled_files[0], get_fully_qualified_name=lambda: '/workbench_control',
        _status_pub=SimpleNamespace(publish=lambda message: messages[0].append(message.data)),
        _transmission_pub=SimpleNamespace(publish=lambda message: messages[1].append(message.data)),
    )
    wc.WorkbenchControl._publish_status(gateway)
    command, transmission = [json.loads(values[-1], parse_constant=lambda value:
        pytest.fail(f'JSON 不应包含非有限常量 {value}')) for values in messages]
    for snapshot in (command, transmission):
        assert snapshot['model'] == 'test'
        assert snapshot['joint_names'] and len(set(snapshot['joint_names'])) == len(snapshot['joint_names'])
        assert all(isinstance(name, str) and name for name in snapshot['joint_names'])
        assert snapshot['feedback_fresh'] is fresh
        assert snapshot['controllers_ready'] is False
        assert snapshot['active_controllers'] == []
        assert snapshot['gravity_enabled'] is None and snapshot['effort_gain'] is None
        assert snapshot['output_topic'] == '/motor/command'
        assert snapshot['trajectory_output_topic'] == wc.ACTION
    assert transmission['trajectory_enabled'] is True
    assert transmission['joint_velocity_limits'] == {'yaw': 2., 'pitch': 2., 'elbow': 2.}
    assert set(transmission['dynamic_joint_names']) <= set(transmission['joint_names'])
    for group in transmission['control_groups']:
        assert isinstance(group['name'], str) and group['name']
        assert group['joints'] and all(name in transmission['joint_names'] for name in group['joints'])
        assert group['motors'] and all(type(motor['id']) is int for motor in group['motors'])
    assert transmission['joint_limits']['elbow'] == {'lower': None, 'upper': None}
    if not fresh:
        assert transmission['joint_limits']['yaw'] == {'lower': None, 'upper': None}
        assert transmission['joint_limit_errors']['yaw'] == '反馈过期'
    assert all(isinstance(error, str) for error in transmission['joint_limit_errors'].values())


def feedback(stamp=NOW):
    msg = JointState(name=['yaw', 'pitch', 'elbow'], position=[.2, .1, .3],
                     velocity=[0., 0., 0.], effort=[0., 0., 0.])
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    return msg


def trajectory(position=.4):
    return JointTrajectory(joint_names=['yaw'], points=[JointTrajectoryPoint(
        positions=[position], time_from_start=wc.Duration(sec=1))])


@pytest.mark.parametrize('change', ['stale', 'future', 'nan', 'partial', 'duplicate', 'zero'])
def test_feedback_fails_closed(files, change):
    model = wc.WorkbenchModel(*files)
    msg = feedback()
    if change == 'stale':
        msg.header.stamp.sec -= 1
    elif change == 'future':
        msg.header.stamp.sec += 1
    elif change == 'nan':
        msg.position[0] = math.nan
    elif change == 'partial':
        msg.name.pop(); msg.position.pop(); msg.velocity.pop(); msg.effort.pop()
    elif change == 'duplicate':
        msg.name[1] = 'yaw'
    else:
        msg.header.stamp.sec = 0
    with pytest.raises(ValueError):
        model.feedback(msg, NOW)


def test_joint_trajectory_fills_every_joint_from_measurement(files):
    model = wc.WorkbenchModel(*files)
    result = model.joint_trajectory(trajectory(), model.feedback(feedback(), NOW), NOW)
    assert result.joint_names == model.joint_names
    assert result.points[0].positions == pytest.approx([.4, .1, .3])
    assert list(result.points[0].velocities) == [0., 0., 0.]
    assert not result.points[0].effort


@pytest.mark.parametrize('frame_id,expected', [
    ('', 8), ('world', 8), ('workbench-trajectory/90123', 90123),
])
def test_joint_trajectory_preserves_client_playback_identity(frame_id, expected):
    submitted, rejected = [], []
    node = SimpleNamespace(
        _id=7, _input_floor_ns=0, _runs=[],
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=NOW)),
        mapping=SimpleNamespace(ids={'a': 8, 'b': 9}),
        _state=wc.WorkbenchControl._state,
        _submit=lambda *args, **kwargs: submitted.append(args),
        _reject_input=lambda *args: rejected.append(args))
    node._state = MethodType(wc.WorkbenchControl._state, node)
    message = JointTrajectory(joint_names=['yaw'], points=[JointTrajectoryPoint(positions=[.1])])
    message.header.stamp.sec = 10
    message.header.frame_id = frame_id
    wc.WorkbenchControl._on_joint_trajectory(node, message)
    assert not rejected
    assert submitted[0][2].trajectory_id == expected


@pytest.mark.parametrize('value', ['', '0', '-1', '1.5', '4294967296', 'bad'])
def test_joint_trajectory_rejects_invalid_client_identity(value):
    rejected = []
    node = SimpleNamespace(_id=7, _runs=[],
        _reject_input=lambda *args: rejected.append(args))
    message = JointTrajectory(joint_names=['yaw'], points=[JointTrajectoryPoint(positions=[.1])])
    message.header.frame_id = 'workbench-trajectory/' + value
    wc.WorkbenchControl._on_joint_trajectory(node, message)
    assert rejected


def test_zero_time_point_normalizes_quantization_error_to_measured_state(files):
    model = wc.WorkbenchModel(*files)
    state = feedback()
    state.velocity[0] = .01
    message = trajectory()
    message.points.insert(0, JointTrajectoryPoint(positions=[.2002]))
    result = model.joint_trajectory(message, model.feedback(state, NOW), NOW)
    assert list(result.points[0].positions) == pytest.approx(state.position)
    assert list(result.points[0].velocities) == pytest.approx(state.velocity)
    message.points[0].positions = [.202]
    with pytest.raises(ValueError):
        model.joint_trajectory(message, model.feedback(state, NOW), NOW)
    state.position[0] = .9999
    message.points[0].positions = [1.0001]
    normalized = model.joint_trajectory(message, model.feedback(state, NOW), NOW)
    assert list(normalized.points[0].positions) == pytest.approx(state.position)


@pytest.mark.parametrize('change', ['shape', 'duplicate', 'unknown', 'time',
                                  'effort', 'nan', 'acceleration'])
def test_joint_trajectory_rejects_invalid_or_unsupported_data(files, change):
    model = wc.WorkbenchModel(*files)
    msg = trajectory()
    point = msg.points[0]
    if change == 'shape':
        point.velocities = [0., 0.]
    elif change == 'duplicate':
        msg.joint_names = ['yaw', 'yaw']; point.positions = [.4, .4]
    elif change == 'unknown':
        msg.joint_names = ['other']
    elif change == 'time':
        point.time_from_start.sec = -1
    elif change == 'effort':
        point.effort = [.1]
    elif change == 'nan':
        point.positions = [math.nan]
    else:
        point.accelerations = [1.]
    with pytest.raises(ValueError):
        model.joint_trajectory(msg, model.feedback(feedback(), NOW), NOW)


def test_invalid_urdf_or_mapping_fails_closed(files):
    driver, urdf = files
    text = Path(urdf).read_text()
    for bad in (text.replace('effort="10"', 'effort="nan"'),
                text.replace('name="yaw"', 'name="missing"')):
        Path(urdf).write_text(bad)
        with pytest.raises(ValueError):
            wc.WorkbenchModel(driver, urdf)
    Path(urdf).write_text(text)
    Path(driver).write_text(Path(driver).read_text().replace('id: 9', 'id: 8'))
    with pytest.raises(ValueError):
        wc.WorkbenchModel(driver, urdf)


def wait_for(predicate, seconds=4.):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.01)
    return bool(predicate())


def cancel_race():
    cancel, result = Future(), Future()
    run = wc.Run(wc.TrajectoryStateSnapshot(active=True), 1,
                 handle=SimpleNamespace(status=GoalStatus.STATUS_EXECUTING,
                                        cancel_goal_async=lambda: cancel))
    run.result_future = result
    errors, continued = [], []
    gateway = SimpleNamespace(_epoch=2, _runs=[run], _waits=[], _stopping=False,
                              _assembly=wc.TrajectoryAssembly(), _locked=lambda fn: fn,
                              mapping=SimpleNamespace(dynamic_joint_names=[]),
                              _fail=errors.append, _stop_error=errors.append)
    for method in ('_watch', '_cancel_one', '_cancel_handles', '_tick', '_goal_error'):
        setattr(gateway, method, MethodType(getattr(wc.WorkbenchControl, method), gateway))
    gateway._cancel_handles(2, lambda: continued.append(True))
    return gateway, cancel, result, errors, continued


@pytest.mark.parametrize('return_code', [CancelGoal.Response.ERROR_NONE,
    CancelGoal.Response.ERROR_REJECTED, CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID,
    CancelGoal.Response.ERROR_GOAL_TERMINATED])
def test_cancel_empty_ack_waits_for_terminal_result_with_stale_local_status(return_code):
    gateway, cancel, result, errors, continued = cancel_race()
    cancel.set_result(CancelGoal.Response(return_code=return_code))
    assert not errors and not continued
    result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
    assert continued == [True] and not errors
    assert gateway._runs[0].handle.status == GoalStatus.STATUS_EXECUTING


def test_cancel_without_ack_or_terminal_result_still_times_out(monkeypatch):
    monkeypatch.setattr(wc, 'RPC_TIMEOUT', .1)
    monkeypatch.setattr(wc.time, 'monotonic', lambda: 1.)
    gateway, cancel, result, errors, continued = cancel_race()
    cancel.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_REJECTED))
    assert not errors and not continued
    monkeypatch.setattr(wc.time, 'monotonic', lambda: 1.2)
    gateway._tick()
    assert len(errors) == 1 and '超时' in errors[0]
    result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
    assert not continued


def test_cancel_late_terminal_cannot_continue_superseded_epoch():
    gateway, cancel, result, errors, continued = cancel_race()
    cancel.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_GOAL_TERMINATED))
    assert not errors
    gateway._epoch += 1
    result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
    assert not continued and not errors


@pytest.mark.parametrize('status', [None, GoalStatus.STATUS_EXECUTING])
def test_cancel_empty_ack_requires_a_valid_terminal_result(status):
    _, cancel, result, errors, continued = cancel_race()
    cancel.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_REJECTED))
    result.set_result(None if status is None else SimpleNamespace(status=status))
    assert not continued and len(errors) == 1 and '终态未确认' in errors[0]


@pytest.mark.parametrize('phase', ['rpc', 'terminal'])
@pytest.mark.parametrize('stopping', [False, True])
def test_cancel_timeout_after_old_result_still_fails_current_transition(monkeypatch, phase, stopping):
    monkeypatch.setattr(wc, 'RPC_TIMEOUT', .1)
    monkeypatch.setattr(wc.time, 'monotonic', lambda: 1.)
    gateway, cancel, _, errors, continued = cancel_race()
    gateway._stopping, gateway._stop_deadline, gateway._mode = stopping, 100., 'switching'
    gateway._stop_error = lambda reason: errors.append('stop:' + reason)
    gateway._fail = lambda reason: errors.append('fail:' + reason)
    if phase == 'terminal':
        cancel.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_GOAL_TERMINATED))
    # 原结果回调先清理旧 run，取消等待回调尚未得到执行机会。
    gateway._runs[:] = [wc.Run(wc.TrajectoryStateSnapshot(), gateway._epoch)]
    monkeypatch.setattr(wc.time, 'monotonic', lambda: 1.2)
    gateway._tick()
    assert len(errors) == 1 and errors[0].startswith('stop:' if stopping else 'fail:')
    assert not continued


class FakeControl(Node):
    def __init__(self, context):
        super().__init__('test_workbench_peer', context=context)
        self.names = []
        self.states = {name: 'inactive' for name in
                       ['trajectory_controller', 'gravity_controller', 'follow_controller']}
        self.switches, self.commands, self.goals = [], [], []
        self.follow_targets = []
        self.target_pub = self.create_publisher(JointState, '/control/joint_target', 1)
        self.create_subscription(JointState, '/host_control/follow_controller/target', self.follow_targets.append, 1)
        self.diagnostics_pub = self.create_publisher(
            DiagnosticArray, '/host_control/follow_controller/diagnostics', 10)
        self.canceled_goals = []
        self.canceling_goals = []
        self.goal_gate = threading.Event()
        self.goal_gate.set()
        self.cancel_terminal_gate = threading.Event()
        self.cancel_terminal_gate.set()
        self.status, self.receipts, self.joints, self.transmissions = [], [], [], []
        self.policies = []
        self.hardware_stops = []
        self.switch_delay = 0.
        self.switch_ok = True
        self.goal_delay = 0.
        self.goal_accept = True
        self.outcome = None
        self.bad_interfaces = False
        group = ReentrantCallbackGroup()
        self.create_service(ListControllers, '/host_control/controller_manager/list_controllers',
                            self.list_controllers, callback_group=group)
        self.create_service(SwitchController, '/host_control/controller_manager/switch_controller',
                            self.switch, callback_group=group)
        self.create_service(GetParameters, '/host_control/gravity_controller/get_parameters',
                            self.parameters, callback_group=group)
        self.server = ActionServer(self, FollowJointTrajectory,
            '/host_control/trajectory_controller/follow_joint_trajectory', self.execute,
            goal_callback=self.goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)
        self.state_pub = self.create_publisher(JointState, '/host_control/joint_states', 10)
        self.trajectory_pub = self.create_publisher(JointTrajectory, '/control/trajectory', 10)
        self.stop_pub = self.create_publisher(Empty, '/control/stop', 10)
        self.count_pub = self.create_publisher(Int32, '/client_count',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        def on_status(msg):
            data = json.loads(msg.data)
            self.status.append(data)
            if 'trajectory_state' in data:
                self.receipts.append(SimpleNamespace(**data['trajectory_state']))
        self.create_subscription(String, '/control/status', on_status, 10)
        self.create_subscription(String, '/robot_transmission/status',
                                 lambda msg: self.transmissions.append(json.loads(msg.data)), 10)
        self.create_subscription(JointState, '/joint_states', self.joints.append, 10)
        self.create_subscription(Empty, '/control/stop', self.hardware_stops.append, 10)
        self.publish_feedback = True
        self.limit_requests = []
        self.limits_ok = True
        self.limits_delay = 0.
        self.gravity_enabled = False
        self.effort_gain = .75
        self.gravity_param_requests = []
        self.policy_requests = []
        self.call_log = []
        self.policy_accept = True
        self.policy_reject_count = 0
        self.policy_reject_reason = 'rejected'
        self.publish_motor_state = False
        self.enabled_motor_ids = {8, 9, 10}
        self.create_service(SetParametersAtomically,
            '/micro_ros_system_micro_ros_system/set_parameters_atomically',
            self.set_hardware_limits, callback_group=group)
        self.create_service(SetParametersAtomically,
            '/host_control/gravity_controller/set_parameters_atomically',
            self.set_gravity_parameters, callback_group=group)
        self.create_service(SubmitPolicy, '/motor/submit_policy',
            self.submit_policy, callback_group=group)
        self.motor_state_pub = self.create_publisher(MotorSystemState, '/motor/state', 10)
        self.create_timer(.02, self.publish_state)

    def set_hardware_limits(self, request, response):
        self.limit_requests.append(copy.deepcopy(request))
        time.sleep(self.limits_delay)
        response.result = SetParametersResult(successful=self.limits_ok,
            reason='' if self.limits_ok else '硬件限位更新被拒绝')
        return response

    def set_gravity_parameters(self, request, response):
        self.gravity_param_requests.append(copy.deepcopy(request))
        for p in request.parameters:
            if p.name == 'enabled':
                self.gravity_enabled = p.value.bool_value
            elif p.name == 'effort_gain':
                self.effort_gain = p.value.double_value
        response.result = SetParametersResult(successful=True)
        return response

    def submit_policy(self, request, response):
        self.policy_requests.append(copy.deepcopy(request))
        self.call_log.append(('policy', {t.motor_id: t.kp for t in request.targets}))
        if self.policy_reject_count > 0:
            self.policy_reject_count -= 1
            response.accepted = False
            response.reason = self.policy_reject_reason
        else:
            response.accepted = self.policy_accept
            response.reason = '' if self.policy_accept else self.policy_reject_reason
        response.session_id = request.session_id
        response.intent_id = 'test:policy'
        response.policy_generation = len(self.policy_requests)
        response.request_id = len(self.policy_requests)
        return response

    def publish_state(self):
        now_msg = self.get_clock().now().to_msg()
        if self.publish_feedback:
            self.state_pub.publish(feedback(self.get_clock().now().nanoseconds))
        if self.publish_motor_state:
            msg = MotorSystemState()
            msg.header.stamp = now_msg
            msg.session_id = 12345
            for mid in (8, 9, 10):
                st = MotorState(
                    motor_id=mid,
                    online=True,
                    control_lifecycle=MotorState.CONTROL_LIFECYCLE_ACTIVE,
                    execution_state=MotorState.EXECUTION_IDLE,
                    policy_enabled=(mid in self.enabled_motor_ids),
                    unified_fault_code=0,
                )
                msg.motors.append(st)
            self.motor_state_pub.publish(msg)

    def list_controllers(self, _, response):
        joints = ['yaw', 'pitch', 'elbow']
        for name, state in self.states.copy().items():
            if name in self.names:
                required = [joints[self.names.index(name)] + '/' + x
                            for x in ('position', 'velocity', 'effort')]
            else:
                required = [j + '/' + x for j in joints for x in
                            (('effort',) if name == 'gravity_controller' else ('position', 'velocity'))]
            if self.bad_interfaces:
                required.pop()
            response.controller.append(ControllerState(name=name, state=state,
                required_command_interfaces=required,
                claimed_interfaces=required if state == 'active' else []))
        return response

    def switch(self, request, response):
        self.switches.append(copy.deepcopy(request))
        self.call_log.append(('switch', list(request.activate_controllers), list(request.deactivate_controllers)))
        delay, self.switch_delay = self.switch_delay, 0.
        time.sleep(delay)
        response.ok = self.switch_ok or not request.activate_controllers
        if response.ok:
            for name in request.deactivate_controllers:
                self.states[name] = 'inactive'
            for name in request.activate_controllers:
                self.states[name] = 'active'
        return response

    def parameters(self, _, response):
        response.values = [ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=self.gravity_enabled),
                           ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=self.effort_gain)]
        return response

    def goal(self, request):
        self.goals.append(copy.deepcopy(request))
        time.sleep(self.goal_delay)
        self.goal_gate.wait(timeout=4.)
        return GoalResponse.ACCEPT if self.goal_accept else GoalResponse.REJECT

    def execute(self, handle):
        while rclpy.ok(context=self.context):
            if handle.is_cancel_requested:
                if not self.cancel_terminal_gate.is_set():
                    self.canceling_goals.append(handle.goal_id)
                    time.sleep(.02)
                    continue
                self.canceled_goals.append(handle.goal_id)
                handle.canceled()
                return FollowJointTrajectory.Result()
            if self.outcome:
                if self.outcome == 'succeeded':
                    handle.succeed()
                    return FollowJointTrajectory.Result(error_code=0)
                handle.abort()
                return FollowJointTrajectory.Result(error_code=-4, error_string='path tolerance')
            handle.publish_feedback(FollowJointTrajectory.Feedback(
                desired=JointTrajectoryPoint(time_from_start=wc.Duration(nanosec=100_000_000))))
            time.sleep(.02)
        return FollowJointTrajectory.Result()


@pytest.fixture
def graph(files, monkeypatch, request):
    monkeypatch.setenv('ROS_DOMAIN_ID', '183')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setattr(wc, 'RPC_TIMEOUT', .4)
    context = Context()
    rclpy.init(context=context)
    peer = FakeControl(context)
    settings = getattr(request, 'param', {})
    if settings.get('coupled_limits'):
        configure_coupled_limits(files)
    if 'client_count' in settings:
        peer.count_pub.publish(Int32(data=settings['client_count']))
    gateway = wc.WorkbenchControl(context=context, parameter_overrides=[
        Parameter('config_file', value=files[0]), Parameter('urdf_file', value=files[1]),
        Parameter('model_name', value='test'),
        Parameter('joint_limits_file', value=settings.get('joint_limits_file', '')),
        Parameter('joint_limits_json', value=settings.get('joint_limits_json', '')),
        Parameter('publish_joint_states', value=settings.get('publish_joint_states', True))])
    executor = MultiThreadedExecutor(num_threads=6, context=context)
    executor.add_node(peer); executor.add_node(gateway)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    assert wait_for(lambda: peer.target_pub.get_subscription_count() == 1
                    and peer.state_pub.get_subscription_count() == 1)
    if settings.get('publish_joint_states', True):
        assert wait_for(lambda: peer.joints)
    else:
        assert wait_for(lambda: peer.status and peer.status[-1]['feedback_fresh'])
    try:
        yield peer, gateway
    finally:
        peer.goal_gate.set()
        peer.cancel_terminal_gate.set()
        peer.outcome = 'aborted'
        executor.shutdown(timeout_sec=3.)
        thread.join(timeout=3.)
        peer.server.destroy()
        gateway._action.destroy()
        gateway.destroy_node(); peer.destroy_node(); context.shutdown()


def send_follow(peer):
    msg = JointState(name=['yaw', 'pitch'], position=[.21, .11])
    msg.header.stamp = peer.get_clock().now().to_msg()
    peer.target_pub.publish(msg)


def send_trajectory(peer, trajectory_id=41):
    msg = trajectory()
    msg.header.stamp = peer.get_clock().now().to_msg()
    msg.header.frame_id = f'workbench-trajectory/{trajectory_id}'
    peer.trajectory_pub.publish(msg)


def stopped(peer):
    return all(state == 'inactive' for state in peer.states.values())


@pytest.mark.parametrize('graph', [{'coupled_limits': True}], indirect=True)
def test_ros_dynamic_limits_update_from_follow_target_and_expire_with_feedback(graph):
    peer, gateway = graph
    assert wait_for(lambda: peer.transmissions and peer.transmissions[-1].get(
        'dynamic_joint_names') == ['yaw', 'pitch'] and peer.transmissions[-1]['feedback_fresh'])
    assert peer.transmissions[-1]['joint_limits']['pitch'] == {'lower': -.5, 'upper': .5}
    message = JointState(name=['yaw', 'pitch'], position=[0., 0.])
    message.header.stamp = peer.get_clock().now().to_msg()
    peer.target_pub.publish(message)
    assert wait_for(lambda: peer.follow_targets)
    assert wait_for(lambda: peer.transmissions[-1]['joint_limits']['pitch']
                    == {'lower': -1., 'upper': 1.}, seconds=.7)
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: peer.transmissions[-1]['mode'] == 'stopped'
                    and peer.transmissions[-1]['joint_limits']['pitch']['upper'] == .5)
    peer.publish_feedback = False
    assert wait_for(lambda: not peer.transmissions[-1]['feedback_fresh'])
    assert peer.transmissions[-1]['joint_limits']['pitch'] == {'lower': None, 'upper': None}
    assert peer.transmissions[-1]['joint_limit_error']
    assert peer.transmissions[-1]['joint_limits']['elbow'] == {'lower': -1., 'upper': 1.}


@pytest.mark.parametrize('graph', [{'coupled_limits': True}], indirect=True)
def test_ros_dynamic_limits_deduplicates_steady_ticks_and_publishes_on_change(graph):
    peer, gateway = graph
    assert wait_for(lambda: peer.transmissions and peer.transmissions[-1].get(
        'dynamic_joint_names') == ['yaw', 'pitch'] and peer.transmissions[-1]['feedback_fresh'])
    baseline_status = len(peer.status)
    baseline_trans = len(peer.transmissions)
    # 稳态下多次 _tick() 不应重复发布相同状态；1 秒周期心跳仍会由 _poll() 发布。
    for _ in range(5):
        gateway._last_dynamic_check = 0.0
        gateway._tick()
    assert len(peer.status) == baseline_status
    assert len(peer.transmissions) == baseline_trans
    # 目标变化导致动态限位改变超过死区后，下一轮 _tick() 立即发布更新。
    message = JointState(name=['yaw', 'pitch'], position=[0., 0.])
    message.header.stamp = peer.get_clock().now().to_msg()
    peer.target_pub.publish(message)
    assert wait_for(lambda: peer.follow_targets)
    assert wait_for(lambda: peer.transmissions[-1]['joint_limits']['pitch']
                    == {'lower': -1., 'upper': 1.}, seconds=.7)


@pytest.mark.parametrize('graph', [{'coupled_limits': True}], indirect=True)
def test_ros_dynamic_limits_can_be_tightened_and_intersect_with_coupled_table(graph):
    peer, gateway = graph
    reply = gateway.set_parameters_atomically([Parameter('joint_limits_json', value=json.dumps({
        'model': 'test', 'joint_limits': {'yaw': {'lower': -0.2, 'upper': 0.3}},
    }))])
    assert reply.successful
    assert peer.limit_requests
    assert wait_for(lambda: peer.transmissions and peer.transmissions[-1].get(
        'configured_joint_limits', {}).get('yaw') == {'lower': -0.2, 'upper': 0.3})
    assert peer.transmissions[-1].get('custom_joint_limit_names') == ['yaw']
    assert peer.transmissions[-1].get('dynamic_joint_names') == []
    assert peer.transmissions[-1]['joint_limits']['pitch'] == {'lower': -1.0, 'upper': 1.0}
    assert not peer.transmissions[-1].get('joint_limit_errors')

    disjoint = gateway.set_parameters_atomically([Parameter('joint_limits_json', value=json.dumps({
        'model': 'test', 'joint_limits': {'pitch': {'lower': 0.6, 'upper': 0.8}},
    }))])
    assert disjoint.successful
    assert wait_for(lambda: peer.transmissions[-1]['joint_limits']['pitch'] == {'lower': 0.6, 'upper': 0.8})
    assert peer.transmissions[-1].get('dynamic_joint_names') == []
    assert not peer.transmissions[-1].get('joint_limit_errors')

    reset = gateway.set_parameters_atomically([Parameter('joint_limits_json', value=json.dumps({
        'model': 'test', 'joint_limits': {},
    }))])
    assert reset.successful
    assert wait_for(lambda: peer.transmissions[-1].get('dynamic_joint_names') == ['yaw', 'pitch']
                    and peer.transmissions[-1]['joint_limits']['pitch'] == {'lower': -0.5, 'upper': 0.5})


@pytest.mark.parametrize('outcome', ['succeeded', 'aborted', 'rejected', 'canceled'])
def test_ros_action_receipts_come_from_jtc(graph, outcome):
    peer, _ = graph
    peer.goal_accept = outcome != 'rejected'
    send_trajectory(peer)
    assert wait_for(lambda: peer.goals)
    assert not peer.goals[0].path_tolerance
    assert not peer.goals[0].goal_tolerance
    assert wc.stamp_ns(peer.goals[0].goal_time_tolerance) == 0
    if outcome == 'rejected':
        assert wait_for(lambda: peer.status and 'reject' in peer.status[-1]
                        and peer.status[-1]['reject'])
    else:
        assert wait_for(lambda: any(s.active for s in peer.receipts))
        assert not any(s.completed for s in peer.receipts)
        if outcome == 'canceled':
            peer.trajectory_pub.publish(JointTrajectory())
        else:
            peer.outcome = outcome
    assert wait_for(lambda: any(s.trajectory_id == 41 and not s.active for s in peer.receipts))
    receipt = [s for s in peer.receipts if s.trajectory_id == 41][-1]
    assert receipt.completed == (outcome == 'succeeded')
    if outcome in ('aborted', 'rejected'):
        assert wait_for(lambda: stopped(peer))
        assert peer.status[-1]['reject']


@pytest.mark.parametrize('outcome', ['succeeded', 'aborted'])
def test_ros_bvh_joint_trajectory_receipts_keep_playback_id(graph, outcome):
    peer, _ = graph
    assert wait_for(lambda: peer.trajectory_pub.get_subscription_count() == 1)
    message = JointTrajectory(joint_names=['yaw', 'pitch'], points=[
        JointTrajectoryPoint(positions=[.21, .11], velocities=[0., 0.],
                             time_from_start=wc.Duration(sec=2))])
    message.header.stamp = peer.get_clock().now().to_msg()
    message.header.frame_id = 'workbench-trajectory/90123'
    peer.trajectory_pub.publish(message)
    assert wait_for(lambda: peer.goals and any(
        state.trajectory_id == 90123 and state.active for state in peer.receipts))
    assert list(peer.goals[0].trajectory.joint_names) == ['yaw', 'pitch', 'elbow']
    assert list(peer.goals[0].trajectory.points[-1].positions) == pytest.approx([.21, .11, .3])
    peer.outcome = outcome
    assert wait_for(lambda: any(state.trajectory_id == 90123 and not state.active
                               for state in peer.receipts))
    receipt = [state for state in peer.receipts if state.trajectory_id == 90123][-1]
    assert receipt.completed == (outcome == 'succeeded')
    if outcome == 'succeeded':
        assert receipt.elapsed_ms == 2000


def test_ros_joint_trajectory_survives_switch_delay_with_fresh_feedback(graph, monkeypatch):
    peer, _ = graph
    monkeypatch.setattr(wc, 'RPC_TIMEOUT', 1.)
    peer.switch_delay = .65
    assert wait_for(lambda: peer.trajectory_pub.get_subscription_count() == 1)
    message = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(positions=[.21], velocities=[0.],
                             time_from_start=wc.Duration(sec=2))])
    message.header.stamp = peer.get_clock().now().to_msg()
    peer.trajectory_pub.publish(message)
    assert wait_for(lambda: peer.goals)
    assert wc.stamp_ns(peer.goals[0].trajectory.header.stamp) == 0
    assert wc.stamp_ns(peer.goals[0].trajectory.points[-1].time_from_start) == 2_000_000_000


@pytest.mark.parametrize('offset_ns', [-1_000_000_000, 1_000_000_000])
def test_ros_joint_trajectory_rejects_stale_or_future_input_at_receipt(graph, offset_ns):
    peer, _ = graph
    assert wait_for(lambda: peer.trajectory_pub.get_subscription_count() == 1)
    message = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(positions=[.21], velocities=[0.],
                             time_from_start=wc.Duration(sec=2))])
    stamp = peer.get_clock().now().nanoseconds + offset_ns
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 10**9)
    peer.trajectory_pub.publish(message)
    assert wait_for(lambda: peer.status[-1]['reject'])
    assert not peer.goals
    assert not any(request.activate_controllers for request in peer.switches)


def test_ros_stop_during_switch_cannot_publish_or_restore_target(graph):
    peer, _ = graph
    peer.switch_delay = .2
    send_follow(peer)
    assert wait_for(lambda: any(r.activate_controllers for r in peer.switches))
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: any(not r.activate_controllers for r in peer.switches))
    time.sleep(.4)
    assert wait_for(lambda: stopped(peer))
    assert not peer.follow_targets


def test_ros_stop_during_goal_acceptance_cancels_late_goal(graph):
    peer, _ = graph
    peer.goal_delay = .2
    send_trajectory(peer)
    assert wait_for(lambda: peer.goals)
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: stopped(peer))
    assert wait_for(lambda: peer.canceled_goals)
    assert wait_for(lambda: any(not s.active and s.trajectory_id == 41 for s in peer.receipts))
    time.sleep(.25)
    assert not peer.receipts[-1].completed
    assert stopped(peer)


def test_ros_supersede_waits_for_terminal_when_cancel_ack_is_empty(graph, monkeypatch):
    peer, gateway = graph
    peer.cancel_terminal_gate.clear()
    send_trajectory(peer)
    assert wait_for(lambda: any(state.active for state in peer.receipts))
    with gateway._lock:
        handle = gateway._runs[0].handle
        original = handle.cancel_goal_async
        def empty_ack():
            response = Future()
            original().add_done_callback(lambda _: response.set_result(CancelGoal.Response(
                return_code=CancelGoal.Response.ERROR_GOAL_TERMINATED)))
            return response
        monkeypatch.setattr(handle, 'cancel_goal_async', empty_ack)
    send_trajectory(peer, trajectory_id=42)
    assert wait_for(lambda: peer.canceling_goals)
    time.sleep(.05)
    assert len(peer.goals) == 1 and not peer.hardware_stops
    peer.cancel_terminal_gate.set()
    assert wait_for(lambda: len(peer.goals) == 2)
    assert wait_for(lambda: any(state.trajectory_id == 42 and state.active for state in peer.receipts))
    assert not peer.hardware_stops and not gateway._stopping
    assert gateway._runs[0].state.trajectory_id == 42


def test_ros_stop_barrier_waits_for_pending_goal_and_cancel_terminal(graph):
    peer, _ = graph
    peer.goal_gate.clear()
    peer.cancel_terminal_gate.clear()
    send_trajectory(peer)
    assert wait_for(lambda: peer.goals)
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: peer.hardware_stops and stopped(peer))
    assert wait_for(lambda: peer.status[-1]['active_controllers'] == [])
    assert peer.status[-1]['mode'] in ('stopping', 'error')
    peer.count_pub.publish(Int32(data=1))
    send_follow(peer)
    assert wait_for(lambda: peer.status[-1]['reject'])
    assert not peer.follow_targets and stopped(peer)
    assert wait_for(lambda: peer.status[-1]['mode'] == 'error')
    assert '超时' in peer.status[-1]['reason']
    assert not any(s.trajectory_id == 41 and not s.active for s in peer.receipts)

    peer.goal_gate.set()
    assert wait_for(lambda: peer.canceling_goals)
    send_follow(peer)
    time.sleep(.1)
    assert peer.status[-1]['mode'] in ('stopping', 'error')
    assert not peer.canceled_goals and not peer.follow_targets and stopped(peer)
    assert not any(s.trajectory_id == 41 and not s.active for s in peer.receipts)

    peer.cancel_terminal_gate.set()
    assert wait_for(lambda: peer.canceled_goals)
    assert wait_for(lambda: peer.status[-1]['mode'] == 'stopped')
    assert wait_for(lambda: any(s.trajectory_id == 41 and not s.active for s in peer.receipts))
    assert not peer.follow_targets and len(peer.goals) == 1
    send_follow(peer)
    assert wait_for(lambda: peer.follow_targets)


@pytest.mark.parametrize('failure', ['switch', 'timeout', 'mapping', 'feedback'])
def test_ros_failed_transition_stops_all_motion_controllers(graph, failure):
    peer, _ = graph
    if failure == 'switch':
        peer.switch_ok = False
    elif failure == 'timeout':
        peer.switch_delay = .65
    elif failure == 'mapping':
        peer.bad_interfaces = True
    else:
        peer.publish_feedback = False
        time.sleep(.6)
    send_follow(peer)
    assert wait_for(lambda: peer.status and peer.status[-1]['reject'])
    time.sleep(.7 if failure == 'timeout' else .1)
    assert wait_for(lambda: stopped(peer))
    assert not peer.follow_targets
    if failure != 'feedback':
        assert peer.hardware_stops
        assert not peer.policies


def test_ros_client_zero_is_latched_and_reconnect_does_not_replay(graph):
    peer, _ = graph
    send_trajectory(peer)
    assert wait_for(lambda: any(s.active for s in peer.receipts))
    peer.count_pub.publish(Int32(data=0))
    assert wait_for(lambda: stopped(peer))
    count = len(peer.switches)
    send_follow(peer)
    assert wait_for(lambda: peer.status[-1]['reject'])
    peer.count_pub.publish(Int32(data=1))
    time.sleep(.15)
    assert len(peer.switches) == count and not peer.follow_targets
    send_follow(peer)
    assert wait_for(lambda: peer.follow_targets)


def test_ros_feedback_stays_fresh_while_control_lock_is_held(graph):
    peer, gateway = graph
    before_joints = len(peer.joints)
    with gateway._lock:
        time.sleep(.65)
    assert len(peer.joints) > before_joints
    assert gateway._measured()


def test_ros_feedback_forwarding_qos_and_truthful_gravity_status(graph):
    peer, gateway = graph
    assert wait_for(lambda: peer.status and peer.status[-1]['effort_gain'] == .75, seconds=3.)
    assert peer.status[-1]['gravity_enabled'] is False
    assert peer.status[-1]['mode'] == 'stopped'
    assert peer.joints[-1].name == ['yaw', 'pitch', 'elbow']
    assert wait_for(lambda: peer.transmissions)
    assert peer.transmissions[-1]['model'] == 'test'
    groups = peer.transmissions[-1]['control_groups']
    assert {tuple(g['joints']): [m['id'] for m in g['motors']] for g in groups} == {
        ('yaw', 'pitch'): [8, 9], ('elbow',): [10]}
    count_sub = next(sub for sub in gateway.subscriptions if sub.topic_name == '/client_count')
    assert count_sub.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL


@pytest.mark.parametrize('graph', [{'publish_joint_states': False}], indirect=True)
def test_ros_feedback_forwarding_can_be_disabled(graph):
    peer, gateway = graph
    assert not any(pub.topic_name == '/joint_states' for pub in gateway.publishers)
    assert not peer.joints
    send_follow(peer)
    assert wait_for(lambda: peer.follow_targets)


@pytest.mark.parametrize('graph', [{'client_count': 0}], indirect=True)
def test_ros_latched_client_zero_blocks_first_target(graph):
    peer, _ = graph
    assert wait_for(lambda: peer.switches)
    send_follow(peer)
    assert wait_for(lambda: peer.status and peer.status[-1]['reject'])
    assert not any(request.activate_controllers for request in peer.switches)


def test_ros_native_joint_trajectory_keeps_controller_default_tolerances(graph):
    peer, _ = graph
    message = trajectory()
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(
        peer.get_clock().now().nanoseconds, 10**9)
    peer.trajectory_pub.publish(message)
    assert wait_for(lambda: len(peer.goals) == 1)
    assert not peer.goals[0].path_tolerance
    assert not peer.goals[0].goal_tolerance
    assert wc.stamp_ns(peer.goals[0].goal_time_tolerance) == 0


def test_ros_unreachable_switch_service_rejects_without_any_command(graph):
    peer, gateway = graph
    service = next(service for service in peer.services
                   if service.srv_name == '/host_control/controller_manager/switch_controller')
    peer.destroy_service(service)
    probe = peer.create_client(SwitchController, service.srv_name)
    assert wait_for(lambda: not probe.service_is_ready())
    send_trajectory(peer)
    assert wait_for(lambda: peer.status[-1]['reject'])
    assert wait_for(lambda: any(s.trajectory_id == 41 and not s.active for s in peer.receipts))
    assert not peer.goals and not peer.follow_targets


def test_ros_stop_closes_hardware_gate_when_switch_service_is_unavailable(graph):
    peer, _ = graph
    send_follow(peer)
    assert wait_for(lambda: peer.follow_targets)
    service = next(service for service in peer.services
                   if service.srv_name == '/host_control/controller_manager/switch_controller')
    peer.destroy_service(service)
    probe = peer.create_client(SwitchController, service.srv_name)
    assert wait_for(lambda: not probe.service_is_ready())
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: peer.hardware_stops)
    assert wait_for(lambda: peer.status[-1]['mode'] == 'error')
    assert '显式重新使能' in peer.status[-1]['safety_note']
    send_follow(peer)
    time.sleep(.1)
    assert len(peer.follow_targets) == 1
    assert not peer.policies


def test_ros_normal_stop_closes_hardware_gate_and_deactivates(graph):
    peer, gateway = graph
    send_follow(peer)
    assert wait_for(lambda: peer.follow_targets)
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: peer.hardware_stops)
    assert wait_for(lambda: peer.status[-1]['mode'] == 'stopped')
    # MCU 租约撤销由监督器负责，本节点只关闭主机硬件门和控制器。
    assert not peer.policies
    assert all(pub.topic_name != '/motor/policy_array' for pub in gateway.publishers)
    assert all(sub.topic_name != '/host_control/stop' for sub in gateway.subscriptions)
    assert all(pub.topic_name != '/motor/host_command_array' for pub in gateway.publishers)


def test_ros_joint_limit_parameters_apply_runtime_overrides_and_block_active_updates(graph):
    peer, gateway = graph
    def submit(lower, upper):
        return gateway.set_parameters_atomically([Parameter('joint_limits_json', value=json.dumps({
            'model': 'test', 'joint_limits': {'yaw': {'lower': lower, 'upper': upper}}}))])
    assert submit(-.5, .5).successful
    assert wait_for(lambda: peer.transmissions and peer.transmissions[-1].get('joint_limits', {}).get('yaw') ==
                    {'lower': -.5, 'upper': .5})
    assert peer.transmissions[-1]['control_service'] == '/workbench_control/set_parameters_atomically'
    assert submit(-2., 2.).successful
    assert wait_for(lambda: peer.transmissions[-1]['joint_limits']['yaw'] == {'lower': -2., 'upper': 2.})
    sent = {p.name: p.value for p in peer.limit_requests[-1].parameters}
    assert list(sent['position_limit_names'].string_array_value) == ['yaw', 'pitch', 'elbow']
    assert list(sent['position_limit_bounds'].double_array_value) == [-2., 2., -1., 1., -1., 1.]
    with gateway._lock:
        plan = gateway.mapping.joint_trajectory(trajectory(1.5), gateway._measured(),
                                               gateway.get_clock().now().nanoseconds)
        assert plan.points[-1].positions[0] == 1.5
    before = len(peer.limit_requests)
    assert not submit(float('nan'), 2.).successful
    assert len(peer.limit_requests) == before
    assert submit(-.5, .5).successful
    with gateway._lock:
        gateway._apply_joint_limits()
        clamped_plan = gateway.mapping.joint_trajectory(trajectory(.6), gateway._measured(),
                                                        gateway.get_clock().now().nanoseconds)
        assert clamped_plan.points[-1].positions[0] == .5
        assert '位置已钳位至软限' in gateway.mapping.last_clamp_notice
        gateway._busy = True
        assert not submit(-.4, .4).successful
        gateway._busy = False
        gateway._active = ['trajectory_controller']
        assert not submit(-.4, .4).successful
        gateway._active = []
    assert gateway.mapping.limits['yaw'] == (-.5, .5, 2., 10.)


def test_joint_limit_updates_allowed_in_pure_gravity_and_blocked_during_motion(graph):
    _, gateway = graph
    def submit(lower, upper):
        return gateway.set_parameters_atomically([Parameter('joint_limits_json', value=json.dumps({
            'model': 'test', 'joint_limits': {'yaw': {'lower': lower, 'upper': upper}}}))])
    with gateway._lock:
        gateway._active = ['gravity_controller']
        gateway._return_mode['enabled'] = False
    assert submit(-.5, .5).successful
    with gateway._lock:
        gateway._return_mode['enabled'] = True
    assert not submit(-.4, .4).successful
    with gateway._lock:
        gateway._return_mode['enabled'] = False
        gateway._active = ['follow_controller', 'gravity_controller']
    assert not submit(-.4, .4).successful
    with gateway._lock:
        gateway._active = []


def test_persisted_joint_limits_save_reload_and_reset(files, tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '184')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setattr(wc, 'RPC_TIMEOUT', .4)
    limits_file = tmp_path / 'test_limits.json'
    context = Context()
    rclpy.init(context=context)
    peer = FakeControl(context)
    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(peer)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    gateway1 = wc.WorkbenchControl(context=context, parameter_overrides=[
        Parameter('config_file', value=files[0]), Parameter('urdf_file', value=files[1]),
        Parameter('model_name', value='test'),
        Parameter('joint_limits_file', value=str(limits_file))])
    executor.add_node(gateway1)
    try:
        assert wait_for(lambda: peer.status and peer.status[-1]['feedback_fresh'])
        assert gateway1.set_parameters_atomically([Parameter('joint_limits_json', value=json.dumps({
            'model': 'test', 'joint_limits': {'yaw': {'lower': -.5, 'upper': .5}},
        }))]).successful
        assert json.loads(limits_file.read_text(encoding='utf-8')) == {
            'model': 'test', 'joint_limits': {'yaw': {'lower': -.5, 'upper': .5}},
        }
        executor.remove_node(gateway1)
        gateway1._action.destroy()
        gateway1.destroy_node()

        gateway2 = wc.WorkbenchControl(context=context, parameter_overrides=[
            Parameter('config_file', value=files[0]), Parameter('urdf_file', value=files[1]),
            Parameter('model_name', value='test'),
            Parameter('joint_limits_file', value=str(limits_file))])
        executor.add_node(gateway2)
        try:
            assert gateway2._limits_confirmed is True
            assert gateway2.mapping.limits['yaw'][:2] == (-.5, .5)
            assert wait_for(lambda: gateway2._feedback is not None)
            with gateway2._lock:
                assert gateway2._measured()
            assert gateway2.set_parameters_atomically([Parameter('joint_limits_json', value=json.dumps({
                'model': 'test', 'joint_limits': {},
            }))]).successful
            assert not limits_file.exists()
            assert gateway2.mapping.limits['yaw'][:2] == (-1., 1.)
        finally:
            executor.remove_node(gateway2)
            gateway2._action.destroy()
            gateway2.destroy_node()
    finally:
        executor.shutdown(timeout_sec=3.)
        thread.join(timeout=3.)
        peer.server.destroy()
        peer.destroy_node()
        context.shutdown()


def test_rejected_hardware_limit_update_keeps_previous_host_limits(graph):
    peer, gateway = graph
    peer.limits_ok = False
    response = gateway.set_parameters_atomically([Parameter('joint_limits_json', value=json.dumps({
        'model': 'test', 'joint_limits': {'yaw': {'lower': -2., 'upper': 2.}}}))])
    assert not response.successful and '硬件限位' in response.reason
    assert gateway.get_parameter('joint_limits_json').value == ''
    assert gateway.mapping.limits['yaw'] == (-1., 1., 2., 10.)
    assert not any(peer.commands) and not peer.goals


def test_ros_limit_service_waits_for_hardware_ack_without_executor_deadlock(graph):
    peer, gateway = graph
    client = peer.create_client(SetParametersAtomically, '/workbench_control/set_parameters_atomically')
    assert client.wait_for_service(timeout_sec=1.)
    future = client.call_async(SetParametersAtomically.Request(parameters=[
        Parameter('joint_limits_json', value=json.dumps({'model': 'test',
            'joint_limits': {'yaw': {'lower': -2., 'upper': 2.}}})).to_parameter_msg()]))
    assert wait_for(future.done)
    assert future.result().result.successful
    assert len(peer.limit_requests) == 1
    assert wait_for(lambda: peer.transmissions[-1]['joint_limits']['yaw'] == {'lower': -2., 'upper': 2.})
    assert not any(peer.commands) and not peer.goals


def test_hardware_limit_timeout_blocks_control_until_confirmed_retry(graph):
    peer, gateway = graph
    peer.limits_delay = .65
    parameter = Parameter('joint_limits_json', value=json.dumps({
        'model': 'test', 'joint_limits': {'yaw': {'lower': -2., 'upper': 2.}}}))
    response = gateway.set_parameters_atomically([parameter])
    assert not response.successful and '未确认' in response.reason
    with gateway._lock:
        with pytest.raises(ValueError, match='限位更新未确认'):
            gateway._measured()
    peer.limits_delay = 0.
    assert gateway.set_parameters_atomically([parameter]).successful
    with gateway._lock:
        assert gateway._measured()
    assert not any(peer.commands) and not peer.goals


@pytest.mark.parametrize('graph', [{'joint_limits_json': json.dumps({
    'model': 'test', 'joint_limits': {'yaw': {'lower': -2., 'upper': 2.}}})}], indirect=True)
def test_startup_limit_override_requires_explicit_hardware_confirmation(graph):
    peer, gateway = graph
    assert not peer.limit_requests
    with gateway._lock, pytest.raises(ValueError, match='限位更新未确认'):
        gateway._measured()
    value = gateway.get_parameter('joint_limits_json').value
    assert gateway.set_parameters_atomically([Parameter('joint_limits_json', value=value)]).successful
    with gateway._lock:
        assert gateway._measured()
    assert not any(peer.commands) and not peer.goals


def test_stop_rejects_pre_stop_inputs_after_stop_completes(graph):
    peer, gateway = graph
    old_target = joint_target(peer.get_clock().now().nanoseconds)
    joint = trajectory(); joint.header.stamp = peer.get_clock().now().to_msg()
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: peer.hardware_stops and peer.status[-1]['mode'] == 'stopped')
    switches = len(peer.switches)
    peer.target_pub.publish(old_target); peer.trajectory_pub.publish(joint)
    peer.trajectory_pub.publish(trajectory())
    time.sleep(.1)
    assert len(peer.switches) == switches
    assert stopped(peer)
    send_follow(peer)
    assert wait_for(lambda: peer.status[-1]['mode'] == 'follow')


def joint_target(stamp=NOW, name='yaw', position=.4):
    result = JointState(name=[name], position=[position])
    result.header.stamp.sec, result.header.stamp.nanosec = divmod(stamp, 10**9)
    return result


@pytest.mark.parametrize('invalid', ['duplicate', 'unknown', 'length', 'nan', 'stale', 'velocity'])
def test_joint_target_rejects_invalid_input(files, invalid):
    model = wc.WorkbenchModel(*files)
    message = joint_target()
    if invalid == 'duplicate': message.name = ['yaw', 'yaw']; message.position = [.1, .2]
    if invalid == 'unknown': message.name = ['missing']
    if invalid == 'length': message.position = []
    if invalid == 'nan': message.position = [math.nan]
    if invalid == 'stale': message.header.stamp.sec -= 1
    if invalid == 'velocity': message.velocity = [1.]
    with pytest.raises(ValueError):
        model.joint_target(message, model.feedback(feedback(), NOW), NOW)


def test_jtc_admission_time_does_not_shorten_validated_trajectory(files):
    model = wc.WorkbenchModel(*files)
    message = trajectory()
    message.header.stamp.sec = 10
    output = model.joint_trajectory(message, model.feedback(feedback(), NOW), NOW + 200_000_000)
    assert wc.stamp_ns(output.header.stamp) == 0
    assert wc.stamp_ns(message.header.stamp) == NOW


def send_follow(peer, value=.4, name='yaw'):
    message = joint_target(peer.get_clock().now().nanoseconds, name, value)
    peer.target_pub.publish(message)
    return message


def follow_diagnostics(stamp, message='连续跟随关节反馈无效：yaw'):
    array = DiagnosticArray()
    array.header.stamp.sec, array.header.stamp.nanosec = divmod(stamp, 10**9)
    array.status.append(DiagnosticStatus(level=DiagnosticStatus.ERROR,
        name='/host_control/follow_controller', message=message))
    return array


def test_ros_follow_coalesces_switch_and_then_updates_without_jtc(graph):
    peer, gateway = graph
    peer.switch_delay = .18
    send_follow(peer)
    assert wait_for(lambda: any(r.activate_controllers for r in peer.switches))
    send_follow(peer, .6)
    send_follow(peer, -.2)
    assert wait_for(lambda: peer.follow_targets)
    assert peer.follow_targets[-1].position == pytest.approx([-.2, .1, .3])
    assert peer.states['follow_controller'] == 'active'
    assert peer.states['gravity_controller'] == 'active'
    assert not peer.goals
    send_follow(peer, .5, 'elbow')
    assert wait_for(lambda: len(peer.follow_targets) == 2)
    assert peer.follow_targets[-1].position == pytest.approx([-.2, .1, .5])
    assert len([r for r in peer.switches if r.activate_controllers]) == 1
    assert gateway._mode == 'follow'


def test_ros_follow_stop_during_switch_discards_pending_and_old_targets(graph):
    peer, gateway = graph
    peer.switch_delay = .18
    old = send_follow(peer)
    assert wait_for(lambda: any(r.activate_controllers for r in peer.switches))
    send_follow(peer, -.3)
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: gateway._mode == 'stopped' and stopped(peer))
    peer.target_pub.publish(old)
    time.sleep(.15)
    assert not peer.follow_targets
    send_follow(peer, .5, 'elbow')
    assert wait_for(lambda: peer.follow_targets)
    assert peer.follow_targets[-1].position == pytest.approx([.2, .1, .5])


def test_ros_follow_client_disconnect_and_action_handover_do_not_replay(graph):
    peer, gateway = graph
    send_follow(peer)
    assert wait_for(lambda: peer.follow_targets)
    send_trajectory(peer)
    assert wait_for(lambda: peer.goals and gateway._mode == 'trajectory')
    assert peer.states['follow_controller'] == 'inactive'
    assert peer.states['gravity_controller'] == 'active'
    send_follow(peer, -.2)
    assert wait_for(lambda: len(peer.follow_targets) == 2)
    assert wait_for(lambda: peer.canceled_goals)
    assert peer.states['trajectory_controller'] == 'inactive'
    assert peer.states['gravity_controller'] == 'active'
    peer.count_pub.publish(Int32(data=0))
    assert wait_for(lambda: gateway._mode == 'stopped' and stopped(peer))
    peer.count_pub.publish(Int32(data=1))
    time.sleep(.1)
    assert len(peer.follow_targets) == 2
    assert stopped(peer)


@pytest.mark.parametrize('failed', ['follow_controller', 'gravity_controller'])
def test_ros_follow_controller_error_closes_hardware_and_discards_target(graph, failed):
    peer, gateway = graph
    send_follow(peer)
    assert wait_for(lambda: peer.follow_targets)
    peer.states[failed] = 'inactive'
    assert wait_for(lambda: peer.hardware_stops and gateway._mode == 'stopped')
    assert '连续跟随控制器意外停止' in gateway._reject
    assert not gateway._follow_targets
    assert len(peer.follow_targets) == 1


def test_ros_follow_diagnostic_fault_stops_active_session(graph):
    peer, gateway = graph
    send_follow(peer)
    assert wait_for(lambda: peer.follow_targets and gateway._mode == 'follow')
    stamp = peer.get_clock().now().nanoseconds
    peer.diagnostics_pub.publish(follow_diagnostics(stamp))
    assert wait_for(lambda: gateway._mode == 'stopped' and stopped(peer))
    assert '跟随控制器故障' in gateway._reject and '反馈无效' in gateway._reject
    assert not gateway._follow_targets and gateway._pending_follow is None
    assert gateway._follow_stamp == 0


def test_ros_follow_diagnostic_fault_during_switch_discards_pending(graph):
    peer, gateway = graph
    peer.switch_delay = .18
    send_follow(peer)
    assert wait_for(lambda: any(r.activate_controllers for r in peer.switches))
    peer.diagnostics_pub.publish(
        follow_diagnostics(peer.get_clock().now().nanoseconds))
    assert wait_for(lambda: gateway._mode == 'stopped' and stopped(peer))
    assert not peer.follow_targets
    time.sleep(.06)  # 新目标必须晚于停止时设置的 50ms 输入屏障。
    send_follow(peer, .5, 'elbow')
    assert wait_for(lambda: peer.follow_targets and gateway._mode == 'follow')


def test_ros_follow_stale_or_future_diagnostic_keeps_new_session(graph):
    peer, gateway = graph
    send_follow(peer)
    assert wait_for(lambda: gateway._mode == 'follow')
    fault_stamp = peer.get_clock().now().nanoseconds
    peer.diagnostics_pub.publish(follow_diagnostics(fault_stamp))
    assert wait_for(lambda: gateway._mode == 'stopped' and stopped(peer))
    time.sleep(.06)
    send_follow(peer, .5, 'elbow')
    assert wait_for(lambda: peer.follow_targets and gateway._mode == 'follow')
    assert gateway._reject == ''
    stops = len(peer.hardware_stops)
    # 同一故障帧若因 DDS 延迟在停止并重建会话后到达，不得停止新会话。
    peer.diagnostics_pub.publish(follow_diagnostics(fault_stamp))
    peer.diagnostics_pub.publish(follow_diagnostics(fault_stamp - 10**9, '旧会话故障'))
    peer.diagnostics_pub.publish(follow_diagnostics(fault_stamp + 10**9, '未来时间戳'))
    peer.diagnostics_pub.publish(follow_diagnostics(0, '零时间戳'))
    time.sleep(.15)
    assert len(peer.hardware_stops) == stops
    assert gateway._mode == 'follow' and not gateway._stopping


@pytest.mark.parametrize('failed', ['trajectory_controller', 'gravity_controller'])
def test_ros_trajectory_controller_error_closes_entire_session(graph, failed):
    peer, gateway = graph
    send_trajectory(peer)
    assert wait_for(lambda: peer.goals and gateway._mode == 'trajectory')
    peer.states[failed] = 'inactive'
    assert wait_for(lambda: peer.hardware_stops and gateway._mode == 'stopped' and stopped(peer))
    assert '轨迹控制器意外停止' in gateway._reject


def test_policy_defaults_follow_runtime_driver(files):
    import yaml
    driver, urdf = files
    path = Path(driver)
    doc = yaml.safe_load(path.read_text())
    motors = doc['motor_hardware']['motors']
    motors['a']['command'] = {'kp': 30., 'kd': 1.}
    motors['b']['command'] = {'kp': float('nan'), 'kd': 1.}
    motors['c']['command'] = {'kp': 10., 'kd': -1.}
    path.write_text(yaml.safe_dump(doc))
    assert wc.WorkbenchModel(driver, urdf).policy_defaults == {8: {'kp': 30., 'kd': 1.}}
    motors['a']['command'] = {'kp': 30., 'kd': 1., 'max_spring_torque_nm': 4.0}
    path.write_text(yaml.safe_dump(doc))
    assert wc.WorkbenchModel(driver, urdf).policy_defaults == {
        8: {'kp': 30., 'kd': 1., 'max_spring_torque_nm': 4.0}}
    del motors['a']['command']
    path.write_text(yaml.safe_dump(doc))
    assert wc.WorkbenchModel(driver, urdf).policy_defaults == {}


def test_soft_stop_compliance_clamps_uncommanded_hold_and_allows_recovery(files):
    model = wc.WorkbenchModel(*files)
    # 模拟未指令关节(yaw/pitch)与被指令关节(elbow)因软停顺从轻微越过 [-1, 1] 限位
    state = feedback()
    state.position = [1.002, -1.002, 1.001]
    state.velocity = [0., 0., 0.]
    measured = model.feedback(state, NOW)
    # 1) 未指令关节轻微越限时自动钳位到边界，且被指令关节从 1.001 回到 0.5 可通过校验
    message = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[0.5], velocities=[0.],
                             time_from_start=wc.Duration(sec=2)),
    ])
    result = model.joint_trajectory(message, measured, NOW)
    assert list(result.points[-1].positions) == [1.0, -1.0, 0.5]
    # 2) 未指令关节的 manual/joint_target 保持也会钳位到边界
    target = JointState(name=['elbow'], position=[0.5], header=state.header)
    held = model.joint_target(target, measured, NOW)
    assert list(held.position) == [1.0, -1.0, 0.5]
    # 3) 显式指令超限时钳位到边界，实测超过 HOLD_COMPLIANCE_RAD (0.02) 仍被拒绝
    over_target = JointState(name=['elbow'], position=[1.5], header=state.header)
    clamped_target = model.joint_target(over_target, measured, NOW)
    assert list(clamped_target.position) == [1.0, -1.0, 1.0]
    assert '位置已钳位至软限' in model.last_clamp_notice
    far_state = feedback()
    far_state.position = [1.05, 0., 0.]
    with pytest.raises(ValueError, match='限位'):
        model.joint_trajectory(message, model.feedback(far_state, NOW), NOW)


@pytest.mark.parametrize('linear', [False, True])
def test_soft_stop_compliance_t0_trajectory_allows_recovery(files, linear):
    model = wc.WorkbenchModel(*files)
    state = feedback()
    state.position = [1.002, -1.002, 1.001]
    state.velocity = [0., 0., 0.]
    measured = model.feedback(state, NOW)
    vels = [] if linear else [0.]
    message = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[1.001], velocities=vels,
                             time_from_start=wc.Duration(sec=0)),
        JointTrajectoryPoint(positions=[0.5], velocities=vels,
                             time_from_start=wc.Duration(sec=2)),
    ])
    result = model.joint_trajectory(message, measured, NOW, linear=linear)
    assert list(result.points[0].positions) == pytest.approx([1.002, -1.002, 1.001])
    assert list(result.points[1].positions) == [1.0, -1.0, 0.5]

    # 超过 HOLD_COMPLIANCE_RAD 或显式指令越限仍被拒绝
    far_state = feedback()
    far_state.position = [1.05, 0., 1.05]
    far_msg = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[1.05], velocities=vels,
                             time_from_start=wc.Duration(sec=0)),
        JointTrajectoryPoint(positions=[0.5], velocities=vels,
                             time_from_start=wc.Duration(sec=2)),
    ])
    with pytest.raises(ValueError, match='限位'):
        model.joint_trajectory(far_msg, model.feedback(far_state, NOW), NOW, linear=linear)

    over_target_msg = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[1.001], velocities=vels,
                             time_from_start=wc.Duration(sec=0)),
        JointTrajectoryPoint(positions=[1.5], velocities=vels,
                             time_from_start=wc.Duration(sec=2)),
    ])
    clamped_traj = model.joint_trajectory(over_target_msg, measured, NOW, linear=linear)
    assert list(clamped_traj.points[-1].positions) == [1.0, -1.0, 1.0]
    assert '位置已钳位至软限' in model.last_clamp_notice


@pytest.mark.parametrize('linear', [False, True])
def test_soft_stop_compliance_uncommanded_coupled_group_succeeds(coupled_files, linear):
    model = wc.WorkbenchModel(*coupled_files)
    state = feedback()
    state.position = [1.002, -1.002, 0.3]
    state.velocity = [0., 0., 0.]
    measured = model.feedback(state, NOW)

    # 1) joint_target 仅指令 elbow 时，未指令的 yaw/pitch 耦合组钳位回边界不应触发耦合越界
    target = JointState(name=['elbow'], position=[0.5], header=state.header)
    held = model.joint_target(target, measured, NOW)
    assert list(held.position) == [1.0, -1.0, 0.5]

    # 2) joint_trajectory (含 t=0 与不含 t=0) 仅指令 elbow 时也应成功
    vels = [] if linear else [0.]
    msg_future = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[0.5], velocities=vels,
                             time_from_start=wc.Duration(sec=2)),
    ])
    res_future = model.joint_trajectory(msg_future, measured, NOW, linear=linear)
    assert list(res_future.points[-1].positions) == [1.0, -1.0, 0.5]

    msg_t0 = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[0.3], velocities=vels,
                             time_from_start=wc.Duration(sec=0)),
        JointTrajectoryPoint(positions=[0.5], velocities=vels,
                             time_from_start=wc.Duration(sec=2)),
    ])
    res_t0 = model.joint_trajectory(msg_t0, measured, NOW, linear=linear)
    assert list(res_t0.points[0].positions) == pytest.approx([1.002, -1.002, 0.3])
    assert list(res_t0.points[-1].positions) == [1.0, -1.0, 0.5]

    # 3) 被指令耦合关节从轻微越界恢复到可行区域也应通过
    rec_state = feedback()
    rec_state.position = [1.001, 0.0, 0.3]
    rec_state.velocity = [0., 0., 0.]
    rec_measured = model.feedback(rec_state, NOW)
    rec_msg = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(positions=[1.001], velocities=vels,
                             time_from_start=wc.Duration(sec=0)),
        JointTrajectoryPoint(positions=[0.5], velocities=vels,
                             time_from_start=wc.Duration(sec=2)),
    ])
    rec_res = model.joint_trajectory(rec_msg, rec_measured, NOW, linear=linear)
    assert list(rec_res.points[-1].positions) == [0.5, 0.0, 0.3]

    # 4) 超过 HOLD_COMPLIANCE_RAD 或显式指令耦合关节越限仍被拒绝
    far_state = feedback()
    far_state.position = [1.05, 0., 0.3]
    with pytest.raises(ValueError, match='限位'):
        model.joint_trajectory(msg_future, model.feedback(far_state, NOW), NOW, linear=linear)

    over_coupled_msg = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(positions=[1.5], velocities=vels,
                             time_from_start=wc.Duration(sec=2)),
    ])
    clamped_coupled = model.joint_trajectory(over_coupled_msg, rec_measured, NOW, linear=linear)
    assert list(clamped_coupled.points[-1].positions) == [1.0, 0.0, 0.3]
    assert '位置已钳位至软限' in model.last_clamp_notice


def test_cubic_hermite_compliance_bulge_on_uncommanded_joint(files):
    model = wc.WorkbenchModel(*files)
    # 复现 left_wrist_roll 场景：未指令关节在 hi + 0.00002 且带有微弱向外实测速度 +0.005 rad/s
    state = feedback()
    state.position = [1.00002, 0.0, 0.0]
    state.velocity = [0.005, 0.0, 0.0]
    measured = model.feedback(state, NOW)
    msg = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[0.5], velocities=[0.0],
                             time_from_start=wc.Duration(sec=2)),
    ])
    result = model.joint_trajectory(msg, measured, NOW, linear=False)
    assert list(result.points[-1].positions) == [1.0, 0.0, 0.5]

    # 若实测初速度过大，导致三次 Hermite 减速凸起超过 COMPLIANCE_BULGE_RAD (0.002)，仍应拒绝
    large_vel_state = feedback()
    large_vel_state.position = [1.00002, 0.0, 0.0]
    large_vel_state.velocity = [0.1, 0.0, 0.0]
    with pytest.raises(ValueError, match='插值越过位置限位'):
        model.joint_trajectory(msg, model.feedback(large_vel_state, NOW), NOW, linear=False)


def test_joint_trajectory_samples_dense_transmission_checks_including_extrema(files):
    model = wc.WorkbenchModel(*files)
    assert not model.workspace.groups
    assert model._coupled_joint_indices

    seen_yaw = []
    real_model = model.model

    class _ModelProxy:
        groups = real_model.groups
        joint_names = real_model.joint_names
        actuator_ids = real_model.actuator_ids

        def actuator_to_joint(self, state):
            return real_model.actuator_to_joint(state)

        def joint_to_actuator(self, state):
            seen_yaw.append(state['yaw'].position)
            return real_model.joint_to_actuator(state)

    model.model = _ModelProxy()

    N = 128
    dt = 0.05
    peak_idx = 73
    assert peak_idx % 16 != 0
    peak_value = 0.6
    # Smooth piecewise-linear triangle peaking at frame 73, with zero velocities so Hermite stays within bounds.
    yaw_vals = [
        peak_value * (i / peak_idx) if i <= peak_idx
        else peak_value * ((N - 1 - i) / (N - 1 - peak_idx))
        for i in range(N)
    ]
    points = [
        JointTrajectoryPoint(
            positions=[yaw_vals[i], 0.0],
            velocities=[0.0, 0.0],
            time_from_start=wc.Duration(
                sec=int(1.0 + i * dt),
                nanosec=int(round(((1.0 + i * dt) % 1.0) * 1e9)),
            ),
        )
        for i in range(N)
    ]
    msg = JointTrajectory(joint_names=['yaw', 'pitch'], points=points)
    measured = model.feedback(feedback(), NOW)
    model.joint_trajectory(msg, measured, NOW)

    assert len(seen_yaw) < 32
    assert any(math.isclose(val, yaw_vals[0], abs_tol=1e-9) for val in seen_yaw)
    assert any(math.isclose(val, yaw_vals[-1], abs_tol=1e-9) for val in seen_yaw)
    assert any(math.isclose(val, peak_value, abs_tol=1e-9) for val in seen_yaw)


def _setup_zero_gravity_peer(peer, gateway):
    gateway.mapping.policy_defaults = {
        8: {'kp': 120.0, 'kd': 3.0},
        9: {'kp': 120.0, 'kd': 3.0},
        10: {'kp': 120.0, 'kd': 2.5, 'max_spring_torque_nm': 1.5},
    }
    peer.publish_motor_state = True
    peer.enabled_motor_ids = {8, 9, 10}
    assert wait_for(lambda: gateway._policy_enabled_ids == {8, 9, 10})


def test_ros_zero_gravity_auto_enters_switches_gains_and_exits_on_hold_and_release(graph):
    peer, gateway = graph
    _setup_zero_gravity_peer(peer, gateway)
    # Before gravity is enabled, default policy request must keep spring torque UNLIMITED (0.0).
    pre_req = gateway._build_policy_request('default')
    assert {t.motor_id: t.max_spring_torque_nm for t in pre_req.targets} == {
        8: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        9: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        10: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
    }
    send_follow(peer, -.1)
    assert wait_for(lambda: gateway._mode == 'follow' and peer.follow_targets)
    assert not peer.policy_requests
    msg = JointTrajectory()
    msg.header.frame_id = wc.RELEASE_HOLD_FRAME_ID
    peer.trajectory_pub.publish(msg)
    assert wait_for(lambda: gateway._mode == 'stopped' and stopped(peer))

    peer.gravity_enabled = True
    peer.effort_gain = 1.0
    assert wait_for(lambda: gateway._mode == 'gravity' and peer.states['gravity_controller'] == 'active')
    assert peer.states['follow_controller'] == 'inactive'
    assert peer.states['trajectory_controller'] == 'inactive'
    assert peer.policy_requests
    assert all(t.confirm_unprotected for t in peer.policy_requests[-1].targets)
    assert {t.motor_id: t.max_spring_torque_nm for t in peer.policy_requests[-1].targets} == pytest.approx({
        8: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        9: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        10: 1.5,
    })
    assert {t.motor_id: (t.kp, t.kd) for t in peer.policy_requests[-1].targets} == pytest.approx({
        8: (120.0, 3.0), 9: (120.0, 3.0), 10: (0.0, 0.75),
    })

    # Moving a slider restores default kp/kd BEFORE activating follow_controller and keeps spring cap while gravity is ON.
    send_follow(peer, -.2)
    assert wait_for(lambda: gateway._mode == 'follow' and peer.follow_targets)
    assert peer.states['follow_controller'] == 'active'
    assert peer.states['gravity_controller'] == 'active'
    assert {t.motor_id: t.max_spring_torque_nm for t in peer.policy_requests[-1].targets} == pytest.approx({
        8: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        9: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        10: 1.5,
    })
    assert {t.motor_id: (t.kp, t.kd) for t in peer.policy_requests[-1].targets} == pytest.approx({
        8: (120.0, 3.0), 9: (120.0, 3.0), 10: (120.0, 2.5),
    })

    # Turning gravity OFF while actively in follow immediately clears spring cap back to UNLIMITED (0.0).
    req_before = len(peer.policy_requests)
    peer.gravity_enabled = False
    peer.effort_gain = 0.0
    assert wait_for(lambda: len(peer.policy_requests) > req_before and gateway._policy_spring_limited is False)
    assert {t.motor_id: t.max_spring_torque_nm for t in peer.policy_requests[-1].targets} == {
        8: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        9: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        10: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
    }

    # Turning gravity back ON while in follow re-applies spring cap (1.5 Nm on eligible motor 10).
    req_before = len(peer.policy_requests)
    peer.gravity_enabled = True
    peer.effort_gain = 1.0
    assert wait_for(lambda: len(peer.policy_requests) > req_before and gateway._policy_spring_limited is True)
    assert {t.motor_id: t.max_spring_torque_nm for t in peer.policy_requests[-1].targets} == pytest.approx({
        8: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        9: wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED,
        10: 1.5,
    })

    # Releasing hold returns cleanly to zero-gravity without publishing /control/stop.
    stops_before = len(peer.hardware_stops)
    msg = JointTrajectory()
    msg.header.frame_id = wc.RELEASE_HOLD_FRAME_ID
    peer.trajectory_pub.publish(msg)
    assert wait_for(lambda: gateway._mode == 'gravity' and peer.states['follow_controller'] == 'inactive')
    assert peer.states['gravity_controller'] == 'active'
    assert len(peer.hardware_stops) == stops_before
    assert {t.motor_id: t.kp for t in peer.policy_requests[-1].targets} == {
        8: 120.0, 9: 120.0, 10: 0.0,
    }


def test_ros_trajectory_completion_auto_returns_to_zero_gravity(graph):
    peer, gateway = graph
    _setup_zero_gravity_peer(peer, gateway)
    peer.gravity_enabled = True
    peer.effort_gain = 1.0
    assert wait_for(lambda: gateway._mode == 'gravity')

    send_trajectory(peer)
    assert wait_for(lambda: peer.goals and gateway._mode == 'trajectory')
    assert all(t.kp == 120.0 for t in peer.policy_requests[-1].targets)
    peer.outcome = 'succeeded'
    assert wait_for(lambda: gateway._mode == 'gravity' and peer.states['trajectory_controller'] == 'inactive')
    assert peer.states['gravity_controller'] == 'active'
    assert {t.motor_id: t.kp for t in peer.policy_requests[-1].targets} == {
        8: 120.0, 9: 120.0, 10: 0.0,
    }


def test_ros_disabling_gravity_or_motors_or_estop_cleans_up_zero_gravity(graph):
    peer, gateway = graph
    _setup_zero_gravity_peer(peer, gateway)
    peer.gravity_enabled = True
    peer.effort_gain = 1.0
    assert wait_for(lambda: gateway._mode == 'gravity')

    # Turning off gravity_enabled while motors stay enabled transitions seamlessly into
    # follow position-hold (never dropping all controllers / MCU lease) and restores default gains.
    stops_before_off = len(peer.hardware_stops)
    switches_before_off = len(peer.switches)
    peer.gravity_enabled = False
    peer.effort_gain = 0.0
    assert wait_for(lambda: gateway._mode == 'follow' and gateway._enable_hold is True)
    assert peer.states['follow_controller'] == 'active'
    assert peer.states['gravity_controller'] == 'active'
    assert len(peer.hardware_stops) == stops_before_off
    assert all(
        'gravity_controller' not in req.deactivate_controllers
        for req in peer.switches[switches_before_off:]
    )
    assert all(t.kp == 120.0 for t in peer.policy_requests[-1].targets)
    assert all(
        t.max_spring_torque_nm == wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED
        for t in peer.policy_requests[-1].targets
    )
    assert wait_for(
        lambda: peer.follow_targets
        and peer.follow_targets[-1].position == pytest.approx([0.2, 0.1, 0.3])
    )

    # Re-enable gravity from enable-hold seamlessly re-enters zero-gravity,
    # then simulate motor disable via /motor/state -> turns off gravity params.
    peer.gravity_enabled = True
    peer.effort_gain = 1.0
    assert wait_for(lambda: gateway._mode == 'gravity')
    peer.enabled_motor_ids = set()
    assert wait_for(lambda: gateway._mode == 'stopped' and stopped(peer))
    assert wait_for(lambda: peer.gravity_enabled is False and peer.effort_gain == 0.0)

    # Re-enable motors + gravity, then trigger /control/stop -> turns off gravity params
    # and NEVER submits enabled=True policy requests after stopping even while stale motor_state lingers.
    peer.enabled_motor_ids = {8, 9, 10}
    assert wait_for(lambda: gateway._policy_enabled_ids == {8, 9, 10})
    peer.gravity_enabled = True
    peer.effort_gain = 1.0
    assert wait_for(lambda: gateway._mode == 'gravity')
    req_before_stop = len(peer.policy_requests)
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: gateway._mode == 'stopped' and stopped(peer))
    assert wait_for(lambda: peer.gravity_enabled is False and peer.effort_gain == 0.0)
    time.sleep(0.35)
    assert len(peer.policy_requests) == req_before_stop
    assert gateway._last_stop_explicit is True
    assert gateway._last_stop_reason == ''


def test_ros_disabling_gravity_in_return_mode_resets_follow_before_restoring_stiffness(graph):
    peer, gateway = graph
    _setup_zero_gravity_peer(peer, gateway)
    peer.gravity_enabled = True
    peer.effort_gain = 1.0
    assert wait_for(lambda: gateway._mode == 'gravity')

    # Enter return mode targeting [0.0, 0.0, 0.0] while live measured pose is [0.2, 0.1, 0.3].
    return_cfg = {
        'enabled': True,
        'max_error_deg': 5.0,
        'max_return_torque_nm': 2.0,
        'kd_scale': 0.3,
        'locked_groups': [],
        'standard_angles_rad': {'yaw': 0.0, 'pitch': 0.0, 'elbow': 0.0},
    }
    param_res = gateway.set_parameters([Parameter('return_mode_json', value=json.dumps(return_cfg))])
    assert param_res[0].successful
    assert wait_for(
        lambda: gateway._mode == 'return'
        and peer.states['follow_controller'] == 'active'
        and peer.states['gravity_controller'] == 'active'
        and peer.follow_targets
        and peer.follow_targets[-1].position == pytest.approx([0.0, 0.0, 0.0])
    )

    log_before = len(peer.call_log)
    targets_before = len(peer.follow_targets)
    stops_before = len(peer.hardware_stops)

    peer.gravity_enabled = False
    peer.effort_gain = 0.0
    assert wait_for(
        lambda: gateway._mode == 'follow'
        and gateway._enable_hold is True
        and len(peer.follow_targets) > targets_before
    )
    assert peer.states['follow_controller'] == 'active'
    assert peer.states['gravity_controller'] == 'active'
    assert len(peer.hardware_stops) == stops_before
    # Strict ordering: deactivate follow_controller -> restore default full-stiffness policy -> reactivate follow_controller
    # (gravity_controller stays active throughout so MCU lease never expires).
    events = peer.call_log[log_before:]
    assert len(events) == 3
    assert events[0] == ('switch', [], ['follow_controller'])
    assert events[1][0] == 'policy' and all(kp == 120.0 for kp in events[1][1].values())
    assert events[2] == ('switch', ['follow_controller'], [])
    assert all(
        t.max_spring_torque_nm == wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED
        for t in peer.policy_requests[-1].targets
    )
    # Published hold target must match live measured pose [0.2, 0.1, 0.3], NOT stale return target [0, 0, 0].
    assert peer.follow_targets[-1].position == pytest.approx([0.2, 0.1, 0.3])


def test_ros_zero_gravity_retries_transient_mailbox_busy_without_dropping_enable(graph):
    peer, gateway = graph
    _setup_zero_gravity_peer(peer, gateway)
    peer.policy_reject_count = 2
    peer.policy_reject_reason = 'mailbox rejected policy'
    stops_before = len(peer.hardware_stops)

    peer.gravity_enabled = True
    peer.effort_gain = 1.0
    assert wait_for(lambda: gateway._mode == 'gravity' and peer.states['gravity_controller'] == 'active')
    assert len(peer.policy_requests) == 3
    assert len(peer.hardware_stops) == stops_before


def test_gravity_subset_error_validates_full_body_limbs_and_incomplete_subtrees(coupled_files):
    from motor_hardware_interface.helpers import (
        analyze_gravity_subset, gravity_ignored_joints, gravity_subset_error, resolve_gravity_urdf,
    )

    urdf = Path(__file__).parents[2] / 'robot_description/models/robot2/urdf/robot2.urdf'
    hil_urdf = Path(__file__).parents[2] / 'robot_description/models/robot2/urdf/robot2.standalone.urdf'
    assert urdf.is_file()
    left_arm = [
        'left_scapula_yaw', 'left_scapula_roll', 'left_shoulder_pitch',
        'left_shoulder_roll', 'left_shoulder_yaw', 'left_elbow_pitch',
        'left_forearm_yaw', 'left_wrist_pitch', 'left_wrist_roll',
    ]
    right_arm = [j.replace('left_', 'right_') for j in left_arm]
    left_leg = [
        'left_hip_pitch', 'left_hip_roll', 'left_hip_yaw',
        'left_knee_pitch', 'left_shank_yaw', 'left_ankle_pitch', 'left_ankle_roll',
    ]
    right_leg = [j.replace('left_', 'right_') for j in left_leg]
    waist_pelvis = ['waist_roll', 'waist_pitch', 'waist_yaw', 'pelvis_roll', 'pelvis_pitch']
    full_joints = waist_pelvis + left_arm + right_arm + left_leg + right_leg

    for subset in (
        left_arm,
        right_arm,
        left_leg,
        right_leg,
        left_arm + right_arm,
        left_leg + right_leg,
        waist_pelvis + left_leg + right_leg,
        full_joints,
    ):
        assert gravity_subset_error(str(urdf), subset) == ''

    # Disconnecting motor 7 (left_scapula_roll) keeps all 36 controlled joints eligible.
    no_motor7 = [j for j in full_joints if j != 'left_scapula_roll']
    res_no7 = analyze_gravity_subset(str(urdf), no_motor7)
    assert res_no7['error'] == ''
    assert res_no7['skipped_joints'] == []
    assert len(res_no7['eligible_joints']) == 36

    # Disconnecting motor 6 in HIL leaves auxiliary joint left_shoulder_flange_linkage in control list.
    hil_no6 = [j for j in full_joints if j != 'left_scapula_yaw'] + ['left_shoulder_flange_linkage']
    g_urdf = resolve_gravity_urdf(str(hil_urdf), hil_no6)
    ignored = gravity_ignored_joints(str(hil_urdf), g_urdf, hil_no6)
    assert ignored == ['left_shoulder_flange_linkage']
    res_no6 = analyze_gravity_subset(g_urdf, hil_no6, ignored_joints=ignored)
    assert res_no6['error'] == ''
    assert res_no6['skipped_joints'] == ['left_shoulder_flange_linkage']
    assert len(res_no6['eligible_joints']) == 36

    # Waist + pelvis + left_leg (missing right_leg): all controlled joints are eligible.
    res_waist_left_leg = analyze_gravity_subset(str(urdf), waist_pelvis + left_leg)
    assert res_waist_left_leg['error'] == ''
    assert res_waist_left_leg['eligible_joints'] == waist_pelvis + left_leg
    assert res_waist_left_leg['skipped_joints'] == []

    # Proximal limbs without distal joints remain eligible (missing distal joints default to zero).
    for subset in (left_arm[:-2], right_arm[:-2], left_leg[:-1]):
        res = analyze_gravity_subset(str(urdf), subset)
        assert res['error'] == ''
        assert res['eligible_joints'] == subset
        assert res['skipped_joints'] == []

    # Explicit assumed_zero_joints still skips listed joints without error for remaining joints.
    res_right_no_wrist = analyze_gravity_subset(
        str(urdf), right_arm, assumed_zero_joints=['right_wrist_pitch', 'right_wrist_roll'])
    assert res_right_no_wrist['error'] == ''
    assert res_right_no_wrist['eligible_joints'] == right_arm[:-2]
    assert res_right_no_wrist['skipped_joints'] == ['right_wrist_pitch', 'right_wrist_roll']

    # Non-empty error when 0 joints are eligible (all ignored/assumed_zero) or unknown/non-scalar joint.
    assert gravity_subset_error(str(urdf), ['left_wrist_pitch'], ignored_joints=['left_wrist_pitch']) != ''
    assert gravity_subset_error(str(urdf), ['unknown_joint']) != ''

    model = wc.WorkbenchModel(*coupled_files)
    assert model.gravity_model_error == ''
    measured = {name: wc.Axis(0.) for name in ('yaw', 'pitch', 'elbow')}
    messages = []
    gateway = SimpleNamespace(
        mapping=model, _measured=lambda: measured, _follow_targets={},
        model_name='test', _mode='stopped', _reason='', _reject='', _gravity_enabled=False,
        _effort_gain=0., _active=[], _controllers_ready=True, _runs=[], _stop_policy_id=0,
        _last_trajectory_state=wc.TrajectoryStateSnapshot(),
        config_file=coupled_files[0], get_fully_qualified_name=lambda: '/workbench_control',
        _status_pub=SimpleNamespace(publish=lambda message: messages.append(json.loads(message.data))),
        _transmission_pub=SimpleNamespace(publish=lambda _: None),
    )
    wc.WorkbenchControl._publish_status(gateway)
    assert messages[-1]['gravity_model_error'] == ''
    assert messages[-1]['gravity_eligible_joints'] == ['elbow']
    assert messages[-1]['gravity_skipped_joints'] == ['yaw', 'pitch']

    # Policy gain switching keeps default kp/kd for skipped motors when entering zero-gravity.
    motor_ids = sorted(model.ids.values())
    skipped_id = motor_ids[-1]
    model.policy_defaults = {mid: {'kp': 80.0 + mid, 'kd': 2.0 + mid * 0.1} for mid in motor_ids}
    model.gravity_eligible_motor_ids = set(motor_ids[:-1])
    policy_gateway = SimpleNamespace(
        mapping=model,
        _motor_session_id=42,
        _motor_state_stamp=None,
        _policy_enabled_ids=set(motor_ids),
    )
    req = wc.WorkbenchControl._build_policy_request(policy_gateway, 'gravity')
    by_id = {t.motor_id: t for t in req.targets}
    for eid in motor_ids[:-1]:
        assert by_id[eid].kp == 0.0
    assert by_id[skipped_id].kp == model.policy_defaults[skipped_id]['kp']
    assert by_id[skipped_id].kd == model.policy_defaults[skipped_id]['kd']


def test_return_mode_policy_request_and_validation(coupled_files):
    model = wc.WorkbenchModel(*coupled_files)
    motor_ids = sorted(model.ids.values())
    locked_group = model.model.groups[0].name
    locked_ids = {model.ids[a] for a in model.group_by_name[locked_group].actuators}
    compliant_ids = [mid for mid in motor_ids if mid not in locked_ids]
    assert locked_ids and compliant_ids
    model.policy_defaults = {mid: {'kp': 80.0 + mid, 'kd': 2.0 + mid * 0.1} for mid in motor_ids}
    # Force one compliant motor to vaxor_2550 to test wire scaling
    vax_id = compliant_ids[0]
    model.motor_types[vax_id] = 'vaxor_2550'
    for mid in motor_ids:
        if mid != vax_id:
            model.motor_types[mid] = 'cerb_r48_101'

    policy_gateway = SimpleNamespace(
        mapping=model,
        _motor_session_id=42,
        _motor_state_stamp=None,
        _policy_enabled_ids=set(motor_ids),
        _policy_mode='default',
        _return_mode={
            'enabled': True,
            'max_error_deg': 5.0,
            'max_return_torque_nm': 2.0,
            'kd_scale': 0.25,
            'locked_groups': [locked_group],
            'standard_angles_rad': {j: 0.0 for j in model.joint_names},
        },
    )
    req = wc.WorkbenchControl._build_policy_request(policy_gateway, 'return')
    by_id = {t.motor_id: t for t in req.targets}
    expected_kp_joint = 2.0 / math.radians(5.0)
    for lid in locked_ids:
        assert by_id[lid].kp == pytest.approx(model.policy_defaults[lid]['kp'])
        assert by_id[lid].kd == pytest.approx(model.policy_defaults[lid]['kd'])
        assert by_id[lid].max_spring_torque_nm == wc.MotorPolicyTarget.SPRING_TORQUE_KEEP
    for cid in compliant_ids:
        assert by_id[cid].kd == pytest.approx(model.policy_defaults[cid]['kd'] * 0.25)
        assert by_id[cid].max_spring_torque_nm == pytest.approx(2.0)
        if cid == vax_id:
            assert by_id[cid].kp == pytest.approx(min(expected_kp_joint * wc.VAXOR_KP_TO_WIRE, wc.VAXOR_KP_MAX), rel=1e-4)
        else:
            assert by_id[cid].kp == pytest.approx(min(expected_kp_joint, wc.CERB_KP_MAX), rel=1e-4)

    # Default kd_scale when omitted must be positive (0.3) so return mode never enables Kp>0 with Kd=0.
    del policy_gateway._return_mode['kd_scale']
    req_default = wc.WorkbenchControl._build_policy_request(policy_gateway, 'return')
    by_id_default = {t.motor_id: t for t in req_default.targets}
    for cid in compliant_ids:
        assert by_id_default[cid].kd == pytest.approx(model.policy_defaults[cid]['kd'] * 0.3)

    # Hot-updating while already in 'return' restores locked motors to _default_spring_cap (UNLIMITED when unset, configured cap when set)
    policy_gateway._policy_mode = 'return'
    hot_req = wc.WorkbenchControl._build_policy_request(policy_gateway, 'return')
    hot_by_id = {t.motor_id: t for t in hot_req.targets}
    for lid in locked_ids:
        assert hot_by_id[lid].max_spring_torque_nm == wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED

    # Transitioning out of 'return' restores UNLIMITED (0.0) when gravity is OFF,
    # and restores configured max_spring_torque_nm ONLY for gravity-eligible motors when gravity is ON.
    exit_req = wc.WorkbenchControl._build_policy_request(policy_gateway, 'default')
    for t in exit_req.targets:
        assert t.max_spring_torque_nm == wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED
    for mid in motor_ids:
        model.policy_defaults[mid]['max_spring_torque_nm'] = 4.0 if mid == compliant_ids[0] else 10.0
    # Gravity OFF -> default mode keeps ALL motors UNLIMITED (0.0)
    policy_gateway._gravity_enabled = False
    off_req = wc.WorkbenchControl._build_policy_request(policy_gateway, 'default')
    for t in off_req.targets:
        assert t.max_spring_torque_nm == wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED
    # Gravity ON -> eligible motors get configured cap, excluded/coupled motors remain UNLIMITED (0.0)
    policy_gateway._gravity_enabled = True
    for target_mode in ('default', 'gravity'):
        restored = wc.WorkbenchControl._build_policy_request(policy_gateway, target_mode)
        for t in restored.targets:
            expected_cap = 4.0 if t.motor_id in model.gravity_eligible_motor_ids else wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED
            assert t.max_spring_torque_nm == pytest.approx(expected_cap)
    hot_with_defaults = wc.WorkbenchControl._build_policy_request(policy_gateway, 'return')
    for t in hot_with_defaults.targets:
        if t.motor_id in locked_ids:
            expected_cap = 10.0 if t.motor_id in model.gravity_eligible_motor_ids else wc.MotorPolicyTarget.SPRING_TORQUE_UNLIMITED
            assert t.max_spring_torque_nm == pytest.approx(expected_cap)
    for mid in motor_ids:
        model.policy_defaults[mid].pop('max_spring_torque_nm', None)
    policy_gateway._policy_mode = 'default'

    # Validate _parse_return_mode rejections and acceptance
    parse_gw = SimpleNamespace(
        mapping=model,
        _connected_clients=1,
        _stopping=False,
        _controllers_ready=True,
        _policy_enabled_ids=set(motor_ids),
        _gravity_enabled=True,
        _measured=lambda: {j: wc.Axis(0.0) for j in model.joint_names},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: wc.rclpy.time.Time(seconds=1).to_msg(), nanoseconds=1_000_000_000)),
    )
    with pytest.raises(ValueError, match='max_error_deg'):
        wc.WorkbenchControl._parse_return_mode(parse_gw, json.dumps({
            'enabled': False, 'max_error_deg': 0.0, 'max_return_torque_nm': 2.0,
            'kd_scale': 0.0, 'locked_groups': [], 'standard_angles_rad': {},
        }))
    with pytest.raises(ValueError, match='locked_groups'):
        wc.WorkbenchControl._parse_return_mode(parse_gw, json.dumps({
            'enabled': False, 'max_error_deg': 5.0, 'max_return_torque_nm': 2.0,
            'kd_scale': 0.0, 'locked_groups': ['nonexistent_group'], 'standard_angles_rad': {},
        }))
    parsed = wc.WorkbenchControl._parse_return_mode(parse_gw, json.dumps({
        'enabled': True, 'max_error_deg': 5.0, 'max_return_torque_nm': 2.0,
        'kd_scale': 0.1, 'locked_groups': [locked_group, locked_group],
        'standard_angles_rad': {model.joint_names[0]: 0.0},
    }))
    assert parsed['enabled'] is True
    assert parsed['locked_groups'] == [locked_group]
    assert set(parsed['standard_angles_rad']) == set(model.joint_names)

    # Even with locked_groups=[], coupled groups are auto-locked and keep high stiffness.
    parsed_empty_lock = wc.WorkbenchControl._parse_return_mode(parse_gw, json.dumps({
        'enabled': True, 'max_error_deg': 5.0, 'max_return_torque_nm': 2.0,
        'kd_scale': 0.1, 'locked_groups': [],
        'standard_angles_rad': {model.joint_names[0]: 0.0},
    }))
    assert parsed_empty_lock['locked_groups'] == [locked_group]
    policy_gateway._return_mode['locked_groups'] = []
    coupled_req = wc.WorkbenchControl._build_policy_request(policy_gateway, 'return')
    coupled_by_id = {t.motor_id: t for t in coupled_req.targets}
    for lid in locked_ids:
        assert coupled_by_id[lid].kp == pytest.approx(model.policy_defaults[lid]['kp'])
        assert coupled_by_id[lid].kd == pytest.approx(model.policy_defaults[lid]['kd'])
        assert coupled_by_id[lid].max_spring_torque_nm == wc.MotorPolicyTarget.SPRING_TORQUE_KEEP


def test_gravity_excluded_direct_motor_is_skipped_and_locked_in_return_mode(tmp_path):
    driver = tmp_path / 'motor_driver.yaml'
    driver.write_text(
        'motor_hardware:\n'
        '  gravity_excluded_motor_ids: [1]\n'
        '  motors:\n'
        '    m1: {id: 1, joint: waist_yaw, command: {kp: 60.0, kd: 2.0}}\n'
        '    m2: {id: 2, joint: shoulder, command: {kp: 30.0, kd: 1.0}}\n')
    urdf = tmp_path / 'robot.urdf'
    urdf.write_text(
        '<robot name="test">'
        '<link name="base"/>'
        '<joint name="waist_yaw" type="revolute"><parent link="base"/><child link="torso"/>'
        '<limit lower="-1.0" upper="1.0" velocity="2.0" effort="10.0"/></joint>'
        '<link name="torso"/>'
        '<joint name="shoulder" type="revolute"><parent link="torso"/><child link="arm"/>'
        '<limit lower="-1.0" upper="1.0" velocity="2.0" effort="10.0"/></joint>'
        '<link name="arm"/>'
        '</robot>')
    model = wc.WorkbenchModel(str(driver), str(urdf))
    assert model.gravity_model_error == ''
    assert model.gravity_eligible_joints == ['shoulder']
    assert model.gravity_skipped_joints == ['waist_yaw']
    assert model.gravity_eligible_motor_ids == {2}
    assert model.gravity_excluded_motor_ids == {1}
    assert model.gravity_excluded_group_names == ['direct_m1']

    policy_gateway = SimpleNamespace(
        mapping=model,
        _motor_session_id=7,
        _motor_state_stamp=None,
        _policy_enabled_ids={1, 2},
        _policy_mode='default',
        _return_mode={
            'enabled': True, 'max_error_deg': 5.0, 'max_return_torque_nm': 2.0,
            'kd_scale': 0.1, 'locked_groups': [], 'standard_angles_rad': {'waist_yaw': 0.0, 'shoulder': 0.0},
        },
    )
    grav_req = wc.WorkbenchControl._build_policy_request(policy_gateway, 'gravity')
    grav_by_id = {t.motor_id: t for t in grav_req.targets}
    assert (grav_by_id[1].kp, grav_by_id[1].kd) == pytest.approx((60.0, 2.0))
    assert (grav_by_id[2].kp, grav_by_id[2].kd) == pytest.approx((0.0, 1.0 * wc.GRAVITY_KD_SCALE))

    parse_gw = SimpleNamespace(
        mapping=model, _connected_clients=1, _stopping=False,
        _controllers_ready=True, _policy_enabled_ids={1, 2}, _gravity_enabled=True,
        _measured=lambda: {name: wc.Axis(0.0) for name in model.joint_names},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: wc.rclpy.time.Time(seconds=1).to_msg(), nanoseconds=1_000_000_000)),
    )
    parsed = wc.WorkbenchControl._parse_return_mode(parse_gw, json.dumps({
        'enabled': True, 'max_error_deg': 5.0, 'max_return_torque_nm': 2.0,
        'kd_scale': 0.1, 'locked_groups': [], 'standard_angles_rad': {'waist_yaw': 0.0, 'shoulder': 0.0},
    }))
    assert parsed['locked_groups'] == ['direct_m1']

    ret_req = wc.WorkbenchControl._build_policy_request(policy_gateway, 'return')
    ret_by_id = {t.motor_id: t for t in ret_req.targets}
    assert (ret_by_id[1].kp, ret_by_id[1].kd) == pytest.approx((60.0, 2.0))
    assert ret_by_id[1].max_spring_torque_nm == wc.MotorPolicyTarget.SPRING_TORQUE_KEEP
    assert ret_by_id[2].max_spring_torque_nm == pytest.approx(2.0)


def test_ros_enable_motors_auto_enters_position_hold_and_transitions_to_gravity_or_release(graph):
    peer, gateway = graph
    gateway.mapping.policy_defaults = {
        8: {'kp': 120.0, 'kd': 3.0},
        9: {'kp': 120.0, 'kd': 3.0},
        10: {'kp': 120.0, 'kd': 2.5},
    }
    peer.publish_motor_state = True
    peer.enabled_motor_ids = set()
    assert wait_for(lambda: gateway._motor_state_received > 0.0 and gateway._mode == 'stopped')

    # Rising edge on policy_enabled immediately enters follow position-hold.
    peer.enabled_motor_ids = {8, 9, 10}
    assert wait_for(lambda: gateway._mode == 'follow' and peer.states['follow_controller'] == 'active')
    assert gateway._enable_hold is True
    assert wait_for(
        lambda: peer.follow_targets and set(peer.follow_targets[-1].name) == set(gateway.mapping.joint_names)
    )

    # Releasing hold returns to stopped and does NOT re-enter hold while enabled_motor_ids stays unchanged.
    msg = JointTrajectory()
    msg.header.frame_id = wc.RELEASE_HOLD_FRAME_ID
    peer.trajectory_pub.publish(msg)
    assert wait_for(lambda: gateway._mode == 'stopped' and peer.states['follow_controller'] == 'inactive')
    time.sleep(0.15)
    assert gateway._mode == 'stopped'

    # Disable then re-enable enters hold again, then enabling gravity transitions smoothly to zero-gravity.
    peer.enabled_motor_ids = set()
    assert wait_for(lambda: not gateway._policy_enabled_ids)
    peer.enabled_motor_ids = {8, 9, 10}
    assert wait_for(lambda: gateway._mode == 'follow' and gateway._enable_hold is True)
    peer.gravity_enabled = True
    peer.effort_gain = 1.0
    assert wait_for(lambda: gateway._mode == 'gravity' and peer.states['gravity_controller'] == 'active')
    assert peer.states['follow_controller'] == 'inactive'


def test_ros_empty_trajectory_cancel_in_enable_hold_and_follow_preserves_motors_for_playback(graph):
    peer, gateway = graph
    peer.publish_motor_state = True
    peer.enabled_motor_ids = set()
    assert wait_for(lambda: gateway._motor_state_received > 0.0 and gateway._mode == 'stopped')

    peer.enabled_motor_ids = {8, 9, 10}
    assert wait_for(lambda: gateway._mode == 'follow' and peer.states['follow_controller'] == 'active')
    assert gateway._enable_hold is True

    # Empty JointTrajectory() before playback/return-to-zero must not broadcast /control/stop or drop enable-hold.
    stops_before = len(peer.hardware_stops)
    peer.trajectory_pub.publish(JointTrajectory())
    time.sleep(0.15)
    assert len(peer.hardware_stops) == stops_before
    assert gateway._mode == 'follow'
    assert peer.states['follow_controller'] == 'active'

    # Subsequent trajectory playback proceeds without motors being disabled,
    # and holds final position on completion when gravity compensation is off
    # so /motor/command continues renewing the MCU lease.
    send_trajectory(peer, trajectory_id=41)
    assert wait_for(lambda: len(peer.goals) == 1 and gateway._mode == 'trajectory')
    assert len(peer.hardware_stops) == stops_before
    peer.outcome = 'succeeded'
    assert wait_for(
        lambda: not gateway._runs
        and gateway._last_trajectory_state is not None
        and gateway._last_trajectory_state.completed
        and not gateway._last_trajectory_state.active
    )
    assert gateway._mode == 'trajectory'
    assert peer.states['trajectory_controller'] == 'active'
    peer.outcome = None

    # Manual follow mode also ignores empty JointTrajectory() without broadcasting /control/stop.
    send_follow(peer)
    assert wait_for(lambda: gateway._mode == 'follow' and peer.states['follow_controller'] == 'active')
    peer.trajectory_pub.publish(JointTrajectory())
    time.sleep(0.15)
    assert len(peer.hardware_stops) == stops_before
    assert gateway._mode == 'follow'
    send_trajectory(peer, trajectory_id=42)
    assert wait_for(lambda: len(peer.goals) == 2 and gateway._mode == 'trajectory')
    assert len(peer.hardware_stops) == stops_before

    # Cancelling while a trajectory goal is pending acceptance must not broadcast /control/stop either.
    peer.outcome = 'succeeded'
    assert wait_for(
        lambda: not gateway._runs
        and gateway._last_trajectory_state is not None
        and gateway._last_trajectory_state.trajectory_id == 42
        and gateway._last_trajectory_state.completed
        and not gateway._last_trajectory_state.active
    )
    assert gateway._mode == 'trajectory'
    assert peer.states['trajectory_controller'] == 'active'
    peer.outcome = None
    peer.goal_gate.clear()
    send_trajectory(peer, trajectory_id=43)
    assert wait_for(lambda: len(peer.goals) == 3)
    peer.trajectory_pub.publish(JointTrajectory())
    peer.goal_gate.set()
    assert wait_for(lambda: not gateway._runs and not gateway._stopping)
    assert len(peer.hardware_stops) == stops_before


def test_single_axis_and_manual_clamp_positions_velocities_and_efforts(files):
    model = wc.WorkbenchModel(*files)
    measured = model.feedback(feedback(), NOW)

    # 1) joint_target clamps position to [-1, 1] and records clamp notice
    out = model.joint_target(joint_target(position=2.5), measured, NOW)
    assert list(out.position) == [1.0, 0.1, 0.3]
    assert '位置已钳位至软限（yaw）' in model.last_clamp_notice

    # 2) manual clamps position, velocity, and effort
    manual_msg = SimpleNamespace(
        header=feedback().header,
        count=1,
        targets=[SimpleNamespace(motor_id=10, position=-3.0, velocity=5.0, effort=-25.0)],
    )
    channels = model.manual(manual_msg, measured, NOW)
    # elbow is index 2 -> channels[6:9] are pos, vel, eff
    assert channels[6:9] == pytest.approx([-1.0, 2.0, -10.0])
    assert '位置已钳位至软限（elbow）' in model.last_clamp_notice
    assert '速度已钳位（elbow）' in model.last_clamp_notice
    assert '力矩已钳位（elbow）' in model.last_clamp_notice


def test_trajectory_clamps_waypoints_eliminates_hermite_overshoot_and_scales_overspeed(files):
    model = wc.WorkbenchModel(*files)
    measured = model.feedback(feedback(), NOW)

    # 1) Cubic trajectory with out-of-range position and huge tangent velocity -> clamped & monotone tangents
    msg = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(positions=[1.5], velocities=[5.0], time_from_start=wc.Duration(sec=1)),
        JointTrajectoryPoint(positions=[0.8], velocities=[-5.0], time_from_start=wc.Duration(sec=2)),
    ])
    res = model.joint_trajectory(msg, measured, NOW, linear=False)
    assert res.points[0].positions[0] == pytest.approx(1.0)
    assert res.points[1].positions[0] == pytest.approx(0.8)
    assert all(abs(pt.velocities[0]) <= 2.0 + 1e-7 for pt in res.points)
    assert '位置已钳位至软限（yaw）' in model.last_clamp_notice

    # 2) Overspeed linear trajectory -> globally scaled to respect vl=2.0
    fast_msg = JointTrajectory(joint_names=['yaw', 'elbow'], points=[
        JointTrajectoryPoint(positions=[1.0, 0.5], time_from_start=wc.Duration(nanosec=100_000_000)),
    ])
    scaled = model.joint_trajectory(fast_msg, measured, NOW, linear=True)
    dt_s = wc.stamp_ns(scaled.points[0].time_from_start) / 1e9
    assert dt_s >= (1.0 - 0.2) / 2.0 - 1e-7
    assert '轨迹已按速度限位降至' in model.last_clamp_notice


def test_workbench_control_publishes_and_clears_clamp_notice(graph):
    peer, gateway = graph
    send_follow(peer, value=2.5, name='yaw')
    assert wait_for(lambda: peer.status and peer.status[-1].get('mode') == 'follow'
                    and '位置已钳位至软限（yaw）' in peer.status[-1].get('clamp_notice', ''))
    assert peer.follow_targets[-1].position[0] == pytest.approx(1.0)
    peer.stop_pub.publish(Empty())
    assert wait_for(lambda: peer.status[-1].get('mode') == 'stopped'
                    and peer.status[-1].get('clamp_notice') == '')


def test_parallel_linkage_outside_cad_bounds_holds_and_allows_other_joint_motion(tmp_path):
    driver = tmp_path / 'driver.yaml'
    trans = tmp_path / 'transmissions.yaml'
    urdf = tmp_path / 'robot.urdf'
    driver.write_text(yaml.safe_dump({
        'motor_hardware': {
            'transmissions_file': 'transmissions.yaml',
            'motors': {
                'motor_07': {'id': 7},
                'motor_06': {'id': 6},
                'elbow_motor': {'id': 11, 'joint': 'elbow'},
            },
        },
    }))
    trans.write_text(yaml.safe_dump({
        'transmissions': {
            'left_shoulder': {
                'plugin': 'robot_transmission/ParallelLinkageTransmission',
                'actuators': ['motor_07', 'motor_06'],
                'joints': ['left_scapula_yaw', 'left_scapula_roll'],
                'actuator_reduction': [1, 1],
                'joint_reduction': [1, 1],
                'joint_offset': [0, 0],
                'parameters': {
                    'direct_first': '1',
                    'joint1_origin': '-0.023734029117999496 0.058999744729799873 1.3143895891740036',
                    'joint1_axis': '-2.7755575615628909e-16 1.4000000048142169e-08 1',
                    'joint2_origin': '0.0047659708720005044 0.063999745070999869 1.3346895891040036',
                    'joint2_axis': '1 1.9999999434361371e-09 0',
                    'motor1_bounds': '-1.09484 1.6708',
                    'motor2_bounds': '-0.1727 1.42881',
                    'motor2_origin': '8.4410111308032276e-05 0.094345981726635844 1.2321895236791565',
                    'motor2_axis': '0.03684063412128321 0.99932115342243166 5.3669516471318495e-08',
                    'motor2_ball': '-0.016710702247858509 0.09496514521496488 1.2213479106590506',
                    'motor2_platform': '-0.024233752095323254 0.097661617818711383 1.3279546573327374',
                    'motor2_length': '0.10690587299048561',
                },
            },
        },
    }))
    urdf.write_text(
        '<robot name="test">'
        '<link name="base_link"/><link name="a"/><link name="b"/><link name="c"/>'
        '<joint name="left_scapula_yaw" type="revolute"><parent link="base_link"/><child link="a"/>'
        '<limit lower="-0.66" upper="0.28" effort="11" velocity="3.14"/></joint>'
        '<joint name="left_scapula_roll" type="revolute"><parent link="a"/><child link="b"/>'
        '<limit lower="-0.24" upper="0.15" effort="11" velocity="3.14"/></joint>'
        '<joint name="elbow" type="revolute"><parent link="b"/><child link="c"/>'
        '<limit lower="-1.0" upper="1.0" effort="10" velocity="2.0"/></joint>'
        '</robot>'
    )
    model = wc.WorkbenchModel(str(driver), str(urdf))
    state = JointState(
        name=['left_scapula_yaw', 'left_scapula_roll', 'elbow'],
        position=[0.17328625917434692, -0.1234913831020075, 0.2],
        velocity=[0.0, 0.0, 0.0],
        effort=[0.0, 0.0, 0.0],
    )
    state.header.stamp.sec = 10
    measured = model.feedback(state, NOW)

    hold_msg = JointState(name=list(state.name), position=list(state.position), header=state.header)
    held = model.joint_target(hold_msg, measured, NOW, commanded=set())
    assert list(held.position) == pytest.approx(state.position)

    follow_msg = JointState(name=['elbow'], position=[0.4], header=state.header)
    followed = model.joint_target(follow_msg, measured, NOW, commanded={'elbow'})
    assert list(followed.position) == pytest.approx([0.17328625917434692, -0.1234913831020075, 0.4])

    traj_msg = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[0.4], velocities=[0.0], time_from_start=wc.Duration(sec=1)),
    ])
    traj = model.joint_trajectory(traj_msg, measured, NOW, linear=False)
    assert list(traj.points[-1].positions) == pytest.approx([0.17328625917434692, -0.1234913831020075, 0.4])


@pytest.mark.parametrize('graph', [{'coupled_limits': True}], indirect=True)
def test_partial_joint_trajectory_caches_across_prepare_and_execute(graph, monkeypatch):
    peer, gateway = graph
    assert wait_for(lambda: peer.trajectory_pub.get_subscription_count() == 1)

    orig_joint_trajectory = gateway.mapping.joint_trajectory
    calls = []

    def counted_joint_trajectory(*args, **kwargs):
        calls.append(1)
        return orig_joint_trajectory(*args, **kwargs)

    monkeypatch.setattr(gateway.mapping, 'joint_trajectory', counted_joint_trajectory)

    msg = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[0.4], velocities=[0.0], time_from_start=wc.Duration(sec=2)),
    ])
    msg.header.stamp = peer.get_clock().now().to_msg()
    msg.header.frame_id = 'workbench-trajectory/90456'
    peer.trajectory_pub.publish(msg)

    assert wait_for(lambda: peer.goals)
    assert len(calls) == 1
    assert list(peer.goals[0].trajectory.joint_names) == ['yaw', 'pitch', 'elbow']
    assert list(peer.goals[0].trajectory.points[-1].positions) == pytest.approx([0.2, 0.1, 0.4])

    # Uncommanded coupled workspace group must not be checked by _workspace_interval when commanded={'elbow'}.
    before = {
        'yaw': wc.Axis(0.99, 0.0),
        'pitch': wc.Axis(0.99, 0.0),
        'elbow': wc.Axis(0.3, 0.0),
    }
    after = {
        'yaw': wc.Axis(0.99, 0.0),
        'pitch': wc.Axis(0.99, 0.0),
        'elbow': wc.Axis(0.4, 0.0),
    }
    gateway.mapping._interval(before, after, 2.0, linear=False, commanded={'elbow'})


def test_partial_joint_trajectory_rebuilds_when_uncommanded_joint_drifts(files, monkeypatch):
    submitted = []
    node = SimpleNamespace(
        mapping=wc.WorkbenchModel(*files),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=NOW)),
        get_logger=lambda: SimpleNamespace(warning=lambda *a, **k: None),
        _submit=lambda mode, build, state, raw_linear=False: submitted.append(build),
        _state=lambda tid: wc.TrajectoryStateSnapshot(trajectory_id=tid),
        _id=0,
        _input_floor_ns=0,
        _runs=[],
    )
    orig_joint_trajectory = node.mapping.joint_trajectory
    calls = []

    def counted_joint_trajectory(*args, **kwargs):
        calls.append(1)
        return orig_joint_trajectory(*args, **kwargs)

    monkeypatch.setattr(node.mapping, 'joint_trajectory', counted_joint_trajectory)

    msg = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[0.4], velocities=[0.0], time_from_start=wc.Duration(sec=2)),
    ])
    msg.header.stamp.sec = 10
    msg.header.frame_id = 'workbench-trajectory/90457'
    wc.WorkbenchControl._on_joint_trajectory(node, msg)
    assert len(submitted) == 1
    build = submitted[0]

    measured = {
        'yaw': wc.Axis(0.0, 0.0),
        'pitch': wc.Axis(0.0, 0.0),
        'elbow': wc.Axis(0.0, 0.0),
    }
    out1 = build(measured, NOW)
    assert len(calls) == 1

    # Within HOLD_COMPLIANCE_RAD on uncommanded joints -> reuses cache.
    measured_jitter = {
        'yaw': wc.Axis(0.01, 0.0),
        'pitch': wc.Axis(-0.01, 0.0),
        'elbow': wc.Axis(0.0, 0.0),
    }
    out2 = build(measured_jitter, NOW)
    assert out2 is out1
    assert len(calls) == 1

    # Beyond HOLD_COMPLIANCE_RAD on uncommanded joint -> rebuilds.
    measured_drift = {
        'yaw': wc.Axis(0.05, 0.0),
        'pitch': wc.Axis(0.0, 0.0),
        'elbow': wc.Axis(0.0, 0.0),
    }
    out3 = build(measured_drift, NOW)
    assert out3 is not out1
    assert len(calls) == 2


def test_workbench_control_main_uses_single_threaded_executor(monkeypatch):
    events = []

    class FakeExecutor:
        def add_node(self, node):
            events.append(('add_node', node))

        def spin(self):
            events.append(('spin',))

        def shutdown(self):
            events.append(('shutdown',))

    class FakeNode:
        _action = SimpleNamespace(destroy=lambda: events.append(('destroy_action',)))

        def destroy_node(self):
            events.append(('destroy_node',))

    monkeypatch.setattr(wc.rclpy, 'init', lambda args=None: events.append(('init',)))
    monkeypatch.setattr(wc.rclpy, 'try_shutdown', lambda: events.append(('shutdown_rclpy',)))
    monkeypatch.setattr(wc, 'WorkbenchControl', lambda: FakeNode())
    monkeypatch.setattr(wc, 'SingleThreadedExecutor', FakeExecutor)

    wc.main([])
    assert ('spin',) in events
    assert not hasattr(wc, 'MultiThreadedExecutor')


def test_joint_trajectory_accepts_and_scales_quintic_accelerations(files):
    model = wc.WorkbenchModel(*files)
    measured = model.feedback(feedback(), NOW)

    # Valid C2 quintic trajectory (P + V + A) passes through intact
    ok_msg = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(
            positions=[0.3], velocities=[0.0], accelerations=[0.0],
            time_from_start=wc.Duration(sec=1)),
        JointTrajectoryPoint(
            positions=[0.6], velocities=[0.4], accelerations=[0.2],
            time_from_start=wc.Duration(sec=2)),
        JointTrajectoryPoint(
            positions=[0.8], velocities=[0.0], accelerations=[0.0],
            time_from_start=wc.Duration(sec=3)),
    ])
    res = model.joint_trajectory(ok_msg, measured, NOW, linear=False)
    assert all(len(pt.accelerations) == 3 for pt in res.points)
    assert res.points[1].velocities[0] == pytest.approx(0.4)
    assert res.points[1].accelerations[0] == pytest.approx(0.2)
    assert res.points[1].accelerations[1:] == pytest.approx([0.0, 0.0])

    # Overspeed quintic trajectory (well within position bounds) scales time by s, V by 1/s, A by 1/s^2
    fast_msg = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(
            positions=[0.0], velocities=[0.0], accelerations=[0.0],
            time_from_start=wc.Duration(sec=1)),
        JointTrajectoryPoint(
            positions=[0.35], velocities=[1.8], accelerations=[0.5],
            time_from_start=wc.Duration(sec=1, nanosec=100_000_000)),
        JointTrajectoryPoint(
            positions=[0.7], velocities=[0.0], accelerations=[0.0],
            time_from_start=wc.Duration(sec=1, nanosec=200_000_000)),
    ])
    scaled = model.joint_trajectory(fast_msg, measured, NOW, linear=False)
    dt_orig = 0.1
    dt_scaled = (wc.stamp_ns(scaled.points[1].time_from_start)
                 - wc.stamp_ns(scaled.points[0].time_from_start)) / 1e9
    ratio = dt_scaled / dt_orig
    assert ratio > 1.5
    assert scaled.points[1].velocities[0] == pytest.approx(1.8 / ratio, rel=1e-2)
    assert scaled.points[1].accelerations[0] == pytest.approx(0.5 / (ratio * ratio), rel=1e-2)
    assert '轨迹已按速度限位降至' in model.last_clamp_notice


def test_joint_trajectory_rejects_invalid_quintic_inputs(files):
    model = wc.WorkbenchModel(*files)
    measured = model.feedback(feedback(), NOW)

    # Linear trajectory must reject accelerations
    lin_msg = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(
            positions=[0.4], velocities=[0.0], accelerations=[0.0],
            time_from_start=wc.Duration(sec=1)),
    ])
    with pytest.raises(ValueError, match='线性轨迹不支持 acceleration'):
        model.joint_trajectory(lin_msg, measured, NOW, linear=True)

    # Partial accelerations across waypoints must be rejected
    partial_msg = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(
            positions=[0.4], velocities=[0.0], accelerations=[0.0],
            time_from_start=wc.Duration(sec=1)),
        JointTrajectoryPoint(
            positions=[0.6], velocities=[0.0],
            time_from_start=wc.Duration(sec=2)),
    ])
    with pytest.raises(ValueError, match='同时提供或省略 acceleration'):
        model.joint_trajectory(partial_msg, measured, NOW, linear=False)

    # Non-finite acceleration must be rejected
    nan_msg = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(
            positions=[0.4], velocities=[0.0], accelerations=[math.nan],
            time_from_start=wc.Duration(sec=1)),
    ])
    with pytest.raises(ValueError):
        model.joint_trajectory(nan_msg, measured, NOW, linear=False)


def test_joint_trajectory_quintic_overshoot_damping_and_local_coupled_preservation(coupled_files):
    model = wc.WorkbenchModel(*coupled_files)
    state = feedback()
    state.position = [-0.4, -0.4, 0.0]
    state.velocity = [0.0, 0.0, 0.0]
    measured = model.feedback(state, NOW)

    # 1) Huge acceleration near soft upper limit (+1.0) causes quintic overshoot -> safely damped
    overshoot_msg = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(
            positions=[0.95], velocities=[0.0], accelerations=[0.0],
            time_from_start=wc.Duration(sec=1)),
        JointTrajectoryPoint(
            positions=[0.98], velocities=[0.0], accelerations=[50.0],
            time_from_start=wc.Duration(sec=2)),
        JointTrajectoryPoint(
            positions=[0.95], velocities=[0.0], accelerations=[0.0],
            time_from_start=wc.Duration(sec=3)),
    ])
    safe_res = model.joint_trajectory(overshoot_msg, measured, NOW, linear=False)
    assert safe_res.points[1].accelerations[2] == pytest.approx(0.0)

    # 2) Coupled CAD overshoot on segment 2->3 only damps segment 2->3 endpoints,
    #    preserving smooth non-zero velocity & acceleration on earlier segment 0->1.
    # Invalid corner is around (yaw > 0.5, pitch > 0.5) in coupled_files fixture.
    coupled_msg = JointTrajectory(joint_names=['yaw', 'pitch'], points=[
        JointTrajectoryPoint(
            positions=[-0.2, -0.2], velocities=[0.2, 0.2], accelerations=[0.1, 0.1],
            time_from_start=wc.Duration(sec=1)),
        JointTrajectoryPoint(
            positions=[0.0, 0.0], velocities=[0.2, 0.2], accelerations=[0.05, 0.05],
            time_from_start=wc.Duration(sec=2)),
        JointTrajectoryPoint(
            positions=[0.5, 0.5], velocities=[0.5, 0.5], accelerations=[0.0, 0.0],
            time_from_start=wc.Duration(sec=3)),
        JointTrajectoryPoint(
            positions=[0.5, 0.5], velocities=[-0.5, -0.5], accelerations=[0.0, 0.0],
            time_from_start=wc.Duration(sec=4)),
    ])
    coupled_res = model.joint_trajectory(coupled_msg, measured, NOW, linear=False)
    # Earlier smooth waypoint (index 0) retains its non-zero velocity & acceleration!
    assert coupled_res.points[0].velocities[0] == pytest.approx(0.2)
    assert coupled_res.points[0].accelerations[0] == pytest.approx(0.1)
    # Offending boundary endpoints (index 2 & 3) were locally damped so the bulge stays valid
    assert abs(coupled_res.points[2].velocities[0]) < 0.5
    assert abs(coupled_res.points[3].velocities[0]) < 0.5
    assert '耦合关节已投影至可行域' in model.last_clamp_notice


def test_poll_gravity_params_reads_and_publishes_collision_status(coupled_files):
    model = wc.WorkbenchModel(*coupled_files)
    measured = {name: wc.Axis(0.0) for name in model.joint_names}
    published = []
    captured_requests = []

    class _FakeFuture:
        def done(self):
            return True

    def _call_async(req):
        captured_requests.append(list(req.names))
        return _FakeFuture()

    watch_callbacks = []

    def _watch(_future, _epoch, _label, cb, **_kw):
        watch_callbacks.append(cb)

    gateway = SimpleNamespace(
        mapping=model, _measured=lambda: measured, _follow_targets={},
        model_name='robot2', _mode='stopped', _reason='', _reject='',
        _gravity_enabled=None, _effort_gain=None, _collision_enabled=None,
        _collision_configured=None, _joint_effort_gains={}, _locked_joints=[],
        _active=[], _controllers_ready=True, _runs=[], _stop_policy_id=0,
        _busy=False, _stopping=False, _params_future=None,
        _last_status_json=None, _last_dynamic_limits=None,
        _last_trajectory_state=wc.TrajectoryStateSnapshot(),
        config_file=coupled_files[0], get_fully_qualified_name=lambda: '/workbench_control',
        _params=SimpleNamespace(service_is_ready=lambda: True, call_async=_call_async),
        _watch=_watch,
        _try_enter_idle_mode=lambda: None,
        _status_pub=SimpleNamespace(publish=lambda msg: published.append(json.loads(msg.data))),
        _transmission_pub=SimpleNamespace(publish=lambda _msg: None),
    )
    gateway._publish_status = lambda *, only_if_changed=False: wc.WorkbenchControl._publish_status(
        gateway, only_if_changed=only_if_changed
    )

    wc.WorkbenchControl._poll_gravity_params(gateway)
    assert captured_requests == [[
        'enabled', 'effort_gain', 'locked_joints',
        *(f'joint_effort_gains.{j}' for j in model.joint_names),
        'collision_enabled', 'collision_urdf_file',
    ]]

    resp_on = SimpleNamespace(values=[
        ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False),
        ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=1.0),
        ParameterValue(type=ParameterType.PARAMETER_STRING_ARRAY, string_array_value=[]),
        *(ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=-1.0) for _ in model.joint_names),
        ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True),
        ParameterValue(type=ParameterType.PARAMETER_STRING, string_value='/tmp/robot2.rl.urdf'),
    ])
    watch_callbacks[-1](resp_on)
    assert gateway._collision_enabled is True
    assert gateway._collision_configured is True
    assert published[-1]['collision_enabled'] is True
    assert published[-1]['collision_available'] is True

    resp_no_urdf = SimpleNamespace(values=[
        ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False),
        ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=1.0),
        ParameterValue(type=ParameterType.PARAMETER_STRING_ARRAY, string_array_value=[]),
        *(ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=-1.0) for _ in model.joint_names),
        ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False),
        ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=''),
    ])
    watch_callbacks[-1](resp_no_urdf)
    assert gateway._collision_enabled is False
    assert gateway._collision_configured is False
    assert published[-1]['collision_enabled'] is False
    assert published[-1]['collision_available'] is False

    wc.WorkbenchControl._unknown_parameters(gateway)
    assert gateway._collision_enabled is None
    assert gateway._collision_configured is None


def test_trajectory_cache_lipschitz_reuse_and_invalidation(files):
    model = wc.WorkbenchModel(*files)
    measured = {name: wc.Axis(0.0) for name in model.joint_names}

    class _FakePusher:
        def __init__(self):
            self.active_pair_joints = set(model.joint_names) | {'torso_ext', 'head_ext'}
            self.lever_radius = {n: 0.5 for n in self.active_pair_joints}
            self.interior_worst_d = 0.025  # 25 mm -> 5.3 mm slack above 19.7 mm threshold
            self.live_d = 0.030
            self.full_verify_calls = 0
            self.seg_verify_calls = 0

        def resolve_active_view_key(self, pose, *, adaptive_subset=True):
            return frozenset(
                n for n, v in pose.items()
                if n in self.active_pair_joints and math.isfinite(v)
            )

        def min_distance(self, pose, *, require_full_state=False, adaptive_subset=False):
            return self.live_d

        def verify_segment_clearance(self, *args, **kwargs):
            self.seg_verify_calls += 1
            return True, self.live_d

        def verify_trajectory_clearance_detailed(self, *args, **kwargs):
            self.full_verify_calls += 1
            base_pose = kwargs.get('base_pose') or {}
            vkey = self.resolve_active_view_key(base_pose, adaptive_subset=True)
            return True, min(self.live_d, self.interior_worst_d), 1, self.interior_worst_d, vkey, dict(self.lever_radius)

    pusher = _FakePusher()
    model.collision_pusher = pusher
    model._last_measured_full = {'torso_ext': 0.10, 'head_ext': 0.0}

    captured = {}

    def _capture_submit(mode, build, state=None, *, raw_linear=False):
        captured['build'] = build
        return True

    gateway = SimpleNamespace(
        mapping=model,
        _id=0,
        _runs=[],
        _input_floor_ns=0,
        _pending_enable_hold=False,
        _state=lambda tid: wc.TrajectoryStateSnapshot(trajectory_id=tid),
        _reject_input=lambda *a, **kw: pytest.fail(f'unexpected reject: {a}'),
        _submit=_capture_submit,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=NOW)),
        get_logger=lambda: SimpleNamespace(warning=lambda _m: None),
    )

    msg = JointTrajectory(
        joint_names=['elbow'],
        points=[
            JointTrajectoryPoint(positions=[0.1], velocities=[0.0], time_from_start=wc.Duration(sec=1)),
            JointTrajectoryPoint(positions=[0.2], velocities=[0.0], time_from_start=wc.Duration(sec=2)),
        ],
    )
    msg.header.frame_id = 'workbench-trajectory/42'
    msg.header.stamp = wc.Time(sec=NOW // 10**9, nanosec=NOW % 10**9)

    wc.WorkbenchControl._on_joint_trajectory(gateway, msg)
    build = captured['build']

    # Initial build populates cache (1 full verification)
    out1 = build(measured, NOW, dry_run=True)
    assert pusher.full_verify_calls == 1
    assert pusher.seg_verify_calls == 0

    # (a) 1e-4 rad encoder jitter on uncontrolled joint reuses cache (no full re-verify; segment 0 re-verified)
    model._last_measured_full['torso_ext'] = 0.1001
    out2 = build(measured, NOW, dry_run=True)
    assert out2 is out1
    assert pusher.full_verify_calls == 1
    assert pusher.seg_verify_calls >= 1

    # (b) Drift that eats remaining Lipschitz clearance budget invalidates cache
    # Remaining budget = 10.05 mm - 9.7 mm = 0.35 mm; with R=0.5 m and dq=1e-3 rad -> 0.5 mm loss > 0.35 mm
    pusher.interior_worst_d = 0.01005
    model._last_measured_full['torso_ext'] = 0.12  # > 2e-3 rad forces refresh with tight 10.05 mm cert
    build(measured, NOW, dry_run=True)
    prev_full = pusher.full_verify_calls
    model._last_measured_full['torso_ext'] = 0.1210  # within 2e-3 rad cap, but 0.5 mm Lipschitz loss exceeds budget
    build(measured, NOW, dry_run=True)
    assert pusher.full_verify_calls == prev_full + 1

    # Refresh with comfortable margin for (c) and (d)
    pusher.interior_worst_d = 0.020
    model._last_measured_full = {'torso_ext': 0.10, 'head_ext': 0.0}
    build(measured, NOW, dry_run=True)
    prev_full = pusher.full_verify_calls

    # (c) Active view key change (uncontrolled joint disappears) invalidates cache
    model._last_measured_full = {'torso_ext': 0.10}
    build(measured, NOW, dry_run=True)
    assert pusher.full_verify_calls == prev_full + 1
    prev_full = pusher.full_verify_calls

    # (d) Live start entering 1cm cushion invalidates cache so segment-0 recovery stretch runs
    pusher.live_d = 0.008
    build(measured, NOW, dry_run=True)
    assert pusher.full_verify_calls == prev_full + 1


def test_execute_refreshes_run_total_ms_and_first_point_ms_after_stretch(files):
    model = wc.WorkbenchModel(*files)
    measured = {name: wc.Axis(0.0) for name in model.joint_names}
    run = wc.Run(wc.TrajectoryStateSnapshot(trajectory_id=7, total_ms=2000, first_point_ms=1000), epoch=1)
    sent_goals = []

    def _stretched_build(_measured, _now, *, dry_run=False):
        return JointTrajectory(
            joint_names=list(model.joint_names),
            points=[
                JointTrajectoryPoint(positions=[0.0] * len(model.joint_names), time_from_start=wc.Duration(sec=4)),
                JointTrajectoryPoint(positions=[0.1] * len(model.joint_names), time_from_start=wc.Duration(sec=6)),
            ],
        )

    gateway = SimpleNamespace(
        mapping=model,
        motion_names=['trajectory_controller', 'gravity_controller', 'follow_controller'],
        _controllers=lambda _resp, _mode: (
            {
                'trajectory_controller': SimpleNamespace(state='active'),
                'gravity_controller': SimpleNamespace(state='active'),
                'follow_controller': SimpleNamespace(state='inactive'),
            },
            ['trajectory_controller', 'gravity_controller'],
        ),
        _measured=lambda: measured,
        _action=SimpleNamespace(
            server_is_ready=lambda: True,
            send_goal_async=lambda goal, feedback_callback=None: (sent_goals.append(goal) or object()),
        ),
        _locked=lambda fn: fn,
        _watch=lambda *a, **kw: None,
        _publish_status=lambda: None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=NOW)),
        _active=[],
        _clamp_notice='',
        _reason='',
    )

    wc.WorkbenchControl._execute(gateway, None, 'trajectory', _stretched_build, run, epoch=1)
    assert len(sent_goals) == 1
    assert run.state.first_point_ms == 4000
    assert run.state.total_ms == 6000


def test_on_joint_target_rolls_back_follow_guard_when_publish_rejected(files):
    """If _publish_follow rejects a certified target (e.g. RT slack exceeded), FollowCollisionGuard must roll back."""
    model = wc.WorkbenchModel(*files)
    measured = {name: wc.Axis(0.0) for name in model.joint_names}
    guard_state = {'last_safe': {'yaw': 0.1}, 'restored': 0}

    class _FakeGuard:
        last_rt_publish_slack_ns = 80_000_000

        def snapshot(self):
            return {'last_safe': dict(guard_state['last_safe'])}

        def restore(self, snap):
            guard_state['last_safe'] = dict(snap['last_safe'])
            guard_state['restored'] += 1

        def guard(self, requested, *_args, dry_run=False, **_kwargs):
            if not dry_run:
                guard_state['last_safe'] = {k: float(v) for k, v in requested.items()}
            return dict(requested), False, False

    model.follow_collision_guard = _FakeGuard()
    clock_ticks = iter([NOW, NOW + 120_000_000])  # 120ms > 80ms RT publish slack
    rejected = []
    published = []

    gateway = SimpleNamespace(
        mapping=model,
        _connected_clients=1,
        _stopping=False,
        _busy=False,
        _mode='follow',
        _active=['follow_controller'],
        _pending_follow=None,
        _follow_targets={'yaw': wc.Axis(0.1)},
        _follow_commanded={'yaw'},
        _follow_stamp=NOW - 50_000_000,
        _input_floor_ns=0,
        _last_published_follow_ns=NOW - 50_000_000,
        _follow_target_history=wc.deque(maxlen=16),
        _follow_pub=SimpleNamespace(
            get_subscription_count=lambda: 1,
            publish=lambda msg: published.append(msg),
        ),
        _measured=lambda: measured,
        _follow_controller_state=lambda _now: None,
        _reject_input=lambda err, state=None: rejected.append(str(err)),
        _fail=lambda err: (_ for _ in ()).throw(AssertionError(f'unexpected _fail: {err}')),
        _publish_status=lambda **kw: None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=next(clock_ticks))),
    )
    gateway._publish_follow = lambda out: wc.WorkbenchControl._publish_follow(gateway, out)

    msg = joint_target(stamp=NOW, name='yaw', position=0.35)
    wc.WorkbenchControl._on_joint_target(gateway, msg)

    assert not published
    assert len(rejected) == 1 and '实时推演时间窗' in rejected[0]
    assert guard_state['restored'] == 1
    assert guard_state['last_safe'] == {'yaw': 0.1}
    assert gateway._follow_targets['yaw'].position == pytest.approx(0.1)


def test_follow_history_eviction_and_malformed_frame_id_disable_rt_anchor():
    """P0 regression: evicted unconfirmed history or malformed frame_id must disable RT anchor."""
    import threading
    from types import SimpleNamespace
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import JointState

    now_ns = 10_000_000_000
    ctrl = wc.WorkbenchControl.__new__(wc.WorkbenchControl)
    ctrl._feedback_lock = threading.Lock()
    ctrl._input_floor_ns = 0
    ctrl._last_published_follow_ns = 0
    ctrl._follow_target_history = wc.deque(maxlen=16)
    ctrl._follow_history_evicted_max_ns = 0
    ctrl._follow_pub = SimpleNamespace(get_subscription_count=lambda: 1, publish=lambda _m: None)
    ctrl._pending_follow = None
    ctrl.mapping = SimpleNamespace(follow_collision_guard=None)
    pub_t = [now_ns]
    ctrl.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=pub_t[0]))

    # Publish 17 targets so the oldest unconfirmed target is evicted from maxlen=16 deque.
    for i in range(17):
        t_i = now_ns + (i + 1) * 8_000_000
        pub_t[0] = t_i
        msg = JointState(name=['j1', 'j2'], position=[-0.12 if i == 0 else 0.0, 0.14])
        msg.header.stamp = Time(sec=t_i // 10**9, nanosec=t_i % 10**9)
        ctrl._publish_follow(msg)

    assert ctrl._follow_history_evicted_max_ns == now_ns + 8_000_000

    # Feedback with frame_id='0' (still on pre-eviction target) MUST return None!
    sample = JointState(name=['j1', 'j2'], position=[0.0, 0.14], velocity=[0.0, 0.0])
    sample.header.stamp = Time(sec=pub_t[0] // 10**9, nanosec=pub_t[0] % 10**9)
    sample.header.frame_id = '0'
    ctrl._follow_cmd_state_sample = sample
    ctrl._follow_cmd_state_received = time.monotonic()
    assert ctrl._follow_controller_state(pub_t[0] + 5_000_000) is None

    # Feedback with malformed frame_id MUST also return None (even without eviction).
    ctrl._follow_history_evicted_max_ns = 0
    sample.header.frame_id = 'corrupt'
    assert ctrl._follow_controller_state(pub_t[0] + 5_000_000) is None


def test_return_to_follow_rejected_publish_does_not_leak_pending_target(files):
    """P1 regression: rejected non-direct follow publish from return mode must not leak pending joint."""
    from types import SimpleNamespace

    model = wc.WorkbenchModel(*files)
    measured = {n: wc.Axis(0.0) for n in model.joint_names}
    guard_state = {'restored': 0}

    class _FakeGuard:
        last_rt_publish_slack_ns = 80_000_000

        def snapshot(self):
            return {'ok': True}

        def restore(self, _snap):
            guard_state['restored'] += 1

        def guard(self, requested, *_a, **_kw):
            return dict(requested), False, False

    model.follow_collision_guard = _FakeGuard()
    rejected = []
    submitted = []
    ctrl = SimpleNamespace(
        mapping=model,
        _connected_clients=1,
        _stopping=False,
        _busy=False,
        _mode='return',
        _active=['follow_controller'],
        _pending_follow=None,
        _pending_follow_targets=None,
        _pending_follow_commanded=None,
        _pending_follow_stamp=0,
        _follow_targets={},
        _follow_commanded=set(),
        _follow_stamp=0,
        _input_floor_ns=0,
        _last_published_follow_ns=NOW - 100_000_000,  # non-zero from prior return mode
        _follow_target_history=wc.deque(maxlen=16),
        _follow_history_evicted_max_ns=0,
        _enable_hold=False,
        _pending_enable_hold=False,
        _clamp_notice='',
        _follow_pub=SimpleNamespace(get_subscription_count=lambda: 1, publish=lambda _m: None),
        _measured=lambda: measured,
        _follow_controller_state=lambda _now: None,
        _reject_input=lambda err, state=None: rejected.append(str(err)),
        _clear_return_mode_state=lambda: None,
        _clear_follow=lambda: None,
        _submit=lambda mode, build: (submitted.append((mode, build)), True)[1],
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=NOW)),
        get_logger=lambda: SimpleNamespace(info=lambda _s: None),
    )
    ctrl._publish_follow = lambda out: wc.WorkbenchControl._publish_follow(ctrl, out)
    ctrl._build_follow = lambda meas, now, dry_run=False: wc.WorkbenchControl._build_follow(ctrl, meas, now, dry_run=dry_run)

    # 1) Incoming yaw target while in return mode stages pending target without polluting _follow_targets.
    wc.WorkbenchControl._on_joint_target(ctrl, joint_target(stamp=NOW, name='yaw', position=0.3))
    assert ctrl._follow_targets == {}
    assert ctrl._follow_commanded == set()
    assert ctrl._pending_follow_commanded == {'yaw'}

    # 2) Simulate _execute rejecting publish (120ms > 80ms RT slack): pending state cleared, _follow_* stays empty!
    ctrl.motion_names = ['follow_controller']
    ctrl._controllers = lambda _r, _m: ({'follow_controller': SimpleNamespace(state='active')}, ['follow_controller'])
    exec_ticks = iter([NOW, NOW + 120_000_000])
    ctrl.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=next(exec_ticks)))
    wc.WorkbenchControl._execute(ctrl, None, 'follow', ctrl._build_follow, None, 1)
    assert len(rejected) == 1
    assert guard_state['restored'] == 1
    assert ctrl._follow_targets == {}
    assert ctrl._follow_commanded == set()
    assert ctrl._pending_follow_targets is None











