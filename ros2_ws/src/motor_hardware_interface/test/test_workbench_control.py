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
    with pytest.raises(ValueError, match='组合超出'):
        model.joint_target(target, measured, NOW)
    with pytest.raises(ValueError, match='组合超出'):
        model.joint_trajectory(JointTrajectory(joint_names=['yaw', 'pitch'], points=[
            JointTrajectoryPoint(positions=[.5, .6], time_from_start=wc.Duration(sec=1)),
        ]), measured, NOW)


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
def test_joint_trajectory_rejects_coupled_path_crossing_invalid_grid(coupled_files, linear):
    model = wc.WorkbenchModel(*coupled_files)
    model.workspace.groups['wrist'][3][2, 2] = False
    state = feedback()
    state.position = [-.5, -.5, .3]
    state.velocity = [0., 0., 0.]
    message = JointTrajectory(joint_names=['yaw', 'pitch'], points=[
        JointTrajectoryPoint(positions=[.5, .5], velocities=[0., 0.],
                             time_from_start=wc.Duration(sec=2)),
    ])
    with pytest.raises(ValueError, match='插值.*组合超出'):
        model.joint_trajectory(message, model.feedback(state, NOW), NOW, linear=linear)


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
    with pytest.raises(ValueError, match='组合超出'):
        model.joint_target(target, measured, NOW)
    message.position[0] = .5 + 10 * model.position_tolerance['yaw']
    measured = model.feedback(message, NOW)
    with pytest.raises(ValueError, match='组合超出'):
        model.active_limits({name: axis.position for name, axis in measured.items()})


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
    with pytest.raises(ValueError):
        model.joint_trajectory(message, model.feedback(state, NOW), NOW)


@pytest.mark.parametrize('change', ['shape', 'duplicate', 'unknown', 'time', 'position',
                                  'velocity', 'effort', 'nan', 'speed', 'acceleration'])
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
    elif change == 'position':
        point.positions = [1.1]
    elif change == 'velocity':
        point.velocities = [2.1]
    elif change == 'effort':
        point.effort = [.1]
    elif change == 'nan':
        point.positions = [math.nan]
    elif change == 'speed':
        point.time_from_start = wc.Duration(nanosec=10_000_000)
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
        self.create_service(SetParametersAtomically,
            '/micro_ros_system_micro_ros_system/set_parameters_atomically',
            self.set_hardware_limits, callback_group=group)
        self.create_timer(.02, self.publish_state)

    def set_hardware_limits(self, request, response):
        self.limit_requests.append(copy.deepcopy(request))
        time.sleep(self.limits_delay)
        response.result = SetParametersResult(successful=self.limits_ok,
            reason='' if self.limits_ok else '硬件限位更新被拒绝')
        return response

    def publish_state(self):
        if self.publish_feedback:
            self.state_pub.publish(feedback(self.get_clock().now().nanoseconds))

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
        response.values = [ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False),
                           ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=.75)]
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
def test_ros_dynamic_limits_cannot_be_overwritten_with_static_parameters(graph):
    peer, gateway = graph
    reply = gateway.set_parameters_atomically([Parameter('joint_limits_json', value=json.dumps({
        'model': 'test', 'joint_limits': {'yaw': {'lower': -2., 'upper': 2.}},
    }))])
    assert not reply.successful
    assert '动态' in reply.reason
    assert not peer.limit_requests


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
        with pytest.raises(ValueError, match='限位'):
            gateway.mapping.joint_trajectory(trajectory(.6), gateway._measured(),
                                            gateway.get_clock().now().nanoseconds)
        gateway._busy = True
        assert not submit(-.4, .4).successful
        gateway._busy = False
        gateway._active = ['trajectory_controller']
        assert not submit(-.4, .4).successful
        gateway._active = []
    assert gateway.mapping.limits['yaw'] == (-.5, .5, 2., 10.)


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


@pytest.mark.parametrize('invalid', ['duplicate', 'unknown', 'length', 'nan', 'limit', 'stale', 'velocity'])
def test_joint_target_rejects_invalid_input(files, invalid):
    model = wc.WorkbenchModel(*files)
    message = joint_target()
    if invalid == 'duplicate': message.name = ['yaw', 'yaw']; message.position = [.1, .2]
    if invalid == 'unknown': message.name = ['missing']
    if invalid == 'length': message.position = []
    if invalid == 'nan': message.position = [math.nan]
    if invalid == 'limit': message.position = [2.]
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
    # 3) 超过 HOLD_COMPLIANCE_RAD (0.02) 或显式指令越限仍被拒绝
    bad_target = JointState(name=['elbow'], position=[1.001], header=state.header)
    with pytest.raises(ValueError, match='限位'):
        model.joint_target(bad_target, measured, NOW)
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

    bad_target_msg = JointTrajectory(joint_names=['elbow'], points=[
        JointTrajectoryPoint(positions=[1.001], velocities=vels,
                             time_from_start=wc.Duration(sec=0)),
        JointTrajectoryPoint(positions=[1.005], velocities=vels,
                             time_from_start=wc.Duration(sec=2)),
    ])
    with pytest.raises(ValueError, match='限位'):
        model.joint_trajectory(bad_target_msg, measured, NOW, linear=linear)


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

    bad_coupled_msg = JointTrajectory(joint_names=['yaw'], points=[
        JointTrajectoryPoint(positions=[1.005], velocities=vels,
                             time_from_start=wc.Duration(sec=2)),
    ])
    with pytest.raises(ValueError, match='限位'):
        model.joint_trajectory(bad_coupled_msg, rec_measured, NOW, linear=linear)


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



