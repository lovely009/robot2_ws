"""模型反馈只读起停与发布者交接；不启动节点或 systemd。"""
from pathlib import Path

import pytest

from conftest import FakeSystemd
from bench_manager.feedback_manager import FirmwareFeedbackManager
from bench_manager.systemd_units import SystemdUnits, UNIT_FEEDBACK


FeedbackSetup = tuple[FirmwareFeedbackManager, FakeSystemd]


@pytest.fixture
def clock(monkeypatch):
    now = [100.]
    monkeypatch.setattr('bench_manager.feedback_manager.time.monotonic', lambda: now[0])
    return now


@pytest.fixture
def setup_feedback(tmp_path: Path) -> FeedbackSetup:
    for name in ('arm_a', 'arm_b'):
        model = tmp_path / name
        (model / 'config').mkdir(parents=True)
        (model / 'urdf').mkdir()
        (model / 'config' / 'motor_driver.yaml').write_text(
            'motor_hardware:\n  motors:\n    m1: {id: 1, joint: elbow}\n')
        (model / 'urdf' / f'{name}.urdf').write_text(
            '<robot name="arm"><link name="base"/><link name="tip"/>'
            '<joint name="elbow" type="continuous"><parent link="base"/>'
        '<child link="tip"/><limit velocity="1" effort="10"/></joint></robot>')
    fake = FakeSystemd({UNIT_FEEDBACK: {'LoadState': 'not-found'}})
    return FirmwareFeedbackManager(tmp_path, SystemdUnits(runner=fake)), fake


def _settle(manager, clock, model='arm_a', **context):
    manager.reconcile(model, **context)
    clock[0] += 1.5
    manager.reconcile(model, **context)


@pytest.fixture
def inventory_feedback(setup_feedback):
    manager, fake = setup_feedback
    model = manager.models_root / 'arm_a'
    (model / 'config/motor_driver.yaml').write_text(
        'motor_hardware:\n  motors:\n'
        '    m1: {id: 1, joint: elbow}\n'
        '    m2: {id: 2, joint: wrist}\n')
    (model / 'urdf/arm_a.urdf').write_text(
        '<robot name="arm"><joint name="elbow" type="continuous"/>'
        '<joint name="wrist" type="continuous"/></robot>')
    return manager, fake


def test_inventory_start_waits_for_motors_to_finish_arriving(inventory_feedback, clock):
    manager, fake = inventory_feedback
    manager.reconcile('arm_a', agent_running=True, motor_ids=[2], session_id=100)
    assert manager.status()['state'] == 'stopped'
    clock[0] = 100.5
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=100)
    clock[0] = 101.5
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=100)
    assert not [c for c in fake.commands() if c[0] == 'systemd-run']
    clock[0] = 102.
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=100)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    assert 'motor_ids:=1,2' in starts[0]
    assert 'start_controllers:=false' in starts[0]


@pytest.mark.parametrize('missing', [[2], []])
def test_brief_inventory_dropout_keeps_existing_session(inventory_feedback, clock, missing):
    manager, fake = inventory_feedback
    stops = []
    manager._stop_control = lambda: stops.append(clock[0])
    _settle(manager, clock, agent_running=True, motor_ids=[1, 2], session_id=100)
    before = len(stops)
    clock[0] = 102.
    manager.reconcile('arm_a', agent_running=True, motor_ids=missing, session_id=100)
    assert manager.status()['state'] == 'running'
    clock[0] = 102.5
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=100)
    assert len(stops) == before
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1
    assert manager.status()['motor_ids'] == '1,2'


@pytest.mark.parametrize('initial,changed', [([1, 2], [2]), ([2], [1, 2])])
def test_persistent_inventory_change_replaces_session_once(inventory_feedback, clock, initial, changed):
    manager, fake = inventory_feedback
    stops = []
    manager._stop_control = lambda: stops.append(len(fake.commands()))
    _settle(manager, clock, agent_running=True, motor_ids=initial, session_id=100)
    before = len(stops)
    clock[0] = 102.
    manager.reconcile('arm_a', agent_running=True, motor_ids=changed, session_id=100)
    clock[0] = 103.
    manager.reconcile('arm_a', agent_running=True, motor_ids=changed, session_id=100)
    assert len(stops) == before
    clock[0] = 103.5
    manager.reconcile('arm_a', agent_running=True, motor_ids=changed, session_id=100)
    manager.reconcile('arm_a', agent_running=True, motor_ids=changed, session_id=100)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 2
    assert len(stops) == before + 1
    assert stops[-1] < fake.commands().index(starts[-1])
    assert manager.status()['motor_ids'] == ','.join(map(str, changed))
    assert all('start_controllers:=false' in c for c in starts)


def test_persistent_empty_inventory_stops_session_once(inventory_feedback, clock):
    manager, fake = inventory_feedback
    stops = []
    manager._stop_control = lambda: stops.append(clock[0])
    _settle(manager, clock, agent_running=True, motor_ids=[1, 2], session_id=100)
    before = len(stops)
    clock[0] = 102.
    manager.reconcile('arm_a', agent_running=True, motor_ids=[], session_id=100)
    assert manager.status()['state'] == 'running'
    clock[0] = 103.5
    manager.reconcile('arm_a', agent_running=True, motor_ids=[], session_id=100)
    manager.reconcile('arm_a', agent_running=True, motor_ids=[], session_id=100)
    assert manager.status()['state'] == 'stopped'
    assert len(stops) == before + 1
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1


def test_new_mcu_session_stops_old_control_before_settling(inventory_feedback, clock):
    manager, fake = inventory_feedback
    stops = []
    manager._stop_control = lambda: stops.append(clock[0])
    _settle(manager, clock, agent_running=True, motor_ids=[1, 2], session_id=100)
    before = len(stops)
    clock[0] = 102.
    manager.reconcile('arm_a', agent_running=True, motor_ids=[2], session_id=101)
    assert manager.status()['state'] == 'stopped'
    assert len(stops) == before + 1
    clock[0] = 102.5
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=101)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1
    clock[0] = 104.
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=101)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 2
    assert 'motor_ids:=1,2' in starts[-1]
    assert manager.status()['session_id'] == '101'
    assert all('start_controllers:=false' in c for c in starts)


@pytest.mark.parametrize('session', [0, 100])
def test_restart_adopts_live_inventory_without_stopping(inventory_feedback, clock, session):
    manager, fake = inventory_feedback
    _settle(manager, clock, agent_running=True, motor_ids=[1, 2], session_id=100)
    stops = []
    adopted = FirmwareFeedbackManager(manager.models_root, SystemdUnits(runner=fake),
                                      stop_control=lambda: stops.append(True))
    adopted.reconcile('arm_a', agent_running=True, motor_ids=[], session_id=session)
    assert adopted.status()['state'] == 'running'
    clock[0] += .5
    adopted.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=100)
    assert adopted.status()['motor_ids'] == '1,2'
    assert not stops
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1


def test_restart_waits_for_first_inventory_without_treating_unknown_as_empty(inventory_feedback, clock):
    manager, fake = inventory_feedback
    _settle(manager, clock, agent_running=True, motor_ids=[1, 2], session_id=100)
    stops = []
    adopted = FirmwareFeedbackManager(manager.models_root, SystemdUnits(runner=fake),
                                      stop_control=lambda: stops.append(True))
    for now in (102., 104., 106.):
        clock[0] = now
        adopted.reconcile('arm_a', agent_running=True, motor_ids=[], session_id=0)
        assert adopted.status()['state'] == 'running'
    adopted.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=100)
    assert not stops
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1


def test_exited_session_still_sends_stop_once_when_inventory_stays_empty(inventory_feedback, clock):
    manager, fake = inventory_feedback
    stops = []
    manager._stop_control = lambda: stops.append(clock[0])
    _settle(manager, clock, agent_running=True, motor_ids=[1, 2], session_id=100)
    before = len(stops)
    fake.properties[UNIT_FEEDBACK] = {'LoadState': 'not-found'}
    _settle(manager, clock, agent_running=True, motor_ids=[], session_id=100)
    manager.reconcile('arm_a', agent_running=True, motor_ids=[], session_id=100)
    assert len(stops) == before + 1
    assert manager.status()['state'] == 'stopped'
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1


def test_agent_exit_cancels_pending_inventory_start(inventory_feedback, clock):
    manager, fake = inventory_feedback
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=100)
    clock[0] += 1.
    manager.reconcile('arm_a', agent_running=False, motor_ids=[1, 2], session_id=100)
    clock[0] += 1.
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=100)
    assert not [c for c in fake.commands() if c[0] == 'systemd-run']
    clock[0] += 1.5
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1, 2], session_id=100)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1


def _add_simulation_files(model: Path, *, standalone: bool = True) -> None:
    (model / 'config' / 'motor_driver.simulation.yaml').write_text(
        'motor_hardware:\n  motors:\n    m2: {id: 2, joint: sim_elbow}\n')
    if standalone:
        (model / 'urdf' / f'{model.name}.standalone.urdf').write_text(
            '<robot name="arm"><link name="base"/><link name="tip"/>'
            '<joint name="sim_elbow" type="continuous"><parent link="base"/>'
            '<child link="tip"/><limit velocity="2" effort="20"/></joint></robot>')


def test_agent_and_model_start_control_session_without_enabling_once(setup_feedback: FeedbackSetup) -> None:
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=False)
    assert manager.status()['state'] == 'stopped'
    manager.reconcile('arm_a', agent_running=True)
    manager.reconcile('arm_a', agent_running=True)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    assert 'model:=arm_a' in starts[0]
    assert 'host_trajectory.launch.py' in starts[0]
    assert f'motor_config_file:={manager.models_root / "arm_a/config/motor_driver.yaml"}' in starts[0]
    assert f'urdf_file:={manager.models_root / "arm_a/urdf/arm_a.urdf"}' in starts[0]
    assert 'start_controllers:=false' in starts[0]
    assert not any('enable' in arg and 'true' in arg for arg in starts[0])
    assert manager.status()['model'] == 'arm_a'
    assert manager.status()['state'] == 'running'


def test_model_switch_replaces_only_feedback_unit(setup_feedback: FeedbackSetup) -> None:
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=True)
    manager.reconcile('arm_b', agent_running=True)
    assert manager.status()['model'] == 'arm_b'
    stops = [c for c in fake.commands() if c[:3] == ['systemctl', '--user', 'stop']]
    assert stops == [['systemctl', '--user', 'stop', UNIT_FEEDBACK]]


@pytest.mark.parametrize('context', [
    {'agent_running': False},
    {'agent_running': True, 'simulation_running': True},
    {'agent_running': True, 'external_publishers': ['external_bridge']},
])
def test_other_owner_or_stopped_agent_releases_feedback(setup_feedback: FeedbackSetup, context: dict) -> None:
    manager, _fake = setup_feedback
    manager.reconcile('arm_a', agent_running=True)
    manager.reconcile('arm_a', **context)
    assert manager.status()['state'] != 'running'
    manager.reconcile('arm_a', agent_running=True)
    assert manager.status()['state'] == 'running'


def test_invalid_new_model_stops_old_feedback_and_reports_error(setup_feedback: FeedbackSetup) -> None:
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=True)
    manager.reconcile('missing', agent_running=True)
    assert manager.status()['state'] == 'failed'
    assert manager.status()['desired_model'] == 'missing'
    assert manager.status()['model'] == ''
    assert manager.status()['error']
    before = len(fake.commands())
    manager.reconcile('missing', agent_running=True)
    assert not [c for c in fake.commands()[before:] if c[0] == 'systemd-run']


def test_manager_restart_adopts_matching_unit(setup_feedback: FeedbackSetup) -> None:
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=True)
    adopted = FirmwareFeedbackManager(manager.models_root, SystemdUnits(runner=fake))
    adopted.reconcile('arm_a', agent_running=True)
    assert adopted.status()['model'] == 'arm_a'
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1


def test_old_feedback_unit_is_replaced_instead_of_adopted_as_control(setup_feedback: FeedbackSetup):
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=True)
    fake.properties[UNIT_FEEDBACK]['Environment'] = 'BENCH_FEEDBACK_MODEL=arm_a'
    restarted = FirmwareFeedbackManager(manager.models_root, SystemdUnits(runner=fake))
    restarted.reconcile('arm_a', agent_running=True)
    assert restarted.status()['execution'] == 'ros2_control'
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 2


def test_failed_unit_retries_with_cooldown_and_bounded_attempts(setup_feedback: FeedbackSetup, monkeypatch) -> None:
    clock = [100.]
    monkeypatch.setattr('bench_manager.feedback_manager.time.monotonic', lambda: clock[0])
    manager, fake = setup_feedback
    stops = []
    manager._stop_control = lambda: stops.append(True)
    manager.reconcile('arm_a', agent_running=True)
    fake.properties[UNIT_FEEDBACK].update(ActiveState='failed', ExecMainStatus='1')
    for _ in range(3):
        manager.reconcile('arm_a', agent_running=True)
    assert manager.status()['state'] == 'failed'
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1
    for now, expected in [(103., 2), (106., 3)]:
        clock[0] = now
        manager.reconcile('arm_a', agent_running=True)
        assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == expected
        fake.properties[UNIT_FEEDBACK].update(ActiveState='failed', ExecMainStatus='1')
    clock[0] = 120.
    manager.reconcile('arm_a', agent_running=True)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 3
    assert len(stops) == 3
    assert manager.status()['state'] == 'failed'


def test_stable_session_resets_retry_budget_without_enabling(setup_feedback, monkeypatch):
    clock = [100.]
    monkeypatch.setattr('bench_manager.feedback_manager.time.monotonic', lambda: clock[0])
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=True)
    fake.properties[UNIT_FEEDBACK].update(ActiveState='failed', ExecMainStatus='1')
    clock[0] = 103.
    manager.reconcile('arm_a', agent_running=True)
    manager.observe_control_status({'model':'arm_a','feedback_fresh':True,'controllers_ready':True})
    for now in (105., 107., 109.):
        clock[0] = now
        manager.observe_control_status({'model':'arm_a','feedback_fresh':True,'controllers_ready':True})
    manager.reconcile('arm_a', agent_running=True)
    fake.properties[UNIT_FEEDBACK].update(ActiveState='failed', ExecMainStatus='1')
    manager.reconcile('arm_a', agent_running=True)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 3
    fake.properties[UNIT_FEEDBACK].update(ActiveState='failed', ExecMainStatus='1')
    clock[0] = 112.
    manager.reconcile('arm_a', agent_running=True)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 4
    assert all('start_controllers:=false' in command for command in starts)


def test_launch_running_without_ready_feedback_does_not_reset_retry_budget(setup_feedback, monkeypatch):
    clock = [100.]
    monkeypatch.setattr('bench_manager.feedback_manager.time.monotonic', lambda: clock[0])
    manager, fake = setup_feedback
    for now in (100., 103., 106.):
        clock[0] = now
        manager.reconcile('arm_a', agent_running=True)
        if now != 106.:
            fake.properties[UNIT_FEEDBACK].update(ActiveState='failed', ExecMainStatus='1')
    clock[0] = 120.
    manager.reconcile('arm_a', agent_running=True)
    fake.properties[UNIT_FEEDBACK].update(ActiveState='failed', ExecMainStatus='1')
    manager.reconcile('arm_a', agent_running=True)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 3


def test_ready_status_gap_restarts_the_health_window(setup_feedback, monkeypatch):
    clock = [100.]
    monkeypatch.setattr('bench_manager.feedback_manager.time.monotonic', lambda: clock[0])
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=True)
    for now in (101., 107.):
        clock[0] = now
        manager.observe_control_status({'model':'arm_a','feedback_fresh':True,'controllers_ready':True})
    manager.reconcile('arm_a', agent_running=True)
    assert manager._attempt_count == 1


def test_running_but_unhealthy_session_is_stopped_before_retry(setup_feedback, monkeypatch):
    clock = [100.]
    monkeypatch.setattr('bench_manager.feedback_manager.time.monotonic', lambda: clock[0])
    manager, fake = setup_feedback
    stops = [];manager._stop_control = lambda: stops.append(True)
    manager.reconcile('arm_a', agent_running=True)
    for now in (101., 103., 105., 107., 109.):
        clock[0] = now
        manager.observe_control_status({'model':'arm_a','feedback_fresh':False,'controllers_ready':True})
    manager.reconcile('arm_a', agent_running=True)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 2 and len(stops) == 2
    assert all('start_controllers:=false' in command for command in starts)


def test_online_subset_session_changes_stop_before_restart_and_never_enable(setup_feedback, clock):
    manager, fake = setup_feedback
    stops = []
    manager._stop_control = lambda: stops.append(len(fake.commands()))
    _settle(manager, clock, agent_running=True, motor_ids=[1], session_id=100)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1 and 'motor_ids:=1' in starts[0]
    assert manager.status()['session_id'] == '100'
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1], session_id=101)
    assert len(stops) == 2
    assert manager.status()['state'] == 'stopped'
    _settle(manager, clock, agent_running=True, motor_ids=[1], session_id=101)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 2
    _settle(manager, clock, agent_running=True, motor_ids=[], session_id=101)
    assert manager.status()['state'] == 'stopped'
    assert all('start_controllers:=false' in c for c in fake.commands() if c[0] == 'systemd-run')


def test_no_complete_group_never_starts_a_control_session(setup_feedback):
    manager,fake=setup_feedback
    manager.reconcile('arm_a',agent_running=True,motor_ids=[2],session_id=100)
    assert not [c for c in fake.commands() if c[0]=='systemd-run']
    assert manager.status()['source']=='waiting'


@pytest.mark.parametrize('agent_running,motor_ids', [(False, [1]), (True, []), (True, [2])])
def test_hil_keeps_simulation_feedback_while_waiting_for_mcu(setup_feedback, agent_running, motor_ids):
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=agent_running, motor_ids=motor_ids,
                      simulation_running=True, firmware_simulation=True, session_id=100)
    assert manager.status()['source'] == 'simulation'
    assert manager.status()['state'] == 'stopped'
    assert not [c for c in fake.commands() if c[0] == 'systemd-run']


def test_hil_subset_has_private_feedback_and_mode_changes_replace_session(setup_feedback, clock):
    manager, fake = setup_feedback
    kwargs = dict(agent_running=True, motor_ids=[1], session_id=100)
    _settle(manager, clock, **kwargs)
    manager.reconcile('arm_a', **kwargs, simulation_running=True, firmware_simulation=True)
    assert manager.status()['state'] == 'stopped'
    _settle(manager, clock, **kwargs, simulation_running=True, firmware_simulation=True)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 2
    assert 'motor_ids:=1' in starts[-1]
    assert 'publish_joint_states:=false' in starts[-1]
    assert 'publish_robot_state:=false' in starts[-1]
    assert manager.status()['source'] == 'simulation'
    adopted = FirmwareFeedbackManager(manager.models_root, SystemdUnits(runner=fake))
    adopted.reconcile('arm_a', **kwargs, simulation_running=True, firmware_simulation=True)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 2
    _settle(adopted, clock, **kwargs)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 3
    assert 'publish_joint_states:=true' in starts[-1]
    assert 'publish_robot_state:=true' in starts[-1]
    assert all('start_controllers:=false' in command for command in starts)


def test_hil_uses_simulation_mapping_and_standalone_urdf(setup_feedback, clock):
    manager, fake = setup_feedback
    _add_simulation_files(manager.models_root / 'arm_a')
    _settle(manager, clock, agent_running=True, motor_ids=[2], session_id=100,
            simulation_running=True, firmware_simulation=True)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    assert f'motor_config_file:={manager.models_root / "arm_a/config/motor_driver.simulation.yaml"}' in starts[0]
    assert f'urdf_file:={manager.models_root / "arm_a/urdf/arm_a.standalone.urdf"}' in starts[0]
    assert 'motor_ids:=2' in starts[0]


def test_hil_prefers_output_mapping_and_keeps_partial_motor_inventory(setup_feedback, clock):
    manager, fake = setup_feedback
    model = manager.models_root / 'arm_a'
    _add_simulation_files(model)
    driver = model / 'config/motor_driver.hil.yaml'
    driver.write_text('motor_hardware:\n  hil_input_fallback: true\n'
                      '  transmissions_file: transmissions.hil.yaml\n  motors:\n'
                      '    a: {id: 2, joint: input_a}\n    b: {id: 3, joint: input_b}\n')
    (model / 'config/transmissions.hil.yaml').write_text(
        'transmissions:\n  pair:\n    plugin: transmission_interface/DifferentialTransmission\n'
        '    actuators: [a, b]\n    joints: [roll, pitch]\n')
    control = model / 'urdf/arm_a.hil.urdf'
    control.write_text('<robot name="arm"><joint name="roll" type="continuous"/>'
                       '<joint name="pitch" type="continuous"/></robot>')
    _settle(manager, clock, agent_running=True, motor_ids=[2], session_id=100,
            simulation_running=True, firmware_simulation=True)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    assert f'motor_config_file:={driver}' in starts[0]
    assert f'urdf_file:={control}' in starts[0]
    assert 'motor_ids:=2' in starts[0]
    # The dedicated HIL driver must never leak into the physical model path.
    assert manager._model_files('arm_a')[0].name == 'motor_driver.yaml'


@pytest.mark.parametrize('context', [{}, {'firmware_simulation': True}])
def test_non_hil_never_uses_simulation_sources(setup_feedback, clock, context):
    manager, fake = setup_feedback
    _add_simulation_files(manager.models_root / 'arm_a')
    _settle(manager, clock, agent_running=True, motor_ids=[1], session_id=100, **context)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    assert f'motor_config_file:={manager.models_root / "arm_a/config/motor_driver.yaml"}' in starts[0]
    assert f'urdf_file:={manager.models_root / "arm_a/urdf/arm_a.urdf"}' in starts[0]
    assert not any('simulation' in arg for arg in starts[0]
                   if arg.startswith(('motor_config_file:=', 'urdf_file:=')))


def test_hil_simulation_mapping_requires_standalone_urdf(setup_feedback):
    manager, fake = setup_feedback
    _add_simulation_files(manager.models_root / 'arm_a', standalone=False)
    manager.reconcile('arm_a', agent_running=True, motor_ids=[2], session_id=100,
                      simulation_running=True, firmware_simulation=True)
    assert manager.status()['state'] == 'failed'
    assert 'standalone URDF' in manager.status()['error']
    assert not [c for c in fake.commands() if c[0] == 'systemd-run']


def _hdr(ns):
    from builtin_interfaces.msg import Time
    from std_msgs.msg import Header
    return Header(stamp=Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000))


def test_feedback_inventory_uses_source_and_reception_age_and_rejects_replay():
    from bench_manager.feedback_manager import FeedbackInventory
    from firmware_msgs.msg import MotorSystemState,MotorState
    inventory=FeedbackInventory();now=1_000_000_000
    frame=MotorSystemState(header=_hdr(now),schema_version=8,session_id=100,sequence=1,
        motors=[MotorState(motor_id=2,online=True,state_age_ms=10)])
    assert inventory.observe(frame,now,1.)
    assert inventory.current(now,1.)==([2],100)
    import copy
    frame=copy.deepcopy(frame);frame.sequence=2;frame.motors[0].policy_enabled=True
    assert inventory.observe(frame,now,1.1)
    assert inventory.current(now,1.1)==([2],100)
    assert not inventory.observe(frame,now,1.1)
    assert inventory.current(now+301_000_000,1.2)==([],100)
    assert inventory.current(now,1.5)==([],100)
    frame=copy.deepcopy(frame);frame.sequence=3;frame.motors[0].state_age_ms=290
    assert inventory.observe(frame,now,1.6)
    assert inventory.current(now+20_000_000,1.6)==([],100)


def test_inventory_rejects_old_session_duplicate_ids_and_future_source():
    import copy
    from bench_manager.feedback_manager import FeedbackInventory
    from firmware_msgs.msg import MotorSystemState,MotorState
    inventory=FeedbackInventory();now=1_000_000_000
    frame=MotorSystemState(header=_hdr(now),schema_version=8,session_id=100,sequence=1,
        motors=[MotorState(motor_id=2,online=True,state_age_ms=10)])
    assert inventory.observe(frame,now,1.)
    bad=copy.deepcopy(frame);bad.sequence=2;bad.session_id=99
    assert not inventory.observe(bad,now,1.)
    bad=copy.deepcopy(frame);bad.sequence=2;bad.motors.append(copy.deepcopy(bad.motors[0]))
    assert not inventory.observe(bad,now,1.)
    bad=copy.deepcopy(frame);bad.sequence=2;bad.header=_hdr(now+20_000_001)
    assert not inventory.observe(bad,now,1.)
    empty=MotorSystemState(header=_hdr(now),schema_version=8,session_id=100,sequence=2)
    assert inventory.observe(empty,now,1.)
    assert inventory.current(now,1.)==([],100)


def test_feedback_inventory_excludes_unconfigured_and_configuring_motors():
    from bench_manager.feedback_manager import FeedbackInventory
    from firmware_msgs.msg import MotorSystemState, MotorState
    inventory = FeedbackInventory()
    now = 1_000_000_000
    frame = MotorSystemState(
        header=_hdr(now),
        schema_version=8,
        session_id=100,
        sequence=1,
        motors=[
            MotorState(motor_id=1, online=True, control_lifecycle=1, state_age_ms=10),
            MotorState(motor_id=2, online=True, control_lifecycle=2, state_age_ms=10),
            MotorState(motor_id=3, online=True, control_lifecycle=3, state_age_ms=10),
            MotorState(motor_id=4, online=True, control_lifecycle=10, state_age_ms=10),
        ],
    )
    assert inventory.observe(frame, now, 1.0)
    assert inventory.current(now, 1.0) == ([2, 3], 100)


def test_hil_uses_model_dds_profile_and_profile_change_replaces_session(setup_feedback, clock):
    manager, fake = setup_feedback
    kwargs = dict(agent_running=True, motor_ids=[1], session_id=100,
                  simulation_running=True, firmware_simulation=True)
    _settle(manager, clock, **kwargs)
    profile = manager.models_root / 'arm_a/config/fastdds_udp.xml'
    profile.write_text('<profiles/>')
    manager.reconcile('arm_a', **kwargs)
    assert manager.status()['state'] == 'stopped'
    _settle(manager, clock, **kwargs)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 2
    assert f'--setenv=FASTRTPS_DEFAULT_PROFILES_FILE={profile}' in starts[-1]
    manager.reconcile('arm_a', **kwargs)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 2
    _settle(manager, clock, agent_running=True, motor_ids=[1], session_id=100)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert not any('FASTRTPS_DEFAULT_PROFILES_FILE' in arg for arg in starts[-1])


def test_hil_prefers_dedicated_control_urdf_with_motor_limits(setup_feedback, clock):
    manager, fake = setup_feedback
    model = manager.models_root / 'arm_a'
    _add_simulation_files(model)
    source = model / 'urdf/arm_a.standalone.urdf'
    control = model / 'urdf/arm_a.hil.urdf'
    control.write_text(source.read_text())
    _settle(manager, clock, agent_running=True, motor_ids=[2], session_id=100,
            simulation_running=True, firmware_simulation=True)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    assert f'urdf_file:={control}' in starts[0]
    assert 'start_controllers:=false' in starts[0]



def test_robot2_simulation_falls_back_to_standalone_urdf(setup_feedback):
    import shutil
    manager, _ = setup_feedback
    full = manager.models_root / 'robot2'
    shutil.copytree(manager.models_root / 'arm_a', full)
    _add_simulation_files(full)
    _driver, urdf = manager._model_files('robot2', simulation=True)
    assert urdf == full / 'urdf/robot2.standalone.urdf'


def test_backoff_recovery_after_three_failures_and_health_reset(setup_feedback, monkeypatch):
    clock = [100.]
    monkeypatch.setattr('bench_manager.feedback_manager.time.monotonic', lambda: clock[0])
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=True)
    fake.properties[UNIT_FEEDBACK].update(ActiveState='failed', ExecMainStatus='1')
    for now in (103., 106.):
        clock[0] = now
        manager.reconcile('arm_a', agent_running=True)
        fake.properties[UNIT_FEEDBACK].update(ActiveState='failed', ExecMainStatus='1')
    clock[0] = 120.
    manager.reconcile('arm_a', agent_running=True)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 3
    assert manager.status()['state'] == 'failed'
    assert '30' in manager.status()['error']
    clock[0] = 136.
    manager.reconcile('arm_a', agent_running=True)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 4
    assert manager.status()['state'] == 'running'
    for now in (137., 139., 141., 143.):
        clock[0] = now
        manager.observe_control_status({'model': 'arm_a', 'feedback_fresh': True, 'controllers_ready': True})
    manager.reconcile('arm_a', agent_running=True)
    assert manager._attempt_count == 0


def test_faulted_motor_waits_without_launching_or_burning_retries(setup_feedback, clock):
    manager, fake = setup_feedback
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1], session_id=100,
                      faulted_motor_ids=[1])
    clock[0] += 2.
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1], session_id=100,
                      faulted_motor_ids=[1])
    assert not [c for c in fake.commands() if c[0] == 'systemd-run']
    assert manager._attempt_count == 0
    assert '故障' in manager.status()['reason']
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1], session_id=100,
                      faulted_motor_ids=[])
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1


def test_feedback_inventory_faulted_reports_online_faults():
    from bench_manager.feedback_manager import FeedbackInventory
    from firmware_msgs.msg import MotorSystemState, MotorState
    inventory = FeedbackInventory()
    now = 1_000_000_000
    frame = MotorSystemState(
        header=_hdr(now), schema_version=8, session_id=100, sequence=1,
        motors=[
            MotorState(motor_id=1, online=True, state_age_ms=5),
            MotorState(motor_id=2, online=True, unified_fault_code=1, state_age_ms=5),
            MotorState(motor_id=3, online=True, control_lifecycle=15, state_age_ms=5),
            MotorState(motor_id=4, online=False, vendor_fault_code=2, state_age_ms=5),
        ],
    )
    assert inventory.observe(frame, now, 1.0)
    assert inventory.faulted(now, 1.0) == [2, 3]
    assert inventory.faulted(now, 1.5) == []


def test_inherited_fastrtps_profile_converges_without_restart_loop(setup_feedback, clock):
    manager, fake = setup_feedback
    manager._systemd._environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = '/tmp/fastdds_udp_localhost.xml'
    _settle(manager, clock, agent_running=True, motor_ids=[1], session_id=100)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    assert manager.status()['dds_profile'] == '/tmp/fastdds_udp_localhost.xml'
    # Subsequent reconciles must keep the same session without restarting
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1], session_id=100)
    assert len([c for c in fake.commands() if c[0] == 'systemd-run']) == 1
    assert manager.status()['state'] == 'running'


def test_disabled_groups_excludes_online_motors_from_feedback_session(setup_feedback, clock):
    import yaml
    manager, fake = setup_feedback
    driver = manager.models_root / 'arm_a/config/motor_driver.yaml'
    doc = yaml.safe_load(driver.read_text())
    doc['motor_hardware']['disabled_groups'] = ['wrist']
    driver.write_text(yaml.safe_dump(doc))
    _settle(manager, clock, agent_running=True, motor_ids=[1, 2, 3], session_id=100)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    assert 'motor_ids:=1' in starts[0]


def test_running_session_hides_brief_jitter_reason_and_inventory_tracks_reject_reason(
    inventory_feedback, clock
):
    import copy
    from bench_manager.feedback_manager import FeedbackInventory
    from firmware_msgs.msg import MotorSystemState, MotorState

    manager, _fake = inventory_feedback
    _settle(manager, clock, agent_running=True, motor_ids=[1, 2], session_id=100)
    # Brief single-frame dropout (< 0.5s) keeps running reason instead of flashing waiting message
    clock[0] = 102.0
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1], session_id=100)
    assert '等待电机在线列表稳定' not in manager.status()['reason']
    # Sustained mismatch (>= 0.5s and < 1.5s) surfaces waiting reason with fluctuating motor id
    clock[0] = 102.6
    manager.reconcile('arm_a', agent_running=True, motor_ids=[1], session_id=100)
    assert '等待电机在线列表稳定' in manager.status()['reason']
    assert 'm2' in manager.status()['reason']

    inventory = FeedbackInventory()
    now = 1_000_000_000
    frame = MotorSystemState(
        header=_hdr(now), schema_version=8, session_id=100, sequence=1,
        motors=[MotorState(motor_id=1, online=True, state_age_ms=5)],
    )
    assert inventory.observe(frame, now, 1.0)
    assert inventory.last_reject_reason == ''
    future = copy.deepcopy(frame)
    future.sequence = 2
    future.header = _hdr(now + 20_000_001)
    assert not inventory.observe(future, now, 1.0)
    assert inventory.last_reject_reason == 'clock_future'
    assert inventory.last_reject_skew_ms < -20.0


def test_inventory_tracks_pure_37_can_motors_only(tmp_path):
    from bench_manager.feedback_manager import FeedbackInventory
    from firmware_msgs.msg import MotorSystemState, MotorState
    import pytest

    inventory = FeedbackInventory()
    assert not hasattr(inventory, 'observe_neck')
    now = 2_000_000_000
    motor_msg = MotorSystemState(
        header=_hdr(now), schema_version=8, session_id=200, sequence=1,
        motors=[MotorState(motor_id=i, online=True, state_age_ms=2) for i in range(1, 38)],
    )
    assert inventory.observe(motor_msg, now, 1.0)
    ids, session = inventory.current(now, 1.0)
    assert session == 200
    assert ids == list(range(1, 38))

    # Model with 38 actuators (> 37 CAN limit) is rejected
    model_dir = tmp_path / 'over_37'
    (model_dir / 'config').mkdir(parents=True)
    (model_dir / 'urdf').mkdir()
    motors_yaml = '\n'.join(f'    m{i}: {{id: {i}, joint: j{i}}}' for i in range(1, 39))
    (model_dir / 'config' / 'motor_driver.yaml').write_text(f'motor_hardware:\n  motors:\n{motors_yaml}\n')
    joints_xml = ''.join(f'<joint name="j{i}" type="continuous"/>' for i in range(1, 39))
    (model_dir / 'urdf' / 'over_37.urdf').write_text(f'<robot name="over_37">{joints_xml}</robot>')
    mgr = FirmwareFeedbackManager(tmp_path)
    with pytest.raises(ValueError, match='37'):
        mgr._validate('over_37')


def test_hil_enables_collision_for_model_with_assets_and_fails_closed_on_missing_robot2_assets(
    setup_feedback: FeedbackSetup,
) -> None:
    manager, fake = setup_feedback
    model = manager.models_root / 'arm_a'
    _add_simulation_files(model, standalone=True)
    # Add sibling primitive collision URDF + SRDF to arm_a
    (model / 'urdf' / 'arm_a.rl.urdf').write_text('<robot name="arm"/>')
    (model / 'urdf' / 'arm_a.srdf').write_text('<robot name="arm"/>')

    # Real hardware (hil=False) MUST keep collision_enabled:=false
    manager.reconcile('arm_a', agent_running=True, simulation_running=False, firmware_simulation=False)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    assert 'collision_enabled:=false' in starts[-1]

    # Workbench HIL simulation (simulation_running=True & firmware_simulation=True) MUST pass collision_enabled:=true
    manager.reconcile('arm_a', agent_running=True, simulation_running=True, firmware_simulation=True)
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 2
    assert 'collision_enabled:=true' in starts[-1]

    # Required model (robot2) missing BOTH .rl.urdf and .srdf under HIL MUST fail closed (no launch!)
    r2 = manager.models_root / 'robot2'
    (r2 / 'config').mkdir(parents=True)
    (r2 / 'urdf').mkdir()
    (r2 / 'config' / 'motor_driver.yaml').write_text('motor_hardware:\n  motors:\n    m1: {id: 1, joint: j1}\n')
    (r2 / 'urdf' / 'robot2.urdf').write_text(
        '<robot name="robot2"><link name="base"/><link name="tip"/>'
        '<joint name="j1" type="continuous"><parent link="base"/><child link="tip"/>'
        '<limit velocity="1" effort="10"/></joint></robot>'
    )
    before = len([c for c in fake.commands() if c[0] == 'systemd-run'])
    manager.reconcile('robot2', agent_running=True, simulation_running=True, firmware_simulation=True)
    after = len([c for c in fake.commands() if c[0] == 'systemd-run'])
    assert after == before
    assert '碰撞资产' in manager.status()['error']


def test_virtual_mcu_starts_full_model_control_without_agent_and_enables_collision(
    setup_feedback: FeedbackSetup,
) -> None:
    manager, fake = setup_feedback
    model = manager.models_root / 'arm_a'
    _add_simulation_files(model, standalone=True)
    (model / 'urdf' / 'arm_a.rl.urdf').write_text('<robot name="arm"/>')
    (model / 'urdf' / 'arm_a.srdf').write_text('<robot name="arm"/>')

    # virtual_mcu 不需要 micro-ROS Agent，且使用完整 motor_driver.yaml + arm_a.urdf
    manager.reconcile(
        'arm_a',
        agent_running=False,
        simulation_running=True,
        firmware_simulation=False,
        virtual_mcu_simulation=True,
    )
    starts = [c for c in fake.commands() if c[0] == 'systemd-run']
    assert len(starts) == 1
    cmd = starts[0]
    assert f'motor_config_file:={model / "config/motor_driver.yaml"}' in cmd
    assert f'urdf_file:={model / "urdf/arm_a.urdf"}' in cmd
    assert 'publish_joint_states:=false' in cmd
    assert 'publish_robot_state:=false' in cmd
    assert 'collision_enabled:=true' in cmd
    assert manager.status()['source'] == 'simulation'
