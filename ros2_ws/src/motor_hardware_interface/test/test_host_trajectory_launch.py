"""主机轨迹配置必须保留模型、限位和唯一执行路径；不启动硬件。"""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest


def module():
    path = Path(__file__).parents[1] / 'launch' / 'host_trajectory.launch.py'
    spec = importlib.util.spec_from_file_location('host_trajectory_launch', path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


@pytest.fixture
def model(tmp_path):
    driver = tmp_path / 'driver.yaml'
    driver.write_text('motor_hardware:\n  motors:\n'
                      '    a: {id: 1, joint: shoulder}\n'
                      '    b: {id: 64, joint: elbow}\n')
    urdf = tmp_path / 'robot.urdf'
    urdf.write_text('<robot name="test"><link name="base"/>'
                    '<joint name="shoulder" type="revolute">'
                    '<limit lower="-1.2" upper="1.3" velocity="2.5" effort="10"/>'
                    '</joint><joint name="elbow" type="continuous">'
                    '<limit velocity="3" effort="10"/></joint>'
                    '<ros2_control name="old_can" type="system">'
                    '<hardware><plugin>old/Can</plugin></hardware></ros2_control></robot>')
    return driver, urdf


def test_real_model_and_joint_limits_reach_topic_hardware(model):
    driver, urdf = model
    text, joints = module().hardware_description(str(driver), str(urdf))
    root = ET.fromstring(text)
    assert joints == ['shoulder', 'elbow']
    assert root.find('joint').get('type') == 'revolute'
    controls = root.findall('ros2_control')
    assert len(controls) == 1
    control = controls[0]
    assert control.findtext('hardware/plugin') == 'motor_hardware_interface/MicroRosSystem'
    assert control.findtext('hardware/param[@name="config_file"]') == str(driver)
    joint = control.find('joint[@name="shoulder"]')
    assert joint.findtext('command_interface[@name="position"]/param[@name="min"]') == '-1.2'
    assert joint.findtext('command_interface[@name="velocity"]/param[@name="max"]') == '2.5'
    assert control.find('joint[@name="elbow"]/command_interface[@name="position"]/param') is None
    assert len(joint.findall('state_interface')) == 3
    assert joint.findtext('command_interface[@name="effort"]/param[@name="max"]') == '10.0'


def test_hardware_description_applies_persisted_joint_limits_overrides(model):
    driver, urdf = model
    text, _ = module().hardware_description(
        str(driver), str(urdf), joint_limits_overrides={'shoulder': (-0.3, 0.4)})
    control = ET.fromstring(text).find('ros2_control')
    joint = control.find('joint[@name="shoulder"]')
    assert joint.findtext('command_interface[@name="position"]/param[@name="min"]') == '-0.3'
    assert joint.findtext('command_interface[@name="position"]/param[@name="max"]') == '0.4'


@pytest.mark.parametrize('change', ['missing_joint', 'missing_limit', 'invalid_velocity', 'mimic'])
def test_ambiguous_or_invalid_model_is_rejected(model, change):
    driver, urdf = model
    root = ET.fromstring(urdf.read_text())
    joint = root.find('joint')
    if change == 'missing_joint':
        root.remove(joint)
    elif change == 'missing_limit':
        joint.remove(joint.find('limit'))
    elif change == 'invalid_velocity':
        joint.find('limit').set('velocity', 'nan')
    else:
        ET.SubElement(joint, 'mimic', {'joint': 'elbow'})
    urdf.write_text(ET.tostring(root, encoding='unicode'))
    with pytest.raises(ValueError):
        module().hardware_description(str(driver), str(urdf))


def test_duplicate_motor_identity_is_rejected_before_any_node_starts(model):
    driver, urdf = model
    driver.write_text(driver.read_text().replace('id: 64', 'id: 1'))
    with pytest.raises(ValueError, match='motor_id'):
        module().hardware_description(str(driver), str(urdf))


def test_jtc_uses_measured_feedback_and_both_target_channels(model):
    params = module().controller_parameters(['shoulder', 'elbow'], str(model[1]))
    jtc = params['/host_control/trajectory_controller']['ros__parameters']
    assert jtc['joints'] == ['shoulder', 'elbow']
    assert jtc['command_interfaces'] == ['position', 'velocity']
    assert jtc['state_interfaces'] == ['position', 'velocity']
    assert jtc['open_loop_control'] is False
    assert jtc['allow_partial_joints_goal'] is False
    assert jtc['constraints']['goal_time'] == 1.0
    assert jtc['constraints']['stopped_velocity_tolerance'] == 0.2
    for name in ('shoulder', 'elbow'):
        assert jtc['constraints'][name] == {'trajectory': 0.0, 'goal': 0.0}


def test_gravity_controller_claims_effort_interfaces(model):
    params = module().controller_parameters(['shoulder', 'elbow'], str(model[1]))
    manager = params['/host_control/controller_manager']['ros__parameters']
    assert 'manual_controller_0' not in manager
    gravity = params['/host_control/gravity_controller']['ros__parameters']
    assert gravity == {'joints': ['shoulder', 'elbow'], 'urdf_file': str(model[1]),
                       'enabled': False, 'effort_gain': 1.0}


def test_follow_uses_urdf_velocity_and_200hz(model):
    params = module().controller_parameters(['shoulder', 'elbow'], str(model[1]))
    manager = params['/host_control/controller_manager']['ros__parameters']
    assert manager['update_rate'] == 200
    assert manager['follow_controller']['type'] == 'motor_hardware_interface/JointFollowController'
    assert params['/host_control/follow_controller']['ros__parameters'] == {
        'joints': ['shoulder', 'elbow'], 'max_velocity': [2.5, 3.0]}



def test_existing_hil_sessions_resolve_dedicated_urdf_without_changing_physical_models(tmp_path):
    standalone = tmp_path / 'arm.standalone.urdf'
    dedicated = tmp_path / 'arm.hil.urdf'
    standalone.write_text('<robot name="visual"/>')
    resolver = module().control_urdf_file
    assert resolver('motor_driver.simulation.yaml', str(standalone)) == str(standalone)
    dedicated.write_text('<robot name="control"/>')
    assert resolver('motor_driver.simulation.yaml', str(standalone)) == str(dedicated)
    assert resolver('motor_driver.yaml', str(standalone)) == str(standalone)
    assert resolver('motor_driver.simulation.yaml', str(tmp_path / 'custom.urdf')) == str(tmp_path / 'custom.urdf')



def test_robot2_standalone_urdf_used_when_no_hil_urdf(tmp_path):
    standalone = tmp_path / 'robot2.standalone.urdf'
    assert module().control_urdf_file('motor_driver.simulation.yaml', str(standalone)) == str(standalone)


def test_gravity_urdf_uses_sibling_physical_urdf_for_hil_outputs(tmp_path):
    m = module()
    hil = tmp_path / 'full_body_robot.hil.urdf'
    phys = tmp_path / 'full_body_robot.urdf'
    hil.write_text('<robot name="hil"><joint name="waist_pitch" type="revolute"><limit lower="-1" upper="1" velocity="2" effort="10"/></joint><joint name="waist_flange_plus_x" type="revolute"><limit lower="-1" upper="1" velocity="2" effort="10"/></joint></robot>')
    phys.write_text('<robot name="phys"><joint name="waist_pitch" type="revolute"/></robot>')
    assert m.gravity_urdf_file(str(hil), ['waist_pitch']) == str(phys.resolve())
    assert m.gravity_urdf_file(str(hil), ['waist_pitch', 'waist_flange_plus_x']) == str(phys.resolve())
    assert m.gravity_urdf_file(str(hil), ['waist_flange_plus_x']) == str(hil.resolve())
    params = m.controller_parameters(
        ['waist_pitch', 'waist_flange_plus_x'], str(hil), gravity_urdf=str(phys),
        ignored_gravity_joints=['waist_flange_plus_x'])
    assert params['/host_control/gravity_controller']['ros__parameters']['ignored_joints'] == [
        'waist_flange_plus_x']


def test_coupled_gravity_joints_excludes_multi_joint_groups(tmp_path):
    from motor_hardware_interface.helpers import coupled_gravity_joints, gravity_excluded_joints
    driver = tmp_path / 'motors.yaml'
    driver.write_text(
        'motor_hardware:\n'
        '  gravity_excluded_motor_ids: [3]\n'
        '  motors:\n'
        '    a: {id: 1}\n'
        '    b: {id: 2}\n'
        '    c: {id: 3, joint: elbow}\n'
        '    d: {id: 4, joint: shoulder}\n')
    (tmp_path / 'transmissions.yaml').write_text(
        'transmissions:\n  wrist:\n'
        '    plugin: transmission_interface/DifferentialTransmission\n'
        '    actuators: [a, b]\n    joints: [yaw, pitch]\n')
    assert coupled_gravity_joints(str(driver)) == ['yaw', 'pitch']
    assert gravity_excluded_joints(str(driver)) == ['yaw', 'pitch', 'elbow']

    driver.write_text('motor_hardware:\n  gravity_excluded_motor_ids: [0]\n  motors:\n    a: {id: 1, joint: yaw}\n')
    with pytest.raises(ValueError, match='gravity_excluded_motor_ids'):
        gravity_excluded_joints(str(driver))


def test_default_gravity_joint_effort_gains_loads_filters_and_validates(tmp_path):
    from motor_hardware_interface.helpers import default_gravity_joint_effort_gains
    driver = tmp_path / 'motors.yaml'
    driver.write_text(
        'motor_hardware:\n'
        '  gravity_joint_effort_gains:\n'
        '    shoulder: 0.4\n'
        '    elbow: 0.5\n'
        '  motors:\n'
        '    a: {id: 1, joint: shoulder}\n'
        '    b: {id: 2, joint: elbow}\n')
    urdf = tmp_path / 'robot.urdf'
    urdf.write_text(
        '<robot name="test"><link name="base"/>'
        '<joint name="shoulder" type="revolute"><limit lower="-1" upper="1" velocity="2" effort="10"/></joint>'
        '<joint name="elbow" type="revolute"><limit lower="-1" upper="1" velocity="2" effort="10"/></joint>'
        '</robot>')
    assert default_gravity_joint_effort_gains(str(driver), ['shoulder']) == {'shoulder': 0.4}
    gains = default_gravity_joint_effort_gains(str(driver), ['shoulder', 'elbow'])
    assert gains == {'shoulder': 0.4, 'elbow': 0.5}
    params = module().controller_parameters(['shoulder', 'elbow'], str(urdf), joint_effort_gains=gains)
    assert params['/host_control/gravity_controller']['ros__parameters']['joint_effort_gains'] == {
        'shoulder': 0.4, 'elbow': 0.5}

    driver.write_text(
        'motor_hardware:\n'
        '  gravity_joint_effort_gains: {unknown: 0.4}\n'
        '  motors:\n    a: {id: 1, joint: shoulder}\n')
    with pytest.raises(ValueError, match='unknown joint'):
        default_gravity_joint_effort_gains(str(driver), ['shoulder'])

    driver.write_text(
        'motor_hardware:\n'
        '  gravity_joint_effort_gains: {shoulder: 2.5}\n'
        '  motors:\n    a: {id: 1, joint: shoulder}\n')
    with pytest.raises(ValueError, match=r'\[0, 2\]'):
        default_gravity_joint_effort_gains(str(driver), ['shoulder'])


def test_follow_velocity_limits_load_subset_and_controller_parameters(tmp_path):
    from motor_hardware_interface.control_subset import materialize_control_subset
    from motor_hardware_interface.helpers import default_follow_velocity_limits

    driver = tmp_path / 'motors.yaml'
    driver.write_text(
        'motor_hardware:\n'
        '  follow_velocity_limits:\n'
        '    shoulder: 1.2\n'
        '    elbow: 5.0\n'
        '  motors:\n'
        '    a: {id: 1, joint: shoulder}\n'
        '    b: {id: 2, joint: elbow}\n')
    urdf = tmp_path / 'robot.urdf'
    urdf.write_text(
        '<robot name="test"><link name="base"/>'
        '<joint name="shoulder" type="revolute"><limit lower="-1" upper="1" velocity="2.5" effort="10"/></joint>'
        '<joint name="elbow" type="revolute"><limit lower="-1" upper="1" velocity="3.0" effort="10"/></joint>'
        '</robot>')

    assert default_follow_velocity_limits(str(driver), ['shoulder']) == {'shoulder': 1.2}
    caps = default_follow_velocity_limits(str(driver), ['shoulder', 'elbow'])
    assert caps == {'shoulder': 1.2, 'elbow': 5.0}

    params = module().controller_parameters(['shoulder', 'elbow'], str(urdf), follow_velocity_limits=caps)
    assert params['/host_control/follow_controller']['ros__parameters'] == {
        'joints': ['shoulder', 'elbow'], 'max_velocity': [1.2, 3.0]}

    subset_dir = tmp_path / 'subset'
    subset_dir.mkdir()
    subset_cfg = materialize_control_subset(str(driver), '1', str(subset_dir))
    assert default_follow_velocity_limits(subset_cfg, ['shoulder']) == {'shoulder': 1.2}

    bad_driver = tmp_path / 'bad.yaml'
    bad_driver.write_text(
        'motor_hardware:\n'
        '  follow_velocity_limits: {unknown: 1.0}\n'
        '  motors:\n    a: {id: 1, joint: shoulder}\n')
    with pytest.raises(ValueError, match='unknown joint'):
        default_follow_velocity_limits(str(bad_driver), ['shoulder'])

    bad_driver.write_text(
        'motor_hardware:\n'
        '  follow_velocity_limits: {shoulder: 0.0}\n'
        '  motors:\n    a: {id: 1, joint: shoulder}\n')
    with pytest.raises(ValueError, match='> 0'):
        default_follow_velocity_limits(str(bad_driver), ['shoulder'])
