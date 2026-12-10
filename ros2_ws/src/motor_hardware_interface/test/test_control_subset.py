from pathlib import Path
import pytest
import yaml
from robot_transmission import Model
from motor_hardware_interface.control_subset import materialize_control_subset


def test_spatial_subset_preserves_parameters_and_rejects_split_group(tmp_path):
    from ament_index_python.packages import get_package_share_directory
    driver = Path(get_package_share_directory('robot_description')) / 'models/full_body_robot/config/motor_driver.yaml'
    original = next(g for g in Model.load(str(driver)).groups if g.actuators == ['motor_04', 'motor_05'])
    for ids in ('4', '5'):
        with pytest.raises(ValueError):
            materialize_control_subset(str(driver), ids, tmp_path)
    disabled_doc = yaml.safe_load(driver.read_text())
    disabled_doc['motor_hardware']['disabled_groups'] = ['waist']
    for rel_key in ('motor_specs_file', 'transmissions_file', 'coupled_limits_file'):
        if disabled_doc['motor_hardware'].get(rel_key):
            disabled_doc['motor_hardware'][rel_key] = str((driver.parent / disabled_doc['motor_hardware'][rel_key]).resolve())
    disabled_driver = tmp_path / 'disabled_driver.yaml'
    disabled_driver.write_text(yaml.safe_dump(disabled_doc))
    with pytest.raises(ValueError, match='关闭'):
        materialize_control_subset(str(disabled_driver), '2,3', tmp_path / 'disabled_out')
    subset = Model.load(materialize_control_subset(str(driver), '4,5', tmp_path))
    assert subset.actuator_ids == {'motor_04': 4, 'motor_05': 5}
    group = subset.groups[0]
    assert group.position_dependent
    assert group.parameters == original.parameters
    assert group.actuator_reduction == original.actuator_reduction
    assert group.actuators == original.actuators and group.joints == original.joints


def source(tmp_path):
    driver=tmp_path/'original'/'motor_driver.yaml';driver.parent.mkdir()
    driver.write_text('motor_hardware:\n  motor_specs_file: specs.yaml\n  motors:\n'
        '    direct: {id: 2, joint: elbow}\n    a: {id: 8}\n    b: {id: 9}\n')
    (driver.parent/'transmissions.yaml').write_text('transmissions:\n  wrist:\n'
        '    plugin: transmission_interface/DifferentialTransmission\n'
        '    actuators: [a, b]\n    joints: [yaw, pitch]\n'
        '    actuator_reduction: [2, 3]\n    joint_offset: [0.1, 0.2]\n')
    return driver


def test_single_motor_subset_preserves_original_model_and_paths(tmp_path):
    driver=source(tmp_path);destination=tmp_path/'session';destination.mkdir()
    result=materialize_control_subset(str(driver),'2',destination)
    assert Model.load(result).actuator_ids=={'direct':2}
    assert list(Model.load(result).joint_names)==['elbow']
    doc=yaml.safe_load(Path(result).read_text())['motor_hardware']
    assert doc['motor_specs_file']==str(driver.parent/'specs.yaml')
    assert set(Model.load(str(driver)).actuator_ids.values())=={2,8,9}


@pytest.mark.parametrize('ids',['8','2,8','2,2','0','65','100','not-an-id'])
def test_rejects_partial_group_unknown_and_invalid_ids(tmp_path,ids):
    driver=source(tmp_path);destination=tmp_path/'session';destination.mkdir()
    with pytest.raises(ValueError):materialize_control_subset(str(driver),ids,destination)


def test_complete_differential_group_keeps_transform_parameters(tmp_path):
    driver=source(tmp_path);destination=tmp_path/'session';destination.mkdir()
    result=Model.load(materialize_control_subset(str(driver),'8,9',destination))
    group=result.groups[0]
    assert list(group.joints)==['yaw','pitch']
    assert list(group.actuator_reduction)==[2.,3.]
    assert list(group.joint_offset)==[.1,.2]


def test_hil_partial_group_preserves_only_registered_input_and_restores_outputs(tmp_path):
    driver = source(tmp_path)
    document = yaml.safe_load(driver.read_text())
    hardware = document['motor_hardware']
    hardware['hil_input_fallback'] = True
    hardware['motors']['a']['joint'] = 'wrist_motor_a'
    hardware['motors']['b']['joint'] = 'wrist_motor_b'
    driver.write_text(yaml.safe_dump(document))
    destination = tmp_path / 'partial'; destination.mkdir()
    subset = Model.load(materialize_control_subset(str(driver), '2,8', destination))
    assert set(subset.actuator_ids.values()) == {2, 8}
    assert set(subset.joint_names) == {'elbow', 'wrist_motor_a'}
    assert all(len(group.actuators) == 1 for group in subset.groups)
    restored = Model.load(materialize_control_subset(str(driver), '8,9', destination))
    assert set(restored.joint_names) == {'yaw', 'pitch'}
    assert restored.groups[0].actuator_reduction == [2., 3.]


def test_hil_partial_group_requires_explicit_input_mapping(tmp_path):
    driver = source(tmp_path)
    document = yaml.safe_load(driver.read_text())
    document['motor_hardware']['hil_input_fallback'] = True
    driver.write_text(yaml.safe_dump(document))
    with pytest.raises(ValueError, match='输入轴映射'):
        materialize_control_subset(str(driver), '8', tmp_path)


def test_full_body_motor_1_requires_only_its_own_joint_feedback(tmp_path):
    from ament_index_python.packages import get_package_share_directory
    from motor_hardware_interface.workbench_control import WorkbenchModel
    from sensor_msgs.msg import JointState
    model=Path(get_package_share_directory('robot_description'))/'models/full_body_robot'
    config=materialize_control_subset(str(model/'config/motor_driver.yaml'),'1',tmp_path)
    mapping=WorkbenchModel(config,str(model/'urdf/full_body_robot.urdf'))
    assert list(mapping.ids.values())==[1]
    assert mapping.joint_names==['waist_yaw']
    frame=JointState(name=['waist_yaw'],position=[0.],velocity=[0.],effort=[0.])
    frame.header.stamp.sec=10
    assert list(mapping.feedback(frame,10_000_000_000))==['waist_yaw']
    assert mapping.gravity_eligible_joints == []
    assert mapping.gravity_skipped_joints == ['waist_yaw']
    assert mapping.gravity_excluded_motor_ids == {1}


def test_disabled_groups_metadata_is_preserved_and_selection_is_rejected(tmp_path):
    driver = source(tmp_path)
    document = yaml.safe_load(driver.read_text())
    document['motor_hardware']['disabled_groups'] = ['wrist']
    document['motor_hardware']['gravity_excluded_motor_ids'] = [2]
    driver.write_text(yaml.safe_dump(document))
    with pytest.raises(ValueError, match='关闭'):
        materialize_control_subset(str(driver), '8,9', tmp_path)
    subset_path = materialize_control_subset(str(driver), '2', tmp_path)
    subset_doc = yaml.safe_load(Path(subset_path).read_text())['motor_hardware']
    assert subset_doc['disabled_groups'] == ['wrist']
    assert subset_doc['disabled_joints'] == ['pitch', 'yaw']
    assert subset_doc['disabled_motor_ids'] == [8, 9]
    assert subset_doc['gravity_excluded_motor_ids'] == [2]


def test_full_body_gravity_excluded_motors_keep_default_high_stiffness():
    from types import SimpleNamespace
    from ament_index_python.packages import get_package_share_directory
    from motor_hardware_interface import workbench_control as wc

    model_dir = Path(get_package_share_directory('robot_description')) / 'models/full_body_robot'
    mapping = wc.WorkbenchModel(
        str(model_dir / 'config/motor_driver.yaml'),
        str(model_dir / 'urdf/full_body_robot.urdf'),
    )
    expected_excluded = {1, 2, 3, 4, 5, 6, 7, 13, 14, 15, 16, 22, 23}
    assert mapping.gravity_excluded_motor_ids == expected_excluded
    assert 8 not in mapping.gravity_excluded_motor_ids
    assert 8 in mapping.gravity_eligible_motor_ids
    assert expected_excluded.isdisjoint(mapping.gravity_eligible_motor_ids)

    gateway = SimpleNamespace(
        mapping=mapping,
        _motor_session_id=1,
        _motor_state_stamp=None,
        _policy_enabled_ids={1, 2, 3, 4, 5, 6, 7, 8, 13, 14, 15, 16, 22, 23},
        _policy_mode='default',
        _return_mode={
            'enabled': True, 'max_error_deg': 5.0, 'max_return_torque_nm': 2.0,
            'kd_scale': 0.1, 'locked_groups': [], 'standard_angles_rad': {},
        },
    )
    grav_by_id = {t.motor_id: t for t in wc.WorkbenchControl._build_policy_request(gateway, 'gravity').targets}
    ret_by_id = {t.motor_id: t for t in wc.WorkbenchControl._build_policy_request(gateway, 'return').targets}
    for mid in (1, 2, 3, 4, 5, 6, 7, 13, 14, 15, 16, 22, 23):
        kp_def = mapping.policy_defaults[mid]['kp']
        kd_def = mapping.policy_defaults[mid]['kd']
        assert (grav_by_id[mid].kp, grav_by_id[mid].kd) == pytest.approx((kp_def, kd_def))
        assert (ret_by_id[mid].kp, ret_by_id[mid].kd) == pytest.approx((kp_def, kd_def))
    assert grav_by_id[8].kp == 0.0
    assert grav_by_id[8].kd == pytest.approx(mapping.policy_defaults[8]['kd'] * wc.GRAVITY_KD_SCALE)


def test_full_body_subset_filters_default_gravity_joint_effort_gains(tmp_path):
    from ament_index_python.packages import get_package_share_directory
    model_dir = Path(get_package_share_directory('robot_description')) / 'models/full_body_robot'
    driver = str(model_dir / 'config/motor_driver.yaml')

    mixed = yaml.safe_load(Path(materialize_control_subset(driver, '8,24', tmp_path)).read_text())['motor_hardware']
    assert mixed['gravity_joint_effort_gains'] == {
        'left_shoulder_pitch': 0.4,
        'left_hip_pitch': 0.5,
    }

    only_m1 = yaml.safe_load(Path(materialize_control_subset(driver, '1', tmp_path)).read_text())['motor_hardware']
    assert 'gravity_joint_effort_gains' not in only_m1

