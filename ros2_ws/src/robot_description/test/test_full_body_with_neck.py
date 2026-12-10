"""Validate the derived 40-DOF full_body_with_neck model and NeckRbfTransmission wiring."""

from pathlib import Path
import xml.etree.ElementTree as ET

from robot_transmission import Axis, Model
import yaml

PKG = Path(__file__).resolve().parents[1]
MODEL = PKG / 'models' / 'full_body_with_neck'


def test_full_body_with_neck_driver_and_transmissions():
    driver_path = MODEL / 'config' / 'motor_driver.yaml'
    assert driver_path.is_file()
    raw_driver = yaml.safe_load(driver_path.read_text(encoding='utf-8'))['motor_hardware']

    model = Model.load(str(driver_path))
    assert len(model.actuator_ids) == 45
    assert len(model.joint_names) == 40
    assert set(model.actuator_ids.values()) == set(range(1, 46))

    excluded = set(raw_driver['gravity_excluded_motor_ids'])
    assert set(range(38, 46)).issubset(excluded)

    neck_group = next(g for g in model.groups if g.name == 'neck_rbf')
    assert neck_group.plugin == 'robot_transmission/NeckRbfTransmission'
    assert list(neck_group.actuators) == [f'neck_servo_{i}' for i in range(1, 9)]
    assert list(neck_group.joints) == ['neck_yaw', 'neck_pitch', 'neck_roll']
    assert neck_group.position_dependent is True

    # Ensure zero-position probe (used by WorkbenchModel) succeeds
    zero_state = model.actuator_to_joint({name: Axis(0.0) for name in model.actuator_ids})
    assert all(j in zero_state for j in ('neck_yaw', 'neck_pitch', 'neck_roll'))

    # Round-trip a neck pose together with neutral body
    q_req = {name: Axis(0.0) for name in model.joint_names}
    q_req['neck_yaw'] = Axis(0.2)
    q_req['neck_pitch'] = Axis(-0.25)
    q_req['neck_roll'] = Axis(0.15)
    a_cmd = model.joint_to_actuator(q_req)
    q_rec = model.actuator_to_joint(a_cmd)
    for j in ('neck_yaw', 'neck_pitch', 'neck_roll'):
        assert abs(q_rec[j].position - q_req[j].position) < 1e-6


def test_full_body_with_neck_urdf_and_coupled_limits():
    driver_path = MODEL / 'config' / 'motor_driver.yaml'
    model = Model.load(str(driver_path))
    urdf_path = MODEL / 'urdf' / 'full_body_with_neck.urdf'
    assert urdf_path.is_file()

    root = ET.parse(urdf_path).getroot()
    assert root.get('name') == 'full_body_with_neck'
    joints_by_name = {j.get('name'): j for j in root.findall('joint')}
    assert set(model.joint_names).issubset(joints_by_name)

    limits_doc = yaml.safe_load((MODEL / 'config' / 'coupled_limits.yaml').read_text(encoding='utf-8'))
    for jname in model.joint_names:
        j = joints_by_name[jname]
        assert j.get('type') in ('revolute', 'prismatic', 'continuous')
        lim = j.find('limit')
        assert lim is not None
        assert float(lim.get('lower')) < float(lim.get('upper'))
        assert float(lim.get('velocity')) > 0.0
        assert float(lim.get('effort')) > 0.0
        assert jname in limits_doc['joint_limits']

    prefix = 'package://robot_description/'
    for mesh in root.iter('mesh'):
        uri = mesh.get('filename')
        assert uri.startswith(prefix), uri
        assert (PKG / uri[len(prefix):]).is_file(), uri

    links_by_name = {link.get('name'): link for link in root.findall('link')}
    for lname in ('neck_base_link', 'neck_yaw_link', 'neck_pitch_link', 'neck_head_link'):
        link = links_by_name[lname]
        meshes = list(link.findall('./visual/geometry/mesh'))
        assert meshes, f'{lname} should use extracted CAD mesh instead of placeholder primitive'
        mass = float(link.find('./inertial/mass').get('value'))
        assert mass > 0.0
    head_vis_uris = [m.get('filename') for m in links_by_name['neck_head_link'].findall('./visual/geometry/mesh')]
    assert any(u.endswith('/head.STL') for u in head_vis_uris)
    assert any(u.endswith('/neck_upper.STL') for u in head_vis_uris)


def test_full_body_with_neck_mujoco_and_sim_assets():
    """Validate MuJoCo MJCF variants, URDF variants, and simulation topology configs."""
    for rel in (
        'mujoco/full_body_with_neck.xml',
        'mujoco/full_body_with_neck.torque.xml',
        'urdf/full_body_with_neck.standing.urdf',
        'urdf/full_body_with_neck.standalone.urdf',
        'config/simulation_topology.yaml',
        'config/motor_driver.simulation.yaml',
        'config/transmissions.simulation.yaml',
    ):
        assert (MODEL / rel).is_file(), rel

    sim_topo = yaml.safe_load((MODEL / 'config' / 'simulation_topology.yaml').read_text(encoding='utf-8'))
    assert sim_topo['simulation']['model'] == 'full_body_with_neck'
    assert sim_topo['simulation']['mujoco_model'] == 'full_body_with_neck.torque.xml'

    for xml_name, expect_viewer_mode in (
        ('full_body_with_neck.xml', True),
        ('full_body_with_neck.torque.xml', False),
    ):
        xml_root = ET.parse(MODEL / 'mujoco' / xml_name).getroot()
        actuators = xml_root.findall('./actuator/*')
        assert len(actuators) == 40, (xml_name, len(actuators))
        act_joints = [a.get('joint') for a in actuators]
        assert {'neck_yaw', 'neck_pitch', 'neck_roll'}.issubset(act_joints)
        mode_el = xml_root.find("./custom/text[@name='robot_sim_control_mode']")
        assert (mode_el is not None) == expect_viewer_mode

        pos_el = xml_root.find("./custom/text[@name='robot_sim_joint_position']")
        assert pos_el is not None
        import json
        pos_cfg = json.loads(pos_el.get('data'))
        assert pos_cfg['model'] == 'full_body_with_neck'
        assert len(pos_cfg['joints']) == 40
        assert {'neck_yaw', 'neck_pitch', 'neck_roll'}.issubset(pos_cfg['joints'])
        assert {'neck_yaw', 'neck_pitch', 'neck_roll'}.issubset(pos_cfg['joint_limits'])

        # Flexible 3-segment ball-joint continuum neck checks
        mj_joints = {j.get('name') for j in xml_root.iter('joint')}
        expected_segs = {
            f'neck_seg{i}_{ax}' for i in (1, 2, 3) for ax in ('yaw', 'pitch', 'roll')
        }
        assert expected_segs.issubset(mj_joints)
        cables = {t.get('name') for t in xml_root.findall('./tendon/spatial')}
        assert {f'neck_cable_{i}' for i in range(1, 9)}.issubset(cables)
        flex_eqs = {e.get('name') for e in xml_root.findall('./equality/joint')}
        assert {
            f'neck_flex_seg{i}_{ax}' for i in (1, 2, 3) for ax in ('yaw', 'pitch', 'roll')
        }.issubset(flex_eqs)
