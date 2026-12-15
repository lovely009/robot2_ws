"""Validate the derived 40-DOF robot2 model and NeckRbfTransmission wiring."""

from pathlib import Path
import xml.etree.ElementTree as ET

from robot_transmission import Axis, Model
from robot_transmission.coupled_limits import CoupledLimits
from robot_transmission.neck_config import load_neck_config
import yaml

PKG = Path(__file__).resolve().parents[1]
MODEL = PKG / 'models' / 'robot2'


def test_robot2_driver_and_transmissions():
    driver_path = MODEL / 'config' / 'motor_driver.yaml'
    assert driver_path.is_file()
    raw_driver = yaml.safe_load(driver_path.read_text(encoding='utf-8'))['motor_hardware']
    assert 'coupled_limits_file' not in raw_driver

    model = Model.load(str(driver_path))
    assert len(model.actuator_ids) == 37
    assert len(model.joint_names) == 37
    assert set(model.actuator_ids.values()) == set(range(1, 38))
    assert not any(g.name == 'neck_rbf' for g in model.groups)

    excluded = set(raw_driver['gravity_excluded_motor_ids'])
    assert not (set(range(38, 46)) & excluded)

    # Ensure zero-position probe (used by WorkbenchModel) succeeds and maps 0 <-> 0
    zero_state = model.actuator_to_joint({name: Axis(0.0) for name in model.actuator_ids})
    for j in model.joint_names:
        assert abs(zero_state[j].position) < 1e-6, (j, zero_state[j].position)
    zero_act = model.joint_to_actuator({name: Axis(0.0) for name in model.joint_names})
    for a in model.actuator_ids:
        assert abs(zero_act[a].position) < 1e-6, (a, zero_act[a].position)

    # Round-trip hips differential around shifted zero pose
    for pr, pp in ((-0.10, -0.25), (0.0, 0.0), (0.10, -0.15), (0.0, 0.02)):
        q_hips = {name: Axis(0.0) for name in model.joint_names}
        q_hips['pelvis_roll'] = Axis(pr)
        q_hips['pelvis_pitch'] = Axis(pp)
        q_hips_rec = model.actuator_to_joint(model.joint_to_actuator(q_hips))
        assert abs(q_hips_rec['pelvis_roll'].position - pr) < 1e-6
        assert abs(q_hips_rec['pelvis_pitch'].position - pp) < 1e-6

    # Validate independent neck.yaml (8 UART9 servos <-> 3 neck joints via NeckModel)
    neck_path = MODEL / 'config' / 'neck.yaml'
    assert neck_path.is_file()
    neck = load_neck_config(neck_path)
    assert list(neck.joints) == ['neck_yaw', 'neck_pitch', 'neck_roll']
    assert list(neck.model.servo_ids) == list(range(1, 9))
    zero_neck_raw = neck.model.joint_positions_to_raw({j: 0.0 for j in neck.joints})
    zero_neck_q = neck.model.raw_to_joint_positions(zero_neck_raw)
    for j in neck.joints:
        assert abs(zero_neck_q[j]) < 5e-3, (j, zero_neck_q[j])

    q_req = {
        'neck_yaw': Axis(0.2),
        'neck_pitch': Axis(-0.25),
        'neck_roll': Axis(0.15),
    }
    a_cmd = neck.model.joint_to_actuator(q_req)
    q_rec = neck.model.actuator_to_joint(a_cmd)
    for j in neck.joints:
        assert abs(q_rec[j].position - q_req[j].position) < 1e-6


def test_robot2_urdf_and_coupled_limits():
    driver_path = MODEL / 'config' / 'motor_driver.yaml'
    model = Model.load(str(driver_path))
    urdf_path = MODEL / 'urdf' / 'robot2.urdf'
    assert urdf_path.is_file()

    root = ET.parse(urdf_path).getroot()
    assert root.get('name') == 'robot2'
    joints_by_name = {j.get('name'): j for j in root.findall('joint')}
    assert set(model.joint_names).issubset(joints_by_name)

    limits_doc = yaml.safe_load((MODEL / 'config' / 'coupled_limits.yaml').read_text(encoding='utf-8'))
    for jname in model.joint_names:
        j = joints_by_name[jname]
        assert j.get('type') in ('revolute', 'prismatic', 'continuous')
        lim = j.find('limit')
        assert lim is not None
        lo, hi = float(lim.get('lower')), float(lim.get('upper'))
        assert lo <= 0.0 <= hi and lo < hi, (jname, lo, hi)
        assert float(lim.get('velocity')) > 0.0
        assert float(lim.get('effort')) > 0.0
        assert jname in limits_doc['joint_limits']
        cl_lo, cl_hi = limits_doc['joint_limits'][jname]
        assert cl_lo <= 0.0 <= cl_hi, (jname, cl_lo, cl_hi)

    coupled = CoupledLimits(limits_doc['coupled_limits'], model.joint_names)
    zero_targets = {jname: 0.0 for jname in model.joint_names}
    coupled.validate(zero_targets)
    coupled.active_limits(limits_doc['joint_limits'], zero_targets)

    # Verify all 6 CAN body coupled 2D bitmaps in coupled_limits.yaml + neck bitmap in neck.yaml
    from collections import deque
    import math
    cg = limits_doc['coupled_limits']
    assert set(cg) == {'waist', 'hips', 'left_shoulder', 'right_shoulder', 'left_wrist', 'right_wrist'}
    assert 'neck_yaw' not in limits_doc['joint_limits']
    assert limits_doc['joint_limits']['left_scapula_roll'][0] <= math.radians(-15.0)
    assert limits_doc['joint_limits']['right_scapula_roll'][1] >= math.radians(15.0)
    # All 37 CAN body single-axis joint_limits endpoints must pass CoupledLimits.validate() without rounding drift
    for jname, (jl_lo, jl_hi) in limits_doc['joint_limits'].items():
        if jname in ('left_scapula_yaw', 'left_scapula_roll', 'right_scapula_yaw', 'right_scapula_roll',
                     'pelvis_roll', 'pelvis_pitch', 'left_wrist_pitch', 'left_wrist_roll',
                     'right_wrist_pitch', 'right_wrist_roll', 'waist_pitch', 'waist_roll'):
            # Verify endpoints along the axis stay within grid bounds when row/col is valid at 0
            continue
        coupled.validate({**zero_targets, jname: float(jl_lo)})
        coupled.validate({**zero_targets, jname: float(jl_hi)})
    for gname, gspec in cg.items():
        j0, j1 = gspec['joints']
        l0, l1 = float(gspec['lower'][0]), float(gspec['lower'][1])
        step = float(gspec['step'])
        rows = gspec['valid_rows']
        r0, c0 = int(round((0.0 - l0) / step)), int(round((0.0 - l1) / step))
        # Check exact joint_limits endpoints whenever that (endpoint, 0) cell is valid in the bitmap
        if rows[0][c0] == '1':
            coupled.validate({**zero_targets, j0: float(limits_doc['joint_limits'][j0][0])})
        if rows[-1][c0] == '1':
            coupled.validate({**zero_targets, j0: float(limits_doc['joint_limits'][j0][1])})
        if rows[r0][0] == '1':
            coupled.validate({**zero_targets, j1: float(limits_doc['joint_limits'][j1][0])})
        if rows[r0][-1] == '1':
            coupled.validate({**zero_targets, j1: float(limits_doc['joint_limits'][j1][1])})
    # Real shoulder depression poses (including natural gravity-resting scapula pose) must be valid
    coupled.validate({
        **zero_targets,
        'left_scapula_yaw': math.radians(9.0), 'left_scapula_roll': math.radians(-9.0),
        'right_scapula_yaw': math.radians(-9.0), 'right_scapula_roll': math.radians(9.0),
    })
    # Shoulder shrugging must stay clear of newly added neck_base (1-deg margin: yaw=0 max roll is +12 deg)
    try:
        coupled.validate({**zero_targets, 'left_scapula_roll': math.radians(13.0)})
        raise AssertionError('left_shoulder (yaw=0, roll=+13) should be blocked by neck_base margin')
    except ValueError:
        pass
    # Coupled shoulder rod-wall diagonal must reject deep depression combined with large forward yaw
    try:
        coupled.validate({**zero_targets, 'left_scapula_yaw': math.radians(20.0), 'left_scapula_roll': math.radians(-15.0)})
        raise AssertionError('left_shoulder (yaw=+20, roll=-15) should be outside non-square coupled bitmap')
    except ValueError:
        pass
    # Coupled neck ellipse in independent neck.yaml must cover RBF octant corners while rejecting extreme corners
    neck = load_neck_config(MODEL / 'config' / 'neck.yaml')
    neck_zero = {j: 0.0 for j in neck.joints}
    neck.validate_targets({**neck_zero, 'neck_pitch': math.radians(16.5), 'neck_roll': math.radians(12.5)})
    try:
        neck.validate_targets({**neck_zero, 'neck_pitch': math.radians(30.0), 'neck_roll': math.radians(25.0)})
        raise AssertionError('neck (pitch=+30, roll=+25) should be outside elliptical cone bitmap')
    except ValueError:
        pass
    neck_cg = neck.coupled_limits_raw['neck']
    assert neck_cg['valid_rows'] == list(reversed(neck_cg['valid_rows']))
    assert neck_cg['valid_rows'] == [row[::-1] for row in neck_cg['valid_rows']]
    # Coupled hips arrowhead must reject pelvis_roll=±9 deg at pelvis_pitch=-15 deg (housing interference)
    try:
        coupled.validate({**zero_targets, 'pelvis_roll': math.radians(9.0), 'pelvis_pitch': math.radians(-15.0)})
        raise AssertionError('hips (roll=+9, pitch=-15) should be outside non-square coupled bitmap')
    except ValueError:
        pass
    for gname, gspec in cg.items():
        rows = gspec['valid_rows']
        h, w = len(rows), len(rows[0])
        l0, l1 = [float(x) for x in gspec['lower']]
        step = float(gspec['step'])
        r0, c0 = int(round((0.0 - l0) / step)), int(round((0.0 - l1) / step))
        assert rows[r0][c0] == '1', (gname, r0, c0)
        seen = {(r0, c0)}
        q = deque([(r0, c0)])
        while q:
            r, c = q.popleft()
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                nr, nc = r + dr, c + dc
                if 0 <= nr < h and 0 <= nc < w and rows[nr][nc] == '1' and (nr, nc) not in seen:
                    seen.add((nr, nc))
                    q.append((nr, nc))
        ones = sum(row.count('1') for row in rows)
        assert len(seen) == ones, f'{gname} contains disconnected island cells'
        assert ones < h * w, f'{gname} bitmap should reflect non-rectangular coupling'
        for r in range(h):
            assert len([seg for seg in rows[r].split('0') if seg]) <= 1, (gname, 'row_break', r)
        for c in range(w):
            col_str = ''.join(rows[r][c] for r in range(h))
            assert len([seg for seg in col_str.split('0') if seg]) <= 1, (gname, 'col_break', c)
    # Exact L/R mirror symmetry across shoulders & wrists, and roll symmetry across hips & waist
    assert cg['right_shoulder']['valid_rows'] == [row[::-1] for row in reversed(cg['left_shoulder']['valid_rows'])]
    assert cg['right_wrist']['valid_rows'] == [row[::-1] for row in reversed(cg['left_wrist']['valid_rows'])]
    assert cg['hips']['valid_rows'] == list(reversed(cg['hips']['valid_rows']))
    assert cg['waist']['valid_rows'] == [row[::-1] for row in cg['waist']['valid_rows']]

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

    # Verify low-poly collisions in robot2.urdf, per-joint <dynamics>, unified neck limits, and semantic frames
    col_mesh_uris = [m.get('filename') for m in root.findall('.//collision/geometry/mesh')]
    assert len(col_mesh_uris) == 39
    assert all('/meshes/collision/self/c_' in u or u.endswith('/head_collision.STL') for u in col_mesh_uris)
    assert links_by_name['neck_base_link'].find("./collision[@name='neck_base_col']/geometry/box") is not None
    for j in root.findall('joint'):
        if j.get('type') == 'revolute':
            dyn = j.find('dynamics')
            assert dyn is not None, j.get('name')
            assert float(dyn.get('damping')) > 0.0 and float(dyn.get('friction')) > 0.0
    for jn in ('neck_yaw', 'neck_pitch', 'neck_roll'):
        lim = joints_by_name[jn].find('limit')
        assert abs(float(lim.get('effort')) - 4.0) < 1e-6
        assert abs(float(lim.get('velocity')) - 1.5) < 1e-6
    for frame in (
        'left_foot_sole', 'right_foot_sole', 'torso_imu_link', 'pelvis_imu_link',
        'left_hand_tcp', 'right_hand_tcp', 'head_camera_link', 'head_camera_optical_frame',
    ):
        assert frame in links_by_name, f'missing semantic frame {frame}'

    # Verify neck_assets.json authoritative head inertial matches robot2.urdf
    import json
    neck_meta = json.loads((MODEL / 'config' / 'neck_assets.json').read_text(encoding='utf-8'))
    head_meta = neck_meta['head_inertial_in_neck_head_link']
    head_iner = links_by_name['neck_head_link'].find('./inertial/inertia')
    assert abs(float(head_iner.get('ixx')) - float(head_meta['inertia']['ixx'])) < 1e-8
    assert abs(float(head_iner.get('iyy')) - float(head_meta['inertia']['iyy'])) < 1e-8
    assert abs(float(head_iner.get('izz')) - float(head_meta['inertia']['izz'])) < 1e-8

    # Verify semantic robot2.srdf sections
    srdf = ET.parse(MODEL / 'urdf' / 'robot2.srdf').getroot()
    assert srdf.find("virtual_joint[@name='virtual_joint'][@child_link='Base_link']") is not None
    group_names = {g.get('name') for g in srdf.findall('group')}
    assert {'torso', 'neck', 'left_arm', 'right_arm', 'left_leg', 'right_leg', 'whole_body'} <= group_names
    state_names = {s.get('name') for s in srdf.findall('group_state')}
    assert {'neutral', 'standing'} <= state_names
    eef_names = {e.get('name') for e in srdf.findall('end_effector')}
    assert {'left_hand', 'right_hand', 'left_foot', 'right_foot'} <= eef_names


def test_robot2_mujoco_and_sim_assets():
    """Validate MuJoCo MJCF variants, URDF variants, and simulation topology configs."""
    for rel in (
        'mujoco/robot2.xml',
        'mujoco/robot2.torque.xml',
        'urdf/robot2.urdf.xacro',
        'urdf/robot2.standalone.urdf',
        'urdf/robot2.rl.urdf',
        'mujoco/robot2.floating.xml',
        'mujoco/robot2.torque.floating.xml',
        'mujoco/robot2.rl.xml',
        'config/controllers.yaml',
        'config/payloads.yaml',
        'config/simulation_topology.yaml',
        'config/motor_driver.simulation.yaml',
        'config/transmissions.simulation.yaml',
    ):
        assert (MODEL / rel).is_file(), rel
    assert not (MODEL / 'urdf' / 'robot2.standing.urdf').exists()
    assert not (MODEL / 'meshes' / 'visual' / 'native' / 'Base_link.STL').exists()

    # Ensure robot2 is the only model directory in robot_description/models
    model_dirs = sorted(p.name for p in (PKG / 'models').iterdir() if p.is_dir())
    assert model_dirs == ['robot2'], model_dirs

    sim_topo = yaml.safe_load((MODEL / 'config' / 'simulation_topology.yaml').read_text(encoding='utf-8'))
    assert sim_topo['simulation']['model'] == 'robot2'
    assert sim_topo['simulation']['mujoco_model'] == 'robot2.torque.xml'
    for pname, prof in sim_topo['simulation']['profiles'].items():
        assert prof['hard_lower_deg'] < prof['command_lower_deg'] < prof['command_upper_deg'] < prof['hard_upper_deg'], (pname, prof)

    for xml_name, expect_viewer_mode in (
        ('robot2.xml', True),
        ('robot2.torque.xml', False),
    ):
        xml_root = ET.parse(MODEL / 'mujoco' / xml_name).getroot()
        actuators = xml_root.findall('./actuator/*')
        assert len(actuators) == 40, (xml_name, len(actuators))
        act_names = [a.get('name') for a in actuators]
        assert act_names[:37] == [f'motor_{i:02d}' for i in range(1, 38)], (xml_name, act_names[:37])
        assert act_names[37:] == ['neck_yaw', 'neck_pitch', 'neck_roll'], (xml_name, act_names[37:])
        act_joints = [a.get('joint') for a in actuators]
        assert {'neck_yaw', 'neck_pitch', 'neck_roll'}.issubset(act_joints)
        # Neck actuators must share exact symmetric ctrlrange & 4.0 Nm forcerange in both position & torque scenes
        import math
        act_by_name = {a.get('name'): a for a in actuators}
        for jn, deg in (('neck_yaw', 30.0), ('neck_pitch', 30.0), ('neck_roll', 25.0)):
            lo, hi = [float(x) for x in act_by_name[jn].get('ctrlrange').split()]
            assert abs(lo + math.radians(deg)) < 1e-6 and abs(hi - math.radians(deg)) < 1e-6, (xml_name, jn, lo, hi)
            assert act_by_name[jn].get('forcerange') == '-4 4', (xml_name, jn, act_by_name[jn].get('forcerange'))
        # Ensure robot2 is fully self-contained (zero full_body_robot asset paths)
        for mesh in xml_root.findall('./asset/mesh'):
            assert 'full_body_robot' not in mesh.get('file', ''), mesh.get('file')
            assert (MODEL / mesh.get('file', '')).is_file(), mesh.get('file')
        mode_el = xml_root.find("./custom/text[@name='robot_sim_control_mode']")
        assert (mode_el is not None) == expect_viewer_mode

        pos_el = xml_root.find("./custom/text[@name='robot_sim_joint_position']")
        assert pos_el is not None
        import json
        pos_cfg = json.loads(pos_el.get('data'))
        assert pos_cfg['model'] == 'robot2'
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
        # Fixed-base scenes stay rooted at chest (waist_roll)
        assert xml_root.find("./worldbody/body[@name='waist_roll']") is not None
        assert xml_root.find("./worldbody/body[@name='waist_roll']/freejoint") is None
        # Verify upgraded MuJoCo viewer features: cameras, sensors, populated keyframes, head/neck_base collision
        assert len(xml_root.findall('./worldbody/camera')) >= 6
        assert xml_root.find("./sensor/subtreecom[@name='whole_body_com'][@body='waist_roll']") is not None
        assert xml_root.find("./sensor/touch[@name='left_foot_touch']") is not None
        head_sc_geoms = [
            g for g in xml_root.findall(".//body[@name='neck_head_link']/geom")
            if g.get('class') == 'self_collision'
        ]
        assert len(head_sc_geoms) == 1 and head_sc_geoms[0].get('name') == 'head_self_col'
        assert xml_root.find(".//body[@name='neck_base_link']/geom[@name='neck_base_col']") is not None
        keys = {k.get('name'): k for k in xml_root.findall('./keyframe/key')}
        assert {'Neutral', 'Standing'}.issubset(keys)
        assert all(k.get('qpos') for k in keys.values())

    # Verify floating-base full-physics scenes are rooted at pelvis (Base_link)
    for fl_name, expect_ctrl in (('robot2.floating.xml', True), ('robot2.torque.floating.xml', False)):
        fl_root = ET.parse(MODEL / 'mujoco' / fl_name).getroot()
        assert fl_root.find("./worldbody/body[@name='Base_link']/freejoint[@name='root_freejoint']") is not None
        assert fl_root.find("./worldbody/body[@name='waist_roll']") is None
        floor = fl_root.find("./worldbody/geom[@name='floor']")
        assert floor is not None and floor.get('contype') == '1'
        assert fl_root.find(".//geom[@name='left_foot_sole']") is not None
        assert fl_root.find(".//geom[@name='right_foot_sole']") is not None
        assert fl_root.find("./worldbody/body[@name='Base_link']/camera[@name='track']") is not None
        assert fl_root.find("./sensor/subtreecom[@name='whole_body_com'][@body='Base_link']") is not None
        assert fl_root.find("./sensor/framepos[@name='root_pos'][@objname='Base_link']") is not None
        fl_keys = {k.get('name'): k for k in fl_root.findall('./keyframe/key')}
        assert {'Standing', 'Neutral'}.issubset(fl_keys)
        assert len(fl_keys['Standing'].get('qpos', '').split()) == 86
        if expect_ctrl:
            assert len(fl_keys['Standing'].get('ctrl', '').split()) == 40

    # Verify dedicated RL training MJCF (pelvis Base_link root, pure serial 40-DOF, primitive collisions)
    rl_xml = ET.parse(MODEL / 'mujoco' / 'robot2.rl.xml').getroot()
    assert rl_xml.find("./worldbody/body[@name='Base_link']/freejoint[@name='root_freejoint']") is not None
    assert rl_xml.find('./equality') is None
    assert rl_xml.find('./tendon') is None
    rl_acts = rl_xml.findall('./actuator/position')
    assert len(rl_acts) == 40
    assert {a.get('name') for a in rl_acts} == {a.get('joint') for a in rl_acts}
    for mesh in rl_xml.findall('./asset/mesh'):
        assert (MODEL / mesh.get('file', '')).is_file(), mesh.get('file')
    rl_keys = {k.get('name'): k for k in rl_xml.findall('./keyframe/key')}
    assert {'Standing', 'Neutral'}.issubset(rl_keys)
    assert len(rl_keys['Standing'].get('qpos', '').split()) == 47
    assert len(rl_keys['Standing'].get('ctrl', '').split()) == 40

    # Verify dedicated RL training URDF (pelvis Base_link root, pure serial 40-DOF, primitive collisions)
    rl_urdf = ET.parse(MODEL / 'urdf' / 'robot2.rl.urdf').getroot()
    assert rl_urdf.get('name') == 'robot2_rl'
    urdf_links = {l.get('name') for l in rl_urdf.findall('link')}
    urdf_children = {j.find('child').get('link') for j in rl_urdf.findall('joint')}
    assert urdf_links - urdf_children == {'Base_link'}
    assert len([j for j in rl_urdf.findall('joint') if j.get('type') == 'revolute']) == 40
    assert rl_urdf.findall('.//collision/geometry/mesh') == []
    assert len(rl_urdf.findall('.//collision/geometry/*')) == 22


def test_robot2_standard_pose_and_zero_based_motor_params():
    import json

    driver_path = MODEL / 'config' / 'motor_driver.yaml'
    model = Model.load(str(driver_path))
    limits_doc = yaml.safe_load((MODEL / 'config' / 'coupled_limits.yaml').read_text(encoding='utf-8'))
    coupled = CoupledLimits(limits_doc['coupled_limits'], model.joint_names)

    # 1. Verify standing.json (standard starting pose) differs from q=0 calibration zero on hips + legs
    neck = load_neck_config(MODEL / 'config' / 'neck.yaml')
    standing = json.loads((MODEL / 'config' / 'standing.json').read_text(encoding='utf-8'))
    assert set(standing) == set(model.joint_names) | set(neck.joints)
    coupled.validate({j: standing[j] for j in model.joint_names})
    neck.validate_targets({j: standing[j] for j in neck.joints})
    assert standing['pelvis_pitch'] < -0.2
    assert abs(standing['pelvis_roll']) < 1e-6
    # Mean hip pitch cancels pelvis_pitch while small symmetric leg trims align both feet flat & level
    mean_hip_pitch = 0.5 * (standing['left_hip_pitch'] + standing['right_hip_pitch'])
    assert abs(mean_hip_pitch + standing['pelvis_pitch']) < 1e-3
    assert abs(standing['left_hip_pitch'] - standing['right_hip_pitch']) < 0.03
    assert abs(standing['left_ankle_pitch'] + standing['right_ankle_pitch']) < 0.01

    # 2. Verify all 37 motors in motor_params.yaml align with zero-based limits and contain both zero & standing
    mp = yaml.safe_load((MODEL / 'config' / 'motor_params.yaml').read_text(encoding='utf-8'))
    by_id = {m['id']: m['overrides'] for m in mp['motors']}
    tr = yaml.safe_load((MODEL / 'config' / 'transmissions.yaml').read_text(encoding='utf-8'))['transmissions']
    stand_act = model.joint_to_actuator({name: Axis(float(standing[name])) for name in model.joint_names})
    for mid in range(1, 38):
        mname = f'motor_{mid:02d}'
        pmin, pmax = float(by_id[mid]['pos_min']), float(by_id[mid]['pos_max'])
        assert -3.14 <= pmin < pmax <= 3.14, (mid, pmin, pmax)
        # Calibration zero (0.0) and standard pose must both lie strictly within firmware limits
        assert pmin <= 0.0 <= pmax, (mid, pmin, pmax)
        assert pmin < stand_act[mname].position < pmax, (mid, stand_act[mname].position, pmin, pmax)
        # Direct-drive motors must wrap zero-based joint_limits with 0.05 rad safety margin (clamped to +-3.14)
        for tg in tr.values():
            if mname in tg['actuators'] and tg['plugin'] == 'transmission_interface/SimpleTransmission':
                jlo, jhi = [float(x) for x in limits_doc['joint_limits'][tg['joints'][0]]]
                red = float(tg['actuator_reduction'][0])
                mlo, mhi = (-jhi, -jlo) if red < 0 else (jlo, jhi)
                assert abs(pmin - max(-3.14, round(mlo - 0.05, 4))) < 1e-3, (mid, pmin, mlo)
                assert abs(pmax - min(3.14, round(mhi + 0.05, 4))) < 1e-3, (mid, pmax, mhi)
                break
