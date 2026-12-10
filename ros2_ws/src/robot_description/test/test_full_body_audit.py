"""Full-stack audit tests for full_body_robot model, limits, transmissions, motor params, and sync."""
from __future__ import annotations

import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

REPO_ROOT = Path(__file__).resolve().parents[4]
PKG = Path(__file__).resolve().parents[1]
MODEL = PKG / 'models/full_body_robot'
URDF_DIR = MODEL / 'urdf'
MJCF_DIR = MODEL / 'mujoco'
CFG_DIR = MODEL / 'config'

EXPECTED_JOINT_AXES = {
    'waist_yaw': [0, 0, -1], 'waist_pitch': [0, -1, 0], 'waist_roll': [-1, 0, 0],
    'pelvis_roll': [1, 0, 0], 'pelvis_pitch': [0, 1, 0],
    'left_scapula_yaw': [0, 0, 1], 'left_scapula_roll': [1, 0, 0],
    'left_shoulder_pitch': [0, 1, 0], 'left_shoulder_roll': [1, 0, 0], 'left_shoulder_yaw': [0, 0, 1],
    'left_elbow_pitch': [0, 1, 0], 'left_forearm_yaw': [0, 0, 1],
    'left_wrist_pitch': [0, 1, 0], 'left_wrist_roll': [1, 0, 0],
    'right_scapula_yaw': [0, 0, 1], 'right_scapula_roll': [1, 0, 0],
    'right_shoulder_pitch': [0, 1, 0], 'right_shoulder_roll': [1, 0, 0], 'right_shoulder_yaw': [0, 0, 1],
    'right_elbow_pitch': [0, 1, 0], 'right_forearm_yaw': [0, 0, 1],
    'right_wrist_pitch': [0, 1, 0], 'right_wrist_roll': [1, 0, 0],
    'left_hip_yaw': [0, 0, 1], 'left_hip_roll': [1, 0, 0], 'left_hip_pitch': [0, 1, 0],
    'left_knee_pitch': [0, 1, 0], 'left_ankle_pitch': [0, 1, 0], 'left_ankle_roll': [1, 0, 0],
    'left_shank_yaw': [0, 0, 1],
    'right_hip_yaw': [0, 0, 1], 'right_hip_roll': [1, 0, 0], 'right_hip_pitch': [0, 1, 0],
    'right_knee_pitch': [0, 1, 0], 'right_ankle_pitch': [0, 1, 0], 'right_ankle_roll': [1, 0, 0],
    'right_shank_yaw': [0, 0, 1],
}

EXPECTED_DIRECT_CW = {
    'motor_01': 1, 'motor_08': 1, 'motor_09': -1, 'motor_10': -1, 'motor_11': -1, 'motor_12': -1,
    'motor_17': -1, 'motor_18': -1, 'motor_19': -1, 'motor_20': 1, 'motor_21': -1, 'motor_24': 1,
    'motor_25': 1, 'motor_26': -1, 'motor_27': 1, 'motor_28': -1, 'motor_29': 1, 'motor_30': -1,
    'motor_31': -1, 'motor_32': 1, 'motor_33': -1, 'motor_34': -1, 'motor_35': -1, 'motor_36': -1, 'motor_37': -1,
}

EXPECTED_DIFF_CW = {
    'waist': [1, -1],
    'hips': [1, 1],
    'left_shoulder': [1, -1],
    'right_shoulder': [1, 1],
    'left_wrist': [1, -1],
    'right_wrist': [-1, 1],
}


def _urdf_world_axes_and_limits(urdf_path: Path):
    root = ET.parse(urdf_path).getroot()
    links = {l.get('name'): l for l in root.findall('link')}
    joints = {j.get('name'): j for j in root.findall('joint') if j.get('type') != 'fixed'}
    by_parent: dict[str, list[ET.Element]] = {}
    children = set()
    for j in root.findall('joint'):
        p, c = j.find('parent').get('link'), j.find('child').get('link')
        by_parent.setdefault(p, []).append(j)
        children.add(c)
    root_link = next(l for l in links if l not in children)
    frames = {root_link: Rotation.identity()}
    axes, limits = {}, {}
    stack = [root_link]
    while stack:
        p = stack.pop()
        pr = frames[p]
        for j in by_parent.get(p, []):
            c = j.find('child').get('link')
            o = j.find('origin')
            rpy = np.fromstring(o.get('rpy', '0 0 0'), sep=' ') if o is not None else np.zeros(3)
            cr = pr * Rotation.from_euler('xyz', rpy)
            frames[c] = cr
            if j.get('type') != 'fixed':
                jn = j.get('name')
                ax = np.fromstring(j.find('axis').get('xyz'), sep=' ')
                w_ax = cr.apply(ax)
                axes[jn] = w_ax / np.linalg.norm(w_ax)
                lim = j.find('limit')
                if lim is not None:
                    limits[jn] = (float(lim.get('lower')), float(lim.get('upper')), float(lim.get('effort')), float(lim.get('velocity')))
            stack.append(c)
    return root, links, joints, axes, limits


def test_urdf_axes_inertias_and_mass():
    root, links, joints, axes, limits = _urdf_world_axes_and_limits(URDF_DIR / 'full_body_robot.urdf')
    assert len(links) == 41
    assert len(joints) == 37
    assert set(axes) == set(EXPECTED_JOINT_AXES)
    for jn, expected in EXPECTED_JOINT_AXES.items():
        dot = float(np.dot(axes[jn], expected))
        assert dot > 0.90, f'{jn}: axis {axes[jn]} disagrees with {expected} (dot={dot:.3f})'

    total_mass = 0.0
    for lname, link in links.items():
        inert = link.find('inertial')
        if inert is None:
            continue
        mass = float(inert.find('mass').get('value'))
        total_mass += mass
        if mass > 0:
            im = inert.find('inertia').attrib
            I = np.array([
                [float(im['ixx']), float(im['ixy']), float(im['ixz'])],
                [float(im['ixy']), float(im['iyy']), float(im['iyz'])],
                [float(im['ixz']), float(im['iyz']), float(im['izz'])],
            ])
            eigs = np.linalg.eigvalsh(I)
            assert np.all(eigs > 0), f'{lname}: non-PD inertia {eigs}'
            assert eigs[0] + eigs[1] > eigs[2], f'{lname}: triangle inequality violated {eigs}'
    assert total_mass == pytest.approx(27.2, abs=0.05)

    for jn in ('left_wrist_pitch', 'left_wrist_roll', 'right_wrist_pitch',
               'right_wrist_roll', 'left_ankle_roll', 'right_ankle_roll'):
        assert limits[jn][2] == pytest.approx(1.8)


def test_urdf_mjcf_yaml_limit_consistency():
    _, _, _, _, base_limits = _urdf_world_axes_and_limits(URDF_DIR / 'full_body_robot.urdf')
    for variant in ('full_body_robot.mapping.urdf', 'full_body_robot.standing.urdf',
                    'full_body_robot.standalone.urdf', 'full_body_robot.hil.urdf'):
        _, _, _, _, v_limits = _urdf_world_axes_and_limits(URDF_DIR / variant)
        assert set(base_limits).issubset(set(v_limits)), variant
        for jn, (lo, hi, _, _) in base_limits.items():
            assert v_limits[jn][0] == pytest.approx(lo, abs=1e-4), f'{variant}:{jn} lower'
            assert v_limits[jn][1] == pytest.approx(hi, abs=1e-4), f'{variant}:{jn} upper'

    sim_limits = yaml.safe_load((CFG_DIR / 'simulation_limits.yaml').read_text())['joint_limits']
    coupled = yaml.safe_load((CFG_DIR / 'coupled_limits.yaml').read_text())['joint_limits']
    coupled_hil = yaml.safe_load((CFG_DIR / 'coupled_limits.hil.yaml').read_text())['joint_limits']
    preview = yaml.safe_load((CFG_DIR / 'motion_preview_limits.yaml').read_text())['joint_limits']
    topo = yaml.safe_load((CFG_DIR / 'simulation_topology.yaml').read_text())['simulation']

    assert topo['control_mode'] == 'effort'
    assert len(topo['motors']) == 37

    for label, tbl in (('simulation_limits', sim_limits), ('motion_preview_limits', preview)):
        for jn, (lo, hi, _, _) in base_limits.items():
            assert tbl[jn]['lower'] == pytest.approx(lo, abs=1e-4), f'{label}:{jn} lower'
            assert tbl[jn]['upper'] == pytest.approx(hi, abs=1e-4), f'{label}:{jn} upper'

    for label, tbl in (('coupled_limits', coupled), ('coupled_limits.hil', coupled_hil)):
        for jn, (lo, hi, _, _) in base_limits.items():
            assert tbl[jn][0] == pytest.approx(lo, abs=1e-4), f'{label}:{jn} lower'
            assert tbl[jn][1] == pytest.approx(hi, abs=1e-4), f'{label}:{jn} upper'

    # Left and right wrists are symmetric: roll > pitch travel on both sides.
    lw_p = base_limits['left_wrist_pitch']
    lw_r = base_limits['left_wrist_roll']
    assert (lw_r[1] - lw_r[0]) > (lw_p[1] - lw_p[0]) + 0.1
    rw_p = base_limits['right_wrist_pitch']
    rw_r = base_limits['right_wrist_roll']
    assert (rw_r[1] - rw_r[0]) > (rw_p[1] - rw_p[0]) + 0.1


def test_mujoco_models_keyframes_closures_and_pd_hold():
    mujoco = pytest.importorskip('mujoco')
    for name in ('full_body_robot.xml', 'full_body_robot.180deg.xml'):
        mj = mujoco.MjModel.from_xml_path(str(MJCF_DIR / name))
        keys = [mj.key(i).name for i in range(mj.nkey)]
        assert 'Neutral' in keys and 'Standing' in keys, f'{name} missing keyframes: {keys}'

    mj_t = mujoco.MjModel.from_xml_path(str(MJCF_DIR / 'full_body_robot.torque.xml'))
    assert mj_t.nu == 37
    assert mj_t.neq == 10
    assert float(mj_t.body_mass.sum()) == pytest.approx(27.4, abs=0.05)
    geom_names = [mj_t.geom(i).name for i in range(mj_t.ngeom)]
    assert 'floor' not in geom_names and 'ground' not in geom_names

    data = mujoco.MjData(mj_t)
    mujoco.mj_forward(mj_t, data)
    assert float(np.max(np.abs(data.efc_pos[:mj_t.neq * 3]))) < 1e-4 if mj_t.neq else True
    for _ in range(200):
        mujoco.mj_step(mj_t, data)
    # Check 3D point equality constraint violations remain tiny after 200-step PD hold
    eq_err = 0.0
    for i in range(mj_t.neq):
        p1 = data.site_xpos[mj_t.eq_obj1id[i]] if mj_t.eq_objtype[i] == mujoco.mjtObj.mjOBJ_SITE else np.zeros(3)
        p2 = data.site_xpos[mj_t.eq_obj2id[i]] if mj_t.eq_objtype[i] == mujoco.mjtObj.mjOBJ_SITE else np.zeros(3)
        eq_err = max(eq_err, float(np.linalg.norm(p1 - p2)))
    assert eq_err < 1e-3


def test_transmissions_cw_signs_gains_and_disabled_groups():
    from robot_transmission import Axis, Model

    drv_cfg = yaml.safe_load((CFG_DIR / 'motor_driver.yaml').read_text())['motor_hardware']
    assert not drv_cfg.get('disabled_groups')
    expected_excluded = [1, 2, 3, 4, 5, 6, 7, 13, 14, 15, 16, 22, 23]
    expected_gains = {
        **{
            f'{side}_{joint}': 0.4
            for side in ('left', 'right')
            for joint in ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch', 'forearm_yaw')
        },
        **{
            f'{side}_{joint}': 0.5
            for side in ('left', 'right')
            for joint in ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee_pitch', 'shank_yaw', 'ankle_pitch', 'ankle_roll')
        },
    }
    assert drv_cfg.get('gravity_excluded_motor_ids') == expected_excluded
    assert drv_cfg.get('gravity_joint_effort_gains') == expected_gains
    for cfg_name in ('motor_driver.hil.yaml', 'motor_driver.simulation.yaml'):
        other_cfg = yaml.safe_load((CFG_DIR / cfg_name).read_text())['motor_hardware']
        assert other_cfg.get('gravity_excluded_motor_ids') == expected_excluded
        assert other_cfg.get('gravity_joint_effort_gains') == expected_gains
    high_stiffness_ids = {1, 2, 3, 4, 5, 6, 7, 13, 14, 15, 16, 22, 23}
    for m in drv_cfg['motors'].values():
        mid = m['id']
        kp, kd = m['command']['kp'], m['command']['kd']
        if m['type'] == 'cerb_r58_101':
            assert (kp, kd) == ((60.0, 2.0) if mid in high_stiffness_ids else (30.0, 1.0))
        elif m['type'] == 'cerb_r48_101':
            assert (kp, kd) == ((30.0, 1.0) if mid in high_stiffness_ids else (15.0, 0.5))
        elif m['type'] == 'vaxor_2550':
            assert (kp, kd) == ((0.008, 1.0) if mid in high_stiffness_ids else (0.004, 0.5))

    trans = yaml.safe_load((CFG_DIR / 'transmissions.yaml').read_text())['transmissions']
    trans_hil = yaml.safe_load((CFG_DIR / 'transmissions.hil.yaml').read_text())['transmissions']
    assert trans_hil == trans
    assert trans['left_shoulder']['actuators'] == ['motor_07', 'motor_06']
    assert trans['right_shoulder']['actuators'] == ['motor_16', 'motor_15']
    for name, entry in trans.items():
        if entry['plugin'] == 'transmission_interface/SimpleTransmission':
            act = entry['actuators'][0]
            assert entry['actuator_reduction'] == [EXPECTED_DIRECT_CW[act]], name
        else:
            assert entry['actuator_reduction'] == EXPECTED_DIFF_CW[name], name

    for cfg_name in ('motor_driver.yaml', 'motor_driver.hil.yaml'):
        model = Model.load(str(CFG_DIR / cfg_name))
        assert len(model.actuator_ids) == 37
        assert len(model.joint_names) == 37
        for group in model.groups:
            if len(group.actuators) != 2:
                continue
            for q in ((0.0, 0.0), (0.03, -0.02), (-0.03, 0.02)):
                src = {jn: Axis(val, 0.1, 0.2) for jn, val in zip(group.joints, q)}
                act = model.joint_to_actuator(src)
                rec = model.actuator_to_joint(act)
                for jn in group.joints:
                    assert rec[jn].position == pytest.approx(src[jn].position, abs=1e-6)
                    assert rec[jn].velocity == pytest.approx(src[jn].velocity, abs=1e-6)
                    assert rec[jn].effort == pytest.approx(src[jn].effort, abs=1e-6)

    hil_model = Model.load(str(CFG_DIR / 'motor_driver.hil.yaml'))
    sim_model = Model.load(str(CFG_DIR / 'motor_driver.simulation.yaml'))
    for group in hil_model.groups:
        src = (
            {group.joints[0]: Axis(0.04, 0.15, 0.5), group.joints[1]: Axis(-0.02, -0.1, 0.3)}
            if len(group.joints) == 2
            else {group.joints[0]: Axis(0.12, 0.2, 1.0)}
        )
        act_cw = hil_model.joint_to_actuator(src)
        mj_raw = sim_model.actuator_to_joint(act_cw)
        act_fb = sim_model.joint_to_actuator(mj_raw)
        rec = hil_model.actuator_to_joint(act_fb)
        for jn in group.joints:
            assert rec[jn].position == pytest.approx(src[jn].position, abs=1e-6)
            assert rec[jn].velocity == pytest.approx(src[jn].velocity, abs=1e-6)
            assert rec[jn].effort == pytest.approx(src[jn].effort, abs=1e-6)


def test_motor_params_specs_and_safety_bounds():
    mujoco = pytest.importorskip('mujoco')
    from motor_hardware_interface.motor_param_sync import load_motor_params

    params = load_motor_params(str(CFG_DIR / 'motor_params.yaml'))
    assert set(params) == set(range(1, 38))

    mj = mujoco.MjModel.from_xml_path(str(MJCF_DIR / 'full_body_robot.xml'))
    drv = yaml.safe_load((CFG_DIR / 'motor_driver.yaml').read_text())['motor_hardware']['motors']
    sim_drv = yaml.safe_load((CFG_DIR / 'motor_driver.simulation.yaml').read_text())['motor_hardware']['motors']
    trans = yaml.safe_load((CFG_DIR / 'transmissions.yaml').read_text())['transmissions']
    act_to_mj = {mname: sim_drv[mname]['joint'] for mname in drv}
    act_sign = {}
    for entry in trans.values():
        for act, red in zip(entry['actuators'], entry['actuator_reduction']):
            act_sign[act] = float(red)

    high_stiffness_ids = {1, 2, 3, 4, 5, 6, 7, 13, 14, 15, 16, 22, 23}
    for mname, m in drv.items():
        mid = m['id']
        p = params[mid]
        high = mid in high_stiffness_ids
        if m['type'] == 'vaxor_2550':
            assert p['torque_limit'] == pytest.approx(1.8)
            assert p['vel_limit'] == pytest.approx(4.189)
            assert (p['kp'], p['kd']) == ((0.008, 1.0) if high else (0.004, 0.5))
            assert 'max_spring_torque_nm' not in m['command']
        elif m['type'] == 'cerb_r48_101':
            assert p['torque_limit'] == pytest.approx(11.0)
            assert p['vel_limit'] == pytest.approx(3.14)
            assert (p['kp'], p['kd']) == ((30.0, 1.0) if high else (15.0, 0.5))
            if high:
                assert 'max_spring_torque_nm' not in m['command']
            else:
                assert m['command']['max_spring_torque_nm'] == pytest.approx(1.0)
        elif m['type'] == 'cerb_r58_101':
            assert p['torque_limit'] == pytest.approx(36.0)
            assert p['vel_limit'] == pytest.approx(3.14)
            assert (p['kp'], p['kd']) == ((60.0, 2.0) if high else (30.0, 1.0))
            if high:
                assert 'max_spring_torque_nm' not in m['command']
            else:
                assert m['command']['max_spring_torque_nm'] == pytest.approx(1.5)

        idx = next(i for i in range(mj.nu) if mj.joint(mj.actuator_trnid[i, 0]).name == act_to_mj[mname])
        lo, hi = mj.actuator_ctrlrange[idx]
        if act_sign[mname] < 0:
            lo, hi = -hi, -lo
        assert p['pos_min'] <= max(-3.14, lo - 0.049), f'{mname} pos_min too tight'
        assert p['pos_max'] >= min(3.14, hi + 0.049), f'{mname} pos_max too tight'


def test_bvh_hashes_and_install_sync():
    gp = yaml.safe_load((REPO_ROOT / 'ros2_ws/src/bvh_broadcaster/config/generic_profiles.yaml').read_text())
    hashes = {p['urdf_sha256'] for p in gp['profiles']}
    for u in ('full_body_robot.urdf', 'full_body_robot.standalone.urdf', 'full_body_robot.standing.urdf'):
        h = hashlib.sha256((URDF_DIR / u).read_bytes()).hexdigest()
        assert h in hashes, f'{u} sha256 {h} missing from bvh_broadcaster/config/generic_profiles.yaml'

    install_model = REPO_ROOT / 'ros2_ws/install/robot_description/share/robot_description/models/full_body_robot'
    if not install_model.is_dir():
        pytest.skip('install tree not present')
    for rel in ('urdf/full_body_robot.urdf', 'config/motor_driver.yaml', 'config/transmissions.yaml',
                'config/transmissions.hil.yaml', 'config/transmissions.simulation.yaml',
                'config/motor_params.yaml', 'mujoco/full_body_robot.xml'):
        assert (MODEL / rel).read_bytes() == (install_model / rel).read_bytes(), f'src vs install mismatch: {rel}'
