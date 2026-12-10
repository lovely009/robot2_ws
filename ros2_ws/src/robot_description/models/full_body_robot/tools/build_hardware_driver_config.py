#!/usr/bin/env python3
"""Generate calibrated motor_driver.yaml, transmissions.yaml, transmissions.simulation.yaml, and coupled_limits.yaml for full_body_robot."""
from __future__ import annotations

import json
import os
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

TOOLS_DIR = Path(__file__).resolve().parent
MODEL = TOOLS_DIR.parent
sys.path.insert(0, str(TOOLS_DIR))
import build_hil_config as hil  # noqa: E402

# Hardware-calibrated right-arm anchors used to sanity-check CAD CW derivation.
CALIBRATED_DIRECT_ANCHORS: dict[str, int] = {
    'left_shoulder_pitch': 1,
    'right_elbow_pitch': 1,
}

# Hardware-confirmed mounting overrides where CAD geometry has inverted motor orientation.
# Hardware testing confirmed both left_hip_roll (motor_25) and right_hip_roll (motor_32)
# have CW actuator_reduction = 1.
# Real robot also mounts left_shoulder_roll and right_shoulder_roll with output flange plates
# facing -X (rearward), opposite to the CAD model (+X forward).
HARDWARE_DIRECT_SIGN_OVERRIDES: dict[str, int] = {
    'left_hip_roll': 1,
    'left_shoulder_roll': -1,
    'right_shoulder_roll': -1,
    'right_hip_roll': 1,
}

# Fixing shoulder crank phase to the weighed CAD +11° branch restored agreement with
# CAD housing CW inference (left_shoulder = +1, right_shoulder = -1) while keeping
# the same physical motor rotation direction for scapula_roll.
HARDWARE_DIFF_SIGN_OVERRIDES: dict[tuple[str, int], int] = {}

# Temporarily disabled coupled groups on real hardware (empty when all groups are enabled).
DISABLED_GROUPS: list[str] = []

GRAVITY_EXCLUDED_MOTOR_IDS: list[int] = [1, 2, 3, 4, 5, 6, 7, 13, 14, 15, 16, 22, 23]

GRAVITY_JOINT_EFFORT_GAINS: dict[str, float] = {
    'left_shoulder_pitch': 0.4,
    'left_shoulder_roll': 0.4,
    'left_shoulder_yaw': 0.4,
    'left_elbow_pitch': 0.4,
    'left_forearm_yaw': 0.4,
    'right_shoulder_pitch': 0.4,
    'right_shoulder_roll': 0.4,
    'right_shoulder_yaw': 0.4,
    'right_elbow_pitch': 0.4,
    'right_forearm_yaw': 0.4,
    'left_hip_pitch': 0.5,
    'left_hip_roll': 0.5,
    'left_hip_yaw': 0.5,
    'left_knee_pitch': 0.5,
    'left_shank_yaw': 0.5,
    'left_ankle_pitch': 0.5,
    'left_ankle_roll': 0.5,
    'right_hip_pitch': 0.5,
    'right_hip_roll': 0.5,
    'right_hip_yaw': 0.5,
    'right_knee_pitch': 0.5,
    'right_shank_yaw': 0.5,
    'right_ankle_pitch': 0.5,
    'right_ankle_roll': 0.5,
}

DEFAULT_SPRING_TORQUE_LIMITS_BY_TYPE: dict[str, float] = {
    'cerb_r48_101': 1.0,
    'cerb_r58_101': 1.5,
}

DIFF_REF_LINKS: dict[str, str] = {
    'waist': 'waist_yaw',
    'hips': 'Base_link',
    'left_shoulder': 'waist_roll',
    'right_shoulder': 'waist_roll',
    'left_wrist': 'left_forearm_yaw',
    'right_wrist': 'right_forearm_yaw',
}


def _load_stl_pts(path: Path) -> np.ndarray:
    data = path.read_bytes()
    n = struct.unpack_from('<I', data, 80)[0]
    dt = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
    return np.frombuffer(data, dtype=dt, offset=84, count=n)['v'].reshape(-1, 3).astype(np.float64)


def _urdf_world_frames(root: ET.Element) -> dict[str, tuple[np.ndarray, Rotation]]:
    links = {l.get('name'): l for l in root.findall('link')}
    joints = {j.get('name'): j for j in root.findall('joint')}
    by_parent: dict[str, list[ET.Element]] = {}
    children = set()
    for j in joints.values():
        p, c = j.find('parent').get('link'), j.find('child').get('link')
        by_parent.setdefault(p, []).append(j)
        children.add(c)
    root_link = next(l for l in links if l not in children)
    frames: dict[str, tuple[np.ndarray, Rotation]] = {root_link: (np.zeros(3), Rotation.identity())}
    stack = [root_link]
    while stack:
        p = stack.pop()
        pp, pr = frames[p]
        for j in by_parent.get(p, []):
            c = j.find('child').get('link')
            o = j.find('origin')
            xyz = np.fromstring(o.get('xyz', '0 0 0'), sep=' ') if o is not None else np.zeros(3)
            rpy = np.fromstring(o.get('rpy', '0 0 0'), sep=' ') if o is not None else np.zeros(3)
            frames[c] = (pp + pr.apply(xyz), pr * Rotation.from_euler('xyz', rpy))
            stack.append(c)
    return frames


def compute_direct_cw_signs(urdf_path: Path) -> dict[str, int]:
    """Determine CW actuator_reduction (-1 or +1) from CAD motor stator vs rotor/output geometry.

    URDF joints follow the right-hand rule (+axis). Looking down the outward motor shaft
    (from stator toward output rotor/hub), by the right-hand rule CW aligns with +shaft:
      shaft along +eff_ax -> CW = +1
      shaft along -eff_ax -> CW = -1
    """
    root = ET.parse(urdf_path).getroot()
    frames = _urdf_world_frames(root)
    links = {l.get('name'): l for l in root.findall('link')}
    joints = {j.get('name'): j for j in root.findall('joint')}

    stator_meshes: dict[str, tuple[str, ET.Element]] = {}
    for lname, link in links.items():
        for col in link.findall('collision'):
            mesh_el = col.find('geometry/mesh')
            if mesh_el is None:
                continue
            fn = mesh_el.get('filename', '')
            if fn.endswith('_R58.STL') or fn.endswith('_R48.STL'):
                jn = Path(fn).name.rsplit('_R', 1)[0]
                stator_meshes[jn] = (lname, col)

    signs: dict[str, int] = {}
    for jn, j in joints.items():
        if j.attrib.get('type') == 'fixed':
            continue
        child_l = j.find('child').get('link')
        parent_l = j.find('parent').get('link')
        j_pos, j_rot = frames[child_l]
        ax_l = np.fromstring(j.find('axis').attrib['xyz'], sep=' ')
        ax_w = j_rot.apply(ax_l / np.linalg.norm(ax_l))
        eff_ax = -ax_w if child_l.endswith('_axis_frame') else ax_w

        if jn in stator_meshes:
            host_l, col = stator_meshes[jn]
            hp, hr = frames[host_l]
            o = col.find('origin')
            c_xyz = np.fromstring(o.get('xyz', '0 0 0'), sep=' ') if o is not None else np.zeros(3)
            c_rpy = np.fromstring(o.get('rpy', '0 0 0'), sep=' ') if o is not None else np.zeros(3)
            fn = col.find('geometry/mesh').attrib['filename'].split('models/full_body_robot/')[-1]
            s_w = (hr * Rotation.from_euler('xyz', c_rpy)).apply(_load_stl_pts(MODEL / fn)) + (hp + hr.apply(c_xyz))
            s_ax = (s_w - j_pos) @ eff_ax
            s_mid = 0.5 * float(s_ax.min() + s_ax.max())

            target_l = parent_l if child_l.endswith('_axis_frame') else child_l
            tp, tr = frames[target_l]
            vis_fn = links[target_l].find('visual/geometry/mesh').attrib['filename'].split('models/full_body_robot/')[-1]
            v_w = tr.apply(_load_stl_pts(MODEL / vis_fn)) + tp
            dv = v_w - j_pos
            r_ax = dv @ eff_ax
            r_rad = np.linalg.norm(dv - np.outer(r_ax, eff_ax), axis=1)
            near = r_ax[r_rad < 0.035]
            if len(near) < 10:
                raise ValueError(f'{jn}: insufficient rotor vertices near axis ({len(near)})')
            r_mid = 0.5 * float(near.min() + near.max())
            if abs(r_mid - s_mid) < 2e-3:
                raise ValueError(f'{jn}: ambiguous stator/rotor axial separation ({r_mid - s_mid:.4f} m)')
            signs[jn] = 1 if r_mid > s_mid else -1
        else:
            if 'hip_roll' not in jn and 'ankle_roll' not in jn:
                continue
            # Joints without separate *_R58/_R48 STL (hip_roll R58: r in [24,33]mm; ankle_roll VAXOR25: r in [10,15]mm)
            p_vis = links[parent_l].find('visual/geometry/mesh')
            c_vis = links[child_l].find('visual/geometry/mesh')
            if p_vis is None or c_vis is None:
                continue
            r_lo, r_hi = (0.024, 0.033) if 'hip_roll' in jn else (0.010, 0.015)
            pp, pr = frames[parent_l]
            p_fn = p_vis.attrib['filename'].split('models/full_body_robot/')[-1]
            c_fn = c_vis.attrib['filename'].split('models/full_body_robot/')[-1]
            p_w = pr.apply(_load_stl_pts(MODEL / p_fn)) + pp
            c_w = j_rot.apply(_load_stl_pts(MODEL / c_fn)) + j_pos

            def _cyl_med(pts: np.ndarray) -> float:
                dv = pts - j_pos
                ax_d = dv @ eff_ax
                rad = np.linalg.norm(dv - np.outer(ax_d, eff_ax), axis=1)
                cyl = (pts @ eff_ax)[(rad >= r_lo) & (rad <= r_hi)]
                if len(cyl) < 10:
                    raise ValueError(f'{jn}: insufficient cylinder points ({len(cyl)})')
                return float(np.median(cyl))

            p_med = _cyl_med(p_w)
            c_med = _cyl_med(c_w)
            if abs(c_med - p_med) < 2e-3:
                raise ValueError(f'{jn}: ambiguous cylinder separation ({c_med - p_med:.4f} m)')
            signs[jn] = 1 if c_med > p_med else -1

    for anchor, expected in CALIBRATED_DIRECT_ANCHORS.items():
        if signs.get(anchor) != expected:
            raise AssertionError(f'Anchor mismatch for {anchor}: computed {signs.get(anchor)}, expected {expected}')
    for jn, override_sign in HARDWARE_DIRECT_SIGN_OVERRIDES.items():
        if jn not in signs:
            raise KeyError(f'Override joint {jn} not found in computed direct signs')
        signs[jn] = override_sign
    return signs


def compute_differential_cw_signs(urdf_path: Path, mjcf_root: ET.Element, motor_specs: dict) -> dict[str, tuple[int, int]]:
    """Determine CW actuator_reduction (-1 or +1) for each motor in the 6 differential groups from CAD housing geometry."""
    joints, _ = hil.zero_geometry(mjcf_root)
    urdf_root = ET.parse(urdf_path).getroot()
    frames = _urdf_world_frames(urdf_root)
    links = {l.get('name'): l for l in urdf_root.findall('link')}
    topology = yaml.safe_load((MODEL / 'config/motor_topology.yaml').read_text())
    direct_signs = compute_direct_cw_signs(urdf_path)

    diff_signs: dict[str, tuple[int, int]] = {}
    for gname, group in topology['differential_groups'].items():
        outputs = group['joints']
        numbers = group['motor_numbers']
        ref_link = DIFF_REF_LINKS[gname]
        rp, rr = frames[ref_link]
        r_fn = links[ref_link].find('visual/geometry/mesh').attrib['filename'].split('models/full_body_robot/')[-1]
        r_w = rr.apply(_load_stl_pts(MODEL / r_fn)) + rp

        g_signs: list[int] = []
        for idx, num in enumerate(numbers):
            m_name = f'motor_{num:02d}'
            m_joint = motor_specs[m_name]['joint']
            if idx == 0 and m_joint == outputs[0]:
                g_signs.append(direct_signs[m_joint])
                continue
            origin, ax, _ = joints[m_joint]
            dv = r_w - origin
            ax_d = dv @ ax
            rad = np.linalg.norm(dv - np.outer(ax_d, ax), axis=1)
            near = ax_d[(rad < 0.030) & (np.abs(ax_d) < 0.070)]
            if len(near) < 10:
                raise ValueError(f'{gname}/{m_name}: insufficient housing vertices ({len(near)})')
            h_med = float(np.median(near))
            if abs(h_med) < 2e-3:
                raise ValueError(f'{gname}/{m_name}: ambiguous housing median ({h_med:.4f} m)')
            # Stator housing on -ax side means output shaft/crank faces +ax -> CW = +1
            g_signs.append(1 if h_med < 0.0 else -1)
        diff_signs[gname] = (g_signs[0], g_signs[1])
    for (gname, idx), override_sign in HARDWARE_DIFF_SIGN_OVERRIDES.items():
        if gname not in diff_signs:
            raise KeyError(f'Override differential group {gname} not found')
        pair = list(diff_signs[gname])
        pair[idx] = override_sign
        diff_signs[gname] = (pair[0], pair[1])
    return diff_signs


def main() -> None:
    urdf_path = MODEL / 'urdf/full_body_robot.urdf'
    mjcf_path = MODEL / 'mujoco/full_body_robot.xml'
    specs_path = MODEL.parents[1] / 'config/motor.yaml'
    hil_driver = yaml.safe_load((MODEL / 'config/motor_driver.hil.yaml').read_text())['motor_hardware']
    topology = yaml.safe_load((MODEL / 'config/motor_topology.yaml').read_text())

    mjcf_root = ET.parse(mjcf_path).getroot()
    actuators = list(mjcf_root.find('actuator'))
    specs = yaml.safe_load(specs_path.read_text())['motor_types']

    motor_limits = {}
    hil_motors = hil_driver['motors']
    for a in actuators:
        joint = a.get('joint')
        m_entry = next(v for v in hil_motors.values() if v['joint'] == joint)
        mtype = m_entry['type']
        params = specs[mtype]['parameters']
        lower, upper = map(float, a.get('ctrlrange').split())
        torque = float(params.get('peak_torque_nm', params['rated_torque_nm']))
        motor_limits[joint] = (lower, upper, float(params['rated_speed_rad_s']), torque)

    transmissions, _ = hil.hil_transmissions(MODEL, mjcf_root, actuators, hil_motors, motor_limits)
    direct_signs = compute_direct_cw_signs(urdf_path)
    diff_signs = compute_differential_cw_signs(urdf_path, mjcf_root, hil_motors)

    motors_out = {}
    diff_motor_nums = {n for g in topology['differential_groups'].values() for n in g['motor_numbers']}
    for num in range(1, 38):
        key = f'motor_{num:02d}'
        src = hil_motors[key]
        command = dict(src['command'])
        if ('max_spring_torque_nm' not in command
                and num != 1
                and num not in diff_motor_nums
                and src['type'] in DEFAULT_SPRING_TORQUE_LIMITS_BY_TYPE):
            command['max_spring_torque_nm'] = DEFAULT_SPRING_TORQUE_LIMITS_BY_TYPE[src['type']]
        entry = {
            'id': int(src['id']),
            'type': src['type'],
            'bus': 'arm',
            'command': command,
        }
        if num not in diff_motor_nums:
            entry['joint'] = src['joint']
        motors_out[key] = entry

    driver_doc = {
        'motor_hardware': {
            'motor_specs_file': os.path.relpath(specs_path, MODEL / 'config'),
            'transmissions_file': 'transmissions.yaml',
            'coupled_limits_file': 'coupled_limits.yaml',
            **({'disabled_groups': list(DISABLED_GROUPS)} if DISABLED_GROUPS else {}),
            'gravity_excluded_motor_ids': list(GRAVITY_EXCLUDED_MOTOR_IDS),
            'gravity_joint_effort_gains': dict(GRAVITY_JOINT_EFFORT_GAINS),
            'buses': {
                'arm': {
                    'transport': 'serial_slcan',
                    'tty': '/dev/ttyACM0',
                },
            },
            'motors': motors_out,
        }
    }

    trans_out = {}
    sim_trans_out = {}
    for num in range(1, 38):
        key = f'motor_{num:02d}'
        if num not in diff_motor_nums:
            jname = motors_out[key]['joint']
            sign = direct_signs[jname]
            trans_out[f'direct_{key}'] = {
                'plugin': 'transmission_interface/SimpleTransmission',
                'actuators': [key],
                'joints': [jname],
                'actuator_reduction': [sign],
                'joint_reduction': [1],
                'joint_offset': [0],
            }
            sim_trans_out[f'sim_{key}'] = {
                'plugin': 'transmission_interface/SimpleTransmission',
                'actuators': [key],
                'joints': [jname],
                'actuator_reduction': [sign],
                'joint_reduction': [1],
                'joint_offset': [0],
            }
        else:
            gname, idx = next(
                (gn, g['motor_numbers'].index(num))
                for gn, g in topology['differential_groups'].items()
                if num in g['motor_numbers']
            )
            sign = diff_signs[gname][idx]
            sim_trans_out[f'sim_{key}'] = {
                'plugin': 'transmission_interface/SimpleTransmission',
                'actuators': [key],
                'joints': [hil_motors[key]['joint']],
                'actuator_reduction': [sign],
                'joint_reduction': [1],
                'joint_offset': [0],
            }

    for gname, gdata in transmissions.items():
        s1, s2 = diff_signs[gname]
        params = dict(gdata['parameters'])
        trans_out[gname] = {
            'plugin': gdata['plugin'],
            'actuators': list(gdata['actuators']),
            'joints': list(gdata['joints']),
            'actuator_reduction': [s1, s2],
            'joint_reduction': [1, 1],
            'joint_offset': [0, 0],
            'parameters': params,
        }

    pos_cfg = json.loads(mjcf_root.find('custom/text[@name="robot_sim_joint_position"]').get('data'))
    coupled_limits_doc = {
        'joint_limits': pos_cfg['joint_limits'],
        'coupled_limits': pos_cfg.get('coupled_limits', {}),
    }

    (MODEL / 'config/motor_driver.yaml').write_text(
        '# 真机驱动配置：CW 转向，机械零位对齐 URDF，耦合连杆由模型读取并采用位置模式。\n'
        + yaml.safe_dump(driver_doc, allow_unicode=True, sort_keys=False),
        encoding='utf-8',
    )
    (MODEL / 'config/transmissions.yaml').write_text(
        '# 真机传动配置：25 组直驱 + 6 组空间平行连杆（由称重版模型生成，CW 转向）。\n'
        + yaml.safe_dump({'transmissions': trans_out}, allow_unicode=True, sort_keys=False),
        encoding='utf-8',
    )
    (MODEL / 'config/transmissions.simulation.yaml').write_text(
        '# 仿真直连传动配置：37 轴 1:1 映射 MJCF 电机轴，CW 转向与 transmissions.yaml 同源。\n'
        + yaml.safe_dump({'transmissions': sim_trans_out}, allow_unicode=True, sort_keys=False),
        encoding='utf-8',
    )
    (MODEL / 'config/transmissions.hil.yaml').write_text(
        '# 仅供全机力矩仿真 HIL 主机端；25 组直驱 + 6 组空间平行连杆，CW 转向与 transmissions.yaml / transmissions.simulation.yaml 同源。\n'
        + yaml.safe_dump({'transmissions': trans_out}, allow_unicode=True, sort_keys=False),
        encoding='utf-8',
    )
    (MODEL / 'config/coupled_limits.yaml').write_text(
        '# 真机耦合工作空间限位（来自称重版三维碰撞最宽松包络）。\n'
        + yaml.safe_dump(coupled_limits_doc, allow_unicode=True, sort_keys=False),
        encoding='utf-8',
    )

    print('Generated motor_driver.yaml, transmissions.yaml, transmissions.simulation.yaml, transmissions.hil.yaml, coupled_limits.yaml:')
    for gname, g in trans_out.items():
        print(f'  {gname:18s} | {g["plugin"].split("/")[-1]:27s} | acts={g["actuators"]} | joints={g["joints"]} | cw_red={g["actuator_reduction"]}')


if __name__ == '__main__':
    main()
