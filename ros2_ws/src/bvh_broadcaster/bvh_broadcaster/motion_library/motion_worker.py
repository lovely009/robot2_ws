"""Subprocess worker for BVH retargeting so conversion avoids GIL contention."""

import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def _verify_asset_digest(path_str: str, expected_sha: str) -> bool:
    if not path_str:
        return True
    p = Path(path_str)
    if not p.is_file():
        return False
    if not expected_sha:
        return True
    return hashlib.sha256(p.read_bytes()).hexdigest() == expected_sha


def _run_offline_collision_precheck(
    urdf_path: Path,
    positions,
    joint_names: list[str],
    frame_time: float,
    collision_assets: dict | None,
) -> dict:
    """Diagnostic-only L2 push + 200Hz clearance precheck against standing/neutral pose.

    Never alters motion.npz positions and never fails conversion jobs; transient I/O or
    import failures return collision_checked=False + collision_transient_error=True so
    callers avoid permanently caching degraded diagnostics.
    """
    if not isinstance(collision_assets, dict):
        return {'collision_checked': False}
    col_urdf = str(collision_assets.get('collision_urdf') or '')
    srdf = str(collision_assets.get('srdf') or '')
    if not col_urdf or not srdf or not Path(col_urdf).is_file() or not Path(srdf).is_file():
        return {'collision_checked': False}
    try:
        for p_key, s_key in (
            ('collision_urdf', 'collision_urdf_sha256'),
            ('srdf', 'srdf_sha256'),
            ('coupled_limits', 'coupled_limits_sha256'),
            ('standing', 'standing_sha256'),
        ):
            if not _verify_asset_digest(
                str(collision_assets.get(p_key) or ''),
                str(collision_assets.get(s_key) or ''),
            ):
                return {
                    'collision_checked': False,
                    'collision_transient_error': True,
                    'collision_note': '离线自碰撞资产在预检期间发生变化，已跳过缓存',
                }
        import numpy as np
        from scipy.interpolate import CubicSpline
        from scipy.signal import butter, sosfiltfilt
        import yaml
        from motor_hardware_interface.self_collision_pusher import (
            DEFAULT_L1_MARGIN_M,
            DEFAULT_L2_MARGIN_M,
            SelfCollisionPusher,
        )
        from robot_transmission.coupled_limits import CoupledLimits
    except Exception as exc:
        return {
            'collision_checked': False,
            'collision_transient_error': True,
            'collision_note': f'离线自碰撞预检组件不可用：{exc}',
        }

    try:
        pusher = SelfCollisionPusher(urdf_path, col_urdf, srdf)
        lim_map: dict[str, tuple[float, float]] = {}
        root = ET.parse(urdf_path).getroot()
        for j in root.findall('joint'):
            jname = j.get('name') or ''
            lim = j.find('limit')
            if jname and lim is not None and lim.get('lower') is not None and lim.get('upper') is not None:
                lim_map[jname] = (float(lim.get('lower')), float(lim.get('upper')))
        workspace = None
        cl_file = str(collision_assets.get('coupled_limits') or '')
        if cl_file and Path(cl_file).is_file():
            cl_doc = yaml.safe_load(Path(cl_file).read_text(encoding='utf-8')) or {}
            for jname, bounds in (cl_doc.get('joint_limits') or {}).items():
                if jname in lim_map and isinstance(bounds, list) and len(bounds) == 2:
                    lim_map[jname] = (
                        max(lim_map[jname][0], float(bounds[0])),
                        min(lim_map[jname][1], float(bounds[1])),
                    )
            cl_groups = {
                gname: gspec
                for gname, gspec in (cl_doc.get('coupled_limits') or {}).items()
                if set(gspec.get('joints') or []).issubset(lim_map)
            }
            if cl_groups:
                workspace = CoupledLimits(cl_groups, list(lim_map))

        base_pose: dict[str, float] = {}
        ref_label = 'neutral'
        standing_file = str(collision_assets.get('standing') or '')
        if standing_file and Path(standing_file).is_file():
            doc = json.loads(Path(standing_file).read_text(encoding='utf-8'))
            if isinstance(doc, dict):
                for k, v in doc.items():
                    fv = float(v)
                    if math.isfinite(fv):
                        base_pose[str(k)] = fv
                if base_pose:
                    ref_label = 'standing'

        raw_pos = np.asarray(positions, dtype=np.float64)
        n_pts, n_j = raw_pos.shape
        pt_pos = raw_pos
        if n_pts >= 6 and frame_time > 0.0:
            wn = 5.0 / (0.5 / frame_time)
            if 0.0 < wn < 0.9:
                sos = butter(2, wn, btype='low', output='sos')
                padlen = min(3 * (2 * sos.shape[0] + 1), n_pts - 1)
                smoothed = sosfiltfilt(sos, raw_pos, axis=0, padtype='odd', padlen=padlen)
                pt_pos = np.clip(smoothed, np.min(raw_pos, axis=0), np.max(raw_pos, axis=0))

        print('PROGRESS 93', flush=True)
        verified = False
        worst_d = math.inf
        modified = False
        t_sec = np.arange(n_pts, dtype=np.float64) * float(frame_time)
        for attempt_margin in (float(DEFAULT_L2_MARGIN_M), float(DEFAULT_L2_MARGIN_M) + 0.005):
            pushed_pos, pushed_ok, _ = pusher.push_bvh_sequence(
                pt_pos,
                list(joint_names),
                lim_map,
                base_pose=base_pose or None,
                workspace=workspace,
                frame_time=float(frame_time),
                l2_margin_m=attempt_margin,
                l1_margin_m=float(DEFAULT_L1_MARGIN_M),
                smooth_cutoff_hz=5.0,
                adaptive_subset=bool(base_pose),
            )
            vel_arr = np.zeros((n_pts, n_j), dtype=np.float64)
            acc_arr = np.zeros((n_pts, n_j), dtype=np.float64)
            if n_pts >= 3:
                cs = CubicSpline(t_sec, pushed_pos, axis=0, bc_type='clamped')
                vel_arr = cs(t_sec, 1)
                acc_arr = cs(t_sec, 2)
                vel_arr[0, :] = 0.0
                vel_arr[-1, :] = 0.0
                acc_arr[0, :] = 0.0
                acc_arr[-1, :] = 0.0
            print('PROGRESS 96', flush=True)
            ok_dense, worst_d, _ = pusher.verify_quintic_clearance(
                pushed_pos,
                vel_arr,
                acc_arr,
                t_sec,
                list(joint_names),
                base_pose=base_pose or None,
                adaptive_subset=bool(base_pose),
                min_margin_m=float(DEFAULT_L1_MARGIN_M),
                sample_hz=200.0,
            )
            modified = bool(np.max(np.abs(pushed_pos - pt_pos)) > 1e-4)
            if pushed_ok and ok_dense:
                verified = True
                break

        print('PROGRESS 99', flush=True)
        min_mm = round(worst_d * 1000.0, 2) if math.isfinite(worst_d) else None
        return {
            'collision_checked': True,
            'collision_ok': bool(verified),
            'collision_modified': bool(modified),
            'collision_min_clearance_mm': min_mm,
            'collision_reference_pose': ref_label,
            'collision_note': '基于标准站姿预检，仅供参考；真机播放以实时姿态与限速为准',
            'collision_error': '' if verified else (
                f'最小间隙 {min_mm:.1f} mm < {DEFAULT_L1_MARGIN_M * 1000.0:.0f} mm'
                if min_mm is not None else '存在自碰撞风险'
            ),
        }
    except Exception as exc:
        return {
            'collision_checked': False,
            'collision_transient_error': True,
            'collision_note': f'离线自碰撞预检未完成：{exc}',
        }


def run_job(directory: Path) -> None:
    import numpy as np
    import pinocchio as pin
    from scipy.spatial.transform import Rotation
    from bvh_broadcaster.bvh import BvhClip
    from bvh_broadcaster.retarget import ArmRetargeter, digest, load_motion

    params = json.loads((directory / 'worker_input.json').read_text(encoding='utf-8'))
    generic = bool(params.get('generic'))
    mapping = params['mapping']
    up_axis = params['up_axis']
    scale = params['scale']
    links = params['robot_links']
    simulation = params.get('simulation')
    if simulation and isinstance(simulation.get('directory'), str):
        simulation = {**simulation, 'directory': Path(simulation['directory'])}

    clip = BvhClip.load(directory / 'source.bvh', preserve_names=generic)
    from .motion_source import prepare_source
    prepare_source(clip, up_axis)
    if generic:
        from bvh_broadcaster.generic_retarget import GenericRetargeter
        solver = GenericRetargeter(
            directory / 'robot.urdf',
            mapping,
            clip,
            up_axis=up_axis,
            scale=scale,
            match_directions=bool(simulation),
            reference_pose=(simulation or {}).get('reference_pose'),
        )
        if simulation:
            from .motion_simulation import position_filter
            solver.position_filter = position_filter(simulation, solver.robot.independent)
            solver.mechanical_limits_enforced = False
            solver.report.update(
                mechanical_limits_enforced=False,
                simulation_limits_enforced=True,
                velocity_limit_rad_s=simulation['velocity_limit_rad_s'],
            )
    else:
        solver = ArmRetargeter(directory / 'robot.urdf', mapping, clip, up_axis=up_axis)

    last_pct = -1

    def progress(frame, total):
        nonlocal last_pct
        pct = round(frame / total * 90)
        if pct != last_pct:
            last_pct = pct
            print(f'PROGRESS {pct}', flush=True)

    positions, directions, orientations = solver.convert(progress)
    if simulation:
        from .motion_simulation import validate_positions
        validate_positions(simulation, solver.names, positions)

    np.savez_compressed(
        directory / 'motion.npz',
        positions=positions,
        joint_names=solver.names,
        frame_time=clip.frame_time,
        preview_only=True,
        simulation_limits_enforced=bool(simulation),
        mechanical_limits_enforced=getattr(solver, 'mechanical_limits_enforced', True),
        urdf_sha256=digest(directory / 'robot.urdf'),
        direction_error_deg=directions,
        orientation_error_deg=orientations,
    )
    if generic:
        solver.validate_result(positions)
    else:
        load_motion(directory / 'motion.npz', directory / 'robot.urdf')

    link_ids = [solver.model.getFrameId(n, pin.FrameType.BODY) for n in links]
    children = {
        j.find('child').attrib['link']: j.find('parent').attrib['link']
        for j in ET.parse(directory / 'robot.urdf').getroot().findall('joint')
    }
    robot_parents = [links.index(children[n]) if n in children else -1 for n in links]
    indices = sorted(
        set(range(0, len(positions), max(1, (len(positions) + 899) // 900)))
        | {len(positions) - 1}
    )
    source_frames, robot_frames, root_quaternions = [], [], []
    for index in indices:
        ps, rs = [], []
        for joint, (p, quat) in zip(
            clip.joints,
            clip.local_transforms(index, scale=scale, up_axis=up_axis, apply_root_offset=False),
        ):
            r = Rotation.from_quat(quat).as_matrix()
            if joint.parent >= 0:
                p, r = ps[joint.parent] + rs[joint.parent] @ p, rs[joint.parent] @ r
            ps.append(p)
            rs.append(r)
        source_frames.append(np.round(ps, 5).tolist())
        if generic:
            root_rotation = solver.basis @ rs[solver.source_root] @ solver.basis.T
            root_quaternions.append(Rotation.from_matrix(root_rotation).as_quat().tolist())
        q = solver.configuration(positions[index]) if generic else positions[index]
        pin.framesForwardKinematics(solver.model, solver.data, q)
        robot_frames.append(np.round([solver.data.oMf[f].translation for f in link_ids], 5).tolist())

    preview = {
        'times': (np.array(indices) * clip.frame_time).tolist(),
        'duration': (len(positions) - 1) * clip.frame_time,
        'source': {
            'names': [j.name for j in clip.joints],
            'parents': [j.parent for j in clip.joints],
            'frames': source_frames,
        },
        'robot': {
            'names': links,
            'parents': robot_parents,
            'frames': robot_frames,
            'urdf': (directory / 'robot.urdf').read_bytes().decode('utf-8'),
            'ignore_limits': generic and not solver.mechanical_limits_enforced,
            'joint_names': solver.names,
            'joint_positions': np.round(positions[indices], 8).tolist(),
        },
        'source_to_robot': mapping['source_to_robot'],
    }
    if generic:
        preview['robot'].update(
            root_quaternions=root_quaternions,
            root_rotation_source=clip.joints[solver.source_root].name,
            root_rotation_frame='robot',
        )
    if simulation:
        from .motion_simulation import cad_preview
        cad = cad_preview(simulation, solver.names, positions[indices])
        if cad:
            preview['robot'].update(cad)
    (directory / 'preview.json').write_text(json.dumps(preview, allow_nan=False), encoding='utf-8')

    summary = {
        'preview_only': True,
        'frames': len(positions),
        'joint_names': solver.names,
        'frame_time': clip.frame_time,
        'mapping': mapping,
        'direction_mean_deg': np.mean(directions, axis=0).tolist(),
        'hand_orientation_mean_deg': np.mean(orientations, axis=0).tolist(),
        'nonconverged_solves': solver.nonconverged,
    }
    if generic:
        summary.update(solver.report)
    collision_report = _run_offline_collision_precheck(
        directory / 'robot.urdf',
        positions,
        list(solver.names),
        float(clip.frame_time),
        params.get('collision_assets'),
    )
    summary.update(collision_report)
    (directory / 'report.json').write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8'
    )


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    directory = Path(args[0])
    try:
        run_job(directory)
        return 0
    except Exception as exc:
        (directory / 'worker_error.txt').write_text(str(exc), encoding='utf-8')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
