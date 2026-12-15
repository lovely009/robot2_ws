"""Unit tests for web_host.motion_worker."""

import json

import numpy as np
import pytest

from bvh_broadcaster.bvh import BvhClip
from bvh_broadcaster.generic_retarget import analyze
from web_host.motion_worker import run_job


URDF_TEXT = '''<robot name="new_arm"><link name="base"/><link name="LeftArm"/>
<joint name="axis" type="revolute"><parent link="base"/><child link="LeftArm"/>
<axis xyz="0 0 1"/><limit lower="-2" upper="2" velocity="100" effort="1"/>
</joint></robot>'''

BVH_TEXT = '''HIERARCHY
ROOT Hips { OFFSET 0 0 0 CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation
 JOINT LeftArm { OFFSET 0 0 0 CHANNELS 3 Zrotation Xrotation Yrotation
  End Site { OFFSET 100 0 0 }
 }
}
MOTION
Frames: 3
Frame Time: 0.02
0 0 0 0 0 0 0 0 0
0 0 0 0 0 0 30 0 0
0 0 0 0 0 0 60 0 0
'''


def test_run_job_loads_worker_input_and_writes_outputs(tmp_path):
    urdf_path = tmp_path / 'robot.urdf'
    bvh_path = tmp_path / 'source.bvh'
    urdf_path.write_text(URDF_TEXT, encoding='utf-8')
    bvh_path.write_text(BVH_TEXT, encoding='utf-8')

    clip = BvhClip.load(bvh_path, preserve_names=True)
    mapping = analyze(urdf_path, clip, up_axis='z_up', scale=0.01)['mapping']

    worker_input = {
        'generic': True,
        'mapping': mapping,
        'up_axis': 'z_up',
        'scale': 0.01,
        'robot_links': ['base', 'LeftArm'],
        'simulation': None,
    }
    (tmp_path / 'worker_input.json').write_text(
        json.dumps(worker_input), encoding='utf-8'
    )

    run_job(tmp_path)

    assert (tmp_path / 'motion.npz').is_file()
    assert (tmp_path / 'preview.json').is_file()
    assert (tmp_path / 'report.json').is_file()

    report = json.loads((tmp_path / 'report.json').read_text(encoding='utf-8'))
    preview = json.loads((tmp_path / 'preview.json').read_text(encoding='utf-8'))
    assert report['frames'] == 3
    assert report['collision_checked'] is False
    assert preview['robot']['joint_names'] == ['axis']
    assert preview['robot']['joint_positions'][-1][0] == pytest.approx(np.pi / 3, abs=0.002)


def test_offline_collision_precheck_reports_diagnostics_without_mutating_npz(tmp_path):
    from bvh_broadcaster.motion_library.motion_autoparser import extract_report_metrics
    from bvh_broadcaster.motion_library.motion_cache import (
        resolve_model_collision_assets,
        result_key,
    )
    import bvh_broadcaster.motion_library.models as canonical_models
    import web_host.models as compat_models

    # Track 4 alias identity guarantee
    assert compat_models is canonical_models

    # 3-link chain so (base, LeftForearm) is a genuine non-adjacent collision pair:
    # neutral (0 rad) is clear (> 10 cm), rotating axis toward pi/2 swings LeftForearm near base sphere.
    col_urdf_text = '''<robot name="col_arm">
  <link name="base">
    <collision><origin xyz="0 0.22 0"/><geometry><sphere radius="0.06"/></geometry></collision>
  </link>
  <link name="LeftArm"/>
  <link name="LeftForearm">
    <collision><origin xyz="0.22 0 0"/><geometry><sphere radius="0.06"/></geometry></collision>
  </link>
  <joint name="axis" type="revolute">
    <parent link="base"/><child link="LeftArm"/>
    <axis xyz="0 0 1"/><limit lower="-2" upper="2" velocity="100" effort="1"/>
  </joint>
  <joint name="elbow_j" type="revolute">
    <parent link="LeftArm"/><child link="LeftForearm"/>
    <origin xyz="0 0 0"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" velocity="100" effort="1"/>
  </joint>
</robot>'''
    srdf_text = '<robot name="col_arm"></robot>'

    models_root = tmp_path / 'models'
    m_urdf_dir = models_root / 'col_arm' / 'urdf'
    m_cfg_dir = models_root / 'col_arm' / 'config'
    m_urdf_dir.mkdir(parents=True)
    m_cfg_dir.mkdir(parents=True)
    (m_urdf_dir / 'col_arm.urdf').write_text(col_urdf_text, encoding='utf-8')
    (m_urdf_dir / 'col_arm.rl.urdf').write_text(col_urdf_text, encoding='utf-8')
    (m_urdf_dir / 'col_arm.srdf').write_text(srdf_text, encoding='utf-8')
    (m_cfg_dir / 'standing.json').write_text(json.dumps({'axis': 0.0, 'elbow_j': 0.0}), encoding='utf-8')

    ca = resolve_model_collision_assets(models_root, 'col_arm')
    assert ca is not None and ca['collision_urdf_sha256'] and ca['standing_sha256']

    job_dir = tmp_path / 'job'
    job_dir.mkdir()
    urdf_path = job_dir / 'robot.urdf'
    bvh_path = job_dir / 'source.bvh'
    urdf_path.write_text(col_urdf_text, encoding='utf-8')
    bvh_path.write_text(BVH_TEXT, encoding='utf-8')

    clip = BvhClip.load(bvh_path, preserve_names=True)
    mapping = analyze(urdf_path, clip, up_axis='z_up', scale=0.01)['mapping']

    # Verify result_key changes when collision assets (e.g. standing.json) change
    job_stub = {'directory': job_dir, 'up_axis': 'z_up', 'scale': 0.01, 'generic': True, 'collision_assets': ca}
    k1 = result_key(job_stub, mapping)
    (m_cfg_dir / 'standing.json').write_text(json.dumps({'axis': 0.1, 'elbow_j': 0.0}), encoding='utf-8')
    ca2 = resolve_model_collision_assets(models_root, 'col_arm')
    k2 = result_key({**job_stub, 'collision_assets': ca2}, mapping)
    assert k1 != k2

    # Run worker with current matching collision assets (ca2)
    worker_input = {
        'generic': True,
        'mapping': mapping,
        'up_axis': 'z_up',
        'scale': 0.01,
        'robot_links': ['base', 'LeftArm', 'LeftForearm'],
        'simulation': None,
        'collision_assets': ca2,
    }
    (job_dir / 'worker_input.json').write_text(json.dumps(worker_input), encoding='utf-8')
    run_job(job_dir)

    report = json.loads((job_dir / 'report.json').read_text(encoding='utf-8'))
    assert report['collision_checked'] is True
    assert isinstance(report['collision_ok'], bool)
    assert report['collision_reference_pose'] == 'standing'
    assert report['collision_min_clearance_mm'] is not None
    # motion.npz must retain raw retargeted positions (unmodified by diagnostic precheck)
    with np.load(job_dir / 'motion.npz', allow_pickle=False) as npz:
        assert 'pushed_positions' not in npz.files
        assert npz['positions'][-1, 0] == pytest.approx(np.pi / 3, abs=0.002)

    # Metrics helper surfaces clear warnings for failure and soft-push
    m_fail = extract_report_metrics({
        'collision_checked': True,
        'collision_ok': False,
        'collision_min_clearance_mm': 4.2,
    })
    assert m_fail['collision_checked'] is True
    assert m_fail['collision_ok'] is False
    assert any('自碰撞预检未通过' in w and '4.2' in w for w in m_fail['warnings'])

    m_push = extract_report_metrics({
        'collision_checked': True,
        'collision_ok': True,
        'collision_modified': True,
        'collision_min_clearance_mm': 21.5,
    })
    assert m_push['collision_ok'] is True
    assert m_push['collision_min_clearance_mm'] == 21.5
    assert not m_push['warnings']

    # Digest mismatch (TOCTOU) must degrade to unchecked + transient flag, never fake collision_ok=False
    stale_ca = {**ca, 'standing_sha256': '0' * 64}
    (job_dir / 'worker_input.json').write_text(
        json.dumps({**worker_input, 'collision_assets': stale_ca}), encoding='utf-8',
    )
    run_job(job_dir)
    stale_report = json.loads((job_dir / 'report.json').read_text(encoding='utf-8'))
    assert stale_report['collision_checked'] is False
    assert stale_report['collision_transient_error'] is True
    assert 'collision_ok' not in stale_report


