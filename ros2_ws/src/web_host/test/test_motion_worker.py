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
    assert preview['robot']['joint_names'] == ['axis']
    assert preview['robot']['joint_positions'][-1][0] == pytest.approx(np.pi / 3, abs=0.002)
