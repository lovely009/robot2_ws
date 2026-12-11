"""Unit and BFF API tests for BVH auto-parsing, template reuse, upload, and delete."""
from __future__ import annotations

import json
from pathlib import Path
import time
from typing import Any

from fastapi.testclient import TestClient
import pytest

from web_host.actions import delete_action, list_actions, save_action, save_bvh_action
from web_host.bff.app import create_app
from web_host.bff.ros_gateway import MockRosGateway
from web_host.motion import MotionJobs
from web_host.motion_autoparser import MotionAutoParser, extract_report_metrics
from web_host.motion_catalog import source_statuses


SIMPLE_URDF = """<robot name="demo_arm"><link name="base"/><link name="LeftArm"/>
<joint name="axis" type="revolute"><parent link="base"/><child link="LeftArm"/>
<axis xyz="0 0 1"/><limit lower="-2" upper="2" velocity="100" effort="1"/>
</joint></robot>"""


def _simple_bvh(offset_x: int = 100, frame0_z: int = 0) -> str:
    return (
        "HIERARCHY\n"
        "ROOT Hips {\n"
        "  OFFSET 0 0 0\n"
        "  CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation\n"
        "  JOINT LeftArm {\n"
        "    OFFSET 0 0 0\n"
        "    CHANNELS 3 Zrotation Xrotation Yrotation\n"
        f"    End Site {{ OFFSET {offset_x} 0 0 }}\n"
        "  }\n"
        "}\n"
        "MOTION\n"
        "Frames: 3\n"
        "Frame Time: 0.02\n"
        f"0 0 0 0 0 0 {frame0_z} 0 0\n"
        f"0 0 0 0 0 0 {frame0_z + 20} 0 0\n"
        f"0 0 0 0 0 0 {frame0_z + 40} 0 0\n"
    )


def _short_robot2_bvh() -> tuple[Path, str]:
    pkg_src = Path(__file__).resolve().parents[2]
    models_root = pkg_src / 'robot_description' / 'models'
    raw = (pkg_src / 'web_host' / 'action_library' / '仰头转身.bvh').read_text(encoding='utf-8')
    head, motion = raw.split('MOTION', 1)
    lines = [ln for ln in motion.strip().splitlines() if ln.strip()]
    frame_time_line = next(ln for ln in lines if ln.startswith('Frame Time:'))
    data_lines = [
        ln for ln in lines
        if not ln.startswith('Frames:') and not ln.startswith('Frame Time:')
    ][:3]
    short_bvh = f'{head}MOTION\nFrames: {len(data_lines)}\n{frame_time_line}\n' + '\n'.join(data_lines) + '\n'
    return models_root, short_bvh


def _wait_until(predicate, timeout_s: float = 25.0, interval_s: float = 0.05) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval_s)
    return False


def test_save_bvh_and_delete_action_validation(tmp_path: Path) -> None:
    web_root = tmp_path / 'web'
    web_root.mkdir()
    bvh_text = _simple_bvh()

    saved = save_bvh_action(str(web_root), '新动作（测试）.bvh', bvh_text)
    assert saved['name'] == '新动作（测试）.bvh'
    assert saved['frames'] == 3

    with pytest.raises(FileExistsError):
        save_bvh_action(str(web_root), '新动作（测试）.bvh', bvh_text, overwrite=False)

    overwritten = save_bvh_action(str(web_root), '新动作（测试）.bvh', bvh_text, overwrite=True)
    assert overwritten['name'] == '新动作（测试）.bvh'

    with pytest.raises(ValueError):
        save_bvh_action(str(web_root), '../escape.bvh', bvh_text)
    with pytest.raises(ValueError):
        save_bvh_action(str(web_root), '.hidden.bvh', bvh_text)
    with pytest.raises(ValueError):
        save_bvh_action(str(web_root), 'bad.bvh', 'not a bvh file')

    removed_bvh = delete_action(str(web_root), '新动作（测试）.bvh')
    assert removed_bvh == {'name': '新动作（测试）.bvh', 'kind': 'bvh'}
    with pytest.raises(FileNotFoundError):
        delete_action(str(web_root), '新动作（测试）.bvh')

    json_payload = json.dumps({
        'target_ids': [1],
        'points': [
            {'time_from_start_ms': 0, 'motor_id': 1, 'position': 0.0},
            {'time_from_start_ms': 100, 'motor_id': 1, 'position': 0.2},
        ],
    })
    save_action(str(web_root), 'demo.json', json_payload)
    assert [a['name'] for a in list_actions(str(web_root))] == ['demo.json']
    removed_json = delete_action(str(web_root), 'demo.json')
    assert removed_json == {'name': 'demo.json', 'kind': 'json'}
    assert list_actions(str(web_root)) == []


def test_extract_report_metrics_flags_warnings() -> None:
    metrics = extract_report_metrics({
        'nonconverged_solves': 4,
        'direction_mean_deg': [18.0, 16.5],
        'orientation_mean_deg': [24.0, 21.0],
        'direction_max_deg': 95.25,
        'orientation_max_deg': 118.5,
        'mechanical_limits_enforced': False,
        'simulation_limits_enforced': False,
    })
    assert metrics['nonconverged_solves'] == 4
    assert metrics['direction_mean_deg'] == 17.25
    assert metrics['orientation_mean_deg'] == 22.5
    assert metrics['direction_max_deg'] == 95.25
    assert metrics['orientation_max_deg'] == 118.5
    assert len(metrics['warnings']) == 4

    # Normal BVH conversion with low mean error & moderate single-frame limit clamp should stay clean
    typical = extract_report_metrics({
        'nonconverged_solves': 0,
        'direction_mean_deg': [5.2, 6.8],
        'orientation_mean_deg': [7.5, 11.0],
        'direction_max_deg': 42.0,
        'orientation_max_deg': 68.0,
        'simulation_limits_enforced': True,
        'mechanical_limits_enforced': False,
    })
    assert typical['warnings'] == []

    # Extreme single-frame spike still warns even when mean is small
    spike = extract_report_metrics({
        'nonconverged_solves': 0,
        'direction_mean_deg': [5.0],
        'orientation_mean_deg': [6.0],
        'direction_max_deg': 105.0,
        'orientation_max_deg': 125.0,
        'simulation_limits_enforced': True,
        'mechanical_limits_enforced': False,
    })
    assert len(spike['warnings']) == 2


def test_autoparser_converts_preset_bvh_and_populates_catalog(tmp_path: Path) -> None:
    models_root, short_bvh = _short_robot2_bvh()
    actions_dir = tmp_path / 'action_library'
    actions_dir.mkdir()
    profiles_dir = tmp_path / 'profiles'
    templates_dir = tmp_path / 'templates'
    cache_dir = tmp_path / 'cache'

    (actions_dir / '自动入库测试.bvh').write_text(short_bvh, encoding='utf-8')

    events: list[dict[str, Any]] = []
    parser = MotionAutoParser(
        actions_dir=actions_dir,
        profiles_dir=profiles_dir,
        templates_dir=templates_dir,
        models_root=str(models_root),
        cache_dir=cache_dir,
        enabled=True,
        get_target_model=lambda: 'robot2',
        on_change=lambda snap: events.append(snap),
        poll_interval_s=0.1,
        settle_scans=2,
    )
    parser.start()
    try:
        ok = _wait_until(
            lambda: any(
                i['name'] == '自动入库测试.bvh' and i['state'] == 'ready'
                for i in parser.snapshot()['items']
            ),
            timeout_s=30.0,
        )
        assert ok, parser.snapshot()
        item = parser.snapshot()['items'][0]
        assert item['mapping_origin'] == 'preset'
        assert item['progress'] == 100
        assert item['frames'] == 3
        assert events

        # Verify standard MotionJobs + source_statuses immediately see saved=True.
        jobs = MotionJobs(
            actions_dir=actions_dir,
            profiles_dir=profiles_dir,
            templates_dir=templates_dir,
            models_root=str(models_root),
            cache_dir=cache_dir,
        )
        try:
            urdf_text = (models_root / 'robot2' / 'urdf' / 'robot2.urdf').read_text(encoding='utf-8')
            statuses = source_statuses(jobs, {
                'model': 'robot2',
                'retargeting': 'generic',
                'up_axis': 'auto',
                'scale': 0.01,
                'urdf_text': urdf_text,
            })
            assert statuses == [{'name': '自动入库测试.bvh', 'saved': True}]
        finally:
            jobs.close()
    finally:
        parser.close()


def test_autoparser_reuses_skeleton_template_and_respects_busy_pause(tmp_path: Path) -> None:
    models_root = tmp_path / 'models'
    urdf_dir = models_root / 'demo_arm' / 'urdf'
    urdf_dir.mkdir(parents=True)
    (urdf_dir / 'demo_arm.urdf').write_text(SIMPLE_URDF, encoding='utf-8')

    actions_dir = tmp_path / 'action_library'
    actions_dir.mkdir()
    profiles_dir = tmp_path / 'profiles'
    templates_dir = tmp_path / 'templates'
    cache_dir = tmp_path / 'cache'

    (actions_dir / 'clip_a.bvh').write_text(_simple_bvh(offset_x=100, frame0_z=0), encoding='utf-8')
    (actions_dir / 'clip_b.bvh').write_text(_simple_bvh(offset_x=120, frame0_z=15), encoding='utf-8')

    busy_reason = ['']
    parser = MotionAutoParser(
        actions_dir=actions_dir,
        profiles_dir=profiles_dir,
        templates_dir=templates_dir,
        models_root=str(models_root),
        cache_dir=cache_dir,
        enabled=True,
        get_target_model=lambda: 'demo_arm',
        is_busy=lambda: busy_reason[0],
        poll_interval_s=0.1,
        settle_scans=1,
    )
    parser.start()
    try:
        # Both custom-skeleton BVHs start as needs_mapping (no preset match).
        assert _wait_until(
            lambda: all(
                i['state'] == 'needs_mapping'
                for i in parser.snapshot()['items']
            ) and len(parser.snapshot()['items']) == 2,
            timeout_s=10.0,
        ), parser.snapshot()

        # Pause background conversion while operator confirms clip_a mapping.
        busy_reason[0] = 'playback_active'

        jobs = MotionJobs(
            actions_dir=actions_dir,
            profiles_dir=profiles_dir,
            templates_dir=templates_dir,
            models_root=str(models_root),
            cache_dir=cache_dir,
        )
        try:
            job = jobs.create({
                'model': 'demo_arm',
                'retargeting': 'generic',
                'up_axis': 'auto',
                'scale': 0.01,
                'bvh_source': 'clip_a.bvh',
                'urdf_text': SIMPLE_URDF,
            })
            assert job['state'] == 'mapping'
            jobs.start(job['id'], job['mapping'], remember=True)
            assert jobs.thread is not None
            jobs.thread.join(20)
            assert jobs.status(job['id'])['state'] == 'done'
        finally:
            jobs.close()

        # Notify autoparser of new template: clip_b should queue, but pause due to busy_reason.
        parser.notify_template_saved()
        assert _wait_until(
            lambda: parser.snapshot()['paused_reason'] == 'playback_active',
            timeout_s=10.0,
        ), parser.snapshot()
        clip_b_paused = next(i for i in parser.snapshot()['items'] if i['name'] == 'clip_b.bvh')
        assert clip_b_paused['state'] == 'queued'
        assert clip_b_paused['mapping_origin'] == 'template'

        # Release busy pause -> clip_b auto-parses via saved skeleton template!
        busy_reason[0] = ''
        assert _wait_until(
            lambda: next(
                (i['state'] for i in parser.snapshot()['items'] if i['name'] == 'clip_b.bvh'), ''
            ) == 'ready',
            timeout_s=20.0,
        ), parser.snapshot()
        assert parser.snapshot()['paused_reason'] == ''
    finally:
        parser.close()


def test_autoparser_readonly_mode_never_writes(tmp_path: Path) -> None:
    models_root, short_bvh = _short_robot2_bvh()
    actions_dir = tmp_path / 'action_library'
    actions_dir.mkdir()
    (actions_dir / 'ro.bvh').write_text(short_bvh, encoding='utf-8')
    profiles_dir = tmp_path / 'profiles'
    templates_dir = tmp_path / 'templates'
    cache_dir = tmp_path / 'cache'

    parser = MotionAutoParser(
        actions_dir=actions_dir,
        profiles_dir=profiles_dir,
        templates_dir=templates_dir,
        models_root=str(models_root),
        cache_dir=cache_dir,
        enabled=False,
        get_target_model=lambda: 'robot2',
    )
    parser.start()
    try:
        snap = parser.snapshot()
        assert snap['enabled'] is False
        assert len(snap['items']) == 1
        assert snap['items'][0]['name'] == 'ro.bvh'
        assert snap['items'][0]['state'] == 'queued'
        assert not profiles_dir.exists()
        assert not cache_dir.exists()
    finally:
        parser.close()


def test_bff_motion_library_upload_retry_delete_and_ws(tmp_path: Path) -> None:
    web_root = tmp_path / 'web'
    web_root.mkdir()
    models_dir = tmp_path / 'robot_description'
    urdf_dir = models_dir / 'models' / 'demo_arm' / 'urdf'
    urdf_dir.mkdir(parents=True)
    (urdf_dir / 'demo_arm.urdf').write_text(SIMPLE_URDF, encoding='utf-8')

    app = create_app(
        ros_gateway=MockRosGateway(),
        web_root=web_root,
        model_dir=models_dir,
        motion_data_dir=tmp_path / 'data',
        robot_model='demo_arm',
        control_mode='bench',
        enable_motion_autoparser=True,
    )
    with TestClient(app) as client:
        # Acquire lease
        acq = client.post(
            '/api/control/lease/acquire',
            json={'client_id': 'c1', 'label': 'test'},
            headers={'origin': 'http://testserver'},
        )
        assert acq.status_code == 200
        token = acq.json()['token']
        auth_headers = {
            'origin': 'http://testserver',
            'x-client-id': 'c1',
            'x-lease-token': token,
        }

        # Upload without lease -> 403
        unauth = client.post(
            '/api/motion/library/upload',
            json={'name': 'test_up.bvh', 'text': _simple_bvh(), 'overwrite': False},
            headers={'origin': 'http://testserver'},
        )
        assert unauth.status_code == 403

        # Upload with lease -> 200
        up = client.post(
            '/api/motion/library/upload',
            json={'name': '测试上传.bvh', 'text': _simple_bvh(), 'overwrite': False},
            headers=auth_headers,
        )
        assert up.status_code == 200
        assert up.json()['action']['name'] == '测试上传.bvh'

        # Duplicate upload -> 409
        dup = client.post(
            '/api/motion/library/upload',
            json={'name': '测试上传.bvh', 'text': _simple_bvh(), 'overwrite': False},
            headers=auth_headers,
        )
        assert dup.status_code == 409
        assert dup.json()['detail']['exists'] is True

        # Library GET returns entry
        lib = client.get('/api/motion/library')
        assert lib.status_code == 200
        names = [i['name'] for i in lib.json()['items']]
        assert '测试上传.bvh' in names

        # WS subscribe to motion:library immediately pushes snapshot
        with client.websocket_connect('/ws?client_id=ws1') as ws:
            hello = json.loads(ws.receive_text())
            assert hello['op'] == 'hello'
            ws.send_text(json.dumps({'op': 'subscribe', 'channels': ['motion:library']}))
            lib_msg = None
            for _ in range(5):
                pkt = json.loads(ws.receive_text())
                if pkt.get('channel') == 'motion:library':
                    lib_msg = pkt
                    break
            assert lib_msg is not None
            assert any(i['name'] == '测试上传.bvh' for i in lib_msg['data']['items'])

        # Retry endpoint works
        retry_res = client.post(
            '/api/motion/library/retry',
            json={'name': '测试上传.bvh'},
            headers=auth_headers,
        )
        assert retry_res.status_code == 200

        # Delete requires lease and removes file
        del_unauth = client.delete(
            '/api/actions/测试上传.bvh',
            headers={'origin': 'http://testserver'},
        )
        assert del_unauth.status_code == 403

        del_ok = client.delete('/api/actions/测试上传.bvh', headers=auth_headers)
        assert del_ok.status_code == 200
        assert del_ok.json() == {'ok': True, 'name': '测试上传.bvh', 'kind': 'bvh'}
        assert not (tmp_path / 'action_library' / '测试上传.bvh').exists()


def test_bff_readonly_blocks_upload_retry_delete(tmp_path: Path) -> None:
    web_root = tmp_path / 'web'
    web_root.mkdir()
    app = create_app(
        ros_gateway=MockRosGateway(),
        web_root=web_root,
        motion_data_dir=tmp_path / 'data',
        control_mode='readonly',
    )
    with TestClient(app) as client:
        assert client.get('/api/motion/library').json()['enabled'] is False
        assert client.post(
            '/api/motion/library/upload',
            json={'name': 'a.bvh', 'text': _simple_bvh()},
            headers={'origin': 'http://testserver'},
        ).status_code == 403
        assert client.post(
            '/api/motion/library/retry',
            json={'name': 'a.bvh'},
            headers={'origin': 'http://testserver'},
        ).status_code == 403
        assert client.delete(
            '/api/actions/a.bvh',
            headers={'origin': 'http://testserver'},
        ).status_code == 403
