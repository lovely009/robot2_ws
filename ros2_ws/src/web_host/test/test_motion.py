"""Conversion jobs exercise real IK on a short clip, with no ROS graph or subprocess."""
import io
import json
from pathlib import Path
import threading

from fastapi.testclient import TestClient
import pytest

pytest.importorskip('pinocchio')
pytest.importorskip('bvh_broadcaster')
from web_host.bff.app import create_app
from web_host.bff.ros_gateway import MockRosGateway
from web_host.motion import MotionJobs


def _client(tmp_path: Path, jobs: MotionJobs) -> TestClient:
    app = create_app(
        ros_gateway=MockRosGateway(),
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        motion_jobs=jobs,
    )
    return TestClient(app)


@pytest.fixture
def payload():
    hierarchy = 'HIERARCHY\nROOT Spine3 { OFFSET 0 0 0 CHANNELS 6 Xposition Yposition Zposition Yrotation Xrotation Zrotation\n'
    for side, sign in [('Right', -1), ('Left', 1)]:
        for part, offset in [('UpperArm', 10), ('LowerArm', 30), ('Hand', 30)]:
            hierarchy += f'JOINT {side}{part} {{ OFFSET {sign * offset} 0 0 CHANNELS 3 Yrotation Xrotation Zrotation\n'
        hierarchy += '} } }\n'
    hierarchy += '}\nMOTION\nFrames: 3\nFrame Time: 0.02\n'
    rows = (' '.join(['0', '100'] + ['0'] * 22) + '\n') * 3
    urdf_text = (
        '<robot name="demo_arm">'
        '<link name="base_link"/><link name="RightUpperArm"/><link name="RightLowerArm"/>'
        '<joint name="joint_link1" type="revolute"><parent link="base_link"/><child link="RightUpperArm"/>'
        '<origin xyz="0 0 0"/><axis xyz="0 0 1"/><limit lower="-1.5" upper="1.5" effort="10" velocity="3"/></joint>'
        '<joint name="joint_link2" type="revolute"><parent link="RightUpperArm"/><child link="RightLowerArm"/>'
        '<origin xyz="0.3 0 0"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" effort="10" velocity="3"/></joint>'
        '</robot>'
    )
    return {'bvh_text': hierarchy + rows, 'urdf_text': urdf_text,
            'bvh_name': '测试.bvh', 'urdf_name': 'demo_arm.urdf'}


@pytest.fixture
def jobs():
    manager = MotionJobs()
    yield manager
    manager.close()


def finish(jobs, job):
    jobs.thread.join(timeout=10)
    return jobs.status(job['id'])


def test_generic_known_model_obeys_mimic(jobs, payload):
    import xml.etree.ElementTree as ET
    root = ET.fromstring(payload['urdf_text'])
    ET.SubElement(root.find("joint[@name='joint_link2']"), 'mimic',
                  joint='joint_link1', multiplier='0', offset='0.05')
    job = jobs.create({**payload, 'retargeting': 'generic', 'urdf_text': ET.tostring(root, encoding='unicode')})
    assert job['state'] == 'mapping' and job['mapping']['mode'] == 'generic'
    jobs.start(job['id'], job['mapping'])
    assert finish(jobs, job)['state'] == 'done'
    preview = json.loads(jobs.result(job['id'], 'preview.json'))['robot']
    index = preview['joint_names'].index('joint_link2')
    assert all(q[index] == pytest.approx(.05) for q in preview['joint_positions'])


def test_saved_mapping_precedes_builtin_and_corrupt_mapping_needs_confirmation(tmp_path, payload):
    manager = MotionJobs(profiles_dir=tmp_path)
    try:
        first = manager.create({**payload, 'retargeting': 'generic', 'review_mapping': True})
        first['mapping']['source_to_robot'] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        manager.start(first['id'], first['mapping'], remember=True)
        assert finish(manager, first)['state'] == 'done'
        second = manager.create({**payload, 'retargeting': 'generic'})
        assert second['mapping_origin'] == 'saved'
        assert second['mapping']['source_to_robot'] == first['mapping']['source_to_robot']
        assert finish(manager, second)['state'] == 'done'
        next(tmp_path.glob('*.json')).write_text('{broken')
        assert manager.create({**payload, 'retargeting': 'generic'})['state'] == 'mapping'
    finally:
        manager.close()


def test_conversion_failure_is_terminal(payload):
    def failing_popen(cmd, **_kwargs):
        (Path(cmd[-1]) / 'worker_error.txt').write_text('fixture IK failure', encoding='utf-8')
        return type(
            '_FakeProc',
            (),
            {'stdout': io.StringIO(''), 'stderr': io.StringIO(''), 'terminate': staticmethod(lambda: None),
             'poll': staticmethod(lambda: 1), 'wait': staticmethod(lambda: 1)},
        )()
    manager = MotionJobs(popen_factory=failing_popen)
    try:
        job = manager.create({**payload, 'retargeting': 'generic'})
        manager.start(job['id'], job['mapping'])
        done = finish(manager, job)
        assert done['state'] == 'failed' and done['error'] == 'fixture IK failure'
        with pytest.raises(ValueError, match='尚未完成'):
            manager.result(done['id'], 'preview.json')
    finally:
        manager.close()


def test_only_one_conversion_can_run(payload):
    started, release = threading.Event(), threading.Event()
    def blocked_popen(_cmd, **_kwargs):
        return type(
            '_BlockedProc',
            (),
            {'stdout': io.StringIO(''), 'stderr': io.StringIO(''),
             'terminate': staticmethod(release.set),
             'poll': staticmethod(lambda: None if not release.is_set() else 1),
             'wait': staticmethod(lambda: (started.set(), release.wait(timeout=5), 1)[2])},
        )()
    manager = MotionJobs(popen_factory=blocked_popen)
    try:
        job = manager.create({**payload, 'retargeting': 'generic'})
        manager.start(job['id'], job['mapping'])
        assert started.wait(timeout=2)
        with pytest.raises(ValueError, match='已有转换'):
            manager.create(payload)
        with pytest.raises(ValueError, match='已开始'):
            manager.start(job['id'], job['mapping'])
    finally:
        release.set()
        manager.close()


@pytest.mark.parametrize('field,value,match', [
    ('bvh_text', '', '不能为空'), ('urdf_text', '<robot/>', '完整关节树'),
    ('urdf_text', '<!DOCTYPE robot><robot/>', 'DTD'), ('up_axis', 'bad', '坐标或单位')])
def test_invalid_import_rejected(jobs, payload, field, value, match):
    payload[field] = value
    with pytest.raises(ValueError, match=match):
        jobs.create(payload)


@pytest.mark.parametrize('origin,content_type,code', [
    ('http://other.invalid', 'application/json', 403), ('http://localhost', 'text/plain', 415)])
def test_http_upload_boundary(tmp_path, jobs, origin, content_type, code):
    with _client(tmp_path, jobs) as client:
        resp = client.post(
            '/api/motion/jobs',
            content=b'{}',
            headers={'Host': 'localhost', 'Origin': origin, 'Content-Type': content_type},
        )
    assert resp.status_code == code


def test_http_missing_task_and_other_routes(tmp_path, jobs):
    with _client(tmp_path, jobs) as client:
        assert client.get('/api/motion/jobs/missing').status_code == 404
        assert client.get('/api/actions').status_code == 200


def test_http_lists_library_bvh_sources(tmp_path):
    for name in ('first.bvh', 'second.BHV', 'third.BvH', 'motion.json', 'notes.txt'):
        (tmp_path / name).write_text('fixture')
    (tmp_path / 'directory.bvh').mkdir()
    manager = MotionJobs(actions_dir=tmp_path)
    try:
        with _client(tmp_path, manager) as client:
            resp = client.get('/api/motion/sources')
        assert resp.status_code == 200
        assert resp.json() == {'sources': ['first.bvh', 'second.BHV', 'third.BvH']}
    finally:
        manager.close()


@pytest.mark.parametrize('origin,content_type,body,code', [
    ('http://localhost', 'application/json', b'{}', 200),
    ('http://elsewhere', 'application/json', b'{}', 403),
    ('http://localhost', 'text/plain', b'{}', 415),
    ('http://localhost', 'application/json', b'[]', 400),
])
def test_http_saved_source_status(tmp_path, jobs, origin, content_type, body, code):
    with _client(tmp_path, jobs) as client:
        resp = client.post(
            '/api/motion/sources/status',
            content=body,
            headers={'Host': 'localhost', 'Origin': origin, 'Content-Type': content_type},
        )
    assert resp.status_code == code
    if code == 200:
        assert resp.json() == {'sources': []}


@pytest.mark.parametrize('failure', ['syntax', 'runtime', 'index'])
def test_http_saved_status_reports_model_errors(tmp_path, payload, monkeypatch, failure):
    from web_host.motion_catalog import _CatalogJobs
    library = tmp_path / 'library'
    library.mkdir()
    (library / 'clip.bvh').write_text(payload['bvh_text'])
    manager = MotionJobs(actions_dir=library, cache_dir=tmp_path / 'results')
    try:
        if failure == 'syntax':
            payload['urdf_text'] = '<robot'
        else:
            def invalid_model(*args, **kwargs):
                exception = RuntimeError if failure == 'runtime' else IndexError
                raise exception('invalid model')
            monkeypatch.setattr(_CatalogJobs, 'create', invalid_model)
        with _client(tmp_path, manager) as client:
            resp = client.post('/api/motion/sources/status', json=payload)
        assert resp.status_code == 200
        entries = resp.json()['sources']
        assert len(entries) == 1
        assert entries[0]['name'] == 'clip.bvh' and entries[0]['saved'] is False
        assert entries[0]['error']
        assert manager.jobs == {} and manager.thread is None
    finally:
        manager.close()


def test_http_imports_library_source_symlink(tmp_path, payload):
    original = tmp_path / 'original.txt'
    original.write_text(payload.pop('bvh_text'))
    library = tmp_path / 'library'
    library.mkdir()
    (library / 'stored.BVH').symlink_to(original)
    manager = MotionJobs(actions_dir=library)
    try:
        with _client(tmp_path, manager) as client:
            acq = client.post('/api/control/lease/acquire', json={'client_id': 'c1'}).json()
            headers = {'X-Client-Id': 'c1', 'X-Lease-Token': acq['token']}
            resp = client.post(
                '/api/motion/jobs',
                json={**payload, 'bvh_source': 'stored.BVH', 'retargeting': 'generic'},
                headers=headers,
            )
            assert resp.status_code == 202
            job = resp.json()
            assert job['bvh_name'] == 'stored.BVH'
            assert job['state'] == 'mapping'
            conv = client.post(
                f"/api/motion/jobs/{job['id']}/convert",
                json={'mapping': job['mapping']},
                headers=headers,
            )
            assert conv.status_code == 202
        assert finish(manager, job)['state'] == 'done'
    finally:
        manager.close()


@pytest.mark.parametrize('name,code', [
    ('', 400), ('../outside.bvh', 400), ('/tmp/outside.bvh', 400),
    ('..\\outside.bvh', 400), ('motion.json', 400), ('absent.bvh', 404)])
def test_http_rejects_invalid_library_source(tmp_path, payload, name, code):
    payload.pop('bvh_text')
    manager = MotionJobs(actions_dir=tmp_path)
    try:
        with _client(tmp_path, manager) as client:
            acq = client.post('/api/control/lease/acquire', json={'client_id': 'c1'}).json()
            headers = {'X-Client-Id': 'c1', 'X-Lease-Token': acq['token']}
            resp = client.post(
                '/api/motion/jobs',
                json={**payload, 'bvh_source': name},
                headers=headers,
            )
        assert resp.status_code == code
        assert not manager.jobs
    finally:
        manager.close()


def test_rejects_library_bvh_over_20mb(tmp_path, payload):
    payload.pop('bvh_text')
    with (tmp_path / 'large.bvh').open('wb') as handle:
        handle.truncate(20 * 1024 * 1024 + 1)
    manager = MotionJobs(actions_dir=tmp_path)
    try:
        with pytest.raises(ValueError, match='20 MB'):
            manager.create({**payload, 'bvh_source': 'large.bvh'})
        assert not manager.jobs
    finally:
        manager.close()


@pytest.mark.parametrize('library_source', [False, True])
def test_combined_import_size_is_bounded(tmp_path, payload, library_source):
    payload['urdf_text'] += ' ' * (20 * 1024 * 1024 - len(payload['urdf_text'].encode('utf-8')))
    if library_source:
        (tmp_path / 'stored.bvh').write_text(payload.pop('bvh_text'))
        payload['bvh_source'] = 'stored.bvh'
    manager = MotionJobs(actions_dir=tmp_path)
    try:
        with pytest.raises(ValueError, match='合计不能超过 20 MB'):
            manager.create(payload)
        assert not manager.jobs
    finally:
        manager.close()
