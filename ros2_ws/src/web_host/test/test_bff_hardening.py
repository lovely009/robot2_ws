"""Focused hardening tests for P0-1, P1-13, P1-14, P1-15, and P1-16."""
from __future__ import annotations

import io
import json
import math
import threading
import time

from fastapi.testclient import TestClient
import pytest
from starlette.requests import Request

from web_host.bff.app import ConnectionHub, create_app
from web_host.bff.lease import ControlLeaseManager
from web_host.bff.ros_gateway import MockRosGateway
from web_host.bff.schemas import (
    BenchGravityGainRequest,
    JointTargetRequest,
    TrajectoryPoint,
    TrajectoryRequest,
)
from web_host.bff.security import enforce_body_limit
from web_host.motion import MotionJobs
from web_host.vdmocap_live import LiveStream


# --- P0-1: LiveStream.request_stop & bounded close ---


def test_live_stream_request_stop_and_bounded_close():
    stream = LiveStream('/tmp/sdk', '127.0.0.1', 7000)
    stop_ev = stream.acquire('0' * 32)
    assert stop_ev is not None

    t0 = time.monotonic()
    stream.request_stop()
    assert time.monotonic() - t0 < 0.2
    assert stream.shutdown.is_set()
    assert stop_ev.is_set()

    # close() must return after bounded timeout even if release() was never called.
    t1 = time.monotonic()
    stream.close(timeout=0.05)
    elapsed = time.monotonic() - t1
    assert elapsed < 0.5


def test_app_begin_shutdown_does_not_block_on_live_stream(tmp_path):
    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app):
        # Hold the live_stream via internal state or verify begin_shutdown returns fast.
        t0 = time.monotonic()
        app.state.begin_shutdown()
        assert time.monotonic() - t0 < 0.5


# --- P1-13: Finite floats, length matching, Duration.sec cap, WS validation ---


def test_schemas_reject_non_finite_and_mismatched_lengths():
    with pytest.raises(ValueError):
        JointTargetRequest(names=['j1'], positions=[math.nan])
    with pytest.raises(ValueError):
        JointTargetRequest(names=['j1'], positions=[0.1], velocities=[math.inf])
    with pytest.raises(ValueError):
        JointTargetRequest(names=['j1'], positions=[0.1], efforts=[-math.inf])
    with pytest.raises(ValueError):
        JointTargetRequest(names=['j1', 'j2'], positions=[0.1])
    with pytest.raises(ValueError):
        JointTargetRequest(names=['j1'], positions=[0.1], velocities=[0.1, 0.2])

    ok = JointTargetRequest(names=['j1', 'j2'], positions=[0.1, 0.2])
    assert ok.velocities == []

    with pytest.raises(ValueError):
        TrajectoryPoint(positions=[math.nan])
    with pytest.raises(ValueError):
        TrajectoryPoint(positions=[0.0], time_from_start_ms=2_147_483_648_000)
    with pytest.raises(ValueError):
        TrajectoryPoint(positions=[0.0], time_from_start_ns=2_147_483_648 * 1_000_000_000)

    with pytest.raises(ValueError):
        TrajectoryRequest(
            joint_names=['j1', 'j2'],
            points=[TrajectoryPoint(positions=[0.1])],
        )
    with pytest.raises(ValueError):
        TrajectoryRequest(
            joint_names=['j1'],
            points=[TrajectoryPoint(positions=[0.1], accelerations=[0.1, 0.2])],
        )

    with pytest.raises(ValueError):
        BenchGravityGainRequest(gain=math.nan)
    with pytest.raises(ValueError):
        BenchGravityGainRequest(gain=math.inf)


def test_gateway_defensively_rejects_non_finite_and_duration_overflow():
    gw = MockRosGateway()
    with pytest.raises(ValueError):
        gw.publish_joint_target('/control/joint_target', ['j1'], [math.nan], [], [])
    with pytest.raises(ValueError):
        gw.publish_trajectory(
            ['j1'],
            [{'positions': [0.1], 'time_from_start_ns': 2_147_483_648 * 1_000_000_000}],
        )
    with pytest.raises(ValueError):
        gw.publish_trajectory(
            ['j1'],
            [{'positions': [math.inf], 'time_from_start_ms': 10}],
        )


def _recv_op(ws):
    while True:
        msg = ws.receive_json()
        if msg.get('op') == 'lease:state':
            continue
        return msg


def test_ws_invalid_payload_returns_error_without_dropping_connection(tmp_path):
    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app) as client:
        acq = client.post('/api/control/lease/acquire', json={'client_id': 'ws-ctrl'}).json()
        with client.websocket_connect('/ws?client_id=ws-ctrl') as ws:
            hello = _recv_op(ws)
            assert hello['op'] == 'hello'

            # Non-object JSON
            ws.send_text('[1, 2, 3]')
            err1 = _recv_op(ws)
            assert err1['op'] == 'error'
            assert err1['code'] == 'invalid_payload'

            # Non-finite float in joint_target (raw JSON with NaN)
            ws.send_text(json.dumps({
                'op': 'control:joint_target',
                'token': acq['token'],
                'names': ['j1'],
                'positions': [0.1, 0.2],
            }))
            err2 = _recv_op(ws)
            assert err2['op'] == 'error'
            assert err2['code'] == 'invalid_payload'

            ws.send_text(
                f'{{"op": "sim:joint_target", "token": "{acq["token"]}", '
                f'"names": ["j1"], "positions": [NaN]}}'
            )
            err3 = _recv_op(ws)
            assert err3['op'] == 'error'
            assert err3['code'] == 'invalid_payload'

            # Connection is still alive
            ws.send_text(json.dumps({'op': 'ping', 'client_ts_ms': 123}))
            pong = _recv_op(ws)
            assert pong['op'] == 'pong'
            assert pong['client_ts_ms'] == 123


# --- P1-14: WebSocketHub.remove identity check & disconnect stop_reason ---


def test_connection_hub_remove_checks_ws_identity():
    hub = ConnectionHub()
    ws1 = object()
    ws2 = object()
    hub.add('c1', ws1)  # type: ignore[arg-type]
    hub.add('c1', ws2)  # type: ignore[arg-type]

    assert hub.remove('c1', ws1) is False  # type: ignore[arg-type]
    assert hub.client_count == 1
    assert hub.remove('c1', ws2) is True  # type: ignore[arg-type]
    assert hub.client_count == 0


def test_lease_on_client_disconnected_emits_reason():
    stops: list[str] = []
    mgr = ControlLeaseManager(on_stop_requested=stops.append)
    mgr.acquire('c1', 'Pad')
    assert mgr.on_client_disconnected('c1') is True
    assert stops == ['client_disconnected']


def test_ws_reconnect_same_client_id_does_not_revoke_lease(tmp_path):
    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app) as client:
        acq = client.post('/api/control/lease/acquire', json={'client_id': 'same-id'}).json()
        ws1_ctx = client.websocket_connect('/ws?client_id=same-id')
        ws1 = ws1_ctx.__enter__()
        _ = _recv_op(ws1)
        ws2_ctx = client.websocket_connect(f"/ws?client_id=same-id&token={acq['token']}")
        ws2 = ws2_ctx.__enter__()
        try:
            _ = _recv_op(ws2)
            # Close ws1 while ws2 is still active
            ws1_ctx.__exit__(None, None, None)
            lease = client.get('/api/control/lease').json()
            assert lease['active_controllers'] == 1
            assert lease['owner_id'] == 'same-id'
        finally:
            ws2_ctx.__exit__(None, None, None)


# --- P1-15: Readonly mode gating & streaming body limit ---


def test_readonly_mode_blocks_mutating_routes_without_lease(tmp_path):
    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        control_mode='readonly',
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app) as client:
        checks = [
            ('POST', '/api/actions', {'name': 'a.json', 'text': '{}'}),
            ('POST', '/api/motion/jobs', {}),
            ('POST', '/api/motion/jobs/job1/convert', {}),
            ('POST', '/api/motion/imports/vdmocap', {}),
            ('POST', '/api/motion/live/vdmocap', {'model': 'x'}),
        ]
        for method, path, body in checks:
            resp = client.request(method, path, json=body)
            assert resp.status_code == 403, f'{method} {path} -> {resp.status_code}'
            assert resp.json()['detail']['code'] == 'readonly_mode'


def test_bench_mode_requires_lease_for_motion_and_action_writes(tmp_path):
    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        control_mode='bench',
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app) as client:
        checks = [
            ('POST', '/api/actions', {'name': 'a.json', 'text': '{}'}),
            ('POST', '/api/motion/jobs', {}),
            ('POST', '/api/motion/jobs/job1/convert', {}),
            ('POST', '/api/motion/imports/vdmocap', {}),
            ('POST', '/api/motion/live/vdmocap', {'model': 'x'}),
        ]
        for method, path, body in checks:
            resp = client.request(method, path, json=body)
            assert resp.status_code == 403, f'{method} {path} -> {resp.status_code}'
            assert resp.json()['detail']['code'] == 'lease_required'


@pytest.mark.anyio
async def test_enforce_body_limit_streams_and_rejects_without_content_length():
    chunks = [b'a' * 60, b'b' * 60]

    async def receive():
        if chunks:
            return {'type': 'http.request', 'body': chunks.pop(0), 'more_body': bool(chunks)}
        return {'type': 'http.request', 'body': b'', 'more_body': False}

    scope = {'type': 'http', 'method': 'POST', 'path': '/test', 'headers': []}
    req = Request(scope, receive)
    with pytest.raises(Exception) as exc_info:
        await enforce_body_limit(req, 100)
    assert exc_info.value.status_code == 413  # type: ignore[attr-defined]


def test_live_vdmocap_rejects_oversized_body(tmp_path):
    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app) as client:
        oversized = {'model': 'x', 'pad': 'a' * 5000}
        resp = client.post('/api/motion/live/vdmocap', json=oversized)
        assert resp.status_code == 413


# --- P1-16: MotionJobs popen_factory and concurrent stderr drain ---


def test_motion_jobs_convert_drains_large_stderr_without_deadlock(tmp_path):
    class FakeProc:
        def __init__(self, *_args, **_kwargs):
            self.stdout = io.StringIO('PROGRESS 10\nPROGRESS 100\n')
            # >64KB stderr
            self.stderr = io.StringIO('E' * (300 * 1024))
            self._rc = 1

        def poll(self):
            return self._rc

        def wait(self):
            return self._rc

        def terminate(self):
            pass

    jobs = MotionJobs(cache_dir=tmp_path / 'cache', popen_factory=FakeProc)
    try:
        job_dir = tmp_path / 'job'
        job_dir.mkdir()
        jobs.jobs['k1'] = {
            'directory': job_dir,
            'up_axis': 'y_up',
            'scale': 0.01,
            'cache_key': 'k1',
            'status': {'state': 'running', 'progress': 0, 'mapping': {}, 'robot_links': []},
        }
        jobs._convert('k1', solver=None)
        status = jobs.status('k1')
        assert status['state'] == 'failed'
        assert len(status['error']) == 256 * 1024
    finally:
        jobs.close()


def test_live_vdmocap_slow_consumer_drops_oldest_and_completes(tmp_path, monkeypatch):
    import json
    from types import SimpleNamespace

    model_dir = tmp_path / 'models'
    urdf_dir = model_dir / 'demo_bot' / 'urdf'
    urdf_dir.mkdir(parents=True)
    (urdf_dir / 'demo_bot.urdf').write_text('<robot name="demo_bot"/>', encoding='utf-8')
    jobs = SimpleNamespace(models_root=str(model_dir))
    app = create_app(
        ros_gateway=MockRosGateway(),
        web_root=tmp_path / 'web',
        model_dir=tmp_path,
        motion_data_dir=tmp_path / 'data',
        motion_jobs=jobs,
    )

    def _fast_burst(model, _jobs, emit, _stop_ev, ip=None, port=None):
        for seq in range(120):
            emit({'type': 'frame', 'seq': seq, 'model': model})

    monkeypatch.setattr(app.state.ctx.live_stream, 'run', _fast_burst)

    with TestClient(app) as client:
        acq = client.post('/api/control/lease/acquire', json={'client_id': 'c1'}).json()
        headers = {'X-Client-Id': 'c1', 'X-Lease-Token': acq['token']}
        with client.stream('POST', '/api/motion/live/vdmocap', json={'model': 'demo_bot'}, headers=headers) as resp:
            assert resp.status_code == 200
            lines = [json.loads(line) for line in resp.iter_lines() if line.strip()]
    assert lines, 'stream should emit frames'
    assert lines[-1]['seq'] == 119


def test_root_returns_404_when_workbench_missing_even_with_legacy_index(tmp_path):
    web_root = tmp_path / 'web'
    web_root.mkdir(parents=True)
    (web_root / 'index.html').write_text('<html>legacy</html>', encoding='utf-8')
    app = create_app(
        ros_gateway=MockRosGateway(),
        web_root=web_root,
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app) as client:
        assert client.get('/', follow_redirects=False).status_code == 404
        assert client.get('/index.html', follow_redirects=False).status_code == 404


def test_generated_bff_types_in_sync_and_motion_routes_typed():
    from pathlib import Path
    import sys
    pkg_root = Path(__file__).resolve().parents[1]
    if str(pkg_root) not in sys.path:
        sys.path.insert(0, str(pkg_root))
    from scripts.generate_bff_types import render_typescript

    generated = render_typescript(create_app(ros_gateway=MockRosGateway()).openapi())
    existing = (pkg_root / 'frontend' / 'src' / 'api' / 'bff.d.ts').read_text(encoding='utf-8')
    assert generated == existing, 'frontend/src/api/bff.d.ts is out of sync with FastAPI OpenAPI'
    for route in (
        '"POST /api/motion/sources/status": { request: MotionSourcesStatusRequest;',
        '"POST /api/motion/jobs": { request: MotionJobCreateRequest;',
        '"POST /api/motion/jobs/{job_id}/convert": { request: MotionJobConvertRequest;',
        '"POST /api/motion/imports/vdmocap": { request: VdmocapImportRequest;',
        '"POST /api/motion/live/vdmocap": { request: VdmocapLiveRequest;',
    ):
        assert route in existing
