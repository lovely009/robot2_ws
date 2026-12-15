"""Comprehensive unit, security, recorder, and real ROS 2 integration tests for web_host.bff."""
from __future__ import annotations

import asyncio
import json
from pathlib import Path
from contextlib import ExitStack, contextmanager
import socket
import sys
import threading
import time

from fastapi.testclient import TestClient
import pytest
import websockets

from web_host.bff.app import create_app
from web_host.bff.lease import ControlLeaseManager
from web_host.bff.ros_gateway import MockRosGateway, RosGatewayThread


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(('127.0.0.1', 0))
        return int(sock.getsockname()[1])


@contextmanager
def _run_ros_arbiter(rclpy):
    """Spin a real ControlArbiterNode on an isolated rclpy Context for real-DDS BFF tests."""
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from bench_msgs.msg import LeaseState as RosLeaseState
    from bench_msgs.srv import AcquireLease, HeartbeatLease, ReleaseLease
    from std_msgs.msg import Empty, Int32

    bringup_src = Path(__file__).resolve().parents[2] / 'robot_bringup'
    if str(bringup_src) not in sys.path:
        sys.path.insert(0, str(bringup_src))
    from control_arbiter.core import ControlArbiterCore
    from control_arbiter.node import ControlArbiterNode

    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    node = ControlArbiterNode.__new__(ControlArbiterNode)
    Node.__init__(node, 'control_arbiter_test', context=ctx)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node._lease_pub = node.create_publisher(RosLeaseState, '/control/lease/state', latched)
    node._client_count_pub = node.create_publisher(Int32, '/client_count', latched)
    node._stop_pub = node.create_publisher(Empty, '/control/stop', 10)
    node.core = ControlArbiterCore(
        default_ttl_s=10.0,
        on_active_count_changed=node._publish_client_count,
        on_stop_requested=node._publish_stop,
        on_state_changed=node._publish_state,
    )
    node._srv_acquire = node.create_service(AcquireLease, '/control/lease/acquire', node._on_acquire)
    node._srv_heartbeat = node.create_service(HeartbeatLease, '/control/lease/heartbeat', node._on_heartbeat)
    node._srv_release = node.create_service(ReleaseLease, '/control/lease/release', node._on_release)
    node._watchdog = node.create_timer(0.1, node._on_watchdog)
    node._publish_client_count(0)
    node._publish_state(node.core.snapshot())

    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    stop_ev = threading.Event()
    th = threading.Thread(
        target=lambda: [
            executor.spin_once(timeout_sec=0.02)
            for _ in iter(lambda: stop_ev.is_set() or not ctx.ok(), True)
        ],
        daemon=True,
    )
    th.start()
    try:
        yield node
    finally:
        stop_ev.set()
        th.join(timeout=3.0)
        executor.shutdown()
        node.destroy_node()
        ctx.try_shutdown()


def test_lease_lifecycle_pin_preemption_and_disconnect(tmp_path):
    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        pin='2468',
        lease_ttl_s=2.0,
    )
    with TestClient(app) as client:
        assert gw.client_counts == [0]
        assert client.get('/api/control/lease').json()['active_controllers'] == 0

        assert client.post('/api/control/lease/acquire', json={
            'client_id': 'c1', 'pin': 'wrong',
        }).status_code == 403

        r1 = client.post('/api/control/lease/acquire', json={
            'client_id': 'c1', 'label': 'Pad-1', 'pin': '2468',
        })
        assert r1.status_code == 200
        d1 = r1.json()
        assert d1['lease']['active_controllers'] == 1
        assert gw.client_counts[-1] == 1

        # Conflict without force
        assert client.post('/api/control/lease/acquire', json={
            'client_id': 'c2', 'pin': '2468',
        }).status_code == 409

        # Force preemption stops BEFORE granting new owner
        gw.events_log.clear()
        r2 = client.post('/api/control/lease/acquire', json={
            'client_id': 'c2', 'label': 'Pad-2', 'force': True, 'pin': '2468',
        })
        assert r2.status_code == 200
        d2 = r2.json()
        assert d2['preempted_previous'] is True
        assert d2['lease']['epoch'] > d1['lease']['epoch']
        assert gw.events_log[0] == 'stop'

        # Owner WS disconnect drops /client_count 1->0 while viewers remain connected
        with client.websocket_connect('/ws?client_id=viewer-1') as v1:
            _ = v1.receive_json()
            with client.websocket_connect('/ws?client_id=c2') as owner_ws:
                _ = owner_ws.receive_json()
            deadline = time.monotonic() + 1.0
            while gw.client_counts[-1] != 0 and time.monotonic() < deadline:
                time.sleep(0.01)
            assert gw.client_counts[-1] == 0
            assert client.get('/api/control/lease').json()['connected_clients'] == 1


def test_lease_ttl_expiration():
    now_mono = [50.0]
    counts: list[int] = []
    stops: list[str] = []
    mgr = ControlLeaseManager(
        ttl_s=1.0,
        clock=lambda: now_mono[0],
        wall_ms=lambda: int(now_mono[0] * 1000),
        on_active_count_changed=counts.append,
        on_stop_requested=stops.append,
    )
    _state, token, _ = mgr.acquire('c1', 'Pad')
    assert counts == [1]
    now_mono[0] += 0.5
    assert mgr.heartbeat('c1', token) is True
    assert mgr.expire_if_needed() is False
    now_mono[0] += 1.05
    assert mgr.expire_if_needed() is True
    assert counts == [1, 0]
    assert stops == ['lease_timeout']


def test_write_gating_bench_and_readonly_modes(tmp_path):
    gw = MockRosGateway()
    gw.register_service_handler('/motor/get_device_info', lambda req: {'topology': [], 'id': req['motor_id']})
    gw.register_service_handler('/bench/options', lambda _req: {'models': ['robot2']})
    gw.register_service_handler('/motor/submit_policy', lambda _req: {'accepted': True})
    gw.register_service_handler('/bench/start_simulation', lambda _req: {'ok': True})
    gw.register_service_handler('/bench_manager/set_parameters_atomically', lambda _req: {'successful': True})

    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
    )
    with TestClient(app) as client:
        # Unowned write calls must fail with 403 lease_required
        for url, body in (
            ('/api/control/joint-target', {'names': ['j1'], 'positions': [0.1]}),
            ('/api/control/trajectory', {'joint_names': ['j1'], 'points': [{'positions': [0.1], 'time_from_start_ms': 100}]}),
            ('/api/motor/policy', {'session_id': 1, 'targets': [{'motor_id': 1, 'enabled': True}]}),
            ('/api/bench/simulation/start', {'payload': {'model': 'robot2'}}),
            ('/api/control/parameters', {'node': '/bench_manager', 'parameters': []}),
        ):
            r = client.post(url, json=body)
            assert r.status_code == 403
            assert r.json()['detail']['code'] == 'lease_required'

        # Read-only queries and universal E-Stop succeed for viewers
        assert client.get('/api/motor/device-info').status_code == 200
        assert client.get('/api/bench/options').status_code == 200
        assert client.post('/api/control/stop', json={'reason': 'viewer_estop'}).status_code == 200

        # WS uplink without lease returns lease_required error
        with client.websocket_connect('/ws?client_id=ctrl-1') as ws:
            _ = ws.receive_json()
            ws.send_json({'op': 'control:joint_target', 'names': ['j1'], 'positions': [0.2]})
            err = None
            for _ in range(5):
                pkt = ws.receive_json()
                if pkt.get('op') == 'error':
                    err = pkt
                    break
            assert err is not None
            assert err['code'] == 'lease_required'

            # Acquire lease -> REST + WS writes succeed
            acq = client.post('/api/control/lease/acquire', json={'client_id': 'ctrl-1'}).json()
            headers = {'X-Client-Id': 'ctrl-1', 'X-Lease-Token': acq['token']}
            assert client.post('/api/control/joint-target', json={'names': ['j1'], 'positions': [0.1], 'stamp_ns': 123456, 'frame_id': 'manual-1'}, headers=headers).status_code == 200
            assert client.post('/api/sim/joint-target', json={'names': ['j1'], 'positions': [0.2], 'frame_id': 'sim-session-9'}, headers=headers).status_code == 200
            assert client.post('/api/control/trajectory', json={'joint_names': ['j1'], 'points': [{'positions': [0.2], 'time_from_start_ms': 50, 'time_from_start_ns': 50_160_000}], 'stamp_ns': 987654321, 'frame_id': 'workbench-trajectory/42'}, headers=headers).status_code == 200
            assert client.post('/api/motor/policy', json={'session_id': 1, 'targets': [{'motor_id': 1, 'enabled': True}]}, headers=headers).status_code == 200
            assert client.post('/api/bench/simulation/start', json={'payload': {'model': 'robot2'}}, headers=headers).status_code == 200
            assert client.post('/api/control/parameters', json={'node': '/bench_manager', 'parameters': []}, headers=headers).status_code == 200

            assert any(p.topic == '/control/joint_target' and p.payload['frame_id'] == 'manual-1' and p.payload['stamp_ns'] == 123456 for p in gw.publishes)
            assert any(p.topic == '/robot_sim/joint_position_target' and p.payload['frame_id'] == 'sim-session-9' for p in gw.publishes)
            assert any(
                p.topic == '/control/trajectory'
                and p.payload['frame_id'] == 'workbench-trajectory/42'
                and p.payload['stamp_ns'] == 987654321
                and p.payload['points'][0]['time_from_start_ns'] == 50_160_000
                for p in gw.publishes
            )

            ws.send_json({
                'op': 'control:joint_target',
                'token': acq['token'],
                'names': ['j1'],
                'positions': [0.3],
                'frame_id': 'ws-frame-1',
            })
            ws.send_json({
                'op': 'sim:joint_target',
                'token': acq['token'],
                'names': ['j1'],
                'positions': [0.4],
                'frame_id': 'sim-session-9',
            })
            # Drain lease:state broadcast if any, then ping to ensure server processed uplink
            ws.send_json({'op': 'ping', 'client_ts_ms': 1})
            for _ in range(5):
                pkt = ws.receive_json()
                if pkt.get('op') == 'pong':
                    break
            assert any(p.topic == '/control/joint_target' and p.payload['positions'] == [0.3] and p.payload['frame_id'] == 'ws-frame-1' for p in gw.publishes)
            assert any(p.topic == '/robot_sim/joint_position_target' and p.payload['positions'] == [0.4] and p.payload['frame_id'] == 'sim-session-9' for p in gw.publishes)

    # Readonly mode blocks lease acquisition and writes
    ro_app = create_app(
        ros_gateway=MockRosGateway(),
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='readonly',
    )
    with TestClient(ro_app) as ro_client:
        acq_ro = ro_client.post('/api/control/lease/acquire', json={'client_id': 'c1'})
        assert acq_ro.status_code == 403
        assert acq_ro.json()['detail']['code'] == 'readonly_mode'
        r = ro_client.post(
            '/api/control/joint-target',
            json={'names': ['j1'], 'positions': [0.1]},
            headers={'X-Client-Id': 'c1', 'X-Lease-Token': 'fake'},
        )
        assert r.status_code == 403
        assert r.json()['detail']['code'] == 'readonly_mode'

    # Unauthenticated lease release and WS client_id hijacking are rejected/isolated
    sec_gw = MockRosGateway()
    sec_app = create_app(
        ros_gateway=sec_gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
        pin='4321',
    )
    with TestClient(sec_app) as client:
        owner = client.post(
            '/api/control/lease/acquire',
            json={'client_id': 'op1', 'pin': '4321'},
        ).json()
        # Omitting token -> 422 validation error; wrong token -> 403
        assert client.post('/api/control/lease/release', json={'client_id': 'op1'}).status_code == 422
        assert client.post('/api/control/lease/release', json={'client_id': 'op1', 'token': 'wrong'}).status_code == 403
        assert client.get('/api/control/lease').json()['owner_id'] == 'op1'
        # Duplicate WS client_id must receive a fresh id and not disconnect/hijack op1
        with client.websocket_connect('/ws?client_id=op1') as ws1:
            hello1 = ws1.receive_json()
            assert hello1['client_id'] == 'op1'
            with client.websocket_connect('/ws?client_id=op1') as ws2:
                hello2 = ws2.receive_json()
                assert hello2['client_id'] != 'op1'
            # Closing ws2 must NOT revoke op1 lease or send stop
            assert client.get('/api/control/lease').json()['owner_id'] == 'op1'
            assert sec_gw.stop_count == 0
        # Valid release with token succeeds
        rel = client.post('/api/control/lease/release', json={'client_id': 'op1', 'token': owner['token']})
        assert rel.status_code == 200
        assert rel.json()['owner_id'] is None


def test_diagnostics_omits_sim_position_when_sim_disabled(tmp_path):
    app = create_app(
        ros_gateway=MockRosGateway(enable_sim=False),
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
    )
    with TestClient(app) as client:
        diag = client.get('/api/diagnostics').json()
        assert 'telemetry:sim_position' not in diag['topics']
        assert 'telemetry:motor_state' in diag['topics']


def test_sim_joint_target_returns_published_false_when_sim_disabled(tmp_path):
    rclpy = pytest.importorskip('rclpy')
    gw = RosGatewayThread(node_name='web_host_bff_no_sim', enable_sim=False)
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
    )
    with _run_ros_arbiter(rclpy), TestClient(app) as client:
        assert gw._client_count_pub is None
        acq = client.post('/api/control/lease/acquire', json={'client_id': 'ctrl-nosim'}).json()
        headers = {'X-Client-Id': 'ctrl-nosim', 'X-Lease-Token': acq['token']}
        hb = client.post('/api/control/lease/heartbeat', json={'client_id': 'ctrl-nosim', 'token': acq['token']})
        assert hb.status_code == 200
        assert hb.json()['ok'] is True
        resp = client.post(
            '/api/sim/joint-target',
            json={'names': ['j1'], 'positions': [0.2], 'frame_id': 'sim-disabled'},
            headers=headers,
        )
        assert resp.status_code == 200
        body = resp.json()
        assert body['accepted'] is True
        assert body['published'] is False

        with client.websocket_connect('/ws?client_id=ctrl-nosim') as ws:
            _ = ws.receive_json()
            ws.send_json({
                'op': 'sim:joint_target',
                'token': acq['token'],
                'names': ['j1'],
                'positions': [0.4],
                'frame_id': 'sim-disabled',
            })
            ws.send_json({'op': 'ping', 'client_ts_ms': 1})
            pong = None
            for _ in range(5):
                pkt = ws.receive_json()
                if pkt.get('op') == 'pong':
                    pong = pkt
                    break
            assert pong is not None


def test_unified_same_origin_and_static_cache_headers(tmp_path):
    web_root = tmp_path / 'web'
    (web_root / 'workbench' / 'assets').mkdir(parents=True)
    (web_root / 'workbench' / 'index.html').write_text('<html><body>ok</body></html>', encoding='utf-8')
    hashed_js = web_root / 'workbench' / 'assets' / 'workbench-AbCdEf12.js'
    hashed_js.write_text('console.log("ok");' * 80, encoding='utf-8')
    mesh = web_root / 'mesh.stl'
    mesh.write_bytes(b'solid test\nendsolid test\n')

    app = create_app(
        ros_gateway=MockRosGateway(),
        web_root=web_root,
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app) as client:
        # Cross-origin and malformed origins rejected across all mutating endpoints
        for bad_origin in ('http://evil.example', 'null', 'http://testserver:9999'):
            assert client.post('/api/control/lease/acquire', json={'client_id': 'c1'}, headers={'Origin': bad_origin}).status_code == 403
            assert client.post('/api/actions', json={'name': 'a.json', 'text': '{}'}, headers={'Origin': bad_origin}).status_code == 403
            assert client.post('/api/motion/jobs', json={}, headers={'Origin': bad_origin}).status_code == 403
            assert client.post('/api/motion/sources/status', json={}, headers={'Origin': bad_origin}).status_code == 403

        # Cross-origin WS rejected
        with pytest.raises(Exception):
            with client.websocket_connect('/ws?client_id=bad', headers={'Origin': 'http://evil.example'}):
                pass

        # Matching origin accepted
        assert client.post('/api/control/lease/acquire', json={'client_id': 'c1'}, headers={'Origin': 'http://testserver'}).status_code == 200

        # Static cache headers & gzip
        r_html = client.get('/workbench/')
        assert r_html.status_code == 200
        assert r_html.headers['cache-control'] == 'no-store'

        r_js = client.get('/workbench/assets/workbench-AbCdEf12.js', headers={'Accept-Encoding': 'gzip'})
        assert r_js.status_code == 200
        assert r_js.headers['cache-control'] == 'public, max-age=31536000, immutable'
        assert r_js.headers.get('content-encoding') == 'gzip'

        r_mesh = client.get('/mesh.stl')
        assert r_mesh.status_code == 200
        assert r_mesh.headers['cache-control'] == 'no-cache'

        # Symlinked assets (as installed by colcon --symlink-install) must serve 200
        ext_js = tmp_path / 'external_src.js'
        ext_js.write_text('export const ok = true;', encoding='utf-8')
        sym_js = web_root / 'workbench' / 'assets' / 'symlinked-12345678.js'
        sym_js.symlink_to(ext_js)
        r_sym = client.get('/workbench/assets/symlinked-12345678.js')
        assert r_sym.status_code == 200
        assert r_sym.headers['cache-control'] == 'public, max-age=31536000, immutable'

        # Path traversal blocked
        assert client.get('/../../etc/passwd').status_code == 404
        assert client.get('/workbench/%2e%2e/%2e%2e/etc/passwd').status_code == 404


def test_recordings_routes_removed_and_unit_log_forwards_unit_name(tmp_path):
    gw = MockRosGateway()
    seen_unit_log: list[dict] = []

    def _unit_log_handler(req):
        seen_unit_log.append(req)
        return {'ok': True, 'error': '', 'text': 'line1'}

    gw.register_service_handler('/bench/get_unit_log', _unit_log_handler)
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app) as client:
        assert client.get('/api/recordings').status_code == 404
        assert client.post('/api/recordings/start', json={'name': 'bag'}).status_code in (404, 405)
        r = client.post('/api/bench/unit-log', json={'unit': 'bench-simulation.service', 'lines': 40})
        assert r.status_code == 200
        assert r.json()['result']['text'] == 'line1'
        assert seen_unit_log == [{'unit_name': 'bench-simulation.service', 'lines': 40}]


def test_real_ros2_dds_integration_and_clean_shutdown(tmp_path):
    rclpy = pytest.importorskip('rclpy')
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import Empty, Int32
    import httpx
    import uvicorn

    port = _free_port()
    gw = RosGatewayThread(node_name='web_host_bff_it')
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        broadcast_hz=40.0,
    )
    server = uvicorn.Server(uvicorn.Config(app, host='127.0.0.1', port=port, log_level='warning'))
    srv_thread = threading.Thread(target=server.run, daemon=True)
    srv_thread.start()

    ext_ctx = rclpy.Context()
    rclpy.init(context=ext_ctx)
    ext_node = rclpy.create_node('bff_it_ext', context=ext_ctx)
    ext_exec = SingleThreadedExecutor(context=ext_ctx)
    ext_exec.add_node(ext_node)

    seen_counts: list[int] = []
    seen_stops = 0
    seen_targets: list[list[float]] = []

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    ext_node.create_subscription(Int32, '/client_count', lambda m: seen_counts.append(int(m.data)), latched)

    def _on_stop(_m):
        nonlocal seen_stops
        seen_stops += 1

    ext_node.create_subscription(Empty, '/control/stop', _on_stop, 10)
    ext_node.create_subscription(
        JointState, '/control/joint_target', lambda m: seen_targets.append(list(m.position)), 10,
    )
    joint_pub = ext_node.create_publisher(JointState, '/joint_states', 10)
    sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
    imu_pub = ext_node.create_publisher(Imu, '/imu/data', sensor_qos)

    ext_stop = threading.Event()
    ext_thread = threading.Thread(
        target=lambda: [
            ext_exec.spin_once(timeout_sec=0.02)
            for _ in iter(lambda: ext_stop.is_set() or not ext_ctx.ok(), True)
        ],
        daemon=True,
    )
    arbiter_stack = ExitStack()
    arbiter_stack.enter_context(_run_ros_arbiter(rclpy))
    ext_thread.start()

    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            try:
                if httpx.get(f'http://127.0.0.1:{port}/api/health', timeout=0.5).status_code == 200:
                    break
            except Exception:
                time.sleep(0.05)
        else:
            pytest.fail('uvicorn BFF server did not become healthy')

        pub_stop = threading.Event()

        def _pub_joints():
            while not pub_stop.is_set():
                msg = JointState()
                ns = time.time_ns()
                msg.header.stamp.sec = ns // 1_000_000_000
                msg.header.stamp.nanosec = ns % 1_000_000_000
                msg.name = ['joint_1', 'joint_2']
                msg.position = [0.25, -0.5]
                joint_pub.publish(msg)
                imu_msg = Imu()
                imu_msg.orientation.w = 1.0
                imu_pub.publish(imu_msg)
                time.sleep(0.01)

        pub_thread = threading.Thread(target=_pub_joints, daemon=True)
        pub_thread.start()

        async def _scenario():
            async with httpx.AsyncClient(base_url=f'http://127.0.0.1:{port}') as hc:
                async with websockets.connect(f'ws://127.0.0.1:{port}/ws?client_id=viewer') as viewer:
                    _ = json.loads(await viewer.recv())
                    await viewer.send(json.dumps({'op': 'subscribe', 'channels': ['telemetry:joints', 'telemetry:imu']}))
                    _ = json.loads(await viewer.recv())

                    async with websockets.connect(f'ws://127.0.0.1:{port}/ws?client_id=ctrl') as ctrl:
                        _ = json.loads(await ctrl.recv())
                        r_acq = await hc.post('/api/control/lease/acquire', json={'client_id': 'ctrl'})
                        assert r_acq.status_code == 200
                        token = r_acq.json()['token']
                        t_wait1 = time.monotonic() + 1.0
                        while 1 not in seen_counts and time.monotonic() < t_wait1:
                            await asyncio.sleep(0.02)

                        # Verify viewer receives JointState and BEST_EFFORT Imu fan-out
                        got_joint = None
                        got_imu = None
                        for _ in range(30):
                            pkt = json.loads(await asyncio.wait_for(viewer.recv(), timeout=2.0))
                            if pkt.get('channel') == 'telemetry:joints':
                                got_joint = pkt
                            elif pkt.get('channel') == 'telemetry:imu':
                                got_imu = pkt
                            if got_joint and got_imu:
                                break
                        assert got_joint is not None
                        assert got_joint['data']['names'] == ['joint_1', 'joint_2']
                        assert got_imu is not None
                        assert isinstance(got_imu['data']['orientation']['w'], float)

                        # Controller publishes joint target via WS uplink -> real DDS
                        await ctrl.send(json.dumps({
                            'op': 'control:joint_target',
                            'token': token,
                            'names': ['joint_1', 'joint_2'],
                            'positions': [0.55, -0.15],
                        }))

                        # Viewer triggers E-Stop -> real DDS /control/stop
                        assert (await hc.post('/api/control/stop', json={'reason': 'it_estop'})).status_code == 200

                    wait_end = time.monotonic() + 2.0
                    while time.monotonic() < wait_end:
                        if seen_counts and seen_counts[-1] == 0 and seen_stops >= 1 and seen_targets:
                            break
                        await asyncio.sleep(0.02)

        asyncio.run(_scenario())
        pub_stop.set()
        pub_thread.join(timeout=1.0)

        assert gw._client_count_pub is None
        assert 1 in seen_counts
        assert seen_counts[-1] == 0
        assert seen_stops >= 1
        assert seen_targets and seen_targets[-1] == pytest.approx([0.55, -0.15])
    finally:
        pub_stop.set()
        pub_thread.join(timeout=1.0)
        t0 = time.monotonic()
        server.should_exit = True
        srv_thread.join(timeout=3.0)
        shutdown_s = time.monotonic() - t0
        ext_stop.set()
        ext_thread.join(timeout=1.0)
        ext_exec.shutdown()
        ext_node.destroy_node()
        ext_ctx.try_shutdown()
        arbiter_stack.close()
        assert not srv_thread.is_alive()
        assert shutdown_s < 2.0


def test_ros_gateway_refreshes_stale_and_future_control_stamps():
    from web_host.bff.ros_gateway import RosGatewayThread

    gw = RosGatewayThread(enable_sim=False)
    fake_now = 1_796_000_000_000_000_000

    class _Clock:
        def now(self):
            return type('Time', (), {'nanoseconds': fake_now})()

    gw._node = type('Node', (), {'get_clock': lambda self: _Clock()})()

    # 过期 1000ms、来自未来 200ms、或 None 均刷新到本机时钟
    assert gw._fresh_control_stamp_ns(fake_now - 1_000_000_000) == fake_now
    assert gw._fresh_control_stamp_ns(fake_now + 200_000_000) == fake_now
    assert gw._fresh_control_stamp_ns(None) == fake_now

    # 100ms 内的合法时间戳保持原样
    recent = fake_now - 100_000_000
    assert gw._fresh_control_stamp_ns(recent) == recent

    # monotonic=True 时连续调用严格递增
    first = gw._fresh_control_stamp_ns(None, monotonic=True)
    second = gw._fresh_control_stamp_ns(None, monotonic=True)
    assert first == fake_now
    assert second == fake_now + 1


def test_bench_gravity_gain_forwards_effort_gain(tmp_path):
    gw = MockRosGateway()
    gw.start()
    calls = []

    def _fake_gain(payload):
        calls.append(('/bench/set_gravity_feedforward_gain', 'bench_msgs/srv/SetGravityFeedforwardGain', payload))
        return {'ok': True, 'error': '', 'status_json': '{}'}

    gw.register_service_handler('/bench/set_gravity_feedforward_gain', _fake_gain)
    app = create_app(ros_gateway=gw, web_root=tmp_path, motion_data_dir=tmp_path)
    with TestClient(app) as client:
        lease = client.post('/api/control/lease/acquire', json={'client_id': 'c1'}).json()
        res = client.post(
            '/api/bench/gravity/gain',
            json={'gain': 0.5},
            headers={'X-Client-Id': 'c1', 'X-Lease-Token': lease['token']},
        )
        assert res.status_code == 200
        assert res.json()['ok'] is True
    assert calls == [(
        '/bench/set_gravity_feedforward_gain',
        'bench_msgs/srv/SetGravityFeedforwardGain',
        {'effort_gain': 0.5},
    )]


def test_control_parameters_allows_gravity_controller(tmp_path):
    gw = MockRosGateway()
    gw.start()
    calls = []

    def _fake_params(payload):
        calls.append(('/host_control/gravity_controller/set_parameters_atomically', 'rcl_interfaces/srv/SetParametersAtomically', payload))
        return {'result': {'successful': True, 'reason': ''}}

    gw.register_service_handler('/host_control/gravity_controller/set_parameters_atomically', _fake_params)
    app = create_app(ros_gateway=gw, web_root=tmp_path, motion_data_dir=tmp_path)
    with TestClient(app) as client:
        lease = client.post('/api/control/lease/acquire', json={'client_id': 'c1'}).json()
        res = client.post(
            '/api/control/parameters',
            json={
                'node': '/host_control/gravity_controller',
                'parameters': [{'name': 'joint_effort_gains.waist_yaw', 'value': {'type': 3, 'double_value': 1.2}}],
            },
            headers={'X-Client-Id': 'c1', 'X-Lease-Token': lease['token']},
        )
        assert res.status_code == 200
        assert res.json()['ok'] is True
    assert calls == [(
        '/host_control/gravity_controller/set_parameters_atomically',
        'rcl_interfaces/srv/SetParametersAtomically',
        {'parameters': [{'name': 'joint_effort_gains.waist_yaw', 'value': {'type': 3, 'double_value': 1.2}}]},
    )]


def test_ros_gateway_publish_trajectory_preserves_nanoseconds():
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from web_host.bff.ros_gateway import RosGatewayThread

    gw = RosGatewayThread(enable_sim=False)
    published = []

    class _Pub:
        def publish(self, msg):
            published.append(msg)

    class _Clock:
        def now(self):
            return type('Time', (), {'nanoseconds': 1_796_000_000_000_000_000})()

    gw._node = type('Node', (), {'get_clock': lambda self: _Clock()})()
    gw._trajectory_pub = _Pub()
    gw._JointTrajectory = JointTrajectory
    gw._JointTrajectoryPoint = JointTrajectoryPoint

    assert gw.publish_trajectory(
        ['right_elbow_pitch'],
        [
            {'positions': [-0.1], 'time_from_start_ms': 2518, 'time_from_start_ns': 2_518_160_000},
            {'positions': [-0.2], 'time_from_start_ms': 2536},
        ],
    )
    assert len(published) == 1
    pts = published[0].points
    assert (pts[0].time_from_start.sec, pts[0].time_from_start.nanosec) == (2, 518_160_000)
    assert (pts[1].time_from_start.sec, pts[1].time_from_start.nanosec) == (2, 536_000_000)


def test_package_import_defers_service_dependencies_and_preserves_main(monkeypatch):
    import importlib.util
    import sys
    from types import ModuleType
    from unittest.mock import Mock

    source = Path(__file__).resolve().parents[1] / 'web_host' / '__init__.py'
    spec = importlib.util.spec_from_file_location('web_host', source)
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, 'rclpy', None)
    monkeypatch.setitem(sys.modules, 'web_host.bff.main', None)
    spec.loader.exec_module(module)

    bff_pkg = ModuleType('web_host.bff')
    bff_main = ModuleType('web_host.bff.main')
    bff_main.main = Mock(return_value=0)
    monkeypatch.setitem(sys.modules, 'web_host.bff', bff_pkg)
    monkeypatch.setitem(sys.modules, 'web_host.bff.main', bff_main)
    assert module.main(args=['--port', '8080']) == 0
    bff_main.main.assert_called_once_with(['--port', '8080'])


def test_root_redirects_to_workbench_and_retired_direct_can_is_404(tmp_path):
    web_root = tmp_path / 'web'
    (web_root / 'workbench').mkdir(parents=True)
    (web_root / 'workbench' / 'index.html').write_text('<html></html>', encoding='utf-8')
    app = create_app(
        ros_gateway=MockRosGateway(),
        web_root=web_root,
        motion_data_dir=tmp_path / 'data',
    )
    with TestClient(app) as client:
        r_root = client.get('/', follow_redirects=False)
        assert r_root.status_code == 302
        assert r_root.headers['location'] == '/workbench/'

        r_idx = client.get('/index.html?model=arm', follow_redirects=False)
        assert r_idx.status_code == 302
        assert r_idx.headers['location'] == '/workbench/?model=arm'

        r_retired_get = client.get('/api/device-can/heartbeat')
        assert r_retired_get.status_code == 404

        r_retired_post = client.post(
            '/api/device-can/heartbeat',
            json={'session': 'token'},
            headers={'Origin': 'http://testserver'},
        )
        assert r_retired_post.status_code in (404, 405)


def test_graceful_bff_server_ignores_repeat_sigint_and_does_not_reraise(tmp_path: Path):
    import signal
    from types import SimpleNamespace
    import uvicorn
    from web_host.bff.main import _GracefulBffServer

    shutdown_calls = 0

    def begin_shutdown() -> None:
        nonlocal shutdown_calls
        shutdown_calls += 1

    dummy_app = SimpleNamespace(state=SimpleNamespace(begin_shutdown=begin_shutdown))
    server = _GracefulBffServer(uvicorn.Config(dummy_app, host='127.0.0.1', port=0))
    prev_handler = signal.getsignal(signal.SIGINT)
    reraised = False
    try:
        with server.capture_signals():
            installed = signal.getsignal(signal.SIGINT)
            assert callable(installed)
            installed(signal.SIGINT, None)
            installed(signal.SIGINT, None)
            assert server.should_exit is True
            assert server.force_exit is False
            assert shutdown_calls == 1
    except KeyboardInterrupt:
        reraised = True
    assert reraised is False
    assert signal.getsignal(signal.SIGINT) is prev_handler


def test_ros_gateway_thread_starts_and_stops_cleanly_without_hijacking_sigint():
    import os
    import signal
    import pytest
    from web_host.bff.ros_gateway import RosGatewayThread

    prev_env = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '77'
    prev_handler = signal.getsignal(signal.SIGINT)
    gateway = RosGatewayThread(node_name='test_bff_sigint_safe', enable_sim=False)
    try:
        try:
            gateway.start()
        except Exception as exc:
            pytest.skip(f'rclpy unavailable in test environment: {exc}')
        assert signal.getsignal(signal.SIGINT) is prev_handler
    finally:
        gateway.stop()
        if prev_env is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = prev_env
    assert signal.getsignal(signal.SIGINT) is prev_handler


def test_catalog_model_transmissions_and_motor_params_endpoints(tmp_path: Path):
    cfg = tmp_path / 'models' / 'demo_robot' / 'config'
    cfg.mkdir(parents=True)
    (cfg / 'motor_driver.yaml').write_text(
        'motor_hardware:\n'
        '  transmissions_file: transmissions.yaml\n'
        '  motors:\n'
        '    m1:\n'
        '      id: 1\n'
        '      joint: waist_yaw\n'
        '      command: {kp: 30, kd: 1}\n',
        encoding='utf-8',
    )
    (cfg / 'transmissions.yaml').write_text(
        'transmissions:\n'
        '  direct_m1:\n'
        '    plugin: transmission_interface/SimpleTransmission\n'
        '    actuators: [m1]\n'
        '    joints: [waist_yaw]\n'
        '    actuator_reduction: [1]\n'
        '    joint_reduction: [1]\n',
        encoding='utf-8',
    )
    (cfg / 'motor_params.yaml').write_text(
        'schema_version: 1\n'
        'templates:\n'
        '  cerb_r48_101:\n'
        '    pos_min: -3.14\n'
        '    pos_max: 3.14\n'
        'motors:\n'
        '  - id: 1\n'
        '    joint: waist_yaw\n'
        '    template: cerb_r48_101\n'
        '    overrides: {pos_max: 2.5}\n',
        encoding='utf-8',
    )

    app = create_app(
        ros_gateway=MockRosGateway(),
        web_root=tmp_path / 'web',
        model_dir=str(tmp_path),
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
    )
    with TestClient(app) as client:
        r_tx = client.get('/api/model-transmissions', params={'model': 'demo_robot'})
        assert r_tx.status_code == 200
        tx_body = r_tx.json()
        assert tx_body['direct_joints'] == {'1': 'waist_yaw'}
        assert tx_body['policy_defaults'] == {'1': {'kp': 30.0, 'kd': 1.0}}

        r_tx_missing = client.get('/api/model-transmissions', params={'model': 'missing'})
        assert r_tx_missing.status_code == 404

        r_mp = client.get('/api/motor-params', params={'model': 'demo_robot'})
        assert r_mp.status_code == 200
        mp_body = r_mp.json()
        assert mp_body['schema_version'] == 1
        assert isinstance(mp_body['templates'], dict)
        assert isinstance(mp_body['motors'], list)
        assert len(mp_body['motors']) == 1
        assert mp_body['motors'][0]['id'] == 1
        assert mp_body['motors'][0]['joint'] == 'waist_yaw'
        assert mp_body['motors'][0]['pos_max'] == 2.5

        r_mp_missing = client.get('/api/motor-params', params={'model': 'missing'})
        assert r_mp_missing.status_code == 404


def test_update_only_policy_rechecks_stop_guard_at_gateway_dispatch(tmp_path):
    class RaceInjectingGateway(MockRosGateway):
        def __init__(self):
            super().__init__()
            self.inject_stop_before_send = False

        def call_service(
            self,
            service_name,
            service_type,
            request_dict,
            timeout_s=8.0,
            *,
            pre_send_guard=None,
        ):
            if self.inject_stop_before_send and service_name == '/motor/submit_policy':
                # Simulate stop advancing AFTER HTTP entry check and right BEFORE ROS dispatch
                self.inject_channel('telemetry:control', {'mode': 'stopping', 'stop_policy_request_id': 2})
                self.inject_channel('telemetry:motor_state', {
                    'stop_generation': 2,
                    'motors': [{'motor_id': 2, 'online': True, 'policy_enabled': False, 'unified_fault_code': 0}],
                })
            return super().call_service(
                service_name, service_type, request_dict, timeout_s,
                pre_send_guard=pre_send_guard,
            )

    gw = RaceInjectingGateway()
    gw.inject_channel('telemetry:control', {'mode': 'follow', 'stop_policy_request_id': 1})
    gw.inject_channel('telemetry:motor_state', {
        'stop_generation': 1,
        'motors': [{'motor_id': 2, 'online': True, 'policy_enabled': True, 'unified_fault_code': 0}],
    })
    gw.register_service_handler('/motor/submit_policy', lambda _req: {'accepted': True})

    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
    )
    with TestClient(app) as client:
        acq = client.post('/api/control/lease/acquire', json={'client_id': 'c1'}).json()
        headers = {'X-Client-Id': 'c1', 'X-Lease-Token': acq['token']}
        payload = {
            'session_id': 10,
            'source_time_ns': 1_000_000_000,
            'targets': [{'motor_id': 2, 'enabled': True, 'kp': 30.0, 'kd': 1.0, 'max_spring_torque_nm': 1.5}],
            'update_only': True,
            'expected_stop_generation': 1,
            'expected_stop_policy_id': 1,
        }
        # Normal live update succeeds
        r_ok = client.post('/api/motor/policy', json=payload, headers=headers)
        assert r_ok.status_code == 200 and r_ok.json()['result']['accepted'] is True
        policy_calls = [c for c in gw.service_calls if c.service == '/motor/submit_policy']
        assert len(policy_calls) == 1

        # Stop injected between HTTP entry and gateway dispatch MUST reject without forwarding
        gw.inject_stop_before_send = True
        r_race = client.post('/api/motor/policy', json=payload, headers=headers)
        assert r_race.status_code == 200 and r_race.json()['result']['accepted'] is False
        policy_calls = [c for c in gw.service_calls if c.service == '/motor/submit_policy']
        assert len(policy_calls) == 1
