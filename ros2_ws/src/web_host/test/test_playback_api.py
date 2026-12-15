"""Tests for BFF /api/playback/* proxy, error mapping, concurrency guards, and HTTP heartbeat."""
from __future__ import annotations

from fastapi.testclient import TestClient

from web_host.bff.app import create_app
from web_host.bff.ros_gateway import MockRosGateway


def test_playback_start_status_cancel_and_error_mapping(tmp_path):
    gw = MockRosGateway()
    gw.register_service_handler('/playback/list_actions', lambda req: {
        'ok': True,
        'model': req.get('model') or 'robot2',
        'actions': [{
            'name': '打招呼.bvh', 'kind': 'bvh', 'ready': True, 'cached': True,
            'target_count': 0, 'point_count': 0, 'duration_ms': 0, 'error': '',
        }],
        'error_message': '',
    })
    gw.register_service_handler('/playback/cancel', lambda req: {
        'accepted': True, 'run_id': req.get('run_id') or 'mock-run-1',
        'error_code': '', 'error_message': '',
    })

    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        robot_model='robot2',
        control_mode='bench',
    )
    with TestClient(app) as client:
        # Unowned start rejected with 403
        assert client.post('/api/playback/start', json={'action_name': '打招呼.bvh'}).status_code == 403

        # List actions is read-only (no lease needed)
        r_list = client.get('/api/playback/actions', params={'model': 'robot2'})
        assert r_list.status_code == 200
        assert r_list.json()['actions'][0]['name'] == '打招呼.bvh'

        # Acquire HTTP lease & verify HTTP heartbeat works
        acq = client.post('/api/control/lease/acquire', json={'client_id': 'ext-1', 'label': 'CLI'}).json()
        headers = {'X-Client-Id': 'ext-1', 'X-Lease-Token': acq['token']}
        hb = client.post('/api/control/lease/heartbeat', json={'client_id': 'ext-1', 'token': acq['token']})
        assert hb.status_code == 200 and hb.json()['ok'] is True

        # Start playback returns 202 and forces source='http' (never trusting client body)
        r_start = client.post('/api/playback/start', json={
            'action_name': '打招呼.bvh', 'speed': 1.2, 'loop': False, 'return_to_zero': True,
        }, headers=headers)
        assert r_start.status_code == 202
        assert r_start.json()['run_id'] == 'mock-run-1'
        assert gw.action_calls[-1]['source'] == 'http'
        assert gw.action_calls[-1]['client_id'] == 'ext-1'

        # Return to zero dispatches kind='return_to_zero'
        r_rz = client.post('/api/playback/return-to-zero', json={'regions': ['left_arm']}, headers=headers)
        assert r_rz.status_code == 202
        assert gw.action_calls[-1]['kind'] == 'return_to_zero'

        # Return to standard pose dispatches kind='return_to_standard'
        r_rs = client.post('/api/playback/return-to-standard', json={'regions': ['waist_hips', 'left_leg']}, headers=headers)
        assert r_rs.status_code == 202
        assert gw.action_calls[-1]['kind'] == 'return_to_standard'
        assert gw.action_calls[-1]['regions'] == ['waist_hips', 'left_leg']

        # Unprotected motors maps cleanly to 409 with unprotected_motor_ids
        gw.register_play_action_handler(lambda _g: {
            'kind': 'result',
            'result': {
                'ok': False,
                'error_code': 'unprotected_motors',
                'error_message': 'm1 无保护',
                'unprotected_motor_ids': [1, 3],
            },
        })
        r_unp = client.post('/api/playback/start', json={'action_name': '打招呼.bvh'}, headers=headers)
        assert r_unp.status_code == 409
        assert r_unp.json()['detail']['code'] == 'unprotected_motors'
        assert r_unp.json()['detail']['unprotected_motor_ids'] == [1, 3]

        # Mapping required maps to 422, not_found maps to 404
        gw.register_play_action_handler(lambda _g: {
            'kind': 'result',
            'result': {'ok': False, 'error_code': 'mapping_required', 'error_message': '未保存映射'},
        })
        assert client.post('/api/playback/start', json={'action_name': 'new.bvh'}, headers=headers).status_code == 422

        gw.register_play_action_handler(lambda _g: {
            'kind': 'result',
            'result': {'ok': False, 'error_code': 'not_found', 'error_message': '不存在'},
        })
        assert client.post('/api/playback/start', json={'action_name': 'missing.bvh'}, headers=headers).status_code == 404

        # Cancel playback is lease-free (same-origin only)
        r_cancel = client.post('/api/playback/cancel', json={'reason': 'web_cancel'})
        assert r_cancel.status_code == 200 and r_cancel.json()['accepted'] is True


def test_active_playback_blocks_concurrent_targets_and_protects_finite_ws_disconnect(tmp_path):
    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
    )
    with TestClient(app) as client:
        with client.websocket_connect('/ws?client_id=web-1') as ws:
            _ = ws.receive_json()
            acq = client.post('/api/control/lease/acquire', json={'client_id': 'web-1'}).json()
            headers = {'X-Client-Id': 'web-1', 'X-Lease-Token': acq['token']}

            # Inject active finite playback owned by web-1
            gw.inject_channel('telemetry:playback', {
                'run_id': 'r-1', 'phase': 'playing', 'loop': False, 'owner_id': 'web-1',
            })

            # Concurrent joint-target & trajectory writes are blocked with 409 playback_active (P1-1)
            r_jt = client.post(
                '/api/control/joint-target',
                json={'names': ['j1'], 'positions': [0.1]},
                headers=headers,
            )
            assert r_jt.status_code == 409 and r_jt.json()['detail']['code'] == 'playback_active'
            r_tr = client.post(
                '/api/control/trajectory',
                json={'joint_names': ['j1'], 'points': [{'positions': [0.1], 'time_from_start_ms': 100}]},
                headers=headers,
            )
            assert r_tr.status_code == 409 and r_tr.json()['detail']['code'] == 'playback_active'

            # WS joint_target also rejected with playback_active
            ws.send_json({
                'op': 'control:joint_target', 'token': acq['token'],
                'names': ['j1'], 'positions': [0.1],
            })
            err = None
            for _ in range(5):
                pkt = ws.receive_json()
                if pkt.get('op') == 'error':
                    err = pkt
                    break
            assert err is not None and err['code'] == 'playback_active'

            # GET /api/playback/status returns cached snapshot
            st = client.get('/api/playback/status').json()
            assert st['available'] is True and st['data']['run_id'] == 'r-1'

        # Exiting WS while finite playback is active MUST NOT release lease immediately
        assert client.get('/api/control/lease').json()['active_controllers'] == 1

        # If action_player dies (publisher_alive=False), stale active snapshot MUST NOT block manual writes (Codex #8)
        gw.playback_publisher_alive = False
        r_jt_after = client.post(
            '/api/control/joint-target',
            json={'names': ['j1'], 'positions': [0.2]},
            headers=headers,
        )
        assert r_jt_after.status_code == 200


def test_stale_heartbeat_cannot_resurrect_revoked_lease():
    """Regression test for Codex P0 #1: late epoch-1 heartbeat MUST NOT resurrect revoked token after epoch-2."""
    from web_host.bff.lease import RosLeaseProxy

    import time

    gw = MockRosGateway()
    proxy = RosLeaseProxy(gw)
    now_ms = int(time.time() * 1000)

    # Simulate acquire of c1 at epoch 1
    gw.register_service_handler('/control/lease/acquire', lambda req: {
        'ok': True, 'error_code': '', 'error_message': '', 'token': 'tok-1', 'preempted_previous': False,
        'lease': {
            'owner_id': 'c1', 'owner_label': 'C1', 'owner_source': 'http',
            'acquired_at_ms': now_ms, 'expires_at_ms': now_ms + 10_000,
            'active_controllers': 1, 'pin_required': False, 'epoch': 1,
        },
    })
    _st, tok1, _ = proxy.acquire('c1', 'C1', source='http')
    assert proxy.is_owner('c1', tok1) is True

    # Heartbeat RPC for c1 runs, but BEFORE it returns, epoch 2 (c2) arrives on /control/lease/state!
    def _delayed_stale_hb(_req):
        proxy.on_remote_state({
            'owner_id': 'c2', 'owner_label': 'C2', 'owner_source': 'ros',
            'acquired_at_ms': now_ms + 500, 'expires_at_ms': now_ms + 10_500,
            'active_controllers': 1, 'pin_required': False, 'epoch': 2,
        })
        return {
            'ok': True, 'error_code': '', 'error_message': '',
            'lease': {
                'owner_id': 'c1', 'owner_label': 'C1', 'owner_source': 'http',
                'acquired_at_ms': now_ms, 'expires_at_ms': now_ms + 11_000,
                'active_controllers': 1, 'pin_required': False, 'epoch': 1,
            },
        }

    gw.register_service_handler('/control/lease/heartbeat', _delayed_stale_hb)
    assert proxy.heartbeat('c1', tok1) is False
    assert proxy.is_owner('c1', tok1) is False
    assert proxy.snapshot().owner_id == 'c2'
    assert proxy.snapshot().epoch == 2


def test_same_epoch_out_of_order_heartbeat_and_transient_timeout_keep_lease_valid():
    """Out-of-order same-epoch topic state and transient RPC timeouts must NOT report revoked."""
    from web_host.bff.lease import RosLeaseProxy
    import time

    gw = MockRosGateway()
    proxy = RosLeaseProxy(gw)
    now_ms = int(time.time() * 1000)

    gw.register_service_handler('/control/lease/acquire', lambda req: {
        'ok': True, 'error_code': '', 'error_message': '', 'token': 'tok-1', 'preempted_previous': False,
        'lease': {
            'owner_id': 'c1', 'owner_label': 'C1', 'owner_source': 'web',
            'acquired_at_ms': now_ms, 'expires_at_ms': now_ms + 10_000,
            'active_controllers': 1, 'pin_required': False, 'epoch': 5,
        },
    })
    _st, tok1, _ = proxy.acquire('c1', 'C1', source='web')
    assert proxy.is_owner('c1', tok1) is True

    # 1) Same-epoch /control/lease/state with newer expires_at_ms arrives BEFORE older RPC reply returns
    def _out_of_order_same_epoch(_req):
        proxy.on_remote_state({
            'owner_id': 'c1', 'owner_label': 'C1', 'owner_source': 'web',
            'acquired_at_ms': now_ms, 'expires_at_ms': now_ms + 12_000,
            'active_controllers': 1, 'pin_required': False, 'epoch': 5,
        })
        return {
            'ok': True, 'error_code': '', 'error_message': '',
            'lease': {
                'owner_id': 'c1', 'owner_label': 'C1', 'owner_source': 'web',
                'acquired_at_ms': now_ms, 'expires_at_ms': now_ms + 11_000,
                'active_controllers': 1, 'pin_required': False, 'epoch': 5,
            },
        }

    gw.register_service_handler('/control/lease/heartbeat', _out_of_order_same_epoch)
    assert proxy.heartbeat_status('c1', tok1) == 'valid'
    assert proxy.heartbeat('c1', tok1) is True
    assert proxy.is_owner('c1', tok1) is True

    # 2) Transient ROS service timeout returns 'transient_error' (not 'revoked') and preserves cache
    def _timeout_hb(_req):
        raise TimeoutError('服务无响应: /control/lease/heartbeat')

    gw.register_service_handler('/control/lease/heartbeat', _timeout_hb)
    assert proxy.heartbeat_status('c1', tok1) == 'transient_error'
    assert proxy.is_owner('c1', tok1) is True

    # 3) Missing token returns 'no_token'
    assert proxy.heartbeat_status('c1', None) == 'no_token'

    # 4) Explicit arbiter rejection returns 'revoked'
    gw.register_service_handler('/control/lease/heartbeat', lambda _req: {
        'ok': False, 'error_code': 'lease_required', 'error_message': 'invalid',
        'lease': {
            'owner_id': '', 'owner_label': '', 'owner_source': '',
            'acquired_at_ms': 0, 'expires_at_ms': 0,
            'active_controllers': 0, 'pin_required': False, 'epoch': 5,
        },
    })
    assert proxy.heartbeat_status('c1', tok1) == 'revoked'
