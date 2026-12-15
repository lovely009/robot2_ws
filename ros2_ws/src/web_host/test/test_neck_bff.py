"""Tests for BFF neck servo telemetry, service proxy, and model transmission metadata."""
from __future__ import annotations

from pathlib import Path

from fastapi.testclient import TestClient
import pytest

from web_host.bff.app import create_app
from web_host.bff.ros_gateway import MockRosGateway
from web_host.models import model_neck_config, model_transmissions, simulation_model_joints


def test_model_transmissions_pure_can_and_independent_neck_config(tmp_path: Path):
    full_can = model_transmissions('robot2')
    assert 'neck_motor_ids' not in full_can
    assert 'neck_servo_map' not in full_can
    assert len(full_can['groups']) > 0
    assert not any(g.get('name') == 'neck_rbf' for g in full_can['groups'])

    neck_cfg = model_neck_config('robot2')
    assert neck_cfg['available'] is True
    assert neck_cfg['joints'] == ['neck_yaw', 'neck_pitch', 'neck_roll']
    assert neck_cfg['servo_ids'] == list(range(1, 9))
    assert 'neck' in neck_cfg['coupled_limits']

    sim_joints = simulation_model_joints('robot2')
    assert isinstance(sim_joints, dict) and sim_joints
    assert sim_joints[1] == 'waist_yaw'
    assert all(isinstance(k, int) and k > 0 and isinstance(v, str) and v for k, v in sim_joints.items())

    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
    )
    origin_headers = {'Origin': 'http://testserver'}
    with TestClient(app) as client:
        r_cfg = client.get('/api/neck/config?model=robot2')
        assert r_cfg.status_code == 200
        assert r_cfg.json()['available'] is True
        assert r_cfg.json()['joints'] == ['neck_yaw', 'neck_pitch', 'neck_roll']

        # Joint target & stop require lease
        assert client.post(
            '/api/neck/joint-target',
            json={'names': ['neck_yaw'], 'positions': [0.1]},
            headers=origin_headers,
        ).status_code == 403
        assert client.post('/api/neck/stop', json={}, headers=origin_headers).status_code == 403

        acq = client.post('/api/control/lease/acquire', json={'client_id': 'neck-ui'}).json()
        owner_headers = {**origin_headers, 'X-Client-Id': 'neck-ui', 'X-Lease-Token': acq['token']}
        r_jt = client.post(
            '/api/neck/joint-target',
            json={'names': ['neck_yaw', 'neck_pitch'], 'positions': [0.1, -0.05]},
            headers=owner_headers,
        )
        assert r_jt.status_code == 200 and r_jt.json()['published'] is True
        assert gw.publishes[-1].topic == '/neck/joint_target'

        r_st = client.post('/api/neck/stop', json={}, headers=owner_headers)
        assert r_st.status_code == 200 and r_st.json()['published'] is True
        assert gw.publishes[-1].topic == '/neck/stop'


def test_neck_state_endpoint_and_ws_channel(tmp_path: Path):
    gw = MockRosGateway()
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
    )
    sample = {
        'session_id': 12,
        'sequence': 5,
        'startup_state': 1,
        'fault_axis': 0,
        'fault_code': 0,
        'fault_latched': False,
        'service_busy': False,
        'detected_mask': 0xFF,
        'online_mask': 0xFF,
        'checked_mask': 0xFF,
        'enabled_mask': 0xFF,
        'position_raw': [2048] * 8,
    }
    with TestClient(app) as client:
        r0 = client.get('/api/neck/state')
        assert r0.status_code == 200
        assert r0.json() == {'available': False, 'age_ms': None, 'data': None}

        gw.inject_channel('telemetry:neck_state', sample)

        r1 = client.get('/api/neck/state')
        assert r1.status_code == 200
        body = r1.json()
        assert body['available'] is True
        assert body['age_ms'] >= 0.0
        assert body['data'] == sample

        with client.websocket_connect('/ws?client_id=neck-viewer') as ws:
            _hello = ws.receive_json()
            ws.send_json({'op': 'subscribe', 'channels': ['telemetry:neck_state']})
            sub_ack = None
            neck_pkt = None
            for _ in range(6):
                pkt = ws.receive_json()
                if pkt.get('op') == 'lease:state':
                    continue
                if pkt.get('op') == 'subscribed' and sub_ack is None:
                    sub_ack = pkt
                elif pkt.get('channel') == 'telemetry:neck_state' and neck_pkt is None:
                    neck_pkt = pkt
                if sub_ack is not None and neck_pkt is not None:
                    break
            assert sub_ack is not None
            assert 'telemetry:neck_state' in sub_ack['channels']
            assert neck_pkt is not None
            assert neck_pkt['data'] == sample


def test_neck_service_endpoint_lease_gating_and_forwarding(tmp_path: Path):
    gw = MockRosGateway()
    gw.register_service_handler(
        '/neck/service',
        lambda req: {
            'status': 0,
            'startup_state': 1,
            'fault_axis': 0,
            'fault_code': 0,
            'enabled_mask': 0xFF if req['op'] == 1 else 0x00,
            'unconfirmed_mask': 0,
            'value': req['value'],
            'raw_value': req['raw_value'],
            'position_raw': 2048,
            'speed_raw': 0,
            'load_raw': 0,
            'voltage_0p1v': 120,
            'temperature_c': 32,
            'servo_error': 0,
            'reg_length': 0,
            'reg_data': [0] * 15,
        },
    )
    app = create_app(
        ros_gateway=gw,
        web_root=tmp_path / 'web',
        motion_data_dir=tmp_path / 'data',
        control_mode='bench',
    )
    origin_headers = {'Origin': 'http://testserver'}
    with TestClient(app) as client:
        # Read-only op (Ping op=10, OffsetGet op=5) allowed without lease
        r_ping = client.post(
            '/api/neck/service',
            json={'op': 10, 'servo_id': 1},
            headers=origin_headers,
        )
        assert r_ping.status_code == 200
        assert r_ping.json()['service'] == '/neck/service'
        assert r_ping.json()['result']['status'] == 0

        r_off = client.post(
            '/api/neck/service',
            json={'op': 5, 'servo_id': 2},
            headers=origin_headers,
        )
        assert r_off.status_code == 200

        # Mutating ops (Enable op=1, Calibrate op=8) require lease ownership
        for op_code in (1, 8):
            r_unowned = client.post(
                '/api/neck/service',
                json={'op': op_code, 'servo_id': 1, 'axis_mask': 0xFF},
                headers=origin_headers,
            )
            assert r_unowned.status_code == 403
            assert r_unowned.json()['detail']['code'] == 'lease_required'

        # Cross-origin requests rejected
        r_cross = client.post(
            '/api/neck/service',
            json={'op': 10, 'servo_id': 1},
            headers={'Origin': 'http://evil.example'},
        )
        assert r_cross.status_code == 403

        # Validation bounds check
        for bad_payload in (
            {'op': 0, 'servo_id': 1},
            {'op': 12, 'servo_id': 1},
            {'op': 10, 'servo_id': 9},
        ):
            assert client.post(
                '/api/neck/service',
                json=bad_payload,
                headers=origin_headers,
            ).status_code == 422

        # Acquire lease and send mutating call
        acq = client.post('/api/control/lease/acquire', json={'client_id': 'neck-ctrl'}).json()
        owner_headers = {
            **origin_headers,
            'X-Client-Id': 'neck-ctrl',
            'X-Lease-Token': acq['token'],
        }
        r_enable = client.post(
            '/api/neck/service',
            json={'session_id': 9, 'op': 1, 'axis_mask': 0xFF, 'timeout_s': 5.0},
            headers=owner_headers,
        )
        assert r_enable.status_code == 200
        assert r_enable.json()['result']['enabled_mask'] == 0xFF
        last_call = gw.service_calls[-1]
        assert last_call.service == '/neck/service'
        assert last_call.service_type == 'firmware_msgs/srv/NeckServoControl'
        assert last_call.request == {
            'session_id': 9,
            'op': 1,
            'servo_id': 0,
            'axis_mask': 0xFF,
            'mode': 0,
            'flags': 0,
            'value': 0,
            'raw_value': 0,
            'reg_address': 0,
            'reg_length': 0,
        }

        # Raw-space 8-axis neck centering requires lease ownership and publishes /neck/center_raw
        assert client.post('/api/neck/center-raw', json={}, headers=origin_headers).status_code == 403
        r_center = client.post('/api/neck/center-raw', json={}, headers=owner_headers)
        assert r_center.status_code == 200
        assert r_center.json()['published'] is True
        assert gw.publishes[-1].topic == '/neck/center_raw'
