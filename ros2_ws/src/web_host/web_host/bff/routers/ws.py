"""Unified WebSocket (/ws) telemetry and control endpoint."""
from __future__ import annotations

import asyncio
import json
import time
import uuid

from fastapi import APIRouter, WebSocket, WebSocketDisconnect

from ..context import BffContext
from ..hub import dumps_strict, parse_ws_joint_target
from ..ros_gateway import CHANNEL_TOPICS
from ..security import same_origin

router = APIRouter()


@router.websocket('/ws')
async def ws_endpoint(
    ws: WebSocket,
    client_id: str | None = None,
    token: str | None = None,
) -> None:
    ctx: BffContext = ws.app.state.ctx
    origin = ws.headers.get('origin')
    if origin is not None and not same_origin(origin, ws.headers.get('host', '')):
        await ws.close(code=1008)
        return

    requested_cid = (client_id or '').strip()
    if not requested_cid:
        cid = uuid.uuid4().hex[:12]
    elif ctx.hub.has_client(requested_cid) and not ctx.lease.is_owner(requested_cid, token):
        cid = uuid.uuid4().hex[:12]
    else:
        cid = requested_cid
    await ws.accept()
    ctx.hub.add(cid, ws)
    state = ctx.lease.set_connected_clients(ctx.hub.client_count)
    await ws.send_text(json.dumps({
        'op': 'hello',
        'client_id': cid,
        'control_mode': ctx.control_mode,
        'lease': state.model_dump(),
        'neck_stop_epoch': getattr(ctx.gateway, 'neck_stop_epoch', 0),
        'neck_boot_id': getattr(ctx.gateway, 'neck_boot_id', ''),
    }))
    hb_task: asyncio.Task[None] | None = None

    async def _run_heartbeat(
        hb_token: str | None,
        client_ts_ms: object,
        hb_seq: object,
    ) -> None:
        status_fn = getattr(ctx.lease, 'heartbeat_status', None)
        if callable(status_fn):
            status = await asyncio.to_thread(status_fn, cid, hb_token)
        else:
            ok_fallback = await asyncio.to_thread(ctx.lease.heartbeat, cid, hb_token)
            status = 'valid' if ok_fallback else ('no_token' if not hb_token else 'revoked')
        pong: dict[str, object] = {
            'op': 'pong',
            'client_ts_ms': client_ts_ms,
            'server_ts_ms': int(time.time() * 1000),
            'lease_ok': status == 'valid',
            'lease_status': status,
        }
        if hb_seq is not None:
            pong['hb_seq'] = hb_seq
        try:
            await ws.send_text(json.dumps(pong))
        except Exception:
            pass

    try:
        while True:
            raw = await ws.receive_text()
            try:
                msg = json.loads(raw)
            except json.JSONDecodeError:
                await ws.send_text(json.dumps({'op': 'error', 'detail': 'invalid_json'}))
                continue
            if not isinstance(msg, dict):
                await ws.send_text(json.dumps({
                    'op': 'error',
                    'code': 'invalid_payload',
                    'detail': 'JSON message must be an object',
                }))
                continue
            op = msg.get('op')
            if op == 'subscribe':
                requested = [c for c in (msg.get('channels') or []) if isinstance(c, str)]
                active = ctx.hub.subscribe(cid, requested)
                await ws.send_text(json.dumps({'op': 'subscribed', 'channels': active}))
                now_mono = time.monotonic()
                for ch in requested:
                    if ch == 'motion:library':
                        snap_lib = await asyncio.to_thread(ctx.motion_autoparser.snapshot)
                        await ws.send_text(dumps_strict({
                            'channel': 'motion:library',
                            'server_ts_ms': int(time.time() * 1000),
                            'data': snap_lib,
                        }))
                        continue
                    if ch in CHANNEL_TOPICS and ch != 'telemetry:events':
                        snap, _cnt, rx_hz = ctx.gateway.latest_channel(ch)
                        if snap is not None:
                            await ws.send_text(dumps_strict({
                                'channel': ch,
                                'seq': snap.seq,
                                'server_ts_ms': int(time.time() * 1000),
                                'ros_stamp_ns': snap.ros_stamp_ns,
                                'source_hz': round(rx_hz, 2),
                                'age_ms': round(
                                    max(0.0, (now_mono - snap.received_mono) * 1000.0), 3,
                                ),
                                'data': snap.payload,
                            }))
            elif op == 'unsubscribe':
                active = ctx.hub.unsubscribe(cid, list(msg.get('channels') or []))
                await ws.send_text(json.dumps({'op': 'subscribed', 'channels': active}))
            elif op == 'heartbeat':
                if hb_task is None or hb_task.done():
                    hb_task = asyncio.create_task(
                        _run_heartbeat(msg.get('token'), msg.get('client_ts_ms'), msg.get('hb_seq')),
                    )
            elif op == 'ping':
                await ws.send_text(json.dumps({
                    'op': 'pong',
                    'client_ts_ms': msg.get('client_ts_ms'),
                    'server_ts_ms': int(time.time() * 1000),
                }))
            elif op == 'neck:stop':
                if ctx.control_mode != 'bench' or not ctx.lease.is_owner(cid, msg.get('token')):
                    await ws.send_text(json.dumps({
                        'op': 'error',
                        'code': 'lease_required',
                        'detail': '未持有控制权或页面只读',
                    }))
                    continue
                ctx.gateway.publish_neck_stop()
                epoch_payload = json.dumps({
                    'op': 'neck:stop_epoch',
                    'neck_stop_epoch': getattr(ctx.gateway, 'neck_stop_epoch', 0),
                    'neck_boot_id': getattr(ctx.gateway, 'neck_boot_id', ''),
                })
                await ws.send_text(epoch_payload)
                ctx.hub.schedule_broadcast('lease:state', epoch_payload)
            elif op in ('control:joint_target', 'neck:joint_target', 'sim:joint_target'):
                if ctx.control_mode != 'bench' or not ctx.lease.is_owner(cid, msg.get('token')):
                    await ws.send_text(json.dumps({
                        'op': 'error',
                        'code': 'lease_required',
                        'detail': '未持有控制权或页面只读',
                    }))
                    continue
                if op in ('control:joint_target', 'neck:joint_target') and ctx.is_playback_active():
                    await ws.send_text(json.dumps({
                        'op': 'error',
                        'code': 'playback_active',
                        'detail': '动作正在播放中，请先取消播放再发送关节目标',
                    }))
                    continue
                topic = {
                    'control:joint_target': '/control/joint_target',
                    'neck:joint_target': '/neck/joint_target',
                    'sim:joint_target': '/robot_sim/joint_position_target',
                }[op]
                try:
                    names, positions, velocities, efforts, stamp_ns, frame_id = (
                        parse_ws_joint_target(msg)
                    )
                    raw_epoch = msg.get('neck_epoch')
                    raw_boot = msg.get('neck_boot_id')
                    neck_epoch: int | None = None
                    neck_boot_id: str | None = None
                    if op == 'neck:joint_target':
                        if (
                            raw_epoch is None
                            or isinstance(raw_epoch, bool)
                            or not isinstance(raw_epoch, int)
                            or raw_epoch < 0
                        ):
                            raise ValueError('缺少有效的颈部停止代次 neck_epoch')
                        neck_epoch = int(raw_epoch)
                        if isinstance(raw_boot, str) and raw_boot:
                            neck_boot_id = raw_boot
                    ctx.gateway.publish_joint_target(
                        topic,
                        names,
                        positions,
                        velocities,
                        efforts,
                        stamp_ns,
                        frame_id,
                        neck_epoch=neck_epoch,
                        neck_boot_id=neck_boot_id,
                    )
                except (TypeError, ValueError) as exc:
                    await ws.send_text(json.dumps({
                        'op': 'error',
                        'code': 'invalid_payload',
                        'detail': str(exc),
                    }))
                    continue
    except WebSocketDisconnect:
        pass
    finally:
        if hb_task is not None and not hb_task.done():
            hb_task.cancel()
        removed = ctx.hub.remove(cid, ws)
        ctx.lease.set_connected_clients(ctx.hub.client_count)
        if removed:
            keep_finite = ctx.is_finite_playback_for_owner(cid)
            if not keep_finite and ctx.lease.cached_token_for(cid):
                try:
                    await asyncio.shield(
                        asyncio.to_thread(
                            ctx.lease.on_client_disconnected,
                            cid,
                            keep_for_finite_playback=False,
                        ),
                    )
                except asyncio.CancelledError:
                    pass
