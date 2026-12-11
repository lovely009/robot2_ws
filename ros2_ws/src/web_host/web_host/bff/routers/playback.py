"""Thin HTTP proxy endpoints for ROS 2 action_player (/api/playback/*)."""
from __future__ import annotations

import asyncio
import time
from typing import Any

from fastapi import APIRouter, Depends, Header, HTTPException, Query

from ..context import BffContext, get_ctx, same_origin_guard
from ..schemas import (
    PlaybackActionItem,
    PlaybackActionsResponse,
    PlaybackCancelRequest,
    PlaybackCancelResponse,
    PlaybackReturnToZeroRequest,
    PlaybackStartRequest,
    PlaybackStartResponse,
    PlaybackStatusResponse,
)

router = APIRouter()

ERROR_CODE_TO_HTTP: dict[str, int] = {
    'lease_required': 403,
    'busy': 409,
    'playback_active': 409,
    'unprotected_motors': 409,
    'not_enabled': 409,
    'not_ready': 409,
    'stopped': 409,
    'lease_lost': 409,
    'preempted_external': 409,
    'not_found': 404,
    'mapping_required': 422,
    'invalid_argument': 400,
}


def _raise_for_action_result(result: dict[str, Any]) -> None:
    code = str(result.get('error_code') or 'failed')
    msg = str(result.get('error_message') or '播放请求失败')
    status = ERROR_CODE_TO_HTTP.get(code, 500)
    detail: dict[str, Any] = {'code': code, 'error': msg}
    unprot = result.get('unprotected_motor_ids')
    if isinstance(unprot, list) and unprot:
        detail['unprotected_motor_ids'] = [int(i) for i in unprot]
    raise HTTPException(status_code=status, detail=detail)


async def _dispatch_play_goal(
    ctx: BffContext,
    goal: dict[str, Any],
) -> PlaybackStartResponse:
    try:
        outcome = await asyncio.to_thread(ctx.gateway.send_play_action, goal, initial_wait_s=2.5)
    except TimeoutError as exc:
        raise HTTPException(status_code=504, detail={'code': 'player_unavailable', 'error': str(exc)}) from exc
    except Exception as exc:
        raise HTTPException(status_code=502, detail={'code': 'player_error', 'error': str(exc)}) from exc

    kind = outcome.get('kind')
    if kind == 'result':
        res = outcome.get('result') or {}
        if not res.get('ok'):
            _raise_for_action_result(res)
        return PlaybackStartResponse(
            accepted=True,
            run_id=str(res.get('run_id') or ''),
            status={
                'run_id': str(res.get('run_id') or ''),
                'phase': str(res.get('final_phase') or 'done'),
                'rounds_completed': int(res.get('rounds_completed') or 0),
                'elapsed_ms': int(res.get('elapsed_ms') or 0),
            },
        )
    status = outcome.get('status') or {}
    return PlaybackStartResponse(
        accepted=True,
        run_id=str(status.get('run_id') or ''),
        status=status,
    )


@router.get('/api/playback/status', response_model=PlaybackStatusResponse)
async def get_playback_status(ctx: BffContext = Depends(get_ctx)) -> PlaybackStatusResponse:
    snap, _cnt, _hz = ctx.gateway.latest_channel('telemetry:playback')
    if snap is None:
        return PlaybackStatusResponse(available=False, age_ms=None, data=None)
    age_ms = round(max(0.0, (time.monotonic() - snap.received_mono) * 1000.0), 3)
    return PlaybackStatusResponse(available=True, age_ms=age_ms, data=snap.payload)


@router.get('/api/playback/actions', response_model=PlaybackActionsResponse)
async def get_playback_actions(
    model: str = Query(default=''),
    ctx: BffContext = Depends(get_ctx),
) -> PlaybackActionsResponse:
    res = await ctx.call_ros_service(
        '/playback/list_actions',
        'bench_msgs/srv/ListActions',
        {'model': model},
        timeout_s=6.0,
    )
    raw = res.result if isinstance(res.result, dict) else {}
    items = [
        PlaybackActionItem(
            name=str(a.get('name') or ''),
            kind=str(a.get('kind') or ''),
            ready=bool(a.get('ready', False)),
            cached=bool(a.get('cached', False)),
            target_count=int(a.get('target_count') or 0),
            point_count=int(a.get('point_count') or 0),
            duration_ms=int(a.get('duration_ms') or 0),
            error=str(a.get('error') or ''),
        )
        for a in (raw.get('actions') or [])
        if isinstance(a, dict)
    ]
    return PlaybackActionsResponse(
        ok=bool(raw.get('ok', True)),
        model=str(raw.get('model') or model),
        actions=items,
        error_message=str(raw.get('error_message') or ''),
    )


@router.post(
    '/api/playback/start',
    status_code=202,
    response_model=PlaybackStartResponse,
    dependencies=[same_origin_guard()],
)
async def start_playback(
    body: PlaybackStartRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> PlaybackStartResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    assert x_client_id and x_lease_token
    # Always hardcode source server-side; never trust client body (P0-5).
    source = 'web' if ctx.hub.has_client(x_client_id) else 'http'
    goal = {
        'kind': 'action',
        'action_name': body.action_name,
        'model': body.model or ctx.robot_model or '',
        'speed': float(body.speed),
        'loop': bool(body.loop),
        'return_to_zero': bool(body.return_to_zero),
        'regions': list(body.regions),
        'joint_names': [],
        'preempt': bool(body.preempt),
        'confirm_unprotected': bool(body.confirm_unprotected),
        'source': source,
        'client_id': x_client_id,
        'token': x_lease_token,
        'force_lease': False,
        'pin': '',
        'release_lease_on_finish': False,
    }
    return await _dispatch_play_goal(ctx, goal)


@router.post(
    '/api/playback/return-to-zero',
    status_code=202,
    response_model=PlaybackStartResponse,
    dependencies=[same_origin_guard()],
)
async def return_to_zero_playback(
    body: PlaybackReturnToZeroRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> PlaybackStartResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    assert x_client_id and x_lease_token
    source = 'web' if ctx.hub.has_client(x_client_id) else 'http'
    goal = {
        'kind': 'return_to_zero',
        'action_name': '',
        'model': body.model or ctx.robot_model or '',
        'speed': 1.0,
        'loop': False,
        'return_to_zero': False,
        'regions': list(body.regions),
        'joint_names': list(body.joint_names),
        'preempt': bool(body.preempt),
        'confirm_unprotected': bool(body.confirm_unprotected),
        'source': source,
        'client_id': x_client_id,
        'token': x_lease_token,
        'force_lease': False,
        'pin': '',
        'release_lease_on_finish': False,
    }
    return await _dispatch_play_goal(ctx, goal)


@router.post(
    '/api/playback/return-to-standard',
    status_code=202,
    response_model=PlaybackStartResponse,
    dependencies=[same_origin_guard()],
)
async def return_to_standard_playback(
    body: PlaybackReturnToZeroRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> PlaybackStartResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    assert x_client_id and x_lease_token
    source = 'web' if ctx.hub.has_client(x_client_id) else 'http'
    goal = {
        'kind': 'return_to_standard',
        'action_name': '',
        'model': body.model or ctx.robot_model or '',
        'speed': 1.0,
        'loop': False,
        'return_to_zero': False,
        'regions': list(body.regions),
        'joint_names': list(body.joint_names),
        'preempt': bool(body.preempt),
        'confirm_unprotected': bool(body.confirm_unprotected),
        'source': source,
        'client_id': x_client_id,
        'token': x_lease_token,
        'force_lease': False,
        'pin': '',
        'release_lease_on_finish': False,
    }
    return await _dispatch_play_goal(ctx, goal)


@router.post(
    '/api/playback/cancel',
    response_model=PlaybackCancelResponse,
    dependencies=[same_origin_guard()],
)
async def cancel_playback(
    body: PlaybackCancelRequest,
    ctx: BffContext = Depends(get_ctx),
) -> PlaybackCancelResponse:
    """Lease-free smooth cancel (enable-hold); same-origin guarded like /api/control/stop."""
    res = await ctx.call_ros_service(
        '/playback/cancel',
        'bench_msgs/srv/CancelPlayback',
        {'run_id': body.run_id, 'reason': body.reason},
        timeout_s=5.0,
    )
    raw = res.result if isinstance(res.result, dict) else {}
    return PlaybackCancelResponse(
        accepted=bool(raw.get('accepted', False)),
        run_id=str(raw.get('run_id') or ''),
        error_code=str(raw.get('error_code') or ''),
        error_message=str(raw.get('error_message') or ''),
    )
