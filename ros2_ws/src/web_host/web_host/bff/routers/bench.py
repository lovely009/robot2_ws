"""Motor service and bench_manager lifecycle endpoints."""
from __future__ import annotations

import asyncio
import json
import logging
import time

from fastapi import APIRouter, Depends, Header, HTTPException, Query

from ...models import model_neck_config, sync_motor_params_yaml
from ..context import BffContext, get_ctx, same_origin_guard
from ..schemas import (
    BenchActionRequest,
    BenchGravityGainRequest,
    BenchUnitLogRequest,
    ExecuteConfigRequest,
    NeckConfigResponse,
    NeckJointTargetRequest,
    NeckPublishResponse,
    NeckServiceRequest,
    NeckStateResponse,
    NeckStatusResponse,
    ServiceCallResponse,
    SubmitPolicyRequest,
)

router = APIRouter()
_NECK_READ_ONLY_OPS = frozenset({5, 9, 10, 11})


@router.get('/api/motor/device-info', response_model=ServiceCallResponse)
async def get_motor_device_info(
    motor_id: int = Query(default=0, ge=0),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.call_ros_service(
        '/motor/get_device_info',
        'firmware_msgs/srv/GetDeviceInfo',
        {'motor_id': motor_id},
        timeout_s=6.0,
    )


@router.post(
    '/api/motor/policy',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def submit_motor_policy(
    body: SubmitPolicyRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    pre_send_guard = None
    if body.update_only:
        def _validate_update_only() -> dict[str, Any] | None:
            last_stop = float(ctx.metrics.get('last_stop_mono', 0.0) or 0.0)
            if last_stop > 0.0 and (time.monotonic() - last_stop) < 1.0:
                return {'accepted': False, 'reason': '刚触发全局软停，拒绝自动更新电机策略'}
            ctrl_snap, _c1, _h1 = ctx.gateway.latest_channel('telemetry:control')
            ctrl_data = ctrl_snap.payload if (ctrl_snap is not None and isinstance(ctrl_snap.payload, dict)) else None
            if ctrl_data is not None:
                if str(ctrl_data.get('mode') or '') in ('stopping', 'stopped', 'error'):
                    return {'accepted': False, 'reason': '控制已停止，拒绝自动更新电机策略'}
                if (
                    body.expected_stop_policy_id is not None
                    and int(ctrl_data.get('stop_policy_request_id') or 0) != body.expected_stop_policy_id
                ):
                    return {'accepted': False, 'reason': '停止代数已变化，拒绝过期策略更新'}
            ms_snap, _c2, _h2 = ctx.gateway.latest_channel('telemetry:motor_state')
            ms_data = ms_snap.payload if (ms_snap is not None and isinstance(ms_snap.payload, dict)) else None
            if ms_data is None:
                return {'accepted': False, 'reason': '缺少 MCU 状态快照，拒绝自动更新电机策略'}
            if (
                body.expected_stop_generation is not None
                and int(ms_data.get('stop_generation') or 0) != body.expected_stop_generation
            ):
                return {'accepted': False, 'reason': 'MCU 软停代数已变化，拒绝过期策略更新'}
            by_id = {
                int(m.get('motor_id')): m
                for m in (ms_data.get('motors') or [])
                if isinstance(m, dict) and m.get('motor_id') is not None
            }
            for target in body.targets:
                if not target.get('enabled'):
                    continue
                mid = int(target.get('motor_id') or 0)
                mstate = by_id.get(mid)
                if (
                    not mstate
                    or not bool(mstate.get('online'))
                    or not bool(mstate.get('policy_enabled'))
                    or int(mstate.get('unified_fault_code') or 0) != 0
                ):
                    return {'accepted': False, 'reason': f'm{mid} 当前未使能或存在故障，拒绝自动参数更新'}
            return None

        early_reject = _validate_update_only()
        if early_reject is not None:
            return ServiceCallResponse(
                ok=True,
                service='/motor/submit_policy',
                result=early_reject,
            )
        pre_send_guard = _validate_update_only
    ns = body.source_time_ns
    header = {'stamp': {'sec': ns // 1_000_000_000, 'nanosec': ns % 1_000_000_000}, 'frame_id': ''}
    return await ctx.call_ros_service(
        '/motor/submit_policy',
        'firmware_msgs/srv/SubmitPolicy',
        {'header': header, 'session_id': body.session_id, 'targets': body.targets},
        timeout_s=8.0,
        pre_send_guard=pre_send_guard,
    )


@router.post(
    '/api/motor/config',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def execute_motor_config(
    body: ExecuteConfigRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    svc_resp = await ctx.call_ros_service(
        '/motor/execute_config',
        'firmware_msgs/srv/ExecuteConfig',
        {'request': body.request, 'timeout_ms': body.timeout_ms},
        timeout_s=(body.timeout_ms / 1000.0) + 2.0,
    )
    cfg_res = (
        svc_resp.result.get('result')
        if isinstance(svc_resp.result.get('result'), dict)
        else svc_resp.result
    )
    if (
        svc_resp.ok
        and isinstance(cfg_res, dict)
        and int(body.request.get('kind', -1)) == 0
        and int(cfg_res.get('status', -1)) == 1
        and int(cfg_res.get('failed_targets', -1)) == 0
    ):
        target_model = (body.model or ctx.robot_model or 'robot2').strip()
        try:
            await asyncio.to_thread(
                sync_motor_params_yaml,
                target_model,
                body.request.get('targets') or body.request.get('param_targets') or [],
                root=ctx.models_root,
            )
        except Exception as exc:
            logging.getLogger(__name__).warning('sync_motor_params_yaml failed: %s', exc)
    return svc_resp


@router.get('/api/bench/options', response_model=ServiceCallResponse)
async def get_bench_options(ctx: BffContext = Depends(get_ctx)) -> ServiceCallResponse:
    return await ctx.call_ros_service('/bench/options', 'bench_msgs/srv/GetBenchOptions', {})


@router.get('/api/bench/agent-status', response_model=ServiceCallResponse)
async def get_bench_agent_status(ctx: BffContext = Depends(get_ctx)) -> ServiceCallResponse:
    return await ctx.call_ros_service('/bench/agent_status', 'bench_msgs/srv/GetAgentStatus', {})


@router.post(
    '/api/bench/unit-log',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def get_bench_unit_log(
    body: BenchUnitLogRequest,
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.call_ros_service(
        '/bench/get_unit_log',
        'bench_msgs/srv/GetUnitLog',
        {'unit_name': body.unit, 'lines': body.lines},
    )


@router.post(
    '/api/bench/simulation/start',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_sim_start(
    body: BenchActionRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.bench_write('simulation_start', body.payload, x_client_id, x_lease_token)


@router.post(
    '/api/bench/simulation/stop',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_sim_stop(
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.bench_write('simulation_stop', {}, x_client_id, x_lease_token)


@router.post(
    '/api/bench/agent/start',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_agent_start(
    body: BenchActionRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.bench_write('agent_start', body.payload, x_client_id, x_lease_token)


@router.post(
    '/api/bench/agent/stop',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_agent_stop(
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.bench_write('agent_stop', {}, x_client_id, x_lease_token)


@router.post(
    '/api/bench/motor-backend/start',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_motor_backend_start(
    body: BenchActionRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.bench_write('motor_backend_start', body.payload, x_client_id, x_lease_token)


@router.post(
    '/api/bench/motor-backend/stop',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_motor_backend_stop(
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.bench_write('motor_backend_stop', {}, x_client_id, x_lease_token)


@router.post(
    '/api/bench/motor-backend/command',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_motor_backend_command(
    body: BenchActionRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.bench_write('motor_backend_command', body.payload, x_client_id, x_lease_token)


@router.post(
    '/api/bench/gravity/start',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_gravity_start(
    body: BenchActionRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.bench_write('gravity_start', body.payload, x_client_id, x_lease_token)


@router.post(
    '/api/bench/gravity/stop',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_gravity_stop(
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    return await ctx.bench_write('gravity_stop', {}, x_client_id, x_lease_token)


@router.post(
    '/api/bench/gravity/gain',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def bench_gravity_gain(
    body: BenchGravityGainRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    return await ctx.call_ros_service(
        '/bench/set_gravity_feedforward_gain',
        'bench_msgs/srv/SetGravityFeedforwardGain',
        {'effort_gain': body.gain},
    )


@router.get('/api/neck/config', response_model=NeckConfigResponse)
async def get_neck_config(
    model: str = Query(default='robot2', min_length=1, max_length=64),
    ctx: BffContext = Depends(get_ctx),
) -> NeckConfigResponse:
    try:
        data = await asyncio.to_thread(model_neck_config, model, ctx.models_root)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    return NeckConfigResponse(**data)


@router.get('/api/neck/state', response_model=NeckStateResponse)
async def get_neck_state(ctx: BffContext = Depends(get_ctx)) -> NeckStateResponse:
    snap, _rx_count, _rx_hz = ctx.gateway.latest_channel('telemetry:neck_state')
    if snap is None:
        return NeckStateResponse(available=False, age_ms=None, data=None)
    age_ms = round(max(0.0, (time.monotonic() - snap.received_mono) * 1000.0), 3)
    return NeckStateResponse(available=True, age_ms=age_ms, data=snap.payload)


@router.get('/api/neck/status', response_model=NeckStatusResponse)
async def get_neck_status(ctx: BffContext = Depends(get_ctx)) -> NeckStatusResponse:
    snap, _rx_count, _rx_hz = ctx.gateway.latest_channel('telemetry:neck_status')
    if snap is None:
        return NeckStatusResponse(available=False, age_ms=None, data=None)
    age_ms = round(max(0.0, (time.monotonic() - snap.received_mono) * 1000.0), 3)
    return NeckStatusResponse(available=True, age_ms=age_ms, data=snap.payload)


@router.post(
    '/api/neck/joint-target',
    response_model=NeckPublishResponse,
    dependencies=[same_origin_guard()],
)
async def publish_neck_joint_target(
    body: NeckJointTargetRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> NeckPublishResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    if ctx.is_playback_active():
        raise HTTPException(status_code=409, detail='动作正在播放中，请先取消播放再发送颈部目标')
    if len(body.names) != len(body.positions):
        raise HTTPException(status_code=400, detail='names 与 positions 长度不一致')
    try:
        published = ctx.gateway.publish_joint_target(
            '/neck/joint_target',
            body.names,
            body.positions,
            [0.0] * len(body.names),
            [0.0] * len(body.names),
            None,
            body.frame_id,
        )
    except (TypeError, ValueError) as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    return NeckPublishResponse(ok=published, published=published)


@router.post(
    '/api/neck/stop',
    response_model=NeckPublishResponse,
    dependencies=[same_origin_guard()],
)
async def publish_neck_stop(
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> NeckPublishResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    published = ctx.gateway.publish_neck_stop()
    ctx.hub.schedule_broadcast(
        'lease:state',
        json.dumps({
            'op': 'neck:stop_epoch',
            'neck_stop_epoch': getattr(ctx.gateway, 'neck_stop_epoch', 0),
        }),
    )
    return NeckPublishResponse(ok=published, published=published)


@router.post(
    '/api/neck/center-raw',
    response_model=NeckPublishResponse,
    dependencies=[same_origin_guard()],
)
async def publish_neck_center_raw(
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> NeckPublishResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    if ctx.is_playback_active():
        raise HTTPException(status_code=409, detail='动作正在播放中，请先取消播放再执行颈部 8 轴回中')
    published = ctx.gateway.publish_neck_center_raw()
    return NeckPublishResponse(ok=published, published=published)


@router.post(
    '/api/neck/service',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def call_neck_service(
    body: NeckServiceRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    if body.op not in _NECK_READ_ONLY_OPS:
        ctx.require_bench_owner(x_client_id, x_lease_token)
    return await ctx.call_ros_service(
        '/neck/service',
        'firmware_msgs/srv/NeckServoControl',
        {
            'session_id': body.session_id,
            'op': body.op,
            'servo_id': body.servo_id,
            'axis_mask': body.axis_mask,
            'mode': body.mode,
            'flags': body.flags,
            'value': body.value,
            'raw_value': body.raw_value,
            'reg_address': body.reg_address,
            'reg_length': body.reg_length,
        },
        timeout_s=body.timeout_s,
    )
