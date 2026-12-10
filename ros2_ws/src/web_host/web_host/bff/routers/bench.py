"""Motor service and bench_manager lifecycle endpoints."""
from __future__ import annotations

import asyncio
import logging
import time

from fastapi import APIRouter, Depends, Header, Query

from ...models import sync_motor_params_yaml
from ..context import BffContext, get_ctx, same_origin_guard
from ..schemas import (
    BenchActionRequest,
    BenchGravityGainRequest,
    BenchUnitLogRequest,
    ExecuteConfigRequest,
    NeckServiceRequest,
    NeckStateResponse,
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
    ns = body.source_time_ns
    header = {'stamp': {'sec': ns // 1_000_000_000, 'nanosec': ns % 1_000_000_000}, 'frame_id': ''}
    return await ctx.call_ros_service(
        '/motor/submit_policy',
        'firmware_msgs/srv/SubmitPolicy',
        {'header': header, 'session_id': body.session_id, 'targets': body.targets},
        timeout_s=8.0,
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
        target_model = (body.model or ctx.robot_model or 'full_body_robot').strip()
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


@router.get('/api/neck/state', response_model=NeckStateResponse)
async def get_neck_state(ctx: BffContext = Depends(get_ctx)) -> NeckStateResponse:
    snap, _rx_count, _rx_hz = ctx.gateway.latest_channel('telemetry:neck_state')
    if snap is None:
        return NeckStateResponse(available=False, age_ms=None, data=None)
    age_ms = round(max(0.0, (time.monotonic() - snap.received_mono) * 1000.0), 3)
    return NeckStateResponse(available=True, age_ms=age_ms, data=snap.payload)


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
