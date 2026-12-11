"""Health, runtime configuration, and diagnostics endpoints."""
from __future__ import annotations

import time

from fastapi import APIRouter, Depends

from ..context import BffContext, get_ctx
from ..schemas import DiagnosticsSnapshot, HealthResponse, RuntimeConfig

router = APIRouter()


@router.get('/api/health', response_model=HealthResponse)
async def health() -> HealthResponse:
    return HealthResponse(status='ok')


@router.get('/api/runtime', response_model=RuntimeConfig)
async def get_runtime(ctx: BffContext = Depends(get_ctx)) -> RuntimeConfig:
    return RuntimeConfig(
        control_mode=ctx.control_mode,
        robot_model=ctx.robot_model,
        transport='bff',
        pin_required=bool(ctx.pin),
    )


@router.get('/api/diagnostics', response_model=DiagnosticsSnapshot)
async def diagnostics(ctx: BffContext = Depends(get_ctx)) -> DiagnosticsSnapshot:
    now = time.monotonic()
    cutoff = now - 1.0
    while ctx.tx_times and ctx.tx_times[0] < cutoff:
        ctx.tx_times.popleft()
    state = ctx.lease.snapshot()
    return DiagnosticsSnapshot(
        uptime_s=round(now - ctx.started_mono, 3),
        ros_connected=ctx.gateway.is_ready(),
        event_loop_lag_ms=ctx.metrics['event_loop_lag_ms'],
        ws_clients=ctx.hub.client_count,
        active_controllers=state.active_controllers,
        ws_broadcast_hz=float(len(ctx.tx_times)),
        topics=ctx.gateway.topic_health(),
    )
