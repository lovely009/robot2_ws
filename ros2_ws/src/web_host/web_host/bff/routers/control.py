"""Control lease, soft-stop, joint target, trajectory, and parameter endpoints."""
from __future__ import annotations

import time

from fastapi import APIRouter, Depends, Header, HTTPException

from ..context import BffContext, get_ctx, same_origin_guard
from ..lease import LeaseAuthError, LeaseConflictError
from ..schemas import (
    JointTargetRequest,
    LeaseAcquireRequest,
    LeaseAcquireResponse,
    LeaseReleaseRequest,
    LeaseState,
    NodeParametersRequest,
    PublishAck,
    ServiceCallResponse,
    StopRequest,
    StopResponse,
    TrajectoryRequest,
)

router = APIRouter()


@router.get('/api/control/lease', response_model=LeaseState)
async def get_lease(ctx: BffContext = Depends(get_ctx)) -> LeaseState:
    ctx.lease.expire_if_needed()
    return ctx.lease.snapshot()


@router.post(
    '/api/control/lease/acquire',
    response_model=LeaseAcquireResponse,
    dependencies=[same_origin_guard()],
)
async def acquire_lease(
    body: LeaseAcquireRequest,
    ctx: BffContext = Depends(get_ctx),
) -> LeaseAcquireResponse:
    ctx.require_bench_mode()
    try:
        state, token, preempted = ctx.lease.acquire(
            body.client_id, body.label, force=body.force, pin=body.pin,
        )
    except LeaseAuthError as exc:
        raise HTTPException(status_code=403, detail={'error': str(exc)}) from exc
    except LeaseConflictError as exc:
        raise HTTPException(
            status_code=409,
            detail={'error': str(exc), 'lease': exc.current.model_dump()},
        ) from exc
    return LeaseAcquireResponse(lease=state, token=token, preempted_previous=preempted)


@router.post(
    '/api/control/lease/release',
    response_model=LeaseState,
    dependencies=[same_origin_guard()],
)
async def release_lease(
    body: LeaseReleaseRequest,
    ctx: BffContext = Depends(get_ctx),
) -> LeaseState:
    try:
        return ctx.lease.release(body.client_id, body.token)
    except LeaseAuthError as exc:
        raise HTTPException(status_code=403, detail={'error': str(exc)}) from exc


@router.post(
    '/api/control/stop',
    response_model=StopResponse,
    dependencies=[same_origin_guard()],
)
async def trigger_stop(
    body: StopRequest,
    ctx: BffContext = Depends(get_ctx),
) -> StopResponse:
    published = ctx.gateway.publish_stop()
    return StopResponse(
        accepted=True,
        published=published,
        reason=body.reason,
        timestamp_ms=int(time.time() * 1000),
    )


@router.post(
    '/api/control/joint-target',
    response_model=PublishAck,
    dependencies=[same_origin_guard()],
)
async def publish_control_joint_target(
    body: JointTargetRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> PublishAck:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    ok = ctx.gateway.publish_joint_target(
        '/control/joint_target',
        body.names,
        body.positions,
        body.velocities,
        body.efforts,
        body.stamp_ns,
        body.frame_id,
    )
    return PublishAck(
        accepted=True,
        published=ok,
        topic='/control/joint_target',
        timestamp_ms=int(time.time() * 1000),
    )


@router.post(
    '/api/sim/joint-target',
    response_model=PublishAck,
    dependencies=[same_origin_guard()],
)
async def publish_sim_joint_target(
    body: JointTargetRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> PublishAck:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    ok = ctx.gateway.publish_joint_target(
        '/robot_sim/joint_position_target',
        body.names,
        body.positions,
        body.velocities,
        body.efforts,
        body.stamp_ns,
        body.frame_id,
    )
    return PublishAck(
        accepted=True,
        published=ok,
        topic='/robot_sim/joint_position_target',
        timestamp_ms=int(time.time() * 1000),
    )


@router.post(
    '/api/control/trajectory',
    response_model=PublishAck,
    dependencies=[same_origin_guard()],
)
async def publish_control_trajectory(
    body: TrajectoryRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> PublishAck:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    ok = ctx.gateway.publish_trajectory(
        body.joint_names,
        [pt.model_dump() for pt in body.points],
        body.stamp_ns,
        body.frame_id,
    )
    return PublishAck(
        accepted=True,
        published=ok,
        topic='/control/trajectory',
        timestamp_ms=int(time.time() * 1000),
    )


@router.post(
    '/api/control/parameters',
    response_model=ServiceCallResponse,
    dependencies=[same_origin_guard()],
)
async def set_node_parameters(
    body: NodeParametersRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ServiceCallResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    return await ctx.call_ros_service(
        f'{body.node}/set_parameters_atomically',
        'rcl_interfaces/srv/SetParametersAtomically',
        {'parameters': body.parameters},
    )
