"""Model catalog, motor parameters, transmissions, and action library endpoints."""
from __future__ import annotations

import asyncio

from fastapi import APIRouter, Depends, Header, HTTPException, Query
from fastapi.responses import Response

from ...actions import delete_action, list_actions, read_action, save_action
from ...models import enumerate_arm_models, model_motor_params, model_transmissions, motor_library
from ..context import BffContext, get_ctx, same_origin_guard
from ..schemas import (
    ActionDeleteResponse,
    ActionListResponse,
    ActionSaveRequest,
    ActionSaveResponse,
    ModelsResponse,
    ModelTransmissionsResponse,
    MotorParamsResponse,
    MotorSpecsResponse,
)

_MAX_ACTION_BYTES = 8 * 1024 * 1024

router = APIRouter()


@router.get('/api/models', response_model=ModelsResponse)
async def get_models(ctx: BffContext = Depends(get_ctx)) -> ModelsResponse:
    return ModelsResponse(models=await asyncio.to_thread(enumerate_arm_models, ctx.models_root))


@router.get('/api/motor-specs', response_model=MotorSpecsResponse)
async def get_motor_specs() -> MotorSpecsResponse:
    return MotorSpecsResponse(motor_types=await asyncio.to_thread(motor_library))


@router.get('/api/motor-params', response_model=MotorParamsResponse)
async def get_motor_params(
    model: str = Query(default=''),
    ctx: BffContext = Depends(get_ctx),
) -> MotorParamsResponse:
    try:
        data = await asyncio.to_thread(model_motor_params, model, ctx.models_root)
    except ValueError as exc:
        raise HTTPException(status_code=404, detail={'error': str(exc)}) from exc
    return MotorParamsResponse(**data)


@router.get('/api/model-transmissions', response_model=ModelTransmissionsResponse)
async def get_model_transmissions(
    model: str = Query(default=''),
    ctx: BffContext = Depends(get_ctx),
) -> ModelTransmissionsResponse:
    try:
        data = await asyncio.to_thread(model_transmissions, model, ctx.models_root)
    except ValueError as exc:
        raise HTTPException(status_code=404, detail={'error': str(exc)}) from exc
    return ModelTransmissionsResponse(**data)


@router.get('/api/actions', response_model=ActionListResponse)
async def get_actions(ctx: BffContext = Depends(get_ctx)) -> ActionListResponse:
    return ActionListResponse(actions=await asyncio.to_thread(list_actions, str(ctx.resolved_web_root)))


@router.get('/api/actions/{name:path}')
async def get_action(name: str, ctx: BffContext = Depends(get_ctx)) -> Response:
    try:
        text = await asyncio.to_thread(read_action, str(ctx.resolved_web_root), name)
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail={'error': '动作不存在'}) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc
    return Response(content=text, media_type='application/json; charset=utf-8')


@router.post(
    '/api/actions',
    response_model=ActionSaveResponse,
    dependencies=[same_origin_guard(max_bytes=_MAX_ACTION_BYTES)],
)
async def post_action(
    body: ActionSaveRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ActionSaveResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    try:
        entry = await asyncio.to_thread(
            save_action,
            str(ctx.resolved_web_root), body.name, body.text, overwrite=body.overwrite,
        )
    except FileExistsError as exc:
        raise HTTPException(
            status_code=409,
            detail={'error': '同名动作已存在；确认覆盖后重试', 'exists': True},
        ) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc
    except OSError as exc:
        raise HTTPException(status_code=500, detail={'error': f'动作库写入失败：{exc}'}) from exc
    ctx.motion_autoparser.notify_library_changed()
    return ActionSaveResponse(ok=True, action=entry)


@router.delete(
    '/api/actions/{name:path}',
    response_model=ActionDeleteResponse,
    dependencies=[same_origin_guard(require_json=False)],
)
async def remove_action(
    name: str,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
) -> ActionDeleteResponse:
    ctx.require_bench_owner(x_client_id, x_lease_token)
    if name.lower().endswith(('.bvh', '.bhv')):
        ctx.motion_autoparser.cancel_if_parsing(name)
    try:
        removed = await asyncio.to_thread(delete_action, str(ctx.resolved_web_root), name)
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail={'error': '动作不存在'}) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc
    except OSError as exc:
        raise HTTPException(status_code=500, detail={'error': f'动作库删除失败：{exc}'}) from exc
    ctx.motion_autoparser.notify_library_changed()
    return ActionDeleteResponse(ok=True, name=removed['name'], kind=removed['kind'])
