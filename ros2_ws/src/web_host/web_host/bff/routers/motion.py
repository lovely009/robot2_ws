"""Motion retargeting and VDMocap import/live stream endpoints."""
from __future__ import annotations

import asyncio
from collections import deque
import json
import threading
from typing import Any, Callable

from fastapi import APIRouter, Depends, Header, HTTPException, Query
from fastapi.responses import Response, StreamingResponse

from ...actions import save_bvh_action
from ...models import enumerate_arm_models
from ...motion_catalog import source_statuses
from ...motion_playback import _load_trajectory
from ...vdmocap_import import ImportConflict, import_capture
from ...vdmocap_live import parse_live_endpoint
from ..context import BffContext, get_ctx, json_object_guard
from ..schemas import (
    MotionBvhUploadRequest,
    MotionBvhUploadResponse,
    MotionJobConvertRequest,
    MotionJobCreateRequest,
    MotionJobResponse,
    MotionLibraryResponse,
    MotionLibraryRetryRequest,
    MotionSourcesResponse,
    MotionSourcesStatusRequest,
    MotionSourcesStatusResponse,
    MotionTrajectoryResponse,
    VdmocapImportRequest,
    VdmocapImportResponse,
    VdmocapLiveRequest,
)

_MAX_IMPORT_BYTES = 24 * 1024 * 1024

router = APIRouter()


@router.get('/api/motion/sources', response_model=MotionSourcesResponse)
async def get_motion_sources(ctx: BffContext = Depends(get_ctx)) -> MotionSourcesResponse:
    return MotionSourcesResponse(sources=await asyncio.to_thread(ctx.motion_jobs.sources))


@router.get('/api/motion/library', response_model=MotionLibraryResponse)
async def get_motion_library(
    model: str = Query(default=''),
    ctx: BffContext = Depends(get_ctx),
) -> MotionLibraryResponse:
    snap = await asyncio.to_thread(ctx.motion_autoparser.snapshot, model or None)
    return MotionLibraryResponse(**snap)


@router.post(
    '/api/motion/library/upload',
    response_model=MotionBvhUploadResponse,
    dependencies=[json_object_guard(max_bytes=_MAX_IMPORT_BYTES, require_owner=True)],
)
async def upload_motion_bvh(
    body: MotionBvhUploadRequest,
    ctx: BffContext = Depends(get_ctx),
) -> MotionBvhUploadResponse:
    try:
        entry = await asyncio.to_thread(
            save_bvh_action,
            str(ctx.resolved_web_root),
            body.name,
            body.text,
            overwrite=body.overwrite,
        )
    except FileExistsError as exc:
        raise HTTPException(
            status_code=409,
            detail={'error': '同名 BVH 动作已存在；确认覆盖后重试', 'exists': True},
        ) from exc
    except ValueError as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc
    except OSError as exc:
        raise HTTPException(status_code=500, detail={'error': f'BVH 写入失败：{exc}'}) from exc
    ctx.motion_autoparser.enqueue_now(entry['name'])
    return MotionBvhUploadResponse(ok=True, action=entry)


@router.post(
    '/api/motion/library/retry',
    response_model=MotionLibraryResponse,
    dependencies=[json_object_guard(max_bytes=4096, require_owner=True)],
)
async def retry_motion_library(
    body: MotionLibraryRetryRequest,
    ctx: BffContext = Depends(get_ctx),
) -> MotionLibraryResponse:
    ctx.motion_autoparser.retry(body.name)
    snap = await asyncio.to_thread(ctx.motion_autoparser.snapshot)
    return MotionLibraryResponse(**snap)


@router.post(
    '/api/motion/sources/status',
    response_model=MotionSourcesStatusResponse,
    dependencies=[json_object_guard(max_bytes=_MAX_IMPORT_BYTES)],
)
async def post_motion_sources_status(
    body: MotionSourcesStatusRequest,
    ctx: BffContext = Depends(get_ctx),
) -> MotionSourcesStatusResponse:
    payload = body.model_dump(exclude_none=True)
    payload.pop('bvh_text', None)
    try:
        statuses = await asyncio.to_thread(source_statuses, ctx.motion_jobs, payload)
        return MotionSourcesStatusResponse(sources=statuses)
    except ImportError as exc:
        raise HTTPException(
            status_code=503,
            detail={'error': '转换组件未就绪，请构建 bvh_broadcaster 并加载 ROS 工作区环境'},
        ) from exc
    except Exception as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc


@router.post(
    '/api/motion/jobs',
    status_code=202,
    response_model=MotionJobResponse,
    dependencies=[json_object_guard(max_bytes=_MAX_IMPORT_BYTES, require_owner=True)],
)
async def create_motion_job(
    body: MotionJobCreateRequest,
    ctx: BffContext = Depends(get_ctx),
) -> MotionJobResponse:
    payload = body.model_dump(exclude_none=True)
    try:
        return MotionJobResponse(**await asyncio.to_thread(ctx.motion_jobs.create, payload))
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail={'error': str(exc)}) from exc
    except ImportError as exc:
        raise HTTPException(
            status_code=503,
            detail={'error': '转换组件未就绪，请构建 bvh_broadcaster 并加载 ROS 工作区环境'},
        ) from exc
    except Exception as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc


@router.post(
    '/api/motion/jobs/{job_id}/convert',
    status_code=202,
    response_model=MotionJobResponse,
    dependencies=[json_object_guard(max_bytes=_MAX_IMPORT_BYTES, require_owner=True)],
)
async def convert_motion_job(
    job_id: str,
    body: MotionJobConvertRequest,
    ctx: BffContext = Depends(get_ctx),
) -> MotionJobResponse:
    try:
        res = await asyncio.to_thread(
            ctx.motion_jobs.start,
            job_id,
            body.mapping,
            remember=bool(body.remember_mapping),
        )
        if body.remember_mapping:
            ctx.motion_autoparser.notify_template_saved()
        return MotionJobResponse(**res)
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail={'error': str(exc)}) from exc
    except Exception as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc


@router.get('/api/motion/jobs/{job_id}', response_model=MotionJobResponse)
async def get_motion_job(job_id: str, ctx: BffContext = Depends(get_ctx)) -> MotionJobResponse:
    try:
        return MotionJobResponse(**await asyncio.to_thread(ctx.motion_jobs.status, job_id))
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail={'error': str(exc)}) from exc
    except Exception as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc


@router.get('/api/motion/jobs/{job_id}/trajectory', response_model=MotionTrajectoryResponse)
async def get_motion_trajectory(
    job_id: str,
    ctx: BffContext = Depends(get_ctx),
) -> MotionTrajectoryResponse:
    try:
        raw = await asyncio.to_thread(ctx.motion_jobs.result, job_id, 'motion.npz')
        return MotionTrajectoryResponse(**await asyncio.to_thread(_load_trajectory, raw))
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail={'error': str(exc)}) from exc
    except Exception as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc


@router.get('/api/motion/jobs/{job_id}/{artifact}')
async def get_motion_artifact(
    job_id: str,
    artifact: str,
    ctx: BffContext = Depends(get_ctx),
) -> Response:
    try:
        body = await asyncio.to_thread(ctx.motion_jobs.result, job_id, artifact)
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail={'error': str(exc)}) from exc
    except Exception as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc
    content_types = {
        'motion.npz': 'application/octet-stream',
        'robot.urdf': 'application/xml; charset=utf-8',
    }
    headers: dict[str, str] = {}
    if artifact != 'preview.json':
        headers['Content-Disposition'] = f'attachment; filename="{artifact}"'
    return Response(
        content=body,
        media_type=content_types.get(artifact, 'application/json; charset=utf-8'),
        headers=headers,
    )


@router.post(
    '/api/motion/imports/vdmocap',
    response_model=VdmocapImportResponse,
    dependencies=[json_object_guard(max_bytes=_MAX_IMPORT_BYTES, require_owner=True)],
)
async def import_vdmocap(
    body: VdmocapImportRequest,
    ctx: BffContext = Depends(get_ctx),
) -> VdmocapImportResponse:
    payload = body.model_dump(exclude_none=True)
    try:
        res = await asyncio.to_thread(import_capture, ctx.motion_jobs, payload)
        ctx.motion_autoparser.notify_library_changed()
        return VdmocapImportResponse(**res)
    except (FileExistsError, ImportConflict) as exc:
        raise HTTPException(status_code=409, detail={'error': str(exc)}) from exc
    except (ValueError, TypeError) as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc
    except ImportError as exc:
        raise HTTPException(
            status_code=503,
            detail={'error': '动捕解算组件未就绪，请加载 ROS 工作区环境'},
        ) from exc
    except OSError as exc:
        raise HTTPException(status_code=500, detail={'error': str(exc)}) from exc


@router.post(
    '/api/motion/live/vdmocap',
    dependencies=[json_object_guard(max_bytes=4096)],
)
async def live_vdmocap(
    body: VdmocapLiveRequest,
    x_client_id: str | None = Header(default=None),
    x_lease_token: str | None = Header(default=None),
    ctx: BffContext = Depends(get_ctx),
):
    payload = body.model_dump(exclude_none=True)
    model = body.model
    if not isinstance(model, str) or model not in enumerate_arm_models(ctx.motion_jobs.models_root):
        raise HTTPException(status_code=400, detail={'error': '请选择模型库中的目标模型'})
    viewer = body.viewer
    if viewer is not None and (
        not isinstance(viewer, str)
        or len(viewer) != 32
        or any(c not in '0123456789abcdef' for c in viewer)
    ):
        raise HTTPException(status_code=400, detail={'error': '实时预览会话标识无效'})
    try:
        target_ip, target_port = parse_live_endpoint(payload, ctx.live_stream.ip, ctx.live_stream.port)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail={'error': str(exc)}) from exc
    is_owner = ctx.control_mode == 'bench' and ctx.lease.is_owner(x_client_id, x_lease_token)
    if not is_owner and (target_ip != ctx.live_stream.ip or target_port != ctx.live_stream.port):
        raise HTTPException(
            status_code=403,
            detail={'error': '未持有控制权时仅允许使用服务端默认动捕地址预览', 'code': 'lease_required'},
        )
    acquire_lock = threading.Lock()
    acquire_cancelled = False
    acquired_ev: list[threading.Event | None] = [None]

    def _acquire_guarded() -> threading.Event | None:
        ev = ctx.live_stream.acquire(viewer, preempt=is_owner)
        if ev is None:
            return None
        with acquire_lock:
            if acquire_cancelled:
                ev.set()
                ctx.live_stream.release(ev)
                return None
            acquired_ev[0] = ev
            return ev

    try:
        stop_ev = await asyncio.to_thread(_acquire_guarded)
    except BaseException:
        with acquire_lock:
            acquire_cancelled = True
            ev_done = acquired_ev[0]
            acquired_ev[0] = None
        if ev_done is not None:
            ev_done.set()
            ctx.live_stream.release(ev_done)
        raise
    if stop_ev is None:
        raise HTTPException(status_code=409, detail={'error': '实时接收端正在使用，请先停止原预览再重试'})

    loop = asyncio.get_running_loop()
    max_droppable = 64
    # Buffer entries: (droppable, is_frame, has_restart, payload_bytes_or_none)
    # Control items (scene, error, EOF None) are never dropped on slow consumers;
    # if a dropped frame carried restart=True, latch pending_restart and apply it
    # on DEQUEUE to the very first surviving frame delivered to the client.
    buf: deque[tuple[bool, bool, bool, bytes | None]] = deque()
    droppable_count = 0
    pending_restart = False
    ready_ev = asyncio.Event()

    def _enqueue(droppable: bool, is_frame: bool, has_restart: bool, item: bytes | None) -> None:
        nonlocal droppable_count, pending_restart
        if droppable:
            while droppable_count >= max_droppable:
                for idx, entry in enumerate(buf):
                    if entry[0]:
                        if entry[1] and entry[2]:
                            pending_restart = True
                        del buf[idx]
                        droppable_count -= 1
                        break
                else:
                    break
            droppable_count += 1
        buf.append((droppable, is_frame, has_restart, item))
        ready_ev.set()

    def _emit(message: dict[str, Any]) -> None:
        msg_type = message.get('type') if isinstance(message, dict) else None
        droppable = msg_type in ('frame', 'state')
        is_frame = msg_type == 'frame'
        has_restart = bool(message.get('restart')) if is_frame else False
        line = (
            json.dumps(message, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
            + '\n'
        ).encode('utf-8')
        try:
            loop.call_soon_threadsafe(_enqueue, droppable, is_frame, has_restart, line)
        except RuntimeError:
            pass

    def _worker() -> None:
        try:
            ctx.live_stream.run(model, ctx.motion_jobs, _emit, stop_ev, ip=target_ip, port=target_port)
        except Exception as exc:
            _emit({'type': 'error', 'message': str(exc) or '实时预览已中断'})
        finally:
            ctx.live_stream.release(stop_ev)
            try:
                loop.call_soon_threadsafe(_enqueue, False, False, False, None)
            except RuntimeError:
                pass

    try:
        worker_thread = threading.Thread(target=_worker, name='vdmocap_live_bff', daemon=True)
        worker_thread.start()
    except BaseException:
        stop_ev.set()
        ctx.live_stream.release(stop_ev)
        raise

    async def _gen():
        nonlocal droppable_count, pending_restart
        try:
            while True:
                while not buf:
                    ready_ev.clear()
                    await ready_ev.wait()
                droppable, is_frame, has_restart, chunk = buf.popleft()
                if droppable:
                    droppable_count -= 1
                if chunk is None:
                    break
                if is_frame and pending_restart:
                    if not has_restart:
                        try:
                            patched = json.loads(chunk.decode('utf-8'))
                            patched['restart'] = True
                            chunk = (
                                json.dumps(patched, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
                                + '\n'
                            ).encode('utf-8')
                        except Exception:
                            pass
                    pending_restart = False
                yield chunk
        finally:
            stop_ev.set()

    class _ManagedStreamResponse(StreamingResponse):
        def __init__(self, *args: Any, on_finish: Callable[[], None], **kwargs: Any) -> None:
            super().__init__(*args, **kwargs)
            self._on_finish = on_finish

        async def __call__(self, scope: Any, receive: Any, send: Any) -> None:
            try:
                await super().__call__(scope, receive, send)
            finally:
                self._on_finish()

    return _ManagedStreamResponse(
        _gen(),
        on_finish=stop_ev.set,
        media_type='application/x-ndjson; charset=utf-8',
        headers={
            'Cache-Control': 'no-store',
            'X-Content-Type-Options': 'nosniff',
            'X-Accel-Buffering': 'no',
        },
    )
