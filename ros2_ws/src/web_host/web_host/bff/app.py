"""Single-port FastAPI + rclpy BFF application."""
from __future__ import annotations

import asyncio
import collections
from contextlib import asynccontextmanager
import json
import os
from pathlib import Path
import re
import time
from typing import Literal

from fastapi import FastAPI, HTTPException, Request
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.responses import FileResponse, RedirectResponse

from ..actions import bvh_directory
from ..motion import MotionJobs
from ..motion_autoparser import MotionAutoParser
from ..vdmocap_live import LiveStream
from ..vdmocap_record import DEFAULT_SDK_DIR
from .context import BffContext
from .hub import ConnectionHub, dumps_strict
from .lease import RosLeaseProxy
from .ros_gateway import MockRosGateway, RosGatewayProtocol, RosGatewayThread
from .routers import (
    bench_router,
    catalog_router,
    control_router,
    health_router,
    motion_router,
    playback_router,
    ws_router,
)
from .schemas import LeaseState

_HASHED_ASSET_RE = re.compile(r'^/workbench/assets/.+-[0-9a-zA-Z_-]{8,}\.(?:js|mjs|css)$')
_NO_STORE_SUFFIXES = ('.html', '.js', '.mjs', '.css', '.json')

_STATE_CHANNELS = (
    'telemetry:control',
    'telemetry:transmission',
    'telemetry:bench',
    'telemetry:sim_position',
    'telemetry:playback',
    'telemetry:joints',
    'telemetry:imu',
    'telemetry:imu_temp',
    'telemetry:motor_motion',
    'telemetry:motor_state',
    'telemetry:neck_state',
    'telemetry:neck_status',
)

__all__ = ['ConnectionHub', 'MockRosGateway', 'create_app']


def _resolve_under(root: Path, rel_path: str) -> Path | None:
    if '\x00' in rel_path or '\\' in rel_path:
        return None
    parts = [p for p in rel_path.split('/') if p and p != '.']
    if any(p == '..' for p in parts):
        return None
    root_abs = os.path.abspath(str(root))
    candidate = os.path.abspath(os.path.join(root_abs, *parts))
    if candidate != root_abs and not candidate.startswith(root_abs + os.sep):
        return None
    return Path(candidate)


def create_app(
    *,
    ros_gateway: RosGatewayProtocol | None = None,
    web_root: str | Path | None = None,
    model_dir: str | Path | None = None,
    model_url_prefix: str = '/robot_sim',
    motion_data_dir: str | Path | None = None,
    motion_jobs: MotionJobs | None = None,
    motion_autoparser: MotionAutoParser | None = None,
    enable_motion_autoparser: bool | None = None,
    vdmocap_sdk_dir: str | Path | None = None,
    vdmocap_ip: str = '192.168.1.9',
    vdmocap_port: int = 7000,
    control_mode: Literal['bench', 'readonly'] = 'bench',
    robot_model: str = '',
    lease_ttl_s: float | None = None,
    pin: str | None = None,
    broadcast_hz: float = 30.0,
) -> FastAPI:
    """Create the production single-port FastAPI + rclpy BFF application."""
    if control_mode not in ('bench', 'readonly'):
        raise ValueError('control_mode must be bench or readonly')

    pkg_root = Path(os.path.abspath(str(Path(__file__)))).parents[2]
    resolved_web_root = Path(os.path.abspath(str(web_root))) if web_root else (pkg_root / 'web')
    resolved_web_root.mkdir(parents=True, exist_ok=True)

    resolved_model_dir: Path | None = None
    models_root: str | None = None
    if model_dir and Path(model_dir).is_dir():
        resolved_model_dir = Path(os.path.abspath(str(model_dir)))
        models_subdir = resolved_model_dir / 'models'
        if models_subdir.is_dir():
            models_root = str(models_subdir)
    prefix = model_url_prefix.rstrip('/') if resolved_model_dir else ''

    data_root = (
        Path(motion_data_dir)
        if motion_data_dir
        else Path(os.environ.get('XDG_DATA_HOME', Path.home() / '.local/share')) / 'robot2'
    )
    owns_motion_jobs = motion_jobs is None
    if motion_jobs is None:
        motion_jobs = MotionJobs(
            actions_dir=bvh_directory(str(resolved_web_root)),
            profiles_dir=data_root / 'motion_mappings',
            templates_dir=data_root / 'motion_templates',
            models_root=models_root,
            cache_dir=data_root / 'motion_results',
        )
    live_stream = LiveStream(
        Path(vdmocap_sdk_dir) if vdmocap_sdk_dir else Path(DEFAULT_SDK_DIR),
        vdmocap_ip,
        int(vdmocap_port),
    )

    gateway: RosGatewayProtocol = ros_gateway if ros_gateway is not None else RosGatewayThread()
    if isinstance(gateway, MockRosGateway):
        gateway.configure_mock_arbiter(ttl_s=10.0 if lease_ttl_s is None else lease_ttl_s, pin=pin)
    hub = ConnectionHub()
    started_mono = time.monotonic()
    metrics: dict[str, float] = {'event_loop_lag_ms': 0.0}
    tx_times: collections.deque[float] = collections.deque()

    def _on_lease_state_changed(state: LeaseState) -> None:
        payload = json.dumps({'op': 'lease:state', 'lease': state.model_dump()})
        hub.schedule_broadcast('lease:state', payload)

    lease = RosLeaseProxy(
        gateway,
        ttl_s=lease_ttl_s,
        pin=pin,
        on_state_changed=_on_lease_state_changed,
    )
    gateway.set_lease_state_callback(lease.on_remote_state)
    if hasattr(gateway, 'set_neck_stop_epoch_callback'):
        gateway.set_neck_stop_epoch_callback(
            lambda ep, boot_id='': hub.schedule_broadcast(
                'lease:state',
                json.dumps({
                    'op': 'neck:stop_epoch',
                    'neck_stop_epoch': int(ep),
                    'neck_boot_id': str(boot_id or ''),
                }),
            )
        )

    owns_autoparser = motion_autoparser is None
    autoparser_enabled = (
        (control_mode == 'bench')
        if enable_motion_autoparser is None
        else (bool(enable_motion_autoparser) and control_mode == 'bench')
    )
    ctx_holder: list[BffContext] = []

    def _autoparser_busy_reason() -> str:
        if ctx_holder and ctx_holder[0].is_playback_active():
            return 'playback_active'
        if live_stream.is_active():
            return 'live_stream'
        has_running = getattr(motion_jobs, 'has_running_job', None)
        if callable(has_running) and has_running():
            return 'manual_job'
        return ''

    def _on_motion_library_changed(snap: dict) -> None:
        frame = dumps_strict({
            'channel': 'motion:library',
            'server_ts_ms': int(time.time() * 1000),
            'data': snap,
        })
        hub.schedule_broadcast('motion:library', frame)

    if motion_autoparser is None:
        jobs_cache = getattr(motion_jobs, 'cache', None)
        has_full_jobs = hasattr(motion_jobs, 'actions_dir')
        motion_autoparser = MotionAutoParser(
            actions_dir=getattr(motion_jobs, 'actions_dir', bvh_directory(str(resolved_web_root))),
            profiles_dir=getattr(motion_jobs, 'profiles_dir', data_root / 'motion_mappings'),
            templates_dir=getattr(motion_jobs, 'templates_dir', data_root / 'motion_templates'),
            models_root=getattr(motion_jobs, 'models_root', models_root),
            cache_dir=jobs_cache.directory if jobs_cache is not None else (data_root / 'motion_results'),
            enabled=autoparser_enabled and (owns_motion_jobs or has_full_jobs),
            get_target_model=lambda: robot_model,
            is_busy=_autoparser_busy_reason,
            on_change=_on_motion_library_changed,
        )
    if owns_motion_jobs and getattr(motion_jobs, 'on_job_done', None) is None:
        motion_jobs.on_job_done = lambda _st: motion_autoparser.notify_library_changed()

    ctx = BffContext(
        gateway=gateway,
        lease=lease,
        hub=hub,
        motion_jobs=motion_jobs,
        motion_autoparser=motion_autoparser,
        live_stream=live_stream,
        control_mode=control_mode,
        robot_model=robot_model,
        resolved_web_root=resolved_web_root,
        resolved_model_dir=resolved_model_dir,
        models_root=models_root,
        prefix=prefix,
        pin=pin,
        started_mono=started_mono,
        metrics=metrics,
        tx_times=tx_times,
    )
    ctx_holder.append(ctx)

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        hub.bind_loop(asyncio.get_running_loop())
        gateway.start()
        motion_autoparser.start()

        async def _watchdog() -> None:
            interval = 0.1
            next_tick = time.monotonic() + interval
            while True:
                await asyncio.sleep(max(0.0, next_tick - time.monotonic()))
                now = time.monotonic()
                lag_ms = max(0.0, (now - next_tick) * 1000.0)
                metrics['event_loop_lag_ms'] = round(
                    0.8 * metrics['event_loop_lag_ms'] + 0.2 * lag_ms, 3,
                )
                next_tick = now + interval
                lease.expire_if_needed()

        async def _telemetry_loop() -> None:
            interval = 1.0 / max(1.0, float(broadcast_hz))
            channel_min_period = {
                'telemetry:motor_motion': 1.0 / 15.0,
                'telemetry:motor_state': 1.0 / 5.0,
                'telemetry:imu': 1.0 / 15.0,
            }
            last_seq: dict[str, int] = {}
            last_emit_mono: dict[str, float] = {}
            last_event_seq = 0
            next_tick = time.monotonic() + interval
            while True:
                now_sleep = next_tick - time.monotonic()
                if now_sleep > 0.0:
                    await asyncio.sleep(now_sleep)
                now_mono = time.monotonic()
                next_tick = max(now_mono, next_tick + interval)
                sent_any = False

                for ch in _STATE_CHANNELS:
                    if not hub.has_subscribers(ch):
                        continue
                    min_period = channel_min_period.get(ch, 0.0)
                    if min_period > 0.0 and (now_mono - last_emit_mono.get(ch, 0.0)) < min_period:
                        continue
                    snap, _rx_count, rx_hz = gateway.latest_channel(ch)
                    if snap is None or snap.seq == last_seq.get(ch):
                        continue
                    frame = dumps_strict({
                        'channel': ch,
                        'seq': snap.seq,
                        'server_ts_ms': int(time.time() * 1000),
                        'ros_stamp_ns': snap.ros_stamp_ns,
                        'source_hz': round(rx_hz, 2),
                        'age_ms': round(max(0.0, (now_mono - snap.received_mono) * 1000.0), 3),
                        'data': snap.payload,
                    })
                    if await hub.broadcast_text(ch, frame) > 0:
                        sent_any = True
                    last_seq[ch] = snap.seq
                    last_emit_mono[ch] = now_mono

                if hub.has_subscribers('telemetry:events'):
                    events = gateway.events_since(last_event_seq)
                    for item in events:
                        pkt = dumps_strict({
                            'channel': 'telemetry:events',
                            'seq': item.seq,
                            'server_ts_ms': int(time.time() * 1000),
                            'data': item.payload,
                        })
                        if await hub.broadcast_text('telemetry:events', pkt) > 0:
                            sent_any = True
                        last_event_seq = item.seq

                if sent_any:
                    tx_times.append(now_mono)
                    cutoff = now_mono - 1.0
                    while tx_times and tx_times[0] < cutoff:
                        tx_times.popleft()

        watchdog_task = asyncio.create_task(_watchdog())
        telemetry_task = asyncio.create_task(_telemetry_loop())
        try:
            yield
        finally:
            watchdog_task.cancel()
            telemetry_task.cancel()
            await asyncio.gather(watchdog_task, telemetry_task, return_exceptions=True)
            await hub.close_all()
            if owns_autoparser:
                await asyncio.to_thread(motion_autoparser.close)
            await asyncio.to_thread(live_stream.close)
            if owns_motion_jobs:
                await asyncio.to_thread(motion_jobs.close)
            await asyncio.to_thread(gateway.stop)

    shutdown_started = False

    def begin_shutdown() -> None:
        nonlocal shutdown_started
        if shutdown_started:
            return
        shutdown_started = True
        try:
            motion_autoparser.close()
        except Exception:
            pass
        try:
            live_stream.request_stop()
        except Exception:
            pass
        hub.schedule_close_all()

    app = FastAPI(title='Robot Workbench BFF', version='1.0.0', lifespan=lifespan)
    app.add_middleware(GZipMiddleware, minimum_size=512)
    app.state.ctx = ctx
    app.state.lease = lease
    app.state.gateway = gateway
    app.state.hub = hub
    app.state.begin_shutdown = begin_shutdown

    @app.middleware('http')
    async def cache_control_middleware(request: Request, call_next):
        response = await call_next(request)
        if 'cache-control' not in response.headers:
            path_lower = request.url.path.lower()
            if _HASHED_ASSET_RE.match(path_lower):
                response.headers['Cache-Control'] = 'public, max-age=31536000, immutable'
            elif (
                path_lower == '/'
                or path_lower.endswith('/')
                or path_lower.startswith('/api/')
                or path_lower.endswith(_NO_STORE_SUFFIXES)
            ):
                response.headers['Cache-Control'] = 'no-store'
            else:
                response.headers['Cache-Control'] = 'no-cache'
        return response

    app.include_router(health_router)
    app.include_router(control_router)
    app.include_router(bench_router)
    app.include_router(catalog_router)
    app.include_router(motion_router)
    app.include_router(playback_router)
    app.include_router(ws_router)

    # --- Static Files & Model Assets (keep last) ---

    if prefix and resolved_model_dir is not None:
        async def serve_model_asset(file_path: str):
            target = _resolve_under(resolved_model_dir, file_path)
            if target is None or not target.is_file():
                raise HTTPException(status_code=404, detail='Not Found')
            if target.suffix.lower() in ('.stl', '.dae'):
                return FileResponse(
                    target,
                    headers={
                        'Cache-Control': 'public, max-age=0, must-revalidate',
                        'Content-Encoding': 'identity',
                    },
                )
            return FileResponse(target)

        for mount_prefix in dict.fromkeys(
            p for p in (prefix, '/robot_sim', '/robot_description') if p
        ):
            app.add_api_route(
                mount_prefix + '/{file_path:path}',
                serve_model_asset,
                methods=['GET'],
                include_in_schema=False,
            )

    @app.get('/', include_in_schema=False)
    @app.get('/index.html', include_in_schema=False)
    async def root_redirect(request: Request):
        if (resolved_web_root / 'workbench' / 'index.html').is_file():
            query = request.url.query
            dest = '/workbench/' + ('?' + query if query else '')
            return RedirectResponse(url=dest, status_code=302)
        raise HTTPException(status_code=404, detail='Not Found')

    @app.get('/{file_path:path}', include_in_schema=False)
    async def serve_static(file_path: str):
        if file_path == 'api' or file_path.startswith('api/'):
            raise HTTPException(status_code=404, detail={'error': 'unknown API endpoint'})
        target = _resolve_under(resolved_web_root, file_path)
        if target is None:
            raise HTTPException(status_code=404, detail='Not Found')
        if target.is_dir():
            target = target / 'index.html'
        if not target.is_file():
            raise HTTPException(status_code=404, detail='Not Found')
        return FileResponse(target)

    return app
