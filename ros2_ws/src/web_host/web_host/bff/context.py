"""Shared BFF runtime context and FastAPI dependency guards."""
from __future__ import annotations

import asyncio
import collections
from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any, Callable, Literal

from fastapi import Depends, HTTPException, Request

from ..motion import MotionJobs
from ..motion_autoparser import MotionAutoParser
from ..vdmocap_live import LiveStream
from .hub import ConnectionHub
from .lease import RosLeaseProxy
from .ros_gateway import RosGatewayProtocol
from .schemas import ServiceCallResponse
from .security import enforce_body_limit, enforce_same_origin

BENCH_LIFECYCLE_SERVICES: dict[str, tuple[str, str]] = {
    'simulation_start': ('/bench/start_simulation', 'bench_msgs/srv/StartSimulation'),
    'simulation_stop': ('/bench/stop_simulation', 'bench_msgs/srv/StopSimulation'),
    'agent_start': ('/bench/start_agent', 'bench_msgs/srv/StartAgent'),
    'agent_stop': ('/bench/stop_agent', 'bench_msgs/srv/StopAgent'),
    'motor_backend_start': ('/bench/start_motor_backend', 'bench_msgs/srv/StartMotorBackend'),
    'motor_backend_stop': ('/bench/stop_motor_backend', 'bench_msgs/srv/StopMotorBackend'),
    'motor_backend_command': ('/bench/motor_backend_command', 'bench_msgs/srv/MotorBackendCommand'),
    'gravity_start': ('/bench/start_gravity_feedforward', 'bench_msgs/srv/StartGravityFeedforward'),
    'gravity_stop': ('/bench/stop_gravity_feedforward', 'bench_msgs/srv/StopGravityFeedforward'),
}


@dataclass
class BffContext:
    """Runtime dependencies and shared state for BFF routers."""

    gateway: RosGatewayProtocol
    lease: RosLeaseProxy
    hub: ConnectionHub
    motion_jobs: MotionJobs
    motion_autoparser: MotionAutoParser
    live_stream: LiveStream
    control_mode: Literal['bench', 'readonly']
    robot_model: str
    resolved_web_root: Path
    resolved_model_dir: Path | None
    models_root: str | None
    prefix: str
    pin: str | None
    started_mono: float
    metrics: dict[str, float]
    tx_times: collections.deque[float]

    def require_bench_mode(self) -> None:
        if self.control_mode != 'bench':
            raise HTTPException(
                status_code=403,
                detail={'code': 'readonly_mode', 'error': '页面处于只读模式，禁止修改'},
            )

    def is_playback_active(self) -> bool:
        if not self.gateway.is_playback_publisher_alive():
            return False
        snap, _cnt, _hz = self.gateway.latest_channel('telemetry:playback')
        if snap is None or not isinstance(snap.payload, dict):
            return False
        phase = str(snap.payload.get('phase') or '')
        return phase in ('aligning', 'playing', 'returning', 'canceling')

    def is_finite_playback_for_owner(self, client_id: str) -> bool:
        if not self.gateway.is_playback_publisher_alive():
            return False
        snap, _cnt, _hz = self.gateway.latest_channel('telemetry:playback')
        if snap is None or not isinstance(snap.payload, dict):
            return False
        phase = str(snap.payload.get('phase') or '')
        return (
            phase in ('preflight', 'converting', 'aligning', 'playing', 'returning', 'canceling')
            and not bool(snap.payload.get('loop', False))
            and str(snap.payload.get('owner_id') or '') == client_id
        )

    def require_no_active_playback(self) -> None:
        if self.is_playback_active():
            raise HTTPException(
                status_code=409,
                detail={'error': '动作正在播放中，请先取消播放再发送点位/轨迹', 'code': 'playback_active'},
            )

    def require_bench_owner(self, client_id: str | None, token: str | None) -> None:
        if self.control_mode != 'bench':
            raise HTTPException(
                status_code=403,
                detail={'error': '只读页面不开放控制或维护服务', 'code': 'readonly_mode'},
            )
        if not self.lease.is_owner(client_id, token):
            raise HTTPException(
                status_code=403,
                detail={'error': '未持有控制权或租约已过期', 'code': 'lease_required'},
            )

    async def call_ros_service(
        self,
        service_name: str,
        service_type: str,
        payload: dict[str, Any],
        timeout_s: float = 8.0,
        *,
        pre_send_guard: Callable[[], dict[str, Any] | None] | None = None,
    ) -> ServiceCallResponse:
        try:
            if pre_send_guard is not None:
                res = await asyncio.to_thread(
                    self.gateway.call_service,
                    service_name,
                    service_type,
                    payload,
                    timeout_s,
                    pre_send_guard=pre_send_guard,
                )
            else:
                res = await asyncio.to_thread(
                    self.gateway.call_service, service_name, service_type, payload, timeout_s,
                )
            return ServiceCallResponse(ok=True, service=service_name, result=res)
        except TimeoutError as exc:
            raise HTTPException(status_code=504, detail={'error': str(exc)}) from exc
        except Exception as exc:
            raise HTTPException(status_code=502, detail={'error': str(exc)}) from exc

    async def bench_write(
        self,
        key: str,
        payload: dict[str, Any],
        client_id: str | None,
        token: str | None,
    ) -> ServiceCallResponse:
        self.require_bench_owner(client_id, token)
        srv_name, srv_type = BENCH_LIFECYCLE_SERVICES[key]
        return await self.call_ros_service(srv_name, srv_type, payload)


def get_ctx(request: Request) -> BffContext:
    """FastAPI dependency returning the app-level BffContext."""
    return request.app.state.ctx


def same_origin_guard(*, require_json: bool = True, max_bytes: int | None = None):
    """Build a FastAPI dependency enforcing same-origin, Content-Type, and optional body size."""

    async def _guard(request: Request) -> None:
        enforce_same_origin(request, require_json=require_json, max_bytes=max_bytes)
        if max_bytes is not None:
            await enforce_body_limit(request, max_bytes)

    return Depends(_guard)


def json_object_guard(*, max_bytes: int, require_bench: bool = False, require_owner: bool = False):
    """Enforce origin, bench mode, optional lease ownership, body limit, and JSON object shape."""

    async def _guard(request: Request, ctx: BffContext = Depends(get_ctx)) -> None:
        enforce_same_origin(request, max_bytes=max_bytes)
        if require_owner:
            ctx.require_bench_owner(
                request.headers.get('x-client-id'),
                request.headers.get('x-lease-token'),
            )
        elif require_bench:
            ctx.require_bench_mode()
        raw = await enforce_body_limit(request, max_bytes)
        try:
            payload = json.loads(raw)
        except Exception as exc:
            raise HTTPException(status_code=400, detail={'error': 'invalid JSON request'}) from exc
        if not isinstance(payload, dict):
            raise HTTPException(status_code=400, detail={'error': '动作请求必须是 JSON 对象'})

    return Depends(_guard)
