"""WebSocket connection hub and payload sanitization helpers for the BFF."""
from __future__ import annotations

import asyncio
import json
import math
from typing import Any

from fastapi import WebSocket


def sanitize_json(value: Any) -> Any:
    """Recursively replace non-finite floats with None for strict JSON serialization."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: sanitize_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [sanitize_json(v) for v in value]
    return value


def dumps_strict(payload: Any) -> str:
    """Serialize payload to compact UTF-8 JSON with allow_nan=False."""
    return json.dumps(
        sanitize_json(payload),
        ensure_ascii=False,
        allow_nan=False,
        separators=(',', ':'),
    )


def parse_ws_float_list(raw: Any, field_name: str, *, required: bool = False) -> list[float]:
    """Parse and validate a list of finite floats from a WebSocket message."""
    if raw is None:
        if required:
            raise ValueError(f'{field_name} must be a list of finite numbers')
        return []
    if not isinstance(raw, list):
        raise ValueError(f'{field_name} must be a list of finite numbers')
    out: list[float] = []
    for idx, val in enumerate(raw):
        if isinstance(val, bool) or not isinstance(val, (int, float)):
            raise ValueError(f'{field_name}[{idx}] must be a finite number')
        f = float(val)
        if not math.isfinite(f):
            raise ValueError(f'{field_name}[{idx}] must be a finite number')
        out.append(f)
    return out


def parse_ws_joint_target(
    msg: dict[str, Any],
) -> tuple[list[str], list[float], list[float], list[float], int | None, str]:
    """Validate and extract joint target arrays from a WebSocket command message."""
    raw_names = msg.get('names')
    if not isinstance(raw_names, list) or not all(isinstance(n, str) for n in raw_names):
        raise ValueError('names must be a list of strings')
    positions = parse_ws_float_list(msg.get('positions'), 'positions', required=True)
    velocities = parse_ws_float_list(msg.get('velocities'), 'velocities')
    efforts = parse_ws_float_list(msg.get('efforts'), 'efforts')
    n = len(raw_names)
    if len(positions) != n:
        raise ValueError('positions length must match names length')
    if velocities and len(velocities) != n:
        raise ValueError('velocities must be empty or match names length')
    if efforts and len(efforts) != n:
        raise ValueError('efforts must be empty or match names length')
    stamp_ns = msg.get('stamp_ns')
    if stamp_ns is not None:
        if isinstance(stamp_ns, bool) or not isinstance(stamp_ns, int):
            raise ValueError('stamp_ns must be an integer or null')
    return raw_names, positions, velocities, efforts, stamp_ns, str(msg.get('frame_id') or '')


class ConnectionHub:
    """Manages active WebSocket clients and channel fan-out."""

    def __init__(self) -> None:
        self._clients: dict[str, WebSocket] = {}
        self._channels: dict[str, set[str]] = {}
        self._loop: asyncio.AbstractEventLoop | None = None

    def bind_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        self._loop = loop

    @property
    def client_count(self) -> int:
        return len(self._clients)

    def has_subscribers(self, channel: str) -> bool:
        return any(channel in ch for ch in self._channels.values())

    def has_client(self, client_id: str) -> bool:
        return client_id in self._clients

    def add(self, client_id: str, ws: WebSocket) -> None:
        self._clients[client_id] = ws
        self._channels[client_id] = {'lease:state'}

    def remove(self, client_id: str, ws: WebSocket | None = None) -> bool:
        if ws is not None and self._clients.get(client_id) is not ws:
            return False
        self._clients.pop(client_id, None)
        self._channels.pop(client_id, None)
        return True

    def subscribe(self, client_id: str, channels: list[str]) -> list[str]:
        subs = self._channels.setdefault(client_id, {'lease:state'})
        for ch in channels:
            if isinstance(ch, str) and ch:
                subs.add(ch)
        return sorted(subs)

    def unsubscribe(self, client_id: str, channels: list[str]) -> list[str]:
        subs = self._channels.setdefault(client_id, {'lease:state'})
        for ch in channels:
            subs.discard(ch)
        return sorted(subs)

    async def broadcast_text(self, channel: str, payload: str) -> int:
        targets = [
            (cid, ws)
            for cid, ws in list(self._clients.items())
            if channel in self._channels.get(cid, ())
        ]
        if not targets:
            return 0

        async def _send(cid: str, ws: WebSocket) -> bool:
            try:
                await asyncio.wait_for(ws.send_text(payload), timeout=0.5)
                return True
            except Exception:
                # 主动关断卡死连接，交由 ws_endpoint 的 finally 统一清理并触发断线急停，
                # 不提前从 _clients 摘除，防止跳过 on_client_disconnected。
                try:
                    await ws.close(code=1011)
                except Exception:
                    pass
                return False

        results = await asyncio.gather(*(_send(cid, ws) for cid, ws in targets))
        return sum(1 for ok in results if ok)

    def schedule_broadcast(self, channel: str, payload: str) -> None:
        loop = self._loop
        if loop is None or loop.is_closed():
            return
        try:
            running = asyncio.get_running_loop()
        except RuntimeError:
            running = None
        if running is loop:
            loop.create_task(self.broadcast_text(channel, payload))
        else:
            loop.call_soon_threadsafe(lambda: loop.create_task(self.broadcast_text(channel, payload)))

    async def close_all(self) -> None:
        for cid, ws in list(self._clients.items()):
            self.remove(cid)
            try:
                await ws.close()
            except Exception:
                pass

    def schedule_close_all(self) -> None:
        loop = self._loop
        if loop is None or loop.is_closed():
            return
        try:
            loop.call_soon_threadsafe(lambda: asyncio.create_task(self.close_all()))
        except RuntimeError:
            pass
