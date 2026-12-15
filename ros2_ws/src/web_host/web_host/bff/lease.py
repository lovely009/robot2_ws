"""Thread-safe single-controller lease manager (0 or 1 active controller)."""
from __future__ import annotations

import hmac
import secrets
import threading
import time
from typing import Callable

from .schemas import LeaseState


class LeaseConflictError(Exception):
    """Raised when another client holds the lease and force=False."""

    def __init__(self, current: LeaseState) -> None:
        super().__init__(f'控制权当前由 {current.owner_label or current.owner_id} 持有')
        self.current = current


class LeaseAuthError(Exception):
    """Raised when the configured control PIN or token does not match."""


class LeaseUnavailableError(Exception):
    """Raised when the ROS control_arbiter service is unreachable."""


class ControlLeaseManager:
    """Enforces 1-controller / N-viewer exclusivity with TTL and forced preemption."""

    def __init__(
        self,
        *,
        ttl_s: float = 3.0,
        pin: str | None = None,
        clock: Callable[[], float] = time.monotonic,
        wall_ms: Callable[[], int] = lambda: int(time.time() * 1000),
        on_active_count_changed: Callable[[int], None] | None = None,
        on_stop_requested: Callable[[str], None] | None = None,
        on_state_changed: Callable[[LeaseState], None] | None = None,
    ) -> None:
        self._ttl_s = max(0.2, float(ttl_s))
        self._pin = pin if pin else None
        self._clock = clock
        self._wall_ms = wall_ms
        self._on_active_count_changed = on_active_count_changed
        self._on_stop_requested = on_stop_requested
        self._on_state_changed = on_state_changed

        self._lock = threading.RLock()
        self._owner_id: str | None = None
        self._owner_label: str | None = None
        self._token: str | None = None
        self._acquired_at_ms: int | None = None
        self._expires_mono: float | None = None
        self._expires_at_ms: int | None = None
        self._connected_clients = 0
        self._epoch = 0

    def _snapshot_locked(self) -> LeaseState:
        return LeaseState(
            owner_id=self._owner_id,
            owner_label=self._owner_label,
            acquired_at_ms=self._acquired_at_ms,
            expires_at_ms=self._expires_at_ms,
            active_controllers=1 if self._owner_id is not None else 0,
            connected_clients=self._connected_clients,
            pin_required=self._pin is not None,
            epoch=self._epoch,
        )

    def _emit(
        self,
        *,
        stop_reason: str | None = None,
        active_count: int | None = None,
        state: LeaseState | None = None,
    ) -> None:
        if stop_reason is not None and self._on_stop_requested is not None:
            self._on_stop_requested(stop_reason)
        if active_count is not None and self._on_active_count_changed is not None:
            self._on_active_count_changed(active_count)
        if state is not None and self._on_state_changed is not None:
            self._on_state_changed(state)

    def snapshot(self) -> LeaseState:
        with self._lock:
            return self._snapshot_locked()

    def is_owner(self, client_id: str | None, token: str | None) -> bool:
        expired_state: LeaseState | None = None
        with self._lock:
            if (
                self._owner_id is not None
                and self._expires_mono is not None
                and self._clock() >= self._expires_mono
            ):
                self._clear_locked()
                expired_state = self._snapshot_locked()
            else:
                return (
                    bool(client_id)
                    and bool(token)
                    and self._owner_id == client_id
                    and self._token is not None
                    and hmac.compare_digest(token, self._token)
                )
        if expired_state is not None:
            self._emit(stop_reason='lease_timeout', active_count=0, state=expired_state)
        return False

    def set_connected_clients(self, count: int) -> LeaseState:
        with self._lock:
            self._connected_clients = max(0, int(count))
            state = self._snapshot_locked()
        self._emit(state=state)
        return state

    def acquire(
        self,
        client_id: str,
        label: str = '',
        *,
        force: bool = False,
        pin: str | None = None,
    ) -> tuple[LeaseState, str, bool]:
        if self._pin is not None and not hmac.compare_digest(pin or '', self._pin):
            raise LeaseAuthError('控制口令不正确')

        stop_reason: str | None = None
        active_count: int | None = None
        preempted_previous = False

        with self._lock:
            now_mono = self._clock()
            now_wall = self._wall_ms()
            if self._owner_id is not None and self._expires_mono is not None and now_mono >= self._expires_mono:
                self._clear_locked()
                stop_reason = 'lease_timeout'
                active_count = 0

            if self._owner_id is not None and self._owner_id != client_id:
                if not force:
                    raise LeaseConflictError(self._snapshot_locked())
                preempted_previous = True
                stop_reason = 'lease_preempted'

            was_idle = self._owner_id is None
            self._owner_id = client_id
            self._owner_label = label.strip() or client_id
            self._token = secrets.token_urlsafe(24)
            self._acquired_at_ms = now_wall
            self._expires_mono = now_mono + self._ttl_s
            self._expires_at_ms = now_wall + int(self._ttl_s * 1000)
            self._epoch += 1
            token = self._token
            state = self._snapshot_locked()
            if was_idle or active_count == 0:
                active_count = 1

        self._emit(stop_reason=stop_reason, active_count=active_count, state=state)
        return state, token, preempted_previous

    def heartbeat(self, client_id: str, token: str | None) -> bool:
        expired_state: LeaseState | None = None
        with self._lock:
            if (
                self._owner_id != client_id
                or not self._token
                or not token
                or not hmac.compare_digest(token, self._token)
            ):
                return False
            now_mono = self._clock()
            if self._expires_mono is not None and now_mono >= self._expires_mono:
                self._clear_locked()
                expired_state = self._snapshot_locked()
            else:
                now_wall = self._wall_ms()
                self._expires_mono = now_mono + self._ttl_s
                self._expires_at_ms = now_wall + int(self._ttl_s * 1000)
                return True
        if expired_state is not None:
            self._emit(stop_reason='lease_timeout', active_count=0, state=expired_state)
        return False

    def heartbeat_status(self, client_id: str, token: str | None) -> str:
        """Return 'valid' | 'revoked' | 'no_token' for WS heartbeat diagnostics."""
        if not client_id or not token:
            return 'no_token'
        return 'valid' if self.heartbeat(client_id, token) else 'revoked'

    def release(self, client_id: str, token: str | None = None) -> LeaseState:
        active_count: int | None = None
        changed = False
        with self._lock:
            if self._owner_id == client_id:
                if (
                    not token
                    or not self._token
                    or not hmac.compare_digest(token, self._token)
                ):
                    raise LeaseAuthError('释放控制权需要有效的租约令牌')
                self._clear_locked()
                active_count = 0
                changed = True
            state = self._snapshot_locked()
        if changed:
            self._emit(active_count=active_count, state=state)
        return state

    def on_client_disconnected(self, client_id: str) -> bool:
        with self._lock:
            if self._owner_id != client_id:
                return False
            self._clear_locked()
            state = self._snapshot_locked()
        self._emit(stop_reason='client_disconnected', active_count=0, state=state)
        return True

    def expire_if_needed(self) -> bool:
        with self._lock:
            if self._owner_id is None or self._expires_mono is None:
                return False
            if self._clock() < self._expires_mono:
                return False
            self._clear_locked()
            state = self._snapshot_locked()
        self._emit(stop_reason='lease_timeout', active_count=0, state=state)
        return True

    def _clear_locked(self) -> None:
        self._owner_id = None
        self._owner_label = None
        self._token = None
        self._acquired_at_ms = None
        self._expires_mono = None
        self._expires_at_ms = None
        self._epoch += 1


def _lease_state_from_ros(
    raw: dict | None,
    *,
    connected_clients: int,
    pin_required_fallback: bool = False,
) -> LeaseState:
    if not isinstance(raw, dict):
        return LeaseState(
            active_controllers=0,
            connected_clients=connected_clients,
            pin_required=pin_required_fallback,
            epoch=0,
        )
    owner_id = str(raw.get('owner_id') or '') or None
    owner_label = str(raw.get('owner_label') or '') or None
    owner_source = str(raw.get('owner_source') or '') or None
    acquired = int(raw.get('acquired_at_ms') or 0) or None
    expires = int(raw.get('expires_at_ms') or 0) or None
    active = 1 if (owner_id and int(raw.get('active_controllers') or 0) > 0) else 0
    return LeaseState(
        owner_id=owner_id,
        owner_label=owner_label,
        owner_source=owner_source,
        acquired_at_ms=acquired,
        expires_at_ms=expires,
        active_controllers=active,
        connected_clients=connected_clients,
        pin_required=bool(raw.get('pin_required', pin_required_fallback)),
        epoch=max(0, int(raw.get('epoch') or 0)),
    )


class RosLeaseProxy:
    """Thin BFF lease proxy backed by ROS 2 control_arbiter with O(1) hot-path cache.

    - Never publishes /client_count or /control/stop (arbiter is sole authority).
    - Caches (owner_id, token, epoch, expires_mono) on acquire/heartbeat so 30-60 Hz
      joint_target frames validate in-memory without ROS RPC overhead.
    - Invalidates cache immediately whenever /control/lease/state epoch changes.
    """

    def __init__(
        self,
        gateway,
        *,
        ttl_s: float | None = None,
        pin: str | None = None,
        clock: Callable[[], float] = time.monotonic,
        wall_ms: Callable[[], int] = lambda: int(time.time() * 1000),
        on_state_changed: Callable[[LeaseState], None] | None = None,
    ) -> None:
        self._gateway = gateway
        # None -> send ttl_s=0.0 to AcquireLease so control_arbiter's configured TTL wins (Codex #9).
        self._ttl_s_override: float | None = max(0.2, float(ttl_s)) if (ttl_s is not None and ttl_s > 0.0) else None
        self._ttl_s = self._ttl_s_override if self._ttl_s_override is not None else 10.0
        self._pin_required = bool(pin)
        self._clock = clock
        self._wall_ms = wall_ms
        self._on_state_changed = on_state_changed

        self._lock = threading.RLock()
        self._connected_clients = 0
        self._latest = LeaseState(
            active_controllers=0,
            connected_clients=0,
            pin_required=self._pin_required,
            epoch=0,
        )
        self._cached_owner_id: str | None = None
        self._cached_token: str | None = None
        self._cached_epoch: int | None = None
        self._cached_expires_mono: float | None = None

    def _emit_state(self, state: LeaseState) -> None:
        if self._on_state_changed is not None:
            self._on_state_changed(state)

    def _mono_from_wall_ms(self, expires_at_ms: int | None) -> float:
        now_mono = self._clock()
        if not expires_at_ms:
            return now_mono + self._ttl_s
        remaining_s = (expires_at_ms - self._wall_ms()) / 1000.0
        return now_mono + max(0.0, remaining_s)

    def _clear_cache_locked(self) -> None:
        self._cached_owner_id = None
        self._cached_token = None
        self._cached_epoch = None
        self._cached_expires_mono = None

    def _apply_remote_locked(
        self,
        raw: dict | None,
        *,
        token: str | None = None,
        is_acquire: bool = False,
        from_topic: bool = False,
    ) -> tuple[LeaseState, bool, bool]:
        """Merge remote LeaseState monotonically. Returns (state, changed, accepted)."""
        state = _lease_state_from_ros(
            raw,
            connected_clients=self._connected_clients,
            pin_required_fallback=self._pin_required,
        )
        cur = self._latest

        # Reject out-of-order / stale epochs so late RPC responses can NEVER resurrect a revoked lease (Codex #1).
        if state.epoch < cur.epoch:
            # An arbiter restart publishes an idle state from a fresh process; allow clearing cache on topic idle only.
            if from_topic and state.active_controllers == 0:
                self._clear_cache_locked()
                self._latest = state
                return state, True, True
            return cur, False, False

        if state.epoch == cur.epoch:
            # Within the same epoch, reject stale responses with older expires_at_ms or owner mismatch.
            if (
                cur.expires_at_ms is not None
                and state.expires_at_ms is not None
                and state.expires_at_ms < cur.expires_at_ms
            ):
                return cur, False, False
            if cur.active_controllers == 0 and state.active_controllers > 0 and not is_acquire:
                return cur, False, False
            if (
                cur.active_controllers > 0
                and state.active_controllers > 0
                and cur.owner_id != state.owner_id
            ):
                return cur, False, False

        changed = state != cur
        self._latest = state
        if is_acquire and token is not None and state.owner_id and state.active_controllers > 0:
            self._cached_owner_id = state.owner_id
            self._cached_token = token
            self._cached_epoch = state.epoch
            self._cached_expires_mono = self._mono_from_wall_ms(state.expires_at_ms)
        elif (
            self._cached_owner_id is not None
            and (
                state.owner_id != self._cached_owner_id
                or state.epoch != self._cached_epoch
                or state.active_controllers == 0
            )
        ):
            self._clear_cache_locked()
        elif (
            self._cached_owner_id is not None
            and state.owner_id == self._cached_owner_id
            and state.epoch == self._cached_epoch
            and state.expires_at_ms is not None
        ):
            if token is None or (self._cached_token and hmac.compare_digest(token, self._cached_token)):
                self._cached_expires_mono = self._mono_from_wall_ms(state.expires_at_ms)
        return state, changed, True

    def on_remote_state(self, payload: dict) -> LeaseState:
        with self._lock:
            state, changed, _accepted = self._apply_remote_locked(payload, from_topic=True)
        if changed:
            self._emit_state(state)
        return state

    def snapshot(self) -> LeaseState:
        with self._lock:
            return self._latest.model_copy(update={'connected_clients': self._connected_clients})

    def set_connected_clients(self, count: int) -> LeaseState:
        with self._lock:
            self._connected_clients = max(0, int(count))
            state = self._latest.model_copy(update={'connected_clients': self._connected_clients})
            self._latest = state
        self._emit_state(state)
        return state

    def is_owner(self, client_id: str | None, token: str | None) -> bool:
        with self._lock:
            if (
                not client_id
                or not token
                or not self._cached_owner_id
                or not self._cached_token
                or self._cached_owner_id != client_id
                or not hmac.compare_digest(token, self._cached_token)
                or self._cached_epoch != self._latest.epoch
                or self._latest.active_controllers == 0
            ):
                return False
            if self._cached_expires_mono is not None and self._clock() >= self._cached_expires_mono:
                return False
            return True

    def cached_token_for(self, client_id: str | None) -> str | None:
        with self._lock:
            if client_id and self._cached_owner_id == client_id:
                return self._cached_token
            return None

    def acquire(
        self,
        client_id: str,
        label: str = '',
        *,
        source: str = 'http',
        force: bool = False,
        pin: str | None = None,
    ) -> tuple[LeaseState, str, bool]:
        try:
            res = self._gateway.call_service(
                '/control/lease/acquire',
                'bench_msgs/srv/AcquireLease',
                {
                    'client_id': client_id,
                    'label': label,
                    'source': source,
                    'force': bool(force),
                    'pin': pin or '',
                    'ttl_s': float(self._ttl_s_override) if self._ttl_s_override is not None else 0.0,
                },
                timeout_s=5.0,
            )
        except Exception as exc:
            raise LeaseUnavailableError(f'控制权仲裁服务不可达: {exc}') from exc

        lease_raw = res.get('lease') if isinstance(res, dict) else None
        if not res.get('ok'):
            code = str(res.get('error_code') or '')
            msg = str(res.get('error_message') or '获取控制权失败')
            with self._lock:
                state, _changed, _accepted = self._apply_remote_locked(lease_raw)
            if code == 'invalid_pin':
                raise LeaseAuthError(msg)
            if code == 'conflict':
                raise LeaseConflictError(state)
            raise ValueError(msg)

        token = str(res.get('token') or '')
        preempted = bool(res.get('preempted_previous', False))
        with self._lock:
            state, _changed, accepted = self._apply_remote_locked(lease_raw, token=token, is_acquire=True)
        if not accepted:
            raise LeaseConflictError(state)
        self._emit_state(state)
        return state, token, preempted

    def heartbeat_status(self, client_id: str, token: str | None) -> str:
        """Renew remote lease and distinguish valid / transient_error / revoked / no_token."""
        if not client_id or not token:
            return 'no_token'
        try:
            res = self._gateway.call_service(
                '/control/lease/heartbeat',
                'bench_msgs/srv/HeartbeatLease',
                {'client_id': client_id, 'token': token},
                timeout_s=3.0,
            )
        except Exception:
            return 'transient_error'
        lease_raw = res.get('lease') if isinstance(res, dict) else None
        ok = bool(res.get('ok'))
        with self._lock:
            state, changed, accepted = self._apply_remote_locked(lease_raw, token=token if ok else None)
            same_cached_owner = (
                state.active_controllers > 0
                and state.owner_id == client_id
                and self._cached_owner_id == client_id
                and self._cached_token is not None
                and hmac.compare_digest(token, self._cached_token)
                and self._cached_epoch == state.epoch
            )
            # An out-of-order /control/lease/state topic frame with a newer expires_at_ms in the
            # SAME epoch causes accepted=False even though the arbiter renewed this exact owner/epoch.
            # Cross-epoch stale replies (Codex P0 #1) still fail because self._cached_epoch != state.epoch
            # or self._cached_owner_id was cleared when the newer epoch arrived.
            raw_epoch = int((lease_raw or {}).get('epoch') or 0) if isinstance(lease_raw, dict) else 0
            same_epoch_out_of_order = (
                not accepted
                and ok
                and raw_epoch == state.epoch
                and same_cached_owner
            )
            still_valid = ok and same_cached_owner and (accepted or same_epoch_out_of_order)
        if changed:
            self._emit_state(state)
        return 'valid' if still_valid else 'revoked'

    def heartbeat(self, client_id: str, token: str | None) -> bool:
        return self.heartbeat_status(client_id, token) == 'valid'

    def release(
        self,
        client_id: str,
        token: str | None = None,
        *,
        reason: str = 'release',
    ) -> LeaseState:
        try:
            res = self._gateway.call_service(
                '/control/lease/release',
                'bench_msgs/srv/ReleaseLease',
                {'client_id': client_id, 'token': token or '', 'reason': reason},
                timeout_s=5.0,
            )
        except Exception as exc:
            raise LeaseUnavailableError(f'控制权仲裁服务不可达: {exc}') from exc
        lease_raw = res.get('lease') if isinstance(res, dict) else None
        if not res.get('ok'):
            code = str(res.get('error_code') or '')
            msg = str(res.get('error_message') or '释放控制权失败')
            if code == 'lease_required':
                raise LeaseAuthError(msg)
            raise ValueError(msg)
        with self._lock:
            state, changed, _accepted = self._apply_remote_locked(lease_raw)
        if changed:
            self._emit_state(state)
        return state

    def on_client_disconnected(
        self,
        client_id: str,
        *,
        keep_for_finite_playback: bool = False,
    ) -> bool:
        if keep_for_finite_playback:
            return False
        token = self.cached_token_for(client_id)
        if not token:
            return False
        try:
            self.release(client_id, token, reason='client_disconnected')
            return True
        except Exception:
            return False

    def expire_if_needed(self) -> bool:
        # In mock mode, tick the in-memory mock arbiter; in real ROS mode,
        # control_arbiter owns expiration and pushes /control/lease/state.
        tick = getattr(self._gateway, 'tick_mock_arbiter', None)
        if callable(tick):
            return bool(tick())
        return False
