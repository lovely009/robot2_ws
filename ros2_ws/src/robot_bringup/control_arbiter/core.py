"""Thread-safe ROS-side single-controller lease state machine.

Sole source of truth for control ownership across Web, HTTP, and ROS 2 callers.
- `epoch` is seeded with startup wall-clock milliseconds so an arbiter restart
  never regresses or collides with prior epochs.
- `epoch` increments ONLY on owner change (acquire, preempt, release, expire),
  NEVER on heartbeat.
- `heartbeat` emits updated `LeaseState` so viewers see accurate expiry without
  invalidating hot-path caches keyed by `epoch`.
- Any transition from owned -> idle emits `active_count=0` (which causes
  `workbench_control` to stop safely). Preemption emits `stop_reason` while
  keeping `active_count=1`.
"""
from __future__ import annotations

from dataclasses import dataclass
import hmac
import secrets
import threading
import time
from typing import Callable

VALID_SOURCES = frozenset({'web', 'http', 'ros'})
MIN_TTL_S = 0.2
MAX_TTL_S = 60.0


@dataclass(frozen=True, slots=True)
class ArbiterLeaseState:
    owner_id: str = ''
    owner_label: str = ''
    owner_source: str = ''
    acquired_at_ms: int = 0
    expires_at_ms: int = 0
    active_controllers: int = 0
    pin_required: bool = False
    epoch: int = 0


@dataclass(frozen=True, slots=True)
class LeaseDecision:
    ok: bool
    error_code: str = ''
    error_message: str = ''
    lease: ArbiterLeaseState = ArbiterLeaseState()
    token: str = ''
    preempted_previous: bool = False


class ControlArbiterCore:
    """Thread-safe 0/1 single-controller arbiter decoupled from rclpy."""

    def __init__(
        self,
        *,
        default_ttl_s: float = 10.0,
        pin: str | None = None,
        require_pin_for_ros: bool = False,
        clock: Callable[[], float] = time.monotonic,
        wall_ms: Callable[[], int] = lambda: int(time.time() * 1000),
        on_active_count_changed: Callable[[int], None] | None = None,
        on_stop_requested: Callable[[str], None] | None = None,
        on_state_changed: Callable[[ArbiterLeaseState], None] | None = None,
    ) -> None:
        self._default_ttl_s = min(MAX_TTL_S, max(MIN_TTL_S, float(default_ttl_s)))
        self._pin = pin if pin else None
        self._require_pin_for_ros = bool(require_pin_for_ros)
        self._clock = clock
        self._wall_ms = wall_ms
        self._on_active_count_changed = on_active_count_changed
        self._on_stop_requested = on_stop_requested
        self._on_state_changed = on_state_changed

        self._lock = threading.RLock()
        self._owner_id = ''
        self._owner_label = ''
        self._owner_source = ''
        self._token = ''
        self._acquired_at_ms = 0
        self._expires_mono: float | None = None
        self._expires_at_ms = 0
        self._owner_ttl_s = self._default_ttl_s
        # Seed epoch with startup wall-ms (>= 1) so restarts never regress epoch.
        self._epoch = max(1, int(self._wall_ms()))

    def _snapshot_locked(self) -> ArbiterLeaseState:
        return ArbiterLeaseState(
            owner_id=self._owner_id,
            owner_label=self._owner_label,
            owner_source=self._owner_source,
            acquired_at_ms=self._acquired_at_ms,
            expires_at_ms=self._expires_at_ms,
            active_controllers=1 if self._owner_id else 0,
            pin_required=self._pin is not None,
            epoch=self._epoch,
        )

    def _emit(
        self,
        *,
        stop_reason: str | None = None,
        active_count: int | None = None,
        state: ArbiterLeaseState | None = None,
    ) -> None:
        # Stop MUST precede active_count/state updates on preemption or timeout.
        if stop_reason is not None and self._on_stop_requested is not None:
            self._on_stop_requested(stop_reason)
        if active_count is not None and self._on_active_count_changed is not None:
            self._on_active_count_changed(active_count)
        if state is not None and self._on_state_changed is not None:
            self._on_state_changed(state)

    def _clear_locked(self) -> None:
        self._owner_id = ''
        self._owner_label = ''
        self._owner_source = ''
        self._token = ''
        self._acquired_at_ms = 0
        self._expires_mono = None
        self._expires_at_ms = 0
        self._owner_ttl_s = self._default_ttl_s
        self._epoch += 1

    def snapshot(self) -> ArbiterLeaseState:
        with self._lock:
            return self._snapshot_locked()

    def _pin_ok(self, source: str, pin: str) -> bool:
        if self._pin is None:
            return True
        if source == 'ros' and not self._require_pin_for_ros:
            return True
        return hmac.compare_digest(pin or '', self._pin)

    def acquire(
        self,
        client_id: str,
        label: str = '',
        *,
        source: str = 'ros',
        force: bool = False,
        pin: str = '',
        ttl_s: float = 0.0,
    ) -> LeaseDecision:
        cid = (client_id or '').strip()
        src = (source or 'ros').strip().lower()
        if not cid or len(cid) > 128:
            return LeaseDecision(
                ok=False,
                error_code='invalid_argument',
                error_message='client_id 不能为空且长度不超过 128',
                lease=self.snapshot(),
            )
        if src not in VALID_SOURCES:
            return LeaseDecision(
                ok=False,
                error_code='invalid_argument',
                error_message=f'不支持的 source: {source}',
                lease=self.snapshot(),
            )
        if not self._pin_ok(src, pin):
            return LeaseDecision(
                ok=False,
                error_code='invalid_pin',
                error_message='控制口令不正确',
                lease=self.snapshot(),
            )

        effective_ttl = (
            self._default_ttl_s
            if ttl_s <= 0.0
            else min(MAX_TTL_S, max(MIN_TTL_S, float(ttl_s)))
        )

        stop_reason: str | None = None
        active_count: int | None = None
        preempted_previous = False

        with self._lock:
            now_mono = self._clock()
            now_wall = self._wall_ms()
            if self._owner_id and self._expires_mono is not None and now_mono >= self._expires_mono:
                self._clear_locked()
                stop_reason = 'lease_timeout'
                active_count = 0

            if self._owner_id and self._owner_id != cid:
                if not force:
                    cur = self._snapshot_locked()
                    return LeaseDecision(
                        ok=False,
                        error_code='conflict',
                        error_message=f'控制权当前由 {cur.owner_label or cur.owner_id} ({cur.owner_source}) 持有',
                        lease=cur,
                    )
                preempted_previous = True
                stop_reason = 'lease_preempted'

            was_idle = not self._owner_id
            self._owner_id = cid
            self._owner_label = (label or '').strip()[:64] or cid
            self._owner_source = src
            self._token = secrets.token_urlsafe(24)
            self._acquired_at_ms = now_wall
            self._owner_ttl_s = effective_ttl
            self._expires_mono = now_mono + effective_ttl
            self._expires_at_ms = now_wall + int(effective_ttl * 1000)
            self._epoch += 1
            token = self._token
            state = self._snapshot_locked()
            if was_idle or active_count == 0:
                active_count = 1

        self._emit(stop_reason=stop_reason, active_count=active_count, state=state)
        return LeaseDecision(
            ok=True,
            lease=state,
            token=token,
            preempted_previous=preempted_previous,
        )

    def heartbeat(self, client_id: str, token: str) -> LeaseDecision:
        expired_state: ArbiterLeaseState | None = None
        updated_state: ArbiterLeaseState | None = None
        with self._lock:
            if (
                not self._owner_id
                or self._owner_id != client_id
                or not self._token
                or not token
                or not hmac.compare_digest(token, self._token)
            ):
                return LeaseDecision(
                    ok=False,
                    error_code='lease_required',
                    error_message='未持有控制权或租约令牌无效',
                    lease=self._snapshot_locked(),
                )
            now_mono = self._clock()
            if self._expires_mono is not None and now_mono >= self._expires_mono:
                self._clear_locked()
                expired_state = self._snapshot_locked()
            else:
                now_wall = self._wall_ms()
                self._expires_mono = now_mono + self._owner_ttl_s
                self._expires_at_ms = now_wall + int(self._owner_ttl_s * 1000)
                updated_state = self._snapshot_locked()
        if expired_state is not None:
            self._emit(stop_reason='lease_timeout', active_count=0, state=expired_state)
            return LeaseDecision(
                ok=False,
                error_code='expired',
                error_message='控制权租约已过期',
                lease=expired_state,
            )
        assert updated_state is not None
        self._emit(state=updated_state)
        return LeaseDecision(ok=True, lease=updated_state)

    def release(self, client_id: str, token: str, reason: str = '') -> LeaseDecision:
        changed = False
        with self._lock:
            if not self._owner_id or self._owner_id != client_id:
                return LeaseDecision(ok=True, lease=self._snapshot_locked())
            if not token or not self._token or not hmac.compare_digest(token, self._token):
                return LeaseDecision(
                    ok=False,
                    error_code='lease_required',
                    error_message='释放控制权需要有效的租约令牌',
                    lease=self._snapshot_locked(),
                )
            self._clear_locked()
            changed = True
            state = self._snapshot_locked()
        if changed:
            # Always publish independent /control/stop before active_count=0 so an immediate
            # reacquire cannot coalesce depth-1 /client_count (0 -> 1) and skip stopping old motion.
            self._emit(stop_reason=reason or 'lease_released', active_count=0, state=state)
        return LeaseDecision(ok=True, lease=state)

    def expire_if_needed(self) -> bool:
        with self._lock:
            if not self._owner_id or self._expires_mono is None:
                return False
            if self._clock() < self._expires_mono:
                return False
            self._clear_locked()
            state = self._snapshot_locked()
        self._emit(stop_reason='lease_timeout', active_count=0, state=state)
        return True
