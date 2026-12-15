"""Unit tests for ControlArbiterCore (epoch seeding, PIN/source, preemption, TTL)."""
from __future__ import annotations

from control_arbiter.core import ControlArbiterCore


def test_arbiter_acquire_conflict_preempt_and_heartbeat():
    now_mono = [100.0]
    now_wall = [1_700_000_000_000]
    counts: list[int] = []
    stops: list[str] = []
    states = []

    arb = ControlArbiterCore(
        default_ttl_s=2.0,
        pin='1357',
        require_pin_for_ros=False,
        clock=lambda: now_mono[0],
        wall_ms=lambda: now_wall[0],
        on_active_count_changed=counts.append,
        on_stop_requested=stops.append,
        on_state_changed=states.append,
    )
    init_epoch = arb.snapshot().epoch
    assert init_epoch >= 1_700_000_000_000

    # Wrong PIN rejected for web/http
    bad = arb.acquire('c1', 'Web-1', source='web', pin='0000')
    assert bad.ok is False and bad.error_code == 'invalid_pin'

    # Valid web acquire
    ok1 = arb.acquire('c1', 'Web-1', source='web', pin='1357')
    assert ok1.ok is True
    assert ok1.token
    assert ok1.lease.active_controllers == 1
    assert ok1.lease.owner_source == 'web'
    assert ok1.lease.epoch == init_epoch + 1
    assert counts == [1]
    assert stops == []

    # Heartbeat extends expiry and emits LeaseState WITHOUT incrementing epoch
    now_mono[0] += 1.0
    now_wall[0] += 1000
    prev_len = len(states)
    hb = arb.heartbeat('c1', ok1.token)
    assert hb.ok is True
    assert hb.lease.epoch == ok1.lease.epoch
    assert hb.lease.expires_at_ms > ok1.lease.expires_at_ms
    assert len(states) == prev_len + 1

    # ROS direct caller is blocked while web owns lease without force
    ros_conflict = arb.acquire('ros:action_player', 'ROS', source='ros', force=False)
    assert ros_conflict.ok is False and ros_conflict.error_code == 'conflict'

    # ROS direct caller can force-preempt without PIN when require_pin_for_ros=False
    ros_preempt = arb.acquire('ros:action_player', 'ROS', source='ros', force=True)
    assert ros_preempt.ok is True
    assert ros_preempt.preempted_previous is True
    assert ros_preempt.lease.epoch == ok1.lease.epoch + 1
    assert stops == ['lease_preempted']
    assert counts == [1]  # still 1 active controller

    # Old web token is rejected immediately
    assert arb.heartbeat('c1', ok1.token).ok is False

    # TTL expiration triggers stop + active_count=0 + epoch increment
    now_mono[0] += 2.1
    now_wall[0] += 2100
    assert arb.expire_if_needed() is True
    assert counts == [1, 0]
    assert stops == ['lease_preempted', 'lease_timeout']
    assert arb.snapshot().active_controllers == 0
    assert arb.snapshot().epoch == ros_preempt.lease.epoch + 1


def test_arbiter_require_pin_for_ros_and_release():
    now_mono = [10.0]
    counts: list[int] = []
    stops: list[str] = []
    arb = ControlArbiterCore(
        default_ttl_s=5.0,
        pin='9999',
        require_pin_for_ros=True,
        clock=lambda: now_mono[0],
        wall_ms=lambda: int(now_mono[0] * 1000),
        on_active_count_changed=counts.append,
        on_stop_requested=stops.append,
    )
    assert arb.acquire('r1', source='ros').error_code == 'invalid_pin'
    ok = arb.acquire('r1', source='ros', pin='9999')
    assert ok.ok is True
    assert arb.release('r1', 'wrong-token').error_code == 'lease_required'
    rel = arb.release('r1', ok.token, reason='handoff')
    assert rel.ok is True and rel.lease.active_controllers == 0
    assert counts == [1, 0]
    # Release MUST emit independent /control/stop so immediate reacquire cannot skip stopping (Codex #5).
    assert stops == ['handoff']
