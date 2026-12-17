"""Dedicated SingleThreadedExecutor rclpy gateway + MockRosGateway for the BFF."""
from __future__ import annotations

import array
import collections
from dataclasses import dataclass, field
import json
import math
import threading
import time
from typing import Any, Callable, Protocol

from .schemas import TopicHealth


_MAX_DURATION_SEC = 2_147_483_647


def _finite_float(value: Any) -> float | None:
    """Convert numeric value to finite float, mapping NaN/Inf to None for valid JSON."""
    f = float(value)
    return f if math.isfinite(f) else None


def _require_finite_floats(values: list[float], label: str) -> list[float]:
    """Validate and coerce a sequence of floats, rejecting NaN/Inf."""
    result: list[float] = []
    for idx, val in enumerate(values):
        f = float(val)
        if not math.isfinite(f):
            raise ValueError(f'{label}[{idx}] must be finite')
        result.append(f)
    return result


def _require_duration_ns(pt: dict[str, Any]) -> int:
    """Extract non-negative Duration nanoseconds, rejecting int32 sec overflow."""
    raw_ns = pt.get('time_from_start_ns')
    if raw_ns is not None:
        ns = max(0, int(raw_ns))
    else:
        ns = max(0, int(pt.get('time_from_start_ms', 0))) * 1_000_000
    if ns // 1_000_000_000 > _MAX_DURATION_SEC:
        raise ValueError('time_from_start exceeds Duration.sec int32 limit')
    return ns


def _to_plain(value: Any) -> Any:
    """Recursively convert rosidl / ordereddict / array values into JSON primitives."""
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (bytes, bytearray)):
        return list(value)
    if isinstance(value, array.array):
        return [_to_plain(v) for v in value]
    if isinstance(value, dict):
        return {str(k): _to_plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_plain(v) for v in value]
    if hasattr(value, 'tolist'):
        return _to_plain(value.tolist())
    return str(value)


@dataclass(slots=True)
class TopicSnapshot:
    """Latest sample received on a telemetry channel."""

    seq: int
    received_mono: float
    ros_stamp_ns: int
    payload: dict[str, Any] | None = None
    _raw_msg: Any = None
    _converter: Callable[[Any], dict[str, Any]] | None = None


def _header_to_dict(header: Any) -> dict[str, Any]:
    stamp = header.stamp
    return {
        'stamp': {'sec': int(stamp.sec), 'nanosec': int(stamp.nanosec)},
        'frame_id': str(header.frame_id),
    }


def _stamp_ns(msg: Any) -> int:
    stamp = msg.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _joint_states_to_dict(msg: Any) -> dict[str, Any]:
    return {
        'names': list(msg.name),
        'positions': [float(v) for v in msg.position],
        'velocities': [float(v) for v in msg.velocity],
        'efforts': [float(v) for v in msg.effort],
        'ros_stamp_ns': _stamp_ns(msg),
    }


def _imu_to_dict(msg: Any) -> dict[str, Any]:
    q = msg.orientation
    av = msg.angular_velocity
    la = msg.linear_acceleration
    return {
        'orientation': {'x': float(q.x), 'y': float(q.y), 'z': float(q.z), 'w': float(q.w)},
        'angular_velocity': {'x': float(av.x), 'y': float(av.y), 'z': float(av.z)},
        'linear_acceleration': {'x': float(la.x), 'y': float(la.y), 'z': float(la.z)},
        'ros_stamp_ns': _stamp_ns(msg),
    }


def _motor_motion_to_dict(msg: Any) -> dict[str, Any]:
    return {
        'header': _header_to_dict(msg.header),
        'states': [
            {
                'motor_id': int(s.motor_id),
                'position': _finite_float(s.position),
                'velocity': _finite_float(s.velocity),
                'effort': _finite_float(s.effort),
                'state_age_ms': int(s.state_age_ms),
                'target_source': int(s.target_source),
            }
            for s in msg.states
        ],
        'session_id': int(msg.session_id),
        'tick_ms': int(msg.tick_ms),
        'seq': int(msg.seq),
    }


def _motor_state_to_dict(msg: Any) -> dict[str, Any]:
    diag = msg.diagnostics
    return {
        'header': _header_to_dict(msg.header),
        'schema_version': int(msg.schema_version),
        'session_id': int(msg.session_id),
        'snapshot_tick_ms': int(msg.snapshot_tick_ms),
        'sequence': int(msg.sequence),
        'info_revision': int(msg.info_revision),
        'command_sequence': int(msg.command_sequence),
        'stop_generation': int(msg.stop_generation),
        'required_policy_generation': int(msg.required_policy_generation),
        'lease_valid': bool(msg.lease_valid),
        'lease_id': int(msg.lease_id),
        'lease_sequence': int(msg.lease_sequence),
        'lease_valid_until_tick_ms': int(msg.lease_valid_until_tick_ms),
        'lease_active': bool(msg.lease_active),
        'clock_valid': bool(msg.clock_valid),
        'clock_sync_age_ms': int(msg.clock_sync_age_ms),
        'clock_sync_failures': int(msg.clock_sync_failures),
        'clock_offset_ns': int(msg.clock_offset_ns),
        'motors': [
            {
                'motor_id': int(m.motor_id),
                'bus_index': int(m.bus_index),
                'online': bool(m.online),
                'control_lifecycle': int(m.control_lifecycle),
                'lifecycle': int(m.lifecycle),
                'execution_state': int(m.execution_state),
                'policy_enabled': bool(m.policy_enabled),
                'motion_enabled': bool(m.motion_enabled),
                'state_age_ms': int(m.state_age_ms),
                'unified_fault_code': int(m.unified_fault_code),
                'vendor_fault_code': int(m.vendor_fault_code),
                'last_failure_reason': int(m.last_failure_reason),
                'policy_generation': int(m.policy_generation),
                'temperature': _finite_float(m.temperature),
                'current': _finite_float(m.current),
                'voltage': _finite_float(m.voltage),
                'drive_mode': int(m.drive_mode),
                'protection_flags': int(m.protection_flags),
                'limit_flags': int(m.limit_flags),
                'device_protect_known': bool(m.device_protect_known),
                'device_protect_enabled': bool(m.device_protect_enabled),
                'device_direction_known': bool(m.device_direction_known),
                'device_direction': int(m.device_direction),
            }
            for m in msg.motors
        ],
        'diagnostics': {
            'rx_frame_count': int(diag.rx_frame_count),
            'unknown_frame_count': int(diag.unknown_frame_count),
            'decode_error_count': int(diag.decode_error_count),
            'snapshot_accepted': int(diag.snapshot_accepted),
            'snapshot_rejected': int(diag.snapshot_rejected),
            'config_rejected': int(diag.config_rejected),
            'event_dropped': int(diag.event_dropped),
            'tx_dropped': int(diag.tx_dropped),
            'p0_retry': int(diag.p0_retry),
            'policy_accepted': int(diag.policy_accepted),
            'policy_rejected': int(diag.policy_rejected),
            'ring_drop': [int(v) for v in diag.ring_drop],
            'heap_free': int(diag.heap_free),
            'mailbox_rejected_command': int(diag.mailbox_rejected_command),
            'mailbox_rejected_policy': int(diag.mailbox_rejected_policy),
            'publish_fail': int(diag.publish_fail),
            'imu_publish_fail': int(diag.imu_publish_fail),
            'motor_rt_overrun_count': int(diag.motor_rt_overrun_count),
            'rx_hw_lost': [int(v) for v in diag.rx_hw_lost],
            'tx_frame_count': [int(v) for v in diag.tx_frame_count],
            'bus_off_count': [int(v) for v in diag.bus_off_count],
            'p0_rearm': int(diag.p0_rearm),
            'can4': {
                k: int(getattr(diag, f'can4_{k}'))
                for k in (
                    'stage', 'trec', 'spi_errors', 'crc_errors',
                    'reinit_attempts', 'power_cycles', 'tx_stalls', 'tx_flushes',
                )
            },
        },
        'last_error': int(msg.last_error),
        'last_error_motor': int(msg.last_error_motor),
        'firmware_values_valid': bool(msg.firmware_values_valid),
        'firmware_values': [int(v) for v in msg.firmware_values],
        'firmware_unsaved': bool(msg.firmware_unsaved),
        'imu_ready': bool(msg.imu_ready),
        'imu_gyro_calibrated': bool(msg.imu_gyro_calibrated),
        'imu_gyro_bias': [_finite_float(v) for v in msg.imu_gyro_bias],
    }


def _neck_state_to_dict(msg: Any) -> dict[str, Any]:
    return {
        'header': _header_to_dict(msg.header),
        'session_id': int(msg.session_id),
        'tick_ms': int(msg.tick_ms),
        'sequence': int(msg.sequence),
        'startup_state': int(msg.startup_state),
        'startup_epoch': int(msg.startup_epoch),
        'fault_axis': int(msg.fault_axis),
        'fault_code': int(msg.fault_code),
        'fault_latched': bool(msg.fault_latched),
        'service_busy': bool(msg.service_busy),
        'detected_mask': int(msg.detected_mask),
        'online_mask': int(msg.online_mask),
        'checked_mask': int(msg.checked_mask),
        'enabled_mask': int(msg.enabled_mask),
        'position_valid_mask': int(msg.position_valid_mask),
        'current_valid_mask': int(msg.current_valid_mask),
        'moving_mask': int(msg.moving_mask),
        'torque_unknown_mask': int(msg.torque_unknown_mask),
        'released_mask': int(msg.released_mask),
        'clear_no_ack_mask': int(msg.clear_no_ack_mask),
        'position_raw': [int(v) for v in msg.position_raw],
        'target_raw': [int(v) for v in msg.target_raw],
        'current_raw': [int(v) for v in msg.current_raw],
        'position_age_ms': [int(v) for v in msg.position_age_ms],
        'servo_error': [int(v) for v in msg.servo_error],
        'bus_tx_errors': int(msg.bus_tx_errors),
        'bus_timeouts': int(msg.bus_timeouts),
        'bus_bad_replies': int(msg.bus_bad_replies),
        'uart_rx_overflows': int(msg.uart_rx_overflows),
        'uart_errors': int(msg.uart_errors),
    }


@dataclass(slots=True)
class EventItem:
    """Lossless event entry from /motor/events."""

    seq: int
    received_mono: float
    payload: dict[str, Any]


CHANNEL_TOPICS: dict[str, tuple[str, str]] = {
    'telemetry:control': ('/control/status', 'std_msgs/msg/String'),
    'telemetry:transmission': ('/robot_transmission/status', 'std_msgs/msg/String'),
    'telemetry:bench': ('/bench/status', 'std_msgs/msg/String'),
    'telemetry:sim_position': ('/robot_sim/position_status', 'std_msgs/msg/String'),
    'telemetry:playback': ('/playback/status', 'bench_msgs/msg/PlaybackStatus'),
    'telemetry:joints': ('/joint_states', 'sensor_msgs/msg/JointState'),
    'telemetry:imu': ('/imu/data', 'sensor_msgs/msg/Imu'),
    'telemetry:imu_temp': ('/imu/temp_raw', 'sensor_msgs/msg/Temperature'),
    'telemetry:motor_motion': ('/motor/motion', 'firmware_msgs/msg/MotorMotionStateArray'),
    'telemetry:motor_state': ('/motor/state', 'firmware_msgs/msg/MotorSystemState'),
    'telemetry:neck_state': ('/neck/state', 'firmware_msgs/msg/NeckServoState'),
    'telemetry:neck_status': ('/neck/status', 'std_msgs/msg/String'),
    'telemetry:events': ('/motor/events', 'firmware_msgs/msg/MotorEvent'),
}


def _has_robot_sim() -> bool:
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('robot_sim')
        return True
    except Exception:
        return False


class RosGatewayProtocol(Protocol):
    """Protocol implemented by both RosGatewayThread and MockRosGateway."""

    def start(self) -> None: ...
    def stop(self) -> None: ...
    def is_ready(self) -> bool: ...
    def set_lease_state_callback(self, callback: Callable[[dict[str, Any]], None] | None) -> None: ...
    def publish_stop(self) -> bool: ...
    def publish_neck_stop(self) -> bool: ...
    def publish_neck_center_raw(self) -> bool: ...
    def publish_joint_target(
        self,
        topic: str,
        names: list[str],
        positions: list[float],
        velocities: list[float],
        efforts: list[float],
        stamp_ns: int | None = None,
        frame_id: str = '',
    ) -> bool: ...
    def publish_trajectory(
        self,
        joint_names: list[str],
        points: list[dict[str, Any]],
        stamp_ns: int | None = None,
        frame_id: str = '',
    ) -> bool: ...
    def call_service(
        self,
        service_name: str,
        service_type: str,
        request_dict: dict[str, Any],
        timeout_s: float = 8.0,
        *,
        pre_send_guard: Callable[[], dict[str, Any] | None] | None = None,
    ) -> dict[str, Any]: ...
    def send_play_action(
        self,
        goal_dict: dict[str, Any],
        *,
        initial_wait_s: float = 2.5,
    ) -> dict[str, Any]: ...
    def latest_channel(self, channel: str) -> tuple[TopicSnapshot | None, int, float]: ...
    def is_playback_publisher_alive(self) -> bool: ...
    def events_since(self, last_seq: int) -> list[EventItem]: ...
    def topic_health(self) -> dict[str, TopicHealth]: ...


class _ChannelStore:
    """Thread-safe snapshot + rolling Hz store shared by RosGatewayThread and MockRosGateway."""

    def __init__(self, *, enable_sim: bool = True) -> None:
        self._lock = threading.Lock()
        self._channels: dict[str, tuple[str, str]] = {
            ch: spec
            for ch, spec in CHANNEL_TOPICS.items()
            if enable_sim or ch != 'telemetry:sim_position'
        }
        self._snapshots: dict[str, TopicSnapshot] = {}
        self._rx_counts: dict[str, int] = {ch: 0 for ch in self._channels}
        self._rx_times: dict[str, collections.deque[float]] = {
            ch: collections.deque() for ch in self._channels
        }
        self._events: collections.deque[EventItem] = collections.deque(maxlen=512)
        self._event_seq = 0

    def record_snapshot(
        self,
        channel: str,
        payload: dict[str, Any],
        *,
        ros_stamp_ns: int | None = None,
    ) -> TopicSnapshot:
        now = time.monotonic()
        stamp_ns = ros_stamp_ns if ros_stamp_ns is not None else time.time_ns()
        with self._lock:
            count = self._rx_counts.get(channel, 0) + 1
            self._rx_counts[channel] = count
            dq = self._rx_times.setdefault(channel, collections.deque())
            dq.append(now)
            cutoff = now - 1.0
            while dq and dq[0] < cutoff:
                dq.popleft()
            snap = TopicSnapshot(
                seq=count,
                received_mono=now,
                ros_stamp_ns=stamp_ns,
                payload=payload,
            )
            self._snapshots[channel] = snap
            return snap

    def record_lazy_snapshot(
        self,
        channel: str,
        raw_msg: Any,
        converter: Callable[[Any], dict[str, Any]],
        *,
        ros_stamp_ns: int | None = None,
    ) -> TopicSnapshot:
        now = time.monotonic()
        stamp_ns = ros_stamp_ns if ros_stamp_ns is not None else time.time_ns()
        with self._lock:
            count = self._rx_counts.get(channel, 0) + 1
            self._rx_counts[channel] = count
            dq = self._rx_times.setdefault(channel, collections.deque())
            dq.append(now)
            cutoff = now - 1.0
            while dq and dq[0] < cutoff:
                dq.popleft()
            snap = TopicSnapshot(
                seq=count,
                received_mono=now,
                ros_stamp_ns=stamp_ns,
                payload=None,
                _raw_msg=raw_msg,
                _converter=converter,
            )
            self._snapshots[channel] = snap
            return snap

    def record_event(self, payload: dict[str, Any]) -> EventItem:
        now = time.monotonic()
        with self._lock:
            self._rx_counts['telemetry:events'] = self._rx_counts.get('telemetry:events', 0) + 1
            dq = self._rx_times.setdefault('telemetry:events', collections.deque())
            dq.append(now)
            cutoff = now - 1.0
            while dq and dq[0] < cutoff:
                dq.popleft()
            self._event_seq += 1
            item = EventItem(seq=self._event_seq, received_mono=now, payload=payload)
            self._events.append(item)
            return item

    def latest_channel(self, channel: str) -> tuple[TopicSnapshot | None, int, float]:
        now = time.monotonic()
        raw_msg = None
        converter = None
        with self._lock:
            dq = self._rx_times.get(channel)
            if dq is not None:
                cutoff = now - 1.0
                while dq and dq[0] < cutoff:
                    dq.popleft()
                hz = float(len(dq))
            else:
                hz = 0.0
            rx_count = self._rx_counts.get(channel, 0)
            snap = self._snapshots.get(channel)
            if snap is not None and snap.payload is None and snap._raw_msg is not None and snap._converter is not None:
                raw_msg = snap._raw_msg
                converter = snap._converter
        if raw_msg is not None and converter is not None and snap is not None:
            payload = converter(raw_msg)
            with self._lock:
                if snap.payload is None:
                    snap.payload = payload
                    snap._raw_msg = None
                    snap._converter = None
        return snap, rx_count, hz

    def events_since(self, last_seq: int) -> list[EventItem]:
        with self._lock:
            return [item for item in self._events if item.seq > last_seq]

    def topic_health(self) -> dict[str, TopicHealth]:
        now = time.monotonic()
        out: dict[str, TopicHealth] = {}
        with self._lock:
            for ch, (topic, _msg_type) in self._channels.items():
                dq = self._rx_times[ch]
                cutoff = now - 1.0
                while dq and dq[0] < cutoff:
                    dq.popleft()
                snap = self._snapshots.get(ch)
                age_ms: float | None = None
                if ch == 'telemetry:events' and self._events:
                    age_ms = round(max(0.0, (now - self._events[-1].received_mono) * 1000.0), 2)
                elif snap is not None:
                    age_ms = round(max(0.0, (now - snap.received_mono) * 1000.0), 2)
                out[ch] = TopicHealth(
                    topic=topic,
                    channel=ch,
                    rx_count=self._rx_counts[ch],
                    rx_hz=float(len(dq)),
                    age_ms=age_ms,
                )
        return out


@dataclass
class RecordedPublish:
    topic: str
    payload: dict[str, Any]


@dataclass
class RecordedServiceCall:
    service: str
    service_type: str
    request: dict[str, Any]


class MockRosGateway:
    """In-memory RosGatewayProtocol double for deterministic unit and API tests."""

    def __init__(self, *, enable_sim: bool = True) -> None:
        self.started = False
        self.stopped = False
        self.client_counts: list[int] = []
        self.stop_count = 0
        self.publishes: list[RecordedPublish] = []
        self.service_calls: list[RecordedServiceCall] = []
        self.action_calls: list[dict[str, Any]] = []
        self.events_log: list[str] = []
        self._store = _ChannelStore(enable_sim=enable_sim)
        self._service_handlers: dict[str, Callable[[dict[str, Any]], dict[str, Any]]] = {}
        self._play_action_handler: Callable[[dict[str, Any]], dict[str, Any]] | None = None
        self._lease_state_cb: Callable[[dict[str, Any]], None] | None = None
        self._mock_arbiter = None
        self.playback_publisher_alive = True

    def configure_mock_arbiter(self, *, ttl_s: float = 10.0, pin: str | None = None) -> None:
        """Attach an in-memory mock control_arbiter for unit tests without ROS 2."""
        from .lease import ControlLeaseManager, LeaseAuthError, LeaseConflictError

        def _state_dict(st) -> dict[str, Any]:
            return {
                'owner_id': st.owner_id or '',
                'owner_label': st.owner_label or '',
                'owner_source': st.owner_source or '',
                'acquired_at_ms': st.acquired_at_ms or 0,
                'expires_at_ms': st.expires_at_ms or 0,
                'active_controllers': st.active_controllers,
                'pin_required': st.pin_required,
                'epoch': st.epoch,
            }

        def _on_state(st) -> None:
            if self._lease_state_cb is not None:
                self._lease_state_cb(_state_dict(st))

        mgr = ControlLeaseManager(
            ttl_s=ttl_s,
            pin=pin,
            on_active_count_changed=lambda c: self.publish_client_count(c),
            on_stop_requested=lambda _r: self.publish_stop(),
            on_state_changed=_on_state,
        )
        self._mock_arbiter = mgr

        def _acquire(req: dict[str, Any]) -> dict[str, Any]:
            try:
                st, tok, preempted = mgr.acquire(
                    str(req.get('client_id') or ''),
                    str(req.get('label') or ''),
                    force=bool(req.get('force', False)),
                    pin=str(req.get('pin') or '') or None,
                )
                d = _state_dict(st)
                d['owner_source'] = str(req.get('source') or '')
                return {'ok': True, 'error_code': '', 'error_message': '', 'lease': d, 'token': tok, 'preempted_previous': preempted}
            except LeaseAuthError as exc:
                return {'ok': False, 'error_code': 'invalid_pin', 'error_message': str(exc), 'lease': _state_dict(mgr.snapshot()), 'token': '', 'preempted_previous': False}
            except LeaseConflictError as exc:
                return {'ok': False, 'error_code': 'conflict', 'error_message': str(exc), 'lease': _state_dict(exc.current), 'token': '', 'preempted_previous': False}

        def _heartbeat(req: dict[str, Any]) -> dict[str, Any]:
            ok = mgr.heartbeat(str(req.get('client_id') or ''), str(req.get('token') or ''))
            return {
                'ok': ok,
                'error_code': '' if ok else 'lease_required',
                'error_message': '' if ok else '未持有控制权或租约已过期',
                'lease': _state_dict(mgr.snapshot()),
            }

        def _release(req: dict[str, Any]) -> dict[str, Any]:
            try:
                st = mgr.release(str(req.get('client_id') or ''), str(req.get('token') or ''))
                return {'ok': True, 'error_code': '', 'error_message': '', 'lease': _state_dict(st)}
            except LeaseAuthError as exc:
                return {'ok': False, 'error_code': 'lease_required', 'error_message': str(exc), 'lease': _state_dict(mgr.snapshot())}

        self._service_handlers.setdefault('/control/lease/acquire', _acquire)
        self._service_handlers.setdefault('/control/lease/heartbeat', _heartbeat)
        self._service_handlers.setdefault('/control/lease/release', _release)

    def tick_mock_arbiter(self) -> bool:
        if self._mock_arbiter is not None:
            return bool(self._mock_arbiter.expire_if_needed())
        return False

    def set_lease_state_callback(self, callback: Callable[[dict[str, Any]], None] | None) -> None:
        self._lease_state_cb = callback

    def start(self) -> None:
        self.started = True
        self.stopped = False
        self.publish_client_count(0)

    def stop(self) -> None:
        self.publish_client_count(0)
        self.stopped = True

    def is_ready(self) -> bool:
        return self.started and not self.stopped

    def publish_client_count(self, count: int) -> bool:
        self.client_counts.append(int(count))
        self.events_log.append(f'count:{count}')
        return True

    @property
    def neck_stop_epoch(self) -> int:
        return int(getattr(self, '_neck_stop_epoch', 0))

    @property
    def neck_boot_id(self) -> str:
        return str(getattr(self, '_neck_boot_id', ''))

    def publish_stop(self) -> bool:
        self.stop_count += 1
        self._neck_stop_epoch = int(getattr(self, '_neck_stop_epoch', 0)) + 1
        self.events_log.append('stop')
        return True

    def publish_neck_stop(self) -> bool:
        self._neck_stop_epoch = int(getattr(self, '_neck_stop_epoch', 0)) + 1
        self.publishes.append(RecordedPublish(topic='/neck/stop', payload={}))
        self.events_log.append('neck_stop')
        return True

    def publish_neck_center_raw(self) -> bool:
        self.publishes.append(RecordedPublish(topic='/neck/center_raw', payload={}))
        self.events_log.append('neck_center_raw')
        return True

    def publish_joint_target(
        self,
        topic: str,
        names: list[str],
        positions: list[float],
        velocities: list[float],
        efforts: list[float],
        stamp_ns: int | None = None,
        frame_id: str = '',
        *,
        neck_epoch: int | None = None,
        neck_boot_id: str | None = None,
    ) -> bool:
        clean_positions = _require_finite_floats(positions, 'positions')
        clean_velocities = _require_finite_floats(velocities, 'velocities')
        clean_efforts = _require_finite_floats(efforts, 'efforts')
        if topic == '/neck/joint_target':
            cur_epoch = int(getattr(self, '_neck_stop_epoch', 0))
            cur_boot = str(getattr(self, '_neck_boot_id', ''))
            if neck_epoch is not None and (isinstance(neck_epoch, bool) or int(neck_epoch) != cur_epoch):
                return False
            if cur_boot and neck_boot_id is not None and neck_boot_id != cur_boot:
                return False
            if neck_epoch is None and cur_epoch > 0 and (stamp_ns is None or stamp_ns <= 0):
                return False
        self.publishes.append(RecordedPublish(
            topic=topic,
            payload={
                'names': list(names),
                'positions': clean_positions,
                'velocities': clean_velocities,
                'efforts': clean_efforts,
                'stamp_ns': stamp_ns,
                'frame_id': str(frame_id or ''),
                'neck_epoch': neck_epoch,
                'neck_boot_id': neck_boot_id,
            },
        ))
        return True

    def publish_trajectory(
        self,
        joint_names: list[str],
        points: list[dict[str, Any]],
        stamp_ns: int | None = None,
        frame_id: str = '',
    ) -> bool:
        clean_points: list[dict[str, Any]] = []
        for pt in points:
            _require_duration_ns(pt)
            clean_points.append({
                **pt,
                'positions': _require_finite_floats(pt.get('positions', []), 'positions'),
                'velocities': _require_finite_floats(pt.get('velocities', []), 'velocities'),
                'accelerations': _require_finite_floats(pt.get('accelerations', []), 'accelerations'),
                'effort': _require_finite_floats(pt.get('effort', []), 'effort'),
            })
        self.publishes.append(RecordedPublish(
            topic='/control/trajectory',
            payload={
                'joint_names': list(joint_names),
                'points': clean_points,
                'stamp_ns': stamp_ns,
                'frame_id': str(frame_id or ''),
            },
        ))
        return True

    def register_service_handler(
        self,
        service_name: str,
        handler: Callable[[dict[str, Any]], dict[str, Any]],
    ) -> None:
        self._service_handlers[service_name] = handler

    def call_service(
        self,
        service_name: str,
        service_type: str,
        request_dict: dict[str, Any],
        timeout_s: float = 8.0,
        *,
        pre_send_guard: Callable[[], dict[str, Any] | None] | None = None,
    ) -> dict[str, Any]:
        if pre_send_guard is not None:
            rejected = pre_send_guard()
            if rejected is not None:
                return rejected
        self.service_calls.append(RecordedServiceCall(
            service=service_name,
            service_type=service_type,
            request=dict(request_dict),
        ))
        handler = self._service_handlers.get(service_name)
        if handler is not None:
            return handler(request_dict)
        return {'ok': True}

    def register_play_action_handler(
        self,
        handler: Callable[[dict[str, Any]], dict[str, Any]],
    ) -> None:
        self._play_action_handler = handler

    def send_play_action(
        self,
        goal_dict: dict[str, Any],
        *,
        initial_wait_s: float = 2.5,
    ) -> dict[str, Any]:
        del initial_wait_s
        self.action_calls.append(dict(goal_dict))
        if self._play_action_handler is not None:
            return self._play_action_handler(goal_dict)
        return {
            'kind': 'feedback',
            'status': {
                'run_id': 'mock-run-1',
                'phase': 'playing',
                'kind': str(goal_dict.get('kind') or 'action'),
                'action_name': str(goal_dict.get('action_name') or ''),
                'source': str(goal_dict.get('source') or ''),
                'owner_id': str(goal_dict.get('client_id') or ''),
                'model': str(goal_dict.get('model') or ''),
                'speed': float(goal_dict.get('speed') or 1.0),
                'loop': bool(goal_dict.get('loop', False)),
                'return_to_zero': bool(goal_dict.get('return_to_zero', False)),
                'regions': list(goal_dict.get('regions') or []),
                'round': 1,
                'segment_index': 1,
                'trajectory_id': 1,
                'duration_ms': 1000,
                'elapsed_ms': 0,
                'progress': 0.0,
                'detail': 'mock playing',
                'error_code': '',
                'error_message': '',
                'unprotected_motor_ids': [],
                'updated_at_ms': int(time.time() * 1000),
            },
        }

    def inject_channel(
        self,
        channel: str,
        payload: dict[str, Any],
        *,
        ros_stamp_ns: int | None = None,
        raw_bytes: bytes | None = None,
    ) -> TopicSnapshot:
        del raw_bytes
        return self._store.record_snapshot(channel, payload, ros_stamp_ns=ros_stamp_ns)

    def inject_event(self, payload: dict[str, Any]) -> EventItem:
        return self._store.record_event(payload)

    def latest_channel(self, channel: str) -> tuple[TopicSnapshot | None, int, float]:
        return self._store.latest_channel(channel)

    def is_playback_publisher_alive(self) -> bool:
        return bool(self.playback_publisher_alive)

    def events_since(self, last_seq: int) -> list[EventItem]:
        return self._store.events_since(last_seq)

    def topic_health(self) -> dict[str, TopicHealth]:
        return self._store.topic_health()


class RosGatewayThread:
    """Runs an isolated rclpy Context + SingleThreadedExecutor on a daemon thread."""

    def __init__(self, node_name: str = 'web_host_bff', *, enable_sim: bool | None = None) -> None:
        self._node_name = node_name
        self._enable_sim = _has_robot_sim() if enable_sim is None else bool(enable_sim)
        self._stop_event = threading.Event()
        self._ready_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._start_error: BaseException | None = None

        self._pub_lock = threading.Lock()
        self._client_lock = threading.Lock()
        self._closed = False

        self._ctx = None
        self._node = None
        self._executor = None
        self._cb_group = None
        self._clients: dict[tuple[str, str], Any] = {}
        self._play_action_client: Any = None
        self._lease_state_cb: Callable[[dict[str, Any]], None] | None = None

        self._client_count_pub = None
        self._stop_pub = None
        self._neck_stop_pub = None
        self._neck_center_raw_pub = None
        self._joint_target_pubs: dict[str, Any] = {}
        self._merged_joints: dict[str, tuple[float, float, float, float]] = {}
        self._joints_lock = threading.Lock()
        self._trajectory_pub = None

        self._Int32 = None
        self._Empty = None
        self._JointState = None
        self._JointTrajectory = None
        self._JointTrajectoryPoint = None

        self._store = _ChannelStore(enable_sim=self._enable_sim)
        self._last_control_stamp_ns: int = 0
        self._last_control_stamp_by_topic: dict[str, int] = {}
        self._neck_stop_floor_ns: int = 0
        self._neck_stop_epoch: int = 0
        self._neck_boot_id: str = ''
        self._neck_stop_pending: bool = False
        self._neck_stop_expected_min_epoch: int = 0
        self._neck_stop_epoch_cb: Callable[[int, str], None] | None = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._ready_event.clear()
        self._start_error = None
        self._closed = False
        self._thread = threading.Thread(
            target=self._run,
            name=f'{self._node_name}_rclpy',
            daemon=True,
        )
        self._thread.start()
        if not self._ready_event.wait(timeout=5.0):
            raise RuntimeError('rclpy gateway thread startup timed out')
        if self._start_error is not None:
            raise RuntimeError('rclpy gateway thread failed to start') from self._start_error

    def stop(self) -> None:
        thread = self._thread
        if thread is None:
            return
        self._stop_event.set()
        with self._pub_lock:
            self._closed = True
            executor = self._executor
        if executor is not None:
            try:
                executor.wake()
            except Exception:
                pass
        thread.join(timeout=5.0)
        self._thread = None

    def is_ready(self) -> bool:
        return (
            self._ready_event.is_set()
            and not self._closed
            and self._thread is not None
            and self._thread.is_alive()
        )

    def latest_channel(self, channel: str) -> tuple[TopicSnapshot | None, int, float]:
        return self._store.latest_channel(channel)

    def is_playback_publisher_alive(self) -> bool:
        with self._pub_lock:
            node = self._node
            if self._closed or node is None:
                return False
        try:
            return int(node.count_publishers('/playback/status')) > 0
        except Exception:
            return False

    def events_since(self, last_seq: int) -> list[EventItem]:
        return self._store.events_since(last_seq)

    def topic_health(self) -> dict[str, TopicHealth]:
        return self._store.topic_health()

    def set_lease_state_callback(self, callback: Callable[[dict[str, Any]], None] | None) -> None:
        self._lease_state_cb = callback

    def set_neck_stop_epoch_callback(self, callback: Callable[[int, str], None] | None) -> None:
        self._neck_stop_epoch_cb = callback

    def sync_neck_stop_epoch(self, reported_epoch: int, reported_boot_id: str = '') -> None:
        if isinstance(reported_epoch, bool) or not isinstance(reported_epoch, int) or reported_epoch < 0:
            return
        clean_boot = reported_boot_id.strip() if isinstance(reported_boot_id, str) else ''
        cb = None
        changed = False
        out_epoch = 0
        out_boot = ''
        with self._pub_lock:
            cur = int(getattr(self, '_neck_stop_epoch', 0))
            cur_boot = str(getattr(self, '_neck_boot_id', ''))
            pending = bool(getattr(self, '_neck_stop_pending', False))
            exp_min = int(getattr(self, '_neck_stop_expected_min_epoch', 0))
            if clean_boot and clean_boot != cur_boot:
                # Controller started or restarted: adopt authoritative boot_id & stop_epoch.
                self._neck_boot_id = clean_boot
                self._neck_stop_epoch = reported_epoch
                self._neck_stop_pending = False
                self._neck_stop_expected_min_epoch = reported_epoch
                if cur_boot or reported_epoch > 0:
                    self._neck_stop_floor_ns = max(int(getattr(self, '_neck_stop_floor_ns', 0)), self._now_ns())
                changed = True
            elif pending:
                if reported_epoch >= exp_min:
                    self._neck_stop_epoch = reported_epoch
                    self._neck_stop_pending = False
                    self._neck_stop_expected_min_epoch = reported_epoch
                    self._neck_stop_floor_ns = max(int(getattr(self, '_neck_stop_floor_ns', 0)), self._now_ns())
                    changed = True
            elif reported_epoch > cur:
                self._neck_stop_epoch = reported_epoch
                self._neck_stop_expected_min_epoch = reported_epoch
                self._neck_stop_floor_ns = max(int(getattr(self, '_neck_stop_floor_ns', 0)), self._now_ns())
                changed = True
            if changed:
                out_epoch = self._neck_stop_epoch
                out_boot = self._neck_boot_id
                cb = getattr(self, '_neck_stop_epoch_cb', None)
        if changed and cb is not None:
            try:
                cb(out_epoch, out_boot)
            except Exception:
                pass

    @property
    def neck_stop_epoch(self) -> int:
        return int(getattr(self, '_neck_stop_epoch', 0))

    @property
    def neck_boot_id(self) -> str:
        return str(getattr(self, '_neck_boot_id', ''))

    def _now_ns(self) -> int:
        if self._node is not None:
            return int(self._node.get_clock().now().nanoseconds)
        return time.time_ns()

    def _advance_neck_stop_barrier(self) -> None:
        now_ns = self._now_ns()
        cur = int(getattr(self, '_neck_stop_epoch', 0))
        prev_exp = int(getattr(self, '_neck_stop_expected_min_epoch', 0))
        self._neck_stop_pending = True
        self._neck_stop_expected_min_epoch = max(prev_exp + 1 if prev_exp > cur else cur + 1, cur + 1)
        last_neck = int(self._last_control_stamp_by_topic.get('/neck/joint_target', 0))
        self._neck_stop_floor_ns = max(
            int(getattr(self, '_neck_stop_floor_ns', 0)),
            now_ns,
            last_neck + 1 if last_neck > 0 else 0,
        )

    def publish_stop(self) -> bool:
        with self._client_lock, self._pub_lock:
            if self._closed or self._stop_pub is None or self._Empty is None:
                return False
            self._advance_neck_stop_barrier()
            self._stop_pub.publish(self._Empty())
            return True

    def publish_neck_stop(self) -> bool:
        with self._client_lock, self._pub_lock:
            if self._closed or self._neck_stop_pub is None or self._Empty is None:
                return False
            self._advance_neck_stop_barrier()
            self._neck_stop_pub.publish(self._Empty())
            return True

    def publish_neck_center_raw(self) -> bool:
        with self._client_lock, self._pub_lock:
            if self._closed or self._neck_center_raw_pub is None or self._Empty is None:
                return False
            self._neck_center_raw_pub.publish(self._Empty())
            return True

    def _fresh_control_stamp_ns(
        self,
        stamp_ns: int | None,
        *,
        monotonic: bool = False,
        max_age_ns: int = 250_000_000,
        topic: str = '/control/joint_target',
    ) -> int:
        now_ns = self._now_ns()
        chosen = stamp_ns if (stamp_ns is not None and stamp_ns > 0) else 0
        if chosen <= 0 or not (-30_000_000 <= now_ns - chosen <= max_age_ns):
            chosen = now_ns
        if monotonic:
            last_for_topic = self._last_control_stamp_by_topic.get(topic, 0)
            if topic == '/control/joint_target':
                last_for_topic = max(last_for_topic, self._last_control_stamp_ns)
            chosen = max(chosen, last_for_topic + 1)
            self._last_control_stamp_by_topic[topic] = chosen
            if topic == '/control/joint_target':
                self._last_control_stamp_ns = chosen
        return chosen

    def _fill_stamp(self, msg: Any, stamp_ns: int | None) -> None:
        if stamp_ns is not None and stamp_ns > 0:
            msg.header.stamp.sec = int(stamp_ns // 1_000_000_000)
            msg.header.stamp.nanosec = int(stamp_ns % 1_000_000_000)
        elif self._node is not None:
            msg.header.stamp = self._node.get_clock().now().to_msg()

    def publish_joint_target(
        self,
        topic: str,
        names: list[str],
        positions: list[float],
        velocities: list[float],
        efforts: list[float],
        stamp_ns: int | None = None,
        frame_id: str = '',
        *,
        neck_epoch: int | None = None,
        neck_boot_id: str | None = None,
    ) -> bool:
        clean_positions = _require_finite_floats(positions, 'positions')
        clean_velocities = _require_finite_floats(velocities, 'velocities')
        clean_efforts = _require_finite_floats(efforts, 'efforts')
        with self._pub_lock:
            pub = self._joint_target_pubs.get(topic)
            if self._closed or pub is None or self._JointState is None:
                return False
            if topic == '/neck/joint_target':
                if bool(getattr(self, '_neck_stop_pending', False)):
                    # Stop barrier awaiting authoritative confirmation from neck_controller /neck/status.
                    return False
                now_ns = self._now_ns()
                cur_epoch = int(getattr(self, '_neck_stop_epoch', 0))
                cur_boot = str(getattr(self, '_neck_boot_id', ''))
                stop_floor = int(getattr(self, '_neck_stop_floor_ns', 0))
                if neck_epoch is not None:
                    if not cur_boot:
                        # Do not emit epoch-gated neck targets before learning controller's boot_id.
                        return False
                    if isinstance(neck_epoch, bool) or int(neck_epoch) != cur_epoch:
                        return False
                    if not isinstance(neck_boot_id, str) or neck_boot_id != cur_boot:
                        return False
                    # Cross-channel epoch + boot_id verified: stamp strictly with host clock
                    # and embed neck_epoch:<N>:<boot_id> so neck_controller enforces exact match.
                    last_neck = int(self._last_control_stamp_by_topic.get(topic, 0))
                    stamp_ns = max(now_ns, last_neck + 1)
                    self._last_control_stamp_by_topic[topic] = stamp_ns
                    frame_id = f'neck_epoch:{int(neck_epoch)}:{cur_boot}'
                else:
                    # Without explicit cross-channel neck_epoch: forbid future stamps, forbid unstamped
                    # targets, and never refresh stale stamps forward across a stop barrier.
                    if stamp_ns is not None and stamp_ns > now_ns:
                        return False
                    if stamp_ns is None or stamp_ns <= 0:
                        return False
                    if stop_floor > 0 and stamp_ns <= stop_floor:
                        return False
                    if stamp_ns > self._last_control_stamp_by_topic.get(topic, 0):
                        self._last_control_stamp_by_topic[topic] = stamp_ns
            elif topic == '/control/joint_target':
                stamp_ns = self._fresh_control_stamp_ns(stamp_ns, monotonic=True, topic=topic)
            msg = self._JointState()
            self._fill_stamp(msg, stamp_ns)
            msg.header.frame_id = str(frame_id or '')
            msg.name = list(names)
            msg.position = clean_positions
            msg.velocity = clean_velocities
            msg.effort = clean_efforts
            pub.publish(msg)
            return True

    def publish_trajectory(
        self,
        joint_names: list[str],
        points: list[dict[str, Any]],
        stamp_ns: int | None = None,
        frame_id: str = '',
    ) -> bool:
        with self._pub_lock:
            if (
                self._closed
                or self._trajectory_pub is None
                or self._JointTrajectory is None
                or self._JointTrajectoryPoint is None
            ):
                return False
            msg = self._JointTrajectory()
            msg.header.frame_id = str(frame_id or '')
            msg.joint_names = list(joint_names)
            built = []
            for pt in points:
                p = self._JointTrajectoryPoint()
                p.positions = _require_finite_floats(pt.get('positions', []), 'positions')
                p.velocities = _require_finite_floats(pt.get('velocities', []), 'velocities')
                p.accelerations = _require_finite_floats(pt.get('accelerations', []), 'accelerations')
                p.effort = _require_finite_floats(pt.get('effort', []), 'effort')
                ns = _require_duration_ns(pt)
                p.time_from_start.sec = ns // 1_000_000_000
                p.time_from_start.nanosec = ns % 1_000_000_000
                built.append(p)
            msg.points = built
            if built:
                stamp_ns = self._fresh_control_stamp_ns(
                    stamp_ns, monotonic=False, max_age_ns=50_000_000,
                )
            self._fill_stamp(msg, stamp_ns)
            self._trajectory_pub.publish(msg)
            return True

    def call_service(
        self,
        service_name: str,
        service_type: str,
        request_dict: dict[str, Any],
        timeout_s: float = 8.0,
        *,
        pre_send_guard: Callable[[], dict[str, Any] | None] | None = None,
    ) -> dict[str, Any]:
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.set_message import set_message_fields
        from rosidl_runtime_py.utilities import get_service

        srv_cls = get_service(service_type)
        key = (service_name, service_type)
        with self._client_lock:
            if self._closed or self._node is None or self._stop_event.is_set():
                raise RuntimeError('ROS 网关尚未就绪')
            client = self._clients.get(key)
            if client is None:
                client = self._node.create_client(
                    srv_cls, service_name, callback_group=self._cb_group,
                )
                self._clients[key] = client
        wait_s = min(2.0, max(0.2, float(timeout_s)))
        if not client.wait_for_service(timeout_sec=wait_s):
            raise TimeoutError(f'服务不可用: {service_name}')

        req = srv_cls.Request()
        if request_dict:
            set_message_fields(req, request_dict)
        done = threading.Event()
        with self._client_lock:
            if self._closed or self._node is None or self._stop_event.is_set():
                raise RuntimeError('ROS 网关正在关闭')
            if pre_send_guard is not None:
                rejected = pre_send_guard()
                if rejected is not None:
                    return rejected
            future = client.call_async(req)
        future.add_done_callback(lambda _f: done.set())
        deadline = time.monotonic() + max(0.2, float(timeout_s))
        try:
            while not done.is_set():
                if self._stop_event.is_set():
                    raise RuntimeError('ROS 网关正在关闭')
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f'服务无响应: {service_name}')
                done.wait(timeout=min(0.1, remaining))
            exc = future.exception()
            if exc is not None:
                raise RuntimeError(f'服务调用失败: {exc}') from exc
            return _to_plain(message_to_ordereddict(future.result()))
        finally:
            if not future.done():
                with self._client_lock:
                    if not self._closed:
                        try:
                            client.remove_pending_request(future)
                        except Exception:
                            pass

    def _make_json_cb(self, channel: str, topic: str, msg_type: str):
        del topic, msg_type

        def _cb(msg: Any) -> None:
            try:
                parsed = json.loads(str(msg.data))
                payload = parsed if isinstance(parsed, dict) else {'data': parsed}
            except Exception:
                payload = {'raw': str(getattr(msg, 'data', ''))}
            self._store.record_snapshot(channel, payload)
            if channel == 'telemetry:neck_status' and isinstance(payload, dict):
                rep_ep = payload.get('stop_epoch')
                rep_boot = payload.get('boot_id')
                if isinstance(rep_ep, int) and not isinstance(rep_ep, bool) and rep_ep >= 0:
                    self.sync_neck_stop_epoch(rep_ep, rep_boot if isinstance(rep_boot, str) else '')
        return _cb

    def send_play_action(
        self,
        goal_dict: dict[str, Any],
        *,
        initial_wait_s: float = 2.5,
    ) -> dict[str, Any]:
        """Send /playback/play_action goal and wait briefly for first active feedback or early result."""
        from bench_msgs.action import PlayAction
        from rclpy.action import ActionClient
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.set_message import set_message_fields

        with self._client_lock:
            if self._closed or self._node is None or self._stop_event.is_set():
                raise RuntimeError('ROS 网关尚未就绪')
            if self._play_action_client is None:
                self._play_action_client = ActionClient(
                    self._node,
                    PlayAction,
                    '/playback/play_action',
                    callback_group=self._cb_group,
                )
            client = self._play_action_client

        if not client.wait_for_server(timeout_sec=min(1.5, max(0.2, float(initial_wait_s)))):
            raise TimeoutError('动作播放服务 /playback/play_action 不可达')

        goal = PlayAction.Goal()
        set_message_fields(goal, goal_dict)

        ready_ev = threading.Event()
        outcome: dict[str, Any] = {}
        goal_run_id = ['']
        lock = threading.Lock()

        def _on_feedback(fb_msg: Any) -> None:
            st = _to_plain(message_to_ordereddict(fb_msg.feedback.status))
            phase = str(st.get('phase') or '')
            if phase in ('converting', 'aligning', 'playing', 'returning'):
                with lock:
                    if not outcome:
                        outcome['kind'] = 'feedback'
                        outcome['status'] = st
                        ready_ev.set()

        def _on_result(res_fut: Any) -> None:
            try:
                wrapped = res_fut.result()
                res_dict = _to_plain(message_to_ordereddict(wrapped.result))
            except Exception as exc:
                res_dict = {'ok': False, 'error_code': 'failed', 'error_message': str(exc)}
            with lock:
                if not outcome:
                    outcome['kind'] = 'result'
                    outcome['result'] = res_dict
                    ready_ev.set()

        def _on_goal_response(goal_fut: Any) -> None:
            try:
                gh = goal_fut.result()
            except Exception as exc:
                with lock:
                    if not outcome:
                        outcome['kind'] = 'result'
                        outcome['result'] = {'ok': False, 'error_code': 'failed', 'error_message': str(exc)}
                        ready_ev.set()
                return
            try:
                goal_run_id[0] = bytes(gh.goal_id.uuid).hex()[:16]
            except Exception:
                pass
            if not gh.accepted:
                with lock:
                    if not outcome:
                        outcome['kind'] = 'result'
                        outcome['result'] = {'ok': False, 'error_code': 'busy', 'error_message': '播放请求被拒绝（并发过载）'}
                        ready_ev.set()
                return
            res_fut = gh.get_result_async()
            res_fut.add_done_callback(_on_result)

        with self._client_lock:
            if self._closed or self._node is None or self._stop_event.is_set():
                raise RuntimeError('ROS 网关正在关闭')
            send_fut = client.send_goal_async(goal, feedback_callback=_on_feedback)
        send_fut.add_done_callback(_on_goal_response)

        ready_ev.wait(timeout=max(0.2, float(initial_wait_s)))
        with lock:
            if outcome:
                return dict(outcome)
            rid = goal_run_id[0]
        return {
            'kind': 'preflight',
            'status': {
                'run_id': rid,
                'phase': 'preflight',
                'kind': str(goal_dict.get('kind') or 'action'),
                'action_name': str(goal_dict.get('action_name') or ''),
                'source': str(goal_dict.get('source') or ''),
                'owner_id': str(goal_dict.get('client_id') or ''),
                'model': str(goal_dict.get('model') or ''),
                'speed': float(goal_dict.get('speed') or 1.0),
                'loop': bool(goal_dict.get('loop', False)),
                'return_to_zero': bool(goal_dict.get('return_to_zero', False)),
                'regions': list(goal_dict.get('regions') or []),
                'round': 0,
                'segment_index': 0,
                'trajectory_id': 0,
                'duration_ms': 0,
                'elapsed_ms': 0,
                'progress': 0.0,
                'detail': '正在预检并启动播放',
                'error_code': '',
                'error_message': '',
                'unprotected_motor_ids': [],
                'updated_at_ms': int(time.time() * 1000),
            },
        }

    def _build_merged_joints_payload(self, ros_stamp: int) -> dict[str, Any]:
        now_mono = time.monotonic()
        stale_cutoff = now_mono - 2.5
        with self._joints_lock:
            stale = [k for k, entry in self._merged_joints.items() if entry[3] < stale_cutoff]
            for stale_name in stale:
                del self._merged_joints[stale_name]
            items = list(self._merged_joints.items())
        return {
            'names': [n for n, _ in items],
            'positions': [e[0] for _, e in items],
            'velocities': [e[1] for _, e in items],
            'efforts': [e[2] for _, e in items],
            'ages_ms': [int(max(0.0, (now_mono - e[3]) * 1000.0)) for _, e in items],
            'ros_stamp_ns': ros_stamp,
        }

    def _on_joint_states(self, msg: Any) -> None:
        # 合并多发布者 /joint_states（如 workbench_control 37 轴 + neck_controller 3 轴），
        # 250 Hz 回调只原地刷新字段，推迟到广播节拍再按需构造 5 个合并列表。
        names = getattr(msg, 'name', None) or ()
        pos = getattr(msg, 'position', None) or ()
        vel = getattr(msg, 'velocity', None) or ()
        eff = getattr(msg, 'effort', None) or ()
        n_pos = len(pos)
        n_vel = len(vel)
        n_eff = len(eff)
        now_mono = time.monotonic()
        with self._joints_lock:
            merged = self._merged_joints
            for idx, name in enumerate(names):
                p = float(pos[idx]) if idx < n_pos else 0.0
                v = float(vel[idx]) if idx < n_vel else 0.0
                e = float(eff[idx]) if idx < n_eff else 0.0
                merged[str(name)] = (p, v, e, now_mono)
        ros_stamp = _stamp_ns(msg)
        self._store.record_lazy_snapshot(
            'telemetry:joints',
            ros_stamp,
            self._build_merged_joints_payload,
            ros_stamp_ns=ros_stamp,
        )

    def _on_imu(self, msg: Any) -> None:
        self._store.record_lazy_snapshot(
            'telemetry:imu', msg, _imu_to_dict, ros_stamp_ns=_stamp_ns(msg),
        )

    def _on_imu_temp(self, msg: Any) -> None:
        payload = {'temperature': float(msg.temperature)}
        self._store.record_snapshot('telemetry:imu_temp', payload)

    def _make_lazy_cb(
        self,
        channel: str,
        topic: str,
        msg_type: str,
        converter: Callable[[Any], dict[str, Any]],
    ):
        del topic, msg_type

        def _cb(msg: Any) -> None:
            self._store.record_lazy_snapshot(channel, msg, converter)
        return _cb

    def _make_rosidl_cb(self, channel: str, topic: str, msg_type: str, *, is_event: bool = False):
        del topic, msg_type
        from rosidl_runtime_py.convert import message_to_ordereddict

        def _cb(msg: Any) -> None:
            payload = _to_plain(message_to_ordereddict(msg))
            if is_event:
                self._store.record_event(payload)
            else:
                self._store.record_snapshot(channel, payload)
        return _cb

    def _run(self) -> None:
        try:
            import rclpy
            from rclpy.callback_groups import ReentrantCallbackGroup
            from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from sensor_msgs.msg import Imu, JointState, Temperature
            from std_msgs.msg import Empty, Int32, String
            from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

            ctx = rclpy.Context()
            rclpy.init(context=ctx, signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node(self._node_name, context=ctx)
            executor = SingleThreadedExecutor(context=ctx)
            executor.add_node(node)
            cb_group = ReentrantCallbackGroup()

            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            sensor_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            with self._pub_lock:
                self._ctx = ctx
                self._node = node
                self._executor = executor
                self._cb_group = cb_group
                self._Int32 = Int32
                self._Empty = Empty
                self._JointState = JointState
                self._JointTrajectory = JointTrajectory
                self._JointTrajectoryPoint = JointTrajectoryPoint

                # /client_count is owned exclusively by control_arbiter (never published by BFF).
                self._client_count_pub = None
                self._stop_pub = node.create_publisher(Empty, '/control/stop', 10)
                self._neck_stop_pub = node.create_publisher(Empty, '/neck/stop', 10)
                self._neck_center_raw_pub = node.create_publisher(Empty, '/neck/center_raw', 10)
                self._joint_target_pubs = {
                    '/control/joint_target': node.create_publisher(JointState, '/control/joint_target', 1),
                    '/neck/joint_target': node.create_publisher(JointState, '/neck/joint_target', 1),
                }
                if self._enable_sim:
                    self._joint_target_pubs['/robot_sim/joint_position_target'] = node.create_publisher(
                        JointState, '/robot_sim/joint_position_target', 1,
                    )
                self._trajectory_pub = node.create_publisher(JointTrajectory, '/control/trajectory', 10)

            node.create_subscription(
                String, '/control/status',
                self._make_json_cb('telemetry:control', '/control/status', 'std_msgs/msg/String'),
                latched, callback_group=cb_group,
            )
            node.create_subscription(
                String, '/robot_transmission/status',
                self._make_json_cb(
                    'telemetry:transmission', '/robot_transmission/status', 'std_msgs/msg/String',
                ),
                latched, callback_group=cb_group,
            )
            node.create_subscription(
                String, '/bench/status',
                self._make_json_cb('telemetry:bench', '/bench/status', 'std_msgs/msg/String'),
                10, callback_group=cb_group,
            )
            node.create_subscription(
                String, '/neck/status',
                self._make_json_cb('telemetry:neck_status', '/neck/status', 'std_msgs/msg/String'),
                latched, callback_group=cb_group,
            )
            if self._enable_sim:
                node.create_subscription(
                    String, '/robot_sim/position_status',
                    self._make_json_cb(
                        'telemetry:sim_position', '/robot_sim/position_status', 'std_msgs/msg/String',
                    ),
                    10, callback_group=cb_group,
                )
            node.create_subscription(
                JointState, '/joint_states', self._on_joint_states, sensor_qos, callback_group=cb_group,
            )
            node.create_subscription(
                Imu, '/imu/data', self._on_imu, sensor_qos, callback_group=cb_group,
            )
            node.create_subscription(
                Temperature, '/imu/temp_raw', self._on_imu_temp, sensor_qos, callback_group=cb_group,
            )

            try:
                from firmware_msgs.msg import MotorEvent, MotorMotionStateArray, MotorSystemState
                node.create_subscription(
                    MotorMotionStateArray, '/motor/motion',
                    self._make_lazy_cb(
                        'telemetry:motor_motion',
                        '/motor/motion',
                        'firmware_msgs/msg/MotorMotionStateArray',
                        _motor_motion_to_dict,
                    ),
                    sensor_qos, callback_group=cb_group,
                )
                node.create_subscription(
                    MotorSystemState, '/motor/state',
                    self._make_lazy_cb(
                        'telemetry:motor_state',
                        '/motor/state',
                        'firmware_msgs/msg/MotorSystemState',
                        _motor_state_to_dict,
                    ),
                    sensor_qos, callback_group=cb_group,
                )
                node.create_subscription(
                    MotorEvent, '/motor/events',
                    self._make_rosidl_cb(
                        'telemetry:events',
                        '/motor/events',
                        'firmware_msgs/msg/MotorEvent',
                        is_event=True,
                    ),
                    64, callback_group=cb_group,
                )
            except ImportError:
                pass

            try:
                from firmware_msgs.msg import NeckServoState
                node.create_subscription(
                    NeckServoState, '/neck/state',
                    self._make_lazy_cb(
                        'telemetry:neck_state',
                        '/neck/state',
                        'firmware_msgs/msg/NeckServoState',
                        _neck_state_to_dict,
                    ),
                    sensor_qos, callback_group=cb_group,
                )
            except ImportError:
                pass

            try:
                from bench_msgs.msg import LeaseState as RosLeaseState, PlaybackStatus as RosPlaybackStatus
                from rosidl_runtime_py.convert import message_to_ordereddict

                def _on_lease_state(msg: Any) -> None:
                    payload = _to_plain(message_to_ordereddict(msg))
                    cb = self._lease_state_cb
                    if cb is not None:
                        try:
                            cb(payload)
                        except Exception:
                            pass

                node.create_subscription(
                    RosLeaseState, '/control/lease/state',
                    _on_lease_state, latched, callback_group=cb_group,
                )
                node.create_subscription(
                    RosPlaybackStatus, '/playback/status',
                    self._make_rosidl_cb(
                        'telemetry:playback',
                        '/playback/status',
                        'bench_msgs/msg/PlaybackStatus',
                    ),
                    latched, callback_group=cb_group,
                )
            except ImportError:
                pass

            self._ready_event.set()
            try:
                while not self._stop_event.is_set() and ctx.ok():
                    executor.spin_once(timeout_sec=0.1)
            except ExternalShutdownException:
                pass
        except BaseException as exc:
            self._start_error = exc
            self._ready_event.set()
        finally:
            with self._client_lock:
                with self._pub_lock:
                    self._closed = True
                    executor = self._executor
                    node = self._node
                    ctx = self._ctx
                    self._client_count_pub = None
                    self._stop_pub = None
                    self._neck_stop_pub = None
                    self._neck_center_raw_pub = None
                    self._joint_target_pubs = {}
                    self._trajectory_pub = None
                    self._executor = None
                    self._node = None
                    self._ctx = None
                self._clients.clear()
                self._play_action_client = None
            if executor is not None:
                try:
                    executor.shutdown()
                except Exception:
                    pass
            if node is not None:
                try:
                    node.destroy_node()
                except Exception:
                    pass
            if ctx is not None:
                try:
                    ctx.try_shutdown()
                except Exception:
                    pass
