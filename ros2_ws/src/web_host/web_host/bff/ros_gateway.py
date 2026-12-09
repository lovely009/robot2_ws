"""Dedicated MultiThreadedExecutor rclpy gateway + MockRosGateway for the BFF."""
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
    'telemetry:joints': ('/joint_states', 'sensor_msgs/msg/JointState'),
    'telemetry:imu': ('/imu/data', 'sensor_msgs/msg/Imu'),
    'telemetry:imu_temp': ('/imu/temp_raw', 'sensor_msgs/msg/Temperature'),
    'telemetry:motor_motion': ('/motor/motion', 'firmware_msgs/msg/MotorMotionStateArray'),
    'telemetry:motor_state': ('/motor/state', 'firmware_msgs/msg/MotorSystemState'),
    'telemetry:neck_state': ('/neck/state', 'firmware_msgs/msg/NeckServoState'),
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
    def publish_client_count(self, count: int) -> bool: ...
    def publish_stop(self) -> bool: ...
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
    ) -> dict[str, Any]: ...
    def latest_channel(self, channel: str) -> tuple[TopicSnapshot | None, int, float]: ...
    def events_since(self, last_seq: int) -> list[EventItem]: ...
    def topic_health(self) -> dict[str, TopicHealth]: ...
    def set_raw_sink(self, sink: Callable[[str, str, bytes, int], None] | None) -> None: ...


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
        self.events_log: list[str] = []
        self._store = _ChannelStore(enable_sim=enable_sim)
        self._service_handlers: dict[str, Callable[[dict[str, Any]], dict[str, Any]]] = {}
        self._sink_lock = threading.Lock()
        self._raw_sink: Callable[[str, str, bytes, int], None] | None = None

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

    def publish_stop(self) -> bool:
        self.stop_count += 1
        self.events_log.append('stop')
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
    ) -> bool:
        clean_positions = _require_finite_floats(positions, 'positions')
        clean_velocities = _require_finite_floats(velocities, 'velocities')
        clean_efforts = _require_finite_floats(efforts, 'efforts')
        self.publishes.append(RecordedPublish(
            topic=topic,
            payload={
                'names': list(names),
                'positions': clean_positions,
                'velocities': clean_velocities,
                'efforts': clean_efforts,
                'stamp_ns': stamp_ns,
                'frame_id': str(frame_id or ''),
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
    ) -> dict[str, Any]:
        self.service_calls.append(RecordedServiceCall(
            service=service_name,
            service_type=service_type,
            request=dict(request_dict),
        ))
        handler = self._service_handlers.get(service_name)
        if handler is not None:
            return handler(request_dict)
        return {'ok': True}

    def inject_channel(
        self,
        channel: str,
        payload: dict[str, Any],
        *,
        ros_stamp_ns: int | None = None,
        raw_bytes: bytes | None = None,
    ) -> TopicSnapshot:
        snap = self._store.record_snapshot(channel, payload, ros_stamp_ns=ros_stamp_ns)
        if raw_bytes is not None and channel in CHANNEL_TOPICS:
            topic, msg_type = CHANNEL_TOPICS[channel]
            with self._sink_lock:
                sink = self._raw_sink
            if sink is not None:
                sink(topic, msg_type, raw_bytes, snap.ros_stamp_ns)
        return snap

    def inject_event(self, payload: dict[str, Any]) -> EventItem:
        return self._store.record_event(payload)

    def latest_channel(self, channel: str) -> tuple[TopicSnapshot | None, int, float]:
        return self._store.latest_channel(channel)

    def events_since(self, last_seq: int) -> list[EventItem]:
        return self._store.events_since(last_seq)

    def topic_health(self) -> dict[str, TopicHealth]:
        return self._store.topic_health()

    def set_raw_sink(self, sink: Callable[[str, str, bytes, int], None] | None) -> None:
        with self._sink_lock:
            self._raw_sink = sink


class RosGatewayThread:
    """Runs an isolated rclpy Context + MultiThreadedExecutor on a daemon thread."""

    def __init__(self, node_name: str = 'web_host_bff', *, enable_sim: bool | None = None) -> None:
        self._node_name = node_name
        self._enable_sim = _has_robot_sim() if enable_sim is None else bool(enable_sim)
        self._stop_event = threading.Event()
        self._ready_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._start_error: BaseException | None = None

        self._pub_lock = threading.Lock()
        self._client_lock = threading.Lock()
        self._sink_lock = threading.Lock()
        self._closed = False

        self._ctx = None
        self._node = None
        self._executor = None
        self._cb_group = None
        self._clients: dict[tuple[str, str], Any] = {}
        self._raw_sink: Callable[[str, str, bytes, int], None] | None = None

        self._client_count_pub = None
        self._stop_pub = None
        self._joint_target_pubs: dict[str, Any] = {}
        self._trajectory_pub = None

        self._Int32 = None
        self._Empty = None
        self._JointState = None
        self._JointTrajectory = None
        self._JointTrajectoryPoint = None
        self._serialize_message = None

        self._store = _ChannelStore(enable_sim=self._enable_sim)
        self._last_control_stamp_ns: int = 0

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
        self.publish_client_count(0)

    def stop(self) -> None:
        thread = self._thread
        if thread is None:
            return
        self.publish_client_count(0)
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

    def set_raw_sink(self, sink: Callable[[str, str, bytes, int], None] | None) -> None:
        with self._sink_lock:
            self._raw_sink = sink

    def latest_channel(self, channel: str) -> tuple[TopicSnapshot | None, int, float]:
        return self._store.latest_channel(channel)

    def events_since(self, last_seq: int) -> list[EventItem]:
        return self._store.events_since(last_seq)

    def topic_health(self) -> dict[str, TopicHealth]:
        return self._store.topic_health()

    def publish_client_count(self, count: int) -> bool:
        with self._pub_lock:
            if self._closed or self._client_count_pub is None or self._Int32 is None:
                return False
            msg = self._Int32()
            msg.data = int(count)
            self._client_count_pub.publish(msg)
            return True

    def publish_stop(self) -> bool:
        with self._pub_lock:
            if self._closed or self._stop_pub is None or self._Empty is None:
                return False
            self._stop_pub.publish(self._Empty())
            return True

    def _fresh_control_stamp_ns(
        self,
        stamp_ns: int | None,
        *,
        monotonic: bool = False,
        max_age_ns: int = 250_000_000,
    ) -> int:
        now_ns = (
            self._node.get_clock().now().nanoseconds
            if self._node is not None
            else time.time_ns()
        )
        chosen = stamp_ns if (stamp_ns is not None and stamp_ns > 0) else 0
        if chosen <= 0 or not (-30_000_000 <= now_ns - chosen <= max_age_ns):
            chosen = now_ns
        if monotonic:
            chosen = max(chosen, self._last_control_stamp_ns + 1)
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
    ) -> bool:
        clean_positions = _require_finite_floats(positions, 'positions')
        clean_velocities = _require_finite_floats(velocities, 'velocities')
        clean_efforts = _require_finite_floats(efforts, 'efforts')
        with self._pub_lock:
            pub = self._joint_target_pubs.get(topic)
            if self._closed or pub is None or self._JointState is None:
                return False
            if topic == '/control/joint_target':
                stamp_ns = self._fresh_control_stamp_ns(stamp_ns, monotonic=True)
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
    ) -> dict[str, Any]:
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rosidl_runtime_py.set_message import set_message_fields
        from rosidl_runtime_py.utilities import get_service

        if self._closed or self._node is None:
            raise RuntimeError('ROS 网关尚未就绪')
        srv_cls = get_service(service_type)
        key = (service_name, service_type)
        with self._client_lock:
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
        future = client.call_async(req)
        future.add_done_callback(lambda _f: done.set())
        deadline = time.monotonic() + max(0.2, float(timeout_s))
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

    def _emit_raw(self, topic: str, msg_type: str, msg: Any) -> None:
        with self._sink_lock:
            sink = self._raw_sink
        if sink is None or self._serialize_message is None:
            return
        try:
            raw = self._serialize_message(msg)
            sink(topic, msg_type, raw, time.time_ns())
        except Exception:
            pass

    def _make_json_cb(self, channel: str, topic: str, msg_type: str):
        def _cb(msg: Any) -> None:
            try:
                parsed = json.loads(str(msg.data))
                payload = parsed if isinstance(parsed, dict) else {'data': parsed}
            except Exception:
                payload = {'raw': str(getattr(msg, 'data', ''))}
            self._store.record_snapshot(channel, payload)
            self._emit_raw(topic, msg_type, msg)
        return _cb

    def _on_joint_states(self, msg: Any) -> None:
        self._store.record_lazy_snapshot(
            'telemetry:joints', msg, _joint_states_to_dict, ros_stamp_ns=_stamp_ns(msg),
        )
        self._emit_raw('/joint_states', 'sensor_msgs/msg/JointState', msg)

    def _on_imu(self, msg: Any) -> None:
        self._store.record_lazy_snapshot(
            'telemetry:imu', msg, _imu_to_dict, ros_stamp_ns=_stamp_ns(msg),
        )
        self._emit_raw('/imu/data', 'sensor_msgs/msg/Imu', msg)

    def _on_imu_temp(self, msg: Any) -> None:
        payload = {'temperature': float(msg.temperature)}
        self._store.record_snapshot('telemetry:imu_temp', payload)
        self._emit_raw('/imu/temp_raw', 'sensor_msgs/msg/Temperature', msg)

    def _make_lazy_cb(
        self,
        channel: str,
        topic: str,
        msg_type: str,
        converter: Callable[[Any], dict[str, Any]],
    ):
        def _cb(msg: Any) -> None:
            self._store.record_lazy_snapshot(channel, msg, converter)
            self._emit_raw(topic, msg_type, msg)
        return _cb

    def _make_rosidl_cb(self, channel: str, topic: str, msg_type: str, *, is_event: bool = False):
        from rosidl_runtime_py.convert import message_to_ordereddict

        def _cb(msg: Any) -> None:
            payload = _to_plain(message_to_ordereddict(msg))
            if is_event:
                self._store.record_event(payload)
            else:
                self._store.record_snapshot(channel, payload)
            self._emit_raw(topic, msg_type, msg)
        return _cb

    def _run(self) -> None:
        try:
            import rclpy
            from rclpy.callback_groups import ReentrantCallbackGroup
            from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from rclpy.serialization import serialize_message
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
                self._serialize_message = serialize_message

                self._client_count_pub = node.create_publisher(Int32, '/client_count', latched)
                self._stop_pub = node.create_publisher(Empty, '/control/stop', 10)
                self._joint_target_pubs = {
                    '/control/joint_target': node.create_publisher(JointState, '/control/joint_target', 1),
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
            with self._pub_lock:
                self._closed = True
                executor = self._executor
                node = self._node
                ctx = self._ctx
                self._client_count_pub = None
                self._stop_pub = None
                self._joint_target_pubs = {}
                self._trajectory_pub = None
                self._executor = None
                self._node = None
                self._ctx = None
            with self._client_lock:
                self._clients.clear()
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
