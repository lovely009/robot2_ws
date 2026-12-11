"""ROS 2 control_arbiter node: sole control lease & /client_count authority."""
from __future__ import annotations

import signal
import sys

from bench_msgs.msg import LeaseState
from bench_msgs.srv import AcquireLease, HeartbeatLease, ReleaseLease
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, Int32

from .core import ArbiterLeaseState, ControlArbiterCore


def _to_msg(state: ArbiterLeaseState) -> LeaseState:
    msg = LeaseState()
    msg.owner_id = state.owner_id
    msg.owner_label = state.owner_label
    msg.owner_source = state.owner_source
    msg.acquired_at_ms = int(state.acquired_at_ms)
    msg.expires_at_ms = int(state.expires_at_ms)
    msg.active_controllers = int(state.active_controllers)
    msg.pin_required = bool(state.pin_required)
    msg.epoch = int(state.epoch)
    return msg


class ControlArbiterNode(Node):
    """Standalone ROS 2 node owning single-controller lease arbitration."""

    def __init__(self) -> None:
        super().__init__('control_arbiter')
        ttl_s = float(self.declare_parameter('lease_ttl_s', 10.0).value)
        pin = str(self.declare_parameter('pin', '').value or '')
        require_pin_for_ros = bool(
            self.declare_parameter('require_pin_for_ros', False).value,
        )

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._lease_pub = self.create_publisher(LeaseState, '/control/lease/state', latched)
        self._client_count_pub = self.create_publisher(Int32, '/client_count', latched)
        self._stop_pub = self.create_publisher(Empty, '/control/stop', 10)

        self.core = ControlArbiterCore(
            default_ttl_s=ttl_s,
            pin=pin or None,
            require_pin_for_ros=require_pin_for_ros,
            on_active_count_changed=self._publish_client_count,
            on_stop_requested=self._publish_stop,
            on_state_changed=self._publish_state,
        )

        self._srv_acquire = self.create_service(
            AcquireLease, '/control/lease/acquire', self._on_acquire,
        )
        self._srv_heartbeat = self.create_service(
            HeartbeatLease, '/control/lease/heartbeat', self._on_heartbeat,
        )
        self._srv_release = self.create_service(
            ReleaseLease, '/control/lease/release', self._on_release,
        )
        self._watchdog = self.create_timer(0.1, self._on_watchdog)

        # Publish initial fail-safe state (0 active controllers).
        self._publish_client_count(0)
        self._publish_state(self.core.snapshot())
        self.get_logger().info(
            f'control_arbiter 已就绪 (ttl={ttl_s:.1f}s, pin={"on" if pin else "off"}, '
            f'require_pin_for_ros={require_pin_for_ros})',
        )

    def _publish_client_count(self, count: int) -> None:
        msg = Int32()
        msg.data = int(count)
        self._client_count_pub.publish(msg)

    def _publish_stop(self, reason: str) -> None:
        self.get_logger().info(f'触发安全停机 /control/stop (reason={reason})')
        self._stop_pub.publish(Empty())

    def _publish_state(self, state: ArbiterLeaseState) -> None:
        self._lease_pub.publish(_to_msg(state))

    def _on_watchdog(self) -> None:
        self.core.expire_if_needed()

    def _on_acquire(
        self,
        request: AcquireLease.Request,
        response: AcquireLease.Response,
    ) -> AcquireLease.Response:
        dec = self.core.acquire(
            request.client_id,
            request.label,
            source=request.source,
            force=bool(request.force),
            pin=request.pin,
            ttl_s=float(request.ttl_s),
        )
        response.ok = dec.ok
        response.error_code = dec.error_code
        response.error_message = dec.error_message
        response.lease = _to_msg(dec.lease)
        response.token = dec.token
        response.preempted_previous = dec.preempted_previous
        return response

    def _on_heartbeat(
        self,
        request: HeartbeatLease.Request,
        response: HeartbeatLease.Response,
    ) -> HeartbeatLease.Response:
        dec = self.core.heartbeat(request.client_id, request.token)
        response.ok = dec.ok
        response.error_code = dec.error_code
        response.error_message = dec.error_message
        response.lease = _to_msg(dec.lease)
        return response

    def _on_release(
        self,
        request: ReleaseLease.Request,
        response: ReleaseLease.Response,
    ) -> ReleaseLease.Response:
        dec = self.core.release(request.client_id, request.token, request.reason)
        response.ok = dec.ok
        response.error_code = dec.error_code
        response.error_message = dec.error_message
        response.lease = _to_msg(dec.lease)
        return response


def main(args=None) -> int:
    rclpy.init(args=args)
    node = ControlArbiterNode()

    def _handle_signal(_signum, _frame):
        try:
            node._publish_client_count(0)
        except Exception:
            pass
        rclpy.try_shutdown()

    signal.signal(signal.SIGTERM, _handle_signal)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._publish_client_count(0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
