"""Request-scoped SDK receiver and latest-frame stream for the motion workbench."""

from ipaddress import IPv4Address
import threading
import time

from .vdmocap_record import body_connection, sdk_frame


def parse_live_endpoint(request, default_ip, default_port):
    """Validate optional per-request UDP ip and port, falling back to configured defaults."""
    raw_ip = request.get('ip') if isinstance(request, dict) else None
    raw_port = request.get('port') if isinstance(request, dict) else None
    if raw_ip is None or (isinstance(raw_ip, str) and not raw_ip.strip()):
        ip = str(default_ip)
    elif isinstance(raw_ip, str):
        try:
            ip = str(IPv4Address(raw_ip.strip()))
        except ValueError as exc:
            raise ValueError('动捕 IP 地址无效，请填写 IPv4 地址（如 192.168.1.9）') from exc
    else:
        raise ValueError('动捕 IP 地址无效，请填写 IPv4 地址（如 192.168.1.9）')

    if raw_port is None or (isinstance(raw_port, str) and not raw_port.strip()):
        port = int(default_port)
    elif isinstance(raw_port, bool):
        raise ValueError('动捕端口无效，请填写 1~65535 之间的整数')
    else:
        try:
            if isinstance(raw_port, str):
                port = int(raw_port.strip())
            elif isinstance(raw_port, int):
                port = raw_port
            else:
                raise ValueError
        except ValueError as exc:
            raise ValueError('动捕端口无效，请填写 1~65535 之间的整数') from exc
        if not 1 <= port <= 65535:
            raise ValueError('动捕端口无效，请填写 1~65535 之间的整数')
    return ip, port


class _FrameClock:
    """Confirm a seek with the sender before letting an out-of-order packet rewind IK."""

    def __init__(self):
        self.index = self.rate = self.pending = None
        self.received = 0.
        self.segment = 0

    def accept(self, index, rate, now):
        restart = self.index is None or rate != self.rate or now - self.received > 2
        self.received = now
        if not restart:
            step = (index - self.index) % 2**32
            if step == 0:
                self.pending = None
                return False
            if step >= 2**31:
                if self.pending is not None:
                    candidate, since = self.pending
                    progress = (index - candidate) % 2**32
                    restart = 0 < progress <= 1 + rate / 4 or (progress == 0 and now - since >= .5)
                if not restart:
                    if self.pending is None or self.pending[0] != index:
                        self.pending = index, now
                    return False
        self.index, self.rate, self.pending = index, rate, None
        self.segment += int(restart)
        return True


class LiveStream:
    def __init__(self, sdk_dir, ip, port):
        self.sdk_dir, self.ip, self.port = sdk_dir, ip, port
        self.access = threading.Condition()
        self.owner = self.stop = None
        self.shutdown = threading.Event()

    def acquire(self, viewer, *, preempt: bool = False):
        with self.access:
            if self.stop is not None:
                if not preempt and (not viewer or viewer != self.owner):
                    return None
                # Same tab restarted or lease owner preempted an unauthenticated preview.
                self.stop.set()
                self.access.wait_for(lambda: self.stop is None or self.shutdown.is_set(), timeout=5)
            if self.stop is not None or self.shutdown.is_set():
                return None
            self.owner, self.stop = viewer, threading.Event()
            return self.stop

    def release(self, expected_stop: threading.Event | None = None):
        with self.access:
            if expected_stop is not None and self.stop is not expected_stop:
                return
            self.owner = self.stop = None
            self.access.notify_all()

    def is_active(self) -> bool:
        with self.access:
            return self.stop is not None

    def run(self, model, jobs, emit, stop, ip=None, port=None):
        from .vdmocap_live_pose import LivePose

        target_ip = self.ip if ip is None else ip
        target_port = self.port if port is None else port
        changed = threading.Condition()
        rig, packet, error = None, None, None
        received = seq = 0

        def receive():
            nonlocal rig, received, seq, packet, error
            try:
                with body_connection(self.sdk_dir, target_ip, target_port) as (sdk, peer, names, rest):
                    with changed:
                        rig = (names, rest)
                        changed.notify()
                    data = sdk.MocapData()
                    clock = _FrameClock()
                    reconnect_at = time.monotonic() + 3
                    while not stop.is_set() and not self.shutdown.is_set():
                        if sdk.udp_recv_mocap_data(*peer, data) and data.isUpdate:
                            now = time.monotonic()
                            reconnect_at = now + 3
                            with changed:
                                received = now
                                if clock.accept(data.frameIndex, data.frequency, now):
                                    packet = clock.segment, sdk_frame(data)
                                    seq += 1
                                    changed.notify()
                        elif time.monotonic() >= reconnect_at:
                            sdk.udp_send_request_connect(*peer)
                            reconnect_at = time.monotonic() + 3
                        stop.wait(.002)
            except Exception as exc:
                with changed:
                    error = str(exc) or 'SDK 接收失败'
                    changed.notify()

        emit({'type': 'state', 'state': 'waiting', 'endpoint': f'{target_ip}:{target_port}'})
        reader = threading.Thread(target=receive, name='vdmocap-udp', daemon=True)
        reader.start()
        try:
            pose, sent, last_pose, segment = None, 0, 0, None
            while not stop.is_set() and not self.shutdown.is_set():
                with changed:
                    changed.wait_for(lambda: error or seq != sent or (pose is None and rig is not None)
                                     or stop.is_set() or self.shutdown.is_set(), timeout=.5)
                    if stop.is_set() or self.shutdown.is_set():
                        return
                    if error:
                        raise OSError(error)
                    skeleton, source, version, last_packet = rig, packet, seq, received
                if pose is None and skeleton is not None:
                    pose = LivePose(model, jobs.models_root, jobs.profiles_dir, *skeleton)
                    emit({'type': 'scene', **pose.scene})
                    continue  # Re-read the latest frame after constructing the model.
                if version != sent:
                    sent = version
                    try:
                        new_segment, sample = source
                        frame = pose.frame(sample, restart=new_segment != segment)
                        segment = new_segment
                    except ValueError as exc:
                        emit({'type': 'state', 'state': 'invalid', 'message': str(exc)})
                        continue
                    last_pose = time.monotonic()
                    emit({'type': 'frame', **frame})
                else:
                    now = time.monotonic()
                    if not last_pose:
                        state = 'waiting'
                    elif now - last_packet > 2:
                        state = 'disconnected'
                    elif now - last_pose >= .5:
                        state = 'paused'
                    else:
                        state = 'streaming'
                    # A heartbeat also detects a closed tab when the broadcaster is silent.
                    emit({'type': 'state', 'state': state})
        finally:
            stop.set()
            reader.join()

    def request_stop(self) -> None:
        self.shutdown.set()
        with self.access:
            if self.stop is not None:
                self.stop.set()
            self.access.notify_all()

    def close(self, timeout: float = 2.0) -> None:
        self.request_stop()
        # Wait for the request handler to close its native UDP socket.
        with self.access:
            self.access.wait_for(lambda: self.stop is None, timeout=timeout)
