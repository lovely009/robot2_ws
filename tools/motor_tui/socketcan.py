"""Zero-dependency Linux SocketCAN CAN-FD transport."""

from __future__ import annotations

from dataclasses import dataclass
import errno
import select
import socket
import struct
import time
from typing import Protocol

CAN_MTU = 16
CANFD_MTU = 72
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_SFF_MASK = 0x7FF
CANFD_BRS = 0x01
CAN_RAW_FD_FRAMES = 5

VALID_FD_LENGTHS = frozenset({0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64})


@dataclass(frozen=True)
class CanFrame:
    """Normalized standard 11-bit CAN / CAN-FD frame."""

    can_id: int
    data: bytes
    is_fd: bool = True
    is_brs: bool = True
    timestamp: float = 0.0


class CanBusInterface(Protocol):
    """Minimal bus interface for real SocketCAN and test doubles."""

    iface: str

    def send(self, frame: CanFrame) -> None:
        ...

    def recv(self, timeout_s: float = 0.0) -> CanFrame | None:
        ...

    def drain_rx(self, max_frames: int = 256) -> list[CanFrame]:
        ...

    def close(self) -> None:
        ...


def pack_socketcan_frame(
    can_id: int,
    payload: bytes,
    *,
    is_fd: bool = True,
    is_brs: bool = True,
) -> bytes:
    """Pack a standard 11-bit CAN or CAN-FD frame for Linux CAN_RAW sockets."""
    if not 0 <= can_id <= CAN_SFF_MASK:
        raise ValueError(f"standard CAN ID out of range: 0x{can_id:X}")
    if is_fd:
        if len(payload) not in VALID_FD_LENGTHS:
            raise ValueError(
                f"invalid CAN-FD payload length {len(payload)}; "
                f"valid lengths: {sorted(VALID_FD_LENGTHS)}"
            )
        flags = CANFD_BRS if is_brs else 0
        return struct.pack(
            "=IBBBB64s",
            can_id,
            len(payload),
            flags,
            0,
            0,
            payload.ljust(64, b"\x00"),
        )
    if len(payload) > 8:
        raise ValueError(f"classic CAN payload exceeds 8 bytes: {len(payload)}")
    return struct.pack(
        "=IBBBB8s",
        can_id,
        len(payload),
        0,
        0,
        0,
        payload.ljust(8, b"\x00"),
    )


def parse_socketcan_frame(raw: bytes, timestamp: float = 0.0) -> CanFrame | None:
    """Parse raw Linux CAN_RAW bytes into a CanFrame, ignoring EFF/RTR/ERR frames."""
    if len(raw) not in (CAN_MTU, CANFD_MTU):
        return None
    can_id, length, flags, _res0, _res1 = struct.unpack_from("=IBBBB", raw)
    if can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG | CAN_EFF_FLAG):
        return None
    norm_id = can_id & CAN_SFF_MASK
    if len(raw) == CAN_MTU:
        if length > 8:
            return None
        return CanFrame(
            can_id=norm_id,
            data=raw[8 : 8 + length],
            is_fd=False,
            is_brs=False,
            timestamp=timestamp,
        )
    if length > 64:
        return None
    return CanFrame(
        can_id=norm_id,
        data=raw[8 : 8 + length],
        is_fd=True,
        is_brs=bool(flags & CANFD_BRS),
        timestamp=timestamp,
    )


class SocketCanBus:
    """Native Linux AF_CAN RAW socket with CAN-FD enabled."""

    def __init__(self, iface: str) -> None:
        self.iface = iface
        self._sock: socket.socket | None = None
        if not hasattr(socket, "AF_CAN"):
            raise RuntimeError("当前 Python/OS 不支持 Linux SocketCAN (AF_CAN)")
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            sock.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_FD_FRAMES, 1)
            sock.bind((iface,))
            sock.setblocking(False)
        except OSError as exc:
            sock.close()
            raise OSError(
                exc.errno,
                f"无法打开 SocketCAN 接口 {iface!r}: {exc.strerror or exc}",
            ) from exc
        self._sock = sock

    def send(self, frame: CanFrame) -> None:
        if self._sock is None:
            raise OSError(errno.EBADF, f"SocketCAN 接口 {self.iface!r} 已关闭")
        raw = pack_socketcan_frame(
            frame.can_id,
            frame.data,
            is_fd=frame.is_fd,
            is_brs=frame.is_brs,
        )
        try:
            self._sock.send(raw)
        except OSError as exc:
            if exc.errno in (errno.ENOBUFS, errno.EAGAIN, errno.EWOULDBLOCK):
                raise BlockingIOError(
                    f"SocketCAN {self.iface} 发送队列满 ({exc.strerror})"
                ) from exc
            raise

    def recv(self, timeout_s: float = 0.0) -> CanFrame | None:
        if self._sock is None:
            return None
        if timeout_s > 0.0:
            readable, _, _ = select.select([self._sock], [], [], timeout_s)
            if not readable:
                return None
        try:
            raw = self._sock.recv(CANFD_MTU)
        except BlockingIOError:
            return None
        return parse_socketcan_frame(raw, timestamp=time.monotonic())

    def drain_rx(self, max_frames: int = 256) -> list[CanFrame]:
        frames: list[CanFrame] = []
        for _ in range(max_frames):
            frame = self.recv(timeout_s=0.0)
            if frame is None:
                break
            frames.append(frame)
        return frames

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def __enter__(self) -> "SocketCanBus":
        return self

    def __exit__(self, *_exc) -> None:
        self.close()
