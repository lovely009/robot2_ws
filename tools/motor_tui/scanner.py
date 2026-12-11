"""SocketCAN bus scanner for discovering CERB and VAXOR motor nodes."""

from __future__ import annotations

from dataclasses import dataclass
import math
import time

from .protocol import (
    CERB_FEEDBACK_ID_BASE,
    CERB_NODE_MAX,
    VAXOR_NODE_MAX,
    VAXOR_NODE_STRIDE,
    VAXOR_REPLY_ID_BASE,
    VAXOR_STATUS_ID_BASE,
    MotorModelProfile,
    cerb_sdo_read_identity,
    decode_cerb_feedback,
    decode_vaxor_feedback,
    encode_cerb_sync,
    load_model_catalog,
    match_cerb_identity,
)
from .socketcan import CanBusInterface, CanFrame


@dataclass
class DiscoveredMotor:
    """Summary of a motor discovered on a SocketCAN bus."""

    protocol: str  # "cerb" | "vaxor"
    node_id: int
    model: str
    identity: str = ""
    position_rad: float = math.nan
    fault_active: bool = False
    fault_code: int = 0
    frame_count: int = 0

    @property
    def label(self) -> str:
        ident = f" [{self.identity}]" if self.identity else ""
        pos = (
            f"{math.degrees(self.position_rad):+6.1f}°"
            if math.isfinite(self.position_rad)
            else "   N/A"
        )
        fault = f" FAULT 0x{self.fault_code:X}" if self.fault_active else ""
        return f"{self.protocol.upper():5s} ID={self.node_id:<3d} {self.model:<12s}{ident}  pos={pos}{fault}"


def _classify_frame(frame: CanFrame) -> tuple[str, int] | None:
    """Return (protocol, node_id) if frame is a valid CERB or VAXOR discovery frame."""
    cid = frame.can_id
    dlc = len(frame.data)

    # CERB 12-byte feedback: 0x300 + node (1..127)
    if dlc == 12 and CERB_FEEDBACK_ID_BASE < cid <= CERB_FEEDBACK_ID_BASE + CERB_NODE_MAX:
        return ("cerb", cid - CERB_FEEDBACK_ID_BASE)

    # VAXOR 20-byte status: 0x702 + 4*node (1..60)
    if dlc == 20 and cid > VAXOR_STATUS_ID_BASE:
        offset = cid - VAXOR_STATUS_ID_BASE
        if offset % VAXOR_NODE_STRIDE == 0:
            node = offset // VAXOR_NODE_STRIDE
            if 1 <= node <= VAXOR_NODE_MAX:
                return ("vaxor", node)

    # VAXOR 12-byte reply: 0x701 + 4*node (1..60)
    if dlc == 12 and cid > VAXOR_REPLY_ID_BASE:
        offset = cid - VAXOR_REPLY_ID_BASE
        if offset % VAXOR_NODE_STRIDE == 0:
            node = offset // VAXOR_NODE_STRIDE
            if 1 <= node <= VAXOR_NODE_MAX:
                return ("vaxor", node)

    return None


def scan_bus(
    bus: CanBusInterface,
    duration_s: float = 1.0,
    catalog: dict[str, MotorModelProfile] | None = None,
    probe_cerb_identity: bool = True,
) -> list[DiscoveredMotor]:
    """Send periodic CERB SYNC and listen for CERB/VAXOR nodes on the bus."""
    models = catalog or load_model_catalog()
    default_cerb = models["cerb_r58_101"]
    default_vaxor = models["vaxor_2550"]

    bus.drain_rx()
    found: dict[tuple[str, int], DiscoveredMotor] = {}

    now = time.monotonic()
    deadline = now + max(duration_s, 0.05)
    next_sync = now
    sync_frame = encode_cerb_sync()

    while True:
        now = time.monotonic()
        if now >= deadline:
            break
        if now >= next_sync:
            try:
                bus.send(sync_frame)
            except OSError:
                pass
            next_sync = now + 0.15

        wait_s = min(deadline - now, max(next_sync - now, 0.0), 0.02)
        frame = bus.recv(timeout_s=wait_s)
        if frame is None:
            continue

        tag = _classify_frame(frame)
        if tag is None:
            continue
        proto, node = tag
        entry = found.get(tag)
        if entry is None:
            entry = DiscoveredMotor(
                protocol=proto,
                node_id=node,
                model=default_cerb.model if proto == "cerb" else default_vaxor.model,
            )
            found[tag] = entry
        entry.frame_count += 1

        if proto == "cerb":
            tel = decode_cerb_feedback(frame, node, default_cerb)
        else:
            tel = decode_vaxor_feedback(frame, node, default_vaxor)
        if tel is not None:
            if tel.has_motion and math.isfinite(tel.position_rad):
                entry.position_rad = tel.position_rad
            if tel.is_status_frame:
                entry.fault_active = tel.fault_active
                entry.fault_code = tel.fault_code

    if probe_cerb_identity:
        for (proto, node), entry in sorted(found.items()):
            if proto != "cerb":
                continue
            ident = cerb_sdo_read_identity(bus, node, timeout_s=0.10)
            if ident:
                entry.identity = ident
                matched = match_cerb_identity(ident, models)
                if matched is not None:
                    entry.model = matched.model

    return [found[key] for key in sorted(found.keys())]
