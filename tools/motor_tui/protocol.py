"""CERB (R58/R48) and VAXOR (2550) CAN-FD wire codecs aligned with firmware adapters."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from pathlib import Path
import struct
import time
from typing import Any

from .socketcan import CanBusInterface, CanFrame

# ===========================================================================
# Shared quantization helpers (matching C llround semantics)
# ===========================================================================


def _clamp(value: float, low: float, high: float) -> float:
    if value < low:
        return low
    if value > high:
        return high
    return value


def _llround(value: float) -> int:
    """Match C llround(): round half away from zero."""
    if value >= 0.0:
        return int(math.floor(value + 0.5))
    return -int(math.floor(-value + 0.5))


def float_to_uint(value: float, low: float, high: float, bits: int) -> int:
    if not math.isfinite(value) or not (high > low) or bits <= 0 or bits > 31:
        return 0
    clamped = _clamp(value, low, high)
    maximum = (1 << bits) - 1
    rounded = _llround((clamped - low) * float(maximum) / (high - low))
    return int(_clamp(rounded, 0, maximum))


def _cerb_symmetric_float_to_uint(value: float, limit: float, bits: int) -> int:
    normalized = (_clamp(value / limit, -1.0, 1.0) + 1.0) * 0.5
    maximum = (1 << bits) - 1
    rounded = _llround(normalized * float(maximum))
    return int(_clamp(rounded, 0, maximum))


# ===========================================================================
# CERB constants (aligned with motor_protocol.h & cerb_adapter.c)
# ===========================================================================

CERB_COMMAND_ID_BASE = 0x110
CERB_MULTI_COMMAND_ID = 0x210
CERB_SINGLE_NODE_MAX = 15
CERB_NODE_MIN = 1
CERB_NODE_MAX = 127
CERB_FEEDBACK_ID_BASE = 0x300
CERB_SYNC_ID = 0x080
CERB_SDO_REQ_ID_BASE = 0x600
CERB_SDO_RESP_ID_BASE = 0x580
CERB_CURRENT_CODE_A = 0.020  # 20 mA/code measured

CERB_SDO_CCS_WRITE4 = 0x23
CERB_SDO_CCS_UPLOAD_INIT = 0x40
CERB_SDO_CCS_UPLOAD_SEG = 0x60
CERB_SDO_SCS_WRITE_ACK = 0x60
CERB_SDO_SCS_UPLOAD = 0x40
CERB_SDO_SCS_UPLOAD_4B = 0x43
CERB_SDO_CMD_ABORT = 0x80

CERB_OBJ_IDENTITY = 0x1008
CERB_OBJ_SET_ZERO = 0x2531
CERB_OBJ_P_MAX = 0x2542
CERB_OBJ_V_MAX = 0x2543
CERB_OBJ_KP_MAX = 0x2544
CERB_OBJ_KD_MAX = 0x2545
CERB_OBJ_T_MAX = 0x2546
CERB_OBJ_SAFETY_PROTECT = 0x2650

CERB_P_MAX_RAW_MAX = 1000
CERB_V_MAX_RAW_MAX = 1000
CERB_KP_MAX_RAW_MAX = 5000
CERB_KD_MAX_RAW_MAX = 500
CERB_T_MAX_RAW_MAX = 500

# ===========================================================================
# VAXOR constants (aligned with motor_protocol.h & vaxor_adapter.c)
# ===========================================================================

VAXOR_NODE_MIN = 1
VAXOR_NODE_MAX = 60
VAXOR_COMMAND_ID_BASE = 0x501
VAXOR_CONTROL_ID_BASE = 0x502
VAXOR_REPLY_ID_BASE = 0x701
VAXOR_STATUS_ID_BASE = 0x702
VAXOR_NODE_STRIDE = 4

VAXOR_TICKS_PER_REV = 2097152
VAXOR_POSITION_TICK_LIMIT = 0x7CFFFFFF
VAXOR_VELOCITY_CODE_LIMIT = 30000
VAXOR_CURRENT_SCALE_A = 11.0 / 4096.0
VAXOR_KP_SCALE = 0.00001
VAXOR_KD_SCALE = 0.01
VAXOR_MODE_MIT = 0


@dataclass(frozen=True)
class CerbMitLimits:
    """CERB MIT wire quantization limits (0x2542~0x2546)."""

    position_rad: float = 3.14
    velocity_rad_s: float = 3.14
    kp_limit: float = 2500.0
    kd_limit: float = 500.0
    torque_nm: float = 300.0


@dataclass(frozen=True)
class StiffnessPreset:
    """Named MIT Kp/Kd preset."""

    key: str
    label: str
    kp: float
    kd: float


@dataclass(frozen=True)
class MotorModelProfile:
    """Static motor model profile matching ros2_ws/src/robot_description/config/motor.yaml."""

    model: str
    protocol: str  # "cerb" | "vaxor"
    gear_ratio: float
    torque_constant_nm_per_amp: float
    gear_efficiency: float
    rated_torque_nm: float
    peak_torque_nm: float
    rated_speed_rad_s: float
    default_kp: float
    default_kd: float
    kp_max: float
    kd_max: float
    cerb_limits: CerbMitLimits = field(default_factory=CerbMitLimits)
    device_identity: str = ""
    presets: tuple[StiffnessPreset, ...] = ()

    @property
    def joint_nm_per_amp(self) -> float:
        return self.torque_constant_nm_per_amp * self.gear_ratio * self.gear_efficiency


@dataclass
class MotorTelemetry:
    """Decoded single-motor measurement & status snapshot (joint-side SI)."""

    position_rad: float = math.nan
    velocity_rad_s: float = math.nan
    effort_nm: float = math.nan
    current_a: float = math.nan
    temperature_c: float = math.nan
    voltage_v: float = math.nan
    drive_mode: int = 0
    fault_active: bool = False
    fault_code: int = 0
    vendor_state: int | None = None
    calibration_state: int | None = None
    has_motion: bool = False
    is_status_frame: bool = False
    timestamp: float = 0.0


@dataclass
class CerbSdoProbeResult:
    """Read-only CERB SDO startup probe results."""

    limits: CerbMitLimits
    limits_from_device: bool = False
    identity: str = ""
    safety_protect_raw: int | None = None  # 0=enabled, 1=disabled
    warnings: list[str] = field(default_factory=list)


# Built-in fallback specs (exact match with ros2_ws/src/robot_description/config/motor.yaml)
_CERB_PRESETS = (
    StiffnessPreset("1", "低", kp=10.0, kd=0.5),
    StiffnessPreset("2", "中", kp=30.0, kd=1.0),
    StiffnessPreset("3", "高", kp=60.0, kd=2.0),
)

_VAXOR_PRESETS = (
    StiffnessPreset("1", "低", kp=0.004, kd=0.5),
    StiffnessPreset("2", "中", kp=0.008, kd=1.0),
    StiffnessPreset("3", "高", kp=0.016, kd=2.0),
)

DEFAULT_MODELS: dict[str, MotorModelProfile] = {
    "cerb_r58_101": MotorModelProfile(
        model="cerb_r58_101",
        protocol="cerb",
        gear_ratio=101.0,
        torque_constant_nm_per_amp=0.067,
        gear_efficiency=0.75,
        rated_torque_nm=20.0,
        peak_torque_nm=45.0,
        rated_speed_rad_s=3.1416,
        default_kp=30.0,
        default_kd=1.0,
        kp_max=2500.0,
        kd_max=500.0,
        cerb_limits=CerbMitLimits(3.14, 3.14, 2500.0, 500.0, 300.0),
        device_identity="R58LITE_V2",
        presets=_CERB_PRESETS,
    ),
    "cerb_r48_101": MotorModelProfile(
        model="cerb_r48_101",
        protocol="cerb",
        gear_ratio=101.0,
        torque_constant_nm_per_amp=0.1,
        gear_efficiency=0.5,
        rated_torque_nm=5.0,
        peak_torque_nm=11.0,
        rated_speed_rad_s=3.1416,
        default_kp=30.0,
        default_kd=1.0,
        kp_max=2500.0,
        kd_max=500.0,
        cerb_limits=CerbMitLimits(3.14, 3.14, 2500.0, 500.0, 300.0),
        device_identity="R48LITE_V2",
        presets=_CERB_PRESETS,
    ),
    "vaxor_2550": MotorModelProfile(
        model="vaxor_2550",
        protocol="vaxor",
        gear_ratio=50.0,
        torque_constant_nm_per_amp=0.042,
        gear_efficiency=0.65,
        rated_torque_nm=1.15,
        peak_torque_nm=1.8,
        rated_speed_rad_s=4.189,
        default_kp=0.008,
        default_kd=1.0,
        kp_max=0.65535,
        kd_max=655.35,
        cerb_limits=CerbMitLimits(),
        device_identity="",
        presets=_VAXOR_PRESETS,
    ),
}

MODEL_ALIASES: dict[str, str] = {
    "cerb": "cerb_r58_101",
    "r58": "cerb_r58_101",
    "cerb_r58": "cerb_r58_101",
    "r48": "cerb_r48_101",
    "cerb_r48": "cerb_r48_101",
    "vaxor": "vaxor_2550",
    "2550": "vaxor_2550",
}


def _repo_motor_yaml_path() -> Path:
    return (
        Path(__file__).resolve().parents[2]
        / "ros2_ws/src/robot_description/config/motor.yaml"
    )


def load_model_catalog(yaml_path: Path | None = None) -> dict[str, MotorModelProfile]:
    """Load motor profiles from motor.yaml when available, falling back to built-in specs."""
    models = dict(DEFAULT_MODELS)
    path = yaml_path or _repo_motor_yaml_path()
    if not path.is_file():
        return models
    try:
        import yaml  # type: ignore
    except ImportError:
        return models
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except Exception:
        return models
    motor_types: dict[str, Any] = raw.get("motor_types") or {}
    for name, entry in motor_types.items():
        if not isinstance(entry, dict):
            continue
        proto = str(entry.get("protocol") or name).strip().lower()
        if proto not in ("cerb", "vaxor"):
            continue
        params: dict[str, Any] = entry.get("parameters") or {}
        base = models.get(name) or (
            DEFAULT_MODELS["cerb_r58_101"]
            if proto == "cerb"
            else DEFAULT_MODELS["vaxor_2550"]
        )
        limits = CerbMitLimits(
            position_rad=float(params.get("mit_position_limit_rad", base.cerb_limits.position_rad)),
            velocity_rad_s=float(params.get("mit_velocity_limit_rad_s", base.cerb_limits.velocity_rad_s)),
            kp_limit=float(params.get("mit_kp_limit", base.cerb_limits.kp_limit)),
            kd_limit=float(params.get("mit_kd_limit", base.cerb_limits.kd_limit)),
            torque_nm=float(params.get("mit_torque_limit_nm", base.cerb_limits.torque_nm)),
        )
        models[name] = MotorModelProfile(
            model=name,
            protocol=proto,
            gear_ratio=float(params.get("gear_ratio", base.gear_ratio)),
            torque_constant_nm_per_amp=float(
                params.get("torque_constant_nm_per_amp", base.torque_constant_nm_per_amp)
            ),
            gear_efficiency=float(params.get("gear_efficiency", base.gear_efficiency)),
            rated_torque_nm=float(params.get("rated_torque_nm", base.rated_torque_nm)),
            peak_torque_nm=float(params.get("peak_torque_nm", base.peak_torque_nm)),
            rated_speed_rad_s=float(params.get("rated_speed_rad_s", base.rated_speed_rad_s)),
            default_kp=float(params.get("mit_kp_recommended_initial", base.default_kp)),
            default_kd=float(params.get("mit_kd_recommended_initial", base.default_kd)),
            kp_max=float(params.get("mit_kp_limit", base.kp_max)),
            kd_max=float(params.get("mit_kd_limit", base.kd_max)),
            cerb_limits=limits,
            device_identity=str(params.get("device_identity", base.device_identity)),
            presets=_CERB_PRESETS if proto == "cerb" else _VAXOR_PRESETS,
        )
    return models


def resolve_model_profile(
    model_name: str,
    catalog: dict[str, MotorModelProfile] | None = None,
) -> MotorModelProfile:
    """Resolve canonical model name or short alias (cerb/r58/r48/vaxor)."""
    models = catalog or load_model_catalog()
    key = model_name.strip().lower()
    canonical = MODEL_ALIASES.get(key, key)
    if canonical not in models:
        known = ", ".join(sorted(models.keys()))
        raise ValueError(f"未知电机型号 {model_name!r}，可选: {known}")
    return models[canonical]


def match_cerb_identity(
    identity: str,
    catalog: dict[str, MotorModelProfile] | None = None,
) -> MotorModelProfile | None:
    """Match a CERB 0x1008 identity string (e.g. R58LITE_V2) to a model profile."""
    clean = identity.strip().upper()
    if not clean:
        return None
    models = catalog or load_model_catalog()
    for profile in models.values():
        if profile.protocol == "cerb" and profile.device_identity.upper() == clean:
            return profile
    if "R48" in clean and "cerb_r48_101" in models:
        return models["cerb_r48_101"]
    if "R58" in clean and "cerb_r58_101" in models:
        return models["cerb_r58_101"]
    return None


# ===========================================================================
# CERB Codec & SDO Transactions
# ===========================================================================


def cerb_command_id(node: int) -> int:
    if not CERB_NODE_MIN <= node <= CERB_SINGLE_NODE_MAX:
        raise ValueError(f"CERB 单轴命令 ID 仅支持节点 1..15，收到 {node}")
    return CERB_COMMAND_ID_BASE | node


def cerb_feedback_id(node: int) -> int:
    if not CERB_NODE_MIN <= node <= CERB_NODE_MAX:
        raise ValueError(f"CERB 节点号越界 (1..127): {node}")
    return CERB_FEEDBACK_ID_BASE + node


def encode_cerb_sync() -> CanFrame:
    return CanFrame(can_id=CERB_SYNC_ID, data=b"", is_fd=True, is_brs=True)


def pack_cerb_mit_payload(
    position_rad: float,
    velocity_rad_s: float,
    kp: float,
    kd: float,
    effort_nm: float,
    limits: CerbMitLimits,
    enabled: bool,
) -> bytes:
    """Encode 12-byte CERB MIT payload matching motor_protocol_pack_cerb_mit_frame."""
    for val in (
        position_rad,
        velocity_rad_s,
        kp,
        kd,
        effort_nm,
        limits.position_rad,
        limits.velocity_rad_s,
        limits.kp_limit,
        limits.kd_limit,
        limits.torque_nm,
    ):
        if not math.isfinite(val):
            raise ValueError("CERB MIT 命令含非有限浮点数")
    if (
        limits.position_rad <= 0.0
        or limits.velocity_rad_s <= 0.0
        or limits.kp_limit <= 0.0
        or limits.kd_limit <= 0.0
        or limits.torque_nm <= 0.0
    ):
        raise ValueError("CERB MIT 量程必须为正")

    pos_u = _cerb_symmetric_float_to_uint(position_rad, limits.position_rad, 16)
    vel_u = _cerb_symmetric_float_to_uint(velocity_rad_s, limits.velocity_rad_s, 12)
    kp_u = float_to_uint(kp, 0.0, limits.kp_limit, 12)
    kd_u = float_to_uint(kd, 0.0, limits.kd_limit, 12)
    trq_u = _cerb_symmetric_float_to_uint(effort_nm, limits.torque_nm, 12)

    if (pos_u | vel_u | kp_u | kd_u | trq_u) == 0:
        raise ValueError("CERB MIT 五项量化值全零（设备视为无效帧）")

    ctrl = (0xC0 if enabled else 0x00) | 0x0C
    return bytes(
        [
            ctrl,
            (pos_u >> 8) & 0xFF,
            pos_u & 0xFF,
            (vel_u >> 4) & 0xFF,
            ((vel_u & 0x0F) << 4) | ((kp_u >> 8) & 0x0F),
            kp_u & 0xFF,
            (kd_u >> 4) & 0xFF,
            ((kd_u & 0x0F) << 4) | ((trq_u >> 8) & 0x0F),
            trq_u & 0xFF,
            0,
            0,
            0,
        ]
    )


def encode_cerb_mit_frame(
    node: int,
    position_rad: float,
    velocity_rad_s: float,
    kp: float,
    kd: float,
    effort_nm: float,
    limits: CerbMitLimits,
    enabled: bool,
) -> CanFrame:
    """Encode CERB MIT command frame (0x110|node for 1..15; single-slot 0x210 for 16..127)."""
    if not CERB_NODE_MIN <= node <= CERB_NODE_MAX:
        raise ValueError(f"CERB 节点号越界 (1..127): {node}")
    payload_12 = pack_cerb_mit_payload(
        position_rad=position_rad,
        velocity_rad_s=velocity_rad_s,
        kp=kp,
        kd=kd,
        effort_nm=effort_nm,
        limits=limits,
        enabled=enabled,
    )
    if node <= CERB_SINGLE_NODE_MAX:
        return CanFrame(
            can_id=cerb_command_id(node),
            data=payload_12,
            is_fd=True,
            is_brs=True,
        )
    # High node ID (>15): pack single slot into 64-byte 0x210 frame (matches cerb_adapter.c)
    buf = bytearray(64)
    buf[0:9] = payload_12[0:9]
    buf[56] = node
    return CanFrame(
        can_id=CERB_MULTI_COMMAND_ID,
        data=bytes(buf),
        is_fd=True,
        is_brs=True,
    )


def decode_cerb_feedback(
    frame: CanFrame,
    node: int,
    profile: MotorModelProfile,
) -> MotorTelemetry | None:
    """Decode CERB 12-byte feedback frame (0x300+node)."""
    if frame.can_id != CERB_FEEDBACK_ID_BASE + node or len(frame.data) != 12:
        return None
    data = frame.data
    drive_mode = data[10]
    temp_raw = struct.unpack_from(">h", data, 8)[0]
    temperature_c = temp_raw / 10.0
    fault_active = (data[11] & 0x20) != 0
    if fault_active:
        fault_code = (data[6] << 8) | data[7]
        return MotorTelemetry(
            temperature_c=temperature_c,
            drive_mode=drive_mode,
            fault_active=True,
            fault_code=fault_code,
            has_motion=False,
            is_status_frame=True,
            timestamp=frame.timestamp or time.monotonic(),
        )
    pos_raw, vel_raw, cur_raw = struct.unpack_from(">hhh", data, 0)
    pos_rad = pos_raw * math.pi / 32768.0
    motor_vel_rad_s = vel_raw * 2.0 * math.pi / 60.0
    current_a = cur_raw * CERB_CURRENT_CODE_A
    vel_rad_s = motor_vel_rad_s / profile.gear_ratio if profile.gear_ratio > 0 else math.nan
    effort_nm = (
        current_a * profile.joint_nm_per_amp if profile.gear_ratio > 0 else math.nan
    )
    return MotorTelemetry(
        position_rad=pos_rad,
        velocity_rad_s=vel_rad_s,
        effort_nm=effort_nm,
        current_a=current_a,
        temperature_c=temperature_c,
        drive_mode=drive_mode,
        fault_active=False,
        fault_code=0,
        has_motion=True,
        is_status_frame=True,
        timestamp=frame.timestamp or time.monotonic(),
    )


def encode_cerb_sdo_read(node: int, index: int, subindex: int = 0) -> CanFrame:
    payload = bytes(
        [
            CERB_SDO_CCS_UPLOAD_INIT,
            index & 0xFF,
            (index >> 8) & 0xFF,
            subindex & 0xFF,
            0,
            0,
            0,
            0,
        ]
    )
    return CanFrame(
        can_id=CERB_SDO_REQ_ID_BASE + node,
        data=payload,
        is_fd=True,
        is_brs=True,
    )


def encode_cerb_sdo_write_u32(
    node: int,
    index: int,
    subindex: int,
    value: int,
) -> CanFrame:
    payload = struct.pack(
        "<BHBI",
        CERB_SDO_CCS_WRITE4,
        index & 0xFFFF,
        subindex & 0xFF,
        value & 0xFFFFFFFF,
    )
    return CanFrame(
        can_id=CERB_SDO_REQ_ID_BASE + node,
        data=payload,
        is_fd=True,
        is_brs=True,
    )


def cerb_sdo_read_u32(
    bus: CanBusInterface,
    node: int,
    index: int,
    subindex: int = 0,
    timeout_s: float = 0.12,
    retries: int = 2,
) -> int | None:
    """Perform a single expedited 4-byte CERB SDO upload."""
    resp_id = CERB_SDO_RESP_ID_BASE + node
    req = encode_cerb_sdo_read(node, index, subindex)
    for _ in range(retries + 1):
        bus.drain_rx()
        try:
            bus.send(req)
        except OSError:
            continue
        deadline = time.monotonic() + timeout_s
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0.0:
                break
            frame = bus.recv(timeout_s=min(rem, 0.02))
            if frame is None or frame.can_id != resp_id or len(frame.data) < 8:
                continue
            cmd = frame.data[0]
            got_idx = frame.data[1] | (frame.data[2] << 8)
            got_sub = frame.data[3]
            if (cmd & 0xE0) == CERB_SDO_CMD_ABORT:
                return None
            if cmd == CERB_SDO_SCS_UPLOAD_4B and got_idx == index and got_sub == subindex:
                return struct.unpack_from("<I", frame.data, 4)[0]
    return None


def cerb_sdo_read_identity(
    bus: CanBusInterface,
    node: int,
    timeout_s: float = 0.12,
    max_segments: int = 4,
) -> str:
    """Read CERB 0x1008:00 manufacturer device name via expedited or segmented SDO upload."""
    resp_id = CERB_SDO_RESP_ID_BASE + node
    bus.drain_rx()
    try:
        bus.send(encode_cerb_sdo_read(node, CERB_OBJ_IDENTITY, 0))
    except OSError:
        return ""

    buf = bytearray()
    deadline = time.monotonic() + timeout_s
    initiated = False
    while time.monotonic() < deadline:
        rem = deadline - time.monotonic()
        frame = bus.recv(timeout_s=min(max(rem, 0.0), 0.02))
        if frame is None or frame.can_id != resp_id or len(frame.data) < 8:
            continue
        cmd = frame.data[0]
        if (cmd & 0xE0) == CERB_SDO_CMD_ABORT:
            return ""
        if (cmd & 0xE0) != CERB_SDO_SCS_UPLOAD:
            continue
        got_idx = frame.data[1] | (frame.data[2] << 8)
        if got_idx != CERB_OBJ_IDENTITY or frame.data[3] != 0:
            return ""
        if (cmd & 0x02) != 0:
            unused = (cmd >> 2) & 0x03
            buf.extend(frame.data[4 : 8 - unused])
            return bytes(buf).rstrip(b"\x00").decode("ascii", errors="ignore").strip()
        initiated = True
        break

    if not initiated:
        return ""

    for seg in range(max_segments):
        toggle = seg & 1
        seg_req = CanFrame(
            can_id=CERB_SDO_REQ_ID_BASE + node,
            data=bytes([CERB_SDO_CCS_UPLOAD_SEG | (toggle << 4), 0, 0, 0, 0, 0, 0, 0]),
            is_fd=True,
            is_brs=True,
        )
        try:
            bus.send(seg_req)
        except OSError:
            return ""
        seg_deadline = time.monotonic() + timeout_s
        got_seg = False
        while time.monotonic() < seg_deadline:
            rem = seg_deadline - time.monotonic()
            frame = bus.recv(timeout_s=min(max(rem, 0.0), 0.02))
            if frame is None or frame.can_id != resp_id or len(frame.data) < 8:
                continue
            cmd = frame.data[0]
            if (cmd & 0xE0) == CERB_SDO_CMD_ABORT:
                return ""
            if (cmd & 0xE0) != 0x00:
                continue
            if (cmd & 0x10) != (toggle << 4):
                continue
            last = (cmd & 0x01) != 0
            unused = ((cmd >> 1) & 0x07) if last else 0
            if unused > 7:
                return ""
            buf.extend(frame.data[1 : 8 - unused])
            got_seg = True
            if last:
                return bytes(buf).rstrip(b"\x00").decode("ascii", errors="ignore").strip()
            break
        if not got_seg:
            return ""
    return bytes(buf).rstrip(b"\x00").decode("ascii", errors="ignore").strip()


def cerb_sdo_probe(
    bus: CanBusInterface,
    node: int,
    fallback_limits: CerbMitLimits,
    timeout_s: float = 0.12,
) -> CerbSdoProbeResult:
    """Read CERB 0x1008 identity, 0x2542~0x2546 MIT limits, and 0x2650:00 safety status."""
    warnings: list[str] = []
    identity = cerb_sdo_read_identity(bus, node, timeout_s=timeout_s)

    p_raw = cerb_sdo_read_u32(bus, node, CERB_OBJ_P_MAX, 0, timeout_s=timeout_s)
    v_raw = cerb_sdo_read_u32(bus, node, CERB_OBJ_V_MAX, 0, timeout_s=timeout_s)
    kp_raw = cerb_sdo_read_u32(bus, node, CERB_OBJ_KP_MAX, 0, timeout_s=timeout_s)
    kd_raw = cerb_sdo_read_u32(bus, node, CERB_OBJ_KD_MAX, 0, timeout_s=timeout_s)
    t_raw = cerb_sdo_read_u32(bus, node, CERB_OBJ_T_MAX, 0, timeout_s=timeout_s)
    safety_raw = cerb_sdo_read_u32(
        bus, node, CERB_OBJ_SAFETY_PROTECT, 0, timeout_s=timeout_s
    )

    valid_all = (
        p_raw is not None
        and 1 <= p_raw <= CERB_P_MAX_RAW_MAX
        and v_raw is not None
        and 1 <= v_raw <= CERB_V_MAX_RAW_MAX
        and kp_raw is not None
        and 1 <= kp_raw <= CERB_KP_MAX_RAW_MAX
        and kd_raw is not None
        and 1 <= kd_raw <= CERB_KD_MAX_RAW_MAX
        and t_raw is not None
        and 1 <= t_raw <= CERB_T_MAX_RAW_MAX
    )
    if valid_all:
        limits = CerbMitLimits(
            position_rad=p_raw * 0.01,
            velocity_rad_s=v_raw * 0.01,
            kp_limit=float(kp_raw),
            kd_limit=float(kd_raw),
            torque_nm=float(t_raw),
        )
        from_device = True
    else:
        limits = fallback_limits
        from_device = False
        warnings.append("CERB SDO 量程回读不完整，已回退 motor.yaml 默认量程")

    if safety_raw == 1:
        warnings.append("设备 0x2650 保护位为关闭状态（无固件看门狗/限位）")

    return CerbSdoProbeResult(
        limits=limits,
        limits_from_device=from_device,
        identity=identity,
        safety_protect_raw=safety_raw,
        warnings=warnings,
    )


def cerb_sdo_set_zero(
    bus: CanBusInterface,
    node: int,
    timeout_s: float = 0.2,
) -> tuple[bool, str]:
    """Send CERB 0x2531:00 = 1 (set output zero; caller MUST ensure motor is disabled)."""
    resp_id = CERB_SDO_RESP_ID_BASE + node
    req = encode_cerb_sdo_write_u32(node, CERB_OBJ_SET_ZERO, 0, 1)
    bus.drain_rx()
    try:
        bus.send(req)
    except OSError as exc:
        return False, f"发送设零 SDO 失败: {exc}"
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rem = deadline - time.monotonic()
        frame = bus.recv(timeout_s=min(max(rem, 0.0), 0.02))
        if frame is None or frame.can_id != resp_id or len(frame.data) != 8:
            continue
        got_idx = frame.data[1] | (frame.data[2] << 8)
        if got_idx != CERB_OBJ_SET_ZERO or frame.data[3] != 0:
            continue
        if frame.data[0] == CERB_SDO_SCS_WRITE_ACK:
            return True, "CERB 设零成功 (0x2531=1)"
        if (frame.data[0] & 0xE0) == CERB_SDO_CMD_ABORT:
            code = struct.unpack_from("<I", frame.data, 4)[0]
            return False, f"CERB 拒绝设零 (SDO abort 0x{code:08X})"
    return False, "CERB 设零超时未收到 SDO 应答"


# ===========================================================================
# VAXOR Codec
# ===========================================================================


def vaxor_command_id(node: int) -> int:
    if not VAXOR_NODE_MIN <= node <= VAXOR_NODE_MAX:
        raise ValueError(f"VAXOR 节点号越界 (1..60): {node}")
    return VAXOR_COMMAND_ID_BASE + VAXOR_NODE_STRIDE * node


def vaxor_control_id(node: int) -> int:
    if not VAXOR_NODE_MIN <= node <= VAXOR_NODE_MAX:
        raise ValueError(f"VAXOR 节点号越界 (1..60): {node}")
    return VAXOR_CONTROL_ID_BASE + VAXOR_NODE_STRIDE * node


def vaxor_reply_id(node: int) -> int:
    if not VAXOR_NODE_MIN <= node <= VAXOR_NODE_MAX:
        raise ValueError(f"VAXOR 节点号越界 (1..60): {node}")
    return VAXOR_REPLY_ID_BASE + VAXOR_NODE_STRIDE * node


def vaxor_status_id(node: int) -> int:
    if not VAXOR_NODE_MIN <= node <= VAXOR_NODE_MAX:
        raise ValueError(f"VAXOR 节点号越界 (1..60): {node}")
    return VAXOR_STATUS_ID_BASE + VAXOR_NODE_STRIDE * node


def _vaxor_pos_to_code(motor_rad: float) -> int:
    if not math.isfinite(motor_rad):
        return 0x80000000
    ticks_d = motor_rad / (2.0 * math.pi) * float(VAXOR_TICKS_PER_REV)
    clamped = _clamp(ticks_d, -float(VAXOR_POSITION_TICK_LIMIT), float(VAXOR_POSITION_TICK_LIMIT))
    ticks = int(_clamp(_llround(clamped), -VAXOR_POSITION_TICK_LIMIT, VAXOR_POSITION_TICK_LIMIT))
    return (ticks + 0x80000000) & 0xFFFFFFFF


def _vaxor_code_to_pos(code: int) -> float:
    return (code - 0x80000000) / float(VAXOR_TICKS_PER_REV) * 2.0 * math.pi


def _vaxor_vel_to_code(motor_rad_s: float) -> int:
    raw = motor_rad_s * 60.0 / (2.0 * math.pi) * 10.0
    if not math.isfinite(raw):
        rpm10 = 0
    elif raw <= -VAXOR_VELOCITY_CODE_LIMIT:
        rpm10 = -VAXOR_VELOCITY_CODE_LIMIT
    elif raw >= VAXOR_VELOCITY_CODE_LIMIT:
        rpm10 = VAXOR_VELOCITY_CODE_LIMIT
    else:
        rpm10 = int(_clamp(_llround(raw), -VAXOR_VELOCITY_CODE_LIMIT, VAXOR_VELOCITY_CODE_LIMIT))
    return (rpm10 + 0x8000) & 0xFFFF


def _vaxor_code_to_vel(code: int) -> float:
    return (code - 0x8000) / 10.0 * 2.0 * math.pi / 60.0


def _vaxor_current_to_code(current_a: float) -> int:
    raw_d = current_a / VAXOR_CURRENT_SCALE_A
    if not math.isfinite(raw_d):
        raw = 0
    elif raw_d <= -32768.0:
        raw = -32768
    elif raw_d >= 32767.0:
        raw = 32767
    else:
        raw = int(_clamp(_llround(raw_d), -32768, 32767))
    return (raw + 0x8000) & 0xFFFF


def _vaxor_code_to_current(code: int) -> float:
    return (code - 0x8000) * VAXOR_CURRENT_SCALE_A


def encode_vaxor_mit_frame(
    node: int,
    profile: MotorModelProfile,
    position_rad: float,
    velocity_rad_s: float,
    kp: float,
    kd: float,
    effort_nm: float,
) -> CanFrame:
    """Encode VAXOR 12-byte FD+BRS MIT frame (joint-side SI -> motor-shaft wire units)."""
    for val in (position_rad, velocity_rad_s, kp, kd, effort_nm):
        if not math.isfinite(val):
            raise ValueError("VAXOR MIT 命令含非有限浮点数")
    if profile.gear_ratio <= 0.0 or profile.joint_nm_per_amp <= 0.0:
        raise ValueError("VAXOR 型号换算参数无效")
    motor_pos = position_rad * profile.gear_ratio
    motor_vel = velocity_rad_s * profile.gear_ratio
    current_a = effort_nm / profile.joint_nm_per_amp

    pos_code = _vaxor_pos_to_code(motor_pos)
    vel_code = _vaxor_vel_to_code(motor_vel)
    kp_code = int(_clamp(_llround(_clamp(kp / VAXOR_KP_SCALE, 0.0, 65535.0)), 0, 0xFFFF))
    kd_code = int(_clamp(_llround(_clamp(kd / VAXOR_KD_SCALE, 0.0, 65535.0)), 0, 0xFFFF))
    cur_code = _vaxor_current_to_code(current_a)
    payload = struct.pack("<IHHHH", pos_code, vel_code, kp_code, kd_code, cur_code)
    return CanFrame(
        can_id=vaxor_command_id(node),
        data=payload,
        is_fd=True,
        is_brs=True,
    )


def encode_vaxor_control_frame(
    node: int,
    *,
    run: bool,
    set_zero: bool = False,
    mode: int = VAXOR_MODE_MIT,
) -> CanFrame:
    """Encode VAXOR 8-byte classic CAN control frame (enable/disable/set_zero)."""
    payload = bytes([1 if run else 0, 1 if set_zero else 0, mode & 0xFF, 0, 0, 0, 0, 0])
    return CanFrame(
        can_id=vaxor_control_id(node),
        data=payload,
        is_fd=False,
        is_brs=False,
    )


def decode_vaxor_feedback(
    frame: CanFrame,
    node: int,
    profile: MotorModelProfile,
) -> MotorTelemetry | None:
    """Decode VAXOR 12-byte reply (0x701+4n) or 20-byte status (0x702+4n) frame."""
    reply_id = vaxor_reply_id(node)
    status_id = vaxor_status_id(node)
    is_reply = frame.can_id == reply_id and len(frame.data) == 12
    is_status = frame.can_id == status_id and len(frame.data) == 20
    if not (is_reply or is_status):
        return None
    if profile.gear_ratio <= 0.0:
        return None
    pos_code, vel_code, cur_code = struct.unpack_from("<IHH", frame.data, 2)
    motor_pos = _vaxor_code_to_pos(pos_code)
    motor_vel = _vaxor_code_to_vel(vel_code)
    current_a = _vaxor_code_to_current(cur_code)
    pos_rad = motor_pos / profile.gear_ratio
    vel_rad_s = motor_vel / profile.gear_ratio
    effort_nm = current_a * profile.joint_nm_per_amp
    ts = frame.timestamp or time.monotonic()

    if is_reply:
        return MotorTelemetry(
            position_rad=pos_rad,
            velocity_rad_s=vel_rad_s,
            effort_nm=effort_nm,
            current_a=current_a,
            has_motion=True,
            is_status_frame=False,
            timestamp=ts,
        )

    voltage_raw, fault = struct.unpack_from("<hI", frame.data, 10)
    return MotorTelemetry(
        position_rad=pos_rad,
        velocity_rad_s=vel_rad_s,
        effort_nm=effort_nm,
        current_a=current_a,
        voltage_v=voltage_raw / 10.0,
        fault_active=fault != 0,
        fault_code=fault,
        vendor_state=frame.data[16],
        calibration_state=frame.data[17],
        drive_mode=frame.data[18],
        has_motion=True,
        is_status_frame=True,
        timestamp=ts,
    )


def vaxor_set_zero(
    bus: CanBusInterface,
    node: int,
    profile: MotorModelProfile,
    timeout_s: float = 0.5,
) -> tuple[bool, str]:
    """Send VAXOR set_zero (disabled) and wait for 20B status frame confirming |pos| <= 0.05 rad."""
    frame = encode_vaxor_control_frame(node, run=False, set_zero=True, mode=VAXOR_MODE_MIT)
    bus.drain_rx()
    try:
        bus.send(frame)
    except OSError as exc:
        return False, f"发送 VAXOR 设零帧失败: {exc}"
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        rem = deadline - time.monotonic()
        rx = bus.recv(timeout_s=min(max(rem, 0.0), 0.02))
        if rx is None:
            continue
        tel = decode_vaxor_feedback(rx, node, profile)
        if tel is None or not tel.is_status_frame:
            continue
        if tel.fault_active:
            return False, f"VAXOR 设零期间上报故障 0x{tel.fault_code:08X}"
        if math.isfinite(tel.position_rad) and abs(tel.position_rad) <= 0.05:
            return True, "VAXOR 设零成功"
    return False, "VAXOR 设零超时未在状态帧确认归零"


def with_cerb_limits(
    profile: MotorModelProfile,
    limits: CerbMitLimits,
) -> MotorModelProfile:
    """Return a copy of profile updated with probed CERB MIT limits."""
    return replace(
        profile,
        cerb_limits=limits,
        kp_max=limits.kp_limit,
        kd_max=limits.kd_limit,
    )
