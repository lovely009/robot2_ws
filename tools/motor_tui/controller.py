"""Thread-safe single-motor control loop with ramp limiting and safety interlocks."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
import math
import threading
import time

from .protocol import (
    CERB_NODE_MAX,
    CERB_NODE_MIN,
    VAXOR_MODE_MIT,
    VAXOR_NODE_MAX,
    VAXOR_NODE_MIN,
    CerbSdoProbeResult,
    MotorModelProfile,
    MotorTelemetry,
    StiffnessPreset,
    cerb_sdo_probe,
    cerb_sdo_set_zero,
    decode_cerb_feedback,
    decode_vaxor_feedback,
    encode_cerb_mit_frame,
    encode_cerb_sync,
    encode_vaxor_control_frame,
    encode_vaxor_mit_frame,
    load_model_catalog,
    match_cerb_identity,
    resolve_model_profile,
    vaxor_set_zero,
    with_cerb_limits,
)
from .socketcan import CanBusInterface


class ControlState(Enum):
    DISABLED = "DISABLED"
    ENABLED = "ENABLED"
    SOFT_STOPPING = "SOFT_STOPPING"
    FAULTED = "FAULTED"


@dataclass(frozen=True)
class ControllerConfig:
    model: str
    node_id: int
    min_deg: float = -180.0
    max_deg: float = 180.0
    max_speed_deg_s: float = 60.0
    rate_hz: float = 100.0
    timeout_ms: float = 300.0
    soft_stop_s: float = 0.15
    custom_kp: float | None = None
    custom_kd: float | None = None
    probe_sdo: bool = True
    auto_match_cerb_model: bool = False


@dataclass(frozen=True)
class ControllerSnapshot:
    iface: str
    model: str
    protocol: str
    node_id: int
    identity: str
    state: ControlState
    online: bool
    feedback_age_ms: float | None
    rx_hz: float
    tx_hz: float
    min_deg: float
    max_deg: float
    target_deg: float
    cmd_deg: float
    max_speed_deg_s: float
    presets: tuple[StiffnessPreset, ...]
    active_preset_index: int
    kp: float
    kd: float
    position_rad: float
    velocity_rad_s: float
    effort_nm: float
    current_a: float
    temperature_c: float
    voltage_v: float
    drive_mode: int
    fault_active: bool
    fault_code: int
    vendor_state: int | None
    cerb_limits_from_device: bool
    cerb_p_max_rad: float
    cerb_safety_protect_raw: int | None
    status_message: str
    status_level: str  # "info" | "warn" | "error"
    tx_errors: int


def _clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


class SingleMotorController:
    """Manages one CERB or VAXOR motor on a SocketCAN bus with bench safety interlocks."""

    def __init__(
        self,
        bus: CanBusInterface,
        config: ControllerConfig,
        catalog: dict[str, MotorModelProfile] | None = None,
    ) -> None:
        if config.min_deg >= config.max_deg:
            raise ValueError(
                f"软件限位无效: min_deg ({config.min_deg}) 必须小于 max_deg ({config.max_deg})"
            )
        if config.max_speed_deg_s <= 0.0:
            raise ValueError("最大斜坡速度 max_speed_deg_s 必须大于 0")
        if config.rate_hz <= 0.0:
            raise ValueError("控制频率 rate_hz 必须大于 0")

        self._bus = bus
        self._config = config
        self._catalog = catalog or load_model_catalog()
        self._profile = resolve_model_profile(config.model, self._catalog)
        self._node_id = int(config.node_id)

        if self._profile.protocol == "cerb":
            if not CERB_NODE_MIN <= self._node_id <= CERB_NODE_MAX:
                raise ValueError(f"CERB 节点号必须在 1..127，收到 {self._node_id}")
        else:
            if not VAXOR_NODE_MIN <= self._node_id <= VAXOR_NODE_MAX:
                raise ValueError(f"VAXOR 节点号必须在 1..60，收到 {self._node_id}")

        self._lock = threading.RLock()
        self._bus_op_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

        self._state = ControlState.DISABLED
        self._identity = ""
        self._sdo_probe: CerbSdoProbeResult | None = None
        self._soft_stop_deadline = 0.0
        self._tx_errors = 0

        self._status_message = "已就绪（默认失能，按 e 使能）"
        self._status_level = "info"

        self._eff_min_rad = math.radians(config.min_deg)
        self._eff_max_rad = math.radians(config.max_deg)
        self._max_speed_rad_s = math.radians(config.max_speed_deg_s)

        self._presets: tuple[StiffnessPreset, ...] = ()
        self._active_preset_idx = 1
        self._target_rad = 0.0
        self._cmd_rad = 0.0

        self._telemetry = MotorTelemetry()
        self._last_rx_mono: float | None = None
        self._rx_times: deque[float] = deque(maxlen=120)
        self._tx_times: deque[float] = deque(maxlen=120)

        self._rebuild_limits_and_presets()

    def _rebuild_limits_and_presets(self) -> None:
        min_rad = math.radians(self._config.min_deg)
        max_rad = math.radians(self._config.max_deg)
        if self._profile.protocol == "cerb":
            p_max = self._profile.cerb_limits.position_rad
            min_rad = max(min_rad, -p_max)
            max_rad = min(max_rad, p_max)
            if min_rad >= max_rad:
                min_rad, max_rad = -p_max, p_max
        self._eff_min_rad = min_rad
        self._eff_max_rad = max_rad

        presets = [
            StiffnessPreset(
                key=p.key,
                label=p.label,
                kp=_clamp(p.kp, 0.0, self._profile.kp_max),
                kd=_clamp(p.kd, 0.0, self._profile.kd_max),
            )
            for p in self._profile.presets
        ]
        default_idx = 1 if len(presets) > 1 else 0
        if self._config.custom_kp is not None or self._config.custom_kd is not None:
            base = presets[default_idx]
            kp = (
                self._config.custom_kp
                if self._config.custom_kp is not None
                else base.kp
            )
            kd = (
                self._config.custom_kd
                if self._config.custom_kd is not None
                else base.kd
            )
            presets.append(
                StiffnessPreset(
                    key=str(len(presets) + 1),
                    label="自定义",
                    kp=_clamp(kp, 0.0, self._profile.kp_max),
                    kd=_clamp(kd, 0.0, self._profile.kd_max),
                )
            )
            default_idx = len(presets) - 1
        self._presets = tuple(presets)
        self._active_preset_idx = default_idx

    def _set_status(self, message: str, level: str = "info") -> None:
        self._status_message = message
        self._status_level = level

    def start(self, *, run_thread: bool = True) -> None:
        """Probe CERB SDO (if applicable), send initial safe disable, and start loop."""
        with self._bus_op_lock:
            if self._profile.protocol == "cerb" and self._config.probe_sdo:
                probe = cerb_sdo_probe(
                    self._bus, self._node_id, self._profile.cerb_limits
                )
                with self._lock:
                    self._sdo_probe = probe
                    self._identity = probe.identity
                    if self._config.auto_match_cerb_model and probe.identity:
                        matched = match_cerb_identity(probe.identity, self._catalog)
                        if matched is not None:
                            self._profile = matched
                    self._profile = with_cerb_limits(self._profile, probe.limits)
                    self._rebuild_limits_and_presets()
                    if probe.warnings:
                        self._set_status("；".join(probe.warnings), "warn")
                    elif probe.limits_from_device:
                        self._set_status(
                            f"SDO 回读成功: P_MAX=±{math.degrees(probe.limits.position_rad):.1f}° "
                            f"KP_MAX={probe.limits.kp_limit:.0f}（默认失能，按 e 使能）",
                            "info",
                        )
            self._send_disable_burst(count=2)

        if run_thread:
            self._stop_event.clear()
            self._thread = threading.Thread(
                target=self._run_loop,
                name=f"motor-ctrl-{self._profile.protocol}-{self._node_id}",
                daemon=True,
            )
            self._thread.start()

    def _run_loop(self) -> None:
        period = 1.0 / self._config.rate_hz
        last_tick = time.monotonic()
        while not self._stop_event.is_set():
            tick_start = time.monotonic()
            dt = max(0.0, min(tick_start - last_tick, 0.1))
            last_tick = tick_start
            self.step(now=tick_start, dt=dt)
            elapsed = time.monotonic() - tick_start
            sleep_s = period - elapsed
            if sleep_s > 0.0:
                self._stop_event.wait(sleep_s)

    def _safe_send(self, frame) -> bool:
        try:
            self._bus.send(frame)
            self._tx_times.append(time.monotonic())
            return True
        except OSError:
            with self._lock:
                self._tx_errors += 1
            return False

    def _send_disable_burst(self, count: int = 3) -> None:
        for i in range(count):
            if self._profile.protocol == "cerb":
                frame = encode_cerb_mit_frame(
                    node=self._node_id,
                    position_rad=0.0,
                    velocity_rad_s=0.0,
                    kp=0.0,
                    kd=0.0,
                    effort_nm=0.0,
                    limits=self._profile.cerb_limits,
                    enabled=False,
                )
            else:
                frame = encode_vaxor_control_frame(
                    self._node_id, run=False, set_zero=False, mode=VAXOR_MODE_MIT
                )
            self._safe_send(frame)
            if i + 1 < count:
                time.sleep(0.002)

    def _merge_telemetry(self, tel: MotorTelemetry, now: float) -> None:
        cur = self._telemetry
        if tel.has_motion:
            cur.position_rad = tel.position_rad
            cur.velocity_rad_s = tel.velocity_rad_s
            cur.effort_nm = tel.effort_nm
            cur.current_a = tel.current_a
            cur.has_motion = True
        if math.isfinite(tel.temperature_c):
            cur.temperature_c = tel.temperature_c
        if tel.is_status_frame:
            if math.isfinite(tel.voltage_v):
                cur.voltage_v = tel.voltage_v
            cur.drive_mode = tel.drive_mode
            cur.fault_active = tel.fault_active
            cur.fault_code = tel.fault_code
            if tel.vendor_state is not None:
                cur.vendor_state = tel.vendor_state
            if tel.calibration_state is not None:
                cur.calibration_state = tel.calibration_state
            cur.is_status_frame = True
        cur.timestamp = now
        self._last_rx_mono = now
        self._rx_times.append(now)

    def step(self, *, now: float | None = None, dt: float | None = None) -> None:
        """Execute one deterministic RX -> safety -> ramp -> TX cycle (also used by tests)."""
        now = time.monotonic() if now is None else now
        dt = (1.0 / self._config.rate_hz) if dt is None else max(0.0, dt)

        if not self._bus_op_lock.acquire(blocking=False):
            return
        try:
            frames = self._bus.drain_rx()
            with self._lock:
                for frame in frames:
                    if self._profile.protocol == "cerb":
                        tel = decode_cerb_feedback(frame, self._node_id, self._profile)
                    else:
                        tel = decode_vaxor_feedback(frame, self._node_id, self._profile)
                    if tel is not None:
                        self._merge_telemetry(tel, now)

                age_ms = (
                    (now - self._last_rx_mono) * 1000.0
                    if self._last_rx_mono is not None
                    else None
                )
                online = age_ms is not None and age_ms <= self._config.timeout_ms

                # Watchdog & fault interlocks while ENABLED
                if self._state == ControlState.ENABLED:
                    if not online:
                        self._state = ControlState.DISABLED
                        self._set_status(
                            f"反馈超时 (>{self._config.timeout_ms:.0f}ms)，已自动失能",
                            "error",
                        )
                        self._send_disable_burst(count=3)
                        return
                    if self._telemetry.fault_active:
                        self._state = ControlState.FAULTED
                        self._set_status(
                            f"电机上报故障 0x{self._telemetry.fault_code:X}，已自动失能",
                            "error",
                        )
                        self._send_disable_burst(count=3)
                        return
                elif self._state == ControlState.FAULTED and not self._telemetry.fault_active and online:
                    self._state = ControlState.DISABLED
                    self._set_status("电机故障位已清除，当前处于失能状态", "info")

                # Track actual position when disabled so slider stays visually synced if desired?
                # Keep user's slider position untouched while disabled; sync happens on enable().
                preset = self._presets[self._active_preset_idx]
                state = self._state

                if state == ControlState.ENABLED:
                    self._target_rad = _clamp(
                        self._target_rad, self._eff_min_rad, self._eff_max_rad
                    )
                    max_step = self._max_speed_rad_s * dt
                    delta = self._target_rad - self._cmd_rad
                    if abs(delta) <= max_step:
                        self._cmd_rad = self._target_rad
                    else:
                        self._cmd_rad += math.copysign(max_step, delta)
                    self._cmd_rad = _clamp(
                        self._cmd_rad, self._eff_min_rad, self._eff_max_rad
                    )
                    cmd_pos = self._cmd_rad

                    if self._profile.protocol == "cerb":
                        mit = encode_cerb_mit_frame(
                            node=self._node_id,
                            position_rad=cmd_pos,
                            velocity_rad_s=0.0,
                            kp=preset.kp,
                            kd=preset.kd,
                            effort_nm=0.0,
                            limits=self._profile.cerb_limits,
                            enabled=True,
                        )
                        self._safe_send(mit)
                        self._safe_send(encode_cerb_sync())
                    else:
                        mit = encode_vaxor_mit_frame(
                            node=self._node_id,
                            profile=self._profile,
                            position_rad=cmd_pos,
                            velocity_rad_s=0.0,
                            kp=preset.kp,
                            kd=preset.kd,
                            effort_nm=0.0,
                        )
                        self._safe_send(mit)

                elif state == ControlState.SOFT_STOPPING:
                    if now < self._soft_stop_deadline:
                        if self._profile.protocol == "cerb":
                            damp = encode_cerb_mit_frame(
                                node=self._node_id,
                                position_rad=0.0,
                                velocity_rad_s=0.0,
                                kp=0.0,
                                kd=preset.kd,
                                effort_nm=0.0,
                                limits=self._profile.cerb_limits,
                                enabled=True,
                            )
                            self._safe_send(damp)
                            self._safe_send(encode_cerb_sync())
                        else:
                            damp = encode_vaxor_mit_frame(
                                node=self._node_id,
                                profile=self._profile,
                                position_rad=0.0,
                                velocity_rad_s=0.0,
                                kp=0.0,
                                kd=preset.kd,
                                effort_nm=0.0,
                            )
                            self._safe_send(damp)
                    else:
                        self._send_disable_burst(count=3)
                        self._state = (
                            ControlState.FAULTED
                            if self._telemetry.fault_active
                            else ControlState.DISABLED
                        )
                        self._set_status("急停软停完成，电机已失能", "warn")
                        if self._profile.protocol == "cerb":
                            self._safe_send(encode_cerb_sync())

                else:
                    # DISABLED or FAULTED: poll CERB feedback via SYNC so UI stays live
                    if self._profile.protocol == "cerb":
                        self._safe_send(encode_cerb_sync())
        finally:
            self._bus_op_lock.release()

    def enable(self) -> tuple[bool, str]:
        """Align slider & ramp to current measured position and enable motor."""
        with self._bus_op_lock:
            with self._lock:
                if self._state == ControlState.ENABLED:
                    return True, "电机已处于使能状态"
                now = time.monotonic()
                age_ms = (
                    (now - self._last_rx_mono) * 1000.0
                    if self._last_rx_mono is not None
                    else None
                )
                if age_ms is None or age_ms > self._config.timeout_ms:
                    msg = "无新鲜反馈，拒绝使能（请检查接线、供电与节点 ID）"
                    self._set_status(msg, "error")
                    return False, msg
                if self._telemetry.fault_active:
                    msg = f"电机存在未清除故障 0x{self._telemetry.fault_code:X}，拒绝使能"
                    self._set_status(msg, "error")
                    return False, msg
                if not math.isfinite(self._telemetry.position_rad):
                    msg = "当前位置反馈无效，拒绝使能"
                    self._set_status(msg, "error")
                    return False, msg

                measured = self._telemetry.position_rad
                clamped = _clamp(measured, self._eff_min_rad, self._eff_max_rad)
                self._target_rad = clamped
                self._cmd_rad = clamped

                if self._profile.protocol == "cerb":
                    preset = self._presets[self._active_preset_idx]
                    # Send initial neutral-aligned enabled frame (kp=0, kd=active_kd) first
                    frame = encode_cerb_mit_frame(
                        node=self._node_id,
                        position_rad=clamped,
                        velocity_rad_s=0.0,
                        kp=0.0,
                        kd=preset.kd,
                        effort_nm=0.0,
                        limits=self._profile.cerb_limits,
                        enabled=True,
                    )
                    self._safe_send(frame)
                else:
                    frame = encode_vaxor_control_frame(
                        self._node_id, run=True, set_zero=False, mode=VAXOR_MODE_MIT
                    )
                    self._safe_send(frame)

                self._state = ControlState.ENABLED
                if abs(measured - clamped) > 1e-3:
                    msg = (
                        f"已使能（实测 {math.degrees(measured):+.1f}° 超出软限位，"
                        f"已钳制对齐至 {math.degrees(clamped):+.1f}°）"
                    )
                    self._set_status(msg, "warn")
                else:
                    msg = f"已使能，目标自动对齐当前位置 {math.degrees(clamped):+.1f}°"
                    self._set_status(msg, "info")
                return True, msg

    def disable(self, reason: str = "电机已失能") -> None:
        """Immediately disable motor and send a disable frame burst."""
        with self._bus_op_lock:
            with self._lock:
                self._state = (
                    ControlState.FAULTED
                    if self._telemetry.fault_active
                    else ControlState.DISABLED
                )
                self._send_disable_burst(count=3)
                self._set_status(reason, "info")

    def emergency_stop(self) -> None:
        """Trigger damped soft-stop then disable (second press forces immediate disable)."""
        with self._bus_op_lock:
            with self._lock:
                if self._state == ControlState.ENABLED and self._config.soft_stop_s > 0.0:
                    self._state = ControlState.SOFT_STOPPING
                    self._soft_stop_deadline = time.monotonic() + self._config.soft_stop_s
                    preset = self._presets[self._active_preset_idx]
                    if self._profile.protocol == "cerb":
                        damp = encode_cerb_mit_frame(
                            node=self._node_id,
                            position_rad=0.0,
                            velocity_rad_s=0.0,
                            kp=0.0,
                            kd=preset.kd,
                            effort_nm=0.0,
                            limits=self._profile.cerb_limits,
                            enabled=True,
                        )
                    else:
                        damp = encode_vaxor_mit_frame(
                            node=self._node_id,
                            profile=self._profile,
                            position_rad=0.0,
                            velocity_rad_s=0.0,
                            kp=0.0,
                            kd=preset.kd,
                            effort_nm=0.0,
                        )
                    self._safe_send(damp)
                    self._set_status("急停触发：阻尼减速并即将失能...", "warn")
                else:
                    self._state = (
                        ControlState.FAULTED
                        if self._telemetry.fault_active
                        else ControlState.DISABLED
                    )
                    self._send_disable_burst(count=3)
                    self._set_status("急停：已立即失能", "warn")

    def set_target_deg(self, deg: float) -> float:
        with self._lock:
            rad = _clamp(math.radians(deg), self._eff_min_rad, self._eff_max_rad)
            self._target_rad = rad
            return math.degrees(rad)

    def nudge_target_deg(self, delta_deg: float) -> float:
        with self._lock:
            new_deg = math.degrees(self._target_rad) + delta_deg
            rad = _clamp(math.radians(new_deg), self._eff_min_rad, self._eff_max_rad)
            self._target_rad = rad
            return math.degrees(rad)

    def sync_target_to_actual(self) -> bool:
        with self._lock:
            if not math.isfinite(self._telemetry.position_rad):
                return False
            clamped = _clamp(
                self._telemetry.position_rad, self._eff_min_rad, self._eff_max_rad
            )
            self._target_rad = clamped
            if self._state != ControlState.ENABLED:
                self._cmd_rad = clamped
            return True

    def select_preset(self, index: int) -> bool:
        with self._lock:
            if not 0 <= index < len(self._presets):
                return False
            self._active_preset_idx = index
            p = self._presets[index]
            self._set_status(
                f"已切换刚度档位 [{p.key}] {p.label} (Kp={p.kp:g}, Kd={p.kd:g})",
                "info",
            )
            return True

    def set_zero(self) -> tuple[bool, str]:
        """Set motor zero position. Strictly requires DISABLED state."""
        with self._bus_op_lock:
            with self._lock:
                if self._state != ControlState.DISABLED:
                    msg = "仅失能状态允许设零点，请先按 e 或 Space 失能电机"
                    self._set_status(msg, "warn")
                    return False, msg
            if self._profile.protocol == "cerb":
                ok, msg = cerb_sdo_set_zero(self._bus, self._node_id)
                if ok:
                    self._safe_send(encode_cerb_sync())
            else:
                ok, msg = vaxor_set_zero(self._bus, self._node_id, self._profile)
            with self._lock:
                if ok:
                    self._target_rad = 0.0
                    self._cmd_rad = 0.0
                    self._set_status(msg, "info")
                else:
                    self._set_status(msg, "error")
                return ok, msg

    @staticmethod
    def _calc_hz(samples: deque[float], now: float, window_s: float = 1.0) -> float:
        recent = [t for t in samples if now - t <= window_s]
        if len(recent) < 2:
            return float(len(recent)) / window_s if recent else 0.0
        span = recent[-1] - recent[0]
        if span <= 1e-4:
            return 0.0
        return (len(recent) - 1) / span

    def snapshot(self) -> ControllerSnapshot:
        now = time.monotonic()
        with self._lock:
            age_ms = (
                (now - self._last_rx_mono) * 1000.0
                if self._last_rx_mono is not None
                else None
            )
            online = age_ms is not None and age_ms <= self._config.timeout_ms
            preset = self._presets[self._active_preset_idx]
            tel = self._telemetry
            return ControllerSnapshot(
                iface=self._bus.iface,
                model=self._profile.model,
                protocol=self._profile.protocol,
                node_id=self._node_id,
                identity=self._identity or self._profile.device_identity,
                state=self._state,
                online=online,
                feedback_age_ms=age_ms,
                rx_hz=self._calc_hz(self._rx_times, now),
                tx_hz=self._calc_hz(self._tx_times, now),
                min_deg=math.degrees(self._eff_min_rad),
                max_deg=math.degrees(self._eff_max_rad),
                target_deg=math.degrees(self._target_rad),
                cmd_deg=math.degrees(self._cmd_rad),
                max_speed_deg_s=self._config.max_speed_deg_s,
                presets=self._presets,
                active_preset_index=self._active_preset_idx,
                kp=preset.kp,
                kd=preset.kd,
                position_rad=tel.position_rad,
                velocity_rad_s=tel.velocity_rad_s,
                effort_nm=tel.effort_nm,
                current_a=tel.current_a,
                temperature_c=tel.temperature_c,
                voltage_v=tel.voltage_v,
                drive_mode=tel.drive_mode,
                fault_active=tel.fault_active,
                fault_code=tel.fault_code,
                vendor_state=tel.vendor_state,
                cerb_limits_from_device=bool(
                    self._sdo_probe and self._sdo_probe.limits_from_device
                ),
                cerb_p_max_rad=self._profile.cerb_limits.position_rad,
                cerb_safety_protect_raw=(
                    self._sdo_probe.safety_protect_raw if self._sdo_probe else None
                ),
                status_message=self._status_message,
                status_level=self._status_level,
                tx_errors=self._tx_errors,
            )

    def close(self) -> None:
        """Stop control loop and guarantee disable frames are transmitted."""
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        with self._bus_op_lock:
            try:
                self._send_disable_burst(count=3)
            except Exception:
                pass
            with self._lock:
                self._state = ControlState.DISABLED
