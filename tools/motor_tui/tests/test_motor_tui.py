"""Comprehensive unit tests for tools/motor_tui (protocol, scanner, safety controller, TUI math)."""

from __future__ import annotations

from collections import deque
import math
from pathlib import Path
import struct
import sys
import time
import unittest

TOOLS_DIR = Path(__file__).resolve().parents[2]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from motor_tui.cli import build_parser
from motor_tui.controller import ControlState, ControllerConfig, SingleMotorController
from motor_tui.protocol import (
    CERB_CURRENT_CODE_A,
    CERB_FEEDBACK_ID_BASE,
    CERB_MULTI_COMMAND_ID,
    CERB_OBJ_IDENTITY,
    CERB_OBJ_KD_MAX,
    CERB_OBJ_KP_MAX,
    CERB_OBJ_P_MAX,
    CERB_OBJ_SAFETY_PROTECT,
    CERB_OBJ_SET_ZERO,
    CERB_OBJ_T_MAX,
    CERB_OBJ_V_MAX,
    CERB_SDO_REQ_ID_BASE,
    CERB_SDO_RESP_ID_BASE,
    CERB_SYNC_ID,
    CerbMitLimits,
    cerb_sdo_probe,
    cerb_sdo_set_zero,
    decode_cerb_feedback,
    decode_vaxor_feedback,
    encode_cerb_mit_frame,
    encode_vaxor_control_frame,
    encode_vaxor_mit_frame,
    load_model_catalog,
    resolve_model_profile,
    vaxor_command_id,
    vaxor_control_id,
    vaxor_reply_id,
    vaxor_set_zero,
    vaxor_status_id,
)
from motor_tui.scanner import scan_bus
from motor_tui.socketcan import (
    CAN_EFF_FLAG,
    CAN_ERR_FLAG,
    CAN_RTR_FLAG,
    CanFrame,
    pack_socketcan_frame,
    parse_socketcan_frame,
)
from motor_tui.tui import _clip_to_cols, _col_to_deg, _deg_to_col, _disp_width


class FakeCanBus:
    """In-memory CAN-FD bus test double with optional auto-responder callback."""

    def __init__(self, iface: str = "vcan0", responder=None) -> None:
        self.iface = iface
        self.sent: list[CanFrame] = []
        self.rx_queue: deque[CanFrame] = deque()
        self.responder = responder
        self.closed = False

    def inject(self, frame: CanFrame) -> None:
        self.rx_queue.append(frame)

    def send(self, frame: CanFrame) -> None:
        self.sent.append(frame)
        if self.responder is not None:
            replies = self.responder(frame)
            if replies:
                for reply in replies:
                    self.rx_queue.append(reply)

    def recv(self, timeout_s: float = 0.0) -> CanFrame | None:
        if self.rx_queue:
            return self.rx_queue.popleft()
        if timeout_s > 0.0:
            time.sleep(min(timeout_s, 0.002))
        return None

    def drain_rx(self, max_frames: int = 256) -> list[CanFrame]:
        out: list[CanFrame] = []
        while self.rx_queue and len(out) < max_frames:
            out.append(self.rx_queue.popleft())
        return out

    def close(self) -> None:
        self.closed = True


def _make_cerb_feedback(
    node: int,
    pos_rad: float = 0.0,
    motor_rpm: float = 0.0,
    current_a: float = 0.0,
    temp_c: float = 35.0,
    drive_mode: int = 0x06,
    fault_active: bool = False,
    fault_code: int = 0,
    ts: float | None = None,
) -> CanFrame:
    pos_raw = int(round(pos_rad * 32768.0 / math.pi))
    pos_raw = max(-32768, min(32767, pos_raw))
    vel_raw = int(round(motor_rpm))
    cur_raw = int(round(current_a / CERB_CURRENT_CODE_A))
    temp_raw = int(round(temp_c * 10.0))
    b11 = 0x20 if fault_active else 0x00
    payload = struct.pack(
        ">hhhHhBB",
        pos_raw,
        vel_raw,
        cur_raw,
        fault_code & 0xFFFF,
        temp_raw,
        drive_mode & 0xFF,
        b11,
    )
    return CanFrame(
        can_id=CERB_FEEDBACK_ID_BASE + node,
        data=payload,
        is_fd=True,
        is_brs=True,
        timestamp=ts if ts is not None else time.monotonic(),
    )


def _make_vaxor_status(
    node: int,
    joint_pos_rad: float = 0.0,
    joint_vel_rad_s: float = 0.0,
    current_a: float = 0.0,
    gear_ratio: float = 50.0,
    voltage_v: float = 24.5,
    fault: int = 0,
    motor_state: int = 2,
    ts: float | None = None,
) -> CanFrame:
    motor_pos = joint_pos_rad * gear_ratio
    motor_vel = joint_vel_rad_s * gear_ratio
    pos_code = int(round(motor_pos / (2.0 * math.pi) * 2097152.0)) + 0x80000000
    vel_code = int(round(motor_vel * 60.0 / (2.0 * math.pi) * 10.0)) + 0x8000
    cur_code = int(round(current_a / (11.0 / 4096.0))) + 0x8000
    payload = struct.pack(
        "<HIHHhIBBBB",
        vaxor_command_id(node),
        pos_code & 0xFFFFFFFF,
        vel_code & 0xFFFF,
        cur_code & 0xFFFF,
        int(round(voltage_v * 10.0)),
        fault & 0xFFFFFFFF,
        motor_state,
        1,
        0,
        1,
    )
    return CanFrame(
        can_id=vaxor_status_id(node),
        data=payload,
        is_fd=True,
        is_brs=True,
        timestamp=ts if ts is not None else time.monotonic(),
    )


class SocketCanCodecTests(unittest.TestCase):
    def test_pack_and_parse_fd_and_classic(self) -> None:
        raw_fd = pack_socketcan_frame(0x111, bytes(range(12)), is_fd=True, is_brs=True)
        self.assertEqual(len(raw_fd), 72)
        parsed = parse_socketcan_frame(raw_fd, timestamp=1.25)
        self.assertIsNotNone(parsed)
        assert parsed is not None
        self.assertEqual(parsed.can_id, 0x111)
        self.assertEqual(parsed.data, bytes(range(12)))
        self.assertTrue(parsed.is_fd)
        self.assertTrue(parsed.is_brs)
        self.assertEqual(parsed.timestamp, 1.25)

        raw_classic = pack_socketcan_frame(0x51E, b"\x01\x00\x00\x00\x00\x00\x00\x00", is_fd=False, is_brs=False)
        self.assertEqual(len(raw_classic), 16)
        parsed_c = parse_socketcan_frame(raw_classic)
        self.assertIsNotNone(parsed_c)
        assert parsed_c is not None
        self.assertFalse(parsed_c.is_fd)
        self.assertEqual(parsed_c.can_id, 0x51E)
        self.assertEqual(len(parsed_c.data), 8)

    def test_ignore_eff_rtr_err_and_reject_invalid_fd_len(self) -> None:
        for flag in (CAN_EFF_FLAG, CAN_RTR_FLAG, CAN_ERR_FLAG):
            raw = struct.pack("=IBBBB8s", 0x111 | flag, 8, 0, 0, 0, b"\x00" * 8)
            self.assertIsNone(parse_socketcan_frame(raw))
        with self.assertRaises(ValueError):
            pack_socketcan_frame(0x111, b"\x00" * 9, is_fd=True)


class ProtocolCodecTests(unittest.TestCase):
    def setUp(self) -> None:
        self.catalog = load_model_catalog()
        self.cerb_r58 = resolve_model_profile("cerb_r58_101", self.catalog)
        self.vaxor = resolve_model_profile("vaxor_2550", self.catalog)

    def test_cerb_single_and_high_node_mit_packing(self) -> None:
        limits = CerbMitLimits(3.14, 3.14, 2500.0, 500.0, 300.0)
        # Neutral disabled frame (node 3 -> 0x113)
        f = encode_cerb_mit_frame(3, 0.0, 0.0, 0.0, 0.0, 0.0, limits, enabled=False)
        self.assertEqual(f.can_id, 0x113)
        self.assertTrue(f.is_fd and f.is_brs)
        self.assertEqual(len(f.data), 12)
        self.assertEqual(f.data[0], 0x0C)
        # pos=0 -> 32768 (0x8000), vel=0 -> 2048 (0x800), kp=0, kd=0, t=0 -> 2048 (0x800)
        self.assertEqual(f.data[1:9], bytes([0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00]))
        self.assertEqual(f.data[9:12], b"\x00\x00\x00")

        # Enabled frame (node 20 > 15 -> single-slot 0x210 64B)
        f_hi = encode_cerb_mit_frame(20, 0.5, 0.0, 30.0, 1.0, 0.0, limits, enabled=True)
        self.assertEqual(f_hi.can_id, CERB_MULTI_COMMAND_ID)
        self.assertEqual(len(f_hi.data), 64)
        self.assertEqual(f_hi.data[0], 0xCC)
        self.assertEqual(f_hi.data[56], 20)

        # All-zero raw fields rejected per CERB spec
        with self.assertRaises(ValueError):
            encode_cerb_mit_frame(1, -3.14, -3.14, 0.0, 0.0, -300.0, limits, enabled=True)

    def test_cerb_feedback_normal_and_fault(self) -> None:
        frame = _make_cerb_feedback(
            node=2,
            pos_rad=math.pi / 4.0,
            motor_rpm=1010.0,
            current_a=2.0,
            temp_c=42.5,
        )
        tel = decode_cerb_feedback(frame, 2, self.cerb_r58)
        assert tel is not None
        self.assertTrue(tel.has_motion)
        self.assertFalse(tel.fault_active)
        self.assertAlmostEqual(tel.position_rad, math.pi / 4.0, places=3)
        expected_vel = (1010.0 * 2.0 * math.pi / 60.0) / self.cerb_r58.gear_ratio
        self.assertAlmostEqual(tel.velocity_rad_s, expected_vel, places=3)
        self.assertAlmostEqual(tel.current_a, 2.0, places=3)
        self.assertAlmostEqual(tel.effort_nm, 2.0 * self.cerb_r58.joint_nm_per_amp, places=3)
        self.assertAlmostEqual(tel.temperature_c, 42.5, places=1)

        # Fault frame: temperature preserved, motion invalid
        fault_frame = _make_cerb_feedback(
            node=2, temp_c=78.3, fault_active=True, fault_code=0x1234
        )
        ftel = decode_cerb_feedback(fault_frame, 2, self.cerb_r58)
        assert ftel is not None
        self.assertTrue(ftel.fault_active)
        self.assertEqual(ftel.fault_code, 0x1234)
        self.assertFalse(ftel.has_motion)
        self.assertTrue(math.isnan(ftel.position_rad))
        self.assertAlmostEqual(ftel.temperature_c, 78.3, places=1)

    def test_cerb_sdo_probe_and_set_zero(self) -> None:
        node = 4
        sdo_values = {
            CERB_OBJ_P_MAX: 250,   # 2.50 rad
            CERB_OBJ_V_MAX: 314,   # 3.14 rad/s
            CERB_OBJ_KP_MAX: 1000,
            CERB_OBJ_KD_MAX: 200,
            CERB_OBJ_T_MAX: 100,
            CERB_OBJ_SAFETY_PROTECT: 0,
        }
        ident_bytes = b"R48LITE_V2"

        def responder(req: CanFrame) -> list[CanFrame]:
            if req.can_id != CERB_SDO_REQ_ID_BASE + node or len(req.data) != 8:
                return []
            cmd = req.data[0]
            idx = req.data[1] | (req.data[2] << 8)
            sub = req.data[3]
            if cmd == 0x40 and idx == CERB_OBJ_IDENTITY:
                # Segmented upload initiate reply
                return [
                    CanFrame(
                        CERB_SDO_RESP_ID_BASE + node,
                        struct.pack("<BHBI", 0x41, CERB_OBJ_IDENTITY, 0, len(ident_bytes)),
                    )
                ]
            if (cmd & 0xE0) == 0x60:
                toggle = (cmd >> 4) & 1
                if toggle == 0:
                    # Segment 0: first 7 bytes, not last
                    return [
                        CanFrame(
                            CERB_SDO_RESP_ID_BASE + node,
                            bytes([0x00]) + ident_bytes[:7],
                        )
                    ]
                # Segment 1: remaining 3 bytes -> unused=4, last=1, toggle=1
                rem = ident_bytes[7:]
                unused = 7 - len(rem)
                hdr = (1 << 4) | (unused << 1) | 0x01
                return [
                    CanFrame(
                        CERB_SDO_RESP_ID_BASE + node,
                        bytes([hdr]) + rem.ljust(7, b"\x00"),
                    )
                ]
            if cmd == 0x40 and idx in sdo_values:
                return [
                    CanFrame(
                        CERB_SDO_RESP_ID_BASE + node,
                        struct.pack("<BHBI", 0x43, idx, sub, sdo_values[idx]),
                    )
                ]
            if cmd == 0x23 and idx == CERB_OBJ_SET_ZERO:
                return [
                    CanFrame(
                        CERB_SDO_RESP_ID_BASE + node,
                        struct.pack("<BHBI", 0x60, idx, sub, 0),
                    )
                ]
            return []

        bus = FakeCanBus(responder=responder)
        probe = cerb_sdo_probe(bus, node, self.cerb_r58.cerb_limits)
        self.assertTrue(probe.limits_from_device)
        self.assertEqual(probe.identity, "R48LITE_V2")
        self.assertAlmostEqual(probe.limits.position_rad, 2.50, places=4)
        self.assertAlmostEqual(probe.limits.kp_limit, 1000.0, places=4)
        self.assertEqual(probe.safety_protect_raw, 0)
        self.assertEqual(probe.warnings, [])

        ok, _msg = cerb_sdo_set_zero(bus, node)
        self.assertTrue(ok)

    def test_vaxor_mit_control_feedback_and_zero(self) -> None:
        node = 7
        frame = encode_vaxor_mit_frame(
            node=node,
            profile=self.vaxor,
            position_rad=0.5,
            velocity_rad_s=0.2,
            kp=0.008,
            kd=1.0,
            effort_nm=0.6,
        )
        self.assertEqual(frame.can_id, vaxor_command_id(node))
        self.assertEqual(len(frame.data), 12)
        self.assertTrue(frame.is_fd and frame.is_brs)
        pos_c, vel_c, kp_c, kd_c, cur_c = struct.unpack("<IHHHH", frame.data)
        self.assertEqual(kp_c, 800)
        self.assertEqual(kd_c, 100)
        decoded_motor_pos = (pos_c - 0x80000000) / 2097152.0 * 2.0 * math.pi
        self.assertAlmostEqual(decoded_motor_pos / self.vaxor.gear_ratio, 0.5, places=4)

        ctrl = encode_vaxor_control_frame(node, run=True, set_zero=False)
        self.assertEqual(ctrl.can_id, vaxor_control_id(node))
        self.assertFalse(ctrl.is_fd)
        self.assertEqual(ctrl.data, bytes([1, 0, 0, 0, 0, 0, 0, 0]))

        st = _make_vaxor_status(
            node=node,
            joint_pos_rad=-0.25,
            joint_vel_rad_s=0.1,
            current_a=0.5,
            gear_ratio=self.vaxor.gear_ratio,
            voltage_v=24.2,
            fault=0,
        )
        tel = decode_vaxor_feedback(st, node, self.vaxor)
        assert tel is not None
        self.assertTrue(tel.is_status_frame)
        self.assertAlmostEqual(tel.position_rad, -0.25, places=4)
        self.assertAlmostEqual(tel.voltage_v, 24.2, places=1)
        self.assertAlmostEqual(tel.current_a, 0.5, places=2)

        def zero_responder(req: CanFrame) -> list[CanFrame]:
            if req.can_id == vaxor_control_id(node) and req.data[1] == 1:
                return [_make_vaxor_status(node=node, joint_pos_rad=0.001)]
            return []

        bus = FakeCanBus(responder=zero_responder)
        ok, _msg = vaxor_set_zero(bus, node, self.vaxor, timeout_s=0.1)
        self.assertTrue(ok)


class ScannerAndControllerTests(unittest.TestCase):
    def test_scan_bus_discovers_cerb_and_vaxor(self) -> None:
        def responder(req: CanFrame) -> list[CanFrame]:
            if req.can_id == CERB_SYNC_ID:
                return [
                    _make_cerb_feedback(node=2, pos_rad=0.3),
                    _make_vaxor_status(node=7, joint_pos_rad=-0.1),
                ]
            if req.can_id == CERB_SDO_REQ_ID_BASE + 2 and req.data[0] == 0x40:
                # Expedited 3-byte identity "R48"
                return [
                    CanFrame(
                        CERB_SDO_RESP_ID_BASE + 2,
                        bytes([0x47, 0x08, 0x10, 0x00, ord("R"), ord("4"), ord("8"), 0]),
                    )
                ]
            return []

        bus = FakeCanBus(responder=responder)
        found = scan_bus(bus, duration_s=0.08)
        self.assertEqual([(m.protocol, m.node_id) for m in found], [("cerb", 2), ("vaxor", 7)])
        self.assertEqual(found[0].model, "cerb_r48_101")
        self.assertEqual(found[1].model, "vaxor_2550")

    def test_controller_safety_lifecycle_ramp_estop_watchdog_and_zero(self) -> None:
        now = [100.0]
        motor_pos = [math.radians(30.0)]
        fault = [False]

        def responder(req: CanFrame) -> list[CanFrame]:
            if req.can_id == CERB_SYNC_ID:
                return [
                    _make_cerb_feedback(
                        node=1,
                        pos_rad=motor_pos[0],
                        fault_active=fault[0],
                        fault_code=0x0042 if fault[0] else 0,
                        ts=now[0],
                    )
                ]
            if req.can_id == CERB_SDO_REQ_ID_BASE + 1 and req.data[0] == 0x23:
                motor_pos[0] = 0.0
                return [CanFrame(CERB_SDO_RESP_ID_BASE + 1, struct.pack("<BHBI", 0x60, CERB_OBJ_SET_ZERO, 0, 0))]
            return []

        bus = FakeCanBus(responder=responder)
        cfg = ControllerConfig(
            model="cerb_r58_101",
            node_id=1,
            min_deg=-90.0,
            max_deg=90.0,
            max_speed_deg_s=60.0,
            rate_hz=100.0,
            timeout_ms=200.0,
            soft_stop_s=0.10,
            probe_sdo=False,
        )
        ctrl = SingleMotorController(bus, cfg)
        ctrl.start(run_thread=False)

        # Offline before feedback -> enable refused
        ok, _ = ctrl.enable()
        self.assertFalse(ok)
        self.assertEqual(ctrl.snapshot().state, ControlState.DISABLED)

        # Poll once via step() -> receives feedback at +30 deg
        ctrl.step(now=now[0], dt=0.01)
        ctrl.step(now=now[0] + 0.01, dt=0.01)
        now[0] += 0.01
        snap = ctrl.snapshot()
        self.assertAlmostEqual(math.degrees(snap.position_rad), 30.0, places=1)

        # Override last_rx_mono via real monotonic timestamp for enable()
        bus.inject(_make_cerb_feedback(node=1, pos_rad=motor_pos[0], ts=time.monotonic()))
        ctrl.step(now=time.monotonic(), dt=0.01)

        # Enable aligns target & cmd to measured +30 deg (no jump!)
        ok, _ = ctrl.enable()
        self.assertTrue(ok)
        snap = ctrl.snapshot()
        self.assertEqual(snap.state, ControlState.ENABLED)
        self.assertAlmostEqual(snap.target_deg, 30.0, places=1)
        self.assertAlmostEqual(snap.cmd_deg, 30.0, places=1)

        # Set zero refused while enabled
        ok_z, _ = ctrl.set_zero()
        self.assertFalse(ok_z)

        # Command target to +90 deg -> 1 step (0.1s at 60 deg/s) should ramp +6 deg to ~36 deg
        ctrl.set_target_deg(120.0)  # clamped to 90 deg
        self.assertAlmostEqual(ctrl.snapshot().target_deg, 90.0, places=3)
        t_step = time.monotonic()
        bus.inject(_make_cerb_feedback(node=1, pos_rad=motor_pos[0], ts=t_step))
        ctrl.step(now=t_step, dt=0.1)
        self.assertAlmostEqual(ctrl.snapshot().cmd_deg, 36.0, places=1)

        # Emergency stop -> SOFT_STOPPING -> after soft_stop_s -> DISABLED
        ctrl.emergency_stop()
        self.assertEqual(ctrl.snapshot().state, ControlState.SOFT_STOPPING)
        ctrl.step(now=time.monotonic() + 0.25, dt=0.01)
        self.assertEqual(ctrl.snapshot().state, ControlState.DISABLED)

        # Set zero allowed when DISABLED
        ok_z, _ = ctrl.set_zero()
        self.assertTrue(ok_z)
        self.assertAlmostEqual(ctrl.snapshot().target_deg, 0.0, places=3)

        # Re-enable, then inject fault -> auto-disable to FAULTED
        t2 = time.monotonic()
        bus.inject(_make_cerb_feedback(node=1, pos_rad=0.0, ts=t2))
        ctrl.step(now=t2, dt=0.01)
        self.assertTrue(ctrl.enable()[0])
        fault[0] = True
        bus.inject(_make_cerb_feedback(node=1, fault_active=True, fault_code=0x0042, ts=t2 + 0.01))
        ctrl.step(now=t2 + 0.01, dt=0.01)
        self.assertEqual(ctrl.snapshot().state, ControlState.FAULTED)

        # Clear fault, re-enable, then trigger timeout watchdog -> auto-disable
        fault[0] = False
        t3 = time.monotonic()
        bus.inject(_make_cerb_feedback(node=1, pos_rad=0.0, ts=t3))
        ctrl.step(now=t3, dt=0.01)
        self.assertTrue(ctrl.enable()[0])
        # Simulate timeout > 200ms without new RX (clear any pending SYNC reply)
        bus.responder = None
        bus.rx_queue.clear()
        ctrl.step(now=t3 + 0.5, dt=0.01)
        self.assertEqual(ctrl.snapshot().state, ControlState.DISABLED)

        # Close sends disable burst
        before_close = len(bus.sent)
        ctrl.close()
        self.assertGreaterEqual(len(bus.sent) - before_close, 3)

    def test_vaxor_controller_preserves_status_voltage_across_reply_frames(self) -> None:
        node = 7
        bus = FakeCanBus()
        cfg = ControllerConfig(
            model="vaxor_2550",
            node_id=node,
            min_deg=-90.0,
            max_deg=90.0,
            max_speed_deg_s=60.0,
            timeout_ms=300.0,
            soft_stop_s=0.05,
        )
        ctrl = SingleMotorController(bus, cfg)
        ctrl.start(run_thread=False)

        t0 = time.monotonic()
        bus.inject(_make_vaxor_status(node=node, joint_pos_rad=0.2, voltage_v=24.8, ts=t0))
        ctrl.step(now=t0, dt=0.01)
        self.assertTrue(ctrl.enable()[0])

        # Inject a 12-byte reply frame (which has no voltage field); voltage must stay 24.8 V
        motor_pos = 0.25 * 50.0
        pos_code = int(round(motor_pos / (2.0 * math.pi) * 2097152.0)) + 0x80000000
        reply_payload = struct.pack(
            "<HIHH2x", vaxor_command_id(node), pos_code & 0xFFFFFFFF, 0x8000, 0x8000
        )
        bus.inject(CanFrame(vaxor_reply_id(node), reply_payload, is_fd=True, is_brs=True, timestamp=t0 + 0.01))
        ctrl.step(now=t0 + 0.01, dt=0.01)

        snap = ctrl.snapshot()
        self.assertAlmostEqual(snap.position_rad, 0.25, places=3)
        self.assertAlmostEqual(snap.voltage_v, 24.8, places=1)
        ctrl.close()


class TuiHelperAndCliTests(unittest.TestCase):
    def test_slider_col_deg_mapping(self) -> None:
        self.assertEqual(_deg_to_col(-180.0, -180.0, 180.0, 4, 41), 4)
        self.assertEqual(_deg_to_col(0.0, -180.0, 180.0, 4, 41), 24)
        self.assertEqual(_deg_to_col(180.0, -180.0, 180.0, 4, 41), 44)
        self.assertAlmostEqual(_col_to_deg(24, -180.0, 180.0, 4, 41), 0.0, places=6)

    def test_cjk_display_width_and_clipping(self) -> None:
        self.assertEqual(_disp_width("刚度: [1]低"), 11)
        self.assertEqual(_clip_to_cols("刚度测试", 5), "刚度")
        self.assertEqual(_clip_to_cols("A刚B", 4), "A刚B")

    def test_cli_parser_defaults_and_options(self) -> None:
        args = build_parser().parse_args(["--iface", "vcan0", "--model", "vaxor", "--id", "7", "--kp", "0.01"])
        self.assertEqual(args.iface, "vcan0")
        self.assertEqual(args.model, "vaxor")
        self.assertEqual(args.node_id, 7)
        self.assertAlmostEqual(args.kp, 0.01)


if __name__ == "__main__":
    unittest.main()
