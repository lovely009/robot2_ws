"""Zero-dependency curses slider TUI for single-motor SocketCAN control."""

from __future__ import annotations

import curses
import math
import sys
import time
import unicodedata
from typing import Callable

from .controller import (
    ControlState,
    ControllerConfig,
    ControllerSnapshot,
    SingleMotorController,
)
from .protocol import MotorModelProfile, load_model_catalog, resolve_model_profile
from .scanner import DiscoveredMotor, scan_bus
from .socketcan import CanBusInterface

# Color pair IDs
CP_NORMAL = 1
CP_HEADER = 2
CP_OK = 3
CP_WARN = 4
CP_ERR = 5
CP_TARGET = 6
CP_ACTUAL = 7
CP_MUTED = 8
CP_ACTIVE_PILL = 9


def _char_width(ch: str) -> int:
    if unicodedata.combining(ch):
        return 0
    return 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1


def _disp_width(text: str) -> int:
    return sum(_char_width(ch) for ch in text)


def _clip_to_cols(text: str, max_cols: int) -> str:
    if max_cols <= 0:
        return ""
    out: list[str] = []
    cols = 0
    for ch in text:
        w = _char_width(ch)
        if cols + w > max_cols:
            break
        out.append(ch)
        cols += w
    return "".join(out)


def _pad_to_cols(text: str, total_cols: int) -> str:
    clipped = _clip_to_cols(text, total_cols)
    pad = max(0, total_cols - _disp_width(clipped))
    return clipped + (" " * pad)


def _safe_addstr(win: curses.window, y: int, x: int, text: str, attr: int = 0) -> None:
    max_y, max_x = win.getmaxyx()
    if y < 0 or y >= max_y or x >= max_x - 1:
        return
    if x < 0:
        # Drop leading characters until display offset >= -x
        skip = -x
        idx = 0
        cols = 0
        while idx < len(text) and cols < skip:
            cols += _char_width(text[idx])
            idx += 1
        text = text[idx:]
        x = 0
    avail = max_x - 1 - x
    if avail <= 0:
        return
    clipped = _clip_to_cols(text, avail)
    if not clipped:
        return
    try:
        win.addstr(y, x, clipped, attr)
    except curses.error:
        pass


def _deg_to_col(deg: float, min_deg: float, max_deg: float, x0: int, width: int) -> int:
    if width <= 1 or max_deg <= min_deg:
        return x0
    ratio = (deg - min_deg) / (max_deg - min_deg)
    ratio = 0.0 if ratio < 0.0 else 1.0 if ratio > 1.0 else ratio
    return x0 + int(round(ratio * (width - 1)))


def _col_to_deg(col: int, min_deg: float, max_deg: float, x0: int, width: int) -> float:
    if width <= 1:
        return min_deg
    ratio = (col - x0) / float(width - 1)
    ratio = 0.0 if ratio < 0.0 else 1.0 if ratio > 1.0 else ratio
    return min_deg + ratio * (max_deg - min_deg)


def _fmt_float(val: float, fmt: str = "+7.2f", fallback: str = "    N/A") -> str:
    return format(val, fmt) if math.isfinite(val) else fallback


def _init_colors() -> None:
    curses.start_color()
    try:
        curses.use_default_colors()
        bg = -1
    except curses.error:
        bg = curses.COLOR_BLACK
    curses.init_pair(CP_NORMAL, curses.COLOR_WHITE, bg)
    curses.init_pair(CP_HEADER, curses.COLOR_BLACK, curses.COLOR_CYAN)
    curses.init_pair(CP_OK, curses.COLOR_GREEN, bg)
    curses.init_pair(CP_WARN, curses.COLOR_YELLOW, bg)
    curses.init_pair(CP_ERR, curses.COLOR_RED, bg)
    curses.init_pair(CP_TARGET, curses.COLOR_CYAN, bg)
    curses.init_pair(CP_ACTUAL, curses.COLOR_MAGENTA, bg)
    curses.init_pair(CP_MUTED, curses.COLOR_WHITE, bg)
    curses.init_pair(CP_ACTIVE_PILL, curses.COLOR_BLACK, curses.COLOR_GREEN)


class MotorTuiApp:
    """Interactive curses TUI wrapping SingleMotorController and bus node picker."""

    def __init__(
        self,
        bus: CanBusInterface,
        base_config: ControllerConfig,
        *,
        initial_select: bool = False,
        catalog: dict[str, MotorModelProfile] | None = None,
        scan_duration_s: float = 1.0,
    ) -> None:
        self._bus = bus
        self._base_config = base_config
        self._initial_select = initial_select
        self._catalog = catalog or load_model_catalog()
        self._scan_duration_s = scan_duration_s
        self._controller: SingleMotorController | None = None

        # Slider hit-test geometry updated every render
        self._track_y = 6
        self._track_x0 = 4
        self._track_width = 40
        self._preset_regions: list[tuple[int, int, int, int]] = []  # (y, x0, x1, idx)
        self._dragging = False

        # Modal state
        self._modal: str | None = None  # None | "goto" | "zero_confirm"
        self._goto_buf = ""
        self._ui_notice = ""
        self._ui_notice_level = "info"
        self._ui_notice_until = 0.0

    def _flash_notice(self, text: str, level: str = "info", duration_s: float = 3.0) -> None:
        self._ui_notice = text
        self._ui_notice_level = level
        self._ui_notice_until = time.monotonic() + duration_s

    def _stop_controller(self) -> None:
        if self._controller is not None:
            try:
                self._controller.close()
            finally:
                self._controller = None

    def _attach_controller(self, model: str, node_id: int, *, auto_match_cerb: bool = False) -> None:
        self._stop_controller()
        cfg = ControllerConfig(
            model=model,
            node_id=node_id,
            min_deg=self._base_config.min_deg,
            max_deg=self._base_config.max_deg,
            max_speed_deg_s=self._base_config.max_speed_deg_s,
            rate_hz=self._base_config.rate_hz,
            timeout_ms=self._base_config.timeout_ms,
            soft_stop_s=self._base_config.soft_stop_s,
            custom_kp=self._base_config.custom_kp,
            custom_kd=self._base_config.custom_kd,
            probe_sdo=self._base_config.probe_sdo,
            auto_match_cerb_model=auto_match_cerb,
        )
        ctrl = SingleMotorController(self._bus, cfg, catalog=self._catalog)
        ctrl.start(run_thread=True)
        self._controller = ctrl

    def run(self) -> int:
        # Enable SGR/button-event drag tracking on xterm-compatible terminals
        mouse_drag_enabled = False
        try:
            if sys.stdout.isatty():
                sys.stdout.write("\033[?1002h")
                sys.stdout.flush()
                mouse_drag_enabled = True
            return curses.wrapper(self._main)
        finally:
            self._stop_controller()
            if mouse_drag_enabled:
                try:
                    sys.stdout.write("\033[?1002l")
                    sys.stdout.flush()
                except OSError:
                    pass

    def _main(self, stdscr: curses.window) -> int:
        curses.curs_set(0)
        stdscr.keypad(True)
        stdscr.timeout(33)  # ~30 FPS UI refresh
        _init_colors()
        try:
            curses.mousemask(curses.ALL_MOUSE_EVENTS | curses.REPORT_MOUSE_POSITION)
            curses.mouseinterval(0)
        except curses.error:
            pass

        if self._initial_select:
            picked = self._run_picker(stdscr, allow_cancel=False)
            if picked is None:
                return 0
            model, node_id = picked
            self._attach_controller(model, node_id, auto_match_cerb=False)
        else:
            self._attach_controller(
                self._base_config.model,
                self._base_config.node_id,
                auto_match_cerb=self._base_config.auto_match_cerb_model,
            )

        while True:
            if self._controller is None:
                return 0
            snap = self._controller.snapshot()
            self._render_main(stdscr, snap)
            key = stdscr.getch()
            if key == -1:
                continue
            if not self._handle_main_key(stdscr, key, snap):
                return 0

    def _run_picker(
        self,
        stdscr: curses.window,
        *,
        allow_cancel: bool,
    ) -> tuple[str, int] | None:
        """Scan the SocketCAN bus and let the user pick a discovered or manual motor."""
        self._stop_controller()
        nodes: list[DiscoveredMotor] = []
        selected = 0
        status = ""

        def do_scan() -> None:
            nonlocal nodes, selected, status
            stdscr.erase()
            _safe_addstr(
                stdscr,
                1,
                2,
                f" 电机总线扫描 — 接口: {self._bus.iface} ",
                curses.color_pair(CP_HEADER) | curses.A_BOLD,
            )
            _safe_addstr(
                stdscr,
                3,
                2,
                f"正在发送 CERB SYNC (0x080) 并监听 {self._scan_duration_s:.1f}s ...",
                curses.color_pair(CP_WARN),
            )
            stdscr.refresh()
            nodes = scan_bus(
                self._bus,
                duration_s=self._scan_duration_s,
                catalog=self._catalog,
                probe_cerb_identity=self._base_config.probe_sdo,
            )
            selected = 0
            if nodes:
                status = f"发现 {len(nodes)} 个电机节点，方向键选择后按 Enter 连接"
            else:
                status = "未发现节点：按 r 重新扫描，或按 n 手动输入型号与 ID"

        do_scan()

        while True:
            stdscr.erase()
            max_y, max_x = stdscr.getmaxyx()
            _safe_addstr(
                stdscr,
                0,
                0,
                _pad_to_cols(f" 单电机 CAN-FD 节点选择 | 接口: {self._bus.iface} ", max(1, max_x - 1)),
                curses.color_pair(CP_HEADER) | curses.A_BOLD,
            )
            _safe_addstr(stdscr, 2, 2, status, curses.color_pair(CP_WARN if not nodes else CP_OK))

            if nodes:
                for idx, item in enumerate(nodes):
                    row = 4 + idx
                    if row >= max_y - 3:
                        break
                    prefix = "▶ " if idx == selected else "  "
                    attr = (
                        curses.color_pair(CP_ACTIVE_PILL) | curses.A_BOLD
                        if idx == selected
                        else curses.color_pair(CP_NORMAL)
                    )
                    _safe_addstr(stdscr, row, 2, f"{prefix}{item.label}", attr)
            else:
                _safe_addstr(
                    stdscr,
                    4,
                    4,
                    "(暂无在线节点 — 请检查供电、终端电阻、1M/5M CAN-FD 波特率)",
                    curses.A_DIM,
                )

            footer = " [↑/↓] 选择  [Enter] 连接  [r] 重新扫描  [n] 手动输入  [q] " + (
                "返回" if allow_cancel else "退出"
            )
            _safe_addstr(stdscr, max_y - 1, 0, footer, curses.A_REVERSE)
            stdscr.refresh()

            ch = stdscr.getch()
            if ch == -1:
                continue
            if ch in (ord("q"), 27):  # q or Esc
                return None
            if ch in (ord("r"), ord("R")):
                do_scan()
                continue
            if ch in (curses.KEY_UP, ord("k")) and nodes:
                selected = (selected - 1) % len(nodes)
            elif ch in (curses.KEY_DOWN, ord("j")) and nodes:
                selected = (selected + 1) % len(nodes)
            elif ch in (curses.KEY_ENTER, 10, 13) and nodes:
                chosen = nodes[selected]
                return chosen.model, chosen.node_id
            elif ch in (ord("n"), ord("N")):
                manual = self._prompt_manual_motor(stdscr)
                if manual is not None:
                    return manual

    def _prompt_manual_motor(self, stdscr: curses.window) -> tuple[str, int] | None:
        """Simple inline prompt to enter '<model> <id>' manually (e.g. 'cerb_r58_101 1')."""
        buf = f"{self._base_config.model} 1"
        err = ""
        while True:
            stdscr.erase()
            max_y, max_x = stdscr.getmaxyx()
            _safe_addstr(
                stdscr,
                0,
                0,
                _pad_to_cols(" 手动指定电机 ", max(1, max_x - 1)),
                curses.color_pair(CP_HEADER) | curses.A_BOLD,
            )
            _safe_addstr(
                stdscr,
                2,
                2,
                "输入格式: <型号或别名> <节点ID>   (例: cerb_r58_101 1  或  r48 2  或  vaxor 7)",
            )
            _safe_addstr(stdscr, 4, 2, f"> {buf}_", curses.color_pair(CP_TARGET) | curses.A_BOLD)
            if err:
                _safe_addstr(stdscr, 6, 2, err, curses.color_pair(CP_ERR))
            _safe_addstr(stdscr, max_y - 1, 0, " [Enter] 确认  [Esc] 取消 ", curses.A_REVERSE)
            stdscr.refresh()

            ch = stdscr.getch()
            if ch == -1:
                continue
            if ch == 27:
                return None
            if ch in (curses.KEY_ENTER, 10, 13):
                parts = buf.strip().split()
                if len(parts) != 2:
                    err = "请输入两个字段：<型号> <节点ID>"
                    continue
                try:
                    profile = resolve_model_profile(parts[0], self._catalog)
                    node_id = int(parts[1])
                    if profile.protocol == "cerb" and not (1 <= node_id <= 127):
                        raise ValueError("CERB 节点 ID 范围 1..127")
                    if profile.protocol == "vaxor" and not (1 <= node_id <= 60):
                        raise ValueError("VAXOR 节点 ID 范围 1..60")
                    return profile.model, node_id
                except ValueError as exc:
                    err = str(exc)
            elif ch in (curses.KEY_BACKSPACE, 127, 8):
                buf = buf[:-1]
            elif 32 <= ch <= 126:
                buf += chr(ch)

    def _render_main(self, stdscr: curses.window, snap: ControllerSnapshot) -> None:
        stdscr.erase()
        max_y, max_x = stdscr.getmaxyx()

        if max_y < 16 or max_x < 58:
            _safe_addstr(
                stdscr,
                1,
                2,
                f"终端窗口过小 ({max_x}x{max_y})，请放大至至少 58x16",
                curses.color_pair(CP_WARN) | curses.A_BOLD,
            )
            _safe_addstr(stdscr, 3, 2, "按 Space 急停 / 按 q 安全退出")
            stdscr.refresh()
            return

        # ── Row 0: Header bar ────────────────────────────────────────────────
        ident_tag = f" [{snap.identity}]" if snap.identity else ""
        header_left = f" 单电机滑块控制 | {snap.iface} | {snap.model}{ident_tag} | ID={snap.node_id}"
        _safe_addstr(
            stdscr,
            0,
            0,
            _pad_to_cols(header_left, max_x - 1),
            curses.color_pair(CP_HEADER) | curses.A_BOLD,
        )

        # ── Row 2: Live state / health badges ────────────────────────────────
        if snap.state == ControlState.ENABLED:
            state_txt, state_attr = " ● ENABLED ", curses.color_pair(CP_OK) | curses.A_BOLD | curses.A_REVERSE
        elif snap.state == ControlState.SOFT_STOPPING:
            state_txt, state_attr = " ! SOFT-STOP ", curses.color_pair(CP_WARN) | curses.A_BOLD | curses.A_REVERSE
        elif snap.state == ControlState.FAULTED:
            state_txt, state_attr = " X FAULTED ", curses.color_pair(CP_ERR) | curses.A_BOLD | curses.A_REVERSE
        else:
            state_txt, state_attr = " ○ DISABLED ", curses.A_REVERSE

        online_txt = "ONLINE" if snap.online else "OFFLINE"
        online_attr = curses.color_pair(CP_OK if snap.online else CP_ERR) | curses.A_BOLD
        age_str = f"{snap.feedback_age_ms:4.0f}ms" if snap.feedback_age_ms is not None else "  --ms"
        freq_str = f"RX:{snap.rx_hz:4.0f}Hz  TX:{snap.tx_hz:4.0f}Hz"

        _safe_addstr(stdscr, 2, 2, state_txt, state_attr)
        x = 2 + _disp_width(state_txt) + 2
        _safe_addstr(stdscr, 2, x, f"[{online_txt}]", online_attr)
        x += _disp_width(f"[{online_txt}]") + 2
        _safe_addstr(stdscr, 2, x, f"年龄:{age_str}  {freq_str}")

        # Row 3: Protocol metadata (CERB SDO limits & 0x2650 protect)
        if snap.protocol == "cerb":
            lim_src = "设备SDO" if snap.cerb_limits_from_device else "默认yaml"
            prot = (
                "保护:ON"
                if snap.cerb_safety_protect_raw == 0
                else "保护:OFF!"
                if snap.cerb_safety_protect_raw == 1
                else "保护:未知"
            )
            prot_attr = (
                curses.color_pair(CP_WARN) | curses.A_BOLD
                if snap.cerb_safety_protect_raw == 1
                else curses.A_DIM
            )
            meta = f"量程({lim_src}): ±{math.degrees(snap.cerb_p_max_rad):.1f}° | 限速: {snap.max_speed_deg_s:.0f}°/s | "
            _safe_addstr(stdscr, 3, 2, meta, curses.A_DIM)
            _safe_addstr(stdscr, 3, 2 + _disp_width(meta), prot, prot_attr)
        else:
            meta = f"VAXOR MIT | 软限位: [{snap.min_deg:+.0f}°, {snap.max_deg:+.0f}°] | 限速: {snap.max_speed_deg_s:.0f}°/s"
            _safe_addstr(stdscr, 3, 2, meta, curses.A_DIM)

        # ── Rows 5..8: Position Slider Panel ─────────────────────────────────
        _safe_addstr(stdscr, 5, 2, "位置滑块 (鼠标点击/拖拽 或 ←/→ 微调)", curses.A_BOLD)
        legend = "◆目标  ●实测  ◈重合"
        _safe_addstr(stdscr, 5, max(2, max_x - _disp_width(legend) - 3), legend, curses.A_DIM)

        track_x0 = 4
        track_width = max(20, max_x - 8)
        track_y = 6
        self._track_y = track_y
        self._track_x0 = track_x0
        self._track_width = track_width

        target_col = _deg_to_col(snap.target_deg, snap.min_deg, snap.max_deg, track_x0, track_width)
        cmd_col = _deg_to_col(snap.cmd_deg, snap.min_deg, snap.max_deg, track_x0, track_width)
        actual_deg = math.degrees(snap.position_rad) if math.isfinite(snap.position_rad) else math.nan
        actual_col = (
            _deg_to_col(actual_deg, snap.min_deg, snap.max_deg, track_x0, track_width)
            if math.isfinite(actual_deg)
            else None
        )
        zero_col = (
            _deg_to_col(0.0, snap.min_deg, snap.max_deg, track_x0, track_width)
            if snap.min_deg <= 0.0 <= snap.max_deg
            else None
        )

        # Draw slider end caps
        _safe_addstr(stdscr, track_y, track_x0 - 1, "[", curses.A_DIM)
        _safe_addstr(stdscr, track_y, track_x0 + track_width, "]", curses.A_DIM)

        fill_a = zero_col if zero_col is not None else track_x0
        fill_lo, fill_hi = (fill_a, target_col) if fill_a <= target_col else (target_col, fill_a)

        for col in range(track_x0, track_x0 + track_width):
            ch = "━" if fill_lo <= col <= fill_hi else "─"
            attr = curses.color_pair(CP_TARGET) if fill_lo <= col <= fill_hi else curses.A_DIM
            if zero_col is not None and col == zero_col:
                ch = "┼"
            if snap.state == ControlState.ENABLED and col == cmd_col and cmd_col != target_col:
                ch = "▸" if target_col > cmd_col else "◂"
                attr = curses.color_pair(CP_WARN) | curses.A_BOLD
            if actual_col is not None and col == actual_col and col == target_col:
                ch = "◈"
                attr = curses.color_pair(CP_OK) | curses.A_BOLD
            elif col == target_col:
                ch = "◆"
                attr = curses.color_pair(CP_TARGET) | curses.A_BOLD
            elif actual_col is not None and col == actual_col:
                ch = "●"
                attr = curses.color_pair(CP_ACTUAL) | curses.A_BOLD
            _safe_addstr(stdscr, track_y, col, ch, attr)

        # Scale ticks on row 7
        min_lbl = f"{snap.min_deg:+.0f}°"
        max_lbl = f"{snap.max_deg:+.0f}°"
        _safe_addstr(stdscr, track_y + 1, track_x0, min_lbl, curses.A_DIM)
        if zero_col is not None:
            z_lbl = "0°"
            zx = max(track_x0 + len(min_lbl) + 1, min(zero_col, track_x0 + track_width - len(max_lbl) - 3))
            _safe_addstr(stdscr, track_y + 1, zx, z_lbl, curses.A_DIM)
        _safe_addstr(stdscr, track_y + 1, track_x0 + track_width - len(max_lbl), max_lbl, curses.A_DIM)

        # ── Rows 9..13: Telemetry Grid ───────────────────────────────────────
        target_rad = math.radians(snap.target_deg)
        err_deg = (snap.target_deg - actual_deg) if math.isfinite(actual_deg) else math.nan
        vel_deg_s = math.degrees(snap.velocity_rad_s) if math.isfinite(snap.velocity_rad_s) else math.nan

        _safe_addstr(
            stdscr,
            9,
            2,
            f"目标位置: {snap.target_deg:+7.2f}° ({target_rad:+6.3f} rad)   "
            f"斜坡指令: {snap.cmd_deg:+7.2f}°",
            curses.color_pair(CP_TARGET) | curses.A_BOLD,
        )
        _safe_addstr(
            stdscr,
            10,
            2,
            f"实测位置: {_fmt_float(actual_deg)}° ({_fmt_float(snap.position_rad, '+6.3f', '   N/A')} rad)   "
            f"跟踪误差: {_fmt_float(err_deg)}°",
            curses.color_pair(CP_ACTUAL),
        )
        _safe_addstr(
            stdscr,
            11,
            2,
            f"角速度  : {_fmt_float(vel_deg_s)}°/s ({_fmt_float(snap.velocity_rad_s, '+6.2f', '   N/A')} rad/s)   "
            f"力矩/电流: {_fmt_float(snap.effort_nm, '+6.2f', '   N/A')} N·m / {_fmt_float(snap.current_a, '+5.2f', '  N/A')} A",
        )

        if snap.protocol == "cerb":
            extra = f"线圈温度: {_fmt_float(snap.temperature_c, '5.1f', '  N/A')} °C"
        else:
            v_str = _fmt_float(snap.voltage_v, "5.1f", "  N/A")
            st_str = str(snap.vendor_state) if snap.vendor_state is not None else "--"
            extra = f"母线电压: {v_str} V   驱动态: {st_str}"

        fault_str = f"FAULT 0x{snap.fault_code:X}" if snap.fault_active else "无故障 (0x0)"
        fault_attr = curses.color_pair(CP_ERR) | curses.A_BOLD if snap.fault_active else curses.color_pair(CP_OK)
        fault_prefix = f"{extra}   模式: 0x{snap.drive_mode:02X}   故障: "
        _safe_addstr(stdscr, 12, 2, fault_prefix)
        _safe_addstr(
            stdscr,
            12,
            2 + _disp_width(fault_prefix),
            fault_str,
            fault_attr,
        )

        # ── Row 14: Stiffness Preset Pills ───────────────────────────────────
        preset_y = 14
        preset_lbl = "刚度预设: "
        _safe_addstr(stdscr, preset_y, 2, preset_lbl, curses.A_BOLD)
        px = 2 + _disp_width(preset_lbl)
        self._preset_regions.clear()
        for idx, preset in enumerate(snap.presets):
            pill = f" [{preset.key}]{preset.label} "
            pill_w = _disp_width(pill)
            active = idx == snap.active_preset_index
            attr = (
                curses.color_pair(CP_ACTIVE_PILL) | curses.A_BOLD
                if active
                else curses.A_DIM
            )
            _safe_addstr(stdscr, preset_y, px, pill, attr)
            self._preset_regions.append((preset_y, px, px + pill_w - 1, idx))
            px += pill_w + 1
        _safe_addstr(
            stdscr,
            preset_y,
            px + 1,
            f"Kp={snap.kp:g}  Kd={snap.kd:g}",
            curses.A_BOLD,
        )

        # ── Row 16 (or max_y - 3): Status / Modal Prompt ─────────────────────
        status_y = min(16, max_y - 3)
        now = time.monotonic()
        if self._modal == "goto":
            prompt = (
                f"输入精确目标角度 ({snap.min_deg:+.1f}~{snap.max_deg:+.1f}°): "
                f"{self._goto_buf}_   [Enter确认 / Esc取消]"
            )
            _safe_addstr(stdscr, status_y, 2, prompt, curses.color_pair(CP_TARGET) | curses.A_BOLD)
        elif self._modal == "zero_confirm":
            _safe_addstr(
                stdscr,
                status_y,
                2,
                "⚠ 确认将当前机械位置设为零点？按 y 确认，其他键取消",
                curses.color_pair(CP_WARN) | curses.A_BOLD | curses.A_REVERSE,
            )
        else:
            if now < self._ui_notice_until and self._ui_notice:
                msg, lvl = self._ui_notice, self._ui_notice_level
            else:
                msg, lvl = snap.status_message, snap.status_level
            cp = CP_ERR if lvl == "error" else CP_WARN if lvl == "warn" else CP_OK
            _safe_addstr(stdscr, status_y, 2, f"状态: {msg}", curses.color_pair(cp))

        # ── Footer: Keybinding Reference ─────────────────────────────────────
        foot1 = " [e]使能/失能  [Space]急停  [←/→]±1°  [a/d]±5°  [PgUp/Dn]±15°  [g]输角度  [r]归0°"
        foot2 = " [1/2/3]刚度档位  [s]对齐实测  [z]设零点(失能)  [m]切换电机  [q]安全退出"
        _safe_addstr(stdscr, max_y - 2, 0, _pad_to_cols(foot1, max_x - 1), curses.A_REVERSE)
        _safe_addstr(stdscr, max_y - 1, 0, _pad_to_cols(foot2, max_x - 1), curses.A_REVERSE)
        stdscr.refresh()

    def _handle_main_key(
        self,
        stdscr: curses.window,
        key: int,
        snap: ControllerSnapshot,
    ) -> bool:
        assert self._controller is not None

        # Space ALWAYS triggers E-stop even inside modals!
        if key == ord(" "):
            self._modal = None
            self._dragging = False
            self._controller.emergency_stop()
            return True

        # Modal input handling
        if self._modal == "zero_confirm":
            self._modal = None
            if key in (ord("y"), ord("Y")):
                ok, msg = self._controller.set_zero()
                self._flash_notice(msg, "info" if ok else "error")
            else:
                self._flash_notice("已取消设零点", "info", 2.0)
            return True

        if self._modal == "goto":
            if key == 27:  # Esc
                self._modal = None
                self._flash_notice("已取消角度输入", "info", 1.5)
            elif key in (curses.KEY_ENTER, 10, 13):
                raw = self._goto_buf.strip()
                self._modal = None
                if raw:
                    try:
                        val = float(raw)
                        if not math.isfinite(val):
                            raise ValueError("非有效数字")
                        applied = self._controller.set_target_deg(val)
                        self._flash_notice(f"目标角度已设为 {applied:+.2f}°", "info", 2.5)
                    except ValueError:
                        self._flash_notice(f"无效角度输入: {raw!r}", "error", 2.5)
            elif key in (curses.KEY_BACKSPACE, 127, 8):
                self._goto_buf = self._goto_buf[:-1]
            elif key in (ord("-"), ord("+"), ord(".")) or (ord("0") <= key <= ord("9")):
                if len(self._goto_buf) < 12:
                    self._goto_buf += chr(key)
            return True

        # Mouse click & drag handling
        if key == curses.KEY_MOUSE:
            try:
                _id, mx, my, _mz, bstate = curses.getmouse()
            except curses.error:
                return True

            pressed = bool(bstate & curses.BUTTON1_PRESSED)
            clicked = bool(bstate & curses.BUTTON1_CLICKED)
            released = bool(bstate & curses.BUTTON1_RELEASED)
            moved = bool(bstate & curses.REPORT_MOUSE_POSITION)

            # Preset pill click
            if pressed or clicked:
                for py, x0, x1, idx in self._preset_regions:
                    if my == py and x0 <= mx <= x1:
                        self._controller.select_preset(idx)
                        return True

            # Slider hit & drag
            on_slider_y = abs(my - self._track_y) <= 1
            on_slider_x = (self._track_x0 - 1) <= mx <= (self._track_x0 + self._track_width)

            if pressed and on_slider_y and on_slider_x:
                self._dragging = True
                deg = _col_to_deg(mx, snap.min_deg, snap.max_deg, self._track_x0, self._track_width)
                self._controller.set_target_deg(deg)
            elif clicked and on_slider_y and on_slider_x:
                self._dragging = False
                deg = _col_to_deg(mx, snap.min_deg, snap.max_deg, self._track_x0, self._track_width)
                self._controller.set_target_deg(deg)
            elif moved and self._dragging:
                deg = _col_to_deg(mx, snap.min_deg, snap.max_deg, self._track_x0, self._track_width)
                self._controller.set_target_deg(deg)
            elif released:
                self._dragging = False
            return True

        # Standard keybindings
        if key in (ord("q"), ord("Q")):
            return False
        if key in (ord("e"), ord("E")):
            if snap.state == ControlState.ENABLED:
                self._controller.disable("手动失能")
            else:
                self._controller.enable()
        elif key == curses.KEY_LEFT:
            self._controller.nudge_target_deg(-1.0)
        elif key == curses.KEY_RIGHT:
            self._controller.nudge_target_deg(+1.0)
        elif key in (curses.KEY_SLEFT, ord("a")):
            self._controller.nudge_target_deg(-5.0)
        elif key in (curses.KEY_SRIGHT, ord("d")):
            self._controller.nudge_target_deg(+5.0)
        elif key in (curses.KEY_PPAGE, ord("A")):
            self._controller.nudge_target_deg(-15.0)
        elif key in (curses.KEY_NPAGE, ord("D")):
            self._controller.nudge_target_deg(+15.0)
        elif key in (ord("r"), ord("R")):
            applied = self._controller.set_target_deg(0.0)
            self._flash_notice(f"目标已设为 {applied:+.1f}°", "info", 2.0)
        elif key in (ord("s"), ord("S")):
            if self._controller.sync_target_to_actual():
                self._flash_notice("目标滑块已对齐当前实测位置", "info", 2.0)
            else:
                self._flash_notice("暂无有效实测位置", "warn", 2.0)
        elif key in (ord("g"), ord("G")):
            self._modal = "goto"
            self._goto_buf = ""
        elif key in (ord("z"), ord("Z")):
            if snap.state != ControlState.DISABLED:
                self._flash_notice("仅失能状态允许设零点，请先按 e 或 Space 失能", "warn", 3.0)
            else:
                self._modal = "zero_confirm"
        elif key in (ord("m"), ord("M")):
            # Auto-disable current motor before switching
            prev_model = snap.model
            prev_id = snap.node_id
            picked = self._run_picker(stdscr, allow_cancel=True)
            if picked is not None:
                self._attach_controller(picked[0], picked[1], auto_match_cerb=False)
            else:
                # Re-attach previous motor safely in disabled state
                self._attach_controller(prev_model, prev_id, auto_match_cerb=False)
        elif ord("1") <= key <= ord("9"):
            idx = key - ord("1")
            if idx < len(snap.presets):
                self._controller.select_preset(idx)
        return True
