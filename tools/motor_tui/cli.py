"""CLI entrypoint for the standalone SocketCAN single-motor slider TUI."""

from __future__ import annotations

import argparse
import signal
import sys

from .controller import ControllerConfig
from .protocol import load_model_catalog, resolve_model_profile
from .socketcan import SocketCanBus
from .tui import MotorTuiApp


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="motor_tui.py",
        description=(
            "Linux SocketCAN CAN-FD 单电机滑块控制 TUI（支持 CERB R58/R48 与 VAXOR 2550，"
            "零第三方依赖）"
        ),
    )
    parser.add_argument(
        "--iface",
        "-i",
        default="can0",
        help="Linux SocketCAN 接口名，如 can0 或 vcan0（默认: can0）",
    )
    parser.add_argument(
        "--model",
        "-m",
        default="cerb_r58_101",
        help="电机型号或别名: cerb_r58_101|cerb_r48_101|vaxor_2550|cerb|r58|r48|vaxor（默认: cerb_r58_101）",
    )
    parser.add_argument(
        "--id",
        dest="node_id",
        type=int,
        default=None,
        help="电机节点 ID（未指定时自动扫描总线 1 秒并弹出节点选择界面）",
    )
    parser.add_argument(
        "--min-deg",
        type=float,
        default=-180.0,
        help="软件下限位，单位 deg（默认: -180.0；CERB 同时受设备 P_MAX 钳制）",
    )
    parser.add_argument(
        "--max-deg",
        type=float,
        default=180.0,
        help="软件上限位，单位 deg（默认: +180.0；CERB 同时受设备 P_MAX 钳制）",
    )
    parser.add_argument(
        "--max-speed-deg",
        type=float,
        default=60.0,
        help="目标位置斜坡限速，单位 deg/s（默认: 60.0）",
    )
    parser.add_argument(
        "--kp",
        type=float,
        default=None,
        help="自定义 MIT Kp（传入后自动添加并选中自定义刚度档位）",
    )
    parser.add_argument(
        "--kd",
        type=float,
        default=None,
        help="自定义 MIT Kd（传入后自动添加并选中自定义刚度档位）",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=100.0,
        help="控制循环频率 Hz（默认: 100.0）",
    )
    parser.add_argument(
        "--timeout-ms",
        type=float,
        default=300.0,
        help="反馈超时自动失能阈值 ms（默认: 300.0）",
    )
    parser.add_argument(
        "--scan-time",
        type=float,
        default=1.0,
        help="未传 --id 时的总线扫描时间秒数（默认: 1.0）",
    )
    parser.add_argument(
        "--no-sdo-probe",
        action="store_true",
        help="跳过 CERB 启动 SDO 量程/身份回读，直接使用 motor.yaml 默认值",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    catalog = load_model_catalog()
    try:
        profile = resolve_model_profile(args.model, catalog)
    except ValueError as exc:
        parser.error(str(exc))

    if args.min_deg >= args.max_deg:
        parser.error("--min-deg 必须小于 --max-deg")
    if args.max_speed_deg <= 0.0:
        parser.error("--max-speed-deg 必须大于 0")
    if args.rate <= 0.0:
        parser.error("--rate 必须大于 0")

    if args.node_id is not None:
        if profile.protocol == "cerb" and not (1 <= args.node_id <= 127):
            parser.error("CERB 节点 ID 范围为 1..127")
        if profile.protocol == "vaxor" and not (1 <= args.node_id <= 60):
            parser.error("VAXOR 节点 ID 范围为 1..60")

    try:
        bus = SocketCanBus(args.iface)
    except OSError as exc:
        print(f"错误: {exc}", file=sys.stderr)
        print(
            "提示: 请先配置并拉起 SocketCAN 接口，例如:\n"
            "  sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on\n"
            "或离线测试使用 vcan0:\n"
            "  sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0",
            file=sys.stderr,
        )
        return 2

    auto_match_cerb = args.model.strip().lower() == "cerb"
    base_cfg = ControllerConfig(
        model=profile.model,
        node_id=args.node_id if args.node_id is not None else 1,
        min_deg=args.min_deg,
        max_deg=args.max_deg,
        max_speed_deg_s=args.max_speed_deg,
        rate_hz=args.rate,
        timeout_ms=args.timeout_ms,
        custom_kp=args.kp,
        custom_kd=args.kd,
        probe_sdo=not args.no_sdo_probe,
        auto_match_cerb_model=auto_match_cerb,
    )

    app = MotorTuiApp(
        bus=bus,
        base_config=base_cfg,
        initial_select=args.node_id is None,
        catalog=catalog,
        scan_duration_s=args.scan_time,
    )

    def _on_sigterm(_signum, _frame):
        raise KeyboardInterrupt

    prev_sigterm = signal.signal(signal.SIGTERM, _on_sigterm)
    try:
        return app.run()
    except KeyboardInterrupt:
        return 0
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        bus.close()
