"""CLI and ROS 2 entry point for the single-port FastAPI + rclpy BFF server."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import signal
import threading
from typing import Iterator

import uvicorn
from uvicorn.server import HANDLED_SIGNALS

from .app import create_app


class _GracefulBffServer(uvicorn.Server):
    """Uvicorn server that exits cleanly (code 0) on single or repeated SIGINT/SIGTERM."""

    @contextmanager
    def capture_signals(self) -> Iterator[None]:
        if threading.current_thread() is not threading.main_thread():
            yield
            return

        original_handlers = {sig: signal.getsignal(sig) for sig in HANDLED_SIGNALS}

        def _handle_signal(sig: int, frame: object) -> None:
            if self.should_exit:
                return
            self.should_exit = True
            begin_shutdown = getattr(getattr(self.config.app, 'state', None), 'begin_shutdown', None)
            if callable(begin_shutdown):
                try:
                    begin_shutdown()
                except Exception:
                    pass

        for sig in HANDLED_SIGNALS:
            signal.signal(sig, _handle_signal)
        try:
            yield
        finally:
            for sig, handler in original_handlers.items():
                signal.signal(sig, handler)


def _default_web_root() -> Path:
    return Path(__file__).resolve().parents[2] / 'web'


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='Run the Robot Workbench BFF server.')
    parser.add_argument('--host', default=os.environ.get('WEB_HOST', '0.0.0.0'))
    parser.add_argument('--port', type=int, default=int(os.environ.get('WEB_PORT', '8080')))
    parser.add_argument('--web-root', default=str(_default_web_root()))
    parser.add_argument('--model-dir', default='')
    parser.add_argument('--model-url-prefix', default='/robot_sim')
    parser.add_argument('--control-mode', choices=('bench', 'readonly'), default='bench')
    parser.add_argument('--robot-model', default='')
    parser.add_argument('--pin', default=None)
    parser.add_argument('--lease-ttl', type=float, default=10.0)
    parser.add_argument('--broadcast-hz', type=float, default=30.0)
    parser.add_argument('--vdmocap-sdk-dir', default=os.environ.get('VDMOCAP_SDK_DIR', ''))
    parser.add_argument('--vdmocap-ip', default=os.environ.get('VDMOCAP_IP', '192.168.1.9'))
    parser.add_argument(
        '--vdmocap-port',
        type=int,
        default=int(os.environ.get('VDMOCAP_PORT', '7000')),
    )
    args, _unknown = parser.parse_known_args(argv)

    app = create_app(
        web_root=args.web_root,
        model_dir=args.model_dir or None,
        model_url_prefix=args.model_url_prefix,
        control_mode=args.control_mode,
        robot_model=args.robot_model,
        lease_ttl_s=args.lease_ttl,
        pin=args.pin,
        broadcast_hz=args.broadcast_hz,
        vdmocap_sdk_dir=args.vdmocap_sdk_dir or None,
        vdmocap_ip=args.vdmocap_ip,
        vdmocap_port=args.vdmocap_port,
    )
    config = uvicorn.Config(
        app,
        host=args.host,
        port=args.port,
        log_level='info',
        timeout_graceful_shutdown=1.5,
    )
    server = _GracefulBffServer(config)
    try:
        server.run()
    finally:
        gateway = getattr(app.state, 'gateway', None)
        if gateway is not None:
            gateway.stop()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
