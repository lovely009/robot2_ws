#!/usr/bin/env python3
"""Single-motor SocketCAN CAN-FD slider TUI entrypoint."""

from __future__ import annotations

from pathlib import Path
import sys

# Allow direct execution via `python3 tools/motor_tui.py` from any working directory
_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from motor_tui.cli import main  # noqa: E402


if __name__ == "__main__":
    raise SystemExit(main())
