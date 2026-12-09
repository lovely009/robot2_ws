#!/usr/bin/env python3
"""Compatibility shim: authoritative tool moved to robot_sim/tools/build_usbcanfd_compat.py."""
import importlib.util
from pathlib import Path
import runpy
import sys

_TARGET = Path(__file__).resolve().parents[2] / "robot_sim" / "tools" / "build_usbcanfd_compat.py"

if __name__ == "__main__":
    runpy.run_path(str(_TARGET), run_name="__main__")
else:
    _spec = importlib.util.spec_from_file_location(__name__, _TARGET)
    _mod = importlib.util.module_from_spec(_spec)
    sys.modules[__name__] = _mod
    _spec.loader.exec_module(_mod)
