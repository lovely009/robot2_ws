"""Compatibility alias for bvh_broadcaster.motion_library.actions."""
import importlib
import sys

sys.modules[__name__] = importlib.import_module('bvh_broadcaster.motion_library.actions')
