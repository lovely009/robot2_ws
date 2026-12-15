"""Compatibility alias for bvh_broadcaster.motion_library.motion."""
import importlib
import sys

sys.modules[__name__] = importlib.import_module('bvh_broadcaster.motion_library.motion')
