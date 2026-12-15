"""Compatibility alias for bvh_broadcaster.motion_library.motion_worker."""
import importlib
import sys

if __name__ == '__main__':
    from bvh_broadcaster.motion_library.motion_worker import main
    raise SystemExit(main())

sys.modules[__name__] = importlib.import_module('bvh_broadcaster.motion_library.motion_worker')
