"""Domain routers for the single-port FastAPI BFF."""
from __future__ import annotations

from .bench import router as bench_router
from .catalog import router as catalog_router
from .control import router as control_router
from .health import router as health_router
from .motion import router as motion_router
from .playback import router as playback_router
from .ws import router as ws_router

__all__ = [
    'bench_router',
    'catalog_router',
    'control_router',
    'health_router',
    'motion_router',
    'playback_router',
    'ws_router',
]
