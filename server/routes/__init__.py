"""Route modules - each defines an APIRouter included by the app."""

from .catalog import router as catalog_router
from .coverage import router as coverage_router
from .cr3bp import router as cr3bp_router
from .ephemeris import router as ephemeris_router
from .frames import router as frames_router
from .groundtrack import router as groundtrack_router
from .objectives import router as objectives_router
from .simulation import router as simulation_router
from .terminator import router as terminator_router
from .transfers import router as transfers_router

all_routers = [
    catalog_router,
    coverage_router,
    cr3bp_router,
    ephemeris_router,
    frames_router,
    groundtrack_router,
    objectives_router,
    simulation_router,
    terminator_router,
    transfers_router,
]
