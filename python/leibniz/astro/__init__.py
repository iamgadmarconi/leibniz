"""Astrodynamics catalog and ground station data."""

from .catalog import (
    BODY_CATALOG,
    BodyEntry,
    _CR3BP_DISTANCE_SCALE_KM,
    _CR3BP_SYSTEMS,
)
from .ground_stations import (
    GROUND_STATION_CATALOG,
    GroundStationEntry,
    get_ground_station_positions,
    is_ground_station,
)

__all__ = [
    "BodyEntry",
    "BODY_CATALOG",
    "_CR3BP_SYSTEMS",
    "_CR3BP_DISTANCE_SCALE_KM",
    "GROUND_STATION_CATALOG",
    "GroundStationEntry",
    "get_ground_station_positions",
    "is_ground_station",
]
