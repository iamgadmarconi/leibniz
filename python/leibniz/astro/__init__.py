"""Astrodynamics catalog and SPICE ephemeris helpers."""

from .catalog import (
    BODY_CATALOG,
    BodyEntry,
    _CR3BP_DISTANCE_SCALE_KM,
    _CR3BP_SYSTEMS,
)
from .ephemeris import (
    EphemerisUnavailableError,
    KERNELS_DIR,
    KERNEL_FILES,
    body_fixed_frame_name,
    epoch_to_et,
    et_to_utc,
    get_body_positions,
    get_body_positions_at_times,
    get_body_state,
    load_kernels,
    sample_body_fixed_rotations,
    validate_body_fixed_frame,
)
from .ground_stations import (
    GROUND_STATION_CATALOG,
    GroundStationEntry,
    get_ground_station_positions,
    is_ground_station,
)

__all__ = [
    "EphemerisUnavailableError",
    "BodyEntry",
    "BODY_CATALOG",
    "GROUND_STATION_CATALOG",
    "GroundStationEntry",
    "_CR3BP_SYSTEMS",
    "_CR3BP_DISTANCE_SCALE_KM",
    "KERNELS_DIR",
    "KERNEL_FILES",
    "load_kernels",
    "body_fixed_frame_name",
    "validate_body_fixed_frame",
    "epoch_to_et",
    "et_to_utc",
    "get_body_state",
    "get_body_positions",
    "get_body_positions_at_times",
    "get_ground_station_positions",
    "is_ground_station",
    "sample_body_fixed_rotations",
]
