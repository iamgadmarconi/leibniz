"""Ground station catalog and position computation."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class GroundStationEntry:
    """Metadata for a ground station fixed to a planetary surface."""

    name: str
    code: str
    body: str  # parent body key in BODY_CATALOG (e.g. "earth")
    lat_deg: float  # geodetic latitude (degrees, north-positive)
    lon_deg: float  # geodetic longitude (degrees, east-positive)
    alt_km: float  # altitude above reference ellipsoid (km)
    network: str  # e.g. "DSN", "ESTRACK"


# WGS84 parameters for Earth
_WGS84_RE_KM = 6378.137
_WGS84_F = 1.0 / 298.257223563

GROUND_STATION_CATALOG: dict[str, GroundStationEntry] = {
    # --- NASA Deep Space Network ---
    "gs_goldstone": GroundStationEntry(
        name="Goldstone DSS-14",
        code="DSS-14",
        body="earth",
        lat_deg=35.4267,
        lon_deg=-116.8900,
        alt_km=1.001,
        network="DSN",
    ),
    "gs_canberra": GroundStationEntry(
        name="Canberra DSS-43",
        code="DSS-43",
        body="earth",
        lat_deg=-35.4014,
        lon_deg=148.9817,
        alt_km=0.680,
        network="DSN",
    ),
    "gs_madrid": GroundStationEntry(
        name="Madrid DSS-63",
        code="DSS-63",
        body="earth",
        lat_deg=40.4314,
        lon_deg=-4.2481,
        alt_km=0.834,
        network="DSN",
    ),
    # --- ESA ESTRACK ---
    "gs_cebreros": GroundStationEntry(
        name="Cebreros",
        code="CEB",
        body="earth",
        lat_deg=40.4525,
        lon_deg=-4.3678,
        alt_km=0.794,
        network="ESTRACK",
    ),
    "gs_malargue": GroundStationEntry(
        name="Malargue",
        code="MLG",
        body="earth",
        lat_deg=-35.7758,
        lon_deg=-69.3983,
        alt_km=1.550,
        network="ESTRACK",
    ),
    "gs_new_norcia": GroundStationEntry(
        name="New Norcia",
        code="NNO",
        body="earth",
        lat_deg=-31.0483,
        lon_deg=116.1917,
        alt_km=0.252,
        network="ESTRACK",
    ),
}


def is_ground_station(name: str) -> bool:
    """Return whether a name refers to a ground station."""
    return str(name).strip().lower() in GROUND_STATION_CATALOG


def get_ground_station(name: str) -> GroundStationEntry:
    """Look up a ground station by its catalog key."""
    key = str(name).strip().lower()
    entry = GROUND_STATION_CATALOG.get(key)
    if entry is None:
        raise KeyError(f"Unknown ground station: {name}")
    return entry


def geodetic_to_ecef(
    lat_rad: float,
    lon_rad: float,
    alt_km: float,
    r_eq: float = _WGS84_RE_KM,
    f: float = _WGS84_F,
) -> list[float]:
    """Convert geodetic coordinates to body-fixed Cartesian (ECEF) in km.

    Parameters
    ----------
    lat_rad : float
        Geodetic latitude in radians.
    lon_rad : float
        Geodetic longitude in radians (east-positive).
    alt_km : float
        Altitude above the reference ellipsoid in km.
    r_eq : float
        Equatorial radius of the body in km.
    f : float
        Flattening of the body.

    Returns
    -------
    list[float]
        [x, y, z] in the body-fixed frame (km).
    """
    e2 = 2.0 * f - f * f
    sin_lat = math.sin(lat_rad)
    cos_lat = math.cos(lat_rad)
    n = r_eq / math.sqrt(1.0 - e2 * sin_lat * sin_lat)
    x = (n + alt_km) * cos_lat * math.cos(lon_rad)
    y = (n + alt_km) * cos_lat * math.sin(lon_rad)
    z = (n * (1.0 - e2) + alt_km) * sin_lat
    return [x, y, z]


def get_ground_station_positions(
    station_names: list[str],
    epoch_et: float,
    t0_offset: float,
    tf_offset: float,
    n_samples: int,
) -> dict[str, Any]:
    """Compute ground station positions in ECLIPJ2000 over a time span.

    Returns the same format as ``get_body_positions()`` so the frontend can
    handle ground stations uniformly with other bodies:

        {"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}
    """
    from .ephemeris import _get_native, _with_spice_lock, load_kernels

    load_kernels()
    native = _get_native()

    dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
    sample_times = [epoch_et + t0_offset + i * dt for i in range(n_samples)]

    # Pre-compute body-fixed coordinates for each station (constant).
    station_ecef: dict[str, list[float]] = {}
    station_body_spice_id: dict[str, str] = {}
    station_body_frame: dict[str, str] = {}

    from .catalog import BODY_CATALOG

    for name in station_names:
        entry = get_ground_station(name)
        lat_rad = math.radians(entry.lat_deg)
        lon_rad = math.radians(entry.lon_deg)
        station_ecef[name] = geodetic_to_ecef(lat_rad, lon_rad, entry.alt_km)
        body_entry = BODY_CATALOG.get(entry.body)
        if body_entry is None:
            raise KeyError(f"Parent body '{entry.body}' not found in catalog")
        station_body_spice_id[name] = str(body_entry.spice_id)
        station_body_frame[name] = f"IAU_{entry.body.upper()}"

    bodies: dict[str, dict] = {}

    for name in station_names:
        ecef = station_ecef[name]
        body_id = station_body_spice_id[name]
        frame = station_body_frame[name]
        positions: list[list[float]] = []

        for et in sample_times:
            # Rotation from body-fixed to ECLIPJ2000.
            rot = _with_spice_lock(native.spice_pxform, frame, "ECLIPJ2000", et)
            # Body-fixed -> inertial.
            ix = rot[0][0] * ecef[0] + rot[0][1] * ecef[1] + rot[0][2] * ecef[2]
            iy = rot[1][0] * ecef[0] + rot[1][1] * ecef[1] + rot[1][2] * ecef[2]
            iz = rot[2][0] * ecef[0] + rot[2][1] * ecef[1] + rot[2][2] * ecef[2]
            # Parent body heliocentric position.
            pos, _ = _with_spice_lock(
                native.spice_spkpos, body_id, et, "ECLIPJ2000", "NONE", "10"
            )
            positions.append([pos[0] + ix, pos[1] + iy, pos[2] + iz])

        bodies[name] = {"positions": positions}

    return {"sample_times": sample_times, "bodies": bodies}


__all__ = [
    "GROUND_STATION_CATALOG",
    "GroundStationEntry",
    "geodetic_to_ecef",
    "get_ground_station",
    "get_ground_station_positions",
    "is_ground_station",
]
