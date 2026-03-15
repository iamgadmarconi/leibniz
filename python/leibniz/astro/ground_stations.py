"""Ground station catalog backed by NAIF station SPK kernels."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class GroundStationEntry:
    """Metadata for a ground station."""

    name: str
    code: str
    spice_id: int  # 0 = no SPICE kernel (positioned via lat/lon only)
    complex: str
    network: str  # e.g. "DSN", "ESTRACK"
    lat_deg: float = 0.0  # geodetic latitude (degrees)
    lon_deg: float = 0.0  # geodetic longitude (degrees east)


# ---------------------------------------------------------------------------
# DSN stations from earthstns_itrf93_201023.bsp
# SPICE IDs follow the convention 399000 + DSS number.
# Geodetic coordinates from the JPL DSN station location database.
# ---------------------------------------------------------------------------
_DSN_STATIONS: dict[str, GroundStationEntry] = {
    "gs_dss13": GroundStationEntry(name="DSS-13 (34m)", code="DSS-13", spice_id=399013, complex="Goldstone", network="DSN", lat_deg=35.2478, lon_deg=-116.7945),
    "gs_dss14": GroundStationEntry(name="DSS-14 (70m)", code="DSS-14", spice_id=399014, complex="Goldstone", network="DSN", lat_deg=35.4260, lon_deg=-116.8899),
    "gs_dss15": GroundStationEntry(name="DSS-15 (34m)", code="DSS-15", spice_id=399015, complex="Goldstone", network="DSN", lat_deg=35.4219, lon_deg=-116.8873),
    "gs_dss24": GroundStationEntry(name="DSS-24 (34m)", code="DSS-24", spice_id=399024, complex="Goldstone", network="DSN", lat_deg=35.3399, lon_deg=-116.8747),
    "gs_dss25": GroundStationEntry(name="DSS-25 (34m)", code="DSS-25", spice_id=399025, complex="Goldstone", network="DSN", lat_deg=35.3381, lon_deg=-116.8780),
    "gs_dss26": GroundStationEntry(name="DSS-26 (34m)", code="DSS-26", spice_id=399026, complex="Goldstone", network="DSN", lat_deg=35.3375, lon_deg=-116.8735),
    "gs_dss34": GroundStationEntry(name="DSS-34 (34m)", code="DSS-34", spice_id=399034, complex="Canberra", network="DSN", lat_deg=-35.3984, lon_deg=148.9819),
    "gs_dss35": GroundStationEntry(name="DSS-35 (34m)", code="DSS-35", spice_id=399035, complex="Canberra", network="DSN", lat_deg=-35.3953, lon_deg=148.9788),
    "gs_dss36": GroundStationEntry(name="DSS-36 (34m)", code="DSS-36", spice_id=399036, complex="Canberra", network="DSN", lat_deg=-35.3953, lon_deg=148.9788),
    "gs_dss43": GroundStationEntry(name="DSS-43 (70m)", code="DSS-43", spice_id=399043, complex="Canberra", network="DSN", lat_deg=-35.4022, lon_deg=148.9813),
    "gs_dss45": GroundStationEntry(name="DSS-45 (34m)", code="DSS-45", spice_id=399045, complex="Canberra", network="DSN", lat_deg=-35.3997, lon_deg=148.9777),
    "gs_dss53": GroundStationEntry(name="DSS-53 (34m)", code="DSS-53", spice_id=399053, complex="Madrid", network="DSN", lat_deg=40.4273, lon_deg=-4.2490),
    "gs_dss54": GroundStationEntry(name="DSS-54 (34m)", code="DSS-54", spice_id=399054, complex="Madrid", network="DSN", lat_deg=40.4271, lon_deg=-4.2509),
    "gs_dss55": GroundStationEntry(name="DSS-55 (34m)", code="DSS-55", spice_id=399055, complex="Madrid", network="DSN", lat_deg=40.4266, lon_deg=-4.2521),
    "gs_dss56": GroundStationEntry(name="DSS-56 (34m)", code="DSS-56", spice_id=399056, complex="Madrid", network="DSN", lat_deg=40.4253, lon_deg=-4.2465),
    "gs_dss63": GroundStationEntry(name="DSS-63 (70m)", code="DSS-63", spice_id=399063, complex="Madrid", network="DSN", lat_deg=40.4314, lon_deg=-4.2480),
    "gs_dss65": GroundStationEntry(name="DSS-65 (34m)", code="DSS-65", spice_id=399065, complex="Madrid", network="DSN", lat_deg=40.4275, lon_deg=-4.2548),
}

# ---------------------------------------------------------------------------
# ESA ESTRACK stations — core deep-space and near-Earth antennas.
# Coordinates from ESA station pages and public geodetic references.
# spice_id=0 means no SPICE SPK kernel; rendering uses lat/lon directly.
# ---------------------------------------------------------------------------
_ESTRACK_STATIONS: dict[str, GroundStationEntry] = {
    "gs_esa_nnorcia": GroundStationEntry(name="New Norcia DSA-1 (35m)", code="NNO", spice_id=0, complex="New Norcia", network="ESTRACK", lat_deg=-31.0482, lon_deg=116.1914),
    "gs_esa_cebreros": GroundStationEntry(name="Cebreros DSA-2 (35m)", code="CEB", spice_id=0, complex="Cebreros", network="ESTRACK", lat_deg=40.4527, lon_deg=-4.3675),
    "gs_esa_malargue": GroundStationEntry(name="Malargüe DSA-3 (35m)", code="MLG", spice_id=0, complex="Malargüe", network="ESTRACK", lat_deg=-35.776, lon_deg=-69.398),
    "gs_esa_kourou": GroundStationEntry(name="Kourou (15m)", code="KRU", spice_id=0, complex="Kourou", network="ESTRACK", lat_deg=5.2514, lon_deg=-52.8047),
    "gs_esa_kiruna": GroundStationEntry(name="Kiruna (15m)", code="KIR", spice_id=0, complex="Kiruna", network="ESTRACK", lat_deg=67.8571, lon_deg=20.9644),
    "gs_esa_santamaria": GroundStationEntry(name="Santa Maria (5.5m)", code="SMA", spice_id=0, complex="Santa Maria", network="ESTRACK", lat_deg=36.9973, lon_deg=-25.1357),
}

GROUND_STATION_CATALOG: dict[str, GroundStationEntry] = {**_DSN_STATIONS, **_ESTRACK_STATIONS}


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


def get_ground_station_positions(
    station_names: list[str],
    epoch_et: float,
    t0_offset: float,
    tf_offset: float,
    n_samples: int,
    *,
    sample_times_et: list[float] | None = None,
) -> dict[str, Any]:
    """Compute ground station positions in ECLIPJ2000 over a time span.

    Uses SPICE station SPK kernels directly — no manual geodetic conversion.

    If *sample_times_et* is provided, those exact epochs are used instead of
    computing evenly-spaced samples from the offset/count parameters.

    Returns the same format as ``get_body_positions()``:
        {"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}
    """
    from .ephemeris import _get_native, _with_spice_lock, load_kernels

    load_kernels()
    native = _get_native()

    if sample_times_et is not None:
        sample_times = list(sample_times_et)
    else:
        dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
        sample_times = [epoch_et + t0_offset + i * dt for i in range(n_samples)]

    bodies: dict[str, dict] = {}

    for name in station_names:
        entry = get_ground_station(name)
        if entry.spice_id == 0:
            continue  # no SPICE kernel; station is positioned via lat/lon only
        positions: list[list[float]] = []

        for et in sample_times:
            pos, _ = _with_spice_lock(
                native.spice_spkpos,
                str(entry.spice_id),
                et,
                "ECLIPJ2000",
                "NONE",
                "10",
            )
            positions.append([pos[0], pos[1], pos[2]])

        bodies[name] = {"positions": positions}

    return {"sample_times": sample_times, "bodies": bodies}


__all__ = [
    "GROUND_STATION_CATALOG",
    "GroundStationEntry",
    "get_ground_station",
    "get_ground_station_positions",
    "is_ground_station",
]
