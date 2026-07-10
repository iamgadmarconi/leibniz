"""Ground station catalog backed by NAIF station SPICE kernels."""

from dataclasses import dataclass
from typing import Any

from leibniz._native import GroundStation as NativeGroundStation


@dataclass(kw_only=True, frozen=True)
class GroundStation:
    """Metadata for a ground station."""

    name: str
    code: str = ""
    spice_id: int = 0  # 0 = no SPICE kernel (positioned via lat/lon only)
    station_complex: str = ""  # e.g. "Goldstone", "Canberra", "Madrid"
    network: str = ""  # e.g. "DSN", "ESTRACK"
    lat_deg: float = 0.0  # geodetic latitude (degrees)
    lon_deg: float = 0.0  # geodetic longitude (degrees east)
    alt_km: float = 0.0  # altitude above reference sphere (km)
    min_elevation_deg: float = 5.0  # minimum elevation mask (degrees)
    body_name: str = "earth"  # parent body catalog key (lowercase)
    body_radius_km: float = 6378.137  # equatorial radius of the parent body (km)

    # -- Optional RF metadata (feeds terminal_from_catalog in
    # api/comms/specs.py; to_native() below stays geometry-only) -----------
    # Representative values only: RF performance is strongly band- and
    # configuration-dependent. DSN G/T and EIRP figures are taken from DSN
    # Telecommunications Link Design Handbook 810-005 (modules 101/104):
    # G/T is X-band receive at 45 deg elevation; EIRP assumes the 20 kW
    # X-band uplink configuration. Values are user-overridable per station;
    # None means no public reference value is provided.
    antenna_diameter_m: float | None = None  # main reflector diameter (m)
    bands: tuple[str, ...] = ()  # supported bands, e.g. ("S", "X", "Ka")
    g_over_t_db_k: float | None = None  # representative receive G/T (dB/K)
    # Band letter the g_over_t_db_k figure applies to (all DSN catalog
    # G/T figures are 810-005 X-band values); terminal_from_catalog
    # rejects a frequency outside this band so an X-band-only composite
    # G/T is never silently applied to, say, an S-band link. None means
    # unconstrained (set it when overriding g_over_t_db_k per band).
    g_over_t_band: str | None = None
    eirp_dbw: float | None = None  # representative transmit EIRP (dBW)

    def __post_init__(self) -> None:
        native = self.to_native()
        # Native construction is the sole geometry validation and
        # canonicalization path. Mirror canonical values into this immutable
        # Python catalog value rather than reimplementing its invariants.
        object.__setattr__(self, "lat_deg", native.lat_deg)
        object.__setattr__(self, "lon_deg", native.lon_deg)
        object.__setattr__(self, "alt_km", native.alt_km)
        object.__setattr__(self, "min_elevation_deg", native.min_elevation_deg)
        object.__setattr__(self, "body_name", native.body_name)
        object.__setattr__(self, "body_radius_km", native.body_radius_km)

    def to_native(self):
        return NativeGroundStation(
            id=self.code or self.name,
            lat_deg=self.lat_deg,
            lon_deg=self.lon_deg,
            min_elevation_deg=self.min_elevation_deg,
            alt_km=self.alt_km,
            body_name=self.body_name,
            body_radius_km=self.body_radius_km,
        )


# ---------------------------------------------------------------------------
# Raw data: key -> kwargs for catalog build
# DSN from earthstns_itrf93_201023.bsp; SPICE IDs = 399000 + DSS number
# ---------------------------------------------------------------------------
_RAW_DSN: dict[str, dict[str, Any]] = {
    "gs_dss13": {
        "name": "DSS-13 (34m)",
        "code": "DSS-13",
        "spice_id": 399013,
        "station_complex": "Goldstone",
        "network": "DSN",
        "lat_deg": 35.2478,
        "lon_deg": -116.7945,
        "antenna_diameter_m": 34.0,
        "bands": ("X", "Ka"),
    },
    "gs_dss14": {
        "name": "DSS-14 (70m)",
        "code": "DSS-14",
        "spice_id": 399014,
        "station_complex": "Goldstone",
        "network": "DSN",
        "lat_deg": 35.4260,
        "lon_deg": -116.8899,
        "antenna_diameter_m": 70.0,
        "bands": ("S", "X"),
        "g_over_t_db_k": 61.0,
        "g_over_t_band": "X",
        "eirp_dbw": 116.0,
    },
    "gs_dss15": {
        "name": "DSS-15 (34m)",
        "code": "DSS-15",
        "spice_id": 399015,
        "station_complex": "Goldstone",
        "network": "DSN",
        "lat_deg": 35.4219,
        "lon_deg": -116.8873,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X"),
    },
    "gs_dss24": {
        "name": "DSS-24 (34m)",
        "code": "DSS-24",
        "spice_id": 399024,
        "station_complex": "Goldstone",
        "network": "DSN",
        "lat_deg": 35.3399,
        "lon_deg": -116.8747,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    "gs_dss25": {
        "name": "DSS-25 (34m)",
        "code": "DSS-25",
        "spice_id": 399025,
        "station_complex": "Goldstone",
        "network": "DSN",
        "lat_deg": 35.3381,
        "lon_deg": -116.8780,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    "gs_dss26": {
        "name": "DSS-26 (34m)",
        "code": "DSS-26",
        "spice_id": 399026,
        "station_complex": "Goldstone",
        "network": "DSN",
        "lat_deg": 35.3375,
        "lon_deg": -116.8735,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    "gs_dss34": {
        "name": "DSS-34 (34m)",
        "code": "DSS-34",
        "spice_id": 399034,
        "station_complex": "Canberra",
        "network": "DSN",
        "lat_deg": -35.3984,
        "lon_deg": 148.9819,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    "gs_dss35": {
        "name": "DSS-35 (34m)",
        "code": "DSS-35",
        "spice_id": 399035,
        "station_complex": "Canberra",
        "network": "DSN",
        "lat_deg": -35.3953,
        "lon_deg": 148.9788,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    # DSS-36 is a physically distinct BWG antenna ~NW of DSS-35 at CDSCC; coordinates are approximate/representative (spherical-body catalog).
    "gs_dss36": {
        "name": "DSS-36 (34m)",
        "code": "DSS-36",
        "spice_id": 399036,
        "station_complex": "Canberra",
        "network": "DSN",
        "lat_deg": -35.3949,
        "lon_deg": 148.9780,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    "gs_dss43": {
        "name": "DSS-43 (70m)",
        "code": "DSS-43",
        "spice_id": 399043,
        "station_complex": "Canberra",
        "network": "DSN",
        "lat_deg": -35.4022,
        "lon_deg": 148.9813,
        "antenna_diameter_m": 70.0,
        "bands": ("S", "X"),
        "g_over_t_db_k": 61.0,
        "g_over_t_band": "X",
        "eirp_dbw": 116.0,
    },
    "gs_dss45": {
        "name": "DSS-45 (34m)",
        "code": "DSS-45",
        "spice_id": 399045,
        "station_complex": "Canberra",
        "network": "DSN",
        "lat_deg": -35.3997,
        "lon_deg": 148.9777,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X"),
    },
    "gs_dss53": {
        "name": "DSS-53 (34m)",
        "code": "DSS-53",
        "spice_id": 399053,
        "station_complex": "Madrid",
        "network": "DSN",
        "lat_deg": 40.4273,
        "lon_deg": -4.2490,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    "gs_dss54": {
        "name": "DSS-54 (34m)",
        "code": "DSS-54",
        "spice_id": 399054,
        "station_complex": "Madrid",
        "network": "DSN",
        "lat_deg": 40.4271,
        "lon_deg": -4.2509,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    "gs_dss55": {
        "name": "DSS-55 (34m)",
        "code": "DSS-55",
        "spice_id": 399055,
        "station_complex": "Madrid",
        "network": "DSN",
        "lat_deg": 40.4266,
        "lon_deg": -4.2521,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    "gs_dss56": {
        "name": "DSS-56 (34m)",
        "code": "DSS-56",
        "spice_id": 399056,
        "station_complex": "Madrid",
        "network": "DSN",
        "lat_deg": 40.4253,
        "lon_deg": -4.2465,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X", "Ka"),
        "g_over_t_db_k": 54.0,
        "g_over_t_band": "X",
        "eirp_dbw": 109.0,
    },
    "gs_dss63": {
        "name": "DSS-63 (70m)",
        "code": "DSS-63",
        "spice_id": 399063,
        "station_complex": "Madrid",
        "network": "DSN",
        "lat_deg": 40.4314,
        "lon_deg": -4.2480,
        "antenna_diameter_m": 70.0,
        "bands": ("S", "X"),
        "g_over_t_db_k": 61.0,
        "g_over_t_band": "X",
        "eirp_dbw": 116.0,
    },
    "gs_dss65": {
        "name": "DSS-65 (34m)",
        "code": "DSS-65",
        "spice_id": 399065,
        "station_complex": "Madrid",
        "network": "DSN",
        "lat_deg": 40.4275,
        "lon_deg": -4.2548,
        "antenna_diameter_m": 34.0,
        "bands": ("S", "X"),
    },
}

_RAW_ESTRACK: dict[str, dict[str, Any]] = {
    "gs_esa_nnorcia": {
        "name": "New Norcia DSA-1 (35m)",
        "code": "NNO",
        "spice_id": 0,
        "station_complex": "New Norcia",
        "network": "ESTRACK",
        "lat_deg": -31.0482,
        "lon_deg": 116.1914,
        "antenna_diameter_m": 35.0,
        "bands": ("S", "X"),
    },
    "gs_esa_cebreros": {
        "name": "Cebreros DSA-2 (35m)",
        "code": "CEB",
        "spice_id": 0,
        "station_complex": "Cebreros",
        "network": "ESTRACK",
        "lat_deg": 40.4527,
        "lon_deg": -4.3675,
        "antenna_diameter_m": 35.0,
        "bands": ("S", "X", "Ka"),
    },
    "gs_esa_malargue": {
        "name": "Malargüe DSA-3 (35m)",
        "code": "MLG",
        "spice_id": 0,
        "station_complex": "Malargüe",
        "network": "ESTRACK",
        "lat_deg": -35.776,
        "lon_deg": -69.398,
        "antenna_diameter_m": 35.0,
        "bands": ("S", "X", "Ka"),
    },
    "gs_esa_kourou": {
        "name": "Kourou (15m)",
        "code": "KRU",
        "spice_id": 0,
        "station_complex": "Kourou",
        "network": "ESTRACK",
        "lat_deg": 5.2514,
        "lon_deg": -52.8047,
        "antenna_diameter_m": 15.0,
        "bands": ("S", "X"),
    },
    "gs_esa_kiruna": {
        "name": "Kiruna (15m)",
        "code": "KIR",
        "spice_id": 0,
        "station_complex": "Kiruna",
        "network": "ESTRACK",
        "lat_deg": 67.8571,
        "lon_deg": 20.9644,
        "antenna_diameter_m": 15.0,
        "bands": ("S", "X"),
    },
    "gs_esa_santamaria": {
        "name": "Santa Maria (5.5m)",
        "code": "SMA",
        "spice_id": 0,
        "station_complex": "Santa Maria",
        "network": "ESTRACK",
        "lat_deg": 36.9973,
        "lon_deg": -25.1357,
        "antenna_diameter_m": 5.5,
        "bands": ("S", "X"),
    },
}


def _build_ground_station_entry(data: dict[str, Any]) -> GroundStation:
    """Build a GroundStation from raw data."""
    return GroundStation(**data)


def _build_ground_station_catalog() -> dict[str, GroundStation]:
    raw = {**_RAW_DSN, **_RAW_ESTRACK}
    return {key: _build_ground_station_entry(data) for key, data in raw.items()}


GROUND_STATION_CATALOG: dict[str, GroundStation] = _build_ground_station_catalog()


def is_ground_station(name: str) -> bool:
    """Return whether a name refers to a ground station."""
    return str(name).strip().lower() in GROUND_STATION_CATALOG


def get_ground_station(name: str) -> GroundStation:
    """Look up a ground station by its catalog key."""
    key = str(name).strip().lower()
    entry = GROUND_STATION_CATALOG.get(key)
    if entry is None:
        raise KeyError(f"Unknown ground station: {name}")
    return entry
