"""Tests for the optional RF metadata on the ground station catalog (C0).

The RF fields (antenna_diameter_m, bands, g_over_t_db_k, eirp_dbw) are
strictly additive: construction without them must keep working and
to_native() lowering must be unaffected (native RF lowering arrives in C1).
"""

from leibniz.api.mission.ground_stations import (
    GROUND_STATION_CATALOG,
    GroundStation,
    get_ground_station,
)

_ESTRACK_KEYS = [
    key
    for key, station in GROUND_STATION_CATALOG.items()
    if station.network == "ESTRACK"
]


def test_rf_defaults_are_none():
    """Old call sites without RF kwargs keep working with None/empty defaults."""
    station = GroundStation(name="x")
    assert station.antenna_diameter_m is None
    assert station.bands == ()
    assert station.g_over_t_db_k is None
    assert station.eirp_dbw is None


def test_dsn_70m_values():
    """The three 70 m DSN antennas carry the 810-005 X-band figures."""
    for key in ("gs_dss14", "gs_dss43", "gs_dss63"):
        station = get_ground_station(key)
        assert station.antenna_diameter_m == 70.0, key
        assert "X" in station.bands, key
        assert station.g_over_t_db_k == 61.0, key
        assert station.eirp_dbw == 116.0, key


def test_dsn_34m_bwg_values():
    """34 m BWG stations carry tri-band support and the 810-005 figures."""
    for key in ("gs_dss25", "gs_dss55"):
        station = get_ground_station(key)
        assert station.antenna_diameter_m == 34.0, key
        assert "X" in station.bands, key
        assert "Ka" in station.bands, key
        assert station.g_over_t_db_k == 54.0, key
        assert station.eirp_dbw == 109.0, key


def test_unknowns_stay_none():
    """DSS-13 and all ESTRACK stations have no public G/T or EIRP figure."""
    assert _ESTRACK_KEYS, "expected ESTRACK entries in the catalog"
    for key in ["gs_dss13", *_ESTRACK_KEYS]:
        station = get_ground_station(key)
        assert station.g_over_t_db_k is None, key
        assert station.eirp_dbw is None, key
    assert get_ground_station("gs_esa_santamaria").antenna_diameter_m == 5.5


def test_catalog_wide_sanity():
    """Every catalog entry has plausible, well-typed RF metadata."""
    for key, station in GROUND_STATION_CATALOG.items():
        diameter = station.antenna_diameter_m
        assert diameter is None or diameter > 0.0, key
        assert isinstance(station.bands, tuple), key
        assert all(isinstance(band, str) for band in station.bands), key
        g_over_t = station.g_over_t_db_k
        assert g_over_t is None or 0.0 < g_over_t < 100.0, key
        eirp = station.eirp_dbw
        assert eirp is None or 50.0 < eirp < 150.0, key


def test_to_native_unchanged_with_rf_metadata():
    """RF fields must not leak into native lowering (C1 owns that seam)."""
    station = get_ground_station("gs_dss14")
    native = station.to_native()
    assert native.id == station.code
    assert native.lat_deg == station.lat_deg
    assert native.lon_deg == station.lon_deg
