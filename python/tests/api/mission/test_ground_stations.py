"""Tests for the native GroundStation Python wrapper."""

import leibniz._native as _native
from leibniz.api.mission.ground_stations import GroundStation


class TestGroundStationBodyFields:
    def test_default_body_is_earth(self):
        station = _native.GroundStation(
            id="test-1",
            lat_deg=0.0,
            lon_deg=0.0,
        )

        assert station.body_name == "earth"
        assert station.body_radius_km == 6378.137

    def test_default_body_preserved_with_existing_kwargs(self):
        station = _native.GroundStation(
            id="test-2",
            lat_deg=35.0,
            lon_deg=-117.0,
            min_elevation_deg=10.0,
            alt_km=1.2,
        )

        assert station.body_name == "earth"
        assert station.body_radius_km == 6378.137
        assert station.min_elevation_deg == 10.0
        assert station.alt_km == 1.2

    def test_custom_body_is_exposed_on_getters(self):
        station = _native.GroundStation(
            id="lunar-1",
            lat_deg=0.0,
            lon_deg=0.0,
            body_name="moon",
            body_radius_km=1737.4,
        )

        assert station.body_name == "moon"
        assert station.body_radius_km == 1737.4


class TestPythonGroundStationWrapper:
    def test_default_body_flows_to_native(self):
        gs = GroundStation(name="GS-1", lat_deg=10.0, lon_deg=20.0)
        native = gs.to_native()

        assert native.body_name == "earth"
        assert native.body_radius_km == 6378.137

    def test_custom_body_flows_to_native(self):
        gs = GroundStation(
            name="Lunar-Base",
            lat_deg=0.0,
            lon_deg=0.0,
            body_name="moon",
            body_radius_km=1737.4,
        )
        native = gs.to_native()

        assert native.body_name == "moon"
        assert native.body_radius_km == 1737.4
