"""Tests for the native GroundStation Python wrapper."""

from dataclasses import FrozenInstanceError

import leibniz._native as _native
import pytest
from leibniz.api.mission.ground_stations import GroundStation


_VALID_NATIVE_STATION = {
    "id": "station-1",
    "lat_deg": 10.0,
    "lon_deg": 20.0,
    "min_elevation_deg": 5.0,
    "alt_km": 0.1,
    "body_name": "earth",
    "body_radius_km": 6378.137,
}


def _python_station_from_native_kwargs(**overrides):
    native_kwargs = {**_VALID_NATIVE_STATION, **overrides}
    return GroundStation(
        name=native_kwargs.pop("id"),
        **native_kwargs,
    )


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

    def test_body_identity_uses_native_canonicalization(self):
        gs = GroundStation(name="Station", body_name="  Earth\t Orbit ")

        assert gs.body_name == "earth_orbit"

    def test_empty_body_identity_is_rejected(self):
        with pytest.raises(ValueError, match="non-empty"):
            GroundStation(name="Station", body_name=" \t ")

    @pytest.mark.parametrize(
        ("overrides", "message"),
        [
            ({"id": "  "}, "ground station id must be non-empty"),
            ({"id": "bad\nid"}, "must not contain control characters"),
            ({"lat_deg": float("nan")}, "lat_deg must be finite"),
            ({"lat_deg": float("inf")}, "lat_deg must be finite"),
            ({"lat_deg": -90.000_001}, r"lat_deg must be finite and in \[-90, 90\]"),
            ({"lat_deg": 90.000_001}, r"lat_deg must be finite and in \[-90, 90\]"),
            ({"lon_deg": float("nan")}, "lon_deg must be finite"),
            ({"lon_deg": float("inf")}, "lon_deg must be finite"),
            (
                {"lon_deg": -180.000_001},
                r"lon_deg must be finite and in \[-180, 180\]",
            ),
            (
                {"lon_deg": 180.000_001},
                r"lon_deg must be finite and in \[-180, 180\]",
            ),
            ({"alt_km": float("nan")}, "alt_km must be finite"),
            ({"alt_km": float("inf")}, "alt_km must be finite"),
            ({"alt_km": -0.001}, "alt_km must be finite"),
            (
                {"min_elevation_deg": float("nan")},
                "min_elevation_deg must be finite",
            ),
            (
                {"min_elevation_deg": float("inf")},
                "min_elevation_deg must be finite",
            ),
            ({"min_elevation_deg": -90.0}, "min_elevation_deg must be finite"),
            ({"min_elevation_deg": 90.0}, "min_elevation_deg must be finite"),
            ({"body_name": "  "}, "non-empty"),
            ({"body_radius_km": float("nan")}, "body_radius_km must be finite"),
            ({"body_radius_km": float("inf")}, "body_radius_km must be finite"),
            ({"body_radius_km": 0.0}, "body_radius_km must be finite"),
            ({"body_radius_km": -1.0}, "body_radius_km must be finite"),
        ],
    )
    def test_ground_station_constructor_matches_core_geometry_validation(
        self, overrides, message
    ):
        with pytest.raises(ValueError, match=message):
            _native.GroundStation(**{**_VALID_NATIVE_STATION, **overrides})

        with pytest.raises(ValueError, match=message):
            _python_station_from_native_kwargs(**overrides)

    def test_radius_plus_altitude_must_remain_finite_across_both_surfaces(self):
        overrides = {"body_radius_km": 1e308, "alt_km": 1e308}

        with pytest.raises(
            ValueError, match=r"body_radius_km \+ alt_km must be finite"
        ):
            _native.GroundStation(**{**_VALID_NATIVE_STATION, **overrides})

        with pytest.raises(
            ValueError, match=r"body_radius_km \+ alt_km must be finite"
        ):
            _python_station_from_native_kwargs(**overrides)

    def test_wrapper_mirrors_native_longitude_canonicalization(self):
        native = _native.GroundStation(**{**_VALID_NATIVE_STATION, "lon_deg": 180.0})
        station = _python_station_from_native_kwargs(lon_deg=180.0)

        assert native.lon_deg == pytest.approx(-180.0)
        assert station.lon_deg == pytest.approx(native.lon_deg)

    def test_wrapper_is_immutable_after_native_validation(self):
        station = _python_station_from_native_kwargs()

        with pytest.raises(FrozenInstanceError):
            station.lat_deg = 42.0
