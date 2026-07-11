"""Construction-time validation parity for native access domain values."""

import leibniz._native as _native
import pytest


_VALID_GROUND_PROVIDER = {
    "id": "station-1",
    "lat_deg": 10.0,
    "lon_deg": 20.0,
    "min_elevation_deg": 5.0,
    "alt_km": 0.1,
    "body": "earth",
    "body_radius_km": 6378.137,
}

_VALID_SURFACE_PROVIDER = {
    "lat_deg": 10.0,
    "lon_deg": 20.0,
    "alt_km": 0.1,
    "body": "earth",
    "body_radius_km": 6378.137,
}


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"id": ""}, "ground station id must be non-empty"),
        ({"lat_deg": float("nan")}, "lat_deg must be finite"),
        ({"lat_deg": 90.000_001}, r"lat_deg must be finite and in \[-90, 90\]"),
        ({"lon_deg": float("inf")}, "lon_deg must be finite"),
        ({"lon_deg": -180.000_001}, r"lon_deg must be finite and in \[-180, 180\]"),
        ({"alt_km": -0.001}, "alt_km must be finite"),
        ({"min_elevation_deg": float("nan")}, "min_elevation_deg must be finite"),
        ({"min_elevation_deg": 90.0}, "min_elevation_deg must be finite"),
        ({"body": "  "}, "non-empty"),
        ({"body_radius_km": 0.0}, "body_radius_km must be finite"),
        ({"body_radius_km": float("inf")}, "body_radius_km must be finite"),
    ],
)
def test_ground_station_provider_propagates_native_domain_errors(overrides, message):
    with pytest.raises(ValueError, match=message):
        _native.StateProvider.ground_station(**{**_VALID_GROUND_PROVIDER, **overrides})


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"lat_deg": float("nan")}, "lat_deg must be finite"),
        ({"lat_deg": -90.000_001}, r"lat_deg must be finite and in \[-90, 90\]"),
        ({"lon_deg": float("inf")}, "lon_deg must be finite"),
        ({"lon_deg": 180.000_001}, r"lon_deg must be finite and in \[-180, 180\]"),
        ({"alt_km": float("nan")}, "alt_km must be finite"),
        ({"alt_km": -0.001}, "alt_km must be finite"),
        ({"body": "  "}, "non-empty"),
        ({"body_radius_km": 0.0}, "body_radius_km must be finite"),
        ({"body_radius_km": float("inf")}, "body_radius_km must be finite"),
    ],
)
def test_surface_point_provider_propagates_native_domain_errors(overrides, message):
    with pytest.raises(ValueError, match=message):
        _native.StateProvider.surface_point(**{**_VALID_SURFACE_PROVIDER, **overrides})


@pytest.mark.parametrize("max_km", [0.0, -1.0, float("nan"), float("inf")])
def test_range_constraint_propagates_native_domain_errors(max_km):
    with pytest.raises(
        ValueError, match="RangeConstraint max_km must be finite and > 0"
    ):
        _native.AccessConstraint.range(max_km)


@pytest.mark.parametrize(
    ("kwargs", "message"),
    [
        ({"body_name": "  "}, "non-empty"),
        ({"body_radius_km": 0.0}, "body_radius_km must be finite and > 0"),
        ({"body_radius_km": -1.0}, "body_radius_km must be finite and > 0"),
        (
            {"body_radius_km": float("nan")},
            "body_radius_km must be finite and > 0",
        ),
        (
            {"body_radius_km": float("inf")},
            "body_radius_km must be finite and > 0",
        ),
        (
            {"skimming_altitude_km": -1.0},
            "skimming_altitude_km must be finite and >= 0",
        ),
        (
            {"skimming_altitude_km": float("nan")},
            "skimming_altitude_km must be finite and >= 0",
        ),
        (
            {"skimming_altitude_km": float("inf")},
            "skimming_altitude_km must be finite and >= 0",
        ),
        (
            {"body_radius_km": 1e308, "skimming_altitude_km": 1e308},
            r"body_radius_km \+ skimming_altitude_km must be finite",
        ),
    ],
)
def test_line_of_sight_constraint_propagates_native_domain_errors(kwargs, message):
    inputs = {"body_name": "earth", "body_radius_km": 6378.137, **kwargs}

    with pytest.raises(ValueError, match=message):
        _native.AccessConstraint.line_of_sight(**inputs)


@pytest.mark.parametrize(
    "min_deg", [0.0, -1.0, 180.0, 181.0, float("nan"), float("inf")]
)
def test_angular_separation_constraint_propagates_native_domain_errors(min_deg):
    body_provider = _native.StateProvider.surface_point(
        lat_deg=0.0,
        lon_deg=0.0,
        body="earth",
        body_radius_km=6378.137,
    )

    with pytest.raises(
        ValueError,
        match="AngularSeparationConstraint min_separation_rad must be finite",
    ):
        _native.AccessConstraint.angular_separation(body_provider, min_deg)
