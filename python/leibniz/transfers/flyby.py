"""Flyby mechanics service -- wraps native Rust flyby computations."""

from __future__ import annotations

from typing import Any

import numpy as np

from leibniz.astro.catalog import BODY_CATALOG
from leibniz.native import NativeBackend
from leibniz.types import FlybyRequest


MU_SUN = BODY_CATALOG["sun"].mu


def compute_flyby(req: FlybyRequest) -> dict[str, Any]:
    """Compute a single gravity-assist flyby."""
    body_id = req.body.strip().lower()
    if body_id not in BODY_CATALOG:
        raise ValueError(f"Unknown flyby body: {body_id}")

    body = BODY_CATALOG[body_id]
    v_inf_in = list(req.v_inf_in)
    if len(v_inf_in) != 3:
        raise ValueError("v_inf_in must be a 3-element vector")

    r_p = float(req.periapsis_radius) if req.periapsis_radius is not None else body.radius_km + body.min_flyby_altitude_km
    beta = float(req.beta)
    mu = body.mu

    if r_p < body.radius_km:
        raise ValueError(f"periapsis_radius ({r_p:.1f} km) is below body surface ({body.radius_km:.1f} km)")

    raw = NativeBackend.get().compute_flyby(
        np.array(v_inf_in, dtype=np.float64),
        r_p,
        beta,
        mu,
    )
    return {
        "body": body_id,
        "v_inf_in": v_inf_in,
        "v_inf_out": raw["v_inf_out"],
        "v_inf_mag": raw["v_inf_mag"],
        "turning_angle_deg": raw["turning_angle_deg"],
        "turning_angle_rad": raw["turning_angle_rad"],
        "eccentricity": raw["eccentricity"],
        "semi_major_axis_km": raw["semi_major_axis_km"],
        "periapsis_radius_km": raw["periapsis_radius_km"],
        "periapsis_altitude_km": r_p - body.radius_km,
        "impact_parameter_km": raw["impact_parameter_km"],
        "beta_rad": beta,
    }


def compute_departure_dv(v_inf: float, body_id: str, altitude_km: float = 200.0) -> dict[str, float]:
    """Departure delta-V from a circular parking orbit."""
    if body_id not in BODY_CATALOG:
        raise ValueError(f"Unknown body: {body_id}")
    body = BODY_CATALOG[body_id]
    orbit_radius = body.radius_km + altitude_km
    return NativeBackend.get().compute_departure_delta_v(v_inf, orbit_radius, body.mu)


def compute_arrival_dv(v_inf: float, body_id: str, altitude_km: float = 300.0) -> dict[str, float]:
    """Arrival delta-V for capture into a circular orbit."""
    if body_id not in BODY_CATALOG:
        raise ValueError(f"Unknown body: {body_id}")
    body = BODY_CATALOG[body_id]
    orbit_radius = body.radius_km + altitude_km
    return NativeBackend.get().compute_arrival_delta_v(v_inf, orbit_radius, body.mu)
