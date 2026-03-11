"""Flyby mechanics service -- wraps native Rust flyby computations."""

from __future__ import annotations

from typing import Any

import math

from leibniz.astro import BODY_CATALOG


MU_SUN = BODY_CATALOG["sun"].mu


def compute_flyby(req: Any) -> dict[str, Any]:
    """Compute a single gravity-assist flyby."""
    body_id = str(getattr(req, "body", "earth")).strip().lower()
    if body_id not in BODY_CATALOG:
        raise ValueError(f"Unknown flyby body: {body_id}")

    body = BODY_CATALOG[body_id]
    v_inf_in = list(getattr(req, "v_inf_in", [5.0, 0.0, 0.0]))
    if len(v_inf_in) != 3:
        raise ValueError("v_inf_in must be a 3-element vector")

    r_p = float(getattr(req, "periapsis_radius", body.radius_km + body.min_flyby_altitude_km))
    beta = float(getattr(req, "beta", 0.0))
    mu = body.mu

    v_inf_mag = math.sqrt(sum(v * v for v in v_inf_in))
    if v_inf_mag < 1e-15:
        raise ValueError("v_inf_in must be non-zero")

    if r_p < body.radius_km:
        raise ValueError(f"periapsis_radius ({r_p:.1f} km) is below body surface ({body.radius_km:.1f} km)")

    e = 1.0 + r_p * v_inf_mag ** 2 / mu
    delta = 2.0 * math.asin(min(1.0 / e, 1.0))
    a = -mu / (v_inf_mag ** 2)
    b_impact = abs(a) * math.sqrt(e ** 2 - 1.0)

    s = [vi / v_inf_mag for vi in v_inf_in]
    k = [0.0, 0.0, 1.0]
    cross_sk = [
        s[1] * k[2] - s[2] * k[1],
        s[2] * k[0] - s[0] * k[2],
        s[0] * k[1] - s[1] * k[0],
    ]
    cross_mag = math.sqrt(sum(c * c for c in cross_sk))
    if cross_mag < 1e-12:
        k = [1.0, 0.0, 0.0]
        cross_sk = [
            s[1] * k[2] - s[2] * k[1],
            s[2] * k[0] - s[0] * k[2],
            s[0] * k[1] - s[1] * k[0],
        ]
        cross_mag = math.sqrt(sum(c * c for c in cross_sk))
    t = [c / cross_mag for c in cross_sk]
    r_hat = [
        s[1] * t[2] - s[2] * t[1],
        s[2] * t[0] - s[0] * t[2],
        s[0] * t[1] - s[1] * t[0],
    ]

    cos_d, sin_d = math.cos(delta), math.sin(delta)
    cos_b, sin_b = math.cos(beta), math.sin(beta)
    v_inf_out = [
        v_inf_mag * (cos_d * s[i] + sin_d * (cos_b * t[i] + sin_b * r_hat[i]))
        for i in range(3)
    ]

    return {
        "body": body_id,
        "v_inf_in": v_inf_in,
        "v_inf_out": v_inf_out,
        "v_inf_mag": v_inf_mag,
        "turning_angle_deg": math.degrees(delta),
        "turning_angle_rad": delta,
        "eccentricity": e,
        "semi_major_axis_km": a,
        "periapsis_radius_km": r_p,
        "periapsis_altitude_km": r_p - body.radius_km,
        "impact_parameter_km": b_impact,
        "beta_rad": beta,
    }


def compute_departure_dv(v_inf: float, body_id: str, altitude_km: float = 200.0) -> dict[str, float]:
    """Departure delta-V from a circular parking orbit."""
    if body_id not in BODY_CATALOG:
        raise ValueError(f"Unknown body: {body_id}")
    body = BODY_CATALOG[body_id]
    r = body.radius_km + altitude_km
    v_circ = math.sqrt(body.mu / r)
    v_esc = math.sqrt(v_inf ** 2 + 2.0 * body.mu / r)
    return {
        "delta_v": v_esc - v_circ,
        "v_inf": v_inf,
        "c3": v_inf ** 2,
        "v_circular": v_circ,
        "v_escape": v_esc,
        "orbit_radius_km": r,
    }


def compute_arrival_dv(v_inf: float, body_id: str, altitude_km: float = 300.0) -> dict[str, float]:
    """Arrival delta-V for capture into a circular orbit."""
    if body_id not in BODY_CATALOG:
        raise ValueError(f"Unknown body: {body_id}")
    body = BODY_CATALOG[body_id]
    r = body.radius_km + altitude_km
    v_circ = math.sqrt(body.mu / r)
    v_approach = math.sqrt(v_inf ** 2 + 2.0 * body.mu / r)
    return {
        "delta_v": v_approach - v_circ,
        "v_inf": v_inf,
        "v_circular": v_circ,
        "v_approach": v_approach,
        "orbit_radius_km": r,
    }
