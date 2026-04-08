"""Constellation sizing: Walker/SOC (continuous) and CGT (revisit)."""

from __future__ import annotations

from typing import Any

import leibniz._native as _native


_CTX = None

def _body(name: str):
    global _CTX
    if _CTX is None:
        _CTX = _native.Context()
    key = name.strip().lower()
    b = _CTX.bodies().get(key)
    if b is None:
        raise KeyError(f"Unknown body: {name}")
    return b


# ── Walker / Streets-of-Coverage ──────────────────────────────────────


def size_walker(
    altitude_km: float,
    elevation_deg: float = 5.0,
    inclination_deg: float = 90.0,
    body: str = "earth",
) -> dict[str, Any]:
    """Size a Walker/SOC constellation for continuous single-coverage.

    Returns theta, theta_street, min S/P/T, and candidate (T, P, F) configs.
    """
    b = _body(body)
    result = _native.size_walker_constellation(
        altitude_km, elevation_deg, inclination_deg, b.radius_km,
    ).to_dict()
    result["sma_km"] = altitude_km + b.radius_km
    result["altitude_km"] = altitude_km
    result["elevation_deg"] = elevation_deg
    result["inclination_deg"] = inclination_deg
    result["body"] = body
    result["body_radius_km"] = b.radius_km
    return result


# ── J2 secular rates ─────────────────────────────────────────────────


def j2_secular_rates(
    a: float,
    e: float,
    inclination_deg: float,
    body: str = "earth",
) -> dict[str, Any]:
    """Compute J2 secular rates for RAAN, AOP, and mean-anomaly drift."""
    b = _body(body)
    return _native.j2_secular_rates(a, e, inclination_deg, b.mu, b.j2, b.radius_km).to_dict()


# ── CGT / Repeat Ground Track ────────────────────────────────────────


def bezout_subcycles(
    revolutions: int,
    days: int,
) -> list[dict[str, Any]]:
    """Compute the Bezout subcycle table for an RGT orbit."""
    return [e.to_dict() for e in _native.bezout_subcycles(revolutions, days)]


def rgt_sma(
    revolutions: int,
    days: int,
    inclination_deg: float,
    body: str = "earth",
    ecc: float = 0.0,
) -> dict[str, Any]:
    """Compute J2-corrected SMA for a repeat ground track orbit."""
    b = _body(body)
    return _native.rgt_sma_j2(
        revolutions, days, inclination_deg,
        b.mu, b.j2, b.radius_km, b.rotation_rate, ecc,
    ).to_dict()


def size_cgt(
    revolutions: int,
    days: int,
    inclination_deg: float,
    swath_width_deg: float,
    target_mrt_days: float | None = None,
    body: str = "earth",
    ecc: float = 0.0,
) -> dict[str, Any]:
    """Size a CGT constellation for repeat-coverage (revisit) missions.

    Returns RGT params, subcycle table, single-sat revisit, J2-corrected SMA,
    and (optionally) the number of satellites needed for a target MRT.
    """
    b = _body(body)
    result = _native.size_cgt_constellation(
        revolutions, days, inclination_deg, swath_width_deg,
        b.mu, b.j2, b.radius_km, b.rotation_rate, ecc, target_mrt_days,
    ).to_dict()
    result["body"] = body
    result["inclination_deg"] = inclination_deg
    result["swath_width_deg"] = swath_width_deg
    result["ecc"] = ecc
    return result
