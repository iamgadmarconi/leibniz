from __future__ import annotations

import math

import numpy as np

from leibniz.astro import BODY_CATALOG, epoch_to_et, get_body_state, load_kernels
from leibniz.types import (
    BuiltinDynamics,
    NBodyDynamics,
    SimulationRequest,
)

_NO_OFFSET_MODELS = {"cr3bp"}


def _coe_to_cartesian(
    a: float,
    e: float,
    i_deg: float,
    raan_deg: float,
    aop_deg: float,
    ta_deg: float,
    mu: float,
) -> list[float]:
    """Convert classical orbital elements to Cartesian [x,y,z,vx,vy,vz] (km, km/s)."""
    i = math.radians(i_deg)
    raan = math.radians(raan_deg)
    aop = math.radians(aop_deg)
    ta = math.radians(ta_deg)

    p = a * (1.0 - e * e)
    r_mag = p / (1.0 + e * math.cos(ta))
    sqrt_mu_p = math.sqrt(mu / p)

    r_pqw = [r_mag * math.cos(ta), r_mag * math.sin(ta), 0.0]
    v_pqw = [-sqrt_mu_p * math.sin(ta), sqrt_mu_p * (e + math.cos(ta)), 0.0]

    co, so = math.cos(raan), math.sin(raan)
    ci, si = math.cos(i), math.sin(i)
    cw, sw = math.cos(aop), math.sin(aop)

    rot = [
        [co * cw - so * sw * ci, -co * sw - so * cw * ci, so * si],
        [so * cw + co * sw * ci, -so * sw + co * cw * ci, -co * si],
        [sw * si, cw * si, ci],
    ]

    r_ijk = [sum(rot[row][j] * r_pqw[j] for j in range(3)) for row in range(3)]
    v_ijk = [sum(rot[row][j] * v_pqw[j] for j in range(3)) for row in range(3)]
    return r_ijk + v_ijk


def prepare_initial_state(req: SimulationRequest) -> np.ndarray | None:
    """Resolve initial state: convert COEs if needed, offset to Sun-centered for N-body.
    Returns None for n-body when no satellite (solar-system-only mode)."""
    raw = req.initial_state
    dynamics = req.dynamics

    if raw is None or (isinstance(raw, (list, tuple)) and len(raw) == 0):
        if isinstance(dynamics, NBodyDynamics):
            return None
        raise ValueError("initial_state is required for this dynamics type")

    raw = list(raw)
    cb = req.central_body.lower()

    skip_transforms = (
        isinstance(dynamics, BuiltinDynamics)
        and dynamics.model_id.lower() in _NO_OFFSET_MODELS
    )

    if req.state_type == "keplerian" and not skip_transforms:
        if len(raw) != 6:
            raise ValueError("keplerian state requires exactly 6 elements: a, e, i, RAAN, AoP, TA")
        if cb not in BODY_CATALOG:
            raise ValueError(f"unknown central body '{cb}' for keplerian conversion")
        mu = BODY_CATALOG[cb].mu
        raw = _coe_to_cartesian(raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], mu)

    if isinstance(dynamics, NBodyDynamics) and cb != "sun":
        if cb not in BODY_CATALOG:
            raise ValueError(f"unknown central body '{cb}' for n-body initialization")
        load_kernels()
        epoch_et = epoch_to_et(dynamics.epoch)
        body_state = get_body_state(cb, epoch_et + float(req.time_span[0]))
        for j in range(min(len(raw), 6)):
            raw[j] += body_state[j]

    return np.array(raw, dtype=np.float64)
