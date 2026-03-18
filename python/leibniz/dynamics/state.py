from __future__ import annotations

import numpy as np

from leibniz.astro.catalog import BODY_CATALOG
from leibniz.ephemeris import epoch_to_et, get_body_state, load_kernels
from leibniz.native import NativeBackend
from leibniz.types import (
    BuiltinDynamics,
    NBodyDynamics,
    SimulationRequest,
)

_NO_OFFSET_MODELS = {"cr3bp"}


def coe_to_cartesian(
    a: float,
    e: float,
    i_deg: float,
    raan_deg: float,
    aop_deg: float,
    ta_deg: float,
    mu: float,
) -> list[float]:
    """Convert classical orbital elements to Cartesian [x,y,z,vx,vy,vz] (km, km/s)."""
    return NativeBackend.get().coe_to_cartesian_ta_deg(
        a, e, i_deg, raan_deg, aop_deg, ta_deg, mu
    )


def cartesian_to_coe(
    r: list[float] | np.ndarray,
    v: list[float] | np.ndarray,
    mu: float,
) -> list[float]:
    """Convert Cartesian state [r, v] to classical orbital elements [a, e, i, RAAN, AoP, TA] (rad)."""
    r_arr = np.asarray(r, dtype=np.float64).reshape(3)
    v_arr = np.asarray(v, dtype=np.float64).reshape(3)
    return NativeBackend.get().cartesian_to_coe(r_arr, v_arr, mu)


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
        raw = coe_to_cartesian(raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], mu)

    if isinstance(dynamics, NBodyDynamics) and cb != "sun":
        if cb not in BODY_CATALOG:
            raise ValueError(f"unknown central body '{cb}' for n-body initialization")
        load_kernels()
        epoch_et = epoch_to_et(dynamics.epoch)
        body_state = get_body_state(cb, epoch_et + float(req.time_span[0]))
        for j in range(min(len(raw), 6)):
            raw[j] += body_state[j]

    return np.array(raw, dtype=np.float64)
