from __future__ import annotations

import math
from typing import Any

import numpy as np

from leibniz.astro import BODY_CATALOG
from leibniz.astro.catalog import _CR3BP_DISTANCE_SCALE_KM, _CR3BP_SYSTEMS

from .common import _field


def _cr3bp_system_info(system_id: str) -> dict[str, str | float]:
    key = system_id.lower()
    if key not in _CR3BP_SYSTEMS:
        raise ValueError(
            f"unknown CR3BP system '{system_id}', expected one of: {', '.join(_CR3BP_SYSTEMS.keys())}"
        )
    if key not in _CR3BP_DISTANCE_SCALE_KM:
        raise ValueError(f"missing CR3BP distance scale for system '{system_id}'")

    primary, secondary = _CR3BP_SYSTEMS[key]
    mu_primary = BODY_CATALOG[primary].mu
    mu_secondary = BODY_CATALOG[secondary].mu
    mu_total = mu_primary + mu_secondary

    distance_scale_km = _CR3BP_DISTANCE_SCALE_KM[key]
    mean_motion = math.sqrt(mu_total / (distance_scale_km**3))
    time_scale_s = 1.0 / mean_motion
    velocity_scale_km_s = distance_scale_km * mean_motion

    return {
        "key": key,
        "primary": primary,
        "secondary": secondary,
        "mu_primary": float(mu_primary),
        "mu_secondary": float(mu_secondary),
        "mu_total": float(mu_total),
        "mu": float(mu_secondary / mu_total),
        "distance_scale_km": float(distance_scale_km),
        "time_scale_s": float(time_scale_s),
        "velocity_scale_km_s": float(velocity_scale_km_s),
    }


def _cr3bp_mu_for_system(system_id: str) -> float:
    info = _cr3bp_system_info(system_id)
    return float(info["mu"])


def cr3bp_mu_for_system(system_id: str) -> float:
    return _cr3bp_mu_for_system(system_id)


def _cr3bp_state_geometry(system_id: str, state: np.ndarray) -> dict[str, float | bool]:
    info = _cr3bp_system_info(system_id)
    mu = float(info["mu"])
    mu1 = 1.0 - mu
    x = float(state[0])
    y = float(state[1])
    z = float(state[2])

    dx1 = x + mu
    dx2 = x - mu1
    r1 = math.sqrt(dx1 * dx1 + y * y + z * z)
    r2 = math.sqrt(dx2 * dx2 + y * y + z * z)

    out: dict[str, float | bool] = {
        "x": x,
        "y": y,
        "z": z,
        "r1": r1,
        "r2": r2,
        "mu": mu,
    }

    scale_km = float(info["distance_scale_km"])
    primary = str(info["primary"])
    secondary = str(info["secondary"])
    if scale_km > 0.0:
        primary_surface = BODY_CATALOG[primary].radius_km / scale_km
        secondary_surface = BODY_CATALOG[secondary].radius_km / scale_km
        out["primary_surface_radius"] = primary_surface
        out["secondary_surface_radius"] = secondary_surface
        out["inside_primary"] = r1 <= primary_surface
        out["inside_secondary"] = r2 <= secondary_surface

    return out


def cr3bp_state_geometry(system_id: str, state: np.ndarray) -> dict[str, float | bool]:
    return _cr3bp_state_geometry(system_id, state)


def _require_hiten_system():
    try:
        from hiten import System as HitenSystem  # type: ignore
    except Exception as exc:
        raise ImportError(
            "Failed to import `hiten`. Install it in this environment to enable CR3BP IC generation."
        ) from exc
    return HitenSystem


def _finite_positive(value: Any, name: str) -> float:
    v = float(value)
    if not math.isfinite(v) or v <= 0.0:
        raise ValueError(f"{name} must be finite and > 0")
    return v


def generate_cr3bp_initial_condition(req: Any) -> dict[str, Any]:
    system_id = str(_field(req, "system", "earth_moon")).lower()
    info = _cr3bp_system_info(system_id)
    mu = float(info["mu"])

    family = str(_field(req, "family", "halo")).lower()
    libration_point = int(_field(req, "libration_point", 1))
    if libration_point not in (1, 2):
        raise ValueError("libration_point must be 1 or 2")

    hiten_system = _require_hiten_system()
    system = hiten_system.from_mu(mu)
    point = system.get_libration_point(libration_point)

    if family == "halo":
        amplitude_z = _finite_positive(_field(req, "amplitude_z", None), "amplitude_z")
        zenith = str(_field(req, "zenith", "northern")).lower()
        orbit = point.create_orbit("halo", amplitude_z=amplitude_z, zenith=zenith)
    elif family == "lyapunov":
        amplitude_x = _finite_positive(_field(req, "amplitude_x", None), "amplitude_x")
        orbit = point.create_orbit("lyapunov", amplitude_x=amplitude_x)
    elif family == "vertical":
        amplitude_z = _finite_positive(_field(req, "amplitude_z", None), "amplitude_z")
        orbit = point.create_orbit("vertical", amplitude_z=amplitude_z)
    elif family == "lissajous":
        amplitude_y = _finite_positive(_field(req, "amplitude_y", None), "amplitude_y")
        amplitude_z = _finite_positive(_field(req, "amplitude_z", None), "amplitude_z")
        phi = float(_field(req, "phi", 0.0))
        psi = float(_field(req, "psi", 0.0))
        orbit = point.create_orbit(
            "lissajous",
            amplitude_y=amplitude_y,
            amplitude_z=amplitude_z,
            phi=phi,
            psi=psi,
        )
    else:
        raise ValueError(
            "unsupported family; expected one of: halo, lyapunov, vertical, lissajous"
        )

    try:
        orbit.correct()
    except NotImplementedError as exc:
        if family != "lissajous":
            raise ValueError(
                f"Hiten does not support differential correction for '{family}' orbits in this version."
            ) from exc

    initial_state = np.asarray(orbit.initial_state, dtype=np.float64).reshape(-1)
    if initial_state.size != 6:
        raise ValueError("corrected initial state must have 6 elements")

    period_raw = getattr(orbit, "period", None)
    jacobi_raw = getattr(orbit, "jacobi", None)
    period_nd = (
        float(period_raw)
        if period_raw is not None and math.isfinite(float(period_raw))
        else None
    )
    jacobi = (
        float(jacobi_raw)
        if jacobi_raw is not None and math.isfinite(float(jacobi_raw))
        else None
    )

    return {
        "system": system_id,
        "family": family,
        "libration_point": libration_point,
        "mu": mu,
        "initial_state": initial_state.tolist(),
        "period_nd": period_nd,
        "jacobi": jacobi,
    }


def generate_cr3bp_libration_points(req: Any) -> dict[str, Any]:
    system_id = str(_field(req, "system", "earth_moon")).lower()
    info = _cr3bp_system_info(system_id)
    mu = float(info["mu"])
    distance_scale_km = float(info["distance_scale_km"])
    primary = str(info["primary"])
    secondary = str(info["secondary"])

    hiten_system = _require_hiten_system()
    system = hiten_system.from_mu(mu)

    points: list[dict[str, Any]] = []
    for index in (1, 2, 3, 4, 5):
        point = system.get_libration_point(index)
        pos = np.asarray(point.position, dtype=np.float64).reshape(-1)
        if pos.size != 3:
            raise ValueError(f"libration point L{index} position must have 3 elements")
        jacobi_raw = getattr(point, "jacobi", None)
        jacobi = (
            float(jacobi_raw)
            if jacobi_raw is not None and math.isfinite(float(jacobi_raw))
            else None
        )
        points.append(
            {
                "id": f"L{index}",
                "index": index,
                "position_rot_nd": pos.tolist(),
                "position_rot_km": (pos * distance_scale_km).tolist(),
                "jacobi": jacobi,
            }
        )

    return {
        "system": system_id,
        "primary": primary,
        "secondary": secondary,
        "mu": mu,
        "points": points,
    }


def convert_cr3bp_output(
    system_id: str,
    output_times: list[float],
    output_states: list[list[float]],
) -> tuple[list[float], list[list[float]], dict[str, list[list[float]]]]:
    system_info = _cr3bp_system_info(system_id)
    distance_scale_km = float(system_info["distance_scale_km"])
    time_scale_s = float(system_info["time_scale_s"])
    velocity_scale_km_s = float(system_info["velocity_scale_km_s"])
    mu = float(system_info["mu"])
    primary = str(system_info["primary"])
    secondary = str(system_info["secondary"])

    raw_times_nd = list(output_times)
    for i, state in enumerate(output_states):
        tau = float(raw_times_nd[i])
        c = math.cos(tau)
        s_t = math.sin(tau)

        x_rot = float(state[0])
        y_rot = float(state[1])
        z_rot = float(state[2])

        x_in = c * x_rot - s_t * y_rot
        y_in = s_t * x_rot + c * y_rot
        z_in = z_rot

        state[0] = x_in * distance_scale_km
        state[1] = y_in * distance_scale_km
        state[2] = z_in * distance_scale_km

        if len(state) >= 6:
            vx_rot = float(state[3])
            vy_rot = float(state[4])
            vz_rot = float(state[5])
            vx_in = c * vx_rot - s_t * vy_rot - y_in
            vy_in = s_t * vx_rot + c * vy_rot + x_in
            state[3] = vx_in * velocity_scale_km_s
            state[4] = vy_in * velocity_scale_km_s
            state[5] = vz_rot * velocity_scale_km_s

    primary_positions: list[list[float]] = []
    secondary_positions: list[list[float]] = []
    for tau in raw_times_nd:
        tau_f = float(tau)
        c = math.cos(tau_f)
        s_t = math.sin(tau_f)
        primary_positions.append(
            [-mu * c * distance_scale_km, -mu * s_t * distance_scale_km, 0.0]
        )
        secondary_positions.append(
            [(1.0 - mu) * c * distance_scale_km, (1.0 - mu) * s_t * distance_scale_km, 0.0]
        )

    body_ephem = {
        primary: primary_positions,
        secondary: secondary_positions,
    }
    output_times_s = [float(t_nd) * time_scale_s for t_nd in raw_times_nd]
    return output_times_s, output_states, body_ephem
