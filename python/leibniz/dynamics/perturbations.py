from __future__ import annotations

from datetime import datetime, timezone
import math
from pathlib import Path
from typing import Any

import numpy as np

from leibniz.astro.catalog import BODY_CATALOG
from leibniz.ephemeris import (
    epoch_to_et,
    get_body_positions,
    load_kernels,
    sample_body_fixed_rotations,
)
from leibniz.types import SimulationRequest

_DEFAULT_EGM2008_COEFF_PATH = (
    Path(__file__).resolve().parents[3]
    / "data"
    / "gravity"
    / "EGM2008_Spherical_Harmonics"
    / "EGM2008_to2190_TideFree"
)


def _epoch_day_utsec(epoch_iso: str) -> tuple[float, float]:
    text = str(epoch_iso).strip()
    if text.endswith("Z"):
        text = f"{text[:-1]}+00:00"
    dt = datetime.fromisoformat(text)
    if dt.tzinfo is None:
        dt = dt.replace(tzinfo=timezone.utc)
    else:
        dt = dt.astimezone(timezone.utc)
    day = float(dt.timetuple().tm_yday)
    utsec = (
        float(dt.hour * 3600 + dt.minute * 60 + dt.second)
        + float(dt.microsecond) / 1e6
    )
    return day, utsec


def _optional_float_list(value: Any) -> list[float] | None:
    if value is None:
        return None
    if isinstance(value, str):
        text = value.strip()
        if not text:
            return None
        tokens = [t.strip() for t in text.replace(";", ",").split(",") if t.strip()]
        if not tokens:
            return None
        return [float(tok) for tok in tokens]
    if isinstance(value, (list, tuple)):
        if len(value) == 0:
            return None
        return [float(v) for v in value]
    return None


# ---------------------------------------------------------------------------
# Per-perturbation builders
# ---------------------------------------------------------------------------

def _build_gravity_perturbation(
    gravity: Any,
    body: Any,
    cb: str,
    epoch_et: float | None,
    time_span: tuple[float, float],
    n_samp: int,
    result: dict[str, Any],
) -> dict[str, Any]:
    """Build a single gravity perturbation entry."""
    gravity_model = gravity.model.lower()
    degree = max(2, gravity.degree)

    if gravity_model == "egm2008":
        order = gravity.order
        order = degree if order is None else int(order)
        coeff_file = gravity.coeff_file
        coeff_path = str(coeff_file) if coeff_file else str(_DEFAULT_EGM2008_COEFF_PATH)
        entry = {
            "type": "egm2008",
            "body_mu": body.mu,
            "body_radius": body.radius_km,
            "degree": degree,
            "order": order,
            "coeff_path": coeff_path,
        }
        if epoch_et is not None:
            _add_rotation_matrices(cb, epoch_et, time_span, n_samp, result)
        return entry

    # Zonal harmonics
    j_coeffs: list[float] = []
    for jn in [body.j2, body.j3, body.j4]:
        j_coeffs.append(jn)
        if len(j_coeffs) >= degree - 1:
            break
    return {
        "type": "zonal_harmonics",
        "body_mu": body.mu,
        "body_radius": body.radius_km,
        "j_coeffs": j_coeffs,
        "pole_ra": body.pole_ra,
        "pole_dec": body.pole_dec,
    }


def _build_drag_perturbation(
    drag: Any,
    body: Any,
    cb: str,
    epoch_str: str,
    epoch_et: float | None,
    time_span: tuple[float, float],
    n_samp: int,
    result: dict[str, Any],
) -> dict[str, Any]:
    """Build a single drag perturbation entry."""
    omega_mag = body.rotation_rate
    pole_ra_rad = math.radians(body.pole_ra)
    pole_dec_rad = math.radians(body.pole_dec)
    omega_vec = [
        omega_mag * math.cos(pole_dec_rad) * math.cos(pole_ra_rad),
        omega_mag * math.cos(pole_dec_rad) * math.sin(pole_ra_rad),
        omega_mag * math.sin(pole_dec_rad),
    ]
    atmosphere = drag.atmosphere.lower()
    drag_dict: dict[str, Any] = {
        "type": "drag",
        "atmosphere": atmosphere,
        "cd": float(drag.cd),
        "area_m2": float(drag.area_m2),
        "mass_kg": float(drag.mass_kg),
        "body_radius_km": body.radius_km,
        "rho0": body.atmo_rho0 if body.atmo_rho0 > 0 else 1.225,
        "h0": body.atmo_h0,
        "scale_height": body.atmo_scale_h if body.atmo_scale_h > 0 else 8.5,
        "omega": omega_vec,
    }
    if atmosphere == "nrlmsis21":
        drag_dict["f107"] = float(drag.f107 or 150.0)
        drag_dict["f107a"] = float(drag.f107a or drag_dict["f107"])
        drag_dict["ap"] = float(drag.ap or 4.0)
        drag_dict["allow_fallback"] = bool(drag.allow_fallback)
        try:
            epoch_day, epoch_utsec = _epoch_day_utsec(str(epoch_str))
        except Exception:
            epoch_day, epoch_utsec = (1.0, 0.0)
        drag_dict["epoch_day"] = epoch_day
        drag_dict["epoch_utsec"] = epoch_utsec

        ap_history = _optional_float_list(drag.ap_history)
        if ap_history is not None and len(ap_history) == 7:
            drag_dict["ap_history"] = ap_history

        weather_sample_times = _optional_float_list(drag.weather_sample_times)
        f107_series = _optional_float_list(drag.f107_series)
        f107a_series = _optional_float_list(drag.f107a_series)
        ap_series_flat = _optional_float_list(drag.ap_series_flat)
        if (
            weather_sample_times is not None
            and f107_series is not None
            and f107a_series is not None
            and ap_series_flat is not None
        ):
            n_sw = len(weather_sample_times)
            if (
                n_sw > 0
                and len(f107_series) == n_sw
                and len(f107a_series) == n_sw
                and len(ap_series_flat) == 7 * n_sw
            ):
                drag_dict["weather_sample_times"] = weather_sample_times
                drag_dict["f107_series"] = f107_series
                drag_dict["f107a_series"] = f107a_series
                drag_dict["ap_series_flat"] = ap_series_flat

        if epoch_et is not None and "rot_matrices_flat" not in result:
            _add_rotation_matrices(cb, epoch_et, time_span, n_samp, result)

    return drag_dict


def _build_srp_perturbation(
    srp: Any,
    body: Any,
    epoch_et: float | None,
    time_span: tuple[float, float],
    n_samp: int,
    result: dict[str, Any],
) -> dict[str, Any]:
    """Build a single SRP perturbation entry and add sun ephemeris."""
    sun_entry = BODY_CATALOG.get("sun")
    sun_radius_default = float(sun_entry.radius_km) if sun_entry is not None else 695700.0
    occulting_radius_default = float(body.radius_km)
    sun_radius_value = srp.sun_radius_km
    occulting_radius_value = srp.occulting_body_radius_km
    entry = {
        "type": "srp",
        "cr": float(srp.cr),
        "area_m2": float(srp.area_m2),
        "mass_kg": float(srp.mass_kg),
        "eclipse_model": srp.eclipse_model.lower(),
        "sun_radius_km": (
            sun_radius_default if sun_radius_value is None else float(sun_radius_value)
        ),
        "occulting_body_radius_km": (
            occulting_radius_default if occulting_radius_value is None else float(occulting_radius_value)
        ),
        "shadow_body_radius": body.radius_km,
    }

    if epoch_et is not None:
        try:
            sun_ephem = get_body_positions(
                ["sun"], float(epoch_et), time_span[0], time_span[1], n_samp,
            )
            sun_pos = sun_ephem["bodies"]["sun"]["positions"]
            result["sun_positions_flat"] = np.array(
                [coord for pos in sun_pos for coord in pos], dtype=np.float64,
            )
            result["sun_sample_times"] = (
                np.array(sun_ephem["sample_times"], dtype=np.float64) - float(epoch_et)
            )
        except Exception:
            pass

    return entry


def _add_rotation_matrices(
    cb: str,
    epoch_et: float,
    time_span: tuple[float, float],
    n_samp: int,
    result: dict[str, Any],
) -> None:
    """Add body-fixed rotation matrices to result if not already present."""
    if "rot_matrices_flat" in result:
        return
    try:
        rot = sample_body_fixed_rotations(
            cb, float(epoch_et), float(time_span[0]), float(time_span[1]), n_samp,
        )
        result["rot_matrices_flat"] = np.array(rot["rotations_flat"], dtype=np.float64)
        result["rot_sample_times"] = (
            np.array(rot["sample_times"], dtype=np.float64) - float(epoch_et)
        )
    except Exception:
        pass


# ---------------------------------------------------------------------------
# Orchestrator
# ---------------------------------------------------------------------------

def build_perturbation_args(
    req: SimulationRequest,
    cb: str,
    time_span: tuple[float, float],
) -> dict[str, Any]:
    """Build kwargs for perturbation-related native args."""
    pert_cfg = req.perturbations
    if pert_cfg is None:
        return {}

    gravity = pert_cfg.gravity
    drag_cfg = pert_cfg.drag
    srp_cfg = pert_cfg.srp

    gravity_enabled = gravity is not None and gravity.enabled
    drag_enabled = drag_cfg is not None and drag_cfg.enabled
    srp_enabled = srp_cfg is not None and srp_cfg.enabled

    if not (gravity_enabled or drag_enabled or srp_enabled):
        return {}

    body = BODY_CATALOG.get(cb)
    if body is None:
        raise ValueError(f"unknown central body '{cb}' for perturbations")

    result: dict[str, Any] = {}
    pert_list: list[dict[str, Any]] = []
    n_samp = max(500, int((time_span[1] - time_span[0]) / 600))

    dynamics = req.dynamics
    epoch_str = req.epoch
    if not epoch_str and hasattr(dynamics, "epoch"):
        epoch_str = getattr(dynamics, "epoch", None)
    if not epoch_str:
        epoch_str = "2025-01-01T00:00:00"

    epoch_et: float | None = None
    try:
        load_kernels()
        epoch_et = epoch_to_et(str(epoch_str))
    except Exception:
        epoch_et = None

    if gravity_enabled and gravity is not None:
        pert_list.append(
            _build_gravity_perturbation(gravity, body, cb, epoch_et, time_span, n_samp, result)
        )

    if drag_enabled and drag_cfg is not None:
        pert_list.append(
            _build_drag_perturbation(drag_cfg, body, cb, epoch_str, epoch_et, time_span, n_samp, result)
        )

    if srp_enabled and srp_cfg is not None:
        pert_list.append(
            _build_srp_perturbation(srp_cfg, body, epoch_et, time_span, n_samp, result)
        )

    result["perturbations"] = pert_list
    return result
