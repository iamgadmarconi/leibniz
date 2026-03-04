"""Simulation and dynamics orchestration helpers for server integrations."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import math
from pathlib import Path
from typing import Any, Mapping

import numpy as np

from leibniz.astro import (
    BODY_CATALOG,
    epoch_to_et,
    get_body_positions,
    get_body_state,
    load_kernels,
    sample_body_fixed_rotations,
)
from leibniz.astro.catalog import _CR3BP_DISTANCE_SCALE_KM, _CR3BP_SYSTEMS

try:
    from leibniz import _native_integrators as _native
except Exception as _exc:  # pragma: no cover - import error path
    try:
        import _native_integrators as _native  # type: ignore
    except Exception as _exc2:  # pragma: no cover - import error path
        _native = None
        _NATIVE_IMPORT_ERROR = _exc2
    else:
        _NATIVE_IMPORT_ERROR = None
else:
    _NATIVE_IMPORT_ERROR = None


_NO_OFFSET_MODELS = {"cr3bp"}

_MISSING = object()


@dataclass(slots=True)
class SimulationResult:
    times: list[float]
    states: list[list[float]]
    derivatives: list[list[float]]
    accepted_steps: int
    rejected_steps: int
    body_ephemeris: dict[str, list[list[float]]] | None = None
    acceleration_diagnostics: dict[str, Any] | None = None


def _require_native() -> None:
    if _native is None:  # pragma: no cover - environment-dependent
        raise ImportError(
            "Failed to import `leibniz._native_integrators`. "
            "Build/install the extension with maturin first."
        ) from _NATIVE_IMPORT_ERROR


def _field(obj: Any, name: str, default: Any = _MISSING) -> Any:
    if isinstance(obj, Mapping):
        if default is _MISSING:
            return obj[name]
        return obj.get(name, default)
    if default is _MISSING:
        return getattr(obj, name)
    return getattr(obj, name, default)


def _dynamics_kind(dynamics: Any) -> str | None:
    kind = _field(dynamics, "type", None)
    if isinstance(kind, str):
        return kind.lower()
    if _field(dynamics, "model_id", None) is not None:
        return "builtin"
    if _field(dynamics, "equations", None) is not None:
        return "custom"
    if _field(dynamics, "bodies", None) is not None:
        return "nbody"
    return None


def list_models() -> list[dict[str, Any]]:
    _require_native()
    return _native.list_models()


def validate_equations(equations: list[str], constants: Mapping[str, float] | None = None) -> None:
    _require_native()
    _native.validate_equations(list(equations), dict(constants or {}))


def is_cr3bp_builtin(req: Any) -> bool:
    dynamics = _field(req, "dynamics")
    return (
        _dynamics_kind(dynamics) == "builtin"
        and str(_field(dynamics, "model_id", "")).lower() == "cr3bp"
    )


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

    HitenSystem = _require_hiten_system()
    system = HitenSystem.from_mu(mu)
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

    # Always correct when supported before handing the seed to Leibniz propagation.
    try:
        orbit.correct()
    except NotImplementedError as exc:
        if family != "lissajous":
            raise ValueError(
                f"Hiten does not support differential correction for '{family}' orbits in this version."
            ) from exc
        # Lissajous may be unsupported by correction in some hiten versions.
        # In this case, return the analytical (uncorrected) seed state.
        pass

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


def _prepare_initial_state(req: Any) -> np.ndarray:
    """Resolve initial state: convert COEs if needed, offset to Sun-centered for N-body."""
    raw = list(_field(req, "initial_state"))
    cb = str(_field(req, "central_body")).lower()
    dynamics = _field(req, "dynamics")
    kind = _dynamics_kind(dynamics)

    skip_transforms = (
        kind == "builtin"
        and str(_field(dynamics, "model_id", "")).lower() in _NO_OFFSET_MODELS
    )

    if str(_field(req, "state_type")) == "keplerian" and not skip_transforms:
        if len(raw) != 6:
            raise ValueError("keplerian state requires exactly 6 elements: a, e, i, RAAN, AoP, TA")
        if cb not in BODY_CATALOG:
            raise ValueError(f"unknown central body '{cb}' for keplerian conversion")
        mu = BODY_CATALOG[cb].mu
        raw = _coe_to_cartesian(raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], mu)

    if kind == "nbody" and cb != "sun":
        if cb not in BODY_CATALOG:
            raise ValueError(f"unknown central body '{cb}' for n-body initialization")
        load_kernels()
        epoch_et = epoch_to_et(str(_field(dynamics, "epoch")))
        body_state = get_body_state(cb, epoch_et + float(_field(req, "time_span")[0]))
        for j in range(min(len(raw), 6)):
            raw[j] += body_state[j]

    return np.array(raw, dtype=np.float64)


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


def _accel_diagnostics_request(req: Any) -> tuple[bool, int]:
    cfg = _field(req, "acceleration_diagnostics", None)
    if cfg is None:
        return False, 4000
    enabled = bool(_field(cfg, "enabled", False))
    try:
        max_points = int(_field(cfg, "max_points", 4000))
    except Exception:
        max_points = 4000
    return enabled, max(1, max_points)


def _normalize_acceleration_diagnostics(raw: Any) -> dict[str, Any] | None:
    if raw is None or not isinstance(raw, Mapping):
        return None

    sample_times_raw = raw.get("sample_times")
    term_ids_raw = raw.get("term_ids")
    values_flat_raw = raw.get("values_flat")
    if not isinstance(sample_times_raw, (list, tuple)):
        return None
    if not isinstance(term_ids_raw, (list, tuple)):
        return None
    if not isinstance(values_flat_raw, (list, tuple)):
        return None

    try:
        sample_times = [float(v) for v in sample_times_raw]
        term_ids = [str(v) for v in term_ids_raw]
        values_flat = [float(v) for v in values_flat_raw]
    except Exception:
        return None

    n_samples = len(sample_times)
    n_terms = len(term_ids)
    if n_samples == 0 or n_terms == 0:
        return None

    expected_len = n_samples * n_terms * 3
    if len(values_flat) < expected_len:
        return None
    if len(values_flat) > expected_len:
        values_flat = values_flat[:expected_len]

    values_by_term: dict[str, list[list[float]]] = {tid: [] for tid in term_ids}
    k = 0
    for _ in range(n_samples):
        for term_id in term_ids:
            values_by_term[term_id].append(
                [values_flat[k], values_flat[k + 1], values_flat[k + 2]]
            )
            k += 3

    frame = str(raw.get("frame", "propagation"))
    units = str(raw.get("units", "model_acceleration_units"))
    sample_source = str(raw.get("sample_source", "internal_accepted_steps"))
    return {
        "frame": frame,
        "units": units,
        "sample_source": sample_source,
        "sample_times": sample_times,
        "term_ids": term_ids,
        "values_by_term": values_by_term,
    }


def _build_perturbation_args(
    req: Any,
    cb: str,
    time_span: tuple[float, float],
) -> dict[str, Any]:
    """Build kwargs for perturbation-related native args."""
    pert_cfg = _field(req, "perturbations", None)
    if pert_cfg is None:
        return {}

    gravity = _field(pert_cfg, "gravity", None)
    drag = _field(pert_cfg, "drag", None)
    srp = _field(pert_cfg, "srp", None)

    gravity_enabled = gravity is not None and _field(gravity, "enabled", False)
    drag_enabled = drag is not None and _field(drag, "enabled", False)
    srp_enabled = srp is not None and _field(srp, "enabled", False)

    if not (gravity_enabled or drag_enabled or srp_enabled):
        return {}

    body = BODY_CATALOG.get(cb)
    if body is None:
        raise ValueError(f"unknown central body '{cb}' for perturbations")

    pert_list: list[dict[str, Any]] = []
    result: dict[str, Any] = {}
    n_samp = max(500, int((time_span[1] - time_span[0]) / 600))

    epoch_str = _field(req, "epoch", None)
    dynamics = _field(req, "dynamics", {})
    if not epoch_str and _field(dynamics, "epoch", None):
        epoch_str = _field(dynamics, "epoch")
    if not epoch_str:
        epoch_str = "2025-01-01T00:00:00"

    epoch_et: float | None = None
    if gravity_enabled or srp_enabled or drag_enabled:
        try:
            load_kernels()
            epoch_et = epoch_to_et(str(epoch_str))
        except Exception:
            epoch_et = None

    if gravity_enabled:
        gravity_model = str(_field(gravity, "model", "zonal")).lower()
        degree = max(2, int(_field(gravity, "degree", 2)))
        if gravity_model == "egm2008":
            order = _field(gravity, "order", None)
            order = degree if order is None else int(order)
            coeff_file = _field(gravity, "coeff_file", None)
            coeff_path = (
                str(coeff_file)
                if coeff_file
                else str(_DEFAULT_EGM2008_COEFF_PATH)
            )
            pert_list.append(
                {
                    "type": "egm2008",
                    "body_mu": body.mu,
                    "body_radius": body.radius_km,
                    "degree": degree,
                    "order": order,
                    "coeff_path": coeff_path,
                }
            )
            # EGM2008 needs inertial->body-fixed rotation context.
            if epoch_et is not None:
                try:
                    rot = sample_body_fixed_rotations(
                        cb,
                        float(epoch_et),
                        float(time_span[0]),
                        float(time_span[1]),
                        n_samp,
                    )
                    result["rot_matrices_flat"] = np.array(
                        rot["rotations_flat"], dtype=np.float64
                    )
                    result["rot_sample_times"] = np.array(
                        rot["sample_times"], dtype=np.float64
                    ) - float(epoch_et)
                except Exception:
                    pass
        else:
            j_coeffs: list[float] = []
            for jn in [body.j2, body.j3, body.j4]:
                j_coeffs.append(jn)
                if len(j_coeffs) >= degree - 1:
                    break
            pert_list.append(
                {
                    "type": "zonal_harmonics",
                    "body_mu": body.mu,
                    "body_radius": body.radius_km,
                    "j_coeffs": j_coeffs,
                    "pole_ra": body.pole_ra,
                    "pole_dec": body.pole_dec,
                }
            )

    if drag_enabled:
        omega_mag = body.rotation_rate
        pole_ra_rad = math.radians(body.pole_ra)
        pole_dec_rad = math.radians(body.pole_dec)
        omega_vec = [
            omega_mag * math.cos(pole_dec_rad) * math.cos(pole_ra_rad),
            omega_mag * math.cos(pole_dec_rad) * math.sin(pole_ra_rad),
            omega_mag * math.sin(pole_dec_rad),
        ]
        atmosphere = str(_field(drag, "atmosphere", "exponential")).lower()
        drag_dict: dict[str, Any] = {
            "type": "drag",
            "atmosphere": atmosphere,
            "cd": float(_field(drag, "cd", 2.2)),
            "area_m2": float(_field(drag, "area_m2", 10.0)),
            "mass_kg": float(_field(drag, "mass_kg", 1000.0)),
            "body_radius_km": body.radius_km,
            "rho0": body.atmo_rho0 if body.atmo_rho0 > 0 else 1.225,
            "h0": body.atmo_h0,
            "scale_height": body.atmo_scale_h if body.atmo_scale_h > 0 else 8.5,
            "omega": omega_vec,
        }
        if atmosphere == "nrlmsis2.1":
            drag_dict["f107"] = float(_field(drag, "f107", 150.0) or 150.0)
            drag_dict["f107a"] = float(_field(drag, "f107a", drag_dict["f107"]) or drag_dict["f107"])
            drag_dict["ap"] = float(_field(drag, "ap", 4.0) or 4.0)
            drag_dict["allow_fallback"] = bool(_field(drag, "allow_fallback", False))
            try:
                epoch_day, epoch_utsec = _epoch_day_utsec(str(epoch_str))
            except Exception:
                epoch_day, epoch_utsec = (1.0, 0.0)
            drag_dict["epoch_day"] = epoch_day
            drag_dict["epoch_utsec"] = epoch_utsec

            ap_history = _optional_float_list(_field(drag, "ap_history", None))
            if ap_history is not None and len(ap_history) == 7:
                drag_dict["ap_history"] = ap_history

            weather_sample_times = _optional_float_list(
                _field(drag, "weather_sample_times", None)
            )
            f107_series = _optional_float_list(_field(drag, "f107_series", None))
            f107a_series = _optional_float_list(_field(drag, "f107a_series", None))
            ap_series_flat = _optional_float_list(_field(drag, "ap_series_flat", None))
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
                try:
                    rot = sample_body_fixed_rotations(
                        cb,
                        float(epoch_et),
                        float(time_span[0]),
                        float(time_span[1]),
                        n_samp,
                    )
                    result["rot_matrices_flat"] = np.array(
                        rot["rotations_flat"], dtype=np.float64
                    )
                    result["rot_sample_times"] = np.array(
                        rot["sample_times"], dtype=np.float64
                    ) - float(epoch_et)
                except Exception:
                    pass
        pert_list.append(drag_dict)

    if srp_enabled:
        sun_entry = BODY_CATALOG.get("sun")
        sun_radius_default = float(sun_entry.radius_km) if sun_entry is not None else 695700.0
        occulting_radius_default = float(body.radius_km)
        sun_radius_value = _field(srp, "sun_radius_km", sun_radius_default)
        occulting_radius_value = _field(
            srp, "occulting_body_radius_km", occulting_radius_default
        )
        pert_list.append(
            {
                "type": "srp",
                "cr": float(_field(srp, "cr", 1.2)),
                "area_m2": float(_field(srp, "area_m2", 10.0)),
                "mass_kg": float(_field(srp, "mass_kg", 1000.0)),
                "eclipse_model": str(_field(srp, "eclipse_model", "conical")).lower(),
                "sun_radius_km": (
                    sun_radius_default
                    if sun_radius_value is None
                    else float(sun_radius_value)
                ),
                "occulting_body_radius_km": (
                    occulting_radius_default
                    if occulting_radius_value is None
                    else float(occulting_radius_value)
                ),
                "shadow_body_radius": body.radius_km,
            }
        )

    result["perturbations"] = pert_list

    # SRP needs Sun ephemeris for body-centered (non-nbody) propagation
    if srp_enabled and epoch_et is not None:
        try:
            sun_ephem = get_body_positions(
                ["sun"], float(epoch_et), time_span[0], time_span[1], n_samp
            )
            sun_pos = sun_ephem["bodies"]["sun"]["positions"]
            result["sun_positions_flat"] = np.array(
                [c for p in sun_pos for c in p], dtype=np.float64
            )
            result["sun_sample_times"] = (
                np.array(sun_ephem["sample_times"], dtype=np.float64) - float(epoch_et)
            )
        except Exception:
            pass

    return result


def simulate_request(req: Any) -> SimulationResult:
    _require_native()
    time_span = _field(req, "time_span")
    t_eval = np.linspace(time_span[0], time_span[1], int(_field(req, "num_points")))
    dynamics = _field(req, "dynamics")
    kind = _dynamics_kind(dynamics)
    is_cr3bp = kind == "builtin" and str(_field(dynamics, "model_id", "")).lower() == "cr3bp"
    cr3bp_system_id = _field(dynamics, "system", None) if is_cr3bp else None
    if is_cr3bp:
        cr3bp_system_id = cr3bp_system_id or "earth_moon"

    y0 = _prepare_initial_state(req)
    cfg = _field(req, "integrator")
    accel_diag_enabled, accel_diag_max_points = _accel_diagnostics_request(req)
    nbody_body_names: list[str] | None = None

    cb = str(_field(req, "central_body")).lower()
    pert_kwargs = _build_perturbation_args(req, cb, tuple(time_span)) if not is_cr3bp else {}

    if kind == "builtin":
        params = dict(_field(dynamics, "params"))
        if is_cr3bp:
            params["mu"] = _cr3bp_mu_for_system(str(cr3bp_system_id))
        result = _native.integrate_native(
            str(_field(dynamics, "model_id")),
            params,
            y0,
            t_eval,
            method=_field(cfg, "method"),
            rtol=_field(cfg, "rtol"),
            atol=_field(cfg, "atol"),
            max_step=_field(cfg, "max_step"),
            min_step=_field(cfg, "min_step"),
            max_steps=_field(cfg, "max_steps"),
            order=_field(cfg, "order"),
            return_accel_diagnostics=accel_diag_enabled,
            diag_max_points=accel_diag_max_points,
            **pert_kwargs,
        )
    elif kind == "custom":
        result = _native.integrate_jit(
            list(_field(dynamics, "equations")),
            dict(_field(dynamics, "constants")),
            y0,
            t_eval,
            method=_field(cfg, "method"),
            rtol=_field(cfg, "rtol"),
            atol=_field(cfg, "atol"),
            max_step=_field(cfg, "max_step"),
            min_step=_field(cfg, "min_step"),
            max_steps=_field(cfg, "max_steps"),
            order=_field(cfg, "order"),
        )
    elif kind == "nbody":
        load_kernels()
        epoch_et = epoch_to_et(str(_field(dynamics, "epoch")))
        span_start, span_end = _field(req, "time_span")
        n_samples = max(1000, int((span_end - span_start) / 600))
        body_names = [str(b).lower() for b in _field(dynamics, "bodies")]
        cb = str(_field(req, "central_body")).lower()
        if cb in BODY_CATALOG and cb not in body_names:
            body_names.append(cb)
        if "sun" not in body_names:
            body_names.insert(0, "sun")
        nbody_body_names = body_names

        ephem = get_body_positions(body_names, epoch_et, span_start, span_end, n_samples)
        sample_times_list = ephem["sample_times"]

        body_mus = np.array(
            [BODY_CATALOG[b].mu for b in body_names], dtype=np.float64
        )
        body_positions_flat = np.array(
            [
                coord
                for b in body_names
                for pos in ephem["bodies"][b]["positions"]
                for coord in pos
            ],
            dtype=np.float64,
        )
        # Native N-body interpolator expects the same relative time basis as t_eval.
        sample_times_arr = np.array(sample_times_list, dtype=np.float64) - float(epoch_et)

        nbody_pert_list = pert_kwargs.get("perturbations", None)
        rot_mats = pert_kwargs.get("rot_matrices_flat", None)
        rot_times = pert_kwargs.get("rot_sample_times", None)
        cb_index = body_names.index(cb) if cb in body_names else None

        result = _native.integrate_nbody(
            body_mus,
            body_positions_flat,
            sample_times_arr,
            len(body_names),
            y0,
            t_eval,
            method=_field(cfg, "method"),
            rtol=_field(cfg, "rtol"),
            atol=_field(cfg, "atol"),
            max_step=_field(cfg, "max_step"),
            min_step=_field(cfg, "min_step"),
            max_steps=_field(cfg, "max_steps"),
            perturbations=nbody_pert_list,
            central_body_index=cb_index,
            rot_matrices_flat=rot_mats,
            rot_sample_times=rot_times,
            return_accel_diagnostics=accel_diag_enabled,
            diag_max_points=accel_diag_max_points,
        )
    else:
        raise ValueError("invalid dynamics type")

    times_arr, states_arr, derivs_arr, accepted, rejected, *tail = result
    accel_diag_raw = tail[3] if len(tail) > 3 else None
    acceleration_diagnostics = _normalize_acceleration_diagnostics(accel_diag_raw)

    output_times = times_arr.tolist()
    output_states = states_arr.tolist()
    cb = str(_field(req, "central_body")).lower()
    body_ephem = None

    if is_cr3bp:
        system_info = _cr3bp_system_info(str(cr3bp_system_id))
        distance_scale_km = float(system_info["distance_scale_km"])
        time_scale_s = float(system_info["time_scale_s"])
        velocity_scale_km_s = float(system_info["velocity_scale_km_s"])
        mu = float(system_info["mu"])
        primary = str(system_info["primary"])
        secondary = str(system_info["secondary"])

        raw_times_nd = list(output_times)
        for i, s in enumerate(output_states):
            tau = float(raw_times_nd[i])
            c = math.cos(tau)
            s_t = math.sin(tau)

            x_rot = float(s[0])
            y_rot = float(s[1])
            z_rot = float(s[2])

            x_in = c * x_rot - s_t * y_rot
            y_in = s_t * x_rot + c * y_rot
            z_in = z_rot

            s[0] = x_in * distance_scale_km
            s[1] = y_in * distance_scale_km
            s[2] = z_in * distance_scale_km

            if len(s) >= 6:
                vx_rot = float(s[3])
                vy_rot = float(s[4])
                vz_rot = float(s[5])
                vx_in = c * vx_rot - s_t * vy_rot - y_in
                vy_in = s_t * vx_rot + c * vy_rot + x_in
                s[3] = vx_in * velocity_scale_km_s
                s[4] = vy_in * velocity_scale_km_s
                s[5] = vz_rot * velocity_scale_km_s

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

        output_times = [float(t_nd) * time_scale_s for t_nd in raw_times_nd]

    elif kind == "nbody":
        render_names = nbody_body_names or [str(b).lower() for b in _field(dynamics, "bodies")]
        render_ephem = get_body_positions(
            render_names,
            epoch_to_et(str(_field(dynamics, "epoch"))),
            output_times[0],
            output_times[-1],
            len(output_times),
        )
        body_ephem = {
            name: data["positions"]
            for name, data in render_ephem["bodies"].items()
        }

    elif cb != "sun" and cb in BODY_CATALOG and not (
        kind == "builtin"
        and str(_field(dynamics, "model_id", "")).lower() in _NO_OFFSET_MODELS
    ):
        epoch_str = _field(req, "epoch", None) or (
            _field(dynamics, "epoch")
            if kind == "nbody"
            else "2025-01-01T00:00:00"
        )
        try:
            load_kernels()
            epoch_et = epoch_to_et(str(epoch_str))
            body_names = list(BODY_CATALOG.keys())
            render_ephem = get_body_positions(
                body_names,
                epoch_et,
                output_times[0],
                output_times[-1],
                len(output_times),
            )
            body_ephem = {
                name: data["positions"]
                for name, data in render_ephem["bodies"].items()
            }

            cb_positions = render_ephem["bodies"][cb]["positions"]
            n_out = len(output_states)
            for i, s in enumerate(output_states):
                bp = cb_positions[i]
                s[0] += bp[0]
                s[1] += bp[1]
                s[2] += bp[2]
                if len(s) >= 6:
                    i0 = max(i - 1, 0)
                    i1 = min(i + 1, n_out - 1)
                    dt = output_times[i1] - output_times[i0]
                    if dt > 0:
                        p0, p1 = cb_positions[i0], cb_positions[i1]
                        s[3] += (p1[0] - p0[0]) / dt
                        s[4] += (p1[1] - p0[1]) / dt
                        s[5] += (p1[2] - p0[2]) / dt
        except Exception:
            pass

    return SimulationResult(
        times=output_times,
        states=output_states,
        derivatives=derivs_arr.tolist(),
        accepted_steps=int(accepted),
        rejected_steps=int(rejected),
        body_ephemeris=body_ephem,
        acceleration_diagnostics=acceleration_diagnostics,
    )


__all__ = [
    "SimulationResult",
    "list_models",
    "validate_equations",
    "is_cr3bp_builtin",
    "cr3bp_mu_for_system",
    "cr3bp_state_geometry",
    "generate_cr3bp_initial_condition",
    "simulate_request",
]
