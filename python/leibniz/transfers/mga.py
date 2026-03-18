"""GTOP-style MGA and MGADSM orchestration helpers."""

from __future__ import annotations

from typing import Any

import numpy as np

from leibniz.astro.catalog import BODY_CATALOG
from leibniz.ephemeris import epoch_to_et, et_to_utc, load_kernels
from leibniz.astro.asteroids import is_asteroid_body_name
from leibniz.native import NativeBackend
from leibniz.types import (
    MGAEnumerateRequest,
    MGADSMOptimizeRequest,
    MGAPropagateRequest,
)

MU_SUN = BODY_CATALOG["sun"].mu


def _utc_or_et(et: float) -> str:
    try:
        return et_to_utc(float(et))
    except Exception:
        return str(et)


def _optional_utc_or_none(et: Any) -> str | None:
    if et is None:
        return None
    try:
        return _utc_or_et(float(et))
    except Exception:
        return None


def _body_entry(body_id: str):
    key = str(body_id).strip().lower()
    if key == "custom_target":
        return type(
            "CustomTargetEntry",
            (),
            {"mu": 0.0, "radius_km": 0.0, "min_flyby_altitude_km": 0.0},
        )()
    from leibniz.ephemeris import EphemerisService
    try:
        return EphemerisService.get().resolve_body(key)
    except KeyError:
        raise ValueError(f"Unknown body: {body_id}")


def _normalize_bound_pair(raw: Any, label: str) -> list[float]:
    values = list(raw) if raw is not None else []
    if len(values) != 2:
        raise ValueError(f"{label} must have exactly 2 elements [min, max]")
    lo = float(values[0])
    hi = float(values[1])
    if not np.isfinite(lo) or not np.isfinite(hi):
        raise ValueError(f"{label} must contain only finite values")
    if lo > hi:
        raise ValueError(f"{label} lower bound exceeds upper bound")
    return [lo, hi]


def _normalize_bound_matrix(
    raw: Any,
    expected_len: int,
    label: str,
) -> list[list[float]] | None:
    if raw is None:
        return None
    rows = list(raw)
    if len(rows) != expected_len:
        raise ValueError(f"{label} must have exactly {expected_len} entries")
    return [_normalize_bound_pair(row, f"{label}[{idx}]") for idx, row in enumerate(rows)]


def _validate_sequence(sequence: list[str], custom_target: Any = None) -> list[str]:
    normalized = [str(body).strip().lower() for body in sequence]
    if len(normalized) < 2:
        raise ValueError("sequence must have at least 2 bodies")
    for body_id in normalized:
        if body_id == "custom_target":
            if custom_target is None:
                raise ValueError("sequence references custom_target but no custom_target payload was provided")
            continue
        _body_entry(body_id)
    return normalized


def _build_ephemeris_tables(
    sequence: list[str],
    t0_lo: float,
    t0_hi: float,
    mission_horizon_s: float,
) -> list[dict[str, Any]]:
    from leibniz.ephemeris import EphemerisService
    svc = EphemerisService.get()
    unique_bodies = list(dict.fromkeys(sequence))
    start_et = float(t0_lo)
    end_et = max(float(t0_hi), start_et) + max(float(mission_horizon_s), 0.0)
    sample_times = svc.compute_sample_times_et(start_et, end_et)

    regular = [b for b in unique_bodies if b != "custom_target"]
    tables = svc.build_ephemeris_tables(regular, sample_times)

    for body_id in unique_bodies:
        if body_id == "custom_target":
            body = _body_entry(body_id)
            tables.append({
                "body_id": body_id,
                "mu": body.mu,
                "radius_km": body.radius_km,
                "min_flyby_altitude_km": getattr(body, "min_flyby_altitude_km", 200.0),
            })
    return tables


def _add_solution_utc_fields(result: dict[str, Any]) -> dict[str, Any]:
    for solution in result.get("solutions", []):
        launch_epoch_et = float(solution.get("launch_epoch_et", 0.0))
        solution["launch_epoch_utc"] = _utc_or_et(launch_epoch_et)
        for leg in solution.get("legs", []):
            leg["departure_epoch_utc"] = _utc_or_et(float(leg.get("departure_epoch_et", 0.0)))
            leg["arrival_epoch_utc"] = _utc_or_et(float(leg.get("arrival_epoch_et", 0.0)))
            leg["dsm_epoch_utc"] = _optional_utc_or_none(leg.get("dsm_epoch_et"))
        for flyby in solution.get("flybys", []):
            flyby["epoch_utc"] = _utc_or_et(float(flyby.get("epoch_et", 0.0)))
    return result


def _plain_mapping(value: Any) -> dict[str, Any]:
    if isinstance(value, dict):
        return value
    model_dump = getattr(value, "model_dump", None)
    if callable(model_dump):
        return dict(model_dump())
    dict_method = getattr(value, "dict", None)
    if callable(dict_method):
        return dict(dict_method())
    raise TypeError("Expected mapping-like mgadsm leg payload")


def enumerate_mgadsm_sequences(req: MGAEnumerateRequest) -> dict[str, Any]:
    """Enumerate candidate flyby body sequences."""
    native = NativeBackend.get()
    departure = req.departure_body.strip().lower()
    arrival = req.arrival_body.strip().lower()
    candidates = [str(body).strip().lower() for body in req.flyby_candidates]
    _body_entry(departure)
    _body_entry(arrival)
    for candidate in candidates:
        _body_entry(candidate)
    return native.enumerate_mga_sequences_native(
        departure_body=departure,
        arrival_body=arrival,
        flyby_candidates=candidates,
        max_flybys=req.max_flybys,
        allow_resonant=req.allow_resonant,
    )


def _extract_decision_bounds(req: MGADSMOptimizeRequest, sequence: list[str], trajectory_model: str) -> dict:
    """Extract and normalize decision variable bounds from the request."""
    db = req.decision_bounds
    launch_vinf = db.launch_vinf_bounds_kms if db else None
    if launch_vinf is None:
        launch_vinf = req.launch_vinf_bounds_kms
    if launch_vinf is None and trajectory_model == "mga":
        launch_vinf = [0.0, 20.0]
    n_legs = len(sequence) - 1
    n_flybys = len(sequence) - 2

    tof_per_leg = _normalize_bound_matrix(
        db.tof_bounds_days_per_leg if db else None, n_legs, "tof_bounds_days_per_leg",
    )
    tof_raw = req.tof_bounds_days
    if tof_raw is None and tof_per_leg is not None:
        tof = [min(b[0] for b in tof_per_leg), max(b[1] for b in tof_per_leg)]
    else:
        tof = _normalize_bound_pair(tof_raw, "tof_bounds_days")

    return {
        "launch_vinf_bounds": _normalize_bound_pair(launch_vinf, "launch_vinf_bounds_kms"),
        "launch_dir_u_bounds": _normalize_bound_pair(
            db.launch_dir_u_bounds if db else [0.0, 1.0], "launch_dir_u_bounds",
        ),
        "launch_dir_v_bounds": _normalize_bound_pair(
            db.launch_dir_v_bounds if db else [0.0, 1.0], "launch_dir_v_bounds",
        ),
        "tof_bounds_days": tof,
        "tof_bounds_per_leg_days": tof_per_leg,
        "alpha_bounds_per_leg": _normalize_bound_matrix(
            db.alpha_bounds_per_leg if db else None, n_legs, "alpha_bounds_per_leg",
        ),
        "rp_bounds_per_flyby": _normalize_bound_matrix(
            db.periapsis_radius_bounds_km_per_flyby if db else None, n_flybys, "periapsis_radius_bounds_km_per_flyby",
        ),
        "gamma_bounds_per_flyby": _normalize_bound_matrix(
            db.gamma_bounds_rad_per_flyby if db else None, n_flybys, "gamma_bounds_rad_per_flyby",
        ),
    }


def _extract_constraints(req: MGADSMOptimizeRequest) -> dict:
    """Extract constraint bounds from the request."""
    c = req.constraints
    max_c3 = c.max_c3 if c and c.max_c3 is not None else req.max_c3
    max_vinf = c.max_arrival_vinf if c and c.max_arrival_vinf is not None else req.max_arrival_vinf
    tof_raw = c.total_tof_days if c else None
    if tof_raw is not None:
        total_tof = _normalize_bound_pair(tof_raw, "constraints.total_tof_days")
    else:
        mt = req.max_total_tof_days
        total_tof = [0.0, float(mt)] if mt is not None else None
    return {
        "max_c3": float(max_c3) if max_c3 is not None else None,
        "max_arrival_vinf": float(max_vinf) if max_vinf is not None else None,
        "total_tof_bounds_days": total_tof,
    }


def _extract_algorithm_params(req: MGADSMOptimizeRequest) -> dict:
    """Extract algorithm configuration from the request."""
    a = req.algorithm
    return {
        "algorithm": a.name.strip() if a else "jde_sqp",
        "population_size": a.population_size if a else req.population_size,
        "generations": a.generations if a else req.generations,
        "enable_sqp_refinement": a.enable_sqp_refinement if a else False,
        "sqp_refinement_count": a.sqp_refinement_count if a else 5,
        "sqp_max_iterations": a.sqp_max_iterations if a else 150,
        "sqp_finite_diff_step": a.sqp_finite_diff_step if a else 1.0e-5,
        "mbh_stop": a.mbh_stop if a else 5,
        "mbh_perturb": a.mbh_perturb if a else 0.01,
        "seed": a.seed if a else 42,
    }


def optimize_mgadsm_sequence(req: MGADSMOptimizeRequest) -> dict[str, Any]:
    """Global patched-conic MGA/MGADSM optimization using the native Rust solver."""
    native = NativeBackend.get()
    custom_target = req.custom_target
    sequence = _validate_sequence(list(req.sequence), custom_target)
    load_kernels(include_asteroids=any(is_asteroid_body_name(body) for body in sequence))

    trajectory_model = req.trajectory_model.strip().lower()
    if trajectory_model not in {"mgadsm", "mga"}:
        raise ValueError("trajectory_model must be one of: mgadsm, mga")

    launch_window = list(req.launch_window)
    if len(launch_window) != 2:
        raise ValueError("launch_window must have exactly 2 elements [start, end]")
    t0_bounds = [float(epoch_to_et(launch_window[0])), float(epoch_to_et(launch_window[1]))]

    mission_mode = req.mission_mode.strip()
    if mission_mode == "asteroid_target" and not is_asteroid_body_name(sequence[-1]):
        raise ValueError("asteroid_target mode requires the final body in the sequence to be an asteroid")
    if sequence[-1] == "custom_target" and custom_target is None:
        raise ValueError("sequence ends at custom_target but no custom_target payload was provided")

    bounds = _extract_decision_bounds(req, sequence, trajectory_model)
    constraints = _extract_constraints(req)
    algo = _extract_algorithm_params(req)

    total_tof = constraints["total_tof_bounds_days"]
    horizon_s = (
        float(total_tof[1]) * 86400.0
        if total_tof is not None
        else float(bounds["tof_bounds_days"][1]) * 86400.0 * (len(sequence) - 1)
    )
    tables = _build_ephemeris_tables(sequence, t0_bounds[0], t0_bounds[1], horizon_s)

    result = native.solve_mga(
        sequence=sequence,
        ephemeris_tables=tables,
        t0_bounds=t0_bounds,
        trajectory_model=trajectory_model,
        mission_mode=mission_mode,
        departure_altitude_km=req.departure_altitude_km,
        arrival_altitude_km=req.arrival_altitude_km,
        arrival_eccentricity=req.arrival_eccentricity,
        max_revolutions=req.max_revolutions,
        allow_short_way=req.allow_short_way,
        allow_long_way=req.allow_long_way,
        allow_right_branch=req.allow_right_branch,
        allow_left_branch=req.allow_left_branch,
        max_family_combinations=req.max_family_combinations,
        custom_target=_plain_mapping(custom_target) if custom_target is not None else None,
        mu_central=MU_SUN,
        **bounds,
        **constraints,
        **algo,
    )
    return _add_solution_utc_fields(result)


def propagate_mga_solution(req: MGAPropagateRequest) -> dict[str, Any]:
    """Replay the optimized patched-conic event chain as heliocentric two-body arcs."""
    native = NativeBackend.get()
    sequence = _validate_sequence(list(req.sequence))
    load_kernels(include_asteroids=any(is_asteroid_body_name(body) for body in sequence))

    launch_epoch_et = float(req.launch_epoch_et)
    departure_state = [float(v) for v in req.departure_state]
    legs = [_plain_mapping(leg) for leg in list(req.legs)]
    samples_per_leg = max(req.samples_per_leg, 20)

    if len(departure_state) != 6 or len(legs) != len(sequence) - 1:
        raise ValueError("Invalid mgadsm propagation payload")

    raw = native.propagate_mga(
        sequence=sequence,
        launch_epoch_et=launch_epoch_et,
        departure_state=departure_state,
        legs=legs,
        samples_per_leg=samples_per_leg,
        mu_central=MU_SUN,
    )

    raw_times = [float(t) for t in raw["times"]]
    total_tof_days = float(req.total_tof_days)
    render_bodies = list(
        dict.fromkeys(["sun"] + [body for body in sequence if body != "custom_target"])
    )
    from leibniz.ephemeris import get_body_positions_at_times
    ephem = get_body_positions_at_times(render_bodies, launch_epoch_et, raw_times)
    body_ephemeris = {
        name: data["positions"]
        for name, data in ephem["bodies"].items()
    }

    launch_epoch_utc = req.launch_epoch_utc or _utc_or_et(launch_epoch_et)
    return {
        "times": raw_times,
        "states": raw["states"],
        "body_ephemeris": body_ephemeris,
        "sequence": sequence,
        "launch_epoch_utc": launch_epoch_utc,
        "total_tof_days": total_tof_days,
    }
