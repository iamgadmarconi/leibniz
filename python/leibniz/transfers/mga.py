"""GTOP-style MGA and MGADSM orchestration helpers."""

from __future__ import annotations

from typing import Any

import numpy as np

from leibniz.astro import (
    BODY_CATALOG,
    epoch_to_et,
    et_to_utc,
    get_body_state,
    load_kernels,
)
from leibniz.astro.asteroids import ASTEROID_BODY_CATALOG, is_asteroid_body_name
from leibniz.native import NativeBackend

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
    entry = BODY_CATALOG.get(key)
    if entry is not None:
        return entry
    entry = ASTEROID_BODY_CATALOG.get(key)
    if entry is not None:
        return entry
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


def _ephemeris_sample_count(start_et: float, end_et: float) -> int:
    duration_s = max(float(end_et) - float(start_et), 0.0)
    samples_per_day = 1.0
    n_samples = int(np.ceil(duration_s / 86400.0 * samples_per_day)) + 1
    return max(256, min(n_samples, 8192))


def _build_ephemeris_tables(
    sequence: list[str],
    t0_lo: float,
    t0_hi: float,
    mission_horizon_s: float,
) -> list[dict[str, Any]]:
    unique_bodies = list(dict.fromkeys(sequence))
    start_et = float(t0_lo)
    end_et = max(float(t0_hi), start_et) + max(float(mission_horizon_s), 0.0)
    sample_times = np.linspace(
        start_et,
        end_et,
        num=_ephemeris_sample_count(start_et, end_et),
        dtype=np.float64,
    ).tolist()
    tables: list[dict[str, Any]] = []
    for body_id in unique_bodies:
        body = _body_entry(body_id)
        table = {
            "body_id": body_id,
            "mu": body.mu,
            "radius_km": body.radius_km,
            "min_flyby_altitude_km": getattr(body, "min_flyby_altitude_km", 200.0),
        }
        if body_id != "custom_target":
            positions: list[float] = []
            velocities: list[float] = []
            for epoch_et in sample_times:
                state = get_body_state(body_id, float(epoch_et))
                positions.extend(float(value) for value in state[:3])
                velocities.extend(float(value) for value in state[3:])
            table["times_et"] = sample_times
            table["positions"] = positions
            table["velocities"] = velocities
        tables.append(table)
    return tables


def _sample_body_positions_at_offsets(
    body_names: list[str],
    epoch_et: float,
    sample_offsets: list[float],
) -> dict[str, list[list[float]]]:
    offsets = [float(offset) for offset in sample_offsets]
    positions_by_body: dict[str, list[list[float]]] = {}
    for body_name in body_names:
        if body_name == "sun":
            positions_by_body[body_name] = [[0.0, 0.0, 0.0] for _ in offsets]
            continue
        positions_by_body[body_name] = [
            get_body_state(body_name, float(epoch_et) + offset)[:3] for offset in offsets
        ]
    return positions_by_body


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


def enumerate_mgadsm_sequences(req: Any) -> dict[str, Any]:
    """Enumerate candidate flyby body sequences."""
    native = NativeBackend.get()
    departure = str(getattr(req, "departure_body", "earth")).strip().lower()
    arrival = str(getattr(req, "arrival_body", "jupiter")).strip().lower()
    candidates = [str(body).strip().lower() for body in getattr(req, "flyby_candidates", ["venus", "earth", "mars"])]
    _body_entry(departure)
    _body_entry(arrival)
    for candidate in candidates:
        _body_entry(candidate)
    return native.enumerate_mga_sequences_native(
        departure_body=departure,
        arrival_body=arrival,
        flyby_candidates=candidates,
        max_flybys=int(getattr(req, "max_flybys", 2)),
        allow_resonant=bool(getattr(req, "allow_resonant", False)),
    )


def optimize_mgadsm_sequence(req: Any) -> dict[str, Any]:
    """Global patched-conic MGA/MGADSM optimization using the native Rust solver."""
    native = NativeBackend.get()
    custom_target = getattr(req, "custom_target", None)
    sequence = _validate_sequence(list(getattr(req, "sequence", [])), custom_target)
    load_kernels(include_asteroids=any(is_asteroid_body_name(body) for body in sequence))
    trajectory_model = str(getattr(req, "trajectory_model", "mgadsm")).strip().lower()
    if trajectory_model not in {"mgadsm", "mga"}:
        raise ValueError("trajectory_model must be one of: mgadsm, mga")

    launch_window = list(getattr(req, "launch_window", []))
    if len(launch_window) != 2:
        raise ValueError("launch_window must have exactly 2 elements [start, end]")
    t0_bounds = [float(epoch_to_et(launch_window[0])), float(epoch_to_et(launch_window[1]))]

    decision_bounds = getattr(req, "decision_bounds", None)
    launch_vinf_bounds = getattr(decision_bounds, "launch_vinf_bounds_kms", None) if decision_bounds else None
    if launch_vinf_bounds is None:
        launch_vinf_bounds = getattr(req, "launch_vinf_bounds_kms", None)
    if launch_vinf_bounds is None and trajectory_model == "mga":
        launch_vinf_bounds = [0.0, 20.0]
    launch_vinf_bounds = _normalize_bound_pair(launch_vinf_bounds, "launch_vinf_bounds_kms")

    launch_dir_u_bounds = _normalize_bound_pair(
        getattr(decision_bounds, "launch_dir_u_bounds", [0.0, 1.0]) if decision_bounds else [0.0, 1.0],
        "launch_dir_u_bounds",
    )
    launch_dir_v_bounds = _normalize_bound_pair(
        getattr(decision_bounds, "launch_dir_v_bounds", [0.0, 1.0]) if decision_bounds else [0.0, 1.0],
        "launch_dir_v_bounds",
    )
    tof_bounds_per_leg_days = _normalize_bound_matrix(
        getattr(decision_bounds, "tof_bounds_days_per_leg", None) if decision_bounds else None,
        len(sequence) - 1,
        "tof_bounds_days_per_leg",
    )
    tof_bounds_days_raw = getattr(req, "tof_bounds_days", None)
    if tof_bounds_days_raw is None and tof_bounds_per_leg_days is not None:
        tof_bounds_days = [
            min(bound[0] for bound in tof_bounds_per_leg_days),
            max(bound[1] for bound in tof_bounds_per_leg_days),
        ]
    else:
        tof_bounds_days = _normalize_bound_pair(tof_bounds_days_raw, "tof_bounds_days")
    alpha_bounds_per_leg = _normalize_bound_matrix(
        getattr(decision_bounds, "alpha_bounds_per_leg", None) if decision_bounds else None,
        len(sequence) - 1,
        "alpha_bounds_per_leg",
    )
    periapsis_radius_bounds_km_per_flyby = _normalize_bound_matrix(
        getattr(decision_bounds, "periapsis_radius_bounds_km_per_flyby", None) if decision_bounds else None,
        len(sequence) - 2,
        "periapsis_radius_bounds_km_per_flyby",
    )
    gamma_bounds_rad_per_flyby = _normalize_bound_matrix(
        getattr(decision_bounds, "gamma_bounds_rad_per_flyby", None) if decision_bounds else None,
        len(sequence) - 2,
        "gamma_bounds_rad_per_flyby",
    )

    mission_mode = str(getattr(req, "mission_mode", "total_dv_orbit_insertion")).strip()
    if mission_mode == "asteroid_target" and not is_asteroid_body_name(sequence[-1]):
        raise ValueError("asteroid_target mode requires the final body in the sequence to be an asteroid")
    if sequence[-1] == "custom_target" and custom_target is None:
        raise ValueError("sequence ends at custom_target but no custom_target payload was provided")

    constraints = getattr(req, "constraints", None)
    max_c3 = getattr(constraints, "max_c3", getattr(req, "max_c3", None)) if constraints else getattr(req, "max_c3", None)
    max_c3 = float(max_c3) if max_c3 is not None else None
    max_arrival_vinf = getattr(constraints, "max_arrival_vinf", getattr(req, "max_arrival_vinf", None)) if constraints else getattr(req, "max_arrival_vinf", None)
    max_arrival_vinf = float(max_arrival_vinf) if max_arrival_vinf is not None else None
    total_tof_days_raw = getattr(constraints, "total_tof_days", None) if constraints else None
    if total_tof_days_raw is not None:
        total_tof_bounds_days = _normalize_bound_pair(
            total_tof_days_raw,
            "constraints.total_tof_days",
        )
    else:
        max_total_tof_days = getattr(req, "max_total_tof_days", None)
        total_tof_bounds_days = [0.0, float(max_total_tof_days)] if max_total_tof_days is not None else None

    algorithm = getattr(req, "algorithm", None)
    algorithm_name = str(getattr(algorithm, "name", "jde_sqp")).strip() if algorithm else "jde_sqp"
    population_size = int(getattr(algorithm, "population_size", getattr(req, "population_size", 0))) if algorithm else int(getattr(req, "population_size", 0))
    generations = int(getattr(algorithm, "generations", getattr(req, "generations", 500))) if algorithm else int(getattr(req, "generations", 500))
    enable_sqp_refinement = bool(getattr(algorithm, "enable_sqp_refinement", False)) if algorithm else False
    sqp_refinement_count = int(getattr(algorithm, "sqp_refinement_count", 5)) if algorithm else 5
    sqp_max_iterations = int(getattr(algorithm, "sqp_max_iterations", 150)) if algorithm else 150
    sqp_finite_diff_step = float(getattr(algorithm, "sqp_finite_diff_step", 1.0e-5)) if algorithm else 1.0e-5
    mbh_stop = int(getattr(algorithm, "mbh_stop", 5)) if algorithm else 5
    mbh_perturb = float(getattr(algorithm, "mbh_perturb", 0.01)) if algorithm else 0.01
    seed = int(getattr(algorithm, "seed", 42)) if algorithm else 42

    horizon_s = (
        float(total_tof_bounds_days[1]) * 86400.0
        if total_tof_bounds_days is not None
        else float(tof_bounds_days[1]) * 86400.0 * (len(sequence) - 1)
    )
    tables = _build_ephemeris_tables(sequence, t0_bounds[0], t0_bounds[1], horizon_s)
    result = native.solve_mga(
        sequence=sequence,
        ephemeris_tables=tables,
        t0_bounds=t0_bounds,
        launch_vinf_bounds=launch_vinf_bounds,
        tof_bounds_days=tof_bounds_days,
        launch_dir_u_bounds=launch_dir_u_bounds,
        launch_dir_v_bounds=launch_dir_v_bounds,
        tof_bounds_per_leg_days=tof_bounds_per_leg_days,
        alpha_bounds_per_leg=alpha_bounds_per_leg,
        rp_bounds_per_flyby=periapsis_radius_bounds_km_per_flyby,
        gamma_bounds_per_flyby=gamma_bounds_rad_per_flyby,
        total_tof_bounds_days=total_tof_bounds_days,
        trajectory_model=trajectory_model,
        mission_mode=mission_mode,
        departure_altitude_km=float(getattr(req, "departure_altitude_km", 200.0)),
        arrival_altitude_km=float(getattr(req, "arrival_altitude_km", 300.0)),
        arrival_eccentricity=float(getattr(req, "arrival_eccentricity", 0.0)),
        max_c3=max_c3,
        max_arrival_vinf=max_arrival_vinf,
        max_revolutions=int(getattr(req, "max_revolutions", 0)),
        allow_short_way=bool(getattr(req, "allow_short_way", True)),
        allow_long_way=bool(getattr(req, "allow_long_way", False)),
        allow_right_branch=bool(getattr(req, "allow_right_branch", True)),
        allow_left_branch=bool(getattr(req, "allow_left_branch", True)),
        max_family_combinations=int(getattr(req, "max_family_combinations", 256)),
        algorithm=algorithm_name,
        custom_target=_plain_mapping(custom_target) if custom_target is not None else None,
        mu_central=MU_SUN,
        population_size=population_size,
        generations=generations,
        enable_sqp_refinement=enable_sqp_refinement,
        sqp_refinement_count=sqp_refinement_count,
        sqp_max_iterations=sqp_max_iterations,
        sqp_finite_diff_step=sqp_finite_diff_step,
        mbh_stop=mbh_stop,
        mbh_perturb=mbh_perturb,
        seed=seed,
    )
    return _add_solution_utc_fields(result)


def optimize_mga_sequence(req: Any) -> dict[str, Any]:
    """Compatibility wrapper for model-selectable MGA optimization."""
    return optimize_mgadsm_sequence(req)


def propagate_mga_solution(req: Any) -> dict[str, Any]:
    """Replay the optimized patched-conic event chain as heliocentric two-body arcs."""
    native = NativeBackend.get()
    custom_target = getattr(req, "custom_target", None)
    sequence = _validate_sequence(list(getattr(req, "sequence", [])), custom_target)
    load_kernels(include_asteroids=any(is_asteroid_body_name(body) for body in sequence))

    launch_epoch_et = float(req.launch_epoch_et)
    departure_state = [float(v) for v in getattr(req, "departure_state", [])]
    legs = [_plain_mapping(leg) for leg in list(getattr(req, "legs", []))]
    samples_per_leg = max(int(getattr(req, "samples_per_leg", 300)), 20)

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
    total_tof_days = float(getattr(req, "total_tof_days", 0.0))
    render_bodies = list(
        dict.fromkeys(["sun"] + [body for body in sequence if body != "custom_target"])
    )
    body_ephemeris = _sample_body_positions_at_offsets(
        render_bodies,
        launch_epoch_et,
        raw_times,
    )

    launch_epoch_utc = str(getattr(req, "launch_epoch_utc", "")) or _utc_or_et(launch_epoch_et)
    return {
        "times": raw_times,
        "states": raw["states"],
        "body_ephemeris": body_ephemeris,
        "sequence": sequence,
        "launch_epoch_utc": launch_epoch_utc,
        "total_tof_days": total_tof_days,
    }
