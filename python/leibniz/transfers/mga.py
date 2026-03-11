"""GTOP-style MGADSM orchestration and rendering helpers."""

from __future__ import annotations

from typing import Any

import numpy as np

from leibniz.astro import (
    BODY_CATALOG,
    epoch_to_et,
    et_to_utc,
    get_body_positions,
    get_body_state,
    load_kernels,
)
from leibniz.astro.asteroids import ASTEROID_BODY_CATALOG, is_asteroid_body_name
from leibniz.dynamics.native_gateway import integrate_native, solve_mga_global

MU_SUN = BODY_CATALOG["sun"].mu


def _field(obj: Any, name: str, default: Any = None) -> Any:
    if isinstance(obj, dict):
        return obj.get(name, default)
    return getattr(obj, name, default)


def _utc_or_et(et: float) -> str:
    try:
        return et_to_utc(float(et))
    except Exception:
        return str(et)


def _state_list(values: Any) -> list[float]:
    arr = np.asarray(values, dtype=np.float64).reshape(-1)
    return [float(v) for v in arr.tolist()]


def _vector_list(values: Any) -> list[float]:
    arr = np.asarray(values, dtype=np.float64).reshape(-1)
    return [float(v) for v in arr[:3].tolist()]


def _vector_norm(values: Any) -> float:
    return float(np.linalg.norm(np.asarray(values, dtype=np.float64)))


def _body_entry(body_id: str):
    key = str(body_id).strip().lower()
    entry = BODY_CATALOG.get(key)
    if entry is not None:
        return entry
    entry = ASTEROID_BODY_CATALOG.get(key)
    if entry is not None:
        return entry
    raise ValueError(f"Unknown body: {body_id}")


def _validate_sequence(sequence: list[str]) -> list[str]:
    normalized = [str(body).strip().lower() for body in sequence]
    if len(normalized) < 2:
        raise ValueError("sequence must have at least 2 bodies")
    for body_id in normalized:
        _body_entry(body_id)
    return normalized


def enumerate_mga_sequences(req: Any) -> dict[str, Any]:
    """Enumerate candidate flyby body sequences."""
    departure = str(_field(req, "departure_body", "earth")).strip().lower()
    arrival = str(_field(req, "arrival_body", "jupiter")).strip().lower()
    candidates = [s.strip().lower() for s in _field(req, "flyby_candidates", ["venus", "earth", "mars"])]
    max_flybys = int(_field(req, "max_flybys", 2))
    allow_resonant = bool(_field(req, "allow_resonant", False))

    sequences: list[list[str]] = [[departure, arrival]]
    _enumerate_recursive(departure, arrival, candidates, [], max_flybys, allow_resonant, sequences)

    return {
        "departure_body": departure,
        "arrival_body": arrival,
        "flyby_candidates": candidates,
        "max_flybys": max_flybys,
        "allow_resonant": allow_resonant,
        "sequences": sequences,
        "count": len(sequences),
    }


def _enumerate_recursive(
    departure: str,
    arrival: str,
    candidates: list[str],
    current: list[str],
    remaining: int,
    allow_resonant: bool,
    results: list[list[str]],
) -> None:
    if remaining <= 0:
        return
    for candidate in candidates:
        if not allow_resonant and current and current[-1] == candidate:
            continue
        if not allow_resonant and not current and candidate == departure:
            continue
        if candidate == arrival:
            continue
        current.append(candidate)
        results.append([departure] + list(current) + [arrival])
        if remaining > 1:
            _enumerate_recursive(
                departure,
                arrival,
                candidates,
                current,
                remaining - 1,
                allow_resonant,
                results,
            )
        current.pop()


def optimize_mga_sequence(req: Any) -> dict[str, Any]:
    """Global patched-conic MGADSM optimization using the native Rust solver."""
    sequence = _validate_sequence(list(_field(req, "sequence", [])))
    load_kernels(include_asteroids=any(is_asteroid_body_name(body) for body in sequence))

    launch_window = list(_field(req, "launch_window", []))
    if len(launch_window) != 2:
        raise ValueError("launch_window must have exactly 2 elements [start, end]")
    t0_lo = float(epoch_to_et(launch_window[0]))
    t0_hi = float(epoch_to_et(launch_window[1]))

    launch_vinf_bounds = list(_field(req, "launch_vinf_bounds_kms", []))
    if len(launch_vinf_bounds) != 2:
        raise ValueError("launch_vinf_bounds_kms must have 2 elements [min, max]")
    launch_vinf_lo = float(launch_vinf_bounds[0])
    launch_vinf_hi = float(launch_vinf_bounds[1])

    tof_bounds_days = list(_field(req, "tof_bounds_days", []))
    if len(tof_bounds_days) != 2:
        raise ValueError("tof_bounds_days must have 2 elements [min, max]")
    tof_lo_s = float(tof_bounds_days[0]) * 86400.0
    tof_hi_s = float(tof_bounds_days[1]) * 86400.0

    mission_mode = str(_field(req, "mission_mode", "total_dv_orbit_insertion")).strip()
    if mission_mode == "asteroid_target" and not is_asteroid_body_name(sequence[-1]):
        raise ValueError("asteroid_target mode requires the final body in the sequence to be an asteroid")
    departure_altitude_km = float(_field(req, "departure_altitude_km", 200.0))
    arrival_altitude_km = float(_field(req, "arrival_altitude_km", 300.0))
    arrival_eccentricity = float(_field(req, "arrival_eccentricity", 0.0))
    max_c3 = _field(req, "max_c3", None)
    max_c3 = float(max_c3) if max_c3 is not None else None
    max_arrival_vinf = _field(req, "max_arrival_vinf", None)
    max_arrival_vinf = float(max_arrival_vinf) if max_arrival_vinf is not None else None
    max_total_tof_days = _field(req, "max_total_tof_days", None)
    total_tof_bounds = (
        [0.0, float(max_total_tof_days) * 86400.0]
        if max_total_tof_days is not None
        else None
    )

    max_revolutions = int(_field(req, "max_revolutions", 0))
    allow_short_way = bool(_field(req, "allow_short_way", True))
    allow_long_way = bool(_field(req, "allow_long_way", False))
    allow_right_branch = bool(_field(req, "allow_right_branch", True))
    allow_left_branch = bool(_field(req, "allow_left_branch", True))
    max_family_combinations = int(_field(req, "max_family_combinations", 256))
    population_size = int(_field(req, "population_size", 0))
    generations = int(_field(req, "generations", 500))

    horizon_s = total_tof_bounds[1] if total_tof_bounds is not None else tof_hi_s * (len(sequence) - 1)
    return _optimize_mga(
        sequence=sequence,
        t0_lo=t0_lo,
        t0_hi=t0_hi,
        launch_vinf_lo=launch_vinf_lo,
        launch_vinf_hi=launch_vinf_hi,
        tof_lo_s=tof_lo_s,
        tof_hi_s=tof_hi_s,
        horizon_s=horizon_s,
        mission_mode=mission_mode,
        departure_altitude_km=departure_altitude_km,
        arrival_altitude_km=arrival_altitude_km,
        arrival_eccentricity=arrival_eccentricity,
        max_c3=max_c3,
        max_arrival_vinf=max_arrival_vinf,
        total_tof_bounds=total_tof_bounds,
        max_revolutions=max_revolutions,
        allow_short_way=allow_short_way,
        allow_long_way=allow_long_way,
        allow_right_branch=allow_right_branch,
        allow_left_branch=allow_left_branch,
        max_family_combinations=max_family_combinations,
        population_size=population_size,
        generations=generations,
    )


def _build_ephemeris_tables(
    sequence: list[str],
    t0_lo: float,
    t0_hi: float,
    mission_horizon_s: float,
) -> tuple[list[dict[str, Any]], list[int]]:
    """Pre-fetch ephemeris tables for the native patched-conic optimizer."""
    unique_bodies: list[str] = []
    body_index_map: dict[str, int] = {}
    for body_id in sequence:
        key = body_id.strip().lower()
        if key not in body_index_map:
            body_index_map[key] = len(unique_bodies)
            unique_bodies.append(key)

    body_indices = [body_index_map[body_id.strip().lower()] for body_id in sequence]
    t_start = t0_lo - 86400.0
    t_end = t0_hi + mission_horizon_s + 86400.0
    n_samples = max(int((t_end - t_start) / 86400.0), 50)
    sample_times = np.linspace(t_start, t_end, n_samples, dtype=np.float64)

    tables: list[dict[str, Any]] = []
    for body_id in unique_bodies:
        body = _body_entry(body_id)
        positions: list[float] = []
        velocities: list[float] = []
        for et in sample_times:
            state = get_body_state(body_id, float(et))
            positions.extend(float(v) for v in state[:3])
            velocities.extend(float(v) for v in state[3:])
        tables.append({
            "body_id": body_id,
            "mu": body.mu,
            "radius_km": body.radius_km,
            "min_flyby_altitude_km": getattr(body, "min_flyby_altitude_km", 200.0),
            "times_et": sample_times.tolist(),
            "positions": positions,
            "velocities": velocities,
        })
    return tables, body_indices


def _optimize_mga(
    *,
    sequence: list[str],
    t0_lo: float,
    t0_hi: float,
    launch_vinf_lo: float,
    launch_vinf_hi: float,
    tof_lo_s: float,
    tof_hi_s: float,
    horizon_s: float,
    mission_mode: str,
    departure_altitude_km: float,
    arrival_altitude_km: float,
    arrival_eccentricity: float,
    max_c3: float | None,
    max_arrival_vinf: float | None,
    total_tof_bounds: list[float] | None,
    max_revolutions: int,
    allow_short_way: bool,
    allow_long_way: bool,
    allow_right_branch: bool,
    allow_left_branch: bool,
    max_family_combinations: int,
    population_size: int,
    generations: int,
) -> dict[str, Any]:
    tables, body_indices = _build_ephemeris_tables(sequence, t0_lo, t0_hi, horizon_s)
    raw = solve_mga_global(
        body_indices=body_indices,
        ephemeris_tables=tables,
        t0_bounds=[t0_lo, t0_hi],
        launch_vinf_bounds=[launch_vinf_lo, launch_vinf_hi],
        tof_bounds=[tof_lo_s, tof_hi_s],
        total_tof_bounds=total_tof_bounds,
        mission_mode=mission_mode,
        departure_altitude_km=departure_altitude_km,
        arrival_altitude_km=arrival_altitude_km,
        arrival_eccentricity=arrival_eccentricity,
        max_c3=max_c3,
        max_arrival_vinf=max_arrival_vinf,
        max_revolutions=max_revolutions,
        allow_short_way=allow_short_way,
        allow_long_way=allow_long_way,
        allow_right_branch=allow_right_branch,
        allow_left_branch=allow_left_branch,
        max_family_combinations=max_family_combinations,
        mu_central=MU_SUN,
        population_size=population_size,
        generations=generations,
        sqp_refinement_count=5,
        seed=42,
    )

    raw_solutions = list(raw.get("solutions", []))
    solutions = [
        _decorate_solution(solution, sequence)
        for solution in raw_solutions
        if solution.get("feasible", False)
    ]
    solutions.sort(key=lambda solution: float(solution.get("total_dv", float("inf"))))
    mission_mode_out = mission_mode
    if solutions:
        mission_mode_out = str(solutions[0].get("mission_mode", mission_mode))

    return {
        "sequence": sequence,
        "mission_mode": mission_mode_out,
        "solutions": solutions[:20],
        "best_dv": solutions[0]["total_dv"] if solutions else float("inf"),
        "f_evals": int(raw.get("f_evals", 0)),
        "family_assignments_considered": int(raw.get("family_assignments_considered", 0)),
        "converged": bool(raw.get("converged", False)) and len(solutions) > 0,
    }


def _decorate_solution(raw_solution: dict[str, Any], sequence: list[str]) -> dict[str, Any]:
    seq_keys = [body.strip().lower() for body in sequence]
    t0_et = float(raw_solution["t0"])
    encounter_epochs = [float(et) for et in raw_solution.get("encounter_epochs", [])]
    tof_days = [
        (encounter_epochs[idx + 1] - encounter_epochs[idx]) / 86400.0
        for idx in range(max(len(encounter_epochs) - 1, 0))
    ]

    decision = raw_solution.get("decision", {})
    legs_out = []
    for idx, leg in enumerate(raw_solution.get("legs", [])):
        dep_body = seq_keys[idx] if idx < len(seq_keys) else ""
        arr_body = seq_keys[idx + 1] if idx + 1 < len(seq_keys) else ""
        dep_epoch_et = float(leg.get("departure_epoch", encounter_epochs[idx] if idx < len(encounter_epochs) else t0_et))
        arr_epoch_et = float(leg.get("arrival_epoch", encounter_epochs[idx + 1] if idx + 1 < len(encounter_epochs) else dep_epoch_et))
        dsm_epoch_et = float(leg.get("dsm_epoch", dep_epoch_et))
        v_inf_dep = _vector_list(leg.get("v_inf_dep", [0.0, 0.0, 0.0]))
        v_inf_arr = _vector_list(leg.get("v_inf_arr", [0.0, 0.0, 0.0]))
        dsm_delta_v = _vector_list(leg.get("dsm_delta_v", [0.0, 0.0, 0.0]))
        legs_out.append({
            "departure_body": dep_body,
            "arrival_body": arr_body,
            "departure_epoch_et": dep_epoch_et,
            "departure_epoch_utc": _utc_or_et(dep_epoch_et),
            "arrival_epoch_et": arr_epoch_et,
            "arrival_epoch_utc": _utc_or_et(arr_epoch_et),
            "dsm_epoch_et": dsm_epoch_et,
            "dsm_epoch_utc": _utc_or_et(dsm_epoch_et),
            "tof_days": float(leg.get("tof_seconds", 0.0)) / 86400.0,
            "alpha": float(leg.get("alpha", 0.0)),
            "revolutions": int(leg.get("revolutions", 0)),
            "path": str(leg.get("path", "short")),
            "branch": str(leg.get("branch", "right")),
            "departure_state": _state_list(leg.get("departure_state", [0.0] * 6)),
            "dsm_state_pre": _state_list(leg.get("dsm_state_pre", [0.0] * 6)),
            "dsm_state_post": _state_list(leg.get("dsm_state_post", [0.0] * 6)),
            "arrival_state": _state_list(leg.get("arrival_state", [0.0] * 6)),
            "v_inf_dep": v_inf_dep,
            "v_inf_arr": v_inf_arr,
            "v_inf_dep_mag": _vector_norm(v_inf_dep),
            "v_inf_arr_mag": _vector_norm(v_inf_arr),
            "dsm_delta_v": dsm_delta_v,
            "dsm_dv": float(leg.get("dsm_dv_mag", 0.0)),
        })

    flybys_out = []
    for idx, flyby in enumerate(raw_solution.get("flybys", [])):
        body = seq_keys[idx + 1] if idx + 1 < len(seq_keys) else ""
        body_info = BODY_CATALOG.get(body) or ASTEROID_BODY_CATALOG.get(body)
        periapsis_radius = float(flyby.get("periapsis_radius", 0.0))
        v_inf_in = _vector_list(flyby.get("v_inf_in", [0.0, 0.0, 0.0]))
        v_inf_out = _vector_list(flyby.get("v_inf_out", [0.0, 0.0, 0.0]))
        flybys_out.append({
            "body": body,
            "epoch_et": float(flyby.get("epoch", 0.0)),
            "epoch_utc": _utc_or_et(float(flyby.get("epoch", 0.0))),
            "body_state": _state_list(flyby.get("body_state", [0.0] * 6)),
            "v_inf_in": v_inf_in,
            "v_inf_out": v_inf_out,
            "v_inf_in_mag": _vector_norm(v_inf_in),
            "v_inf_out_mag": _vector_norm(v_inf_out),
            "periapsis_radius_km": periapsis_radius,
            "periapsis_altitude_km": (
                periapsis_radius - float(body_info.radius_km)
                if body_info is not None
                else periapsis_radius
            ),
            "gamma_rad": float(flyby.get("gamma", 0.0)),
            "turning_angle_rad": float(flyby.get("turning_angle", 0.0)),
            "turning_angle_deg": np.degrees(float(flyby.get("turning_angle", 0.0))).item(),
            "eccentricity": float(flyby.get("eccentricity", 0.0)),
            "semi_major_axis_km": float(flyby.get("semi_major_axis", 0.0)),
            "impact_parameter_km": float(flyby.get("impact_parameter", 0.0)),
        })

    return {
        "mission_mode": str(raw_solution.get("mission_mode", "total_dv_orbit_insertion")),
        "total_dv": float(raw_solution.get("total_dv", float("inf"))),
        "onboard_dv": float(raw_solution.get("onboard_dv", float("inf"))),
        "departure_dv": float(raw_solution.get("departure_dv", float("inf"))),
        "arrival_dv": float(raw_solution.get("arrival_dv", float("inf"))),
        "total_dsm_dv": float(raw_solution.get("total_dsm_dv", float("inf"))),
        "launch_vinf": float(raw_solution.get("launch_vinf", 0.0)),
        "c3_departure": float(raw_solution.get("c3_departure", float("inf"))),
        "v_inf_arrival": float(raw_solution.get("v_inf_arrival", float("inf"))),
        "launch_epoch_et": t0_et,
        "launch_epoch_utc": _utc_or_et(t0_et),
        "tof_days": tof_days,
        "total_tof_days": sum(tof_days),
        "decision": {
            "launch_vinf": float(decision.get("launch_vinf", 0.0)),
            "launch_dir_u": float(decision.get("launch_dir_u", 0.0)),
            "launch_dir_v": float(decision.get("launch_dir_v", 0.0)),
            "tof_days": [float(v) / 86400.0 for v in decision.get("tof", [])],
            "alpha": [float(v) for v in decision.get("alpha", [])],
            "periapsis_radius_km": [float(v) for v in decision.get("rp", [])],
            "gamma_rad": [float(v) for v in decision.get("gamma", [])],
        },
        "legs": legs_out,
        "flybys": flybys_out,
        "departure_state": _state_list(raw_solution.get("departure_state", [0.0] * 6)),
        "arrival_state": _state_list(raw_solution.get("arrival_state", [0.0] * 6)),
    }


def propagate_mga_solution(req: Any) -> dict[str, Any]:
    """Replay the optimized patched-conic event chain as heliocentric two-body arcs."""
    load_kernels()

    sequence = _validate_sequence(list(_field(req, "sequence", [])))
    launch_epoch_et = float(_field(req, "launch_epoch_et"))
    departure_state = np.asarray(_field(req, "departure_state", []), dtype=np.float64)
    legs = list(_field(req, "legs", []))
    samples_per_leg = max(int(_field(req, "samples_per_leg", 300)), 20)

    n_legs = len(sequence) - 1
    if departure_state.size != 6 or len(legs) != n_legs:
        raise ValueError("Invalid MGADSM propagation payload")

    all_times: list[float] = []
    all_states: list[list[float]] = []

    for idx, leg in enumerate(legs):
        leg_departure_state = np.asarray(_field(leg, "departure_state", departure_state), dtype=np.float64)
        dsm_state_post = np.asarray(_field(leg, "dsm_state_post", []), dtype=np.float64)
        departure_epoch_et = float(_field(leg, "departure_epoch_et", _field(leg, "departure_epoch", launch_epoch_et)))
        arrival_epoch_et = float(_field(leg, "arrival_epoch_et", _field(leg, "arrival_epoch", departure_epoch_et)))
        dsm_epoch_et = float(_field(leg, "dsm_epoch_et", _field(leg, "dsm_epoch", departure_epoch_et)))
        if leg_departure_state.size != 6 or dsm_state_post.size != 6:
            raise ValueError("Each leg must include departure_state and dsm_state_post")

        pre_dt = max(dsm_epoch_et - departure_epoch_et, 0.0)
        post_dt = max(arrival_epoch_et - dsm_epoch_et, 0.0)
        total_dt = max(arrival_epoch_et - departure_epoch_et, 0.0)
        pre_samples = max(2, int(round(samples_per_leg * (pre_dt / total_dt))) if total_dt > 0 else 2)
        post_samples = max(2, samples_per_leg - pre_samples + 1)

        for state0, dt, segment_start_et, n_samples in (
            (leg_departure_state, pre_dt, departure_epoch_et, pre_samples),
            (dsm_state_post, post_dt, dsm_epoch_et, post_samples),
        ):
            if dt <= 0.0:
                continue
            t_eval = np.linspace(0.0, dt, n_samples, dtype=np.float64)
            raw = integrate_native(
                "two_body",
                {"mu": MU_SUN},
                state0,
                t_eval,
                method="dop853",
                rtol=1e-10,
                atol=1e-10,
                max_step=1e300,
                min_step=1e-12,
                max_steps=1_000_000,
                order=8,
            )
            times_arr, states_arr = raw[0], raw[1]
            for sample_idx, t_local in enumerate(times_arr):
                absolute_offset = float(segment_start_et - launch_epoch_et + t_local)
                if all_times and sample_idx == 0 and abs(absolute_offset - all_times[-1]) < 1.0e-9:
                    continue
                all_times.append(absolute_offset)
                all_states.append([float(v) for v in states_arr[sample_idx]])

    total_tof_days = float(_field(req, "total_tof_days", 0.0))
    total_tof_s = total_tof_days * 86400.0
    render_bodies = list(dict.fromkeys(["sun"] + sequence))
    ephem = get_body_positions(render_bodies, launch_epoch_et, 0.0, total_tof_s, len(all_times))
    body_ephemeris = {
        body_name: data["positions"]
        for body_name, data in ephem["bodies"].items()
    }

    launch_epoch_utc = str(_field(req, "launch_epoch_utc", "")) or _utc_or_et(launch_epoch_et)
    return {
        "times": all_times,
        "states": all_states,
        "body_ephemeris": body_ephemeris,
        "sequence": sequence,
        "launch_epoch_utc": launch_epoch_utc,
        "total_tof_days": total_tof_days,
    }
