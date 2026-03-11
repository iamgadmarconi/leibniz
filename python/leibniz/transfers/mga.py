"""MGA/MGADSM trajectory evaluation and optimization service.

All optimization uses the Rust DE+SQP pipeline via PyO3.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from leibniz.astro import BODY_CATALOG, epoch_to_et, et_to_utc, get_body_state, load_kernels
from leibniz.dynamics.native_gateway import solve_lambert, solve_mga_global

MU_SUN = BODY_CATALOG["sun"].mu


def _field(obj: Any, name: str, default: Any = None) -> Any:
    if isinstance(obj, dict):
        return obj.get(name, default)
    return getattr(obj, name, default)


def evaluate_mga_sequence(req: Any) -> dict[str, Any]:
    """Evaluate a fixed MGADSM sequence for given decision variables."""
    load_kernels()

    sequence = list(_field(req, "sequence", []))
    if len(sequence) < 2:
        raise ValueError("sequence must have at least 2 bodies (departure and arrival)")

    for body_id in sequence:
        key = body_id.strip().lower()
        if key not in BODY_CATALOG:
            raise ValueError(f"Unknown body: {body_id}")

    t0_str = str(_field(req, "launch_epoch"))
    t0_et = float(epoch_to_et(t0_str))

    tof_days = list(_field(req, "tof_days", []))
    n_legs = len(sequence) - 1
    if len(tof_days) != n_legs:
        raise ValueError(f"tof_days must have {n_legs} elements, got {len(tof_days)}")

    dep_altitude = float(_field(req, "departure_altitude_km", 200.0))
    arr_altitude = float(_field(req, "arrival_altitude_km", 300.0))

    legs = []
    encounter_epochs = [t0_et]
    t = t0_et
    total_dsm_dv = 0.0

    for i in range(n_legs):
        tof_s = tof_days[i] * 86400.0
        t_dep = t
        t_arr = t + tof_s
        t = t_arr
        encounter_epochs.append(t_arr)

        dep_key = sequence[i].strip().lower()
        arr_key = sequence[i + 1].strip().lower()

        dep_state = np.asarray(get_body_state(dep_key, t_dep), dtype=np.float64)
        arr_state = np.asarray(get_body_state(arr_key, t_arr), dtype=np.float64)

        r1 = dep_state[:3]
        v_body1 = dep_state[3:]
        r2 = arr_state[:3]
        v_body2 = arr_state[3:]

        try:
            lambert = solve_lambert(r1, r2, tof_s, MU_SUN, prograde=True, path="short")
        except Exception:
            return _infeasible_result(sequence)

        v1 = np.asarray(lambert["v1"], dtype=np.float64)
        v2 = np.asarray(lambert["v2"], dtype=np.float64)
        v_inf_dep = v1 - v_body1
        v_inf_arr = v2 - v_body2

        legs.append({
            "departure_body": dep_key,
            "arrival_body": arr_key,
            "tof_days": tof_days[i],
            "v_inf_dep": v_inf_dep.tolist(),
            "v_inf_arr": v_inf_arr.tolist(),
            "v_inf_dep_mag": float(np.linalg.norm(v_inf_dep)),
            "v_inf_arr_mag": float(np.linalg.norm(v_inf_arr)),
            "dsm_dv": 0.0,
        })

    dep_body = BODY_CATALOG[sequence[0].strip().lower()]
    arr_body = BODY_CATALOG[sequence[-1].strip().lower()]

    v_inf_dep_mag = legs[0]["v_inf_dep_mag"]
    v_inf_arr_mag = legs[-1]["v_inf_arr_mag"]

    r_dep = dep_body.radius_km + dep_altitude
    v_circ_dep = math.sqrt(dep_body.mu / r_dep)
    v_esc_dep = math.sqrt(v_inf_dep_mag ** 2 + 2.0 * dep_body.mu / r_dep)
    departure_dv = v_esc_dep - v_circ_dep

    r_arr = arr_body.radius_km + arr_altitude
    v_circ_arr = math.sqrt(arr_body.mu / r_arr)
    v_approach = math.sqrt(v_inf_arr_mag ** 2 + 2.0 * arr_body.mu / r_arr)
    arrival_dv = v_approach - v_circ_arr

    total_dv = departure_dv + total_dsm_dv + arrival_dv
    c3_departure = v_inf_dep_mag ** 2

    return {
        "sequence": sequence,
        "feasible": True,
        "total_dv": total_dv,
        "departure_dv": departure_dv,
        "arrival_dv": arrival_dv,
        "c3_departure": c3_departure,
        "v_inf_arrival": v_inf_arr_mag,
        "legs": legs,
        "encounter_epochs_et": encounter_epochs,
        "launch_epoch": t0_str,
        "total_tof_days": sum(tof_days),
    }


def enumerate_mga_sequences(req: Any) -> dict[str, Any]:
    """Enumerate candidate flyby sequences."""
    departure = str(_field(req, "departure_body", "earth")).strip().lower()
    arrival = str(_field(req, "arrival_body", "jupiter")).strip().lower()
    candidates = [s.strip().lower() for s in _field(req, "flyby_candidates", ["venus", "earth", "mars"])]
    max_flybys = int(_field(req, "max_flybys", 2))
    allow_resonant = bool(_field(req, "allow_resonant", False))

    sequences = []
    sequences.append([departure, arrival])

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
            _enumerate_recursive(departure, arrival, candidates, current, remaining - 1, allow_resonant, results)

        current.pop()


def optimize_mga_sequence(req: Any) -> dict[str, Any]:
    """Global optimization of an MGADSM trajectory using Rust DE+SQP."""
    load_kernels()

    sequence = list(_field(req, "sequence", []))
    if len(sequence) < 2:
        raise ValueError("sequence must have at least 2 bodies")
    for body_id in sequence:
        if body_id.strip().lower() not in BODY_CATALOG:
            raise ValueError(f"Unknown body: {body_id}")

    launch_window = list(_field(req, "launch_window", []))
    if len(launch_window) != 2:
        raise ValueError("launch_window must have exactly 2 elements [start, end]")
    t0_lo = float(epoch_to_et(launch_window[0]))
    t0_hi = float(epoch_to_et(launch_window[1]))

    tof_bounds_days = list(_field(req, "tof_bounds_days", []))
    if len(tof_bounds_days) != 2:
        raise ValueError("tof_bounds_days must have 2 elements [min, max]")
    tof_min = float(tof_bounds_days[0])
    tof_max = float(tof_bounds_days[1])

    max_c3 = _field(req, "max_c3", None)
    max_c3 = float(max_c3) if max_c3 is not None else None
    max_arr_vinf = _field(req, "max_arrival_vinf", None)
    max_arr_vinf = float(max_arr_vinf) if max_arr_vinf is not None else None
    dep_altitude = float(_field(req, "departure_altitude_km", 200.0))
    arr_altitude = float(_field(req, "arrival_altitude_km", 300.0))
    pop_size = int(_field(req, "population_size", 0))
    generations = int(_field(req, "generations", 500))

    n_legs = len(sequence) - 1

    # TOF bounds are in days; Rust uses seconds
    tof_lo_s = tof_min * 86400.0
    tof_hi_s = tof_max * 86400.0

    return _optimize_mga(
        sequence, t0_lo, t0_hi, tof_lo_s, tof_hi_s,
        dep_altitude, arr_altitude, max_c3, max_arr_vinf,
        pop_size, generations, n_legs,
    )


def _build_ephemeris_tables(
    sequence: list[str], t0_lo: float, t0_hi: float, tof_hi_s: float, n_legs: int,
) -> tuple[list[dict], list[int]]:
    """Pre-fetch SPICE ephemeris for each unique body in the sequence and
    return (tables_list, body_index_list) suitable for the Rust optimizer."""
    unique_bodies: list[str] = []
    body_index_map: dict[str, int] = {}
    for b in sequence:
        key = b.strip().lower()
        if key not in body_index_map:
            body_index_map[key] = len(unique_bodies)
            unique_bodies.append(key)

    body_indices = [body_index_map[b.strip().lower()] for b in sequence]

    t_start = t0_lo - 86400.0
    t_end = t0_hi + tof_hi_s * n_legs + 86400.0
    n_samples = max(int((t_end - t_start) / 86400.0), 50)
    sample_times = np.linspace(t_start, t_end, n_samples)

    tables = []
    for body_id in unique_bodies:
        entry = BODY_CATALOG[body_id]
        positions: list[float] = []
        velocities: list[float] = []
        for et in sample_times:
            state = get_body_state(body_id, float(et))
            positions.extend(state[:3])
            velocities.extend(state[3:])
        tables.append({
            "body_id": body_id,
            "mu": entry.mu,
            "radius_km": entry.radius_km,
            "min_flyby_altitude_km": getattr(entry, "min_flyby_altitude_km", 200.0),
            "times_et": sample_times.tolist(),
            "positions": positions,
            "velocities": velocities,
        })
    return tables, body_indices


def _optimize_mga(
    sequence, t0_lo, t0_hi, tof_lo_s, tof_hi_s,
    dep_altitude, arr_altitude, max_c3, max_arr_vinf,
    pop_size, generations, n_legs,
):
    tables, body_indices = _build_ephemeris_tables(
        sequence, t0_lo, t0_hi, tof_hi_s, n_legs,
    )
    raw_results = solve_mga_global(
        body_indices=body_indices,
        ephemeris_tables=tables,
        t0_bounds=[t0_lo, t0_hi],
        tof_bounds=[tof_lo_s, tof_hi_s],
        departure_altitude_km=dep_altitude,
        arrival_altitude_km=arr_altitude,
        max_c3=max_c3,
        max_arrival_vinf=max_arr_vinf,
        mu_central=MU_SUN,
        population_size=pop_size,
        generations=generations,
        sqp_refinement_count=5,
        seed=42,
    )

    solutions = []
    for r in raw_results:
        if not r.get("feasible", False):
            continue
        t0_et = r["t0"]
        epochs = r.get("encounter_epochs", [])
        tof_days = []
        for i in range(len(epochs) - 1):
            tof_days.append((epochs[i + 1] - epochs[i]) / 86400.0)

        try:
            launch_utc = et_to_utc(t0_et)
        except Exception:
            launch_utc = str(t0_et)

        legs_out = []
        seq_keys = [s.strip().lower() for s in sequence]
        for i, leg in enumerate(r.get("legs", [])):
            v_inf_dep = leg.get("v_inf_dep", [0, 0, 0])
            v_inf_arr = leg.get("v_inf_arr", [0, 0, 0])
            v_inf_dep_mag = float(np.linalg.norm(v_inf_dep))
            v_inf_arr_mag = float(np.linalg.norm(v_inf_arr))
            legs_out.append({
                "departure_body": seq_keys[i] if i < len(seq_keys) else "",
                "arrival_body": seq_keys[i + 1] if i + 1 < len(seq_keys) else "",
                "tof_days": tof_days[i] if i < len(tof_days) else 0.0,
                "v_inf_dep": list(v_inf_dep),
                "v_inf_arr": list(v_inf_arr),
                "v_inf_dep_mag": v_inf_dep_mag,
                "v_inf_arr_mag": v_inf_arr_mag,
                "dsm_dv": leg.get("dsm_dv_mag", 0.0),
            })

        v_inf_dep_mag = legs_out[0]["v_inf_dep_mag"] if legs_out else 0.0
        v_inf_arr_mag = legs_out[-1]["v_inf_arr_mag"] if legs_out else 0.0

        solutions.append({
            "total_dv": r["total_dv"],
            "departure_dv": r["departure_dv"],
            "arrival_dv": r["arrival_dv"],
            "c3_departure": v_inf_dep_mag ** 2,
            "v_inf_arrival": v_inf_arr_mag,
            "launch_epoch_et": t0_et,
            "launch_epoch_utc": launch_utc,
            "tof_days": tof_days,
            "total_tof_days": sum(tof_days),
            "legs": legs_out,
        })

    solutions.sort(key=lambda s: s["total_dv"])

    return {
        "sequence": sequence,
        "solutions": solutions[:20],
        "best_dv": solutions[0]["total_dv"] if solutions else float("inf"),
        "f_evals": 0,
        "converged": len(solutions) > 0,
    }


def _infeasible_result(sequence: list[str]) -> dict[str, Any]:
    return {
        "sequence": sequence,
        "feasible": False,
        "total_dv": float("inf"),
        "departure_dv": float("inf"),
        "arrival_dv": float("inf"),
        "c3_departure": float("inf"),
        "v_inf_arrival": float("inf"),
        "legs": [],
        "encounter_epochs_et": [],
        "launch_epoch": "",
        "total_tof_days": 0.0,
    }
