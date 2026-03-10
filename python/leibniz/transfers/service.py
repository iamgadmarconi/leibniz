from __future__ import annotations

from datetime import datetime, timedelta
from typing import Any

import numpy as np

from leibniz.astro import BODY_CATALOG, epoch_to_et, get_body_positions, get_body_state, load_kernels
from leibniz.dynamics.native_gateway import (
    integrate_native,
    solve_lambert,
    solve_lambert_porkchop as solve_native_lambert_porkchop,
)


def _field(obj: Any, name: str, default: Any = None) -> Any:
    if isinstance(obj, dict):
        return obj.get(name, default)
    return getattr(obj, name, default)


def _validate_body(body: str, field_name: str) -> str:
    key = str(body or "").strip().lower()
    if key not in BODY_CATALOG:
        raise ValueError(f"{field_name} must reference a known body in the catalog")
    return key


def _parse_epoch_datetime(epoch: str, field_name: str) -> datetime:
    value = str(epoch or "").strip()
    if value.endswith("Z"):
        value = value[:-1]
    try:
        return datetime.fromisoformat(value)
    except ValueError as exc:
        raise ValueError(f"{field_name} must be a valid ISO-8601 UTC timestamp") from exc


def _format_epoch_datetime(value: datetime) -> str:
    return value.replace(microsecond=0).isoformat()


def _grid_to_nullable_lists(grid: Any) -> list[list[float | None]]:
    array = np.asarray(grid, dtype=np.float64)
    return [
        [None if not np.isfinite(value) else float(value) for value in row]
        for row in array
    ]


def solve_lambert_transfer(req: Any) -> dict[str, Any]:
    load_kernels()

    departure_body = _validate_body(_field(req, "departure_body"), "departure_body")
    arrival_body = _validate_body(_field(req, "arrival_body"), "arrival_body")
    if departure_body == arrival_body:
        raise ValueError("departure_body and arrival_body must be different")

    central_body = str(_field(req, "central_body", "sun") or "sun").strip().lower()
    if central_body != "sun":
        raise ValueError("Lambert workflow currently supports only sun-centered transfers")

    departure_epoch = str(_field(req, "departure_epoch"))
    arrival_epoch = str(_field(req, "arrival_epoch"))
    departure_et = float(epoch_to_et(departure_epoch))
    arrival_et = float(epoch_to_et(arrival_epoch))
    tof_seconds = arrival_et - departure_et
    if not np.isfinite(tof_seconds) or tof_seconds <= 0.0:
        raise ValueError("arrival_epoch must be later than departure_epoch")

    path = str(_field(req, "path", "short") or "short").strip().lower()
    branch = str(_field(req, "branch", "right") or "right").strip().lower()
    prograde = bool(_field(req, "prograde", True))
    revolutions = int(_field(req, "revolutions", 0) or 0)
    if revolutions < 0:
        raise ValueError("revolutions must be non-negative")

    n_samples = max(2, int(_field(req, "n_samples", 400) or 400))
    mu = float(BODY_CATALOG[central_body].mu)

    departure_body_state = np.asarray(get_body_state(departure_body, departure_et), dtype=np.float64)
    arrival_body_state = np.asarray(get_body_state(arrival_body, arrival_et), dtype=np.float64)
    departure_position = departure_body_state[:3]
    arrival_position = arrival_body_state[:3]

    lambert = solve_lambert(
        departure_position,
        arrival_position,
        float(tof_seconds),
        mu,
        revolutions=revolutions,
        prograde=prograde,
        path=path,
        branch=branch,
    )

    departure_velocity = np.asarray(lambert["v1"], dtype=np.float64)
    arrival_velocity = np.asarray(lambert["v2"], dtype=np.float64)
    transfer_state0 = np.concatenate((departure_position, departure_velocity))
    sample_times = np.linspace(0.0, float(tof_seconds), n_samples, dtype=np.float64)
    raw_result = integrate_native(
        "two_body",
        {"mu": mu},
        transfer_state0,
        sample_times,
        method="dop853",
        rtol=1.0e-10,
        atol=1.0e-10,
        max_step=1.0e300,
        min_step=1.0e-12,
        max_steps=1_000_000,
        order=8,
    )
    times_arr, states_arr, _derivs_arr, accepted_steps, rejected_steps, *_tail = raw_result

    render_bodies = list(dict.fromkeys(["sun", departure_body, arrival_body]))
    ephem = get_body_positions(render_bodies, departure_et, 0.0, float(tof_seconds), len(times_arr))
    body_ephemeris = {
        name: data["positions"]
        for name, data in ephem["bodies"].items()
    }

    v_inf_departure = departure_velocity - departure_body_state[3:]
    v_inf_arrival = arrival_velocity - arrival_body_state[3:]
    c3_departure = float(np.dot(v_inf_departure, v_inf_departure))

    return {
        "departure_body": departure_body,
        "arrival_body": arrival_body,
        "central_body": central_body,
        "departure_epoch": departure_epoch,
        "arrival_epoch": arrival_epoch,
        "tof_seconds": float(tof_seconds),
        "revolutions": revolutions,
        "prograde": prograde,
        "path": path,
        "branch": branch,
        "solver": str(lambert.get("solver", "unknown")),
        "accepted_steps": int(accepted_steps),
        "rejected_steps": int(rejected_steps),
        "times": np.asarray(times_arr, dtype=np.float64).tolist(),
        "states": np.asarray(states_arr, dtype=np.float64).tolist(),
        "body_ephemeris": body_ephemeris,
        "departure_body_state": departure_body_state.tolist(),
        "arrival_body_state": arrival_body_state.tolist(),
        "v1_transfer": departure_velocity.tolist(),
        "v2_transfer": arrival_velocity.tolist(),
        "v_inf_departure": v_inf_departure.tolist(),
        "v_inf_arrival": v_inf_arrival.tolist(),
        "v_inf_departure_mag": float(np.linalg.norm(v_inf_departure)),
        "v_inf_arrival_mag": float(np.linalg.norm(v_inf_arrival)),
        "c3_departure": c3_departure,
        "extremal_distances": np.asarray(
            lambert.get("extremal_distances", [float("nan"), float("nan")]),
            dtype=np.float64,
        ).tolist(),
    }


def solve_lambert_porkchop(req: Any) -> dict[str, Any]:
    load_kernels()

    departure_body = _validate_body(_field(req, "departure_body"), "departure_body")
    arrival_body = _validate_body(_field(req, "arrival_body"), "arrival_body")
    if departure_body == arrival_body:
        raise ValueError("departure_body and arrival_body must be different")

    central_body = str(_field(req, "central_body", "sun") or "sun").strip().lower()
    if central_body != "sun":
        raise ValueError("Lambert workflow currently supports only sun-centered transfers")

    departure_epoch = str(_field(req, "departure_epoch"))
    arrival_epoch = str(_field(req, "arrival_epoch"))
    departure_dt = _parse_epoch_datetime(departure_epoch, "departure_epoch")
    arrival_dt = _parse_epoch_datetime(arrival_epoch, "arrival_epoch")
    departure_et = float(epoch_to_et(departure_epoch))
    arrival_et = float(epoch_to_et(arrival_epoch))
    nominal_tof_seconds = arrival_et - departure_et
    if not np.isfinite(nominal_tof_seconds) or nominal_tof_seconds <= 0.0:
        raise ValueError("arrival_epoch must be later than departure_epoch")

    path = str(_field(req, "path", "short") or "short").strip().lower()
    branch = str(_field(req, "branch", "right") or "right").strip().lower()
    prograde = bool(_field(req, "prograde", True))
    revolutions = int(_field(req, "revolutions", 0) or 0)
    if revolutions < 0:
        raise ValueError("revolutions must be non-negative")

    departure_window_days = float(_field(req, "departure_window_days", 120.0) or 120.0)
    arrival_window_days = float(_field(req, "arrival_window_days", 120.0) or 120.0)
    grid_size = int(_field(req, "grid_size", 31) or 31)
    if not np.isfinite(departure_window_days) or departure_window_days <= 0.0:
        raise ValueError("departure_window_days must be positive")
    if not np.isfinite(arrival_window_days) or arrival_window_days <= 0.0:
        raise ValueError("arrival_window_days must be positive")
    if grid_size < 5 or grid_size > 81:
        raise ValueError("grid_size must be between 5 and 81")

    dep_offsets_days = np.linspace(-departure_window_days, departure_window_days, grid_size, dtype=np.float64)
    arr_offsets_days = np.linspace(-arrival_window_days, arrival_window_days, grid_size, dtype=np.float64)
    dep_ets = departure_et + dep_offsets_days * 86400.0
    arr_ets = arrival_et + arr_offsets_days * 86400.0

    departure_epochs = [
        _format_epoch_datetime(departure_dt + timedelta(days=float(offset_days)))
        for offset_days in dep_offsets_days
    ]
    arrival_epochs = [
        _format_epoch_datetime(arrival_dt + timedelta(days=float(offset_days)))
        for offset_days in arr_offsets_days
    ]

    departure_states = [
        np.asarray(get_body_state(departure_body, float(sample_et)), dtype=np.float64)
        for sample_et in dep_ets
    ]
    arrival_states = [
        np.asarray(get_body_state(arrival_body, float(sample_et)), dtype=np.float64)
        for sample_et in arr_ets
    ]
    native = solve_native_lambert_porkchop(
        np.asarray(departure_states, dtype=np.float64),
        np.asarray(arrival_states, dtype=np.float64),
        np.asarray(dep_ets, dtype=np.float64),
        np.asarray(arr_ets, dtype=np.float64),
        float(BODY_CATALOG[central_body].mu),
        revolutions,
        prograde,
        path,
        branch,
    )

    best_departure_index = native.get("best_departure_index")
    best_arrival_index = native.get("best_arrival_index")
    best_departure_epoch = (
        departure_epochs[int(best_departure_index)]
        if best_departure_index is not None and 0 <= int(best_departure_index) < len(departure_epochs)
        else None
    )
    best_arrival_epoch = (
        arrival_epochs[int(best_arrival_index)]
        if best_arrival_index is not None and 0 <= int(best_arrival_index) < len(arrival_epochs)
        else None
    )

    return {
        "departure_body": departure_body,
        "arrival_body": arrival_body,
        "central_body": central_body,
        "departure_epoch": departure_epoch,
        "arrival_epoch": arrival_epoch,
        "prograde": prograde,
        "path": path,
        "branch": branch,
        "revolutions": revolutions,
        "departure_window_days": float(departure_window_days),
        "arrival_window_days": float(arrival_window_days),
        "grid_size": grid_size,
        "departure_epochs": departure_epochs,
        "arrival_epochs": arrival_epochs,
        "c3_departure_grid": _grid_to_nullable_lists(native["c3_departure_grid"]),
        "v_inf_arrival_grid": _grid_to_nullable_lists(native["v_inf_arrival_grid"]),
        "tof_days_grid": _grid_to_nullable_lists(native["tof_days_grid"]),
        "feasible_count": int(native.get("feasible_count", 0)),
        "best_departure_epoch": best_departure_epoch,
        "best_arrival_epoch": best_arrival_epoch,
        "best_c3_departure": (
            None
            if not np.isfinite(float(native.get("best_c3_departure", float("nan"))))
            else float(native["best_c3_departure"])
        ),
        "best_v_inf_arrival": (
            None
            if not np.isfinite(float(native.get("best_v_inf_arrival", float("nan"))))
            else float(native["best_v_inf_arrival"])
        ),
        "best_tof_days": (
            None
            if not np.isfinite(float(native.get("best_tof_days", float("nan"))))
            else float(native["best_tof_days"])
        ),
    }
