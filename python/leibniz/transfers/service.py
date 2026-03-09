from __future__ import annotations

from typing import Any

import numpy as np

from leibniz.astro import BODY_CATALOG, epoch_to_et, get_body_positions, get_body_state, load_kernels
from leibniz.dynamics.native_gateway import integrate_native, solve_lambert


def _field(obj: Any, name: str, default: Any = None) -> Any:
    if isinstance(obj, dict):
        return obj.get(name, default)
    return getattr(obj, name, default)


def _validate_body(body: str, field_name: str) -> str:
    key = str(body or "").strip().lower()
    if key not in BODY_CATALOG:
        raise ValueError(f"{field_name} must reference a known body in the catalog")
    return key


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
