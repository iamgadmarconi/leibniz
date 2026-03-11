from __future__ import annotations

from typing import Any

from leibniz.astro import BODY_CATALOG, epoch_to_et, get_body_positions, load_kernels
from leibniz.astro.asteroids import ASTEROID_RENDER_BODIES

from .common import _NO_OFFSET_MODELS, _field
from .cr3bp import convert_cr3bp_output
from .diagnostics import normalize_acceleration_diagnostics
from .models import ModelExecution
from .types import SimulationResult


def _offset_render_body_names(central_body: str) -> list[str]:
    names: list[str] = []
    for name in ("sun", central_body):
        key = str(name).lower()
        if key in BODY_CATALOG and key not in names:
            names.append(key)
    return names


def _dedupe_body_names(body_names: list[str]) -> list[str]:
    return list(dict.fromkeys(str(name).strip().lower() for name in body_names if str(name).strip()))


def _requested_asteroid_render_names(req: Any, dynamics: Any) -> list[str]:
    if str(_field(dynamics, "type", "")).lower() != "nbody":
        return []
    if not _field(req, "render_asteroids", False):
        return []
    return list(ASTEROID_RENDER_BODIES)


def to_simulation_result(req: Any, dynamics: Any, execution: ModelExecution) -> SimulationResult:
    times_arr, states_arr, derivs_arr, accepted, rejected, *tail = execution.raw_result
    accel_diag_raw = tail[3] if len(tail) > 3 else None
    acceleration_diagnostics = normalize_acceleration_diagnostics(accel_diag_raw)

    output_times = times_arr.tolist()
    output_states = states_arr.tolist()
    cb = str(_field(req, "central_body")).lower()
    render_bodies_raw = _field(req, "render_bodies", None)
    render_bodies = [
        str(name).lower()
        for name in (render_bodies_raw or [])
        if isinstance(name, str) and str(name).strip()
    ]
    body_ephem = None
    asteroid_render_names = _requested_asteroid_render_names(req, dynamics)

    if execution.is_cr3bp:
        if execution.cr3bp_system_id is None:
            raise ValueError("CR3BP system id missing from model execution context")
        output_times, output_states, body_ephem = convert_cr3bp_output(
            execution.cr3bp_system_id,
            output_times,
            output_states,
        )
    elif execution.kind == "nbody":
        render_names = execution.nbody_render_body_names or [str(b).lower() for b in _field(dynamics, "bodies")]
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
    elif render_bodies:
        epoch_str = _field(req, "epoch", None) or "2025-01-01T00:00:00"
        render_names = _dedupe_body_names(render_bodies + asteroid_render_names)
        try:
            load_kernels()
            epoch_et = epoch_to_et(str(epoch_str))
            render_ephem = get_body_positions(
                render_names,
                epoch_et,
                output_times[0],
                output_times[-1],
                len(output_times),
            )
            body_ephem = {
                name: data["positions"]
                for name, data in render_ephem["bodies"].items()
            }
        except Exception:
            pass
    elif cb != "sun" and cb in BODY_CATALOG and not (
        execution.kind == "builtin"
        and str(_field(dynamics, "model_id", "")).lower() in _NO_OFFSET_MODELS
    ):
        epoch_str = _field(req, "epoch", None) or (
            _field(dynamics, "epoch")
            if execution.kind == "nbody"
            else "2025-01-01T00:00:00"
        )
        try:
            load_kernels()
            epoch_et = epoch_to_et(str(epoch_str))
            body_names = _dedupe_body_names(_offset_render_body_names(cb) + asteroid_render_names)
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
            for i, state in enumerate(output_states):
                bp = cb_positions[i]
                state[0] += bp[0]
                state[1] += bp[1]
                state[2] += bp[2]
                if len(state) >= 6:
                    i0 = max(i - 1, 0)
                    i1 = min(i + 1, n_out - 1)
                    dt = output_times[i1] - output_times[i0]
                    if dt > 0:
                        p0, p1 = cb_positions[i0], cb_positions[i1]
                        state[3] += (p1[0] - p0[0]) / dt
                        state[4] += (p1[1] - p0[1]) / dt
                        state[5] += (p1[2] - p0[2]) / dt
        except Exception:
            pass
    elif asteroid_render_names:
        epoch_str = _field(req, "epoch", None) or (
            _field(dynamics, "epoch")
            if execution.kind == "nbody"
            else "2025-01-01T00:00:00"
        )
        try:
            epoch_et = epoch_to_et(str(epoch_str))
            render_ephem = get_body_positions(
                asteroid_render_names,
                epoch_et,
                output_times[0],
                output_times[-1],
                len(output_times),
            )
            body_ephem = {
                name: data["positions"]
                for name, data in render_ephem["bodies"].items()
            }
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
