"""Simulation and dynamics orchestration helpers for server integrations."""

from __future__ import annotations

from typing import Any

import numpy as np

from leibniz.astro.catalog import resolve_soi_km
from leibniz.native import NativeBackend
from leibniz.types import (
    BuiltinDynamics,
    NBodyDynamics,
    SimulationRequest,
)

from .cr3bp import (
    cr3bp_mu_for_system,
    cr3bp_state_geometry,
    generate_cr3bp_heteroclinic_connections,
    generate_cr3bp_initial_condition,
    generate_cr3bp_libration_points,
    generate_cr3bp_center_manifold,
    generate_cr3bp_center_manifold_map,
    lift_cr3bp_center_manifold_map_point,
    generate_cr3bp_manifold,
    generate_cr3bp_orbit_family,
)
from .diagnostics import acceleration_diagnostics_request
from .models import ModelExecution, execute_model, _nbody_physics_body_names, _nbody_render_body_names, _resolve_body_mu
from .perturbations import build_perturbation_args
from .postprocess import to_simulation_result
from .state import prepare_initial_state
from .types import SimulationResult


def is_cr3bp_builtin(req: SimulationRequest) -> bool:
    dynamics = req.dynamics
    return (
        isinstance(dynamics, BuiltinDynamics)
        and dynamics.model_id.lower() == "cr3bp"
    )


def list_models() -> list[dict[str, Any]]:
    return NativeBackend.get().list_models()


def validate_equations(equations: list[str], constants: dict[str, float] | None = None) -> None:
    NativeBackend.get().validate_equations(equations, constants)


# ---------------------------------------------------------------------------
# simulate_request — router
# ---------------------------------------------------------------------------

def simulate_request(req: SimulationRequest) -> SimulationResult:
    native = NativeBackend.get()
    time_span = req.time_span
    t_eval = np.linspace(time_span[0], time_span[1], req.num_points)
    dynamics = req.dynamics
    kind = dynamics.type.lower()

    y0 = prepare_initial_state(req)
    cfg = req.integrator
    accel_diag_enabled, accel_diag_max_points = acceleration_diagnostics_request(req)

    is_cr3bp = (
        isinstance(dynamics, BuiltinDynamics)
        and dynamics.model_id.lower() == "cr3bp"
    )
    cb = req.central_body.lower()
    pert_kwargs = (
        {}
        if is_cr3bp
        else build_perturbation_args(req, cb, tuple(time_span))
    )

    maneuvers = req.maneuvers
    if maneuvers and isinstance(dynamics, BuiltinDynamics) and y0 is not None:
        return _simulate_builtin_with_maneuvers(
            native, req, dynamics, y0, t_eval, cfg, is_cr3bp, maneuvers,
        )

    if maneuvers and isinstance(dynamics, NBodyDynamics) and y0 is not None:
        return _simulate_nbody_with_maneuvers(
            native, req, dynamics, y0, t_eval, cfg, maneuvers,
        )

    execution = execute_model(
        req=req,
        dynamics=dynamics,
        kind=str(kind),
        y0=y0,
        t_eval=t_eval,
        cfg=cfg,
        pert_kwargs=pert_kwargs,
        accel_diag_enabled=accel_diag_enabled,
        accel_diag_max_points=accel_diag_max_points,
    )
    return to_simulation_result(req=req, dynamics=dynamics, execution=execution)


# ---------------------------------------------------------------------------
# Maneuver paths
# ---------------------------------------------------------------------------

def _resample_raw_result(native, raw_parts, t_eval):
    """Resample adaptive integration result to uniform t_eval grid."""
    raw_times, raw_states, raw_derivs = raw_parts[0], raw_parts[1], raw_parts[2]
    acc, rej = raw_parts[3], raw_parts[4]
    event_hit, event_time, event_state = raw_parts[5], raw_parts[6], raw_parts[7]
    resolved_epochs = list(raw_parts[8]) if len(raw_parts) > 8 else None
    states_resampled = native.resample_trajectory(raw_times, raw_states, t_eval)
    derivs_resampled = native.resample_trajectory(raw_times, raw_derivs, t_eval)
    raw = (t_eval, states_resampled, derivs_resampled, acc, rej, event_hit, event_time, event_state)
    return raw, resolved_epochs


def _simulate_builtin_with_maneuvers(
    native, req, dynamics, y0, t_eval, cfg, is_cr3bp, maneuvers,
) -> SimulationResult:
    model_id = dynamics.model_id.lower()
    if model_id not in ("two_body", "cr3bp"):
        raise ValueError(f"Maneuvers not supported for builtin model '{model_id}'")

    params = dict(dynamics.params)
    if is_cr3bp:
        params["mu"] = cr3bp_mu_for_system(dynamics.system or "earth_moon")

    _TIER3 = {"closest_approach", "soi_entry", "soi_exit", "eclipse_entry", "eclipse_exit"}
    for m in maneuvers:
        trig = m.trigger
        if trig and trig.condition in _TIER3:
            raise ValueError(f"Event condition '{trig.condition}' requires n-body dynamics mode")

    burns = [_serialize_burn(m, None) for m in maneuvers]
    raw = native.integrate_native_with_maneuvers(
        model_id, params, y0, t_eval, burns,
        method=cfg.method, rtol=cfg.rtol, atol=cfg.atol,
        max_step=cfg.max_step, min_step=cfg.min_step,
        max_steps=cfg.max_steps, order=cfg.order,
        steps_per_segment=max(2, req.num_points // max(1, len(burns) + 1)),
    )

    resampled, resolved_epochs = _resample_raw_result(native, list(raw), t_eval)
    execution = ModelExecution(
        kind="builtin", is_cr3bp=is_cr3bp,
        cr3bp_system_id=(dynamics.system or "earth_moon") if is_cr3bp else None,
        nbody_physics_body_names=None, nbody_render_body_names=None,
        raw_result=resampled,
    )
    result = to_simulation_result(req=req, dynamics=dynamics, execution=execution)
    if resolved_epochs:
        result.resolved_maneuver_epochs = resolved_epochs
    return result


def _simulate_nbody_with_maneuvers(
    native, req, dynamics, y0, t_eval, cfg, maneuvers,
) -> SimulationResult:
    from leibniz.ephemeris import epoch_to_et, get_body_positions, load_kernels

    load_kernels()
    epoch_et = epoch_to_et(dynamics.epoch)
    span_start, span_end = req.time_span
    span_duration = span_end - span_start
    span_days = span_duration / 86400.0
    body_names = _nbody_physics_body_names(req, dynamics)
    n_bodies = len(body_names)
    interval_s = max(600.0, 600.0 * (span_days**0.5))
    _MAX_NBODY_POSITION_SCALARS = 50_000_000
    max_n_samples = max(1, _MAX_NBODY_POSITION_SCALARS // (n_bodies * 3))
    n_samples = min(max(1000, int(span_duration / interval_s)), max_n_samples)
    render_body_names = _nbody_render_body_names(req, dynamics)

    ephem = get_body_positions(body_names, epoch_et, span_start, span_end, n_samples)
    sample_times_list = ephem["sample_times"]

    body_mus = np.array([_resolve_body_mu(b) for b in body_names], dtype=np.float64)
    body_positions_flat = np.array(
        [coord for b in body_names for pos in ephem["bodies"][b]["positions"] for coord in pos],
        dtype=np.float64,
    )
    sample_times_arr = np.array(sample_times_list, dtype=np.float64) - float(epoch_et)

    central = req.central_body.strip().lower()
    central_idx = next((i for i, b in enumerate(body_names) if b.strip().lower() == central), None)
    central_positions = None
    if central_idx is not None:
        central_positions = np.array(
            ephem["bodies"][body_names[central_idx]]["positions"], dtype=np.float64
        )

    def _burn_frame_origin(m_epoch: float, m_frame: str) -> list[float]:
        if m_frame == "inertial" or central_positions is None:
            return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        t_rel = m_epoch
        pos = [float(np.interp(t_rel, sample_times_arr, central_positions[:, k])) for k in range(3)]
        dt = 1.0
        pos_p = [float(np.interp(t_rel + dt, sample_times_arr, central_positions[:, k])) for k in range(3)]
        pos_m = [float(np.interp(t_rel - dt, sample_times_arr, central_positions[:, k])) for k in range(3)]
        vel = [(pos_p[k] - pos_m[k]) / (2.0 * dt) for k in range(3)]
        return pos + vel

    burns = []
    for m in maneuvers:
        burn = _serialize_burn(m, body_names)
        b_epoch = burn.get("epoch")
        b_frame = burn.get("frame", "inertial")
        if b_epoch is not None:
            burn["frame_origin"] = _burn_frame_origin(b_epoch, b_frame)
        burns.append(burn)

    raw = native.integrate_nbody_with_maneuvers(
        body_mus, body_positions_flat, sample_times_arr,
        len(body_names), y0, t_eval, burns,
        method=cfg.method, rtol=cfg.rtol, atol=cfg.atol,
        max_step=cfg.max_step, min_step=cfg.min_step,
        max_steps=cfg.max_steps, order=cfg.order,
        steps_per_segment=max(2, req.num_points // max(1, len(burns) + 1)),
        central_body_index=central_idx,
        soi_radii=[resolve_soi_km(b) for b in body_names],
    )

    resampled, resolved_epochs = _resample_raw_result(native, list(raw), t_eval)
    execution = ModelExecution(
        kind="nbody", is_cr3bp=False, cr3bp_system_id=None,
        nbody_physics_body_names=body_names,
        nbody_render_body_names=render_body_names,
        raw_result=resampled,
    )
    result = to_simulation_result(req=req, dynamics=dynamics, execution=execution)
    if resolved_epochs:
        result.resolved_maneuver_epochs = resolved_epochs
    return result


# ---------------------------------------------------------------------------
# Burn serialization
# ---------------------------------------------------------------------------

def _serialize_burn(m: Any, body_names: list[str] | None = None) -> dict:
    """Serialize a maneuver (Pydantic model or dict) into a dict for the Rust FFI."""
    if isinstance(m, dict):
        epoch = m.get("epoch")
        delta_v = list(m.get("delta_v", [0, 0, 0]))
        frame = m.get("frame", "inertial")
        trigger = m.get("trigger")
    else:
        epoch = m.epoch
        delta_v = list(m.delta_v)
        frame = str(m.frame)
        trigger = m.trigger

    burn: dict = {"delta_v": delta_v, "frame": frame}

    if trigger is not None:
        trig = trigger if isinstance(trigger, dict) else trigger.model_dump() if hasattr(trigger, "model_dump") else dict(trigger)
        burn["trigger"] = {
            "condition": trig["condition"],
            "occurrence": int(trig.get("occurrence", 1)),
            "offset": float(trig.get("offset", 0.0)),
        }
        if trig.get("threshold") is not None:
            burn["trigger"]["threshold"] = float(trig["threshold"])
        if trig.get("direction") and trig["direction"] != "either":
            burn["trigger"]["direction"] = trig["direction"]
        if trig.get("window"):
            burn["trigger"]["window"] = [float(x) for x in trig["window"]]
        _needs_body = trig["condition"] in (
            "closest_approach", "soi_entry", "soi_exit", "eclipse_entry", "eclipse_exit",
        )
        if trig.get("body_index") is not None:
            burn["trigger"]["body_index"] = int(trig["body_index"])
        elif trig.get("body") is not None and body_names:
            body_name = str(trig["body"]).strip().lower()
            idx = next((i for i, b in enumerate(body_names) if b.strip().lower() == body_name), None)
            if idx is not None:
                burn["trigger"]["body_index"] = idx
        elif _needs_body and body_names:
            idx = next((i for i, b in enumerate(body_names) if b.strip().lower() != "sun"), 0)
            burn["trigger"]["body_index"] = idx
        if trig.get("soi_radius_km") is not None:
            burn["trigger"]["soi_radius_km"] = float(trig["soi_radius_km"])
        elif trig["condition"] in ("soi_entry", "soi_exit"):
            _body_idx = burn["trigger"].get("body_index")
            _body_name = (body_names[_body_idx] if body_names and _body_idx is not None else None)
            _soi = resolve_soi_km(_body_name) if _body_name else 0.0
            if _soi > 0:
                burn["trigger"]["soi_radius_km"] = _soi
    elif epoch is not None:
        burn["epoch"] = float(epoch)
    else:
        burn["epoch"] = 0.0

    return burn


__all__ = [
    "SimulationResult",
    "list_models",
    "validate_equations",
    "is_cr3bp_builtin",
    "cr3bp_mu_for_system",
    "cr3bp_state_geometry",
    "generate_cr3bp_heteroclinic_connections",
    "generate_cr3bp_initial_condition",
    "generate_cr3bp_libration_points",
    "generate_cr3bp_center_manifold",
    "generate_cr3bp_center_manifold_map",
    "lift_cr3bp_center_manifold_map_point",
    "generate_cr3bp_orbit_family",
    "generate_cr3bp_manifold",
    "simulate_request",
]
