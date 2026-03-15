"""Simulation and dynamics orchestration helpers for server integrations."""

from __future__ import annotations

from typing import Any

import numpy as np

from .common import _dynamics_kind, _field, is_cr3bp_builtin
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
from .models import ModelExecution, execute_model
from .native_gateway import integrate_native_with_maneuvers, integrate_nbody_with_maneuvers, list_models, require_native, validate_equations
from .perturbations import build_perturbation_args
from .postprocess import to_simulation_result
from .state import prepare_initial_state
from .types import SimulationResult


def simulate_request(req: Any) -> SimulationResult:
    require_native()
    time_span = _field(req, "time_span")
    t_eval = np.linspace(time_span[0], time_span[1], int(_field(req, "num_points")))
    dynamics = _field(req, "dynamics")
    kind = _dynamics_kind(dynamics)

    y0 = prepare_initial_state(req)
    cfg = _field(req, "integrator")
    accel_diag_enabled, accel_diag_max_points = acceleration_diagnostics_request(req)

    is_cr3bp = (
        kind == "builtin"
        and str(_field(dynamics, "model_id", "")).lower() == "cr3bp"
    )
    cb = str(_field(req, "central_body")).lower()
    pert_kwargs = (
        {}
        if is_cr3bp
        else build_perturbation_args(req, cb, tuple(time_span))
    )

    maneuvers = _field(req, "maneuvers", None)
    if maneuvers and kind == "builtin" and y0 is not None:
        model_id = str(_field(dynamics, "model_id", "")).lower()
        if model_id in ("two_body", "cr3bp"):
            params = dict(_field(dynamics, "params"))
            if is_cr3bp:
                params["mu"] = cr3bp_mu_for_system(str(_field(dynamics, "system", "earth_moon")))
            burns = [
                {
                    "epoch": float(m.epoch if hasattr(m, "epoch") else m["epoch"]),
                    "delta_v": list(m.delta_v if hasattr(m, "delta_v") else m["delta_v"]),
                    "frame": str(getattr(m, "frame", "inertial") if hasattr(m, "frame") else m.get("frame", "inertial") if isinstance(m, dict) else "inertial"),
                }
                for m in maneuvers
            ]
            raw = integrate_native_with_maneuvers(
                model_id,
                params,
                y0,
                t_eval,
                burns,
                method=_field(cfg, "method"),
                rtol=_field(cfg, "rtol"),
                atol=_field(cfg, "atol"),
                max_step=_field(cfg, "max_step"),
                min_step=_field(cfg, "min_step"),
                max_steps=_field(cfg, "max_steps"),
                order=_field(cfg, "order"),
                steps_per_segment=max(2, int(_field(req, "num_points", 1000)) // max(1, len(burns) + 1)),
            )
            # Resample to uniform t_eval so trajectory/body ephemeris stay aligned
            raw_times, raw_states, raw_derivs, acc, rej, event_hit, event_time, event_state = raw
            dim = raw_states.shape[1]
            states_resampled = np.column_stack([
                np.interp(t_eval, raw_times, raw_states[:, i])
                for i in range(dim)
            ])
            derivs_resampled = np.column_stack([
                np.interp(t_eval, raw_times, raw_derivs[:, i])
                for i in range(dim)
            ])
            raw = (t_eval, states_resampled, derivs_resampled, acc, rej, event_hit, event_time, event_state)
            execution = ModelExecution(
                kind="builtin",
                is_cr3bp=is_cr3bp,
                cr3bp_system_id=str(_field(dynamics, "system", "earth_moon")) if is_cr3bp else None,
                nbody_physics_body_names=None,
                nbody_render_body_names=None,
                raw_result=raw,
            )
            return to_simulation_result(req=req, dynamics=dynamics, execution=execution)

    if maneuvers and kind == "nbody" and y0 is not None:
        from .models import _nbody_physics_body_names, _nbody_render_body_names, _resolve_body_mu
        from leibniz.astro import epoch_to_et, get_body_positions, load_kernels

        load_kernels()
        epoch_et = epoch_to_et(str(_field(dynamics, "epoch")))
        span_start, span_end = _field(req, "time_span")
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

        body_mus = np.array(
            [_resolve_body_mu(b) for b in body_names], dtype=np.float64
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
        sample_times_arr = np.array(sample_times_list, dtype=np.float64) - float(epoch_et)

        # For LVLH/VNB burns in n-body mode, compute the central body's state
        # at each burn epoch so the Rust side can compute the relative state.
        central = str(_field(req, "central_body", "earth")).strip().lower()
        central_idx = next((i for i, b in enumerate(body_names) if b.strip().lower() == central), None)
        central_positions = None
        if central_idx is not None:
            n_s = len(sample_times_list)
            central_positions = np.array(
                ephem["bodies"][body_names[central_idx]]["positions"], dtype=np.float64
            )  # (n_s, 3)

        def _burn_frame_origin(m_epoch: float, m_frame: str) -> list[float]:
            if m_frame == "inertial" or central_positions is None:
                return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            # Times relative to epoch_et (matching sample_times_arr)
            t_rel = m_epoch
            pos = [float(np.interp(t_rel, sample_times_arr, central_positions[:, k])) for k in range(3)]
            # Velocity via finite differences of position
            dt = 1.0  # 1-second central difference
            pos_p = [float(np.interp(t_rel + dt, sample_times_arr, central_positions[:, k])) for k in range(3)]
            pos_m = [float(np.interp(t_rel - dt, sample_times_arr, central_positions[:, k])) for k in range(3)]
            vel = [(pos_p[k] - pos_m[k]) / (2.0 * dt) for k in range(3)]
            return pos + vel

        burns = []
        for m in maneuvers:
            b_epoch = float(m.epoch if hasattr(m, "epoch") else m["epoch"])
            b_dv = list(m.delta_v if hasattr(m, "delta_v") else m["delta_v"])
            b_frame = str(getattr(m, "frame", "inertial") if hasattr(m, "frame") else m.get("frame", "inertial") if isinstance(m, dict) else "inertial")
            burns.append({
                "epoch": b_epoch,
                "delta_v": b_dv,
                "frame": b_frame,
                "frame_origin": _burn_frame_origin(b_epoch, b_frame),
            })
        raw = integrate_nbody_with_maneuvers(
            body_mus,
            body_positions_flat,
            sample_times_arr,
            len(body_names),
            y0,
            t_eval,
            burns,
            method=_field(cfg, "method"),
            rtol=_field(cfg, "rtol"),
            atol=_field(cfg, "atol"),
            max_step=_field(cfg, "max_step"),
            min_step=_field(cfg, "min_step"),
            max_steps=_field(cfg, "max_steps"),
            order=_field(cfg, "order"),
            steps_per_segment=max(2, int(_field(req, "num_points", 1000)) // max(1, len(burns) + 1)),
        )
        raw_times, raw_states, raw_derivs, acc, rej, event_hit, event_time, event_state = raw
        dim = raw_states.shape[1]
        states_resampled = np.column_stack([
            np.interp(t_eval, raw_times, raw_states[:, i])
            for i in range(dim)
        ])
        derivs_resampled = np.column_stack([
            np.interp(t_eval, raw_times, raw_derivs[:, i])
            for i in range(dim)
        ])
        raw = (t_eval, states_resampled, derivs_resampled, acc, rej, event_hit, event_time, event_state)
        execution = ModelExecution(
            kind="nbody",
            is_cr3bp=False,
            cr3bp_system_id=None,
            nbody_physics_body_names=body_names,
            nbody_render_body_names=render_body_names,
            raw_result=raw,
        )
        return to_simulation_result(req=req, dynamics=dynamics, execution=execution)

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
