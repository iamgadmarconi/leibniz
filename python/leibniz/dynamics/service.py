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
            _TIER3 = {"closest_approach", "soi_entry", "soi_exit", "eclipse_entry", "eclipse_exit"}
            for m in maneuvers:
                trig = getattr(m, "trigger", None) or (m.get("trigger") if isinstance(m, dict) else None)
                if trig:
                    cond = trig.condition if hasattr(trig, "condition") else trig.get("condition")
                    if cond in _TIER3:
                        raise ValueError(f"Event condition '{cond}' requires n-body dynamics mode")
            burns = [_serialize_burn(m, None) for m in maneuvers]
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
            *raw_parts, = raw
            raw_times, raw_states, raw_derivs, acc, rej, event_hit, event_time, event_state = raw_parts[:8]
            resolved_epochs = list(raw_parts[8]) if len(raw_parts) > 8 else None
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
            result = to_simulation_result(req=req, dynamics=dynamics, execution=execution)
            if resolved_epochs:
                result.resolved_maneuver_epochs = resolved_epochs
            return result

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
            burn = _serialize_burn(m, body_names)
            b_epoch = burn.get("epoch")
            b_frame = burn.get("frame", "inertial")
            if b_epoch is not None:
                burn["frame_origin"] = _burn_frame_origin(b_epoch, b_frame)
            burns.append(burn)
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
            central_body_index=central_idx,
            soi_radii=[_resolve_soi_km(b) for b in body_names],
        )
        *raw_parts_nb, = raw
        raw_times, raw_states, raw_derivs, acc, rej, event_hit, event_time, event_state = raw_parts_nb[:8]
        resolved_epochs_nb = list(raw_parts_nb[8]) if len(raw_parts_nb) > 8 else None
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
        result = to_simulation_result(req=req, dynamics=dynamics, execution=execution)
        if resolved_epochs_nb:
            result.resolved_maneuver_epochs = resolved_epochs_nb
        return result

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


# Parent body and orbital semi-major axis (km) for Hill sphere computation.
# Planets orbit the Sun; moons orbit their parent planet.
_ORBITAL_PARENTS: dict[str, tuple[str, float]] = {
    # Planets: (parent, sma_km)
    "mercury": ("sun", 57_909_050),
    "venus": ("sun", 108_208_000),
    "earth": ("sun", 149_597_871),
    "mars": ("sun", 227_939_200),
    "jupiter": ("sun", 778_479_000),
    "saturn": ("sun", 1_432_090_000),
    "uranus": ("sun", 2_867_043_000),
    "neptune": ("sun", 4_514_953_000),
    "pluto": ("sun", 5_906_376_272),
    # Earth moons
    "moon": ("earth", 384_400),
    # Mars moons
    "phobos": ("mars", 9_376),
    "deimos": ("mars", 23_463),
    # Jupiter moons
    "io": ("jupiter", 421_700),
    "europa": ("jupiter", 671_100),
    "ganymede": ("jupiter", 1_070_400),
    "callisto": ("jupiter", 1_882_700),
    "amalthea": ("jupiter", 181_366),
    # Saturn moons
    "mimas": ("saturn", 185_539),
    "enceladus": ("saturn", 238_042),
    "tethys": ("saturn", 294_672),
    "dione": ("saturn", 377_415),
    "rhea": ("saturn", 527_068),
    "titan": ("saturn", 1_221_870),
    "iapetus": ("saturn", 3_560_820),
    # Uranus moons
    "miranda": ("uranus", 129_390),
    "ariel": ("uranus", 190_900),
    "umbriel": ("uranus", 266_000),
    "titania": ("uranus", 436_300),
    "oberon": ("uranus", 583_500),
    # Neptune moons
    "triton": ("neptune", 354_759),
}


def _resolve_soi_km(body_name: str | None) -> float:
    """Compute SOI radius (km) via Hill sphere: R ≈ a * (mu_body / (3 * mu_parent))^(1/3)."""
    if not body_name:
        return 0.0
    key = body_name.strip().lower()
    try:
        from leibniz.astro.catalog import BODY_CATALOG
        # Check catalog's explicit soi_km first
        entry = BODY_CATALOG.get(key)
        if entry and entry.soi_km > 0:
            return entry.soi_km
        # Compute from Hill sphere
        if key in _ORBITAL_PARENTS and entry and entry.mu > 0:
            parent_name, sma = _ORBITAL_PARENTS[key]
            parent = BODY_CATALOG.get(parent_name)
            if parent and parent.mu > 0:
                return sma * (entry.mu / (3.0 * parent.mu)) ** (1.0 / 3.0)
    except Exception:
        pass
    return 0.0


def _serialize_burn(m, body_names: list[str] | None = None) -> dict:
    """Serialize a maneuver (Pydantic model or dict) into a dict for the Rust FFI."""
    if isinstance(m, dict):
        epoch = m.get("epoch")
        delta_v = list(m.get("delta_v", [0, 0, 0]))
        frame = m.get("frame", "inertial")
        trigger = m.get("trigger")
    else:
        epoch = getattr(m, "epoch", None)
        delta_v = list(getattr(m, "delta_v", [0, 0, 0]))
        frame = str(getattr(m, "frame", "inertial"))
        trigger = getattr(m, "trigger", None)

    burn: dict = {"delta_v": delta_v, "frame": frame}

    if trigger is not None:
        # Event-triggered burn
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
        # Resolve body_index for Tier 3 events that need it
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
            # Default: use the first non-sun body (typically the central body)
            idx = next((i for i, b in enumerate(body_names) if b.strip().lower() != "sun"), 0)
            burn["trigger"]["body_index"] = idx
        if trig.get("soi_radius_km") is not None:
            burn["trigger"]["soi_radius_km"] = float(trig["soi_radius_km"])
        elif trig["condition"] in ("soi_entry", "soi_exit"):
            # Auto-resolve SOI radius from the body catalog
            _body_idx = burn["trigger"].get("body_index")
            _body_name = (body_names[_body_idx] if body_names and _body_idx is not None else None)
            _soi = _resolve_soi_km(_body_name)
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
