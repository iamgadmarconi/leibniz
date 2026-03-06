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
from .models import execute_model
from .native_gateway import list_models, require_native, validate_equations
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
