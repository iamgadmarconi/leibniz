from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable

import numpy as np

from leibniz.astro import BODY_CATALOG, epoch_to_et, get_body_positions, load_kernels
from leibniz.astro.asteroids import ASTEROID_BODY_CATALOG, ASTEROID_PHYSICS_BODIES, ASTEROID_RENDER_BODIES
from leibniz.astro.comets import COMET_BODY_CATALOG, COMET_PHYSICS_BODIES, COMET_RENDER_BODIES

from .common import _field
from .cr3bp import _cr3bp_mu_for_system
from .diagnostics import cap_max_steps_for_diagnostics
from .native_gateway import integrate_jit, integrate_native, integrate_nbody

# Must match native/core MAX_NBODY_POSITION_SCALARS (body_positions_flat length limit)
_MAX_NBODY_POSITION_SCALARS = 50_000_000


@dataclass(slots=True)
class ModelExecution:
    kind: str
    is_cr3bp: bool
    cr3bp_system_id: str | None
    nbody_physics_body_names: list[str] | None
    nbody_render_body_names: list[str] | None
    raw_result: Any


def _dedupe_body_names(body_names: list[str]) -> list[str]:
    return list(dict.fromkeys(str(name).strip().lower() for name in body_names if str(name).strip()))


def _resolve_body_mu(body_name: str) -> float:
    entry = BODY_CATALOG.get(body_name) or ASTEROID_BODY_CATALOG.get(body_name)
    if entry is None:
        raise ValueError(f"unknown body '{body_name}' in n-body model")
    return float(entry.mu)


def _base_nbody_body_names(req: Any, dynamics: Any) -> list[str]:
    body_names = [str(b).lower() for b in _field(dynamics, "bodies")]
    cb = str(_field(req, "central_body")).lower()
    if cb in BODY_CATALOG and cb not in body_names:
        body_names.append(cb)
    if "sun" not in body_names:
        body_names.insert(0, "sun")
    return _dedupe_body_names(body_names)


def _nbody_physics_body_names(req: Any, dynamics: Any) -> list[str]:
    body_names = _base_nbody_body_names(req, dynamics)
    if _field(req, "include_asteroid_physics", False):
        body_names.extend(ASTEROID_PHYSICS_BODIES)
    if _field(req, "include_comet_physics", False):
        body_names.extend(COMET_PHYSICS_BODIES)
    return _dedupe_body_names(body_names)


def _nbody_render_body_names(req: Any, dynamics: Any) -> list[str]:
    body_names = _base_nbody_body_names(req, dynamics)
    if _field(req, "render_asteroids", False):
        body_names.extend(ASTEROID_RENDER_BODIES)
    if _field(req, "render_comets", False):
        body_names.extend(COMET_RENDER_BODIES)
    return _dedupe_body_names(body_names)


def _simulate_builtin(
    req: Any,
    dynamics: Any,
    y0: np.ndarray,
    t_eval: np.ndarray,
    cfg: Any,
    pert_kwargs: dict[str, Any],
    accel_diag_enabled: bool,
    accel_diag_max_points: int,
) -> ModelExecution:
    is_cr3bp = str(_field(dynamics, "model_id", "")).lower() == "cr3bp"
    cr3bp_system_id = _field(dynamics, "system", None) if is_cr3bp else None
    if is_cr3bp:
        cr3bp_system_id = cr3bp_system_id or "earth_moon"
    params = dict(_field(dynamics, "params"))
    if is_cr3bp:
        params["mu"] = _cr3bp_mu_for_system(str(cr3bp_system_id))
    max_steps = int(_field(cfg, "max_steps"))
    if accel_diag_enabled:
        max_steps = cap_max_steps_for_diagnostics(max_steps, len(y0))
    raw_result = integrate_native(
        str(_field(dynamics, "model_id")),
        params,
        y0,
        t_eval,
        method=_field(cfg, "method"),
        rtol=_field(cfg, "rtol"),
        atol=_field(cfg, "atol"),
        max_step=_field(cfg, "max_step"),
        min_step=_field(cfg, "min_step"),
        max_steps=max_steps,
        order=_field(cfg, "order"),
        return_accel_diagnostics=accel_diag_enabled,
        diag_max_points=accel_diag_max_points,
        **pert_kwargs,
    )
    return ModelExecution(
        kind="builtin",
        is_cr3bp=is_cr3bp,
        cr3bp_system_id=str(cr3bp_system_id) if cr3bp_system_id is not None else None,
        nbody_physics_body_names=None,
        nbody_render_body_names=None,
        raw_result=raw_result,
    )


def _simulate_custom(
    req: Any,
    dynamics: Any,
    y0: np.ndarray,
    t_eval: np.ndarray,
    cfg: Any,
    pert_kwargs: dict[str, Any],
    accel_diag_enabled: bool,
    accel_diag_max_points: int,
) -> ModelExecution:
    del req, pert_kwargs, accel_diag_enabled, accel_diag_max_points
    raw_result = integrate_jit(
        list(_field(dynamics, "equations")),
        dict(_field(dynamics, "constants")),
        y0,
        t_eval,
        method=_field(cfg, "method"),
        rtol=_field(cfg, "rtol"),
        atol=_field(cfg, "atol"),
        max_step=_field(cfg, "max_step"),
        min_step=_field(cfg, "min_step"),
        max_steps=_field(cfg, "max_steps"),
        order=_field(cfg, "order"),
    )
    return ModelExecution(
        kind="custom",
        is_cr3bp=False,
        cr3bp_system_id=None,
        nbody_physics_body_names=None,
        nbody_render_body_names=None,
        raw_result=raw_result,
    )


def _simulate_nbody_bodies_only(
    req: Any,
    dynamics: Any,
    t_eval: np.ndarray,
) -> ModelExecution:
    """Solar-system-only: no satellite propagation, just body ephemeris."""
    render_body_names = _nbody_render_body_names(req, dynamics)
    times_arr = np.array(t_eval, dtype=np.float64)
    states_arr = np.array([], dtype=np.float64).reshape(0, 6)
    derivs_arr = np.array([], dtype=np.float64).reshape(0, 6)

    raw_result = (times_arr, states_arr, derivs_arr, 0, 0)
    return ModelExecution(
        kind="nbody",
        is_cr3bp=False,
        cr3bp_system_id=None,
        nbody_physics_body_names=None,
        nbody_render_body_names=render_body_names,
        raw_result=raw_result,
    )


def _simulate_nbody(
    req: Any,
    dynamics: Any,
    y0: np.ndarray,
    t_eval: np.ndarray,
    cfg: Any,
    pert_kwargs: dict[str, Any],
    accel_diag_enabled: bool,
    accel_diag_max_points: int,
) -> ModelExecution:
    load_kernels()
    epoch_et = epoch_to_et(str(_field(dynamics, "epoch")))
    span_start, span_end = _field(req, "time_span")
    span_duration = span_end - span_start
    span_days = span_duration / 86400.0
    body_names = _nbody_physics_body_names(req, dynamics)
    n_bodies = len(body_names)
    interval_s = max(600.0, 600.0 * (span_days**0.5))
    max_n_samples = max(1, _MAX_NBODY_POSITION_SCALARS // (n_bodies * 3))
    n_samples = min(max(1000, int(span_duration / interval_s)), max_n_samples)
    render_body_names = _nbody_render_body_names(req, dynamics)
    cb = str(_field(req, "central_body")).lower()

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

    nbody_pert_list = pert_kwargs.get("perturbations", None)
    rot_mats = pert_kwargs.get("rot_matrices_flat", None)
    rot_times = pert_kwargs.get("rot_sample_times", None)
    sun_index = body_names.index("sun") if "sun" in body_names else None
    cb_index = body_names.index(cb) if cb in body_names else None

    max_steps = int(_field(cfg, "max_steps"))
    if accel_diag_enabled:
        max_steps = cap_max_steps_for_diagnostics(max_steps, len(y0))

    raw_result = integrate_nbody(
        body_mus,
        body_positions_flat,
        sample_times_arr,
        len(body_names),
        y0,
        t_eval,
        method=_field(cfg, "method"),
        rtol=_field(cfg, "rtol"),
        atol=_field(cfg, "atol"),
        max_step=_field(cfg, "max_step"),
        min_step=_field(cfg, "min_step"),
        max_steps=max_steps,
        perturbations=nbody_pert_list,
        sun_body_index=sun_index,
        central_body_index=cb_index,
        rot_matrices_flat=rot_mats,
        rot_sample_times=rot_times,
        return_accel_diagnostics=accel_diag_enabled,
        diag_max_points=accel_diag_max_points,
    )

    return ModelExecution(
        kind="nbody",
        is_cr3bp=False,
        cr3bp_system_id=None,
        nbody_physics_body_names=body_names,
        nbody_render_body_names=render_body_names,
        raw_result=raw_result,
    )


_HANDLERS: dict[str, Callable[..., ModelExecution]] = {
    "builtin": _simulate_builtin,
    "custom": _simulate_custom,
    "nbody": _simulate_nbody,
}


def execute_model(
    req: Any,
    dynamics: Any,
    kind: str,
    y0: np.ndarray | None,
    t_eval: np.ndarray,
    cfg: Any,
    pert_kwargs: dict[str, Any],
    accel_diag_enabled: bool,
    accel_diag_max_points: int,
) -> ModelExecution:
    if kind == "nbody" and y0 is None:
        return _simulate_nbody_bodies_only(req=req, dynamics=dynamics, t_eval=t_eval)
    handler = _HANDLERS.get(kind)
    if handler is None:
        raise ValueError("invalid dynamics type")
    return handler(
        req=req,
        dynamics=dynamics,
        y0=y0,
        t_eval=t_eval,
        cfg=cfg,
        pert_kwargs=pert_kwargs,
        accel_diag_enabled=accel_diag_enabled,
        accel_diag_max_points=accel_diag_max_points,
    )
