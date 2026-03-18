"""Orchestration layer for objective-based maneuver planning.

Resolves body names, loads ephemeris data, converts units, and calls
the native Rust objective planner.
"""

from __future__ import annotations

from typing import Any

from leibniz.astro.catalog import resolve_soi_km
from leibniz.native import NativeBackend
from leibniz.types import ObjectivePlanRequest, ListRecipesRequest


def plan_objective(req: ObjectivePlanRequest) -> dict:
    """Plan a maneuver to achieve the given objective.

    Parameters
    ----------
    req : ObjectivePlanRequest
        Must contain: objective, context (state, epoch, mu, dynamics_mode),
        optional: constraints, strategy, body_ephemerides.

    Returns
    -------
    dict with keys: burns, total_delta_v, converged, recipe_used, steps.
    """
    native = NativeBackend.get()
    objective_dict = _build_objective_dict(req.objective)
    body_names = req.body_names or []
    _resolve_condition_params(objective_dict, body_names)
    context_dict = _build_context_dict(req)
    constraints_dict = _build_constraints_dict(req.constraints)
    strategy = req.strategy or "auto"

    try:
        result = native.plan_objective(objective_dict, context_dict, constraints_dict, strategy)
    except Exception as exc:
        msg = str(exc)
        raise ValueError(f"Planning failed: {msg}") from exc
    return result


def list_recipes(req: ListRecipesRequest) -> list[dict]:
    """List available recipes for the given objective and context.

    Returns
    -------
    list of dicts with keys: name, description, score.
    """
    native = NativeBackend.get()
    objective_dict = _build_objective_dict(req.objective)
    body_names: list[str] = []
    _resolve_condition_params(objective_dict, body_names)
    context_dict = _build_context_dict(req)
    return native.list_available_recipes(objective_dict, context_dict)


# ---------------------------------------------------------------------------
# Internal builders
# ---------------------------------------------------------------------------

def _build_objective_dict(obj: Any) -> dict:
    """Convert a Pydantic objective model to a plain dict for native FFI."""
    if isinstance(obj, dict):
        return {k: v for k, v in obj.items() if v is not None}
    # Pydantic model: use model_dump, strip None values
    if hasattr(obj, "model_dump"):
        return obj.model_dump(exclude_none=True)
    # Fallback: vars, strip None
    return {k: v for k, v in vars(obj).items() if v is not None}


def _resolve_condition_params(obj: dict, body_names: list[str]) -> None:
    """Resolve soi_radius_km and sun_index for wait_for conditions when missing."""
    if not obj or not isinstance(obj, dict):
        return
    if obj.get("type") == "wait_for":
        cond = obj.get("condition")
        if cond in ("soi_entry", "soi_exit") and "soi_radius_km" not in obj:
            body_idx = obj.get("body_index", 0)
            body_name = (
                body_names[body_idx]
                if body_names and 0 <= body_idx < len(body_names)
                else None
            )
            soi = resolve_soi_km(body_name) if body_name else 0.0
            obj["soi_radius_km"] = soi if soi > 0 else 925000.0  # Earth SOI fallback
        if cond in ("eclipse_entry", "eclipse_exit") and "sun_index" not in obj:
            sun_idx = 0
            if body_names:
                sun_idx = next(
                    (i for i, b in enumerate(body_names) if str(b).strip().lower() == "sun"),
                    0,
                )
            obj["sun_index"] = sun_idx
    if obj.get("type") == "sequence":
        for sub in obj.get("objectives") or []:
            _resolve_condition_params(sub, body_names)


def _build_context_dict(req: ObjectivePlanRequest | ListRecipesRequest) -> dict:
    """Build the planning context dict from the request."""
    ctx: dict[str, Any] = {}
    is_plan = isinstance(req, ObjectivePlanRequest)

    # State — convert Keplerian to Cartesian if needed
    state = list(req.initial_state)

    state_type = req.state_type if is_plan else "cartesian"
    if state_type == "keplerian" and len(state) == 6:
        mu = float(req.mu)
        from leibniz.dynamics.state import coe_to_cartesian
        state = coe_to_cartesian(
            state[0], state[1], state[2], state[3], state[4], state[5], mu
        )

    ctx["state"] = state
    ctx["epoch"] = float(req.epoch)
    ctx["mu"] = float(req.mu)

    dynamics_mode = req.dynamics_mode or "two_body"
    ctx["dynamics_mode"] = dynamics_mode

    if dynamics_mode == "cr3bp" and is_plan:
        mu_star = req.mu_star
        ctx["mu_star"] = float(mu_star) if mu_star is not None else 0.0

    if req.central_body_radius is not None:
        ctx["central_body_radius"] = float(req.central_body_radius)

    if not is_plan:
        return ctx

    # Below: fields only on ObjectivePlanRequest
    # Auto-detect bodies referenced in the objective and load ephemeris
    objective = req.objective
    obj_dict = _build_objective_dict(objective) if objective else {}
    referenced = _collect_referenced_bodies(obj_dict)
    if referenced:
        epoch_str = req.epoch_iso
        body_names_list = req.body_names or []
        cb_name = None
        if req.central_body:
            cb_name = str(req.central_body).lower()
        if not cb_name and body_names_list:
            cb_name = next((b for b in body_names_list if b.lower() != "sun"), "earth")
        max_window = _max_time_window(obj_dict)
        tables = _build_body_ephemeris_tables(
            referenced, ctx["epoch"], epoch_str,
            central_body=cb_name, max_window_s=max_window,
        )
        if tables:
            ctx["body_ephemerides"] = tables

    if req.prior_burns:
        ctx["prior_burns"] = [
            {"epoch": float(b.epoch), "delta_v": list(b.delta_v)}
            for b in req.prior_burns
        ]

    return ctx


def _build_constraints_dict(constraints: Any) -> dict:
    """Build constraints dict from the request."""
    if constraints is None:
        return {}
    if isinstance(constraints, dict):
        return constraints
    if hasattr(constraints, "model_dump"):
        return constraints.model_dump(exclude_none=True)
    return vars(constraints)


def _collect_referenced_bodies(obj: dict) -> list[str]:
    """Walk an objective dict tree and collect body names referenced by
    body-relative objectives (match_plane, rendezvous, etc.)."""
    bodies: list[str] = []
    if not obj or not isinstance(obj, dict):
        return bodies
    body = obj.get("body")
    if body and isinstance(body, str) and body.strip():
        bodies.append(body.strip().lower())
    # Recurse into sequence sub-objectives
    for sub in obj.get("objectives") or []:
        bodies.extend(_collect_referenced_bodies(sub))
    return list(dict.fromkeys(bodies))  # deduplicate, preserve order


def _max_time_window(obj: dict) -> float:
    """Extract the largest time span (seconds) from an objective dict tree.

    Scans for ``window`` entries (with ``earliest``/``latest``) and
    ``tof_bounds`` and returns the maximum span found. Falls back to
    30 days if nothing is found.
    """
    best = 0.0
    if not obj or not isinstance(obj, dict):
        return 30.0 * 86400.0
    w = obj.get("window")
    if isinstance(w, dict):
        span = float(w.get("latest", 0)) - float(w.get("earliest", 0))
        best = max(best, span)
    for key in ("latest_days", "latest"):
        v = obj.get(key)
        if v is not None:
            best = max(best, float(v) * (86400.0 if "days" in key else 1.0))
    for sub in obj.get("objectives") or []:
        best = max(best, _max_time_window(sub))
    return best if best > 0 else 30.0 * 86400.0


def _build_body_ephemeris_tables(
    body_names: list[str],
    epoch_offset: float,
    epoch_iso: str | None,
    central_body: str | None = None,
    max_window_s: float = 0.0,
) -> list[dict]:
    """Build ephemeris tables for the given bodies, relative to the central body."""
    import numpy as np

    try:
        from leibniz.ephemeris import EphemerisService
        svc = EphemerisService.get()
        svc.load_kernels()
    except Exception:
        return []

    if epoch_iso:
        base_et = svc.epoch_to_et(epoch_iso)
    else:
        base_et = 0.0

    min_half = 15.0 * 86400.0
    half_window = max(min_half, max_window_s * 0.6)
    start_et = base_et + epoch_offset - min_half
    end_et = base_et + epoch_offset + half_window
    n_samples = max(500, int(half_window / 3600))
    sample_times_et = np.linspace(start_et, end_et, n_samples, dtype=np.float64).tolist()

    cb = (central_body or "earth").lower()
    observer = cb if cb != "sun" else "sun"

    try:
        tables = svc.build_ephemeris_tables(body_names, sample_times_et, observer=observer)
    except Exception:
        return []

    # Convert absolute ET to relative time (0 = mission start)
    mission_origin_et = base_et + epoch_offset
    for table in tables:
        table["times_et"] = [t - mission_origin_et for t in table["times_et"]]

    return tables


def _serialize_body_ephemeris(body: Any) -> dict:
    """Serialize a body ephemeris entry for native FFI."""
    if isinstance(body, dict):
        return body
    return {
        "body_id": str(getattr(body, "body_id", "")),
        "mu": float(getattr(body, "mu", 0.0)),
        "radius_km": float(getattr(body, "radius_km", 0.0)),
        "min_flyby_altitude_km": float(getattr(body, "min_flyby_altitude_km", 200.0)),
        "times_et": list(getattr(body, "times_et", [])),
        "positions": list(getattr(body, "positions", [])),
        "velocities": list(getattr(body, "velocities", [])),
    }
