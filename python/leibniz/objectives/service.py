"""Orchestration layer for objective-based maneuver planning.

Resolves body names, loads ephemeris data, converts units, and calls
the native Rust objective planner.
"""

from __future__ import annotations

from typing import Any

from ..dynamics.native_gateway import require_native
from ..dynamics.service import _resolve_soi_km


def plan_objective(req: Any) -> dict:
    """Plan a maneuver to achieve the given objective.

    Parameters
    ----------
    req : ObjectivePlanRequest (Pydantic model or dict-like)
        Must contain: objective, context (state, epoch, mu, dynamics_mode),
        optional: constraints, strategy, body_ephemerides.

    Returns
    -------
    dict with keys: burns, total_delta_v, converged, recipe_used, steps.
    """
    require_native()
    from leibniz._native import plan_objective as _native_plan

    objective_dict = _build_objective_dict(req.objective)
    body_names = getattr(req, "body_names", None) or []
    _resolve_condition_params(objective_dict, body_names)
    context_dict = _build_context_dict(req)
    constraints_dict = _build_constraints_dict(getattr(req, "constraints", None))
    strategy = getattr(req, "strategy", "auto") or "auto"

    try:
        result = _native_plan(objective_dict, context_dict, constraints_dict, strategy)
    except Exception as exc:
        # Catch native panics (pyo3_runtime.PanicException) and convert to a
        # structured error result instead of crashing the server.
        msg = str(exc)
        raise ValueError(f"Planning failed: {msg}") from exc
    return result


def list_recipes(req: Any) -> list[dict]:
    """List available recipes for the given objective and context.

    Returns
    -------
    list of dicts with keys: name, description, score.
    """
    require_native()
    from leibniz._native import list_available_recipes as _native_list

    objective_dict = _build_objective_dict(req.objective)
    body_names = getattr(req, "body_names", None) or []
    _resolve_condition_params(objective_dict, body_names)
    context_dict = _build_context_dict(req)
    return _native_list(objective_dict, context_dict)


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
            soi = _resolve_soi_km(body_name)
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


def _build_context_dict(req: Any) -> dict:
    """Build the planning context dict from the request."""
    ctx: dict[str, Any] = {}

    # State — convert Keplerian to Cartesian if needed
    state = getattr(req, "initial_state", None) or getattr(req, "state", [0] * 6)
    if hasattr(state, "tolist"):
        state = state.tolist()
    state = list(state)

    state_type = getattr(req, "state_type", "cartesian") or "cartesian"
    if state_type == "keplerian" and len(state) == 6:
        mu = float(getattr(req, "mu", 398600.4418))
        from leibniz.dynamics.state import _coe_to_cartesian
        state = _coe_to_cartesian(
            state[0], state[1], state[2], state[3], state[4], state[5], mu
        )

    ctx["state"] = state

    ctx["epoch"] = float(getattr(req, "epoch", 0.0))
    ctx["mu"] = float(getattr(req, "mu", 398600.4418))

    dynamics_mode = getattr(req, "dynamics_mode", "two_body") or "two_body"
    ctx["dynamics_mode"] = dynamics_mode

    if dynamics_mode == "cr3bp":
        ctx["mu_star"] = float(getattr(req, "mu_star", 0.0))

    central_body_radius = getattr(req, "central_body_radius", None)
    if central_body_radius is not None:
        ctx["central_body_radius"] = float(central_body_radius)

    # Body ephemerides — build from SPICE if body-relative objectives are present
    body_eph = getattr(req, "body_ephemerides", None)
    if body_eph:
        ctx["body_ephemerides"] = [_serialize_body_ephemeris(b) for b in body_eph]
    else:
        # Auto-detect bodies referenced in the objective and load ephemeris
        objective = getattr(req, "objective", None)
        obj_dict = _build_objective_dict(objective) if objective else {}
        referenced = _collect_referenced_bodies(obj_dict)
        if referenced:
            epoch_str = getattr(req, "epoch_iso", None)
            # Determine central body from body_names (first entry) or form
            body_names_list = getattr(req, "body_names", None) or []
            cb_name = None
            # In n-body mode, central_body comes from the form
            for attr in ("central_body", "central_body_name"):
                v = getattr(req, attr, None)
                if v:
                    cb_name = str(v).lower()
                    break
            if not cb_name and body_names_list:
                # Use the first non-sun body as likely central body
                cb_name = next((b for b in body_names_list if b.lower() != "sun"), "earth")
            max_window = _max_time_window(obj_dict)
            tables = _build_body_ephemeris_tables(
                referenced, ctx["epoch"], epoch_str,
                central_body=cb_name, max_window_s=max_window,
            )
            if tables:
                ctx["body_ephemerides"] = tables

    # Prior burns (existing maneuvers to propagate through before planning)
    prior_burns = getattr(req, "prior_burns", None)
    if prior_burns:
        ctx["prior_burns"] = [
            {"epoch": float(b.get("epoch", 0) if isinstance(b, dict) else getattr(b, "epoch", 0)),
             "delta_v": list(b.get("delta_v", [0, 0, 0]) if isinstance(b, dict) else getattr(b, "delta_v", [0, 0, 0]))}
            for b in prior_burns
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
    """Build ephemeris tables for the given bodies, relative to the central body.

    States are computed as (body - central_body) so they're in the same
    frame as the spacecraft's Earth-centered (or other body-centered) state.
    """
    import numpy as np

    try:
        from leibniz.astro import BODY_CATALOG, epoch_to_et, get_body_state, load_kernels
        load_kernels()
    except Exception:
        return []

    # Determine ET epoch
    if epoch_iso:
        base_et = epoch_to_et(epoch_iso)
    else:
        base_et = 0.0  # J2000

    # Time window: cover the objective's time span (or 30 days minimum),
    # with padding on both sides.
    min_half = 15.0 * 86400.0  # 15 days minimum
    half_window = max(min_half, max_window_s * 0.6)
    start_et = base_et + epoch_offset - min_half
    end_et = base_et + epoch_offset + half_window
    n_samples = max(500, int(half_window / 3600))  # at least 1 sample/hour
    sample_times_et = np.linspace(start_et, end_et, n_samples)

    # The planning context uses relative time (0 = mission start at
    # base_et + epoch_offset). Convert the time axis so that
    # table.state_at(0.0) returns the body state at mission start.
    mission_origin_et = base_et + epoch_offset
    sample_times_rel = (sample_times_et - mission_origin_et).tolist()

    cb = (central_body or "earth").lower()

    tables = []
    for body_id in body_names:
        if body_id not in BODY_CATALOG:
            continue
        entry = BODY_CATALOG[body_id]
        try:
            positions: list[float] = []
            velocities: list[float] = []
            for et in sample_times_et:
                body_state = get_body_state(body_id, float(et))
                # Compute state relative to central body
                if cb and cb != "sun" and cb in BODY_CATALOG:
                    cb_state = get_body_state(cb, float(et))
                    rel = [float(body_state[i]) - float(cb_state[i]) for i in range(6)]
                else:
                    rel = [float(v) for v in body_state]
                positions.extend(rel[:3])
                velocities.extend(rel[3:])
            tables.append({
                "body_id": body_id,
                "mu": float(entry.mu),
                "radius_km": float(entry.radius_km),
                "min_flyby_altitude_km": float(getattr(entry, "min_flyby_altitude_km", 200.0)),
                "times_et": sample_times_rel,
                "positions": positions,
                "velocities": velocities,
            })
        except Exception:
            pass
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
