"""Objective-based maneuver planning routes."""

import logging

from fastapi import APIRouter

from leibniz.api.elements import KeplerianElements, to_cartesian
import leibniz._native as _native

from leibniz.core.ephemeris import EphemerisService
from leibniz.types.requests.maneuvers import ListRecipesRequest, ObjectivePlanRequest
from leibniz.types.responses.maneuvers import ListRecipesResponse, ObjectivePlanResponse
from leibniz.types.models.maneuvers import PlannedBurn, RecipeInfo, StepResult
from leibniz.types.models.state import DeltaV
from leibniz.types.models.epoch import Epoch
from leibniz.types.models.frames import ReferenceFrame, StateType

from ..errors import handle_error

logger = logging.getLogger(__name__)

router = APIRouter(prefix="/api/objective", tags=["objectives"])

# Seconds per day, used for default ephemeris time span.
_SECONDS_PER_DAY = 86_400.0


def _collect_objective_bodies(obj_dict: dict) -> set[str]:
    """Recursively extract body names referenced in an objective dict."""
    bodies: set[str] = set()
    body = obj_dict.get("body")
    if isinstance(body, str) and body:
        bodies.add(body)
    for sub in obj_dict.get("objectives", []):
        bodies |= _collect_objective_bodies(sub)
    return bodies


def _flatten_epochs(obj: object) -> object:
    """Recursively convert Epoch dicts ``{value, unit}`` to bare floats."""
    if isinstance(obj, dict):
        if "value" in obj and "unit" in obj and len(obj) == 2:
            return obj["value"]
        return {k: _flatten_epochs(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_flatten_epochs(v) for v in obj]
    return obj


def _offset_windows(obj: object, epoch_offset: float) -> object:
    """Recursively add *epoch_offset* to ``window.earliest / window.latest``.

    The frontend computes windows as offsets from simulation start (epoch=0).
    This shifts them to absolute ET so the Rust planner and ephemeris tables
    share the same time coordinate.
    """
    if isinstance(obj, dict):
        if "earliest" in obj and "latest" in obj and len(obj) == 2:
            return {
                "earliest": obj["earliest"] + epoch_offset,
                "latest": obj["latest"] + epoch_offset,
            }
        return {k: _offset_windows(v, epoch_offset) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_offset_windows(v, epoch_offset) for v in obj]
    return obj


@router.post("/plan")
@handle_error
def objective_plan(req: ObjectivePlanRequest):
    sv = req.initial_state.state_vector if req.initial_state else None
    if sv is not None and req.state_type == StateType.KEPLERIAN:
        elems = KeplerianElements(
            a=sv[0], e=sv[1], i_deg=sv[2],
            raan_deg=sv[3], aop_deg=sv[4], ta_deg=sv[5],
        )
        cart = to_cartesian(elems, req.mu)
        sv = cart.to_list()
        logger.info("  keplerian→cartesian: %s", [round(x, 4) for x in sv])

    epoch = req.epoch.value if req.epoch else 0.0

    context = {
        "state": sv,
        "state_type": "cartesian",
        "dynamics_mode": req.dynamics_mode,
        "mu": req.mu,
        "epoch": epoch,
    }
    if req.central_body:
        context["central_body"] = req.central_body
    if req.central_body_radius:
        context["central_body_radius"] = req.central_body_radius
    if req.body_names:
        context["body_names"] = req.body_names
    if req.mu_star is not None:
        context["mu_star"] = req.mu_star

    objective_dict = _flatten_epochs(req.objective.model_dump())
    # The frontend sends window times as offsets from simulation start (epoch=0).
    # Shift to absolute ET so the planner and ephemeris share the same timeline.
    if epoch != 0.0:
        objective_dict = _offset_windows(objective_dict, epoch)
    constraints_dict = _flatten_epochs(req.constraints.model_dump()) if req.constraints else {}

    # Resolve the spacecraft reference frame so ephemeris tables are queried in
    # the same frame.  StateVector defaults to J2000 when the frontend sends a
    # bare array, so this is safe even without an explicit frame in the request.
    sc_frame = req.initial_state.frame if req.initial_state else ReferenceFrame.J2000

    # Build ephemeris tables for bodies referenced by the objective or context.
    all_bodies = set(req.body_names or []) | _collect_objective_bodies(objective_dict)
    if all_bodies:
        try:
            ephemeris = EphemerisService.get()
            observer = req.central_body or "sun"
            span = 180 * _SECONDS_PER_DAY  # 180 days default coverage
            sample_times = ephemeris.compute_sample_times(epoch, epoch + span)
            logger.info("  [FRAME-DIAG] building ephemeris tables:")
            logger.info("    observer=%s  frame=%s  epoch_range=[%.1f..%.1f] (%d pts)",
                        observer, sc_frame.value, sample_times[0], sample_times[-1], len(sample_times))
            logger.info("    bodies=%s  central_body=%s  dynamics=%s  mu=%.4f",
                        all_bodies, req.central_body, req.dynamics_mode, req.mu)
            tables = ephemeris.build_ephemeris_tables(
                list(all_bodies), sample_times, observer=observer, frame=sc_frame,
            )
            if tables:
                context["body_ephemerides"] = tables
                for t in tables:
                    pos0 = t["positions"][:3] if t["positions"] else [0, 0, 0]
                    vel0 = t["velocities"][:3] if t.get("velocities") else [0, 0, 0]
                    r_mag = sum(x**2 for x in pos0) ** 0.5
                    v_mag = sum(x**2 for x in vel0) ** 0.5
                    logger.info("    table '%s': mu=%.4f radius=%.1f km  state@t0: pos=%s |r|=%.1f  vel=%s |v|=%.4f",
                                t["body_id"], t["mu"], t["radius_km"],
                                [round(x, 2) for x in pos0], r_mag,
                                [round(x, 4) for x in vel0], v_mag)
        except Exception:
            logger.warning("Failed to build ephemeris tables for %s", all_bodies, exc_info=True)

    logger.info("objective_plan: objective=%s", objective_dict)
    logger.info("  context: state=%s state_type=%s mu=%.4f dynamics=%s central_body=%s radius=%s",
                context.get("state"), context.get("state_type"), context.get("mu", 0),
                context.get("dynamics_mode"), context.get("central_body"),
                context.get("central_body_radius"))
    if constraints_dict:
        logger.info("  constraints: %s", constraints_dict)

    result = _native.plan_objective(
        objective_dict, context, constraints_dict, req.strategy,
    )

    logger.info("  result: converged=%s recipe=%s total_dv=%.6f n_burns=%d n_steps=%d",
                result.converged, result.recipe_used,
                result.total_delta_v, len(result.burns),
                len(result.steps))
    for i, b in enumerate(result.burns):
        logger.info("  burn[%d]: epoch=%.2f delta_v=%s magnitude=%.6f",
                     i, b.epoch, b.delta_v, b.magnitude)
    for i, s in enumerate(result.steps):
        logger.info("  step[%d]: label=%s delta_v=%s n_burns=%d",
                     i, s.label, s.delta_v, s.n_burns)

    # Convert to dict for JSON serialization — frontend expects flat epoch (float),
    # delta_v (array), and magnitude (float) per burn.
    return result.to_dict()


@router.post("/recipes")
@handle_error
def objective_recipes(req: ListRecipesRequest):
    context = {
        "state": req.initial_state.state_vector if req.initial_state else None,
        "state_type": "cartesian",
        "dynamics_mode": req.dynamics_mode,
        "mu": req.mu,
    }
    if req.epoch:
        context["epoch"] = req.epoch.value
    if req.central_body_radius:
        context["central_body_radius"] = req.central_body_radius

    objective_dict = req.objective.model_dump()
    recipes = _native.list_available_recipes(objective_dict, context)

    return ListRecipesResponse(
        recipes=[RecipeInfo(**r) for r in recipes],
    )
