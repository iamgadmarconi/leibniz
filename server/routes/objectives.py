"""Objective-based maneuver planning routes."""

import logging

from fastapi import APIRouter

from leibniz.api.elements import KeplerianElements, to_cartesian
from leibniz.core.ephemeris import EphemerisService
from leibniz.core.native import NativeBackend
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


@router.post("/plan")
@handle_error
def objective_plan(req: ObjectivePlanRequest):
    native = NativeBackend.get()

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
    constraints_dict = _flatten_epochs(req.constraints.model_dump()) if req.constraints else {}

    # Build ephemeris tables for bodies referenced by the objective or context.
    all_bodies = set(req.body_names or []) | _collect_objective_bodies(objective_dict)
    if all_bodies:
        try:
            ephemeris = EphemerisService.get()
            observer = req.central_body or "sun"
            span = 180 * _SECONDS_PER_DAY  # 180 days default coverage
            sample_times = ephemeris.compute_sample_times(epoch, epoch + span)
            tables = ephemeris.build_ephemeris_tables(
                list(all_bodies), sample_times, observer=observer,
            )
            if tables:
                context["body_ephemerides"] = tables
        except Exception:
            logger.warning("Failed to build ephemeris tables for %s", all_bodies, exc_info=True)

    logger.info("objective_plan: objective=%s", objective_dict)
    logger.info("  context: state=%s state_type=%s mu=%.4f dynamics=%s central_body=%s radius=%s",
                context.get("state"), context.get("state_type"), context.get("mu", 0),
                context.get("dynamics_mode"), context.get("central_body"),
                context.get("central_body_radius"))
    if constraints_dict:
        logger.info("  constraints: %s", constraints_dict)

    result = native.plan_objective(
        objective_dict, context, constraints_dict, req.strategy,
    )

    logger.info("  result: converged=%s recipe=%s total_dv=%.6f n_burns=%d n_steps=%d",
                result.get("converged"), result.get("recipe_used"),
                result.get("total_delta_v", 0.0), len(result.get("burns", [])),
                len(result.get("steps", [])))
    for i, b in enumerate(result.get("burns", [])):
        logger.info("  burn[%d]: epoch=%.2f delta_v=%s magnitude=%.6f",
                     i, b.get("epoch", 0), b.get("delta_v"), b.get("magnitude", 0))
    for i, s in enumerate(result.get("steps", [])):
        logger.info("  step[%d]: label=%s delta_v=%s n_burns=%d",
                     i, s.get("label"), s.get("delta_v"), s.get("n_burns", 0))

    # Return Rust output directly — frontend expects flat epoch (float),
    # delta_v (array), and magnitude (float) per burn.
    return result


@router.post("/recipes")
@handle_error
def objective_recipes(req: ListRecipesRequest):
    native = NativeBackend.get()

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
    recipes = native.list_available_recipes(objective_dict, context)

    return ListRecipesResponse(
        recipes=[RecipeInfo(**r) for r in recipes],
    )
