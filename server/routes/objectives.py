"""Objective-based maneuver planning routes."""

from fastapi import APIRouter

from leibniz.api.elements import KeplerianElements, to_cartesian
import leibniz._native as _native

from leibniz.catalog.bodies import BODY_CATALOG
from leibniz.core.ephemeris import EphemerisService
from leibniz.types.requests.maneuvers import ListRecipesRequest, ObjectivePlanRequest
from leibniz.types.responses.maneuvers import ListRecipesResponse
from leibniz.types.models.maneuvers import RecipeInfo
from leibniz.types.models.epoch import Epoch
from leibniz.types.models.frames import ReferenceFrame, StateType
from leibniz.types.models.dynamics import (
    TwoBodyDynamics, NBodyDynamics, CR3BPDynamics,
)
from leibniz.types.specs.simulation import ScenarioSpec, SpacecraftSpec

from ..errors import handle_error

router = APIRouter(prefix="/api/objective", tags=["objectives"])

# Seconds per day, used for default ephemeris time span.
_SECONDS_PER_DAY = 86_400.0


def _build_planning_context(
    scenario: ScenarioSpec,
    spacecraft: SpacecraftSpec | None,
) -> dict:
    """Extract native planner context dict from compositional specs."""
    dynamics = scenario.dynamics
    epoch = scenario.epoch.value if scenario.epoch else 0.0

    ctx: dict = {
        "dynamics_mode": dynamics.type,
        "epoch": epoch,
    }

    if isinstance(dynamics, TwoBodyDynamics):
        ctx["mu"] = dynamics.mu
    elif isinstance(dynamics, CR3BPDynamics):
        if dynamics.mu is not None:
            ctx["mu_star"] = dynamics.mu
        else:
            ctx["mu_star"] = _native.cr3bp_mu_for_system(dynamics.system)
    elif isinstance(dynamics, NBodyDynamics):
        ctx["body_names"] = dynamics.bodies

    # The native planner always requires ``mu`` (central-body GM) for Keplerian
    # coasts and two-body fallbacks, even when the scenario is n-body or CR3BP.
    if "mu" not in ctx:
        body_key = (scenario.central_body or "earth").strip().lower()
        body_entry = BODY_CATALOG.get(body_key)
        if body_entry and body_entry.mu:
            ctx["mu"] = body_entry.mu
        else:
            ctx["mu"] = 398600.4418

    if scenario.central_body:
        ctx["central_body"] = scenario.central_body
        body_entry = BODY_CATALOG.get(scenario.central_body.strip().lower())
        if body_entry and body_entry.radius_km:
            ctx["central_body_radius"] = body_entry.radius_km

    if spacecraft and spacecraft.state:
        sv = spacecraft.state.state_vector
        if spacecraft.state_type == StateType.KEPLERIAN:
            mu = ctx.get("mu", 398600.4418)
            elems = KeplerianElements(
                a=sv[0], e=sv[1], i_deg=sv[2],
                raan_deg=sv[3], aop_deg=sv[4], ta_deg=sv[5],
            )
            cart = to_cartesian(elems, mu)
            sv = cart.to_list()
        ctx["state"] = sv
        ctx["state_type"] = "cartesian"

    return ctx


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
    context = _build_planning_context(req.scenario, req.spacecraft)
    epoch = context["epoch"]

    objective_dict = _flatten_epochs(req.objective.model_dump())
    # The frontend sends window times as offsets from simulation start (epoch=0).
    # Shift to absolute ET so the planner and ephemeris share the same timeline.
    if epoch != 0.0:
        objective_dict = _offset_windows(objective_dict, epoch)
    constraints_dict = _flatten_epochs(req.constraints.model_dump()) if req.constraints else {}

    # Resolve the spacecraft reference frame so ephemeris tables are queried in
    # the same frame.  StateVector defaults to J2000 when the frontend sends a
    # bare array, so this is safe even without an explicit frame in the request.
    sc_frame = (
        req.spacecraft.state.frame
        if req.spacecraft and req.spacecraft.state
        else ReferenceFrame.J2000
    )

    # Build ephemeris tables for bodies referenced by the objective or context.
    # Use observer=central_body so body positions are in the same frame as
    # ctx.state (geocentric). The Rust planner subtracts body positions from
    # the spacecraft state, so both must share the same origin.
    body_names = context.get("body_names", [])
    all_bodies = set(body_names) | _collect_objective_bodies(objective_dict)
    if all_bodies:
        try:
            ephemeris = EphemerisService.get()
            observer = req.scenario.central_body or "sun"
            span = 180 * _SECONDS_PER_DAY  # 180 days default coverage
            sample_times = ephemeris.compute_sample_times(epoch, epoch + span)
            tables = ephemeris.build_ephemeris_tables(
                list(all_bodies), sample_times, observer=observer, frame=sc_frame,
            )
            if tables:
                context["body_ephemerides"] = tables
        except Exception:
            pass

    result = _native.plan_objective(
        objective_dict, context, constraints_dict, req.strategy,
    )

    # Convert to dict for JSON serialization — frontend expects flat epoch (float),
    # delta_v (array), and magnitude (float) per burn.
    out = result.to_dict()

    # The planner works in absolute ET.  Shift burn epochs back to offsets
    # from simulation start so the frontend can store them directly in the
    # maneuver timeline (which uses relative time matching t_eval).
    if epoch != 0.0 and isinstance(out.get("burns"), list):
        for burn in out["burns"]:
            if isinstance(burn, dict) and isinstance(burn.get("epoch"), (int, float)):
                burn["epoch"] -= epoch

    return out


@router.post("/recipes")
@handle_error
def objective_recipes(req: ListRecipesRequest):
    context = _build_planning_context(req.scenario, req.spacecraft)

    objective_dict = req.objective.model_dump()
    recipes = _native.list_available_recipes(objective_dict, context)

    return ListRecipesResponse(
        recipes=[RecipeInfo(**r) for r in recipes],
    )
