"""Objective-based maneuver planning routes."""

from fastapi import APIRouter

from leibniz.core.native import NativeBackend
from leibniz.types.requests.maneuvers import ListRecipesRequest, ObjectivePlanRequest
from leibniz.types.responses.maneuvers import ListRecipesResponse, ObjectivePlanResponse
from leibniz.types.models.maneuvers import PlannedBurn, RecipeInfo, StepResult

from ..errors import handle_error

router = APIRouter(prefix="/api/objective", tags=["objectives"])


@router.post("/plan")
@handle_error
def objective_plan(req: ObjectivePlanRequest):
    native = NativeBackend.get()

    context = {
        "initial_state": req.initial_state.state_vector if req.initial_state else None,
        "state_type": req.state_type.value,
        "dynamics_mode": req.dynamics_mode,
        "mu": req.mu,
    }
    if req.epoch:
        context["epoch"] = req.epoch.value
    if req.central_body:
        context["central_body"] = req.central_body
    if req.central_body_radius:
        context["central_body_radius"] = req.central_body_radius
    if req.body_names:
        context["body_names"] = req.body_names
    if req.mu_star is not None:
        context["mu_star"] = req.mu_star

    objective_dict = req.objective.model_dump()
    constraints_dict = req.constraints.model_dump() if req.constraints else {}

    result = native.plan_objective(
        objective_dict, context, constraints_dict, req.strategy,
    )

    return ObjectivePlanResponse(
        burns=[PlannedBurn(**b) for b in result.get("burns", [])],
        total_delta_v=result.get("total_delta_v", 0.0),
        converged=result.get("converged", False),
        recipe_used=result.get("recipe_used", ""),
        steps=[StepResult(**s) for s in result.get("steps", [])],
    )


@router.post("/recipes")
@handle_error
def objective_recipes(req: ListRecipesRequest):
    native = NativeBackend.get()

    context = {
        "initial_state": req.initial_state.state_vector if req.initial_state else None,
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
