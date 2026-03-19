from __future__ import annotations

from pydantic import Field

from ..base import LeibnizBaseModel
from ..models.maneuvers import PlannedBurn, RecipeInfo, StepResult


class ObjectivePlanResponse(LeibnizBaseModel):
    burns: list[PlannedBurn]
    total_delta_v: float
    converged: bool
    recipe_used: str
    steps: list[StepResult] = Field(default_factory=list)


class ListRecipesResponse(LeibnizBaseModel):
    recipes: list[RecipeInfo]
