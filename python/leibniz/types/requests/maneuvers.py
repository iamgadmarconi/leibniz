from __future__ import annotations

from typing import Optional

from ..base import LeibnizBaseModel
from ..models.maneuvers import ManeuverObjective, ObjectiveConstraints, PriorBurn
from ..specs.simulation import ScenarioSpec, SpacecraftSpec


class ObjectivePlanRequest(LeibnizBaseModel):
    scenario: ScenarioSpec
    spacecraft: SpacecraftSpec
    objective: ManeuverObjective
    prior_burns: Optional[list[PriorBurn]] = None
    constraints: Optional[ObjectiveConstraints] = None
    strategy: str = "auto"


class ListRecipesRequest(LeibnizBaseModel):
    scenario: ScenarioSpec
    spacecraft: Optional[SpacecraftSpec] = None
    objective: ManeuverObjective
