from __future__ import annotations

from typing import Optional

from pydantic import Field

from ..base import LeibnizBaseModel
from ..models.epoch import Epoch
from ..models.frames import StateType
from ..models.maneuvers import ManeuverObjective, ObjectiveConstraints, PriorBurn
from ..models.state import StateVector


class ObjectivePlanRequest(LeibnizBaseModel):
    objective: ManeuverObjective
    body_names: Optional[list[str]] = None
    initial_state: Optional[StateVector] = None
    state_type: StateType = StateType.CARTESIAN
    epoch: Optional[Epoch] = None
    mu: float = Field(default=398600.4418, gt=0)
    dynamics_mode: str = "two_body"
    mu_star: Optional[float] = None
    central_body: Optional[str] = None
    central_body_radius: Optional[float] = None
    prior_burns: Optional[list[PriorBurn]] = None
    constraints: Optional[ObjectiveConstraints] = None
    strategy: str = "auto"


class ListRecipesRequest(LeibnizBaseModel):
    objective: ManeuverObjective
    initial_state: Optional[StateVector] = None
    epoch: Optional[Epoch] = None
    mu: float = Field(default=398600.4418, gt=0)
    dynamics_mode: str = "two_body"
    central_body_radius: Optional[float] = None
