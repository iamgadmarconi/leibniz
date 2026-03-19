from typing import Optional

from pydantic import Field

from ..base import LeibnizBaseModel
from ..configs.diagnostics import AccelerationDiagnosticsConfig
from ..configs.integrator import IntegratorConfig
from ..configs.perturbations import PerturbationConfig
from ..models.dynamics import Dynamics
from ..models.epoch import Epoch
from ..models.frames import StateType
from ..models.state import StateVector
from ..specs.burns import ImpulsiveBurnSpec


class ScenarioSpec(LeibnizBaseModel):
    """Maps to Scenario constructor + add_body + set_dynamics + add_perturbation.

    ``perturbations`` is a ``dict[str, PerturbationConfig]`` keyed by body name
    for per-body perturbation settings.
    """

    dynamics: Dynamics
    epoch: Optional[Epoch] = None
    central_body: str = "earth"
    perturbations: Optional[dict[str, PerturbationConfig]] = None


class SpacecraftSpec(LeibnizBaseModel):
    """Maps to Spacecraft constructor + set_state."""

    name: str = "spacecraft"
    state: Optional[StateVector] = None
    state_type: StateType = StateType.CARTESIAN
    mass_kg: float = Field(default=1000.0, gt=0)
    area_m2: float = Field(default=10.0, gt=0)
    cd: float = Field(default=2.2, gt=0)
    cr: float = Field(default=1.2, gt=0)
    color: Optional[str] = None


class PropagatorSpec(LeibnizBaseModel):
    """Maps to Propagator constructor."""

    integrator: IntegratorConfig = Field(default_factory=IntegratorConfig)
    diagnostics: Optional[AccelerationDiagnosticsConfig] = None


class PlannerSpec(LeibnizBaseModel):
    """Maps to Planner.add_impulsive_burn for each burn."""

    burns: Optional[list[ImpulsiveBurnSpec]] = None
