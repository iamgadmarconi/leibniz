from typing import Optional

from pydantic import Field

from ..base import LeibnizBaseModel
from ..configs.scene import RenderConfig, SceneConfig
from ..specs.simulation import ScenarioSpec, SpacecraftSpec, PropagatorSpec, PlannerSpec


class SimulationRequest(LeibnizBaseModel):
    scenario: ScenarioSpec
    spacecraft: list[SpacecraftSpec]
    propagator: PropagatorSpec = Field(default_factory=PropagatorSpec)
    planner: Optional[dict[str, PlannerSpec]] = None
    time_span: tuple[float, float]
    num_points: int = 1000
    render: Optional[RenderConfig] = None
    scene: Optional[SceneConfig] = None


class ValidateEquationsRequest(LeibnizBaseModel):
    equations: list[str]
    constants: Optional[dict[str, float]] = None
