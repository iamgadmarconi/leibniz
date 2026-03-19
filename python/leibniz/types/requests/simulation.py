from typing import Optional

from pydantic import Field, model_validator

from ..base import LeibnizBaseModel
from ..configs.integrator import IntegratorConfig
from ..configs.perturbations import PerturbationConfig
from ..configs.scene import RenderConfig, SceneConfig
from ..models.dynamics import Dynamics
from ..models.epoch import Epoch
from ..models.frames import StateType
from ..models.state import StateVector
from ..configs.diagnostics import AccelerationDiagnosticsConfig
from ..specs.burns import ImpulsiveBurnSpec


def _coerce_builtin_dynamics(dyn: dict) -> dict:
    """Map legacy ``{"type": "builtin", "model_id": ..., "params": ...}`` to typed dicts."""
    if not isinstance(dyn, dict) or dyn.get("type") != "builtin":
        return dyn
    model_id = dyn.get("model_id", "")
    params = dyn.get("params", {})
    if model_id == "two_body":
        return {"type": "two_body", **params}
    if model_id == "cr3bp":
        return {"type": "cr3bp", "system": dyn.get("system", ""), **params}
    return dyn


class SimulationRequest(LeibnizBaseModel):
    dynamics: Dynamics

    @model_validator(mode="before")
    @classmethod
    def _coerce_dynamics(cls, data):
        if isinstance(data, dict) and "dynamics" in data:
            data["dynamics"] = _coerce_builtin_dynamics(data["dynamics"])
        return data
    initial_state: Optional[StateVector] = None  # Optional for n-body (solar-system-only mode)
    time_span: tuple[float, float]
    num_points: int = 1000
    integrator: IntegratorConfig = Field(default_factory=IntegratorConfig)
    central_body: str = "sun"
    state_type: StateType = StateType.CARTESIAN
    epoch: Optional[Epoch] = None
    perturbations: Optional[PerturbationConfig] = None
    acceleration_diagnostics: Optional[AccelerationDiagnosticsConfig] = None
    maneuvers: Optional[list[ImpulsiveBurnSpec]] = None
    render: Optional[RenderConfig] = None
    scene: Optional[SceneConfig] = None
