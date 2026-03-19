from __future__ import annotations

from typing import Annotated, Literal, Optional

from pydantic import Field

from ..base import LeibnizBaseModel
from .epoch import Epoch, TimeWindow
from .state import DeltaV


class ElementTarget(LeibnizBaseModel):
    element: str
    value: float


class ObjectiveConstraints(LeibnizBaseModel):
    max_burns: Optional[int] = None
    max_total_dv_km_s: Optional[float] = None
    time_window: Optional[TimeWindow] = None


class PriorBurn(LeibnizBaseModel):
    epoch: Epoch
    delta_v: DeltaV


class PlannedBurn(LeibnizBaseModel):
    epoch: Epoch
    delta_v: DeltaV
    magnitude: float


class StepResult(LeibnizBaseModel):
    label: str
    delta_v: DeltaV
    n_burns: int


class ElementTargetingObjective(LeibnizBaseModel):
    """Target a single orbital element value."""
    type: Literal["element_targeting"] = "element_targeting"
    target_km: Optional[float] = None
    is_altitude: bool = True
    target: Optional[float] = None
    target_deg: Optional[float] = None
    target_seconds: Optional[float] = None
    at: Optional[str] = None


class TargetOrbitObjective(LeibnizBaseModel):
    """Transfer to a target orbit defined by multiple element targets."""
    type: Literal["target_orbit"] = "target_orbit"
    targets: list[ElementTarget]
    target_orbit: Optional[list[ElementTarget]] = None
    repr: Optional[str] = None


class BiEllipticObjective(LeibnizBaseModel):
    """Bi-elliptic transfer via an intermediate orbit."""
    type: Literal["bi_elliptic"] = "bi_elliptic"
    target_km: float
    is_altitude: bool = True
    intermediate_km: float
    intermediate_is_altitude: bool = True


class PhasingObjective(LeibnizBaseModel):
    """Phasing maneuver to reach a target phase angle."""
    type: Literal["phasing"] = "phasing"
    target_phase_deg: float
    n_revs: Optional[int] = None


class BodyRelativeObjective(LeibnizBaseModel):
    """Maneuver relative to a celestial body."""
    type: Literal["body_relative"] = "body_relative"
    body: str
    element_name: Optional[str] = None
    target: Optional[float] = None
    epoch_ref: Optional[str] = None
    window: Optional[TimeWindow] = None
    periapsis_km: Optional[float] = None


class EscapeObjective(LeibnizBaseModel):
    """Escape from a body's sphere of influence."""
    type: Literal["escape"] = "escape"
    energy_type: Optional[str] = None
    energy_value: Optional[float] = None
    declination_deg: Optional[float] = None
    raan_deg: Optional[float] = None


class WaitForObjective(LeibnizBaseModel):
    """Wait for a dynamical condition before proceeding."""
    type: Literal["wait_for"] = "wait_for"
    condition: str
    seconds: Optional[float] = None
    occurrence: int = 1
    threshold: Optional[float] = None
    direction: Optional[str] = None
    body: Optional[str] = None
    body_index: Optional[int] = None
    sun_index: Optional[int] = None
    soi_radius_km: Optional[float] = None


class SequenceObjective(LeibnizBaseModel):
    """Ordered sequence of sub-objectives."""
    type: Literal["sequence"] = "sequence"
    objectives: list[ManeuverObjective]


ManeuverObjective = Annotated[
    ElementTargetingObjective
    | TargetOrbitObjective
    | BiEllipticObjective
    | PhasingObjective
    | BodyRelativeObjective
    | EscapeObjective
    | WaitForObjective
    | SequenceObjective,
    Field(discriminator="type"),
]

# Resolve forward reference for recursive SequenceObjective
SequenceObjective.model_rebuild()


class RecipeInfo(LeibnizBaseModel):
    name: str
    description: str
    score: float

