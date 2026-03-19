from __future__ import annotations

from typing import Optional

from pydantic import Field, model_validator

from ..base import LeibnizBaseModel
from ..configs.cr3bp import (
    CR3BPConnectionSeed,
    CR3BPManifoldConfig,
    CR3BPOrbitSelection,
    CR3BPSearchConfig,
    CR3BPSectionConfig,
)
from ..models.cr3bp import (
    CR3BPManifoldDirection,
    CR3BPOrbitAxis,
    LibrationPointID,
)

# Fields that belong to CR3BPOrbitSelection but may arrive at the top level
# when the frontend sends a flat request body.
_ORBIT_FIELDS = frozenset(CR3BPOrbitSelection.model_fields.keys())


def _nest_orbit_fields(data: dict) -> dict:
    """Promote flat orbit-related fields into a nested ``orbit`` dict."""
    if not isinstance(data, dict) or "orbit" in data:
        return data
    flat_keys = _ORBIT_FIELDS & data.keys()
    if not flat_keys:
        return data
    orbit = {k: data.pop(k) for k in flat_keys}
    data["orbit"] = orbit
    return data


class CR3BPLibrationPointsRequest(LeibnizBaseModel):
    system: str = "earth_moon"


class CR3BPInitialConditionRequest(LeibnizBaseModel):
    orbit: CR3BPOrbitSelection = Field(default_factory=CR3BPOrbitSelection)
    phi: float = 0.0
    psi: float = 0.0

    @model_validator(mode="before")
    @classmethod
    def _nest_orbit(cls, data):
        return _nest_orbit_fields(data)


class CR3BPOrbitFamilyRequest(LeibnizBaseModel):
    orbit: CR3BPOrbitSelection = Field(default_factory=CR3BPOrbitSelection)
    target_axis: CR3BPOrbitAxis = CR3BPOrbitAxis.AUTO
    target_parameter: Optional[float] = None
    step_size: float = 0.01
    max_members: int = 30
    propagation_steps: int = 1000

    @model_validator(mode="before")
    @classmethod
    def _nest_orbit(cls, data):
        return _nest_orbit_fields(data)


class CR3BPManifoldRequest(LeibnizBaseModel):
    session_id: Optional[str] = None
    orbit: CR3BPOrbitSelection = Field(default_factory=CR3BPOrbitSelection)
    manifold: CR3BPManifoldConfig = Field(default_factory=CR3BPManifoldConfig)

    @model_validator(mode="before")
    @classmethod
    def _nest_orbit(cls, data):
        return _nest_orbit_fields(data)


class CR3BPCenterManifoldRequest(LeibnizBaseModel):
    session_id: Optional[str] = None
    system: str = "earth_moon"
    libration_point: LibrationPointID = 1
    degree: int = 6
    energy: float = 0.7
    section_coord: str = "q3"


class CR3BPCenterManifoldMapRequest(LeibnizBaseModel):
    session_id: Optional[str] = None
    system: str = "earth_moon"
    libration_point: LibrationPointID = 1
    degree: int = 6
    energy: float = 0.7
    section_coord: str = "q3"
    axis_x: str = "p2"
    axis_y: str = "q3"
    seeding_strategy: str = "axis_aligned"
    n_seeds: Optional[int] = None
    iterations: Optional[int] = None


class CR3BPCenterManifoldMapLiftPointRequest(LeibnizBaseModel):
    session_id: Optional[str] = None
    system: str = "earth_moon"
    libration_point: LibrationPointID = 1
    degree: int = 6
    energy: float = 0.7
    section_coord: str = "q3"
    point: list[float]


class CR3BPHeteroclinicConnectionsRequest(LeibnizBaseModel):
    session_id: Optional[str] = None
    system: str = "earth_moon"
    source_seed: CR3BPConnectionSeed = Field(default_factory=CR3BPConnectionSeed)
    target_seed: CR3BPConnectionSeed = Field(default_factory=CR3BPConnectionSeed)
    source_manifold: CR3BPManifoldConfig = Field(
        default_factory=lambda: CR3BPManifoldConfig(stable=False, direction=CR3BPManifoldDirection.NEGATIVE)
    )
    target_manifold: CR3BPManifoldConfig = Field(
        default_factory=lambda: CR3BPManifoldConfig(stable=True, direction=CR3BPManifoldDirection.POSITIVE)
    )
    section: CR3BPSectionConfig = Field(default_factory=CR3BPSectionConfig)
    search: CR3BPSearchConfig = Field(default_factory=CR3BPSearchConfig)
