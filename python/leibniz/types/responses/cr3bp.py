from pydantic import Field

from ..base import LeibnizBaseModel
from ..models.cr3bp import (
    CR3BPCenterManifold,
    CR3BPCenterManifoldMap,
    CR3BPHeteroclinicConnectionSet,
    CR3BPInitialCondition,
    CR3BPLibrationPoint,
    CR3BPLiftPoint,
    CR3BPManifold,
    CR3BPOrbitFamily,
)


class CR3BPLibrationPointsResponse(LeibnizBaseModel):
    system: str
    primary: str
    secondary: str
    mu: float
    points: list[CR3BPLibrationPoint]


class CR3BPLibrationPointsBulkResponse(LeibnizBaseModel):
    results: list[CR3BPLibrationPointsResponse]


class CR3BPInitialConditionResponse(LeibnizBaseModel):
    system: str
    mu: float
    initial_condition: CR3BPInitialCondition


class CR3BPOrbitFamilyResponse(LeibnizBaseModel):
    system: str
    orbit_family: CR3BPOrbitFamily


class CR3BPManifoldResponse(LeibnizBaseModel):
    system: str
    manifold: CR3BPManifold


class CR3BPCenterManifoldResponse(LeibnizBaseModel):
    system: str
    center_manifold: CR3BPCenterManifold


class CR3BPCenterManifoldMapResponse(LeibnizBaseModel):
    system: str
    manifold_map: CR3BPCenterManifoldMap


class CR3BPCenterManifoldMapLiftPointResponse(LeibnizBaseModel):
    system: str
    lift_point: CR3BPLiftPoint


class CR3BPHeteroclinicConnectionsResponse(LeibnizBaseModel):
    system: str
    connection_set: CR3BPHeteroclinicConnectionSet
