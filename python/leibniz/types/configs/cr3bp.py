from __future__ import annotations

from typing import Optional

from ..base import LeibnizBaseModel
from ..models.cr3bp import (
    CR3BPIntegrationMethod,
    CR3BPManifoldDirection,
    CR3BPOrbitAxis,
    CR3BPOrbitType,
    CR3BPOrbitZenith,
    LibrationPointID,
)


class CR3BPOrbitSelection(LeibnizBaseModel):
    """Reusable orbit selection parameters for CR3BP computations."""
    system: str = "earth_moon"
    family: CR3BPOrbitType = CR3BPOrbitType.HALO
    libration_point: LibrationPointID = 1
    amplitude_x: Optional[float] = None
    amplitude_y: Optional[float] = None
    amplitude_z: Optional[float] = None
    zenith: CR3BPOrbitZenith = CR3BPOrbitZenith.NORTHERN
    target_jacobi: Optional[float] = None


class CR3BPConnectionSeed(LeibnizBaseModel):
    """Seed orbit configuration for heteroclinic connection searches."""
    family: CR3BPOrbitType = CR3BPOrbitType.HALO
    libration_point: LibrationPointID = 1
    amplitude_x: Optional[float] = None
    amplitude_z: Optional[float] = None
    zenith: CR3BPOrbitZenith = CR3BPOrbitZenith.NORTHERN
    target_jacobi: Optional[float] = None


class CR3BPManifoldConfig(LeibnizBaseModel):
    """Manifold integration parameters."""
    stable: bool = True
    direction: CR3BPManifoldDirection = CR3BPManifoldDirection.POSITIVE
    step: float = 0.02
    integration_fraction: float = 0.75
    eigenvector_index: int = 1
    displacement: float = 1e-6
    dt: float = 1e-3
    method: CR3BPIntegrationMethod = CR3BPIntegrationMethod.ADAPTIVE
    order: int = 8
    propagation_steps: int = 1000


class CR3BPSectionConfig(LeibnizBaseModel):
    """Poincare section parameters."""
    section_axis: CR3BPOrbitAxis = CR3BPOrbitAxis.X
    section_offset: Optional[float] = None
    plane_coords: tuple[CR3BPOrbitAxis, CR3BPOrbitAxis] = (CR3BPOrbitAxis.Y, CR3BPOrbitAxis.Z)
    direction: Optional[Literal[1, -1]] = None


class CR3BPSearchConfig(LeibnizBaseModel):
    """Connection search parameters."""
    delta_v_tol: float = 1.0
    ballistic_tol: float = 1e-8
    eps2d: float = 0.1
    n_workers: Optional[int] = 1
