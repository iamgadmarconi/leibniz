from __future__ import annotations

from typing import Annotated
from enum import Enum

from pydantic import Field


class CR3BPOrbitAxis(str, Enum):
    X = "x"
    Y = "y"
    Z = "z"
    JACOBI = "jacobi"
    AUTO = "auto"


LibrationPointID = Annotated[int, Field(ge=1, le=5)]


class CR3BPOrbitType(str, Enum):
    HALO = "halo"
    LYAPUNOV = "lyapunov"
    VERTICAL = "vertical"
    LISSAJOUS = "lissajous"


class CR3BPOrbitZenith(str, Enum):
    NORTHERN = "northern"
    SOUTHERN = "southern"


class CR3BPManifoldDirection(str, Enum):
    POSITIVE = "positive"
    NEGATIVE = "negative"


class CR3BPIntegrationMethod(str, Enum):
    FIXED = "fixed"
    ADAPTIVE = "adaptive"
    SYMPLECTIC = "symplectic"


class CR3BPConnectionKind(str, Enum):
    IMPULSIVE = "impulsive"
    BALLISTIC = "ballistic"


# Response DTO classes (CR3BPLibrationPoint, CR3BPTrajectoryOverlay,
# CR3BPOrbitFamily, CR3BPManifold, CR3BPCenterManifold, CR3BPCenterManifoldMap,
# CR3BPLiftPoint, CR3BPHeteroclinicConnectionSet, CR3BPConnectionResult,
# CR3BPInitialCondition, CR3BPCoefficientTerm) have been collapsed into native
# types in leibniz._native (Cr3bpLibrationPoint, Cr3bpOrbitFamilyResult, etc.)
