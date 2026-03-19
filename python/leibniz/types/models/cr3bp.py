from __future__ import annotations

from typing import Annotated, Literal, Optional
from enum import Enum

from pydantic import Field

from ..base import LeibnizBaseModel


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


class CR3BPLibrationPoint(LeibnizBaseModel):
    id: LibrationPointID
    index: Literal[1, 2, 3, 4, 5]
    position_rot_nd: list[float]
    position_rot_km: list[float]
    jacobi: Optional[float] = None


class CR3BPTrajectoryOverlay(LeibnizBaseModel):
    id: str
    states_rot_km: list[list[float]]
    period_nd: Optional[float] = None
    jacobi: Optional[float] = None


class CR3BPCoefficientTerm(LeibnizBaseModel):
    term: str
    value: str


class CR3BPConnectionResult(LeibnizBaseModel):
    id: str
    kind: CR3BPConnectionKind
    delta_v: float
    point2d: list[float]
    state_u: list[float]
    state_s: list[float]
    index_u: int
    index_s: int
    trajectory_index_u: int
    trajectory_index_s: int


class CR3BPInitialCondition(LeibnizBaseModel):
    """Initial condition for a periodic orbit in the CR3BP."""
    family: CR3BPOrbitType
    libration_point: LibrationPointID
    initial_state: list[float]  # 6-element nondimensional
    period_nd: Optional[float] = None
    jacobi: Optional[float] = None


class CR3BPOrbitFamily(LeibnizBaseModel):
    """A family of periodic orbits computed via numerical continuation."""
    family: CR3BPOrbitType
    libration_point: LibrationPointID
    trajectories: list[CR3BPTrajectoryOverlay]
    accepted_count: int
    rejected_count: int
    success_rate: float
    iterations: int


class CR3BPManifold(LeibnizBaseModel):
    """Stable or unstable invariant manifold of a periodic orbit."""
    family: CR3BPOrbitType
    libration_point: LibrationPointID
    stable: bool
    direction: CR3BPManifoldDirection
    success_rate: float
    trajectories: list[CR3BPTrajectoryOverlay]


class CR3BPCenterManifold(LeibnizBaseModel):
    """Center manifold expansion at a libration point."""
    libration_point: LibrationPointID
    degree: int
    energy: float
    section_coord: str
    seed_state: list[float]
    coefficients: list[CR3BPCoefficientTerm] = Field(default_factory=list)


class CR3BPCenterManifoldMap(LeibnizBaseModel):
    """Poincaré section map of the center manifold."""
    libration_point: LibrationPointID
    degree: int
    energy: float
    section_coord: str
    axis_x: str
    axis_y: str
    valid_axes: list[str] = Field(default_factory=list)
    points: list[list[float]]
    coefficients: list[CR3BPCoefficientTerm] = Field(default_factory=list)


class CR3BPLiftPoint(LeibnizBaseModel):
    """A point lifted from a center manifold map to full state space."""
    libration_point: LibrationPointID
    degree: int
    energy: float
    section_coord: str
    point: list[float]
    seed_state: list[float]


class CR3BPHeteroclinicConnectionSet(LeibnizBaseModel):
    """Set of heteroclinic connections between invariant manifolds."""
    section_axis: CR3BPOrbitAxis
    section_offset: float
    plane_coords: list[CR3BPOrbitAxis]
    direction: Optional[int] = None
    points_src: list[list[float]] = Field(default_factory=list)
    points_tgt: list[list[float]] = Field(default_factory=list)
    labels: list[str] = Field(default_factory=list)
    connections: list[CR3BPConnectionResult] = Field(default_factory=list)
    connection_count: int = 0
    ballistic_count: int = 0
    impulsive_count: int = 0
    best_delta_v: Optional[float] = None
