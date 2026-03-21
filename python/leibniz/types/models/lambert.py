from __future__ import annotations

from enum import Enum
from typing import Optional

from ..base import LeibnizBaseModel
from .epoch import Epoch
from .trajectory import Trajectory


class LambertPath(str, Enum):
    SHORT = "short"
    LONG = "long"


class LambertBranch(str, Enum):
    RIGHT = "right"
    LEFT = "left"


class LambertDirection(str, Enum):
    PROGRADE = "prograde"
    RETROGRADE = "retrograde"


class LambertArc(LeibnizBaseModel):
    """A single Lambert arc between two bodies."""
    departure_body: str
    arrival_body: str
    departure_epoch: Epoch
    arrival_epoch: Epoch
    path: LambertPath
    branch: LambertBranch
    revolutions: int
    tof_days: float
    departure_state: list[float]  # 6-element, native boundary
    arrival_state: list[float]    # 6-element, native boundary
    v_inf_dep: list[float]   # 3-element
    v_inf_arr: list[float]   # 3-element
    v_inf_dep_mag: float
    v_inf_arr_mag: float


class LambertTransfer(LeibnizBaseModel):
    """A complete Lambert transfer solution between two bodies."""
    departure_body: str
    arrival_body: str
    central_body: str
    departure_epoch: Epoch
    arrival_epoch: Epoch
    path: LambertPath
    branch: LambertBranch
    direction: LambertDirection
    revolutions: int
    tof_seconds: float
    trajectory: Trajectory
    body_ephemeris: dict[str, Trajectory]
    departure_body_state: list[float]  # 6-element, native boundary
    arrival_body_state: list[float]    # 6-element, native boundary
    v1_transfer: list[float]   # 3-element velocity
    v2_transfer: list[float]   # 3-element velocity
    v_inf_departure: list[float]  # 3-element
    v_inf_arrival: list[float]    # 3-element
    v_inf_departure_mag: float
    v_inf_arrival_mag: float
    c3_departure: Optional[float] = None
    extremal_distances: list[float]


class LambertPorkchop(LeibnizBaseModel):
    """A porkchop plot: grid of Lambert solutions over departure/arrival windows."""
    departure_body: str
    arrival_body: str
    central_body: str
    departure_epoch: Epoch
    arrival_epoch: Epoch
    path: LambertPath
    branch: LambertBranch
    direction: LambertDirection
    revolutions: int
    departure_window_days: float
    arrival_window_days: float
    departure_grid_size: int
    arrival_grid_size: int
    departure_epochs: list[Epoch]
    arrival_epochs: list[Epoch]
    c3_departure_grid: list[list[Optional[float]]]
    v_inf_arrival_grid: list[list[Optional[float]]]
    tof_days_grid: list[list[Optional[float]]]
    feasible_count: int
    best_departure_epoch: Optional[Epoch] = None
    best_arrival_epoch: Optional[Epoch] = None
    best_c3_departure: Optional[float] = None
    best_v_inf_arrival: Optional[float] = None
    best_tof_days: Optional[float] = None
