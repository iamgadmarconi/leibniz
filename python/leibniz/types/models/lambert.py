from __future__ import annotations

from enum import Enum
from ..base import LeibnizBaseModel
from .epoch import Epoch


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
