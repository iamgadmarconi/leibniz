from __future__ import annotations

from typing import Optional

from ..base import LeibnizBaseModel
from .epoch import Epoch
from .frames import ReferenceFrame


class Trajectory(LeibnizBaseModel):
    """Time-ordered sequence of states from a propagation."""

    times: list[float]
    states: list[list[float]]  # each entry is a 6-element state vector
    frame: ReferenceFrame = ReferenceFrame.J2000
    epoch_offset: Optional[Epoch] = None  # epoch corresponding to times[0]
    central_body: Optional[str] = None
