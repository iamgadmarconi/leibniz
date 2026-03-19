from __future__ import annotations

from typing import Optional

from ..base import LeibnizBaseModel
from .epoch import Epoch
from .groundtrack import GroundTrack
from .trajectory import Trajectory


class SimulationResult(LeibnizBaseModel):
    """Result of a numerical orbit simulation."""
    trajectory: Trajectory
    derivatives: list[list[float]]
    body_ephemeris: Optional[dict[str, Trajectory]] = None
    ground_track_terminator: Optional[GroundTrack] = None
    resolved_maneuver_epochs: Optional[list[Epoch]] = None
