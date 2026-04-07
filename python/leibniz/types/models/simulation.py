from __future__ import annotations

from typing import Any, Optional

from ..base import LeibnizBaseModel
from .epoch import Epoch
from .groundtrack import GroundTrack


class SimulationResult(LeibnizBaseModel):
    """Result of a numerical orbit simulation (server-facing DTO)."""
    trajectory: dict[str, Any]
    derivatives: list[list[float]]
    body_ephemeris: Optional[dict[str, dict[str, Any]]] = None
    ground_track: Optional[GroundTrack] = None
    resolved_maneuver_epochs: Optional[list[Epoch]] = None
