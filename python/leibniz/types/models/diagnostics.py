from __future__ import annotations

from typing import Optional

from ..base import LeibnizBaseModel
from .frames import ReferenceFrame


class AccelerationDiagnostics(LeibnizBaseModel):
    """Acceleration breakdown by perturbation term over time."""
    frame: Optional[ReferenceFrame] = None
    units: str
    sample_source: str
    sample_times: list[float]
    term_ids: list[str]
    values_by_term: dict[str, list[list[float]]]
