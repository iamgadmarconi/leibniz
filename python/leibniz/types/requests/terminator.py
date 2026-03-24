from __future__ import annotations

from pydantic import Field

from ..base import LeibnizBaseModel


class TerminatorRequest(LeibnizBaseModel):
    reference_body: str = "earth"
    n_curve_points: int = Field(default=181, ge=2, le=721)
