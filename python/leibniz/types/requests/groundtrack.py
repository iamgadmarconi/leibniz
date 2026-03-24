from __future__ import annotations

from ..base import LeibnizBaseModel


class GroundTrackRequest(LeibnizBaseModel):
    reference_body: str = "earth"
