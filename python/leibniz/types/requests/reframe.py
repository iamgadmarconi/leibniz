from __future__ import annotations

from typing import Any

from pydantic import Field

from ..base import LeibnizBaseModel
from ..models.frames import ReframeType


class ReframeRequest(LeibnizBaseModel):
    frame_type: ReframeType = ReframeType.SUN_INERTIAL
    reference_body: str = "sun"
    frame_params: dict[str, Any] = Field(default_factory=dict)
