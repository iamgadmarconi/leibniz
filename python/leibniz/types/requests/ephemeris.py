from typing import Optional

from pydantic import Field

from ..base import LeibnizBaseModel
from ..models.epoch import Epoch


class EphemerisRequest(LeibnizBaseModel):
    bodies: list[str]
    epoch: Epoch
    t0_offset: float = 0.0
    tf_offset: float = 86400.0
    n_samples: int = Field(default=1000, ge=2)
    ground_stations: Optional[list[str]] = None