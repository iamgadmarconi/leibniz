from __future__ import annotations

from typing import Optional

from pydantic import Field, model_validator

from ..base import LeibnizBaseModel
from .epoch import Epoch
from .frames import ReferenceFrame



class DeltaV(LeibnizBaseModel):
    """Impulsive velocity change [dvx, dvy, dvz] km/s in a reference frame."""
    dvx: float
    dvy: float
    dvz: float
    frame: ReferenceFrame = ReferenceFrame.VNB

    def to_list(self) -> list[float]:
        return [self.dvx, self.dvy, self.dvz]


class StateVector(LeibnizBaseModel):
    """Six-element Cartesian state [position, velocity] in a reference frame."""

    state_vector: list[float] = Field(min_length=6, max_length=6)
    frame: ReferenceFrame = ReferenceFrame.J2000
    epoch: Optional[Epoch] = None

    @model_validator(mode="before")
    @classmethod
    def _coerce_from_list(cls, data):
        if isinstance(data, list):
            return {"state_vector": data}
        return data

    @property
    def position(self) -> list[float]:
        return self.state_vector[:3]

    @property
    def velocity(self) -> list[float]:
        return self.state_vector[3:]