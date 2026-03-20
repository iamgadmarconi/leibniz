from __future__ import annotations

from typing import Annotated, Literal, Optional

from pydantic import Field

from ..base import LeibnizBaseModel
from .epoch import Epoch
from .frames import ReferenceFrame


class TwoBodyDynamics(LeibnizBaseModel):
    """Keplerian two-body dynamics around a central body."""
    type: Literal["two_body"] = "two_body"
    mu: float  # gravitational parameter [km^3/s^2]


class CR3BPDynamics(LeibnizBaseModel):
    """Circular Restricted Three-Body Problem dynamics."""
    type: Literal["cr3bp"] = "cr3bp"
    system: str  # system key, e.g. "earth_moon"
    mu: Optional[float] = None  # mass ratio override; resolved from system if omitted


class CustomDynamics(LeibnizBaseModel):
    """User-defined dynamics via symbolic equations."""
    type: Literal["custom"] = "custom"
    equations: list[str]
    constants: dict[str, float] = Field(default_factory=dict)


class NBodyDynamics(LeibnizBaseModel):
    """Full N-body gravitational dynamics."""
    type: Literal["nbody"] = "nbody"
    bodies: list[str]
    epoch: Epoch
    frame: ReferenceFrame = ReferenceFrame.ECLIPJ2000


Dynamics = Annotated[
    TwoBodyDynamics | CR3BPDynamics | CustomDynamics | NBodyDynamics,
    Field(discriminator="type"),
]
