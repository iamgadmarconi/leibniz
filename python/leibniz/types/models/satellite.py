from typing import Optional

from pydantic import Field

from ..base import LeibnizBaseModel


class Satellite(LeibnizBaseModel):
    """Spacecraft/satellite configuration for propagation simulations."""

    name: str = "spacecraft"
    mass_kg: float = Field(default=1000.0, gt=0)
    area_m2: float = Field(default=10.0, gt=0)  # cross-sectional area (used for drag & SRP)
    cd: float = Field(default=2.2, gt=0)   # drag coefficient
    cr: float = Field(default=1.2, gt=0)    # reflectivity coefficient (SRP)
    color: Optional[str] = None  # for 3D scene marker (e.g. "#3498db")
