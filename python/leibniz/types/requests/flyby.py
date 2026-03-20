from typing import Optional
from pydantic import Field

from ..base import LeibnizBaseModel

class TisserandRequest(LeibnizBaseModel):
    bodies: list[str] = Field(default_factory=lambda: ["venus", "earth", "mars", "jupiter"])
    v_inf_min: float = 1.0
    v_inf_max: float = 15.0
    n_contours: int = 10
    n_points: int = 100


class FlybyRequest(LeibnizBaseModel):
    body: str = "earth"
    v_inf_in: list[float] = Field(default_factory=lambda: [5.0, 0.0, 0.0])
    periapsis_radius: Optional[float] = None
    beta: float = 0.0
