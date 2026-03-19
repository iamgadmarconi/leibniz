from typing import Optional
from ..base import LeibnizBaseModel

class RenderConfig(LeibnizBaseModel):
    """Visualization/rendering options, separate from simulation physics."""
    asteroids: bool = False
    comets: bool = False
    bodies: Optional[list[str]] = None


class SceneConfig(LeibnizBaseModel):
    """Scene-level options that affect which bodies participate in physics."""
    include_asteroid_physics: bool = False
    include_comet_physics: bool = False
