from pydantic import Field

from ..base import LeibnizBaseModel


class AccessAnalysisConfig(LeibnizBaseModel):
    brent_tol_s: float = 1e-3
    tca_tol_s: float = 1.0


class CoverageGridConfig(LeibnizBaseModel):
    lat_bounds: tuple[float, float] = (-90.0, 90.0)
    lon_bounds: tuple[float, float] = (-180.0, 180.0)
    resolution_deg: float = Field(default=1.0, gt=0)
