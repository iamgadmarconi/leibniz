from typing import Optional

from ..base import LeibnizBaseModel
from ..configs.coverage import AccessAnalysisConfig, CoverageGridConfig


class InstrumentSpec(LeibnizBaseModel):
    """Inline instrument definition for server requests."""

    fov_type: str = "circular"
    half_angle_deg: float = 30.0
    cross_track_deg: Optional[float] = None
    along_track_deg: Optional[float] = None
    pointing: str = "nadir"
    roll_deg: float = 0.0
    pitch_deg: float = 0.0


class AccessAnalysisRequest(LeibnizBaseModel):
    stations: list[str]
    body_radius_km: float = 6378.137
    config: AccessAnalysisConfig = AccessAnalysisConfig()


class FootprintRequest(LeibnizBaseModel):
    instrument: InstrumentSpec = InstrumentSpec()
    index: int = 0
    body_radius_km: float = 6378.137


class SwathRequest(LeibnizBaseModel):
    instrument: InstrumentSpec = InstrumentSpec()
    body_radius_km: float = 6378.137


class CoverageAnalysisRequest(LeibnizBaseModel):
    instrument: InstrumentSpec = InstrumentSpec()
    grid: CoverageGridConfig = CoverageGridConfig()
    body_radius_km: float = 6378.137
