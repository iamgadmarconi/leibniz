from typing import Optional

from ..base import LeibnizBaseModel
from ..configs.coverage import AccessAnalysisConfig, CoverageGridConfig


class InstrumentSpec(LeibnizBaseModel):
    """Inline instrument definition for server requests."""

    fov_type: str = "circular"
    half_angle_deg: Optional[float] = None
    cross_track_deg: Optional[float] = None
    along_track_deg: Optional[float] = None
    pointing: str = "nadir"
    roll_deg: float = 0.0
    pitch_deg: float = 0.0


class AccessAnalysisRequest(LeibnizBaseModel):
    stations: list[str]
    trajectory_index: int = 0
    body_radius_km: float = 6378.137
    reference_body: str = "earth"
    config: AccessAnalysisConfig = AccessAnalysisConfig()


class FootprintRequest(LeibnizBaseModel):
    instrument: InstrumentSpec = InstrumentSpec()
    trajectory_index: int = 0
    index: int = 0
    body_radius_km: float = 6378.137
    reference_body: str = "earth"


class SwathRequest(LeibnizBaseModel):
    instrument: InstrumentSpec = InstrumentSpec()
    trajectory_index: int = 0
    body_radius_km: float = 6378.137
    reference_body: str = "earth"


class FootprintSeriesRequest(LeibnizBaseModel):
    instrument: InstrumentSpec = InstrumentSpec()
    trajectory_index: int = 0
    stride: int = 10
    n_boundary: int = 32
    body_radius_km: float = 6378.137
    reference_body: str = "earth"


class CoverageAnalysisRequest(LeibnizBaseModel):
    instrument: InstrumentSpec = InstrumentSpec()
    trajectory_index: int = 0
    grid: CoverageGridConfig = CoverageGridConfig()
    body_radius_km: float = 6378.137
    reference_body: str = "earth"


# ---------------------------------------------------------------------------
# Batch request schemas (array-first)
# ---------------------------------------------------------------------------


class FootprintBatchConfig(LeibnizBaseModel):
    stride: int = 10
    n_boundary: int = 32


class SensorCoverageItem(LeibnizBaseModel):
    """One spacecraft's sensor coverage request within a batch."""

    trajectory_index: int
    instrument: InstrumentSpec


class SensorBatchRequest(LeibnizBaseModel):
    """Batch sensor coverage for N spacecraft."""

    items: list[SensorCoverageItem]
    body_radius_km: float = 6378.137
    reference_body: str = "earth"
    footprint: FootprintBatchConfig = FootprintBatchConfig()
    grid: Optional[CoverageGridConfig] = None


class AccessBatchRequest(LeibnizBaseModel):
    """Batch ground station access for N spacecraft."""

    trajectory_indices: list[int]
    stations: list[str]
    body_radius_km: float = 6378.137
    reference_body: str = "earth"
    config: AccessAnalysisConfig = AccessAnalysisConfig()
