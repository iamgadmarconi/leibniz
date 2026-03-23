from typing import Optional

from ..base import LeibnizBaseModel


class AccessWindowResult(LeibnizBaseModel):
    station_id: str
    aos_s: float
    los_s: float
    tca_s: float
    duration_s: float
    max_elevation_deg: float
    aos_azimuth_deg: float
    los_azimuth_deg: float
    tca_range_km: float


class AccessSummaryResult(LeibnizBaseModel):
    total_access_time_s: float
    max_gap_s: float
    mean_gap_s: float
    num_passes: int


class FootprintResult(LeibnizBaseModel):
    epoch_s: float
    center_lat_deg: float
    center_lon_deg: float
    boundary_lat_deg: list[float]
    boundary_lon_deg: list[float]
    area_km2: float


class SwathResult(LeibnizBaseModel):
    epochs: list[float]
    center_lat_deg: list[float]
    center_lon_deg: list[float]
    left_lat_deg: list[float]
    left_lon_deg: list[float]
    right_lat_deg: list[float]
    right_lon_deg: list[float]
    swath_width_km: list[float]


class FootprintSeriesResult(LeibnizBaseModel):
    epochs: list[float]
    centers_lat_deg: list[float]
    centers_lon_deg: list[float]
    boundaries_lat_deg: list[list[float]]
    boundaries_lon_deg: list[list[float]]
    areas_km2: list[float]
    boundaries_ecl_km: Optional[list[list[list[float]]]] = None


class CoverageSummaryResult(LeibnizBaseModel):
    coverage_fraction: float
    mean_revisit_s: float
    max_gap_s: float
    total_passes: int
    n_cells: int
    n_covered_cells: int


class CoverageGridResult(LeibnizBaseModel):
    n_lat: int
    n_lon: int
    lat_deg: list[float]
    lon_deg: list[float]
    num_passes: list[int]
    total_dwell_s: list[float]
    mean_revisit_s: list[float]
    max_gap_s: list[float]
    summary: CoverageSummaryResult


# ---------------------------------------------------------------------------
# Batch response schemas
# ---------------------------------------------------------------------------


class SensorCoverageResultItem(LeibnizBaseModel):
    """One spacecraft's sensor coverage result within a batch."""

    trajectory_index: int
    footprint_series: Optional[dict] = None
    grid: Optional[dict] = None
    error: Optional[str] = None


class SensorBatchResponse(LeibnizBaseModel):
    """Response from batch sensor coverage analysis."""

    results: list[SensorCoverageResultItem]
    wall_time_ms: Optional[float] = None


class AccessResultItem(LeibnizBaseModel):
    """One spacecraft's access windows within a batch."""

    trajectory_index: int
    access_windows: list[AccessWindowResult]


class AccessBatchResponse(LeibnizBaseModel):
    """Response from batch ground station access analysis."""

    results: list[AccessResultItem]
