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
