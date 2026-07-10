from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np
import leibniz._native as _native

from ..mission.ground_stations import GroundStation
from ..runtime.context import Context
from ..mission.instruments.instrument import Instrument
from ..mission.scenario import Scenario


@dataclass(frozen=True)
class AnalysisBudget:
    """Checked access/coverage resource limits.

    Values default to the native mission-profile limits. Supplying this to a
    :class:`CoverageAnalyzer` applies the same typed budget to Python
    preflight and native execution for access windows, coverage grids, and raw
    elevation, swath, and footprint-series methods.
    """

    max_samples: int = int(_native.MAX_ANALYSIS_SAMPLES)
    max_cells: int = int(_native.MAX_COVERAGE_CELLS)
    max_total_work: int = int(_native.MAX_ANALYSIS_WORK)
    max_refinement_iterations: int = int(_native.MAX_ACCESS_REFINEMENT_ITERATIONS)

    def __post_init__(self) -> None:
        for name in (
            "max_samples",
            "max_cells",
            "max_total_work",
            "max_refinement_iterations",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")

    def to_native(self):
        return _native.AnalysisBudget(
            max_samples=self.max_samples,
            max_cells=self.max_cells,
            max_total_work=self.max_total_work,
            max_refinement_iterations=self.max_refinement_iterations,
        )


@dataclass
class CoverageGridConfig:
    lat_bounds: tuple[float, float] = (-90.0, 90.0)
    lon_bounds: tuple[float, float] = (-180.0, 180.0)
    resolution_deg: float = 1.0


def _validate_sample_count(
    label: str,
    values,
    budget: AnalysisBudget | None = None,
) -> None:
    """Reject unbounded raw arrays before NumPy can copy/materialize them."""
    count = len(values)
    if count == 0:
        raise ValueError(f"{label} must contain at least one sample")
    limit = int(_native.MAX_ANALYSIS_SAMPLES) if budget is None else budget.max_samples
    if count > limit:
        raise ValueError(
            f"{label} sample count {count} exceeds the supported limit of {limit}"
        )


def _validate_aligned_coverage_samples(
    positions_bf,
    velocities_bf,
    times,
    frame_basis=None,
    body_center_ecl=None,
    budget: AnalysisBudget | None = None,
) -> None:
    """Validate sample cardinality before any contiguous NumPy conversion."""
    _validate_sample_count("positions_bf", positions_bf, budget)
    expected = len(positions_bf)
    for label, values in (("velocities_bf", velocities_bf), ("times", times)):
        _validate_sample_count(label, values, budget)
        if len(values) != expected:
            raise ValueError(
                f"{label} length {len(values)} does not match positions_bf length {expected}"
            )

    if (frame_basis is None) != (body_center_ecl is None):
        raise ValueError("frame_basis and body_center_ecl must be supplied together")
    for label, values in (
        ("frame_basis", frame_basis),
        ("body_center_ecl", body_center_ecl),
    ):
        if values is not None:
            _validate_sample_count(label, values, budget)
            if len(values) != expected:
                raise ValueError(
                    f"{label} length {len(values)} does not match positions_bf length {expected}"
                )

    if not np.isfinite(times).all():
        raise ValueError("times must contain only finite values")
    if expected > 1 and not np.all(np.diff(times) > 0.0):
        raise ValueError("times must be strictly increasing")


def _sample_grid_count(
    time_span: tuple[float, float],
    sample_step_s: float,
) -> int:
    """Mirror Rust ``SampleGrid`` interval normalization exactly."""
    start_s, end_s = time_span
    interval_ratio = (end_s - start_s) / sample_step_s
    if not math.isfinite(interval_ratio):
        raise ValueError("analysis sample count is not finite and representable")

    raw_interval_count = math.ceil(interval_ratio)
    if raw_interval_count < 1:
        raise ValueError("analysis sample count is not finite and representable")
    interval_count = raw_interval_count
    if raw_interval_count > 1:
        previous_interval_count = raw_interval_count - 1
        would_be_penultimate = start_s + previous_interval_count * sample_step_s
        if would_be_penultimate >= end_s:
            interval_count = previous_interval_count
    return interval_count + 1


def _validate_explicit_sample_grid(
    time_span: tuple[float, float] | None,
    sample_step_s: float,
    budget: AnalysisBudget | None = None,
) -> None:
    """Preflight an explicit timeline before converting other Python inputs."""
    if not math.isfinite(sample_step_s) or sample_step_s <= 0.0:
        raise ValueError("sample_step_s must be finite and greater than zero")
    if time_span is None:
        return
    start_s, end_s = time_span
    if not math.isfinite(start_s) or not math.isfinite(end_s) or end_s <= start_s:
        raise ValueError("time_span must contain finite values with end after start")
    count = _sample_grid_count(time_span, sample_step_s)
    limit = int(_native.MAX_ANALYSIS_SAMPLES) if budget is None else budget.max_samples
    if count > limit:
        raise ValueError(
            f"analysis sample count {count} exceeds the supported limit of {limit}"
        )


def _validate_coverage_grid_config(
    grid: CoverageGridConfig,
    budget: AnalysisBudget | None,
) -> None:
    if not math.isfinite(grid.resolution_deg) or grid.resolution_deg <= 0.0:
        raise ValueError("resolution_deg must be finite and > 0")
    lat_min, lat_max = grid.lat_bounds
    lon_min, lon_max = grid.lon_bounds
    if (
        not math.isfinite(lat_min)
        or not math.isfinite(lat_max)
        or lat_min < -90.0
        or lat_max > 90.0
        or lat_min >= lat_max
    ):
        raise ValueError("lat_bounds must be finite, ordered, and within [-90, 90]")
    if not math.isfinite(lon_min) or not math.isfinite(lon_max) or lon_min >= lon_max:
        raise ValueError("lon_bounds must be finite and ordered")
    n_lat = math.ceil((lat_max - lat_min) / grid.resolution_deg)
    n_lon = math.ceil((lon_max - lon_min) / grid.resolution_deg)
    cells = n_lat * n_lon
    limit = int(_native.MAX_COVERAGE_CELLS) if budget is None else budget.max_cells
    if cells > limit:
        raise ValueError(
            f"coverage cell count {cells} exceeds the supported limit of {limit}"
        )


class CoverageAnalyzer:
    """Orchestrates coverage analysis via the access-based Rust engine.

    All frame transforms happen inside SPICE/Rust — callers pass
    Trajectory objects directly, not pre-transformed body-fixed arrays.

    Usage::

        analyzer = CoverageAnalyzer()

        windows = analyzer.access_windows(trajectory, stations, scenario=scenario, ctx=ctx)
        grid    = analyzer.coverage_grid(
            trajectory, instrument, reference_body="earth", scenario=scenario, ctx=ctx
        )
    """

    def __init__(
        self,
        *,
        body_radius_km: float | None = None,
        budget: AnalysisBudget | None = None,
    ) -> None:
        if budget is not None and not isinstance(budget, AnalysisBudget):
            raise TypeError("budget must be an AnalysisBudget or None")
        self._body_radius_km = body_radius_km
        self._budget = budget

    def _native_budget_kwargs(self) -> dict[str, object]:
        if self._budget is None:
            return {}
        return {"budget": self._budget.to_native()}

    # -- Access windows --------------------------------------------------------

    def access_windows(
        self,
        trajectory,
        stations: list[GroundStation],
        *,
        scenario: Scenario,
        ctx: Context,
        time_span: tuple[float, float] | None = None,
        sample_step_s: float = 30.0,
    ) -> list[list]:
        """Compute access windows between a trajectory and ground stations.

        Each station's parent body is read from ``station.body_name``; all
        stations in one call must share the same body.

        Args:
            trajectory: Trajectory object (must have epoch_et).
            stations: Ground stations to compute access for.
            time_span: Optional (start_et, end_et) override. Defaults to
                the trajectory's time bounds.
            sample_step_s: Sample interval for coarse search (seconds).

        Returns:
            List of access window lists, one per station.
        """
        _validate_explicit_sample_grid(time_span, sample_step_s, self._budget)
        return _native.compute_scenario_access_windows(
            scenario.to_native_spec(),
            trajectory,
            [station.to_native() for station in stations],
            ctx.native,
            time_span=time_span,
            sample_step_s=sample_step_s,
            **self._native_budget_kwargs(),
        )

    # -- Inter-satellite access -----------------------------------------------

    def inter_satellite_access(
        self,
        trajectory_a,
        trajectory_b,
        *,
        scenario: Scenario,
        ctx: Context,
        occluder_bodies: list[str] | None = None,
        time_span: tuple[float, float] | None = None,
        sample_step_s: float = 30.0,
    ):
        """Compute inter-satellite access windows between two trajectories.

        Args:
            trajectory_a: Observer trajectory (must have epoch_et).
            trajectory_b: Target trajectory (must have epoch_et).
            scenario: Scenario describing the world (bodies, central body).
            ctx: Runtime context with a loaded SPICE backend.
            occluder_bodies: List of body keys that may occlude the line of
                sight. When ``None`` (default), every body in the scenario is
                treated as a potential occluder. When ``[]``, no occlusion
                constraint is applied — the resulting windows span the full
                time range (pure geometry, no occlusion).
            time_span: Optional ``(start_et, end_et)`` override. Defaults to
                ``trajectory_a``'s absolute time bounds.
            sample_step_s: Sample interval for coarse search (seconds).

        Returns:
            List of access windows.
        """
        _validate_explicit_sample_grid(time_span, sample_step_s, self._budget)
        return _native.compute_inter_satellite_access(
            scenario.to_native_spec(),
            trajectory_a,
            trajectory_b,
            ctx.native,
            occluder_bodies=occluder_bodies,
            time_span=time_span,
            sample_step_s=sample_step_s,
            **self._native_budget_kwargs(),
        )

    # -- Coverage grid ---------------------------------------------------------

    def coverage_grid(
        self,
        trajectory,
        instrument: Instrument,
        *,
        reference_body: str,
        scenario: Scenario,
        ctx: Context,
        time_span: tuple[float, float] | None = None,
        grid: CoverageGridConfig | None = None,
        sample_step_s: float = 30.0,
    ):
        """Compute coverage grid using access primitives.

        Args:
            trajectory: Trajectory object (must have epoch_et).
            instrument: Sensor instrument.
            reference_body: Parent body (catalog key) that the coverage grid
                is expressed over. Passed directly through to the native
                scenario-backed coverage service.
            time_span: Optional (start_et, end_et) override.
            grid: Coverage grid config.
            sample_step_s: Sample interval for coarse search (seconds).

        Returns:
            CoverageGridResult from native.
        """
        from leibniz._native import CoverageGrid

        cfg = CoverageGridConfig() if grid is None else grid
        if not isinstance(cfg, CoverageGridConfig):
            raise TypeError("grid must be a CoverageGridConfig or None")
        _validate_coverage_grid_config(cfg, self._budget)
        native_grid = CoverageGrid(
            lat_bounds=list(cfg.lat_bounds),
            lon_bounds=list(cfg.lon_bounds),
            resolution_deg=cfg.resolution_deg,
        )
        _validate_explicit_sample_grid(time_span, sample_step_s, self._budget)

        return _native.compute_scenario_coverage_grid(
            scenario.to_native_spec(),
            trajectory,
            instrument.to_native(),
            ctx.native,
            reference_body=reference_body,
            time_span=time_span,
            grid=native_grid,
            sample_step_s=sample_step_s,
            **self._native_budget_kwargs(),
        )

    # -- Geometric queries (body-fixed input) ----------------------------------

    def elevation_series_raw(
        self,
        positions_bf: np.ndarray,
        station: GroundStation,
    ) -> np.ndarray:
        from leibniz._native import compute_elevation_series

        _validate_sample_count("positions_bf", positions_bf, self._budget)
        return compute_elevation_series(
            station=station.to_native(),
            positions=np.ascontiguousarray(positions_bf, dtype=np.float64),
            **self._native_budget_kwargs(),
        )

    def footprint_raw(
        self,
        instrument: Instrument,
        position_bf: list[float],
        velocity_bf: list[float],
        *,
        epoch_s: float = 0.0,
        n_boundary: int = 64,
    ):
        from leibniz._native import compute_footprint

        return compute_footprint(
            sensor=instrument.to_native(),
            position=position_bf,
            velocity=velocity_bf,
            body_radius_km=self._required_body_radius_km(),
            epoch_s=epoch_s,
            n_boundary=n_boundary,
        )

    def swath_raw(
        self,
        positions_bf: np.ndarray,
        velocities_bf: np.ndarray,
        times: np.ndarray,
        instrument: Instrument,
    ):
        from leibniz._native import compute_swath

        _validate_aligned_coverage_samples(
            positions_bf,
            velocities_bf,
            times,
            budget=self._budget,
        )
        return compute_swath(
            sensor=instrument.to_native(),
            positions=np.ascontiguousarray(positions_bf, dtype=np.float64),
            velocities=np.ascontiguousarray(velocities_bf, dtype=np.float64),
            times=np.asarray(times, dtype=np.float64),
            body_radius_km=self._required_body_radius_km(),
            **self._native_budget_kwargs(),
        )

    def footprint_series_raw(
        self,
        positions_bf: np.ndarray,
        velocities_bf: np.ndarray,
        times: np.ndarray,
        instrument: Instrument,
        *,
        stride: int = 10,
        n_boundary: int = 32,
        frame_basis: np.ndarray | None = None,
        body_center_ecl: np.ndarray | None = None,
    ):
        from leibniz._native import compute_footprint_series

        _validate_aligned_coverage_samples(
            positions_bf,
            velocities_bf,
            times,
            frame_basis,
            body_center_ecl,
            budget=self._budget,
        )
        if stride <= 0:
            raise ValueError("stride must be greater than zero")
        return compute_footprint_series(
            sensor=instrument.to_native(),
            positions=np.ascontiguousarray(positions_bf, dtype=np.float64),
            velocities=np.ascontiguousarray(velocities_bf, dtype=np.float64),
            times=np.asarray(times, dtype=np.float64),
            body_radius_km=self._required_body_radius_km(),
            stride=stride,
            n_boundary=n_boundary,
            frame_basis=np.ascontiguousarray(frame_basis, dtype=np.float64)
            if frame_basis is not None
            else None,
            body_center_ecl=np.ascontiguousarray(body_center_ecl, dtype=np.float64)
            if body_center_ecl is not None
            else None,
            **self._native_budget_kwargs(),
        )

    def _required_body_radius_km(self) -> float:
        if self._body_radius_km is None:
            raise ValueError(
                "body_radius_km is required for raw body-fixed coverage utilities"
            )
        return self._body_radius_km
