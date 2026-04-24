from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import leibniz._native as _native

from ..mission.ground_stations import GroundStation
from ..runtime.context import Context
from ..mission.instruments.instrument import Instrument
from ..mission.scenario import Scenario


@dataclass
class CoverageGridConfig:
    lat_bounds: tuple[float, float] = (-90.0, 90.0)
    lon_bounds: tuple[float, float] = (-180.0, 180.0)
    resolution_deg: float = 1.0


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
    ) -> None:
        self._body_radius_km = body_radius_km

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
        return _native.compute_scenario_access_windows(
            scenario.to_native_spec(),
            trajectory,
            [station.to_native() for station in stations],
            ctx.native,
            time_span=time_span,
            sample_step_s=sample_step_s,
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
        return _native.compute_inter_satellite_access(
            scenario.to_native_spec(),
            trajectory_a,
            trajectory_b,
            ctx.native,
            occluder_bodies=occluder_bodies,
            time_span=time_span,
            sample_step_s=sample_step_s,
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

        cfg = grid or CoverageGridConfig()
        native_grid = CoverageGrid(
            lat_bounds=list(cfg.lat_bounds),
            lon_bounds=list(cfg.lon_bounds),
            resolution_deg=cfg.resolution_deg,
        )

        return _native.compute_scenario_coverage_grid(
            scenario.to_native_spec(),
            trajectory,
            instrument.to_native(),
            ctx.native,
            reference_body=reference_body,
            time_span=time_span,
            grid=native_grid,
            sample_step_s=sample_step_s,
        )

    # -- Geometric queries (body-fixed input) ----------------------------------

    def elevation_series_raw(
        self,
        positions_bf: np.ndarray,
        station: GroundStation,
    ) -> np.ndarray:
        from leibniz._native import compute_elevation_series

        return compute_elevation_series(
            station=station.to_native(),
            positions=np.ascontiguousarray(positions_bf, dtype=np.float64),
            body_radius_km=self._required_body_radius_km(),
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

        return compute_swath(
            sensor=instrument.to_native(),
            positions=np.ascontiguousarray(positions_bf, dtype=np.float64),
            velocities=np.ascontiguousarray(velocities_bf, dtype=np.float64),
            times=np.asarray(times, dtype=np.float64),
            body_radius_km=self._required_body_radius_km(),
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

        return compute_footprint_series(
            sensor=instrument.to_native(),
            positions=np.ascontiguousarray(positions_bf, dtype=np.float64),
            velocities=np.ascontiguousarray(velocities_bf, dtype=np.float64),
            times=np.asarray(times, dtype=np.float64),
            body_radius_km=self._required_body_radius_km(),
            stride=max(1, stride),
            n_boundary=n_boundary,
            frame_basis=np.ascontiguousarray(frame_basis, dtype=np.float64) if frame_basis is not None else None,
            body_center_ecl=np.ascontiguousarray(body_center_ecl, dtype=np.float64) if body_center_ecl is not None else None,
        )

    def _required_body_radius_km(self) -> float:
        if self._body_radius_km is None:
            raise ValueError(
                "body_radius_km is required for raw body-fixed coverage utilities"
            )
        return self._body_radius_km
