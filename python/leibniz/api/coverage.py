from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..groundstations import GroundStation
from .instruments.instrument import Instrument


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

        analyzer = CoverageAnalyzer(body_radius_km=6378.137, reference_body="earth")

        windows = analyzer.access_windows(trajectory, stations)
        grid    = analyzer.coverage_grid(trajectory, instrument)
    """

    def __init__(
        self,
        *,
        body_radius_km: float,
        reference_body: str,
    ) -> None:
        from leibniz._native import Context
        self._body_radius_km = body_radius_km
        self._reference_body = reference_body
        self._ctx = Context()

    # -- Access windows --------------------------------------------------------

    def access_windows(
        self,
        trajectory,
        stations: list[GroundStation],
        *,
        time_span: tuple[float, float] | None = None,
        sample_step_s: float = 30.0,
    ) -> list[list]:
        """Compute access windows between a trajectory and ground stations.

        Args:
            trajectory: Trajectory object (must have epoch_et).
            stations: Ground stations to compute access for.
            time_span: Optional (start_et, end_et) override. Defaults to
                the trajectory's time bounds.
            sample_step_s: Sample interval for coarse search (seconds).

        Returns:
            List of access window lists, one per station.
        """
        from leibniz._native import (
            AccessConstraint as NativeConstraint,
            StateProvider as NativeProvider,
            compute_access_windows,
        )

        ctx = self._ctx
        observer = NativeProvider.from_trajectory(trajectory)

        if time_span is None:
            time_span = observer.time_bounds()

        results = []
        for station in stations:
            target = NativeProvider.ground_station(
                id=station.id,
                lat_deg=station.lat_deg,
                lon_deg=station.lon_deg,
                min_elevation_deg=station.min_elevation_deg,
                alt_km=getattr(station, "alt_km", 0.0),
                body=self._reference_body,
                body_radius_km=self._body_radius_km,
            )
            native_gs = station.to_native()
            constraint = NativeConstraint.elevation(station=native_gs)
            windows = compute_access_windows(
                observer, target, [constraint], time_span, ctx,
                sample_step_s=sample_step_s,
            )
            results.append(windows)
        return results

    # -- Coverage grid ---------------------------------------------------------

    def coverage_grid(
        self,
        trajectory,
        instrument: Instrument,
        *,
        time_span: tuple[float, float] | None = None,
        grid: CoverageGridConfig | None = None,
        sample_step_s: float = 30.0,
    ):
        """Compute coverage grid using access primitives.

        Args:
            trajectory: Trajectory object (must have epoch_et).
            instrument: Sensor instrument.
            time_span: Optional (start_et, end_et) override.
            grid: Coverage grid config.
            sample_step_s: Sample interval for coarse search (seconds).

        Returns:
            CoverageGridResult from native.
        """
        from leibniz._native import (
            CoverageGrid,
            StateProvider as NativeProvider,
            compute_coverage_grid,
        )

        ctx = self._ctx
        observer = NativeProvider.from_trajectory(trajectory)

        if time_span is None:
            time_span = observer.time_bounds()

        cfg = grid or CoverageGridConfig()
        native_grid = CoverageGrid(
            lat_bounds=list(cfg.lat_bounds),
            lon_bounds=list(cfg.lon_bounds),
            resolution_deg=cfg.resolution_deg,
        )

        return compute_coverage_grid(
            providers=[observer],
            sensors=[instrument.to_native()],
            body_name=self._reference_body,
            body_radius_km=self._body_radius_km,
            time_span=time_span,
            ctx=ctx,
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
            body_radius_km=self._body_radius_km,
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
            body_radius_km=self._body_radius_km,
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
            body_radius_km=self._body_radius_km,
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
            body_radius_km=self._body_radius_km,
            stride=max(1, stride),
            n_boundary=n_boundary,
            frame_basis=np.ascontiguousarray(frame_basis, dtype=np.float64) if frame_basis is not None else None,
            body_center_ecl=np.ascontiguousarray(body_center_ecl, dtype=np.float64) if body_center_ecl is not None else None,
        )
