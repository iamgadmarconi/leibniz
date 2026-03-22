from __future__ import annotations

from typing import Any, Optional

import numpy as np

from ..catalog.groundstations import GroundStation
from ..types.configs.coverage import AccessAnalysisConfig, CoverageGridConfig
from ..types.models.coverage import (
    AccessWindowResult,
    CoverageGridResult,
    CoverageSummaryResult,
    FootprintResult,
    SwathResult,
)
from ..types.models.trajectory import Trajectory
from .instruments.instrument import Instrument


class CoverageAnalyzer:
    """Orchestrates coverage analysis with automatic body-fixed frame transformation.

    Accepts ECLIPJ2000 trajectories and body ephemeris from simulation results,
    transforms to body-fixed frame internally, then calls Rust coverage functions.

    Usage::

        analyzer = CoverageAnalyzer()

        # From simulation result (handles body-fixed transform internally)
        windows = analyzer.access_windows(
            trajectory, stations,
            body_ephemeris=body_ephem,
            sample_times=sample_times,
        )

        # Low-level: pre-transformed body-fixed arrays
        windows = analyzer.access_windows_raw(positions_bf, times, stations)
    """

    def __init__(
        self,
        body_radius_km: float = 6378.137,
        reference_body: str = "earth",
    ) -> None:
        self._body_radius_km = body_radius_km
        self._reference_body = reference_body

    # -- High-level API (accepts Trajectory + body_ephemeris) -----------------

    def access_windows(
        self,
        trajectory: Trajectory,
        stations: list[GroundStation],
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        config: AccessAnalysisConfig | None = None,
    ) -> list[AccessWindowResult]:
        pos, vel, times = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        return self.access_windows_raw(pos, times, stations, config=config)

    def elevation_series(
        self,
        trajectory: Trajectory,
        station: GroundStation,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
    ) -> np.ndarray:
        pos, _vel, _times = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        return self.elevation_series_raw(pos, station)

    def footprint(
        self,
        trajectory: Trajectory,
        instrument: Instrument,
        index: int,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        n_boundary: int = 64,
    ) -> FootprintResult | None:
        pos, vel, times = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        if index < 0 or index >= len(pos):
            return None
        return self.footprint_raw(
            instrument, list(pos[index]), list(vel[index]),
            epoch_s=float(times[index]), n_boundary=n_boundary,
        )

    def swath(
        self,
        trajectory: Trajectory,
        instrument: Instrument,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
    ) -> SwathResult:
        pos, vel, times = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        return self.swath_raw(pos, vel, times, instrument)

    def coverage_grid(
        self,
        trajectory: Trajectory,
        instrument: Instrument,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        grid: CoverageGridConfig | None = None,
    ) -> CoverageGridResult:
        pos, vel, times = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        return self.coverage_grid_raw(pos, vel, times, instrument, grid=grid)

    # -- Low-level API (pre-transformed body-fixed arrays) --------------------

    def access_windows_raw(
        self,
        positions_bf: np.ndarray,
        times: np.ndarray,
        stations: list[GroundStation],
        *,
        config: AccessAnalysisConfig | None = None,
    ) -> list[AccessWindowResult]:
        from leibniz._native import compute_access_windows

        cfg = config or AccessAnalysisConfig()
        native_stations = [s.to_native() for s in stations]
        pos_arr = np.ascontiguousarray(positions_bf, dtype=np.float64)
        t_arr = np.asarray(times, dtype=np.float64)

        results = compute_access_windows(
            stations=native_stations,
            positions=pos_arr,
            times=t_arr,
            body_radius_km=self._body_radius_km,
            brent_tol_s=cfg.brent_tol_s,
            tca_tol_s=cfg.tca_tol_s,
        )
        return [AccessWindowResult(**w) for w in results]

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
    ) -> FootprintResult | None:
        from leibniz._native import compute_footprint

        result = compute_footprint(
            sensor=instrument.to_native(),
            position=position_bf,
            velocity=velocity_bf,
            body_radius_km=self._body_radius_km,
            epoch_s=epoch_s,
            n_boundary=n_boundary,
        )
        if result is None:
            return None
        return FootprintResult(
            epoch_s=result["epoch_s"],
            center_lat_deg=result["center_lat_deg"],
            center_lon_deg=result["center_lon_deg"],
            boundary_lat_deg=result["boundary_lat_deg"].tolist(),
            boundary_lon_deg=result["boundary_lon_deg"].tolist(),
            area_km2=result["area_km2"],
        )

    def swath_raw(
        self,
        positions_bf: np.ndarray,
        velocities_bf: np.ndarray,
        times: np.ndarray,
        instrument: Instrument,
    ) -> SwathResult:
        from leibniz._native import compute_swath

        result = compute_swath(
            sensor=instrument.to_native(),
            positions=np.ascontiguousarray(positions_bf, dtype=np.float64),
            velocities=np.ascontiguousarray(velocities_bf, dtype=np.float64),
            times=np.asarray(times, dtype=np.float64),
            body_radius_km=self._body_radius_km,
        )
        return SwathResult(
            epochs=result["epochs"].tolist(),
            center_lat_deg=result["center_lat_deg"].tolist(),
            center_lon_deg=result["center_lon_deg"].tolist(),
            left_lat_deg=result["left_lat_deg"].tolist(),
            left_lon_deg=result["left_lon_deg"].tolist(),
            right_lat_deg=result["right_lat_deg"].tolist(),
            right_lon_deg=result["right_lon_deg"].tolist(),
            swath_width_km=result["swath_width_km"].tolist(),
        )

    def coverage_grid_raw(
        self,
        positions_bf: np.ndarray,
        velocities_bf: np.ndarray,
        times: np.ndarray,
        instrument: Instrument,
        *,
        grid: CoverageGridConfig | None = None,
    ) -> CoverageGridResult:
        from leibniz._native import CoverageGrid, compute_coverage_grid

        cfg = grid or CoverageGridConfig()
        native_grid = CoverageGrid(
            lat_bounds=list(cfg.lat_bounds),
            lon_bounds=list(cfg.lon_bounds),
            resolution_deg=cfg.resolution_deg,
        )

        result = compute_coverage_grid(
            sensor=instrument.to_native(),
            positions=np.ascontiguousarray(positions_bf, dtype=np.float64),
            velocities=np.ascontiguousarray(velocities_bf, dtype=np.float64),
            times=np.asarray(times, dtype=np.float64),
            body_radius_km=self._body_radius_km,
            grid=native_grid,
        )

        cells = result["cells"]
        summary_d = result["summary"]

        return CoverageGridResult(
            n_lat=result["n_lat"],
            n_lon=result["n_lon"],
            lat_deg=cells["lat_deg"].tolist(),
            lon_deg=cells["lon_deg"].tolist(),
            num_passes=cells["num_passes"].tolist(),
            total_dwell_s=cells["total_dwell_s"].tolist(),
            mean_revisit_s=cells["mean_revisit_s"].tolist(),
            max_gap_s=cells["max_gap_s"].tolist(),
            summary=CoverageSummaryResult(**summary_d),
        )

    # -- Internal: body-fixed frame transformation ----------------------------

    def _to_body_fixed(
        self,
        trajectory: Trajectory,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Transform an ECLIPJ2000 trajectory to the body-fixed frame.

        Uses the native frame transform (same as the /api/reframe endpoint).

        Returns:
            (positions_bf, velocities_bf, times) as numpy arrays.
            positions_bf: (N, 3) body-fixed positions in km.
            velocities_bf: (N, 3) body-fixed velocities in km/s.
            times: (N,) relative times in seconds.
        """
        import leibniz._native as _native
        from ..api.frames import _unpack_frame_ephemeris

        # Compute absolute ET times for the body-fixed rotation
        if sample_times is not None:
            times_et = np.asarray(sample_times, dtype=np.float64)
        elif trajectory.epoch_offset is not None:
            epoch_val = trajectory.epoch_offset.value
            times_et = np.array(
                [epoch_val + t for t in trajectory.times], dtype=np.float64,
            )
        else:
            times_et = np.asarray(trajectory.times, dtype=np.float64)

        raw = _unpack_frame_ephemeris(_native.transform_frame_bundle(
            body_ephemeris,
            trajectory.states,
            "body_fixed_rotating",
            self._reference_body,
            sample_times=times_et,
            trajectory_times=times_et,
        ))

        bf_states = raw.get("states") or raw.get("trajectory_states")
        if bf_states is None:
            bf_arr = np.zeros((len(trajectory.times), 6), dtype=np.float64)
        elif hasattr(bf_states, "tolist"):
            bf_arr = np.asarray(bf_states, dtype=np.float64)
        else:
            bf_arr = np.array(bf_states, dtype=np.float64)

        if bf_arr.ndim == 1:
            bf_arr = bf_arr.reshape(-1, 6)

        positions = np.ascontiguousarray(bf_arr[:, :3])
        velocities = np.ascontiguousarray(bf_arr[:, 3:6])
        times = np.asarray(trajectory.times, dtype=np.float64)

        return positions, velocities, times
