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
    FootprintSeriesResult,
    SwathResult,
)
from ..types.models.trajectory import Trajectory
from .instruments.instrument import Instrument


class CoverageAnalyzer:
    """Orchestrates coverage analysis with automatic body-fixed frame transformation.

    Accepts ECLIPJ2000 trajectories and body ephemeris from simulation results,
    transforms to body-fixed frame internally, then calls Rust coverage functions.

    Usage::

        analyzer = CoverageAnalyzer(body_radius_km=6378.137, reference_body="earth")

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
        *,
        body_radius_km: float,
        reference_body: str,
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
        pos, vel, times, *_ = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        return self.access_windows_raw(pos, times, stations, config=config)

    def elevation_series(
        self,
        trajectory: Trajectory,
        station: GroundStation,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
    ) -> np.ndarray:
        pos, _vel, _times, *_ = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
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
        pos, vel, times, *_ = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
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
        pos, vel, times, *_ = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        return self.swath_raw(pos, vel, times, instrument)

    def footprint_series(
        self,
        trajectory: Trajectory,
        instrument: Instrument,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        stride: int = 10,
        n_boundary: int = 32,
    ) -> FootprintSeriesResult:
        pos, vel, times, frame_basis, body_center_ecl = self._to_body_fixed(
            trajectory, body_ephemeris, sample_times,
            include_frame_basis=True,
        )
        return self.footprint_series_raw(
            pos, vel, times, instrument,
            stride=stride, n_boundary=n_boundary,
            frame_basis=frame_basis, body_center_ecl=body_center_ecl,
        )

    def coverage_grid(
        self,
        trajectory: Trajectory,
        instrument: Instrument,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        grid: CoverageGridConfig | None = None,
    ) -> CoverageGridResult:
        pos, vel, times, *_ = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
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
    ) -> FootprintSeriesResult:
        from leibniz._native import compute_footprint_series

        result = compute_footprint_series(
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

        ecl_raw = result.get("boundaries_ecl_km")
        boundaries_ecl = None
        if ecl_raw is not None:
            boundaries_ecl = [arr.tolist() for arr in ecl_raw]

        return FootprintSeriesResult(
            epochs=result["epochs"].tolist(),
            centers_lat_deg=result["centers_lat_deg"].tolist(),
            centers_lon_deg=result["centers_lon_deg"].tolist(),
            boundaries_lat_deg=[arr.tolist() for arr in result["boundaries_lat_deg"]],
            boundaries_lon_deg=[arr.tolist() for arr in result["boundaries_lon_deg"]],
            areas_km2=result["areas_km2"].tolist(),
            boundaries_ecl_km=boundaries_ecl,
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

    # -- Batch methods (array-first, two native calls) -------------------------

    def sensor_batch(
        self,
        trajectories: list[Trajectory],
        instruments: list[Instrument],
        trajectory_indices: list[int],
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        footprint_stride: int = 10,
        n_boundary: int = 32,
        grid: CoverageGridConfig | None = None,
    ) -> list[dict]:
        """Batch sensor coverage for N spacecraft (two native calls, zero Python loops over trajectories).

        Args:
            trajectories: All trajectories from the simulation result.
            instruments: One instrument per item (parallel to trajectory_indices).
            trajectory_indices: Which trajectory index each instrument applies to.
            body_ephemeris: Shared body ephemeris from the simulation.
            sample_times: Shared sample times for body-fixed frame transform.
            footprint_stride: Stride for footprint series.
            n_boundary: Number of footprint boundary points.
            grid: Optional coverage grid config (applied to all items).

        Returns:
            List of result dicts parallel to trajectory_indices.
            Each has "footprint_series" dict and optional "grid" dict, or None on error.
        """
        import leibniz._native as _native

        if not trajectory_indices:
            return []

        # Batch body-fixed transforms — single Rust/rayon call for all trajectories
        bf_results = self._to_body_fixed_batch(
            trajectories, trajectory_indices, body_ephemeris, sample_times,
        )

        # Compute frame basis + body center once (shared across all items)
        frame_basis = None
        body_center_ecl = None
        if sample_times is not None:
            times_et = np.asarray(sample_times, dtype=np.float64)
        else:
            traj0 = trajectories[trajectory_indices[0]]
            if traj0.epoch_offset is not None:
                times_et = np.array(
                    [traj0.epoch_offset.value + t for t in traj0.times], dtype=np.float64,
                )
            else:
                times_et = np.asarray(traj0.times, dtype=np.float64)
        import logging
        _log = logging.getLogger(__name__)
        try:
            fb = _native.compute_frame_xyz_basis(
                body_ephemeris, "body_fixed_rotating",
                self._reference_body, sample_times=times_et,
            )
            frame_basis = np.asarray(fb["basis"], dtype=np.float64)
            _log.info("sensor_batch: frame_basis computed, shape=%s", frame_basis.shape)
        except Exception as exc:
            _log.warning("sensor_batch: frame_basis computation failed: %s", exc, exc_info=True)
        ref_ephem = body_ephemeris.get(self._reference_body)
        if ref_ephem is not None:
            if hasattr(ref_ephem, "positions"):
                body_center_ecl = np.array(ref_ephem.positions, dtype=np.float64)[:, :3]
            else:
                body_center_ecl = np.array(ref_ephem, dtype=np.float64)[:, :3]
            _log.info("sensor_batch: body_center_ecl extracted, shape=%s", body_center_ecl.shape)
        else:
            _log.warning(
                "sensor_batch: no ephemeris for ref=%r, available keys=%s",
                self._reference_body, list(body_ephemeris.keys()),
            )

        # Build native batch items from pre-computed body-fixed data
        batch_items = []
        native_grid = None
        if grid is not None:
            native_grid = _native.CoverageGrid(
                lat_bounds=[grid.lat_bounds[0], grid.lat_bounds[1]],
                lon_bounds=[grid.lon_bounds[0], grid.lon_bounds[1]],
                resolution_deg=grid.resolution_deg,
            )

        for (pos, vel, times), instr in zip(bf_results, instruments):
            item = {
                "positions": np.ascontiguousarray(pos, dtype=np.float64),
                "velocities": np.ascontiguousarray(vel, dtype=np.float64),
                "times": np.asarray(times, dtype=np.float64),
                "sensor": instr.to_native(),
                "body_radius_km": self._body_radius_km,
                "footprint_stride": footprint_stride,
                "n_boundary": n_boundary,
            }
            if native_grid is not None:
                item["grid"] = native_grid
            if frame_basis is not None:
                item["frame_basis"] = np.ascontiguousarray(frame_basis, dtype=np.float64)
            if body_center_ecl is not None:
                item["body_center_ecl"] = np.ascontiguousarray(body_center_ecl, dtype=np.float64)
            batch_items.append(item)

        # Single native call — Rust rayon parallel
        batch_result = _native.compute_sensor_coverage_batch(batch_items)

        # Unpack results parallel to input
        results = []
        for i, r in enumerate(batch_result["results"]):
            if r is None:
                error = batch_result["errors"][i]
                results.append({"error": str(error) if error else "Unknown error"})
            else:
                results.append(r)

        return results

    def access_batch(
        self,
        trajectories: list[Trajectory],
        trajectory_indices: list[int],
        stations: list[GroundStation],
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        config: AccessAnalysisConfig | None = None,
    ) -> list[list[AccessWindowResult]]:
        """Batch ground station access analysis for N spacecraft.

        Body-fixed transforms are batched into a single Rust/rayon call.
        Access window computation runs per-trajectory in Rust.

        Returns list of access window lists, one per trajectory_index.
        """
        if not trajectory_indices:
            return []

        cfg = config or AccessAnalysisConfig()

        # Batch body-fixed transforms — single native call for all trajectories
        bf_results = self._to_body_fixed_batch(
            trajectories, trajectory_indices, body_ephemeris, sample_times,
        )

        # Batch access window computation — single native call
        from leibniz._native import compute_access_windows_batch

        native_stations = [s.to_native() for s in stations]
        traj_dicts = [
            {
                "positions": np.ascontiguousarray(pos, dtype=np.float64),
                "times": np.asarray(times, dtype=np.float64),
            }
            for pos, _vel, times in bf_results
        ]
        batch_results = compute_access_windows_batch(
            native_stations, traj_dicts,
            self._body_radius_km, cfg.brent_tol_s, cfg.tca_tol_s,
        )
        return [
            [AccessWindowResult(**w) for w in traj_windows]
            for traj_windows in batch_results
        ]

    # -- Internal: batch body-fixed frame transformation ----------------------

    def _to_body_fixed_batch(
        self,
        trajectories: list[Trajectory],
        trajectory_indices: list[int],
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
    ) -> list[tuple[np.ndarray, np.ndarray, np.ndarray]]:
        """Batch-transform multiple trajectories to body-fixed frame.

        Uses batch_transform_frame_bundle for a single Rust/rayon call instead
        of N sequential _to_body_fixed calls.

        Returns:
            List of (positions_bf, velocities_bf, times) tuples, one per index.
        """
        import leibniz._native as _native
        from ..api.frames import _unpack_frame_ephemeris

        selected = [trajectories[i] for i in trajectory_indices]

        # Compute shared times_et
        if sample_times is not None:
            times_et = np.asarray(sample_times, dtype=np.float64)
        else:
            # Fall back to first trajectory's epoch for shared times
            traj0 = selected[0]
            if traj0.epoch_offset is not None:
                epoch_val = traj0.epoch_offset.value
                times_et = np.array(
                    [epoch_val + t for t in traj0.times], dtype=np.float64,
                )
            else:
                times_et = np.asarray(traj0.times, dtype=np.float64)

        all_states = [
            traj.states.tolist() if isinstance(traj.states, np.ndarray) else traj.states
            for traj in selected
        ]
        all_times = [times_et for _ in selected]

        raw = _unpack_frame_ephemeris(
            _native.batch_transform_frame_bundle(
                body_ephemeris,
                all_states,
                "body_fixed_rotating",
                self._reference_body,
                times_et,
                all_times,
                reference_index=0,
            )
        )

        states_list = raw.get("trajectory_states_list", [])
        results = []
        for i, traj in enumerate(selected):
            bf_states = states_list[i] if i < len(states_list) else None
            if bf_states is None:
                bf_arr = np.zeros((len(traj.times), 6), dtype=np.float64)
            elif hasattr(bf_states, "tolist"):
                bf_arr = np.asarray(bf_states, dtype=np.float64)
            else:
                bf_arr = np.array(bf_states, dtype=np.float64)

            if bf_arr.ndim == 1:
                bf_arr = bf_arr.reshape(-1, 6)

            positions = np.ascontiguousarray(bf_arr[:, :3])
            velocities = np.ascontiguousarray(bf_arr[:, 3:6])
            times = np.asarray(traj.times, dtype=np.float64)
            results.append((positions, velocities, times))

        return results

    # -- Internal: single body-fixed frame transformation ----------------------

    def _to_body_fixed(
        self,
        trajectory: Trajectory,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        include_frame_basis: bool = False,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, Optional[np.ndarray], Optional[np.ndarray]]:
        """Transform an ECLIPJ2000 trajectory to the body-fixed frame.

        Uses the native frame transform (same as the /api/reframe endpoint).

        Returns:
            (positions_bf, velocities_bf, times, frame_basis, body_center_ecl).
            positions_bf: (N, 3) body-fixed positions in km.
            velocities_bf: (N, 3) body-fixed velocities in km/s.
            times: (N,) relative times in seconds.
            frame_basis: (N, 3, 3) body-fixed-to-ecliptic basis (if requested).
            body_center_ecl: (N, 3) body center ecliptic positions (if requested).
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

        frame_basis = None
        body_center_ecl = None
        if include_frame_basis:
            import logging
            _log = logging.getLogger(__name__)
            try:
                fb = _native.compute_frame_xyz_basis(
                    body_ephemeris,
                    "body_fixed_rotating",
                    self._reference_body,
                    sample_times=times_et,
                )
                frame_basis = np.asarray(fb["basis"], dtype=np.float64)
                _log.info("_to_body_fixed: frame_basis computed, shape=%s", frame_basis.shape)
            except Exception as exc:
                _log.warning("_to_body_fixed: frame_basis failed: %s", exc, exc_info=True)

            # Extract body center ecliptic positions
            ref = self._reference_body
            ephem_raw = body_ephemeris.get(ref)
            if ephem_raw is not None:
                if hasattr(ephem_raw, "positions"):
                    body_center_ecl = np.array(ephem_raw.positions, dtype=np.float64)[:, :3]
                else:
                    body_center_ecl = np.array(ephem_raw, dtype=np.float64)[:, :3]
                _log.info("_to_body_fixed: body_center_ecl shape=%s", body_center_ecl.shape)
            else:
                _log.warning(
                    "_to_body_fixed: no ephemeris for ref=%r, keys=%s",
                    ref, list(body_ephemeris.keys()),
                )

        return positions, velocities, times, frame_basis, body_center_ecl
