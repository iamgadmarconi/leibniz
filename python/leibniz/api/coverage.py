from __future__ import annotations

from typing import Any, Optional

import numpy as np

from ..catalog.groundstations import GroundStation
from ..types.configs.coverage import AccessAnalysisConfig, CoverageGridConfig
from .frames import _extract_epoch_et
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
        trajectory: Any,
        stations: list[GroundStation],
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        config: AccessAnalysisConfig | None = None,
    ) -> list:
        pos, vel, times, *_ = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        return self.access_windows_raw(pos, times, stations, config=config)

    def access_v2(
        self,
        trajectory,
        stations: list[GroundStation],
        *,
        time_span: tuple[float, float] | None = None,
        sample_step_s: float = 30.0,
    ) -> list[list]:
        """Compute access windows using the new access-based API.

        Unlike ``access_windows()``, this does NOT require ``body_ephemeris``
        or pre-transformed body-fixed arrays. Frame transforms happen inside
        the Rust engine via SPICE.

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
            compute_access_v2,
        )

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
            windows = compute_access_v2(
                observer, target, [constraint], time_span,
                sample_step_s=sample_step_s,
            )
            results.append(windows)
        return results

    def coverage_grid_v2(
        self,
        trajectory,
        instrument: Instrument,
        *,
        time_span: tuple[float, float] | None = None,
        grid: CoverageGridConfig | None = None,
        sample_step_s: float = 30.0,
    ):
        """Compute coverage grid using the new access-based API.

        Unlike ``coverage_grid()``, this does NOT require ``body_ephemeris``
        or pre-transformed body-fixed arrays.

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
            compute_coverage_grid_v2,
        )

        observer = NativeProvider.from_trajectory(trajectory)

        if time_span is None:
            time_span = observer.time_bounds()

        cfg = grid or CoverageGridConfig()
        native_grid = CoverageGrid(
            lat_bounds=list(cfg.lat_bounds),
            lon_bounds=list(cfg.lon_bounds),
            resolution_deg=cfg.resolution_deg,
        )

        return compute_coverage_grid_v2(
            providers=[observer],
            sensors=[instrument.to_native()],
            body_name=self._reference_body,
            body_radius_km=self._body_radius_km,
            time_span=time_span,
            grid=native_grid,
            sample_step_s=sample_step_s,
        )

    def elevation_series(
        self,
        trajectory: Any,
        station: GroundStation,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
    ) -> np.ndarray:
        pos, _vel, _times, *_ = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        return self.elevation_series_raw(pos, station)

    def footprint(
        self,
        trajectory: Any,
        instrument: Instrument,
        index: int,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        n_boundary: int = 64,
    ):
        pos, vel, times, *_ = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        if index < 0 or index >= len(pos):
            return None
        return self.footprint_raw(
            instrument, list(pos[index]), list(vel[index]),
            epoch_s=float(times[index]), n_boundary=n_boundary,
        )

    def swath(
        self,
        trajectory: Any,
        instrument: Instrument,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
    ):
        pos, vel, times, *_ = self._to_body_fixed(trajectory, body_ephemeris, sample_times)
        return self.swath_raw(pos, vel, times, instrument)

    def footprint_series(
        self,
        trajectory: Any,
        instrument: Instrument,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        stride: int = 10,
        n_boundary: int = 32,
    ):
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
        trajectory: Any,
        instrument: Instrument,
        *,
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        grid: CoverageGridConfig | None = None,
    ):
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
    ) -> list:
        from leibniz._native import compute_access_windows

        cfg = config or AccessAnalysisConfig()
        native_stations = [s.to_native() for s in stations]
        pos_arr = np.ascontiguousarray(positions_bf, dtype=np.float64)
        t_arr = np.asarray(times, dtype=np.float64)

        return compute_access_windows(
            stations=native_stations,
            positions=pos_arr,
            times=t_arr,
            body_radius_km=self._body_radius_km,
            brent_tol_s=cfg.brent_tol_s,
            tca_tol_s=cfg.tca_tol_s,
        )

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

    def coverage_grid_raw(
        self,
        positions_bf: np.ndarray,
        velocities_bf: np.ndarray,
        times: np.ndarray,
        instrument: Instrument,
        *,
        grid: CoverageGridConfig | None = None,
    ):
        from leibniz._native import CoverageGrid, compute_coverage_grid

        cfg = grid or CoverageGridConfig()
        native_grid = CoverageGrid(
            lat_bounds=list(cfg.lat_bounds),
            lon_bounds=list(cfg.lon_bounds),
            resolution_deg=cfg.resolution_deg,
        )

        return compute_coverage_grid(
            sensor=instrument.to_native(),
            positions=np.ascontiguousarray(positions_bf, dtype=np.float64),
            velocities=np.ascontiguousarray(velocities_bf, dtype=np.float64),
            times=np.asarray(times, dtype=np.float64),
            body_radius_km=self._body_radius_km,
            grid=native_grid,
        )

    # -- Batch methods (array-first, two native calls) -------------------------

    def sensor_batch(
        self,
        trajectories: list[Any],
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
        import warnings
        warnings.warn(
            "sensor_batch is deprecated; use coverage_grid_v2() instead",
            DeprecationWarning,
            stacklevel=2,
        )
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
            epoch_et = _extract_epoch_et(traj0)
            if epoch_et is not None:
                times_et = np.array(
                    [epoch_et + t for t in traj0.times], dtype=np.float64,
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
            frame_basis = np.asarray(fb.basis if hasattr(fb, 'basis') else fb["basis"], dtype=np.float64)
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
        for i, r in enumerate(batch_result.results):
            if r is None:
                error = batch_result.errors[i]
                results.append({"error": str(error) if error else "Unknown error"})
            else:
                results.append(r)

        return results

    def access_batch(
        self,
        trajectories: list[Any],
        trajectory_indices: list[int],
        stations: list[GroundStation],
        body_ephemeris: dict[str, Any],
        sample_times: list[float] | np.ndarray | None = None,
        config: AccessAnalysisConfig | None = None,
    ) -> list[list]:
        """Batch ground station access analysis for N spacecraft.

        Body-fixed transforms are batched into a single Rust/rayon call.
        Access window computation runs per-trajectory in Rust.

        Returns list of access window lists, one per trajectory_index.
        """
        import warnings
        warnings.warn(
            "access_batch is deprecated; use access_v2() instead",
            DeprecationWarning,
            stacklevel=2,
        )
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
        return compute_access_windows_batch(
            native_stations, traj_dicts,
            self._body_radius_km, cfg.brent_tol_s, cfg.tca_tol_s,
        )

    # -- Internal: batch body-fixed frame transformation ----------------------

    def _to_body_fixed_batch(
        self,
        trajectories: list[Any],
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
        import warnings
        warnings.warn(
            "_to_body_fixed_batch is deprecated; use access_v2() or coverage_grid_v2() instead",
            DeprecationWarning,
            stacklevel=2,
        )
        import leibniz._native as _native
        selected = [trajectories[i] for i in trajectory_indices]

        # Compute shared times_et
        if sample_times is not None:
            times_et = np.asarray(sample_times, dtype=np.float64)
        else:
            # Fall back to first trajectory's epoch for shared times
            traj0 = selected[0]
            epoch_et = _extract_epoch_et(traj0)
            if epoch_et is not None:
                times_et = np.array(
                    [epoch_et + t for t in traj0.times], dtype=np.float64,
                )
            else:
                times_et = np.asarray(traj0.times, dtype=np.float64)

        all_states = [
            traj.states.tolist() if isinstance(traj.states, np.ndarray) else traj.states
            for traj in selected
        ]
        all_times = [times_et for _ in selected]

        raw = _native.batch_transform_frame_bundle(
            body_ephemeris,
            all_states,
            "body_fixed_rotating",
            self._reference_body,
            times_et,
            all_times,
            reference_index=0,
        )

        states_list = raw.trajectory_states_list if hasattr(raw, 'trajectory_states_list') else []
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
        trajectory: Any,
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
        import warnings
        warnings.warn(
            "_to_body_fixed is deprecated; use access_v2() or coverage_grid_v2() instead",
            DeprecationWarning,
            stacklevel=2,
        )
        import leibniz._native as _native

        # Compute absolute ET times for the body-fixed rotation
        if sample_times is not None:
            times_et = np.asarray(sample_times, dtype=np.float64)
        else:
            epoch_et = _extract_epoch_et(trajectory)
            if epoch_et is not None:
                times_et = np.array(
                    [epoch_et + t for t in trajectory.times], dtype=np.float64,
                )
            else:
                times_et = np.asarray(trajectory.times, dtype=np.float64)

        states_list = trajectory.states.tolist() if isinstance(trajectory.states, np.ndarray) else trajectory.states
        raw = _native.transform_frame_bundle(
            body_ephemeris,
            states_list,
            "body_fixed_rotating",
            self._reference_body,
            sample_times=times_et,
            trajectory_times=times_et,
        )

        bf_states = raw.trajectory_states if hasattr(raw, 'trajectory_states') else None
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
                frame_basis = np.asarray(fb.basis if hasattr(fb, 'basis') else fb["basis"], dtype=np.float64)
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
