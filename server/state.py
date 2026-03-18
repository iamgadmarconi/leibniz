"""Server-side simulation state cache.

Replaces the ``_last_result`` global dict in ``app.py`` with a typed class
that stores cached simulation results for frame transforms.  Thread-safe
via an ``RLock`` so concurrent requests cannot corrupt shared state.
"""

from __future__ import annotations

from dataclasses import dataclass
from threading import RLock
from typing import Any

from leibniz.frames import create_native_frame_bundle


@dataclass(frozen=True)
class StateSnapshot:
    """Immutable copy of all fields — used to eliminate TOCTOU races."""

    body_ephemeris: dict[str, list[list[float]]] | None
    trajectory_states: list[list[float]] | None
    trajectory_times: list[float] | None
    sample_times_et: list[float] | None
    trajectory_times_et: list[float] | None
    native_frame_bundle: Any


class SimulationState:
    """Caches the last simulation or ephemeris result for ``/api/reframe``."""

    def __init__(self) -> None:
        self._lock = RLock()
        self.body_ephemeris: dict[str, list[list[float]]] | None = None
        self.trajectory_states: list[list[float]] | None = None
        self.trajectory_times: list[float] | None = None
        self.sample_times_et: list[float] | None = None
        self.trajectory_times_et: list[float] | None = None
        self.native_frame_bundle: Any = None

    def snapshot(self) -> StateSnapshot:
        """Atomically copy all fields into a frozen ``StateSnapshot``."""
        with self._lock:
            return StateSnapshot(
                body_ephemeris=self.body_ephemeris,
                trajectory_states=self.trajectory_states,
                trajectory_times=self.trajectory_times,
                sample_times_et=self.sample_times_et,
                trajectory_times_et=self.trajectory_times_et,
                native_frame_bundle=self.native_frame_bundle,
            )

    def cache_result(
        self,
        body_ephemeris: dict[str, list[list[float]]],
        trajectory_states: list[list[float]] | None = None,
        trajectory_times: list[float] | None = None,
        sample_times_et: list[float] | None = None,
        trajectory_times_et: list[float] | None = None,
    ) -> None:
        with self._lock:
            if not trajectory_states:
                trajectory_states = None
                trajectory_times = None
                trajectory_times_et = None

            native_frame_bundle = None
            try:
                native_frame_bundle = create_native_frame_bundle(
                    body_ephemeris,
                    trajectory_states,
                    sample_times_et=sample_times_et,
                    trajectory_times_et=trajectory_times_et,
                )
            except Exception:
                native_frame_bundle = None

            self.body_ephemeris = body_ephemeris
            self.trajectory_states = trajectory_states
            self.trajectory_times = trajectory_times
            self.sample_times_et = sample_times_et
            self.trajectory_times_et = trajectory_times_et
            self.native_frame_bundle = native_frame_bundle

    def update_ground_stations(
        self,
        station_names: list[str],
        sample_times_et: list[float] | None,
    ) -> None:
        """Add or remove ground-station entries while preserving trajectory data."""
        with self._lock:
            if self.body_ephemeris is None:
                return

            from leibniz.astro.ground_stations import get_ground_station_positions

            cached_ephem = dict(self.body_ephemeris)

            # Remove existing ground-station entries.
            gs_keys = [k for k in cached_ephem if k.startswith("gs_")]
            for k in gs_keys:
                del cached_ephem[k]

            # Add requested stations.
            if station_names and sample_times_et:
                try:
                    gs_raw = get_ground_station_positions(
                        station_names, 0.0, 0.0, 0.0, 0,
                        sample_times_et=sample_times_et,
                    )
                    for gs_name, gs_data in gs_raw["bodies"].items():
                        cached_ephem[gs_name] = gs_data["positions"]
                except Exception:
                    pass

            # Rebuild the native frame bundle.
            native_frame_bundle = None
            try:
                native_frame_bundle = create_native_frame_bundle(
                    cached_ephem,
                    self.trajectory_states,
                    sample_times_et=self.sample_times_et,
                    trajectory_times_et=self.trajectory_times_et,
                )
            except Exception:
                native_frame_bundle = None

            self.body_ephemeris = cached_ephem
            self.native_frame_bundle = native_frame_bundle

    @property
    def has_trajectory(self) -> bool:
        with self._lock:
            return self.trajectory_states is not None

    def clear(self) -> None:
        with self._lock:
            self.body_ephemeris = None
            self.trajectory_states = None
            self.trajectory_times = None
            self.sample_times_et = None
            self.trajectory_times_et = None
            self.native_frame_bundle = None
