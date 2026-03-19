"""Server-side simulation state cache.

Caches the last simulation or ephemeris result so that ``/api/reframe``,
``/api/groundtrack``, and related endpoints can transform trajectories
without re-propagating.  Thread-safe via an ``RLock``.
"""

from __future__ import annotations

from dataclasses import dataclass
from threading import RLock
from typing import Any, Optional

from leibniz.core.ephemeris import EphemerisService
from leibniz.core.native import NativeBackend
from leibniz.types.models.trajectory import Trajectory


@dataclass(frozen=True)
class StateSnapshot:
    """Immutable copy of cached state - eliminates TOCTOU races."""

    body_ephemeris: Optional[dict[str, list[list[float]]]]
    trajectory: Optional[Trajectory]
    sample_times_et: Optional[list[float]]
    trajectory_times_et: Optional[list[float]]
    native_frame_bundle: Any


class SimulationState:
    """Caches the last simulation/ephemeris result for reframe endpoints.

    After a simulation or ephemeris request, the server calls
    ``cache_result()`` to store body ephemeris and trajectory data.
    Subsequent ``/api/reframe`` calls use ``snapshot()`` to get an
    immutable view without holding the lock during the transform.
    """

    def __init__(self) -> None:
        self._lock = RLock()
        self._body_ephemeris: Optional[dict[str, list[list[float]]]] = None
        self._trajectory: Optional[Trajectory] = None
        self._sample_times_et: Optional[list[float]] = None
        self._trajectory_times_et: Optional[list[float]] = None
        self._native_frame_bundle: Any = None

    # -- Atomic snapshot -----------------------------------------------------

    def snapshot(self) -> StateSnapshot:
        """Atomically copy all fields into a frozen ``StateSnapshot``."""
        with self._lock:
            return StateSnapshot(
                body_ephemeris=self._body_ephemeris,
                trajectory=self._trajectory,
                sample_times_et=self._sample_times_et,
                trajectory_times_et=self._trajectory_times_et,
                native_frame_bundle=self._native_frame_bundle,
            )

    # -- Cache a result ------------------------------------------------------

    def cache_result(
        self,
        body_ephemeris: dict[str, list[list[float]]],
        trajectory: Optional[Trajectory] = None,
        *,
        sample_times_et: Optional[list[float]] = None,
        trajectory_times_et: Optional[list[float]] = None,
    ) -> None:
        """Cache simulation/ephemeris output and rebuild the native frame bundle."""
        with self._lock:
            self._body_ephemeris = body_ephemeris
            self._trajectory = trajectory
            self._sample_times_et = sample_times_et
            self._trajectory_times_et = trajectory_times_et
            self._native_frame_bundle = self._build_frame_bundle(
                body_ephemeris,
                trajectory.states if trajectory else None,
                sample_times_et,
                trajectory_times_et,
            )

    # -- Ground station update -----------------------------------------------

    def update_ground_stations(
        self,
        station_names: list[str],
        sample_times_et: Optional[list[float]] = None,
    ) -> None:
        """Add or remove ground-station entries while preserving trajectory data."""
        with self._lock:
            if self._body_ephemeris is None:
                return

            cached_ephem = dict(self._body_ephemeris)

            # Remove existing ground-station entries
            gs_keys = [k for k in cached_ephem if k.startswith("gs_")]
            for k in gs_keys:
                del cached_ephem[k]

            # Add requested stations
            times = sample_times_et or self._sample_times_et
            if station_names and times:
                try:
                    ephemeris = EphemerisService.get()
                    gs_raw = ephemeris.get_ground_station_positions(
                        station_names, 0.0, 0.0, 0.0, 0,
                        sample_times_et=times,
                    )
                    for gs_name, gs_data in gs_raw["bodies"].items():
                        cached_ephem[gs_name] = gs_data["positions"]
                except Exception:
                    pass

            self._body_ephemeris = cached_ephem
            self._native_frame_bundle = self._build_frame_bundle(
                cached_ephem,
                self._trajectory.states if self._trajectory else None,
                self._sample_times_et,
                self._trajectory_times_et,
            )

    # -- Properties ----------------------------------------------------------

    @property
    def has_trajectory(self) -> bool:
        with self._lock:
            return self._trajectory is not None

    # -- Clear ---------------------------------------------------------------

    def clear(self) -> None:
        with self._lock:
            self._body_ephemeris = None
            self._trajectory = None
            self._sample_times_et = None
            self._trajectory_times_et = None
            self._native_frame_bundle = None

    # -- Internal ------------------------------------------------------------

    @staticmethod
    def _build_frame_bundle(
        body_ephemeris: dict[str, list[list[float]]],
        trajectory_states: Optional[list[list[float]]],
        sample_times_et: Optional[list[float]],
        trajectory_times_et: Optional[list[float]],
    ) -> Any:
        """Construct a NativeFrameBundle for fast repeated frame transforms."""
        native = NativeBackend.get()
        BundleCls = native.NativeFrameBundle
        if BundleCls is None:
            return None
        try:
            body_names = list(body_ephemeris.keys())
            return BundleCls(
                body_names,
                body_ephemeris,
                trajectory_states,
                sample_times_et,
                trajectory_times_et,
            )
        except Exception:
            return None
