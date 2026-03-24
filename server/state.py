"""Server-side simulation state cache.

Caches the last simulation or ephemeris result so that ``/api/reframe``,
``/api/groundtrack``, and related endpoints can transform trajectories
without re-propagating.  Thread-safe via an ``RLock``.
"""

from __future__ import annotations

from dataclasses import dataclass
from threading import RLock
from typing import Any, Optional

import leibniz._native as _native

from leibniz.types.models.trajectory import Trajectory


@dataclass(frozen=True)
class StateSnapshot:
    """Immutable copy of cached state - eliminates TOCTOU races."""

    body_ephemeris: Optional[dict[str, list[list[float]]]]
    trajectories: list[Trajectory]
    sample_times: Optional[list[float]]
    trajectory_times: Optional[list[float]]
    native_frame_bundle: Any
    diagnostics_list: list[Optional[dict]]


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
        self._trajectories: list[Trajectory] = []
        self._sample_times: Optional[list[float]] = None
        self._trajectory_times: Optional[list[float]] = None
        self._native_frame_bundle: Any = None
        self._diagnostics_list: list[Optional[dict]] = []

    # -- Atomic snapshot -----------------------------------------------------

    def snapshot(self) -> StateSnapshot:
        """Atomically copy all fields into a frozen ``StateSnapshot``."""
        with self._lock:
            return StateSnapshot(
                body_ephemeris=self._body_ephemeris,
                trajectories=list(self._trajectories),
                sample_times=self._sample_times,
                trajectory_times=self._trajectory_times,
                native_frame_bundle=self._native_frame_bundle,
                diagnostics_list=list(self._diagnostics_list),
            )

    # -- Cache a result ------------------------------------------------------

    def cache_result(
        self,
        body_ephemeris: dict[str, list[list[float]]],
        trajectories: Optional[list[Trajectory]] = None,
        *,
        sample_times: Optional[list[float]] = None,
        trajectory_times: Optional[list[float]] = None,
        diagnostics_list: Optional[list[Optional[dict]]] = None,
    ) -> None:
        """Cache simulation/ephemeris output and rebuild the native frame bundle."""
        traj_list = list(trajectories) if trajectories else []
        first_states = traj_list[0].states if traj_list else None
        with self._lock:
            self._body_ephemeris = body_ephemeris
            self._trajectories = traj_list
            self._sample_times = sample_times
            self._trajectory_times = trajectory_times
            self._diagnostics_list = list(diagnostics_list) if diagnostics_list else []
            self._native_frame_bundle = self._build_frame_bundle(
                body_ephemeris,
                first_states,
                sample_times,
                trajectory_times,
            )

    # -- Properties ----------------------------------------------------------

    @property
    def has_trajectory(self) -> bool:
        with self._lock:
            return len(self._trajectories) > 0

    # -- Clear ---------------------------------------------------------------

    def clear(self) -> None:
        with self._lock:
            self._body_ephemeris = None
            self._trajectories = []
            self._sample_times = None
            self._trajectory_times = None
            self._diagnostics_list = []
            self._native_frame_bundle = None

    # -- Internal ------------------------------------------------------------

    @staticmethod
    def _build_frame_bundle(
        body_ephemeris: dict[str, list[list[float]]],
        trajectory_states: Optional[list[list[float]]],
        sample_times: Optional[list[float]],
        trajectory_times: Optional[list[float]],
    ) -> Any:
        """Construct a NativeFrameBundle for fast repeated frame transforms."""
        BundleCls = getattr(_native, "NativeFrameBundle", None)
        if BundleCls is None:
            return None
        try:
            body_names = list(body_ephemeris.keys())
            return BundleCls(
                body_names,
                body_ephemeris,
                trajectory_states,
                sample_times,
                trajectory_times,
            )
        except Exception:
            return None
