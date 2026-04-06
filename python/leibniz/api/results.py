"""Rich result wrappers — analysis helpers on top of native Trajectory."""

from __future__ import annotations

from typing import Optional

import numpy as np

import leibniz._native as _native


class TrajectoryResult:
    """Rich wrapper around a native ``_native.Trajectory`` with numpy-backed analysis helpers.

    The underlying Rust trajectory handles interpolation, resampling,
    and frame conversion.  This wrapper adds lazy numpy caching (to
    avoid repeated PyO3 boundary crossings) and derived-quantity
    helpers that operate on numpy arrays.

    Usage::

        result = TrajectoryResult(native_trajectory)
        result.positions      # (n, 3) ndarray
        result.velocities     # (n, 3) ndarray
        result.duration        # seconds
        result.state_at(3600)  # interpolated state at t=3600s
    """

    def __init__(self, trajectory: _native.Trajectory) -> None:
        self._traj = trajectory
        self._times_arr: Optional[np.ndarray] = None
        self._states_arr: Optional[np.ndarray] = None
        self._derived: Optional[dict] = None

    # -- Direct access to native object -------------------------------------

    @property
    def native(self) -> _native.Trajectory:
        """The underlying native Trajectory (for passing to Frames/Coverage)."""
        return self._traj

    @property
    def model(self) -> _native.Trajectory:
        """The underlying native Trajectory.

        .. deprecated::
            Prefer ``.native``. This property exists for backward
            compatibility and will be updated in Phase 4.
        """
        return self._traj

    # -- Lazy numpy arrays ---------------------------------------------------

    @property
    def times(self) -> np.ndarray:
        """(n,) time array in seconds."""
        if self._times_arr is None:
            self._times_arr = np.asarray(self._traj.times, dtype=np.float64)
        return self._times_arr

    @property
    def states(self) -> np.ndarray:
        """(n, dim) state matrix [x, y, z, vx, vy, vz, ...] in km, km/s."""
        if self._states_arr is None:
            self._states_arr = np.asarray(self._traj.states, dtype=np.float64)
        return self._states_arr

    # -- Computed properties (delegated to native) ---------------------------

    @property
    def positions(self) -> np.ndarray:
        """(n, 3) position vectors in km."""
        return np.asarray(self._traj.positions)

    @property
    def velocities(self) -> np.ndarray:
        """(n, 3) velocity vectors in km/s."""
        return np.asarray(self._traj.velocities)

    @property
    def duration(self) -> float:
        """Total duration in seconds."""
        return float(self._traj.duration)

    @property
    def num_points(self) -> int:
        return self._traj.n_points

    @property
    def initial_state(self) -> np.ndarray:
        """(dim,) initial state vector."""
        return np.asarray(self._traj.initial_state, dtype=np.float64)

    @property
    def final_state(self) -> np.ndarray:
        """(dim,) final state vector."""
        return np.asarray(self._traj.final_state, dtype=np.float64)

    # -- Convenience metadata properties ------------------------------------

    @property
    def epoch_et(self) -> Optional[float]:
        """Epoch in ET seconds past J2000, if set."""
        return self._traj.epoch_et

    @property
    def central_body(self) -> Optional[str]:
        """Central body name, if set."""
        return self._traj.central_body

    @property
    def frame(self) -> str:
        """Reference frame string."""
        return self._traj.frame

    # -- Interpolation -------------------------------------------------------

    def state_at(self, t: float) -> np.ndarray:
        """Interpolate the state vector at time *t* using native Hermite/linear."""
        return np.asarray(self._traj.interpolate_at(t), dtype=np.float64)

    def position_at(self, t: float) -> np.ndarray:
        """Interpolate the position at time *t*."""
        return self.state_at(t)[:3]

    def velocity_at(self, t: float) -> np.ndarray:
        """Interpolate the velocity at time *t*."""
        return self.state_at(t)[3:6]

    # -- Derived quantities --------------------------------------------------

    def _ensure_derived(self) -> None:
        """Compute all derived quantities in one native call, cache the result."""
        if self._derived is not None:
            return
        self._derived = _native.trajectory_derived_quantities(self.states)

    def radius(self) -> np.ndarray:
        """(n,) orbital radius magnitude in km."""
        self._ensure_derived()
        return self._derived.radius

    def speed(self) -> np.ndarray:
        """(n,) speed magnitude in km/s."""
        self._ensure_derived()
        return self._derived.speed

    def specific_energy(self, mu: float) -> np.ndarray:
        """(n,) specific orbital energy [km^2/s^2]."""
        result = _native.trajectory_derived_quantities(self.states, mu=mu)
        return result.specific_energy

    def angular_momentum(self) -> np.ndarray:
        """(n, 3) specific angular momentum vectors [km^2/s]."""
        self._ensure_derived()
        return self._derived.angular_momentum

    def angular_momentum_magnitude(self) -> np.ndarray:
        """(n,) specific angular momentum magnitude [km^2/s]."""
        self._ensure_derived()
        return self._derived.angular_momentum_magnitude

    # -- Resampling ----------------------------------------------------------

    def resample(self, num_points: int) -> TrajectoryResult:
        """Resample the trajectory to a uniform grid of *num_points* points.

        Delegates to the native ``Trajectory.resample()`` which uses
        Hermite interpolation when derivative data is available.
        """
        return TrajectoryResult(self._traj.resample(num_points))

    def resample_at(self, target_times: np.ndarray | list[float]) -> TrajectoryResult:
        """Resample the trajectory at explicit *target_times*.

        Delegates to the native ``Trajectory.sample_at()``.
        """
        target_arr = np.asarray(target_times, dtype=np.float64)
        return TrajectoryResult(self._traj.sample_at(target_arr))

    # -- Slicing -------------------------------------------------------------

    def slice(self, t_start: float, t_end: float) -> TrajectoryResult:
        """Extract a time window from the trajectory."""
        times = self.times
        mask = (times >= t_start) & (times <= t_end)
        sliced_times = np.ascontiguousarray(times[mask])
        sliced_states = np.ascontiguousarray(self.states[mask])
        native_sliced = _native.Trajectory(
            sliced_times,
            sliced_states,
            central_body=self._traj.central_body,
            epoch_et=self._traj.epoch_et,
        )
        return TrajectoryResult(native_sliced)

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return (
            f"TrajectoryResult({self.num_points} points, "
            f"duration={self.duration:.1f}s)"
        )

    def __len__(self) -> int:
        return self.num_points
