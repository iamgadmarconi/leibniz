"""Rich result wrappers — analysis helpers on top of Pydantic models."""

from __future__ import annotations

from typing import Optional

import numpy as np

import leibniz._native as _native

from ..types.models.trajectory import Trajectory


class TrajectoryResult:
    """Rich wrapper around a Trajectory model with numpy-backed analysis helpers.

    Provides computed properties and interpolation without modifying the
    underlying Pydantic model.

    Usage::

        result = TrajectoryResult(trajectory)
        result.positions      # (n, 3) ndarray
        result.velocities     # (n, 3) ndarray
        result.duration        # seconds
        result.state_at(3600)  # interpolated state at t=3600s
    """

    def __init__(self, trajectory: Trajectory) -> None:
        self._trajectory = trajectory
        self._times_arr: Optional[np.ndarray] = None
        self._states_arr: Optional[np.ndarray] = None
        self._derived: Optional[dict] = None

    @property
    def model(self) -> Trajectory:
        """The underlying Pydantic model."""
        return self._trajectory

    # -- Lazy numpy arrays ---------------------------------------------------

    @property
    def times(self) -> np.ndarray:
        """(n,) time array in seconds."""
        if self._times_arr is None:
            self._times_arr = np.asarray(self._trajectory.times, dtype=np.float64)
        return self._times_arr

    @property
    def states(self) -> np.ndarray:
        """(n, 6) state matrix [x, y, z, vx, vy, vz] in km, km/s."""
        if self._states_arr is None:
            self._states_arr = np.asarray(self._trajectory.states, dtype=np.float64)
        return self._states_arr

    # -- Computed properties -------------------------------------------------

    @property
    def positions(self) -> np.ndarray:
        """(n, 3) position vectors in km."""
        return self.states[:, :3]

    @property
    def velocities(self) -> np.ndarray:
        """(n, 3) velocity vectors in km/s."""
        return self.states[:, 3:6]

    @property
    def duration(self) -> float:
        """Total duration in seconds."""
        t = self.times
        return float(t[-1] - t[0])

    @property
    def num_points(self) -> int:
        return len(self._trajectory.times)

    @property
    def initial_state(self) -> np.ndarray:
        """(6,) initial state vector."""
        return self.states[0]

    @property
    def final_state(self) -> np.ndarray:
        """(6,) final state vector."""
        return self.states[-1]

    # -- Interpolation -------------------------------------------------------

    def state_at(self, t: float) -> np.ndarray:
        """Interpolate the state vector at time t using the native resampler."""
        target = np.array([t], dtype=np.float64)
        resampled = _native.resample_trajectory(self.times, self.states, target)
        return np.asarray(resampled[0], dtype=np.float64)

    def position_at(self, t: float) -> np.ndarray:
        """Interpolate the position at time t."""
        return self.state_at(t)[:3]

    def velocity_at(self, t: float) -> np.ndarray:
        """Interpolate the velocity at time t."""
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
        return self._derived["radius"]

    def speed(self) -> np.ndarray:
        """(n,) speed magnitude in km/s."""
        self._ensure_derived()
        return self._derived["speed"]

    def specific_energy(self, mu: float) -> np.ndarray:
        """(n,) specific orbital energy [km^2/s^2]."""
        result = _native.trajectory_derived_quantities(self.states, mu=mu)
        return result["specific_energy"]

    def angular_momentum(self) -> np.ndarray:
        """(n, 3) specific angular momentum vectors [km^2/s]."""
        self._ensure_derived()
        return self._derived["angular_momentum"]

    def angular_momentum_magnitude(self) -> np.ndarray:
        """(n,) specific angular momentum magnitude [km^2/s]."""
        self._ensure_derived()
        return self._derived["angular_momentum_magnitude"]

    # -- Resampling ----------------------------------------------------------

    def resample(self, num_points: int) -> TrajectoryResult:
        """Resample the trajectory to a uniform grid of *num_points* points.

        Uses the native cubic-interpolation resampler for smooth results.
        """
        t = self.times
        target_times = np.linspace(float(t[0]), float(t[-1]), num_points)
        return self.resample_at(target_times)

    def resample_at(self, target_times: np.ndarray | list[float]) -> TrajectoryResult:
        """Resample the trajectory at explicit *target_times*."""
        target_arr = np.asarray(target_times, dtype=np.float64)
        resampled_states = _native.resample_trajectory(
            self.times, self.states, target_arr,
        )
        if hasattr(resampled_states, "tolist"):
            resampled_states = resampled_states.tolist()
        resampled = Trajectory(
            times=target_arr.tolist(),
            states=resampled_states,
            frame=self._trajectory.frame,
            epoch_offset=self._trajectory.epoch_offset,
            central_body=self._trajectory.central_body,
        )
        return TrajectoryResult(resampled)

    # -- Slicing -------------------------------------------------------------

    def slice(self, t_start: float, t_end: float) -> TrajectoryResult:
        """Extract a time window from the trajectory."""
        times = self.times
        mask = (times >= t_start) & (times <= t_end)
        sliced = Trajectory(
            times=[float(t) for t in times[mask]],
            states=[list(s) for s in self.states[mask]],
            frame=self._trajectory.frame,
            epoch_offset=self._trajectory.epoch_offset,
            central_body=self._trajectory.central_body,
        )
        return TrajectoryResult(sliced)

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return (
            f"TrajectoryResult({self.num_points} points, "
            f"duration={self.duration:.1f}s)"
        )

    def __len__(self) -> int:
        return self.num_points
