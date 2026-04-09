"""Rich result wrappers — analysis helpers on top of native objects."""

from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property
from typing import Optional

import numpy as np

import leibniz._native as _native


@dataclass
class TypedTrajectoryState:
    position: list[float]
    velocity: list[float]
    mass_kg: float | None
    frame: str
    epoch: float | None
    additional_state: list[float]
    state_layout: str


def _trajectory_to_dict(traj: _native.Trajectory) -> dict:
    """Serialize a native Trajectory to a JSON-compatible dict."""
    times = traj.times
    states = traj.states
    return {
        "times": times.tolist() if hasattr(times, "tolist") else list(times),
        "states": states.tolist() if hasattr(states, "tolist") else list(states),
        "frame": traj.frame,
        "epoch_offset": {"value": traj.epoch_et, "unit": "et_seconds"} if traj.epoch_et is not None else None,
        "central_body": traj.central_body,
    }


def _epoch_dict(et: float | None) -> dict | None:
    """Serialize an epoch (ET seconds) to a JSON-compatible dict."""
    if et is None:
        return None
    return {"value": et, "unit": "et_seconds"}


def _nullable_grid(grid) -> list[list[float | None]]:
    """Convert a numpy grid to a JSON-compatible list, replacing non-finite values with None."""
    arr = np.asarray(grid, dtype=np.float64)
    return [
        [None if not np.isfinite(v) else float(v) for v in row]
        for row in arr
    ]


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
        raw_state = getattr(self._traj, "initial_state_vector", None)
        if raw_state is None:
            raw_state = self._traj.initial_state
        return np.asarray(raw_state, dtype=np.float64)

    @property
    def final_state(self) -> np.ndarray:
        """(dim,) final state vector."""
        raw_state = getattr(self._traj, "final_state_vector", None)
        if raw_state is None:
            raw_state = self._traj.final_state
        return np.asarray(raw_state, dtype=np.float64)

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

    def typed_state_at(self, t: float):
        """Materialize the native typed spacecraft state at time *t*."""
        if hasattr(self._traj, "state_at"):
            return self._traj.state_at(t)
        epoch = t if self._traj.epoch_et is None else self._traj.epoch_et + t
        state_vector = self._traj.interpolate_at(t)
        state_layout = getattr(self._traj, "state_layout", None)
        if state_layout is None:
            state_layout = "translational_mass7" if len(state_vector) == 7 else "translational6"
        return TypedTrajectoryState(
            position=list(state_vector[:3]),
            velocity=list(state_vector[3:6]),
            mass_kg=state_vector[6] if len(state_vector) > 6 else None,
            frame=self._traj.frame,
            epoch=epoch,
            additional_state=[],
            state_layout=state_layout,
        )

    def typed_initial_state(self):
        """Materialize the first native typed spacecraft state."""
        if hasattr(self._traj, "state_at"):
            return self._traj.initial_state()
        return self.typed_state_at(float(self.times[0]))

    def typed_final_state(self):
        """Materialize the last native typed spacecraft state."""
        if hasattr(self._traj, "state_at"):
            return self._traj.final_state()
        return self.typed_state_at(float(self.times[-1]))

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
            state_layout=self._traj.state_layout,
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


# ---------------------------------------------------------------------------
# Lambert transfer result
# ---------------------------------------------------------------------------


class LambertTransferResult:
    """Rich wrapper around a native ``LambertSolution`` with lazy derived fields.

    Trajectory sampling and body ephemeris are only computed on first
    access, so consumers that only need ``c3_departure`` or ``v_inf``
    pay no cost for the expensive SPICE and kepler-arc operations.
    """

    def __init__(
        self,
        native: _native.LambertTransferSolution,
        *,
        dep_key: str,
        arr_key: str,
        cb_key: str,
        dep_epoch: float,
        arr_epoch: float,
        direction: str,
        path: str,
        branch: str,
        revolutions: int,
        n_samples: int = 400,
        ctx: _native.Context,
    ) -> None:
        self._native = native
        self._dep_key = dep_key
        self._arr_key = arr_key
        self._cb_key = cb_key
        self._dep_epoch = dep_epoch
        self._arr_epoch = arr_epoch
        self._direction = direction
        self._path = path
        self._branch = branch
        self._revolutions = revolutions
        self._mu = native.mu
        self._dep_state = np.asarray(native.departure_state, dtype=np.float64)
        self._arr_state = np.asarray(native.arrival_state, dtype=np.float64)
        self._n_samples = max(int(n_samples), 2)
        self._ctx = ctx

    # -- Delegated to native --------------------------------------------------

    @property
    def v1(self) -> np.ndarray:
        return np.asarray(self._native.v1, dtype=np.float64)

    @property
    def v2(self) -> np.ndarray:
        return np.asarray(self._native.v2, dtype=np.float64)

    @property
    def extremal_distances(self) -> list[float]:
        return list(self._native.extremal_distances)

    # -- Context properties ---------------------------------------------------

    @property
    def departure_body(self) -> str:
        return self._dep_key

    @property
    def arrival_body(self) -> str:
        return self._arr_key

    @property
    def central_body(self) -> str:
        return self._cb_key

    @property
    def departure_epoch(self) -> float:
        return self._dep_epoch

    @property
    def arrival_epoch(self) -> float:
        return self._arr_epoch

    @property
    def direction(self) -> str:
        return self._direction

    @property
    def path(self) -> str:
        return self._path

    @property
    def branch(self) -> str:
        return self._branch

    @property
    def revolutions(self) -> int:
        return self._revolutions

    @property
    def tof_seconds(self) -> float:
        return self._arr_epoch - self._dep_epoch

    # -- Lazy derived (cheap) -------------------------------------------------

    @cached_property
    def v1_transfer(self) -> list[float]:
        return self.v1.tolist()

    @cached_property
    def v2_transfer(self) -> list[float]:
        return self.v2.tolist()

    @cached_property
    def departure_body_state(self) -> list[float]:
        return self._dep_state.tolist()

    @cached_property
    def arrival_body_state(self) -> list[float]:
        return self._arr_state.tolist()

    @cached_property
    def v_inf_departure(self) -> list[float]:
        return (self.v1 - self._dep_state[3:]).tolist()

    @cached_property
    def v_inf_arrival(self) -> list[float]:
        return (self.v2 - self._arr_state[3:]).tolist()

    @cached_property
    def v_inf_departure_mag(self) -> float:
        return float(np.linalg.norm(self.v_inf_departure))

    @cached_property
    def v_inf_arrival_mag(self) -> float:
        return float(np.linalg.norm(self.v_inf_arrival))

    @cached_property
    def c3_departure(self) -> float:
        v_inf = np.asarray(self.v_inf_departure)
        return float(np.dot(v_inf, v_inf))

    # -- Lazy derived (expensive) ---------------------------------------------

    @cached_property
    def trajectory(self) -> _native.Trajectory:
        """Transfer trajectory as a native ``Trajectory``."""
        transfer_y0 = np.concatenate((self._dep_state[:3], self.v1))
        return _native.sample_two_body_kepler_arc(
            transfer_y0, float(self.tof_seconds), self._mu, self._n_samples,
        )

    @cached_property
    def body_ephemeris(self) -> dict[str, _native.Trajectory]:
        """Body ephemeris for rendering, as ``{name: Trajectory}``."""
        traj = self.trajectory
        times_arr = np.asarray(traj.times, dtype=np.float64)
        times_list = times_arr.tolist()
        render_bodies = list(dict.fromkeys(
            [self._cb_key, self._dep_key, self._arr_key],
        ))

        body_ephem = self._ctx.bodies().states_for_bodies(
            render_bodies, times_list, "sun", self._ctx, "ECLIPJ2000",
        )
        result = {}
        for name in render_bodies:
            try:
                states_2d = body_ephem.body_states(name)
                result[name] = _native.Trajectory(
                    times_arr,
                    np.asarray(states_2d).reshape(-1, 6),
                    epoch_et=self._dep_epoch,
                )
            except KeyError:
                pass
        return result

    # -- Serialization --------------------------------------------------------

    def model_dump(self, **kwargs) -> dict:
        """Serialize to a plain dict for JSON responses."""
        return {
            "departure_body": self._dep_key,
            "arrival_body": self._arr_key,
            "central_body": self._cb_key,
            "departure_epoch": _epoch_dict(self._dep_epoch),
            "arrival_epoch": _epoch_dict(self._arr_epoch),
            "path": self._path,
            "branch": self._branch,
            "direction": self._direction,
            "revolutions": self._revolutions,
            "tof_seconds": self.tof_seconds,
            "trajectory": _trajectory_to_dict(self.trajectory),
            "body_ephemeris": {
                name: _trajectory_to_dict(t)
                for name, t in self.body_ephemeris.items()
            },
            "departure_body_state": self.departure_body_state,
            "arrival_body_state": self.arrival_body_state,
            "v1_transfer": self.v1_transfer,
            "v2_transfer": self.v2_transfer,
            "v_inf_departure": self.v_inf_departure,
            "v_inf_arrival": self.v_inf_arrival,
            "v_inf_departure_mag": self.v_inf_departure_mag,
            "v_inf_arrival_mag": self.v_inf_arrival_mag,
            "c3_departure": self.c3_departure,
            "extremal_distances": self.extremal_distances,
        }

    def __repr__(self) -> str:
        return (
            f"LambertTransferResult({self._dep_key} -> {self._arr_key}, "
            f"tof={self.tof_seconds / 86400:.1f}d, c3={self.c3_departure:.2f})"
        )


# ---------------------------------------------------------------------------
# Lambert porkchop result
# ---------------------------------------------------------------------------


class LambertPorkchopResult:
    """Rich wrapper around a native ``PorkchopResult`` with numpy grids.

    Grids are kept as numpy arrays.  NaN-to-None conversion for JSON
    serialization only happens when ``model_dump()`` is called.
    """

    def __init__(
        self,
        native: _native.PorkchopResult,
        *,
        dep_key: str,
        arr_key: str,
        cb_key: str,
        dep_epoch: float,
        arr_epoch: float,
        direction: str,
        path: str,
        branch: str,
        revolutions: int,
        departure_window_days: float,
        arrival_window_days: float,
        departure_grid_size: int,
        arrival_grid_size: int,
        dep_epochs_et: np.ndarray,
        arr_epochs_et: np.ndarray,
    ) -> None:
        self._native = native
        self._dep_key = dep_key
        self._arr_key = arr_key
        self._cb_key = cb_key
        self._dep_epoch = dep_epoch
        self._arr_epoch = arr_epoch
        self._direction = direction
        self._path = path
        self._branch = branch
        self._revolutions = revolutions
        self._departure_window_days = departure_window_days
        self._arrival_window_days = arrival_window_days
        self._departure_grid_size = departure_grid_size
        self._arrival_grid_size = arrival_grid_size
        self._dep_epochs_et = dep_epochs_et
        self._arr_epochs_et = arr_epochs_et

    # -- Delegated to native (numpy grids) ------------------------------------

    @property
    def c3_departure_grid(self):
        return self._native.c3_departure_grid

    @property
    def v_inf_arrival_grid(self):
        return self._native.v_inf_arrival_grid

    @property
    def tof_days_grid(self):
        return self._native.tof_days_grid

    @property
    def feasible_count(self) -> int:
        return self._native.feasible_count

    @property
    def best_departure_index(self) -> Optional[int]:
        idx = self._native.best_departure_index
        return int(idx) if idx is not None else None

    @property
    def best_arrival_index(self) -> Optional[int]:
        idx = self._native.best_arrival_index
        return int(idx) if idx is not None else None

    @property
    def best_c3_departure(self) -> Optional[float]:
        v = self._native.best_c3_departure
        if v is None:
            return None
        f = float(v)
        return None if not np.isfinite(f) else f

    @property
    def best_v_inf_arrival(self) -> Optional[float]:
        v = self._native.best_v_inf_arrival
        if v is None:
            return None
        f = float(v)
        return None if not np.isfinite(f) else f

    @property
    def best_tof_days(self) -> Optional[float]:
        v = self._native.best_tof_days
        if v is None:
            return None
        f = float(v)
        return None if not np.isfinite(f) else f

    # -- Context properties ---------------------------------------------------

    @property
    def departure_body(self) -> str:
        return self._dep_key

    @property
    def arrival_body(self) -> str:
        return self._arr_key

    @property
    def central_body(self) -> str:
        return self._cb_key

    @property
    def departure_window_days(self) -> float:
        return self._departure_window_days

    @property
    def arrival_window_days(self) -> float:
        return self._arrival_window_days

    # -- Lazy derived ---------------------------------------------------------

    @cached_property
    def departure_epochs(self) -> list[float]:
        return self._dep_epochs_et.tolist()

    @cached_property
    def arrival_epochs(self) -> list[float]:
        return self._arr_epochs_et.tolist()

    @cached_property
    def best_departure_epoch(self) -> Optional[float]:
        idx = self.best_departure_index
        if idx is None:
            return None
        return self.departure_epochs[idx]

    @cached_property
    def best_arrival_epoch(self) -> Optional[float]:
        idx = self.best_arrival_index
        if idx is None:
            return None
        return self.arrival_epochs[idx]

    # -- Serialization --------------------------------------------------------

    def model_dump(self, **kwargs) -> dict:
        """Serialize to a plain dict for JSON responses."""
        return {
            "departure_body": self._dep_key,
            "arrival_body": self._arr_key,
            "central_body": self._cb_key,
            "departure_epoch": _epoch_dict(self._dep_epoch),
            "arrival_epoch": _epoch_dict(self._arr_epoch),
            "path": self._path,
            "branch": self._branch,
            "direction": self._direction,
            "revolutions": self._revolutions,
            "departure_window_days": self._departure_window_days,
            "arrival_window_days": self._arrival_window_days,
            "departure_grid_size": self._departure_grid_size,
            "arrival_grid_size": self._arrival_grid_size,
            "departure_epochs": [_epoch_dict(e) for e in self.departure_epochs],
            "arrival_epochs": [_epoch_dict(e) for e in self.arrival_epochs],
            "c3_departure_grid": _nullable_grid(self._native.c3_departure_grid),
            "v_inf_arrival_grid": _nullable_grid(self._native.v_inf_arrival_grid),
            "tof_days_grid": _nullable_grid(self._native.tof_days_grid),
            "feasible_count": self.feasible_count,
            "best_departure_epoch": _epoch_dict(self.best_departure_epoch),
            "best_arrival_epoch": _epoch_dict(self.best_arrival_epoch),
            "best_c3_departure": self.best_c3_departure,
            "best_v_inf_arrival": self.best_v_inf_arrival,
            "best_tof_days": self.best_tof_days,
        }

    def __repr__(self) -> str:
        return (
            f"LambertPorkchopResult({self._dep_key} -> {self._arr_key}, "
            f"feasible={self.feasible_count})"
        )


# ---------------------------------------------------------------------------
# Flyby result
# ---------------------------------------------------------------------------


class FlybyResultWrapper:
    """Rich wrapper around a native ``FlybyResult``."""

    def __init__(
        self,
        native: _native.FlybyResult,
        *,
        body: str,
        v_inf_in: list[float],
        beta_rad: float,
        periapsis_altitude_km: float,
    ) -> None:
        self._native = native
        self._body = body
        self._v_inf_in = v_inf_in
        self._beta_rad = beta_rad
        self._periapsis_altitude_km = periapsis_altitude_km

    # -- Delegated to native --------------------------------------------------

    @property
    def v_inf_out(self) -> list[float]:
        return list(self._native.v_inf_out)

    @property
    def v_inf_mag(self) -> float:
        return self._native.v_inf_mag

    @property
    def turning_angle_deg(self) -> float:
        return self._native.turning_angle_deg

    @property
    def turning_angle_rad(self) -> float:
        return self._native.turning_angle_rad

    @property
    def eccentricity(self) -> float:
        return self._native.eccentricity

    @property
    def semi_major_axis_km(self) -> float:
        return self._native.semi_major_axis_km

    @property
    def periapsis_radius_km(self) -> float:
        return self._native.periapsis_radius_km

    @property
    def impact_parameter_km(self) -> float:
        return self._native.impact_parameter_km

    # -- Context properties ---------------------------------------------------

    @property
    def body(self) -> str:
        return self._body

    @property
    def v_inf_in(self) -> list[float]:
        return self._v_inf_in

    @property
    def beta_rad(self) -> float:
        return self._beta_rad

    @property
    def periapsis_altitude_km(self) -> float:
        return self._periapsis_altitude_km

    # -- Serialization --------------------------------------------------------

    def model_dump(self, **kwargs) -> dict:
        """Serialize to a plain dict for JSON responses."""
        return {
            "body": self._body,
            "v_inf_in": self._v_inf_in,
            "v_inf_out": self.v_inf_out,
            "v_inf_mag": self.v_inf_mag,
            "turning_angle_deg": self.turning_angle_deg,
            "turning_angle_rad": self.turning_angle_rad,
            "eccentricity": self.eccentricity,
            "semi_major_axis_km": self.semi_major_axis_km,
            "periapsis_radius_km": self.periapsis_radius_km,
            "periapsis_altitude_km": self._periapsis_altitude_km,
            "impact_parameter_km": self.impact_parameter_km,
            "beta_rad": self._beta_rad,
        }

    def __repr__(self) -> str:
        return (
            f"FlybyResultWrapper({self._body}, "
            f"v_inf={self.v_inf_mag:.3f} km/s, "
            f"turn={self.turning_angle_deg:.2f} deg)"
        )


# ---------------------------------------------------------------------------
# MGA result wrappers
# ---------------------------------------------------------------------------


class MgaLegResult:
    """Wrapper around a native ``MgaLeg`` preserving all fields."""

    def __init__(self, native) -> None:
        self._native = native

    @property
    def departure_body(self) -> str:
        return self._native.departure_body

    @property
    def arrival_body(self) -> str:
        return self._native.arrival_body

    @property
    def departure_epoch(self) -> float:
        return self._native.departure_epoch

    @property
    def arrival_epoch(self) -> float:
        return self._native.arrival_epoch

    @property
    def dsm_epoch(self) -> Optional[float]:
        return self._native.dsm_epoch

    @property
    def alpha(self) -> Optional[float]:
        return self._native.alpha

    @property
    def dsm_state_pre(self) -> Optional[list[float]]:
        return self._native.dsm_state_pre

    @property
    def dsm_state_post(self) -> Optional[list[float]]:
        return self._native.dsm_state_post

    @property
    def dsm_delta_v(self) -> Optional[list[float]]:
        return self._native.dsm_delta_v

    @property
    def tof_days(self) -> float:
        return self._native.tof_days

    @property
    def revolutions(self) -> int:
        return self._native.revolutions

    @property
    def path(self) -> str:
        return self._native.path

    @property
    def branch(self) -> str:
        return self._native.branch

    @property
    def departure_state(self) -> list[float]:
        return self._native.departure_state

    @property
    def arrival_state(self) -> list[float]:
        return self._native.arrival_state

    @property
    def v_inf_dep(self) -> list[float]:
        return self._native.v_inf_dep

    @property
    def v_inf_arr(self) -> list[float]:
        return self._native.v_inf_arr

    @property
    def v_inf_dep_mag(self) -> float:
        return self._native.v_inf_dep_mag

    @property
    def v_inf_arr_mag(self) -> float:
        return self._native.v_inf_arr_mag

    @property
    def dsm_dv(self) -> float:
        return self._native.dsm_dv

    @property
    def feasible(self) -> bool:
        return self._native.feasible

    def to_native_dict(self) -> dict:
        """Dict with the keys that ``_native.propagate_mga`` reads."""
        return self._native.to_dict()

    def __repr__(self) -> str:
        return (
            f"MgaLegResult({self.departure_body} -> {self.arrival_body}, "
            f"tof={self.tof_days:.1f}d)"
        )


class MgaFlybyResult:
    """Wrapper around a native ``MgaSolutionFlyby`` preserving all fields."""

    def __init__(self, native) -> None:
        self._native = native

    @property
    def body(self) -> str:
        return self._native.body

    @property
    def body_index(self) -> int:
        return self._native.body_index

    @property
    def epoch(self) -> float:
        return self._native.epoch

    @property
    def body_state(self) -> list[float]:
        return self._native.body_state

    @property
    def v_inf_in(self) -> list[float]:
        return self._native.v_inf_in

    @property
    def v_inf_out(self) -> list[float]:
        return self._native.v_inf_out

    @property
    def v_inf_in_mag(self) -> float:
        return self._native.v_inf_in_mag

    @property
    def v_inf_out_mag(self) -> float:
        return self._native.v_inf_out_mag

    @property
    def periapsis_radius_km(self) -> float:
        return self._native.periapsis_radius_km

    @property
    def periapsis_altitude_km(self) -> Optional[float]:
        return self._native.periapsis_altitude_km

    @property
    def gamma_rad(self) -> Optional[float]:
        return self._native.gamma_rad

    @property
    def delta_v(self) -> float:
        return self._native.delta_v

    @property
    def turning_angle_rad(self) -> float:
        return self._native.turning_angle_rad

    @property
    def turning_angle_deg(self) -> float:
        return self._native.turning_angle_deg

    @property
    def eccentricity(self) -> float:
        return self._native.eccentricity

    @property
    def semi_major_axis_km(self) -> float:
        return self._native.semi_major_axis_km

    @property
    def impact_parameter_km(self) -> float:
        return self._native.impact_parameter_km

    @property
    def feasible(self) -> bool:
        return self._native.feasible

    def __repr__(self) -> str:
        return (
            f"MgaFlybyResult({self.body}, "
            f"v_inf={self.v_inf_in_mag:.3f} km/s, "
            f"turn={self.turning_angle_deg:.2f} deg)"
        )


class MgaSolutionResult:
    """Rich wrapper around a native ``MgaSolution``.

    Preserves fields lost in the current Pydantic round-trip
    (``feasible``, ``encounter_epochs``, flyby ``body_index``).
    """

    def __init__(self, native) -> None:
        self._native = native

    # -- Scalar fields --------------------------------------------------------

    @property
    def trajectory_model(self) -> str:
        return self._native.trajectory_model

    @property
    def mission_mode(self) -> str:
        return self._native.mission_mode

    @property
    def feasible(self) -> bool:
        return self._native.feasible

    @property
    def total_dv(self) -> float:
        return self._native.total_dv

    @property
    def onboard_dv(self) -> float:
        return self._native.onboard_dv

    @property
    def departure_dv(self) -> float:
        return self._native.departure_dv

    @property
    def arrival_dv(self) -> float:
        return self._native.arrival_dv

    @property
    def total_dsm_dv(self) -> float:
        return self._native.total_dsm_dv

    @property
    def launch_vinf(self) -> float:
        return self._native.launch_vinf

    @property
    def c3_departure(self) -> float:
        return self._native.c3_departure

    @property
    def v_inf_arrival(self) -> float:
        return self._native.v_inf_arrival

    @property
    def launch_epoch_et(self) -> float:
        """Launch epoch as ET seconds (for native calls and propagation)."""
        return self._native.launch_epoch

    @property
    def launch_epoch(self) -> float:
        return self.launch_epoch_et

    @property
    def tof_days(self) -> list[float]:
        return self._native.tof_days

    @property
    def total_tof_days(self) -> float:
        return self._native.total_tof_days

    @property
    def encounter_epochs(self) -> Optional[list[float]]:
        return self._native.encounter_epochs

    @property
    def departure_state(self) -> list[float]:
        return self._native.departure_state

    @property
    def arrival_state(self) -> list[float]:
        return self._native.arrival_state

    @property
    def decision(self):
        """Native ``MgaDecisionVector``."""
        return self._native.decision

    # -- Nested wrappers (lazy) -----------------------------------------------

    @cached_property
    def legs(self) -> list[MgaLegResult]:
        return [MgaLegResult(leg) for leg in self._native.legs]

    @cached_property
    def flybys(self) -> list[MgaFlybyResult]:
        return [MgaFlybyResult(fb) for fb in self._native.flybys]

    # -- Serialization --------------------------------------------------------

    def model_dump(self, **kwargs) -> dict:
        """Serialize to a plain dict for JSON responses."""
        return self._native.to_dict()

    def __repr__(self) -> str:
        return (
            f"MgaSolutionResult(dv={self.total_dv:.4f}, "
            f"tof={self.total_tof_days:.1f}d, "
            f"feasible={self.feasible})"
        )


# ---------------------------------------------------------------------------
# MGA propagation result (plain class, replaces Pydantic MGAPropagation)
# ---------------------------------------------------------------------------


class MGAPropagation:
    """A propagated MGA trajectory with body ephemeris.

    Holds native ``Trajectory`` objects directly.  Call ``model_dump()``
    for JSON serialization (consumed by leibniz-server).
    """

    def __init__(
        self,
        *,
        trajectory: _native.Trajectory,
        body_ephemeris: dict[str, _native.Trajectory],
        sequence: list[str],
        launch_epoch: float,
        total_tof_days: float,
    ) -> None:
        self.trajectory = trajectory
        self.body_ephemeris = body_ephemeris
        self.sequence = sequence
        self.launch_epoch = launch_epoch
        self.total_tof_days = total_tof_days

    def model_dump(self, **kwargs) -> dict:
        """Serialize to a plain dict for JSON responses."""
        return {
            "trajectory": _trajectory_to_dict(self.trajectory),
            "body_ephemeris": {
                name: _trajectory_to_dict(t)
                for name, t in self.body_ephemeris.items()
            },
            "sequence": self.sequence,
            "launch_epoch": _epoch_dict(self.launch_epoch),
            "total_tof_days": self.total_tof_days,
        }

    def __repr__(self) -> str:
        return (
            f"MGAPropagation(sequence={self.sequence}, "
            f"tof={self.total_tof_days:.1f}d)"
        )
