"""Frame transformations — transform trajectories and states between reference frames."""

from __future__ import annotations

from dataclasses import dataclass, field
from operator import index
from typing import Any, Optional

import numpy as np

import leibniz._native as _native

from ..runtime.context import Context
from ..mission.scenario import Scenario
from ..analysis.coverage import AnalysisBudget


@dataclass
class GroundTrack:
    """Ground track projection of a trajectory onto a body's surface."""

    latitudes: list[float] = field(default_factory=list)
    longitudes: list[float] = field(default_factory=list)
    altitudes: Optional[list[float]] = None
    terminator: Optional[list[list[float]]] = None


def _extract_epoch_et(trajectory: Any) -> Optional[float]:
    """Extract epoch as ET float from a trajectory-like object."""
    if hasattr(trajectory, "epoch_et"):
        return trajectory.epoch_et
    if hasattr(trajectory, "epoch_offset") and trajectory.epoch_offset is not None:
        return trajectory.epoch_offset.value
    return None


def _preflight_frame_trajectory(trajectory: Any, operation: str) -> int:
    """Reject unsupported trajectory cardinality before array properties run."""
    declared_count = getattr(trajectory, "n_points", None)
    if declared_count is None:
        declared_count = len(trajectory.times)
    try:
        sample_count = index(declared_count)
    except TypeError as error:
        raise ValueError(
            f"{operation} trajectory sample count must be an integer"
        ) from error
    if isinstance(declared_count, bool) or sample_count <= 0:
        raise ValueError(f"{operation} trajectory must contain at least one sample")
    maximum = int(_native.MAX_FRAME_TRAJECTORY_STATES)
    if sample_count > maximum:
        raise ValueError(
            f"{operation} trajectory sample count {sample_count} exceeds the "
            f"supported limit of {maximum}"
        )
    return sample_count


class Frames:
    """Frame transformation engine scoped to a reference body.

    Transforms trajectories and states between reference frames using the
    native backend. The reference body provides the origin and orientation
    for body-centric frames.

    Usage::

        ctx = Context()
        frames = Frames("earth")

        # Transform a full trajectory
        lvlh_traj = frames.transform(trajectory, "lvlh", ctx=ctx)
        rotating = frames.transform(trajectory, "body_fixed_rotating", ctx=ctx)

        # Compute basis vectors at each point
        basis = frames.basis_vectors(trajectory, "body_orbital_rotating", ctx=ctx)

        # LVLH basis from spacecraft state
        lvlh = frames.lvlh_basis(trajectory)
    """

    def __init__(self, reference_body: str, **frame_params: Any) -> None:
        self._reference_body = reference_body.strip().lower()
        self._frame_params = frame_params

    @property
    def reference_body(self) -> str:
        return self._reference_body

    # -- Transform trajectory ------------------------------------------------

    def transform(
        self,
        trajectory: Any,
        frame_type: str,
        *,
        ctx: Context,
        reference: Optional[Any] = None,
    ) -> _native.Trajectory:
        """Transform a trajectory into a different reference frame.

        Delegates to ``trajectory.to_frame()`` which performs the entire
        transform in Rust — no Python-side ephemeris fetching or data
        repacking needed.

        For local-orbital targets (LVLH, RTN, VNB, QSW, TNW), pass
        ``reference`` to express ``trajectory`` in the local-orbital frame
        defined by another spacecraft's trajectory. Without ``reference``,
        the trajectory's own r/v defines the basis (body-centered LVLH,
        spacecraft on the radial axis at ``[|r|, 0, 0]``).
        """
        target = self._resolve_frame(frame_type)
        if reference is None:
            return trajectory.to_frame(target, ctx.native)
        return trajectory.to_frame(target, ctx.native, reference=reference)

    # -- Basis vectors -------------------------------------------------------

    def basis_vectors(
        self,
        trajectory: Any,
        frame_type: str,
        *,
        ctx: Context,
        epoch_et: Optional[float] = None,
    ) -> dict[str, Any]:
        """Compute XYZ basis vectors for a frame at each trajectory point.

        For local-orbital frames (``lvlh``, ``rtn``, ``vnb``, ``qsw``,
        ``tnw``) the basis is built from spacecraft r, v at each sample.
        The trajectory is rotated/shifted into the native engine's frame
        convention (Sun-centered ECLIPJ2000) before the states are
        forwarded — the native side subtracts the body ephemeris, which is
        also Sun-centered ECLIPJ2000, to recover the correct relative r, v.

        Returns dict with 'basis' key: ndarray (n_times, 3, 3) where
        basis[i, axis, :] is the axis vector (0=x, 1=y, 2=z) in ECLIPJ2000.
        """
        _preflight_frame_trajectory(trajectory, "frame basis")
        resolved_epoch = (
            epoch_et if epoch_et is not None else _extract_epoch_et(trajectory)
        )
        times = self._times_to_et(trajectory.times, resolved_epoch)
        times_array = np.asarray(times, dtype=np.float64)

        helio = trajectory.to_frame(_native.Frame.sun_eclipj2000(), ctx.native)
        positions = np.asarray(helio.positions, dtype=np.float64)
        velocities = np.asarray(helio.velocities, dtype=np.float64)
        trajectory_states = np.ascontiguousarray(
            np.concatenate((positions, velocities), axis=1), dtype=np.float64
        )

        return _native.compute_frame_xyz_basis(
            frame_type,
            self._reference_body,
            times_array,
            ctx.native,
            trajectory_states,
            times_array,
            self._frame_params or {},
        )

    # -- LVLH basis ----------------------------------------------------------

    def lvlh_basis(
        self,
        trajectory: Any,
        *,
        epoch_et: Optional[float] = None,
    ) -> dict[str, Any]:
        """Compute LVLH (RSW) basis at each trajectory point.

        R = radial (along position), W = cross-track (r x v), S = along-track (W x R).
        """
        _preflight_frame_trajectory(trajectory, "LVLH basis")
        positions = np.ascontiguousarray(trajectory.positions, dtype=np.float64)
        velocities = np.ascontiguousarray(trajectory.velocities, dtype=np.float64)
        states_arr = np.concatenate((positions, velocities), axis=1)

        resolved_epoch = (
            epoch_et if epoch_et is not None else _extract_epoch_et(trajectory)
        )
        times = self._times_to_et(trajectory.times, resolved_epoch)

        return _native.compute_lvlh_basis(
            states_arr,
            np.asarray(times, dtype=np.float64),
        )

    # -- Ground track --------------------------------------------------------

    def ground_track(
        self,
        trajectory: Any,
        *,
        scenario: Scenario,
        ctx: Context,
        epoch_et: Optional[float] = None,
        n_curve_points: int = 181,
        budget: AnalysisBudget | None = None,
    ) -> GroundTrack:
        """Project a trajectory onto the reference body's surface.

        Body positions are resolved from SPICE internally by the Rust
        backend.

        Returns geodetic latitudes, longitudes, and the terminator line
        (day/night boundary) if sun ephemeris is available.
        """
        if budget is not None and not isinstance(budget, AnalysisBudget):
            raise TypeError("budget must be an AnalysisBudget or None")
        sample_count = len(trajectory.times)
        if sample_count == 0:
            raise ValueError("ground-track times must contain at least one sample")
        sample_limit = (
            int(_native.MAX_TERMINATOR_TIMES) if budget is None else budget.max_samples
        )
        if sample_count > sample_limit:
            raise ValueError(
                f"ground-track sample count {sample_count} exceeds the supported "
                f"limit of {sample_limit}"
            )
        if not 2 <= n_curve_points <= int(_native.MAX_TERMINATOR_CURVE_POINTS):
            raise ValueError(
                f"n_curve_points must be in 2..={_native.MAX_TERMINATOR_CURVE_POINTS}"
            )
        total_work = sample_count * n_curve_points
        work_limit = (
            int(_native.MAX_ANALYSIS_WORK) if budget is None else budget.max_total_work
        )
        if total_work > work_limit:
            raise ValueError(
                f"analysis total work {total_work} exceeds the supported limit of "
                f"{work_limit}"
            )
        resolved_epoch = (
            epoch_et if epoch_et is not None else _extract_epoch_et(trajectory)
        )
        times = self._times_to_et(trajectory.times, resolved_epoch)

        sample_times = np.asarray(times, dtype=np.float64)
        native_budget = None if budget is None else budget.to_native()

        track = _native.compute_scenario_ground_track(
            scenario.to_native_spec(),
            trajectory,
            ctx.native,
            reference_body=self._reference_body,
            budget=native_budget,
        )
        terminator = _native.compute_terminator(
            reference_body=self._reference_body,
            sample_times=sample_times,
            ctx=ctx.native,
            n_curve_points=n_curve_points,
            budget=native_budget,
        )

        latitudes = track.sc_lat
        longitudes = track.sc_lon
        if hasattr(latitudes, "tolist"):
            latitudes = latitudes.tolist()
        if hasattr(longitudes, "tolist"):
            longitudes = longitudes.tolist()

        terminator_points = None
        if terminator is not None:
            term_lat = (
                terminator.lat.tolist()
                if hasattr(terminator.lat, "tolist")
                else list(terminator.lat)
            )
            term_lon = (
                terminator.lon.tolist()
                if hasattr(terminator.lon, "tolist")
                else list(terminator.lon)
            )
            terminator_points = list(zip(term_lat, term_lon, strict=False))

        return GroundTrack(
            latitudes=latitudes, longitudes=longitudes, terminator=terminator_points
        )

    # -- Internal helpers ----------------------------------------------------

    def _resolve_frame(self, frame_type: str) -> _native.Frame:
        """Map a frame type string to a native ``Frame`` object."""
        body = self._reference_body
        if frame_type == "lvlh":
            return _native.Frame.lvlh(body)
        if frame_type == "vnb":
            return _native.Frame.vnb(body)
        if frame_type == "rtn":
            return _native.Frame.rtn(body)
        if frame_type == "body_fixed_rotating":
            return _native.Frame.body_fixed(body)
        if frame_type == "body_inertial":
            return _native.Frame.body_j2000(body)
        if frame_type == "sun_inertial":
            return _native.Frame.sun_j2000()
        if frame_type == "body_orbital_rotating":
            return _native.Frame.body_orbital_rotating(body)
        if frame_type == "cr3bp_rotating":
            return _native.Frame.cr3bp_synodic(
                self._frame_params.get("primary_body", body),
                self._frame_params.get("secondary_body", ""),
            )
        raise ValueError(f"Unsupported frame type: {frame_type}")

    def _times_to_et(self, times: Any, epoch_et: Optional[float]) -> list[float]:
        if epoch_et is not None:
            return (np.asarray(times, dtype=np.float64) + epoch_et).tolist()
        return list(times) if not isinstance(times, list) else times

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Frames({self._reference_body!r})"
