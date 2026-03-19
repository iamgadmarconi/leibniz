"""Frame transformations — transform trajectories and states between reference frames."""

from __future__ import annotations

from typing import Any, Optional

import numpy as np

import leibniz._native as _native

from ..core.ephemeris import EphemerisService
from ..types.models.epoch import Epoch
from ..types.models.frames import ReframeType
from ..types.models.groundtrack import GroundTrack
from ..types.models.trajectory import Trajectory


def _unpack_frame_ephemeris(result: dict) -> dict:
    """Reconstruct ``{name: [[x,y,z], ...]}`` from the native array output.

    The native frame functions return ``body_ephemeris`` as a 3-D numpy
    array alongside a separate ``body_names`` list.  This helper merges
    them back into the dict the rest of the stack expects.
    """
    raw = result.get("body_ephemeris")
    names = result.get("body_names")
    if names is not None and raw is not None and hasattr(raw, "__len__"):
        result["body_ephemeris"] = {
            name: raw[i].tolist() if hasattr(raw[i], "tolist") else raw[i]
            for i, name in enumerate(names)
        }
    return result


class Frames:
    """Frame transformation engine scoped to a reference body.

    Transforms trajectories and states between reference frames using the
    native backend. The reference body provides the origin and orientation
    for body-centric frames.

    Usage::

        frames = Frames("earth")

        # Transform a full trajectory
        lvlh_traj = frames.transform(trajectory, ReframeType.LVLH)
        rotating = frames.transform(trajectory, ReframeType.BODY_FIXED_ROTATING)

        # Compute basis vectors at each point
        basis = frames.basis_vectors(trajectory, ReframeType.BODY_ORBITAL_ROTATING)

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
        trajectory: Trajectory,
        frame_type: ReframeType,
        *,
        body_ephemeris: Optional[dict[str, Trajectory]] = None,
        epoch: Optional[Epoch] = None,
    ) -> Trajectory:
        """Transform a trajectory into a different reference frame.

        Args:
            trajectory: Source trajectory to transform.
            frame_type: Target frame type.
            body_ephemeris: Body position data. If None, fetched from ephemeris.
            epoch: Reference epoch for ET computation. Uses trajectory.epoch_offset if None.

        Returns:
            New Trajectory in the target frame.
        """
        times = trajectory.times
        states = trajectory.states

        epoch_offset = epoch or trajectory.epoch_offset
        times = self._times_to_et(times, epoch_offset)

        # Resolve body ephemeris
        if body_ephemeris is None:
            body_ephemeris = self._fetch_body_ephemeris(times)

        body_ephem_dict = {
            name: [s[:3] for s in t.states] if t.states else []
            for name, t in body_ephemeris.items()
        }

        states_arr = np.asarray(states, dtype=np.float64)
        times_arr = np.asarray(times, dtype=np.float64)

        raw = _unpack_frame_ephemeris(_native.transform_frame_bundle_arrays(
            body_ephem_dict,
            states_arr,
            times_arr,
            times_arr,
            frame_type.value,
            self._reference_body,
            self._frame_params or {},
        ))

        transformed_states = raw.get("states", states)
        if hasattr(transformed_states, "tolist"):
            transformed_states = transformed_states.tolist()

        return Trajectory(
            times=times,
            states=transformed_states,
            frame=trajectory.frame,
            epoch_offset=trajectory.epoch_offset,
            central_body=self._reference_body,
        )

    # -- Basis vectors -------------------------------------------------------

    def basis_vectors(
        self,
        trajectory: Trajectory,
        frame_type: ReframeType,
        *,
        body_ephemeris: Optional[dict[str, Trajectory]] = None,
        epoch: Optional[Epoch] = None,
    ) -> dict[str, Any]:
        """Compute XYZ basis vectors for a frame at each trajectory point.

        Returns dict with 'basis' key: ndarray (n_times, 3, 3) where
        basis[i, axis, :] is the axis vector (0=x, 1=y, 2=z) in ECLIPJ2000.
        """
        epoch_offset = epoch or trajectory.epoch_offset
        times = self._times_to_et(trajectory.times, epoch_offset)

        if body_ephemeris is None:
            body_ephemeris = self._fetch_body_ephemeris(times)

        body_ephem_dict = {
            name: [s[:3] for s in t.states] if t.states else []
            for name, t in body_ephemeris.items()
        }

        return _native.compute_frame_xyz_basis(
            body_ephem_dict,
            frame_type.value,
            self._reference_body,
            np.asarray(times, dtype=np.float64),
            self._frame_params or {},
        )

    # -- LVLH basis ----------------------------------------------------------

    def lvlh_basis(
        self,
        trajectory: Trajectory,
        *,
        epoch: Optional[Epoch] = None,
    ) -> dict[str, Any]:
        """Compute LVLH (RSW) basis at each trajectory point.

        R = radial (along position), W = cross-track (r x v), S = along-track (W x R).
        """
        states_arr = np.asarray(trajectory.states, dtype=np.float64)

        epoch_offset = epoch or trajectory.epoch_offset
        times = self._times_to_et(trajectory.times, epoch_offset)

        return _native.compute_lvlh_basis(
            states_arr,
            np.asarray(times, dtype=np.float64),
        )

    # -- Ground track --------------------------------------------------------

    def ground_track(
        self,
        trajectory: Trajectory,
        *,
        body_ephemeris: Optional[dict[str, Trajectory]] = None,
        epoch: Optional[Epoch] = None,
        n_curve_points: int = 181,
    ) -> GroundTrack:
        """Project a trajectory onto the reference body's surface.

        Returns geodetic latitudes, longitudes, and the terminator line
        (day/night boundary) if sun ephemeris is available.
        """
        epoch_offset = epoch or trajectory.epoch_offset
        times = self._times_to_et(trajectory.times, epoch_offset)

        if body_ephemeris is None:
            body_ephemeris = self._fetch_body_ephemeris(times)

        body_ephem_dict = {
            name: [s[:3] for s in t.states] if t.states else []
            for name, t in body_ephemeris.items()
        }

        raw = _native.compute_ground_track_terminator(
            body_ephemeris=body_ephem_dict,
            reference_body=self._reference_body,
            frame_type="body_fixed_rotating",
            n_times=len(times),
            frame_params=self._frame_params or {},
            n_curve_points=n_curve_points,
        )

        if raw is None:
            return GroundTrack(latitudes=[], longitudes=[])

        latitudes = raw.get("latitudes", [])
        longitudes = raw.get("longitudes", [])
        altitudes = raw.get("altitudes")
        terminator_raw = raw.get("terminator")

        if hasattr(latitudes, "tolist"):
            latitudes = latitudes.tolist()
        if hasattr(longitudes, "tolist"):
            longitudes = longitudes.tolist()
        if altitudes is not None and hasattr(altitudes, "tolist"):
            altitudes = altitudes.tolist()

        terminator = None
        if terminator_raw is not None:
            if hasattr(terminator_raw, "tolist"):
                terminator_raw = terminator_raw.tolist()
            terminator = [[float(v) for v in pt] for pt in terminator_raw] if terminator_raw else None

        return GroundTrack(
            latitudes=latitudes,
            longitudes=longitudes,
            altitudes=altitudes,
            terminator=terminator,
        )

    # -- Internal helpers ----------------------------------------------------

    def _times_to_et(self, times: list[float], epoch: Optional[Epoch]) -> list[float]:
        if epoch is not None:
            return [epoch.value + t for t in times]
        return times

    def _fetch_body_ephemeris(self, times: list[float]) -> dict[str, Trajectory]:
        ephemeris = EphemerisService.get()
        positions = ephemeris.get_body_positions_at_times(
            [self._reference_body], times[0], [t - times[0] for t in times],
        )
        return {
            name: Trajectory(
                times=list(times),
                states=[[*pos, 0, 0, 0] for pos in data["positions"]],
            )
            for name, data in positions["bodies"].items()
        }

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Frames({self._reference_body!r})"
