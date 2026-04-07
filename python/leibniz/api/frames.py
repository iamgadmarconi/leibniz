"""Frame transformations — transform trajectories and states between reference frames."""

from __future__ import annotations

from typing import Any, Optional

import numpy as np

import leibniz._native as _native

from ..types.models.frames import ReframeType
from ..types.models.groundtrack import GroundTrack


def _extract_epoch_et(trajectory: Any) -> Optional[float]:
    """Extract epoch as ET float from a trajectory-like object."""
    if hasattr(trajectory, "epoch_et"):
        return trajectory.epoch_et
    if hasattr(trajectory, "epoch_offset") and trajectory.epoch_offset is not None:
        return trajectory.epoch_offset.value
    return None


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
        trajectory: Any,
        frame_type: ReframeType,
        *,
        body_ephemeris: Optional[dict[str, Any]] = None,
        epoch_et: Optional[float] = None,
    ) -> _native.Trajectory:
        """Transform a trajectory into a different reference frame.

        Delegates to ``trajectory.to_frame()`` which performs the entire
        transform in Rust — no Python-side ephemeris fetching or data
        repacking needed.

        Args:
            trajectory: Source trajectory (native ``_native.Trajectory``).
            frame_type: Target frame type.
            body_ephemeris: Ignored (kept for backward compatibility).
            epoch_et: Ignored (kept for backward compatibility).

        Returns:
            New native Trajectory in the target frame.
        """
        target = self._resolve_frame(frame_type)
        return trajectory.to_frame(target)

    # -- Basis vectors -------------------------------------------------------

    def basis_vectors(
        self,
        trajectory: Any,
        frame_type: ReframeType,
        *,
        body_ephemeris: Optional[dict[str, Any]] = None,
        epoch_et: Optional[float] = None,
    ) -> dict[str, Any]:
        """Compute XYZ basis vectors for a frame at each trajectory point.

        Returns dict with 'basis' key: ndarray (n_times, 3, 3) where
        basis[i, axis, :] is the axis vector (0=x, 1=y, 2=z) in ECLIPJ2000.
        """
        resolved_epoch = epoch_et if epoch_et is not None else _extract_epoch_et(trajectory)
        times = self._times_to_et(trajectory.times, resolved_epoch)

        if body_ephemeris is None:
            body_ephemeris = self._fetch_body_ephemeris(times)

        body_ephem_dict = {
            name: [s[:3] for s in t.states] if hasattr(t, 'states') and len(t.states) > 0 else []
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
        trajectory: Any,
        *,
        epoch_et: Optional[float] = None,
    ) -> dict[str, Any]:
        """Compute LVLH (RSW) basis at each trajectory point.

        R = radial (along position), W = cross-track (r x v), S = along-track (W x R).
        """
        states_arr = np.asarray(trajectory.states, dtype=np.float64)

        resolved_epoch = epoch_et if epoch_et is not None else _extract_epoch_et(trajectory)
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
        body_ephemeris: Optional[dict[str, Any]] = None,
        epoch_et: Optional[float] = None,
        n_curve_points: int = 181,
    ) -> GroundTrack:
        """Project a trajectory onto the reference body's surface.

        Returns geodetic latitudes, longitudes, and the terminator line
        (day/night boundary) if sun ephemeris is available.
        """
        resolved_epoch = epoch_et if epoch_et is not None else _extract_epoch_et(trajectory)
        times = self._times_to_et(trajectory.times, resolved_epoch)

        if body_ephemeris is None:
            body_ephemeris = self._fetch_body_ephemeris(times)

        body_ephem_dict = {
            name: [s[:3] for s in t.states] if hasattr(t, 'states') and len(t.states) > 0 else []
            for name, t in body_ephemeris.items()
        }

        sample_times = np.asarray(times, dtype=np.float64)

        raw = _native.compute_terminator(
            body_ephemeris=body_ephem_dict,
            reference_body=self._reference_body,
            sample_times=sample_times,
            n_curve_points=n_curve_points,
        )

        if raw is None:
            return GroundTrack(latitudes=[], longitudes=[])

        latitudes = raw.lat
        longitudes = raw.lon

        if hasattr(latitudes, "tolist"):
            latitudes = latitudes.tolist()
        if hasattr(longitudes, "tolist"):
            longitudes = longitudes.tolist()

        return GroundTrack(
            latitudes=latitudes,
            longitudes=longitudes,
        )

    # -- Internal helpers ----------------------------------------------------

    def _resolve_frame(self, frame_type: ReframeType) -> _native.Frame:
        """Map a ``ReframeType`` enum to a native ``Frame`` object."""
        mapping = {
            ReframeType.LVLH: lambda: _native.Frame.lvlh(self._reference_body),
            ReframeType.VNB: lambda: _native.Frame.vnb(self._reference_body),
            ReframeType.RTN: lambda: _native.Frame.rtn(self._reference_body),
            ReframeType.BODY_FIXED_ROTATING: lambda: _native.Frame.body_fixed(self._reference_body),
            ReframeType.BODY_INERTIAL: lambda: _native.Frame.body_j2000(self._reference_body),
            ReframeType.SUN_INERTIAL: lambda: _native.Frame.sun_j2000(),
            ReframeType.BODY_ORBITAL_ROTATING: lambda: _native.Frame.body_orbital_rotating(self._reference_body),
            ReframeType.CR3BP_ROTATING: lambda: _native.Frame.cr3bp_synodic(
                self._frame_params.get("primary_body", self._reference_body),
                self._frame_params.get("secondary_body", ""),
            ),
        }
        factory = mapping.get(frame_type)
        if factory is None:
            raise ValueError(f"Unsupported frame type: {frame_type}")
        return factory()

    def _times_to_et(self, times: Any, epoch_et: Optional[float]) -> list[float]:
        if epoch_et is not None:
            return (np.asarray(times, dtype=np.float64) + epoch_et).tolist()
        return list(times) if not isinstance(times, list) else times

    def _fetch_body_ephemeris(self, times: list[float]) -> dict[str, Any]:
        from ._helpers import build_body_ephemeris_dict
        return build_body_ephemeris_dict(
            [self._reference_body], times[0], [t - times[0] for t in times],
        )

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Frames({self._reference_body!r})"
