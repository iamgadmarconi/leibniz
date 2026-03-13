"""Frame basis vectors (XYZ axes) and satellite LVLH.

All math is computed in the Rust backend. Returns unit vectors expressed
in the ecliptic J2000 (ECLIPJ2000) inertial frame.
"""

from __future__ import annotations

from typing import Any

import numpy as np

try:
    from leibniz import _native
except ImportError:
    _native = None


def _require_native() -> Any:
    if _native is None:
        raise ImportError(
            "Frame vectors require the native extension. "
            "Build/install with maturin first."
        )
    if not hasattr(_native, "compute_frame_xyz_basis"):
        raise ImportError(
            "Native extension is missing frame vectors. Rebuild with maturin."
        )
    return _native


def frame_xyz_basis(
    body_ephemeris: dict[str, list[list[float]]],
    frame_type: str,
    reference_body: str,
    sample_times_et: np.ndarray | list[float] | None = None,
    frame_params: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Compute XYZ unit vectors for a frame at each time sample.

    Returns basis matrices where `basis[i, axis, :]` is the axis vector
    (axis 0=x, 1=y, 2=z) expressed in ECLIPJ2000 inertial coordinates.

    Parameters
    ----------
    body_ephemeris : dict
        Body positions keyed by body name. Each value is (n_times, 3).
    frame_type : str
        One of: sun_inertial, body_inertial, body_orbital_rotating,
        body_fixed_rotating, cr3bp_rotating.
    reference_body : str
        Reference body name (required for body_* and cr3bp frames).
    sample_times_et : array-like, optional
        Ephemeris times (ET seconds). Defaults to 0..n_times-1.
    frame_params : dict, optional
        Extra params (e.g. primary_body, secondary_body for cr3bp_rotating).

    Returns
    -------
    dict
        - frame_type: str
        - basis: ndarray (n_times, 3, 3) - rows are x, y, z axes
    """
    _native = _require_native()
    n_times = next(len(v) for v in body_ephemeris.values() if len(v) > 0)
    if sample_times_et is None:
        sample_times_et = np.arange(n_times, dtype=np.float64)
    else:
        sample_times_et = np.asarray(sample_times_et, dtype=np.float64)
    return _native.compute_frame_xyz_basis(
        body_ephemeris,
        frame_type,
        reference_body,
        sample_times_et,
        frame_params,
    )


def lvlh_basis(
    trajectory_states: np.ndarray,
    trajectory_times_et: np.ndarray | list[float] | None = None,
    ref_positions: np.ndarray | None = None,
    ref_velocities: np.ndarray | None = None,
    sample_times_et: np.ndarray | list[float] | None = None,
) -> dict[str, Any]:
    """Compute LVLH (RSW) basis at satellite from position and velocity.

    - R (radial): along position vector
    - S (along-track): W × R
    - W (cross-track): along angular momentum (r × v)

    All vectors in ECLIPJ2000. If ref_positions/ref_velocities are given,
    r and v are made relative to the reference first.

    Parameters
    ----------
    trajectory_states : ndarray (n, 6)
        Position and velocity [x,y,z,vx,vy,vz] at each point.
    trajectory_times_et : array-like, optional
        Times for each trajectory state.
    ref_positions : ndarray (m, 3), optional
        Reference body positions for subtraction.
    ref_velocities : ndarray (m, 3), optional
        Reference body velocities for subtraction.
    sample_times_et : array-like, optional
        Times for ref_positions/ref_velocities (for interpolation).

    Returns
    -------
    dict
        - basis: ndarray (n, 3, 3) - rows are R, S, W axes
    """
    _native = _require_native()
    trajectory_states = np.asarray(trajectory_states, dtype=np.float64)
    if trajectory_states.ndim != 2 or trajectory_states.shape[1] < 6:
        raise ValueError("trajectory_states must be (n, 6)")
    traj_t = (
        np.asarray(trajectory_times_et, dtype=np.float64)
        if trajectory_times_et is not None
        else None
    )
    ref_p = (
        np.asarray(ref_positions, dtype=np.float64)
        if ref_positions is not None
        else None
    )
    ref_v = (
        np.asarray(ref_velocities, dtype=np.float64)
        if ref_velocities is not None
        else None
    )
    sample_t = (
        np.asarray(sample_times_et, dtype=np.float64)
        if sample_times_et is not None
        else None
    )
    return _native.compute_lvlh_basis(
        trajectory_states,
        traj_t,
        ref_p,
        ref_v,
        sample_t,
    )


def compute_frame_vectors(
    body_ephemeris: dict[str, list[list[float]]],
    frame_type: str,
    reference_body: str,
    trajectory_states: list[list[float]] | np.ndarray | None = None,
    sample_times_et: np.ndarray | list[float] | None = None,
    trajectory_times_et: np.ndarray | list[float] | None = None,
    frame_params: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Compute frame XYZ basis and optionally LVLH in one call.

    Parameters
    ----------
    body_ephemeris : dict
        Body positions keyed by body name.
    frame_type : str
        Frame type (sun_inertial, body_inertial, etc.).
    reference_body : str
        Reference body.
    trajectory_states : array-like, optional
        Spacecraft states (n, 6) for LVLH.
    sample_times_et : array-like, optional
        Ephemeris times.
    trajectory_times_et : array-like, optional
        Trajectory times (for LVLH interpolation).
    frame_params : dict, optional
        Extra frame params.

    Returns
    -------
    dict
        - frame_type: str
        - frame_xyz: ndarray (n_times, 3, 3)
        - lvlh: ndarray (n_traj, 3, 3) or None
    """
    _native = _require_native()
    n_times = next(len(v) for v in body_ephemeris.values() if len(v) > 0)
    if sample_times_et is None:
        sample_times_et = np.arange(n_times, dtype=np.float64)
    else:
        sample_times_et = np.asarray(sample_times_et, dtype=np.float64)
    traj_t = (
        np.asarray(trajectory_times_et, dtype=np.float64)
        if trajectory_times_et is not None
        else None
    )
    states = None
    if trajectory_states is not None:
        arr = np.asarray(trajectory_states, dtype=np.float64)
        if arr.ndim != 2 or arr.shape[1] < 6:
            raise ValueError("trajectory_states must be (n, 6)")
        states = arr.tolist()
    return _native.compute_frame_vectors(
        body_ephemeris,
        frame_type,
        reference_body,
        states,
        sample_times_et,
        traj_t,
        frame_params,
    )
