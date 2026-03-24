"""Frame transformation routes."""

import numpy as np
from fastapi import APIRouter, HTTPException

import leibniz._native as _native
from leibniz.api.frames import _unpack_frame_ephemeris
from leibniz.types.requests.reframe import ReframeRequest

from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api", tags=["frames"])


def _transform(body_ephemeris, trajectory_states, frame_type, reference_body,
               sample_times, trajectory_times, frame_params, native_bundle=None,
               reference_states=None, reference_times=None):
    """Run a single frame transform, preferring the native bundle if available."""
    if native_bundle is not None:
        return _unpack_frame_ephemeris(
            native_bundle.execute(frame_type, reference_body, frame_params, 181)
        )
    return _unpack_frame_ephemeris(_native.transform_frame_bundle(
        body_ephemeris,
        trajectory_states,
        frame_type,
        reference_body,
        sample_times=sample_times,
        trajectory_times=trajectory_times,
        frame_params=frame_params,
        n_curve_points=181,
        reference_states=reference_states,
        reference_times=reference_times,
    ))


@router.post("/reframe")
@handle_error
def reframe(req: ReframeRequest):
    snap = state.snapshot()
    if snap.body_ephemeris is None:
        raise HTTPException(400, "No cached result to reframe; run a simulation or load ephemeris first.")

    return _reframe_body(req, snap)


def _reframe_body(req: ReframeRequest, snap):
    sample_times = np.asarray(snap.sample_times, dtype=np.float64)
    trajectory_times = np.asarray(snap.trajectory_times, dtype=np.float64)
    frame_type = req.frame_type.value
    reference_body = req.reference_body
    frame_params = req.frame_params or {}

    # Resolve which spacecraft defines the LVLH frame.  The frontend can
    # pass ``lvlh_spacecraft`` as a 0-based index string in frame_params;
    # default to the first trajectory.
    lvlh_sc_raw = frame_params.pop("lvlh_spacecraft", None)
    ref_index = 0
    if lvlh_sc_raw is not None and frame_type == "lvlh":
        try:
            idx = int(lvlh_sc_raw)
            if 0 <= idx < len(snap.trajectories):
                ref_index = idx
        except (ValueError, TypeError):
            pass

    ref_traj = snap.trajectories[ref_index] if snap.trajectories else None

    if snap.trajectories:
        # Batch transform: all trajectories in a single Rust call with rayon
        all_states = [traj.states for traj in snap.trajectories]
        all_times = [trajectory_times for _ in snap.trajectories]

        batch_result = _unpack_frame_ephemeris(
            _native.batch_transform_frame_bundle(
                snap.body_ephemeris,
                all_states,
                frame_type,
                reference_body,
                sample_times,
                all_times,
                frame_params=frame_params or None,
                n_curve_points=181,
                reference_index=ref_index,
            )
        )
        body_ephem = batch_result.get("body_ephemeris", snap.body_ephemeris)
        ground_tracks = batch_result.get("ground_tracks", [])
        all_trajectory_states = batch_result.get("trajectory_states_list", [])
    else:
        # No trajectories — just transform body ephemeris
        result = _transform(
            snap.body_ephemeris, None, frame_type, reference_body,
            sample_times, trajectory_times, frame_params,
            native_bundle=snap.native_frame_bundle,
        )
        body_ephem = result.get("body_ephemeris", snap.body_ephemeris)
        ground_tracks = []
        all_trajectory_states = []

    # Compute frame vectors from the LVLH-reference trajectory
    vectors = None
    if ref_traj is not None:
        try:
            raw = _native.compute_frame_vectors(
                snap.body_ephemeris,
                frame_type,
                reference_body,
                trajectory_states=ref_traj.states,
                sample_times=sample_times,
                trajectory_times=trajectory_times,
                frame_params=frame_params,
            )
            vectors = {
                "frame_type": raw.get("frame_type"),
                "frame_xyz": raw.get("frame_xyz"),
                "lvlh": raw.get("lvlh"),
            }
        except Exception:
            vectors = None

    # Reframe acceleration diagnostics (separate from trajectory transform)
    reframed_diagnostics = None
    if snap.diagnostics_list and any(d is not None for d in snap.diagnostics_list):
        try:
            all_traj_states = [traj.states for traj in snap.trajectories] if snap.trajectories else []
            reframed_diagnostics = _native.reframe_accel_diagnostics(
                snap.diagnostics_list,
                frame_type,
                reference_body,
                snap.body_ephemeris,
                sample_times.tolist(),
                all_traj_states,
                trajectory_times.tolist(),
                frame_params=frame_params or None,
                reference_index=ref_index,
            )
        except Exception:
            reframed_diagnostics = None

    out = {
        "body_ephemeris": body_ephem,
        "trajectory_states_list": all_trajectory_states,
        "trajectory_times": ref_traj.times if ref_traj else None,
        "ground_tracks": ground_tracks,
        "frame_vectors": vectors,
        "lvlh_reference_index": ref_index if frame_type == "lvlh" else None,
        "reframed_diagnostics": reframed_diagnostics,
    }
    return out
