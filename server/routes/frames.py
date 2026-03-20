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
               sample_times, trajectory_times, frame_params, native_bundle=None):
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
    ))


@router.post("/reframe")
@handle_error
def reframe(req: ReframeRequest):
    snap = state.snapshot()
    if snap.body_ephemeris is None:
        raise HTTPException(400, "No cached result to reframe; run a simulation or load ephemeris first.")

    sample_times = np.asarray(snap.sample_times, dtype=np.float64)
    trajectory_times = np.asarray(snap.trajectory_times, dtype=np.float64)
    frame_type = req.frame_type.value
    reference_body = req.reference_body
    frame_params = req.frame_params or {}

    # Transform body ephemeris + every cached trajectory uniformly.
    # The native bundle (fast path) is used only for the first trajectory;
    # subsequent ones fall back to the pure-Python path.
    body_ephem = snap.body_ephemeris
    ground_track = None
    all_trajectory_states = []

    for i, traj in enumerate(snap.trajectories):
        result = _transform(
            snap.body_ephemeris, traj.states, frame_type, reference_body,
            sample_times, trajectory_times, frame_params,
            native_bundle=snap.native_frame_bundle if i == 0 else None,
        )
        if i == 0:
            body_ephem = result.get("body_ephemeris", snap.body_ephemeris)
            ground_track = result.get("ground_track_terminator")
        all_trajectory_states.append(result.get("trajectory_states"))

    # If no trajectories were cached, still transform body ephemeris
    if not snap.trajectories:
        result = _transform(
            snap.body_ephemeris, None, frame_type, reference_body,
            sample_times, trajectory_times, frame_params,
            native_bundle=snap.native_frame_bundle,
        )
        body_ephem = result.get("body_ephemeris", snap.body_ephemeris)

    # Compute frame vectors from first trajectory
    vectors = None
    if snap.trajectories:
        try:
            raw = _native.compute_frame_vectors(
                snap.body_ephemeris,
                frame_type,
                reference_body,
                trajectory_states=snap.trajectories[0].states,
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

    return {
        "body_ephemeris": body_ephem,
        "trajectory_states_list": all_trajectory_states,
        "trajectory_times": snap.trajectories[0].times if snap.trajectories else None,
        "ground_track_terminator": ground_track,
        "frame_vectors": vectors,
    }
