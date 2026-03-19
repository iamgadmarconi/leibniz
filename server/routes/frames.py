"""Frame transformation routes."""

import numpy as np
from fastapi import APIRouter, HTTPException

import leibniz._native as _native
from leibniz.api.frames import _unpack_frame_ephemeris
from leibniz.types.requests.reframe import ReframeRequest

from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api", tags=["frames"])


@router.post("/reframe")
@handle_error
def reframe(req: ReframeRequest):
    snap = state.snapshot()
    if snap.body_ephemeris is None:
        raise HTTPException(400, "No cached result to reframe; run a simulation or load ephemeris first.")

    sample_times = np.asarray(snap.sample_times, dtype=np.float64)
    trajectory_times = np.asarray(snap.trajectory_times, dtype=np.float64)

    # Use pre-built native frame bundle if available, else build from arrays
    if snap.native_frame_bundle is not None:
        result = _unpack_frame_ephemeris(
            snap.native_frame_bundle.execute(
                req.frame_type.value,
                req.reference_body,
                req.frame_params or {},
                181,  # n_curve_points
            )
        )
    else:
        result = _unpack_frame_ephemeris(_native.transform_frame_bundle(
            snap.body_ephemeris,
            snap.trajectory.states if snap.trajectory else None,
            req.frame_type.value,
            req.reference_body,
            sample_times=sample_times,
            trajectory_times=trajectory_times,
            frame_params=req.frame_params or {},
            n_curve_points=181,
        ))

    body_ephem = result.get("body_ephemeris", snap.body_ephemeris)

    trajectory_states = result.get("trajectory_states")
    ground_track = result.get("ground_track_terminator")

    # Compute frame vectors if trajectory is available
    vectors = None
    if snap.trajectory is not None:
        try:
            raw = _native.compute_frame_vectors(
                snap.body_ephemeris,
                req.frame_type.value,
                req.reference_body,
                trajectory_states=snap.trajectory.states,
                sample_times=sample_times,
                trajectory_times=trajectory_times,
                frame_params=req.frame_params or {},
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
        "trajectory_states": trajectory_states,
        "trajectory_times": snap.trajectory.times if snap.trajectory else None,
        "ground_track_terminator": ground_track,
        "frame_vectors": vectors,
    }
