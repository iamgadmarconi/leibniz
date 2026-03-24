"""Ground track routes."""

import numpy as np
from fastapi import APIRouter, HTTPException, Request

import leibniz._native as _native
from leibniz.types.requests.groundtrack import GroundTrackRequest

from ..binary import binary_response
from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api", tags=["groundtrack"])


@router.post("/ground-tracks")
@handle_error
@binary_response
def ground_tracks(req: GroundTrackRequest, request: Request):
    snap = state.snapshot()
    if snap.body_ephemeris is None:
        raise HTTPException(400, "No cached result; run a simulation or load ephemeris first.")

    sample_times = np.asarray(snap.sample_times, dtype=np.float64)
    trajectory_times = np.asarray(snap.trajectory_times, dtype=np.float64)

    if snap.trajectories:
        all_states = [traj.states for traj in snap.trajectories]
        all_times = [trajectory_times for _ in snap.trajectories]
    else:
        all_states = []
        all_times = []

    result = _native.compute_ground_tracks(
        snap.body_ephemeris,
        req.reference_body,
        all_states,
        sample_times,
        all_times,
    )

    return {"ground_tracks": result.get("ground_tracks", [])}
