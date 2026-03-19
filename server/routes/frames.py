"""Frame transformation routes."""

import logging

import numpy as np
from fastapi import APIRouter, HTTPException

import leibniz._native as _native
from leibniz.api.frames import _unpack_frame_ephemeris
from leibniz.types.requests.reframe import ReframeRequest

from ..deps import state
from ..errors import handle_error

logger = logging.getLogger(__name__)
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

    # -- Diagnostic logging --------------------------------------------------
    def _r(s):
        return (s[0]**2 + s[1]**2 + s[2]**2) ** 0.5

    logger.info(
        "reframe: frame=%s ref=%s bundle=%s",
        req.frame_type.value, req.reference_body,
        snap.native_frame_bundle is not None,
    )
    # Cached (input) trajectory
    if snap.trajectory and snap.trajectory.states:
        s0 = snap.trajectory.states[0]
        logger.info("  input  traj[0]: r=%.1f km  state=%s", _r(s0), [round(x, 2) for x in s0[:6]])
    # Reframed (output) trajectory
    if trajectory_states is not None and len(trajectory_states) > 0:
        s0 = trajectory_states[0].tolist() if hasattr(trajectory_states[0], 'tolist') else list(trajectory_states[0])
        logger.info("  output traj[0]: r=%.1f km  state=%s", _r(s0), [round(x, 2) for x in s0[:6]])
    # Reference body position (input vs output)
    ref = req.reference_body
    if snap.body_ephemeris and ref in snap.body_ephemeris:
        p = snap.body_ephemeris[ref][0]
        logger.info("  input  %s[0]:  r=%.1f km  pos=%s", ref, _r(p), [round(x, 1) for x in p])
    if body_ephem and ref in body_ephem:
        p = body_ephem[ref][0]
        logger.info("  output %s[0]:  r=%.1f km  pos=%s", ref, _r(p), [round(x, 1) for x in p])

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
