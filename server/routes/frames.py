"""Frame transformation routes."""

import numpy as np
from fastapi import APIRouter, HTTPException, Request

import leibniz._native as _native
from leibniz.types.requests.reframe import ReframeRequest

from ..binary import binary_response
from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api", tags=["frames"])


@router.post("/reframe")
@handle_error
@binary_response
def reframe(req: ReframeRequest, request: Request):
    snap = state.snapshot()
    if snap.body_ephemeris is None:
        raise HTTPException(400, "No cached result to reframe; run a simulation or load ephemeris first.")

    raw_batch, vectors, reframed_diagnostics, ref_traj, ref_index, frame_type = \
        _reframe(req, snap)

    body_names = raw_batch.get("body_names", [])
    body_ephem_arr = raw_batch.get("body_ephemeris")    # numpy (n_bodies, n_samples, 3)
    traj_states_list = raw_batch.get("trajectory_states_list", [])

    # Build body_ephemeris as a dict of numpy arrays keyed by name.
    # The decorator extracts these for binary or converts via .tolist() for JSON.
    body_ephemeris = {}
    if body_ephem_arr is not None and hasattr(body_ephem_arr, "__len__") and len(body_names) > 0:
        for i, name in enumerate(body_names):
            body_ephemeris[name] = body_ephem_arr[i]    # numpy (n_samples, 3)

    return {
        "body_ephemeris": body_ephemeris,
        "trajectory_states_list": list(traj_states_list) if traj_states_list is not None else [],
        "trajectory_times": ref_traj.times if ref_traj else None,
        "frame_vectors": vectors,
        "lvlh_reference_index": ref_index if frame_type == "lvlh" else None,
        "reframed_diagnostics": reframed_diagnostics,
        "wall_time_ms": raw_batch.get("wall_time_ms"),
    }


# ---------------------------------------------------------------------------
# Shared reframe logic
# ---------------------------------------------------------------------------

def _reframe(req, snap):
    """Run the frame transform and return raw native results + metadata."""
    sample_times = np.asarray(snap.sample_times, dtype=np.float64)
    trajectory_times = (
        np.asarray(snap.trajectory_times, dtype=np.float64)
        if snap.trajectory_times is not None
        else sample_times
    )
    frame_type = req.frame_type.value
    reference_body = req.reference_body
    frame_params = req.frame_params or {}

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
        all_states = [traj.states for traj in snap.trajectories]
        all_times = [trajectory_times for _ in snap.trajectories]
        raw_batch = _native.batch_transform_frame_bundle(
            snap.body_ephemeris,
            all_states,
            frame_type,
            reference_body,
            sample_times,
            all_times,
            frame_params=frame_params or None,
            reference_index=ref_index,
        )
    elif snap.native_frame_bundle is not None:
        raw_batch = snap.native_frame_bundle.transform(
            frame_type, reference_body, frame_params,
        )
    else:
        raw_batch = _native.transform_frame_bundle(
            snap.body_ephemeris, None, frame_type, reference_body,
            sample_times=sample_times,
            trajectory_times=trajectory_times,
            frame_params=frame_params,
        )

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

    return raw_batch, vectors, reframed_diagnostics, ref_traj, ref_index, frame_type
