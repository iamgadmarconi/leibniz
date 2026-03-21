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

    # Transform body ephemeris + every cached trajectory uniformly.
    # For LVLH with multiple spacecraft, non-reference trajectories receive
    # the reference spacecraft's states so the RSW basis is consistent.
    body_ephem = snap.body_ephemeris
    ground_track = None
    all_trajectory_states = []

    for i, traj in enumerate(snap.trajectories):
        # The native bundle is only valid for the trajectory it was built
        # with (trajectory 0).  Use it when the current trajectory IS
        # trajectory 0 AND is also the LVLH reference (or frame is not LVLH).
        use_bundle = (
            i == 0
            and snap.native_frame_bundle is not None
            and (frame_type != "lvlh" or ref_index == 0)
        )

        # For LVLH, non-reference trajectories need the reference s/c's
        # states to define the frame consistently.
        needs_ref = (
            frame_type == "lvlh"
            and i != ref_index
            and ref_traj is not None
        )

        result = _transform(
            snap.body_ephemeris, traj.states, frame_type, reference_body,
            sample_times, trajectory_times, frame_params,
            native_bundle=snap.native_frame_bundle if use_bundle else None,
            reference_states=ref_traj.states if needs_ref else None,
            reference_times=trajectory_times if needs_ref else None,
        )
        if i == ref_index:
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

    out = {
        "body_ephemeris": body_ephem,
        "trajectory_states_list": all_trajectory_states,
        "trajectory_times": ref_traj.times if ref_traj else None,
        "ground_track_terminator": ground_track,
        "frame_vectors": vectors,
        "lvlh_reference_index": ref_index if frame_type == "lvlh" else None,
    }
    return out
