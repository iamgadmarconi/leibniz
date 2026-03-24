"""Terminator (day/night boundary) routes."""

import numpy as np
from fastapi import APIRouter, HTTPException, Request

import leibniz._native as _native
from leibniz.types.requests.terminator import TerminatorRequest

from ..binary import binary_response
from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api", tags=["terminator"])


@router.post("/terminator")
@handle_error
@binary_response
def terminator(req: TerminatorRequest, request: Request):
    snap = state.snapshot()
    if snap.body_ephemeris is None:
        raise HTTPException(400, "No cached result; run a simulation or load ephemeris first.")

    sample_times = np.asarray(snap.sample_times, dtype=np.float64)

    result = _native.compute_terminator(
        snap.body_ephemeris,
        req.reference_body,
        sample_times,
        req.n_curve_points,
    )

    return {"terminator": result}
