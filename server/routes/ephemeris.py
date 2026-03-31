"""Ephemeris computation routes."""

import numpy as np
from fastapi import APIRouter, Request

from leibniz.core.ephemeris import EphemerisService
from leibniz.types.requests.ephemeris import EphemerisRequest

from ..binary import binary_response
from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api", tags=["ephemeris"])


@router.post("/ephemeris")
@handle_error
@binary_response
def get_ephemeris(req: EphemerisRequest, request: Request):
    ephemeris = EphemerisService.get()

    epoch = req.epoch.value
    body_names = list(dict.fromkeys(
        s.strip().lower() for s in req.bodies if s.strip()
    ))

    raw = ephemeris.get_body_positions(
        body_names, epoch, req.t0_offset, req.tf_offset, req.n_samples,
    )

    body_ephem = {name: data["positions"] for name, data in raw["bodies"].items()}
    sample_times = list(raw.get("sample_times", []))

    # Compute SPICE-exact spin angles at the first sample time so the
    # frontend can anchor planet visual rotation to the authoritative source.
    first_et = sample_times[0] if sample_times else epoch
    body_rotations = ephemeris.compute_body_spin_angles(body_names, first_et)

    # Cache for reframe (only when no trajectory is active)
    if not state.has_trajectory:
        state.cache_result(body_ephem, sample_times=sample_times)

    # Convert position lists to numpy so the decorator can pack them as binary.
    bodies_out = {}
    for name, data in raw["bodies"].items():
        positions = data["positions"]
        if isinstance(positions, list) and len(positions) > 0:
            positions = np.array(positions, dtype=np.float64)
        bodies_out[name] = {"positions": positions}

    return {
        "sample_times": np.array(sample_times, dtype=np.float64) if sample_times else [],
        "bodies": bodies_out,
        "body_rotations": body_rotations,
    }
