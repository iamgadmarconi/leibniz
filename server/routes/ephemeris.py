"""Ephemeris computation routes."""

from fastapi import APIRouter

from leibniz.core.ephemeris import EphemerisService
from leibniz.types.requests.ephemeris import EphemerisRequest

from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api", tags=["ephemeris"])


@router.post("/ephemeris")
@handle_error
def get_ephemeris(req: EphemerisRequest):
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

    # Cache for reframe (only when no trajectory is active)
    if not state.has_trajectory:
        state.cache_result(body_ephem, sample_times=sample_times)

    return raw
