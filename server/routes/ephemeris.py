"""Ephemeris computation routes."""

import logging

from fastapi import APIRouter

from leibniz.core.ephemeris import EphemerisService
from leibniz.types.requests.ephemeris import EphemerisRequest

from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api", tags=["ephemeris"])
logger = logging.getLogger(__name__)


@router.post("/ephemeris")
@handle_error
def get_ephemeris(req: EphemerisRequest):
    logger.info(
        "ephemeris request: bodies=%s epoch=%s t0=%s tf=%s n=%s gs=%s",
        req.bodies,
        req.epoch.model_dump(),
        req.t0_offset,
        req.tf_offset,
        req.n_samples,
        req.ground_stations,
    )
    ephemeris = EphemerisService.get()

    epoch_et = req.epoch.value
    body_names = list(dict.fromkeys(
        s.strip().lower() for s in req.bodies if s.strip()
    ))

    raw = ephemeris.get_body_positions(
        body_names, epoch_et, req.t0_offset, req.tf_offset, req.n_samples,
    )

    # Merge ground station positions if requested
    if req.ground_stations:
        gs_raw = ephemeris.get_ground_station_positions(
            req.ground_stations, epoch_et, req.t0_offset, req.tf_offset, req.n_samples,
        )
        for gs_name, gs_data in gs_raw["bodies"].items():
            raw["bodies"][gs_name] = gs_data

    body_ephem = {name: data["positions"] for name, data in raw["bodies"].items()}
    sample_times_et = list(raw.get("sample_times", []))

    # Cache for reframe - update ground stations if trajectory cached, else full cache
    if state.has_trajectory:
        state.update_ground_stations(req.ground_stations or [], sample_times_et or None)
    else:
        state.cache_result(body_ephem, sample_times_et=sample_times_et)

    return raw
