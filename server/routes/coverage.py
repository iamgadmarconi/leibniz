"""Coverage analysis routes: access windows, footprints, swath strips, and coverage grids."""

from fastapi import APIRouter, HTTPException

from leibniz.api.coverage import CoverageAnalyzer
from leibniz.api.instruments.instrument import Instrument
from leibniz.catalog.groundstations import GROUND_STATION_CATALOG
from leibniz.types.requests.coverage import (
    AccessAnalysisRequest,
    CoverageAnalysisRequest,
    FootprintRequest,
    InstrumentSpec,
    SwathRequest,
)

from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api/coverage", tags=["coverage"])


def _require_trajectory(snap):
    if not snap.trajectories:
        raise HTTPException(400, "No cached trajectory; run /api/simulate first.")
    return snap


def _instrument_from_spec(spec: InstrumentSpec) -> Instrument:
    return Instrument(
        name="request_instrument",
        fov_type=spec.fov_type,
        half_angle_deg=spec.half_angle_deg,
        cross_track_deg=spec.cross_track_deg,
        along_track_deg=spec.along_track_deg,
        pointing=spec.pointing,
        roll_deg=spec.roll_deg,
        pitch_deg=spec.pitch_deg,
    )


@router.post("/access-windows")
@handle_error
def compute_access_windows(req: AccessAnalysisRequest):
    snap = _require_trajectory(state.snapshot())

    stations = []
    for name in req.stations:
        key = name.strip().lower()
        if key not in GROUND_STATION_CATALOG:
            raise HTTPException(400, f"Unknown ground station: {name}")
        stations.append(GROUND_STATION_CATALOG[key])

    analyzer = CoverageAnalyzer(
        body_radius_km=req.body_radius_km,
    )

    traj = snap.trajectories[0]
    windows = analyzer.access_windows(
        traj,
        stations,
        body_ephemeris=snap.body_ephemeris,
        sample_times=snap.sample_times,
        config=req.config,
    )

    return {"access_windows": [w.model_dump() for w in windows]}


@router.post("/footprint")
@handle_error
def compute_footprint(req: FootprintRequest):
    snap = _require_trajectory(state.snapshot())
    instrument = _instrument_from_spec(req.instrument)

    analyzer = CoverageAnalyzer(body_radius_km=req.body_radius_km)
    traj = snap.trajectories[0]

    result = analyzer.footprint(
        traj,
        instrument,
        req.index,
        body_ephemeris=snap.body_ephemeris,
        sample_times=snap.sample_times,
    )

    if result is None:
        return {"footprint": None}
    return {"footprint": result.model_dump()}


@router.post("/swath")
@handle_error
def compute_swath(req: SwathRequest):
    snap = _require_trajectory(state.snapshot())
    instrument = _instrument_from_spec(req.instrument)

    analyzer = CoverageAnalyzer(body_radius_km=req.body_radius_km)
    traj = snap.trajectories[0]

    result = analyzer.swath(
        traj,
        instrument,
        body_ephemeris=snap.body_ephemeris,
        sample_times=snap.sample_times,
    )

    return result.model_dump()


@router.post("/grid")
@handle_error
def compute_coverage_grid(req: CoverageAnalysisRequest):
    snap = _require_trajectory(state.snapshot())
    instrument = _instrument_from_spec(req.instrument)

    analyzer = CoverageAnalyzer(body_radius_km=req.body_radius_km)
    traj = snap.trajectories[0]

    result = analyzer.coverage_grid(
        traj,
        instrument,
        body_ephemeris=snap.body_ephemeris,
        sample_times=snap.sample_times,
        grid=req.grid,
    )

    return result.model_dump()
