"""Coverage analysis routes: access windows, footprints, swath strips, and coverage grids."""

from fastapi import APIRouter, HTTPException, Request

from leibniz.api.coverage import CoverageAnalyzer
from leibniz.api.instruments.instrument import Instrument
from leibniz.catalog.groundstations import GROUND_STATION_CATALOG
from leibniz.types.requests.coverage import (
    AccessAnalysisRequest,
    AccessBatchRequest,
    CoverageAnalysisRequest,
    FootprintRequest,
    FootprintSeriesRequest,
    InstrumentSpec,
    SensorBatchRequest,
    SwathRequest,
)
from leibniz.types.models.coverage import (
    AccessResultItem,
    AccessBatchResponse,
    SensorBatchResponse,
    SensorCoverageResultItem,
)

from ..binary import binary_response
from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api/coverage", tags=["coverage"])


def _require_trajectory(snap, index=0):
    if not snap.trajectories:
        raise HTTPException(400, "No cached trajectory; run /api/simulate first.")
    if index >= len(snap.trajectories):
        raise HTTPException(400, f"Trajectory index {index} out of range (have {len(snap.trajectories)}).")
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
        reference_body=req.reference_body,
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

    analyzer = CoverageAnalyzer(body_radius_km=req.body_radius_km, reference_body=req.reference_body)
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


@router.post("/footprint-series")
@handle_error
@binary_response
def compute_footprint_series(req: FootprintSeriesRequest, request: Request):
    snap = _require_trajectory(state.snapshot())
    instrument = _instrument_from_spec(req.instrument)

    analyzer = CoverageAnalyzer(body_radius_km=req.body_radius_km, reference_body=req.reference_body)
    traj = snap.trajectories[0]

    result = analyzer.footprint_series(
        traj,
        instrument,
        body_ephemeris=snap.body_ephemeris,
        sample_times=snap.sample_times,
        stride=req.stride,
        n_boundary=req.n_boundary,
    )

    return result.model_dump()


@router.post("/swath")
@handle_error
@binary_response
def compute_swath(req: SwathRequest, request: Request):
    snap = _require_trajectory(state.snapshot())
    instrument = _instrument_from_spec(req.instrument)

    analyzer = CoverageAnalyzer(body_radius_km=req.body_radius_km, reference_body=req.reference_body)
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
@binary_response
def compute_coverage_grid(req: CoverageAnalysisRequest, request: Request):
    snap = _require_trajectory(state.snapshot())
    instrument = _instrument_from_spec(req.instrument)

    analyzer = CoverageAnalyzer(body_radius_km=req.body_radius_km, reference_body=req.reference_body)
    traj = snap.trajectories[0]

    result = analyzer.coverage_grid(
        traj,
        instrument,
        body_ephemeris=snap.body_ephemeris,
        sample_times=snap.sample_times,
        grid=req.grid,
    )

    return result.model_dump()


# ---------------------------------------------------------------------------
# Batch endpoints (array-first)
# ---------------------------------------------------------------------------


@router.post("/sensor-batch")
@handle_error
@binary_response
def sensor_batch(req: SensorBatchRequest, request: Request):
    """Batch sensor coverage for N spacecraft.

    Accepts an array of {trajectory_index, instrument} items.
    Returns parallel array of results (footprint_series + optional grid per item).
    """
    snap = state.snapshot()
    if not snap.trajectories:
        return SensorBatchResponse(results=[]).model_dump()

    n_traj = len(snap.trajectories)
    for item in req.items:
        if item.trajectory_index >= n_traj:
            raise HTTPException(
                400,
                f"trajectory_index {item.trajectory_index} out of range (have {n_traj})",
            )

    instruments = [_instrument_from_spec(item.instrument) for item in req.items]
    trajectory_indices = [item.trajectory_index for item in req.items]

    analyzer = CoverageAnalyzer(body_radius_km=req.body_radius_km, reference_body=req.reference_body)
    raw_results = analyzer.sensor_batch(
        trajectories=snap.trajectories,
        instruments=instruments,
        trajectory_indices=trajectory_indices,
        body_ephemeris=snap.body_ephemeris,
        sample_times=snap.sample_times,
        footprint_stride=req.footprint.stride,
        n_boundary=req.footprint.n_boundary,
        grid=req.grid,
    )

    results = []
    for i, r in enumerate(raw_results):
        if isinstance(r, dict) and "error" in r:
            results.append(SensorCoverageResultItem(
                trajectory_index=trajectory_indices[i],
                error=r["error"],
            ))
        else:
            results.append(SensorCoverageResultItem(
                trajectory_index=trajectory_indices[i],
                footprint_series=r.get("footprint_series") if isinstance(r, dict) else None,
                grid=r.get("grid") if isinstance(r, dict) else None,
            ))

    return SensorBatchResponse(results=results).model_dump()


@router.post("/access-batch")
@handle_error
def access_batch(req: AccessBatchRequest):
    """Batch ground station access for N spacecraft.

    Accepts trajectory_indices array + stations list.
    Returns parallel array of access windows per spacecraft.
    """
    snap = state.snapshot()
    if not snap.trajectories:
        return AccessBatchResponse(results=[]).model_dump()

    n_traj = len(snap.trajectories)
    for idx in req.trajectory_indices:
        if idx >= n_traj:
            raise HTTPException(400, f"trajectory_index {idx} out of range (have {n_traj})")

    stations = []
    for name in req.stations:
        key = name.strip().lower()
        if key not in GROUND_STATION_CATALOG:
            raise HTTPException(400, f"Unknown ground station: {name}")
        stations.append(GROUND_STATION_CATALOG[key])

    analyzer = CoverageAnalyzer(body_radius_km=req.body_radius_km, reference_body=req.reference_body)
    batch_results = analyzer.access_batch(
        trajectories=snap.trajectories,
        trajectory_indices=req.trajectory_indices,
        stations=stations,
        body_ephemeris=snap.body_ephemeris,
        sample_times=snap.sample_times,
        config=req.config,
    )

    results = [
        AccessResultItem(
            trajectory_index=idx,
            access_windows=[w.model_dump() for w in windows],
        )
        for idx, windows in zip(req.trajectory_indices, batch_results)
    ]

    return AccessBatchResponse(results=results).model_dump()
