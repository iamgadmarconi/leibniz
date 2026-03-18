from __future__ import annotations

import time
from functools import wraps
from pathlib import Path
from typing import Any, Callable, TypeVar

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles

from leibniz.api import Leibniz
from leibniz.astro.catalog import BODY_CATALOG
from leibniz.ephemeris import epoch_to_et, get_body_positions, load_kernels
from leibniz.errors import EphemerisUnavailableError
from leibniz.astro.asteroids import (
    ASTEROID_BODY_CATALOG,
    ASTEROID_RENDER_BODIES,
    asteroid_display_name,
)
from leibniz.astro.comets import (
    COMET_BODY_CATALOG,
    COMET_RENDER_BODIES,
    comet_display_name,
)
from leibniz.astro.ground_stations import (
    GROUND_STATION_CATALOG,
    get_ground_station_positions,
)
from leibniz.frames import (
    apply_frame,
    compute_frame_vectors,
    compute_ground_track_terminator,
)

from leibniz.types import (
    BodyInfo,
    GroundStationInfo,
    Cr3bpInitialConditionRequest,
    Cr3bpInitialConditionResponse,
    Cr3bpLibrationPointsRequest,
    Cr3bpLibrationPointsResponse,
    Cr3bpCenterManifoldRequest,
    Cr3bpCenterManifoldResponse,
    Cr3bpCenterManifoldMapRequest,
    Cr3bpCenterManifoldMapResponse,
    Cr3bpCenterManifoldMapLiftPointRequest,
    Cr3bpCenterManifoldMapLiftPointResponse,
    Cr3bpHeteroclinicConnectionsRequest,
    Cr3bpHeteroclinicConnectionsResponse,
    Cr3bpManifoldRequest,
    Cr3bpManifoldResponse,
    Cr3bpOrbitFamilyRequest,
    Cr3bpOrbitFamilyResponse,
    Diagnostics,
    EphemerisRequest,
    FlybyRequest,
    FlybyResponse,
    LambertPorkchopRequest,
    LambertPorkchopResponse,
    LambertTransferRequest,
    LambertTransferResponse,
    ListRecipesRequest,
    ListRecipesResponse,
    MGAEnumerateRequest,
    MGAEnumerateResponse,
    MGADSMOptimizeRequest,
    MGADSMOptimizeResponse,
    MGAPropagateRequest,
    MGAPropagateResponse,
    ModelSchema,
    NBodyDynamics,
    ObjectivePlanRequest,
    ObjectivePlanResponse,
    PlannedBurnSchema,
    RecipeInfoSchema,
    ReframeRequest,
    SimulationRequest,
    SimulationResponse,
    StepResultSchema,
    TisserandRequest,
    TisserandResponse,
    ValidateRequest,
    ValidateResponse,
)
from .state import SimulationState

app = FastAPI(
    title="Leibniz Astrodynamics Toolkit",
    version="0.1.0",
    description="API-first astrodynamics simulation toolkit powered by native Rust integrators.",
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)

lz = Leibniz()
state = SimulationState()

T = TypeVar("T")


def _safe_compute_ground_track_terminator(
    body_ephemeris: dict[str, list[list[float]]] | None,
    reference_body: str,
    frame_type: str,
    n_times: int,
    frame_params: dict | None = None,
):
    try:
        return compute_ground_track_terminator(
            body_ephemeris,
            reference_body,
            frame_type,
            n_times,
            frame_params=frame_params,
        )
    except ValueError as exc:
        if "does not support ground-track computation" in str(exc):
            return None
        raise


def _cr3bp_handler(fn: Callable[..., T]) -> Callable[..., T]:
    """Shared error handler for CR3BP endpoints."""
    @wraps(fn)
    def wrapper(*args: Any, **kwargs: Any) -> T:
        try:
            return fn(*args, **kwargs)
        except ImportError as exc:
            raise HTTPException(503, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(422, detail=str(exc)) from exc
        except Exception as exc:
            raise HTTPException(422, detail=str(exc)) from exc
    return wrapper


# ---------------------------------------------------------------------------
# Models
# ---------------------------------------------------------------------------

@app.get("/api/models", response_model=list[ModelSchema])
def get_models():
    return lz._native.list_models()


# ---------------------------------------------------------------------------
# Simulation
# ---------------------------------------------------------------------------

@app.post("/api/simulate", response_model=SimulationResponse)
def simulate(req: SimulationRequest):
    from leibniz.dynamics import simulate_request, is_cr3bp_builtin
    t0 = time.perf_counter()
    try:
        sim = simulate_request(req)
    except (ValueError, Exception) as exc:
        raise HTTPException(422, detail=str(exc)) from exc

    wall_ms = (time.perf_counter() - t0) * 1000.0

    terminator = None
    if sim.body_ephemeris is not None:
        epoch_et = None
        if not is_cr3bp_builtin(req):
            if isinstance(req.dynamics, NBodyDynamics):
                epoch_et = epoch_to_et(req.dynamics.epoch)
            elif req.epoch:
                epoch_et = epoch_to_et(req.epoch)
        sample_times_et = (
            [epoch_et + t for t in sim.times]
            if epoch_et is not None
            else list(sim.times)
        )
        terminator = _safe_compute_ground_track_terminator(
            sim.body_ephemeris, req.central_body, "sun_inertial", len(sim.times),
        )
        state.cache_result(
            sim.body_ephemeris, sim.states, sim.times,
            sample_times_et=sample_times_et, trajectory_times_et=sample_times_et,
        )

    return SimulationResponse(
        times=sim.times,
        states=sim.states,
        derivatives=sim.derivatives,
        diagnostics=Diagnostics(
            accepted_steps=sim.accepted_steps,
            rejected_steps=sim.rejected_steps,
            wall_time_ms=round(wall_ms, 3),
        ),
        body_ephemeris=sim.body_ephemeris,
        ground_track_terminator=terminator,
        acceleration_diagnostics=sim.acceleration_diagnostics,
        resolved_maneuver_epochs=getattr(sim, "resolved_maneuver_epochs", None),
    )


# ---------------------------------------------------------------------------
# CR3BP — delegates to internal service via Pydantic-typed requests
# ---------------------------------------------------------------------------

@app.post("/api/cr3bp/initial-conditions", response_model=Cr3bpInitialConditionResponse)
@_cr3bp_handler
def cr3bp_initial_conditions(req: Cr3bpInitialConditionRequest):
    from leibniz.dynamics import generate_cr3bp_initial_condition
    return generate_cr3bp_initial_condition(req)


@app.post("/api/cr3bp/libration-points", response_model=Cr3bpLibrationPointsResponse)
@_cr3bp_handler
def cr3bp_libration_points(req: Cr3bpLibrationPointsRequest):
    from leibniz.dynamics import generate_cr3bp_libration_points
    return generate_cr3bp_libration_points(req)


@app.post("/api/cr3bp/orbit-family", response_model=Cr3bpOrbitFamilyResponse)
@_cr3bp_handler
def cr3bp_orbit_family(req: Cr3bpOrbitFamilyRequest):
    from leibniz.dynamics import generate_cr3bp_orbit_family
    return generate_cr3bp_orbit_family(req)


@app.post("/api/cr3bp/manifold", response_model=Cr3bpManifoldResponse)
@_cr3bp_handler
def cr3bp_manifold(req: Cr3bpManifoldRequest):
    from leibniz.dynamics import generate_cr3bp_manifold
    return generate_cr3bp_manifold(req)


@app.post("/api/cr3bp/center-manifold", response_model=Cr3bpCenterManifoldResponse)
@_cr3bp_handler
def cr3bp_center_manifold(req: Cr3bpCenterManifoldRequest):
    from leibniz.dynamics import generate_cr3bp_center_manifold
    return generate_cr3bp_center_manifold(req)


@app.post("/api/cr3bp/heteroclinic-connections", response_model=Cr3bpHeteroclinicConnectionsResponse)
@_cr3bp_handler
def cr3bp_heteroclinic_connections(req: Cr3bpHeteroclinicConnectionsRequest):
    from leibniz.dynamics import generate_cr3bp_heteroclinic_connections
    return generate_cr3bp_heteroclinic_connections(req)


@app.post("/api/cr3bp/center-manifold-map", response_model=Cr3bpCenterManifoldMapResponse)
@_cr3bp_handler
def cr3bp_center_manifold_map(req: Cr3bpCenterManifoldMapRequest):
    from leibniz.dynamics import generate_cr3bp_center_manifold_map
    return generate_cr3bp_center_manifold_map(req)


@app.post("/api/cr3bp/center-manifold-map/lift-point", response_model=Cr3bpCenterManifoldMapLiftPointResponse)
@_cr3bp_handler
def cr3bp_center_manifold_map_lift_point(req: Cr3bpCenterManifoldMapLiftPointRequest):
    from leibniz.dynamics import lift_cr3bp_center_manifold_map_point
    return lift_cr3bp_center_manifold_map_point(req)


# ---------------------------------------------------------------------------
# Bodies / Ground Stations
# ---------------------------------------------------------------------------

@app.get("/api/bodies", response_model=list[BodyInfo])
def get_bodies():
    result = [
        BodyInfo(
            id=name, spice_id=entry.spice_id, mu=entry.mu,
            radius_km=entry.radius_km, color=entry.color,
        )
        for name, entry in BODY_CATALOG.items()
    ]
    for body_id, entry in ASTEROID_BODY_CATALOG.items():
        num = int(body_id.replace("ast_", "")) if body_id.startswith("ast_") else 0
        result.append(BodyInfo(
            id=body_id, spice_id=entry.spice_id, mu=entry.mu,
            radius_km=entry.radius_km, color=entry.color, name=asteroid_display_name(num),
        ))
    for body_id, entry in COMET_BODY_CATALOG.items():
        key = body_id.replace("comet_", "") if body_id.startswith("comet_") else body_id
        result.append(BodyInfo(
            id=body_id, spice_id=entry.spice_id, mu=entry.mu,
            radius_km=entry.radius_km, color=entry.color, name=comet_display_name(key),
        ))
    return result


@app.get("/api/ground-stations", response_model=list[GroundStationInfo])
def get_ground_stations():
    return [
        GroundStationInfo(
            id=gs_id, name=gs.name, code=gs.code, spice_id=gs.spice_id,
            complex=gs.complex, network=gs.network, lat_deg=gs.lat_deg, lon_deg=gs.lon_deg,
        )
        for gs_id, gs in GROUND_STATION_CATALOG.items()
    ]


# ---------------------------------------------------------------------------
# Ephemeris
# ---------------------------------------------------------------------------

@app.post("/api/ephemeris")
def get_ephemeris(req: EphemerisRequest):
    try:
        load_kernels()
    except FileNotFoundError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    epoch_et = epoch_to_et(req.epoch)
    body_names = list(dict.fromkeys(str(name).strip().lower() for name in req.bodies if str(name).strip()))
    if req.render_asteroids:
        body_names.extend(ASTEROID_RENDER_BODIES)
        body_names = list(dict.fromkeys(body_names))
    if req.render_comets:
        body_names.extend(COMET_RENDER_BODIES)
        body_names = list(dict.fromkeys(body_names))
    try:
        raw = get_body_positions(body_names, epoch_et, req.t0_offset, req.tf_offset, req.n_samples)
    except EphemerisUnavailableError as exc:
        raise HTTPException(400, detail=str(exc)) from exc

    if req.ground_stations:
        try:
            gs_raw = get_ground_station_positions(
                req.ground_stations, epoch_et, req.t0_offset, req.tf_offset, req.n_samples,
            )
            for gs_name, gs_data in gs_raw["bodies"].items():
                raw["bodies"][gs_name] = gs_data
        except Exception as exc:
            raise HTTPException(400, detail=f"Ground station error: {exc}") from exc

    body_ephem = {name: data["positions"] for name, data in raw["bodies"].items()}

    if state.has_trajectory:
        state.update_ground_stations(req.ground_stations or [], state.sample_times_et)
    else:
        state.cache_result(body_ephem, sample_times_et=list(raw.get("sample_times", [])))

    return raw


# ---------------------------------------------------------------------------
# Transfers — use Leibniz API where simple, internal services for caching
# ---------------------------------------------------------------------------

@app.post("/api/transfers/lambert", response_model=LambertTransferResponse)
def lambert_transfer(req: LambertTransferRequest):
    try:
        result = lz.transfers.lambert(
            req.departure_body, req.arrival_body,
            req.departure_epoch, req.arrival_epoch,
            central_body=req.central_body,
            prograde=req.prograde, path=req.path, branch=req.branch,
            revolutions=req.revolutions, n_samples=req.n_samples,
        )
    except (ImportError, FileNotFoundError) as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except (ValueError, Exception) as exc:
        raise HTTPException(422, detail=str(exc)) from exc

    raw = result.to_dict()
    departure_et = epoch_to_et(req.departure_epoch)
    trajectory_times = list(raw.get("times", []))
    trajectory_times_et = [departure_et + t for t in trajectory_times]
    state.cache_result(
        raw["body_ephemeris"], raw.get("states"), trajectory_times,
        sample_times_et=trajectory_times_et, trajectory_times_et=trajectory_times_et,
    )
    return raw


@app.post("/api/transfers/lambert/porkchop", response_model=LambertPorkchopResponse)
def lambert_porkchop(req: LambertPorkchopRequest):
    try:
        result = lz.transfers.porkchop(
            req.departure_body, req.arrival_body,
            req.departure_epoch, req.arrival_epoch,
            central_body=req.central_body,
            departure_window_days=req.departure_window_days,
            arrival_window_days=req.arrival_window_days,
            grid_size=req.grid_size,
            prograde=req.prograde, path=req.path, branch=req.branch,
            revolutions=req.revolutions,
        )
        return result.to_dict()
    except (ImportError, FileNotFoundError) as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except (ValueError, Exception) as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/transfers/tisserand", response_model=TisserandResponse)
def tisserand_graph(req: TisserandRequest):
    try:
        result = lz.transfers.tisserand(
            req.bodies,
            v_inf_range=(req.v_inf_min, req.v_inf_max),
            n_contours=req.n_contours,
            n_points=req.n_points,
        )
        return result.to_dict()
    except (ValueError, Exception) as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/transfers/flyby", response_model=FlybyResponse)
def flyby_compute(req: FlybyRequest):
    try:
        result = lz.transfers.flyby(
            req.body,
            req.v_inf_in,
            periapsis_radius=req.periapsis_radius,
            beta=req.beta,
        )
        return result.to_dict()
    except (ValueError, Exception) as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/transfers/mga/enumerate", response_model=MGAEnumerateResponse)
def mga_enumerate(req: MGAEnumerateRequest):
    try:
        result = lz.mga.enumerate(
            req.departure_body,
            req.arrival_body,
            flyby_candidates=req.flyby_candidates,
            max_flybys=req.max_flybys,
            allow_resonant=req.allow_resonant,
        )
        return result.to_dict()
    except (ValueError, Exception) as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/transfers/mgadsm/optimize", response_model=MGADSMOptimizeResponse)
def mgadsm_optimize(req: MGADSMOptimizeRequest):
    from leibniz.transfers import optimize_mgadsm_sequence
    try:
        return optimize_mgadsm_sequence(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(500, detail=str(exc)) from exc


@app.post("/api/transfers/mga/optimize", response_model=MGADSMOptimizeResponse)
def mga_optimize(req: MGADSMOptimizeRequest):
    from leibniz.transfers import optimize_mgadsm_sequence
    try:
        return optimize_mgadsm_sequence(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(500, detail=str(exc)) from exc


@app.post("/api/transfers/mga/propagate", response_model=MGAPropagateResponse)
def mga_propagate(req: MGAPropagateRequest):
    from leibniz.transfers import propagate_mga_solution
    try:
        result = propagate_mga_solution(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(500, detail=str(exc)) from exc

    launch_et = float(req.launch_epoch_et)
    trajectory_times = result.get("times", [])
    trajectory_times_et = [launch_et + t for t in trajectory_times]
    state.cache_result(
        result["body_ephemeris"], result.get("states"), trajectory_times,
        sample_times_et=trajectory_times_et, trajectory_times_et=trajectory_times_et,
    )
    return result


# ---------------------------------------------------------------------------
# Reframe / Validate — uses snapshot for thread safety
# ---------------------------------------------------------------------------

@app.post("/api/reframe")
def reframe(req: ReframeRequest):
    snap = state.snapshot()
    if snap.body_ephemeris is None:
        raise HTTPException(400, "no cached result to reframe; run a simulation or load ephemeris first")

    try:
        result = apply_frame(
            snap.body_ephemeris,
            snap.trajectory_states,
            req.frame_type,
            req.reference_body,
            sample_times_et=snap.sample_times_et,
            trajectory_times_et=snap.trajectory_times_et,
            frame_params=req.frame_params,
            native_bundle=snap.native_frame_bundle,
        )
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc

    terminator = result.get("ground_track_terminator")
    if terminator is None:
        terminator = _safe_compute_ground_track_terminator(
            result["body_ephemeris"],
            req.reference_body,
            req.frame_type,
            len(snap.trajectory_times) if snap.trajectory_times else 0,
            frame_params=req.frame_params,
        )

    vectors = None
    try:
        raw = compute_frame_vectors(
            snap.body_ephemeris,
            req.frame_type,
            req.reference_body,
            trajectory_states=snap.trajectory_states,
            sample_times_et=snap.sample_times_et,
            trajectory_times_et=snap.trajectory_times_et,
            frame_params=req.frame_params,
        )
        def to_list(arr):
            if arr is None:
                return None
            return arr.tolist() if hasattr(arr, "tolist") else arr

        vectors = {
            "frame_type": raw["frame_type"],
            "frame_xyz": to_list(raw.get("frame_xyz")),
            "lvlh": to_list(raw.get("lvlh")),
        }
    except Exception:
        vectors = None

    return {
        "body_ephemeris": result["body_ephemeris"],
        "trajectory_states": result["trajectory_states"],
        "trajectory_times": snap.trajectory_times,
        "ground_track_terminator": terminator,
        "frame_vectors": vectors,
    }


@app.post("/api/validate", response_model=ValidateResponse)
def validate_equations(req: ValidateRequest):
    try:
        lz._native.validate_equations(req.equations, req.constants)
        return ValidateResponse(valid=True)
    except Exception as exc:
        return ValidateResponse(valid=False, error=str(exc))


# ---------------------------------------------------------------------------
# Objective-based maneuver planning
# ---------------------------------------------------------------------------

@app.post("/api/objective/plan")
def objective_plan(req: ObjectivePlanRequest) -> ObjectivePlanResponse:
    """Plan a maneuver to achieve a declared objective."""
    try:
        from leibniz.objectives.service import plan_objective
        result = plan_objective(req)
        return ObjectivePlanResponse(
            burns=[
                PlannedBurnSchema(epoch=b["epoch"], delta_v=b["delta_v"], magnitude=b["magnitude"])
                for b in result.get("burns", [])
            ],
            total_delta_v=result.get("total_delta_v", 0.0),
            converged=result.get("converged", False),
            recipe_used=result.get("recipe_used", ""),
            steps=[
                StepResultSchema(label=s["label"], delta_v=s["delta_v"], n_burns=s["n_burns"])
                for s in result.get("steps", [])
            ],
        )
    except Exception as exc:
        raise HTTPException(500, detail=str(exc)) from exc


@app.post("/api/objective/recipes")
def objective_recipes(req: ListRecipesRequest) -> ListRecipesResponse:
    """List available recipes for an objective and context."""
    try:
        from leibniz.objectives.service import list_recipes
        recipes = list_recipes(req)
        return ListRecipesResponse(
            recipes=[
                RecipeInfoSchema(name=r["name"], description=r["description"], score=r["score"])
                for r in recipes
            ]
        )
    except Exception as exc:
        raise HTTPException(500, detail=str(exc)) from exc


# ---------------------------------------------------------------------------
# Static files
# ---------------------------------------------------------------------------

WEB_DIR = Path(__file__).resolve().parent.parent / "web"
if WEB_DIR.is_dir():
    app.mount("/", StaticFiles(directory=str(WEB_DIR), html=True), name="web")
