from __future__ import annotations

import time
from pathlib import Path

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles

from leibniz.astro import (
    BODY_CATALOG,
    EphemerisUnavailableError,
    epoch_to_et,
    get_body_positions,
    load_kernels,
)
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
from leibniz.dynamics import (
    generate_cr3bp_initial_condition,
    generate_cr3bp_libration_points,
    generate_cr3bp_heteroclinic_connections,
    generate_cr3bp_center_manifold,
    generate_cr3bp_center_manifold_map,
    lift_cr3bp_center_manifold_map_point,
    generate_cr3bp_manifold,
    generate_cr3bp_orbit_family,
    is_cr3bp_builtin,
    list_models as list_dynamics_models,
    simulate_request,
    validate_equations as validate_dynamics_equations,
)
from leibniz.frames import (
    apply_frame,
    compute_frame_vectors,
    compute_ground_track_terminator,
    create_native_frame_bundle,
)
from leibniz.transfers import (
    solve_lambert_porkchop,
    solve_lambert_transfer,
    compute_flyby,
    compute_tisserand_graph,
    enumerate_mgadsm_sequences,
    optimize_mga_sequence,
    optimize_mgadsm_sequence,
    propagate_mga_solution,
)

from .schemas import (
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
    MGAEnumerateRequest,
    MGAEnumerateResponse,
    MGADSMOptimizeRequest,
    MGADSMOptimizeResponse,
    MGAPropagateRequest,
    MGAPropagateResponse,
    ModelSchema,
    NBodyDynamics,
    ReframeRequest,
    SimulationRequest,
    SimulationResponse,
    TisserandRequest,
    TisserandResponse,
    ValidateRequest,
    ValidateResponse,
)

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

_last_result: dict | None = None


def _cache_result(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None = None,
    trajectory_times: list[float] | None = None,
    sample_times_et: list[float] | None = None,
    trajectory_times_et: list[float] | None = None,
) -> None:
    global _last_result
    if not trajectory_states:
        trajectory_states = None
        trajectory_times = None
        trajectory_times_et = None

    native_frame_bundle = None
    try:
        native_frame_bundle = create_native_frame_bundle(
            body_ephemeris,
            trajectory_states,
            sample_times_et=sample_times_et,
            trajectory_times_et=trajectory_times_et,
        )
    except Exception:
        native_frame_bundle = None

    _last_result = {
        "body_ephemeris": body_ephemeris,
        "trajectory_states": trajectory_states,
        "trajectory_times": trajectory_times,
        "sample_times_et": sample_times_et,
        "trajectory_times_et": trajectory_times_et,
        "native_frame_bundle": native_frame_bundle,
    }


def _update_cached_ground_stations(
    station_names: list[str],
    sample_times_et: list[float] | None,
) -> None:
    """Add or remove ground-station entries in the cached simulation result.

    This keeps trajectory states, times, and the rest of the cache intact so
    that a subsequent ``/api/reframe`` includes the correct station set.
    """
    global _last_result
    if _last_result is None:
        return

    cached_ephem = dict(_last_result["body_ephemeris"])

    # Remove any existing ground-station entries.
    gs_keys = [k for k in cached_ephem if k.startswith("gs_")]
    for k in gs_keys:
        del cached_ephem[k]

    # Add requested stations at the simulation's sample times.
    if station_names and sample_times_et:
        try:
            gs_raw = get_ground_station_positions(
                station_names, 0.0, 0.0, 0.0, 0,
                sample_times_et=sample_times_et,
            )
            for gs_name, gs_data in gs_raw["bodies"].items():
                cached_ephem[gs_name] = gs_data["positions"]
        except Exception:
            pass  # Non-critical — reframe will simply omit stations.

    # Rebuild the native frame bundle with the updated body list.
    native_frame_bundle = None
    try:
        native_frame_bundle = create_native_frame_bundle(
            cached_ephem,
            _last_result["trajectory_states"],
            sample_times_et=_last_result.get("sample_times_et"),
            trajectory_times_et=_last_result.get("trajectory_times_et"),
        )
    except Exception:
        native_frame_bundle = None

    _last_result = {
        **_last_result,
        "body_ephemeris": cached_ephem,
        "native_frame_bundle": native_frame_bundle,
    }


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


@app.get("/api/models", response_model=list[ModelSchema])
def get_models():
    return list_dynamics_models()


@app.post("/api/simulate", response_model=SimulationResponse)
def simulate(req: SimulationRequest):
    t0 = time.perf_counter()
    try:
        sim = simulate_request(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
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
            sim.body_ephemeris,
            req.central_body,
            "sun_inertial",
            len(sim.times),
        )
        _cache_result(
            sim.body_ephemeris,
            sim.states,
            sim.times,
            sample_times_et=sample_times_et,
            trajectory_times_et=sample_times_et,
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


@app.post("/api/cr3bp/initial-conditions", response_model=Cr3bpInitialConditionResponse)
def cr3bp_initial_conditions(req: Cr3bpInitialConditionRequest):
    try:
        return generate_cr3bp_initial_condition(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/cr3bp/libration-points", response_model=Cr3bpLibrationPointsResponse)
def cr3bp_libration_points(req: Cr3bpLibrationPointsRequest):
    try:
        return generate_cr3bp_libration_points(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/cr3bp/orbit-family", response_model=Cr3bpOrbitFamilyResponse)
def cr3bp_orbit_family(req: Cr3bpOrbitFamilyRequest):
    try:
        return generate_cr3bp_orbit_family(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/cr3bp/manifold", response_model=Cr3bpManifoldResponse)
def cr3bp_manifold(req: Cr3bpManifoldRequest):
    try:
        return generate_cr3bp_manifold(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/cr3bp/center-manifold", response_model=Cr3bpCenterManifoldResponse)
def cr3bp_center_manifold(req: Cr3bpCenterManifoldRequest):
    try:
        return generate_cr3bp_center_manifold(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post(
    "/api/cr3bp/heteroclinic-connections",
    response_model=Cr3bpHeteroclinicConnectionsResponse,
)
def cr3bp_heteroclinic_connections(req: Cr3bpHeteroclinicConnectionsRequest):
    try:
        return generate_cr3bp_heteroclinic_connections(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/cr3bp/center-manifold-map", response_model=Cr3bpCenterManifoldMapResponse)
def cr3bp_center_manifold_map(req: Cr3bpCenterManifoldMapRequest):
    try:
        return generate_cr3bp_center_manifold_map(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post(
    "/api/cr3bp/center-manifold-map/lift-point",
    response_model=Cr3bpCenterManifoldMapLiftPointResponse,
)
def cr3bp_center_manifold_map_lift_point(req: Cr3bpCenterManifoldMapLiftPointRequest):
    try:
        return lift_cr3bp_center_manifold_map_point(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.get("/api/bodies", response_model=list[BodyInfo])
def get_bodies():
    result = [
        BodyInfo(
            id=name,
            spice_id=entry.spice_id,
            mu=entry.mu,
            radius_km=entry.radius_km,
            color=entry.color,
        )
        for name, entry in BODY_CATALOG.items()
    ]
    for body_id, entry in ASTEROID_BODY_CATALOG.items():
        num = int(body_id.replace("ast_", "")) if body_id.startswith("ast_") else 0
        result.append(
            BodyInfo(
                id=body_id,
                spice_id=entry.spice_id,
                mu=entry.mu,
                radius_km=entry.radius_km,
                color=entry.color,
                name=asteroid_display_name(num),
            )
        )
    for body_id, entry in COMET_BODY_CATALOG.items():
        key = body_id.replace("comet_", "") if body_id.startswith("comet_") else body_id
        result.append(
            BodyInfo(
                id=body_id,
                spice_id=entry.spice_id,
                mu=entry.mu,
                radius_km=entry.radius_km,
                color=entry.color,
                name=comet_display_name(key),
            )
        )
    return result


@app.get("/api/ground-stations", response_model=list[GroundStationInfo])
def get_ground_stations():
    return [
        GroundStationInfo(
            id=gs_id,
            name=gs.name,
            code=gs.code,
            spice_id=gs.spice_id,
            complex=gs.complex,
            network=gs.network,
            lat_deg=gs.lat_deg,
            lon_deg=gs.lon_deg,
        )
        for gs_id, gs in GROUND_STATION_CATALOG.items()
    ]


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

    # Merge ground station positions into the same bodies dict.
    if req.ground_stations:
        try:
            gs_raw = get_ground_station_positions(
                req.ground_stations, epoch_et, req.t0_offset, req.tf_offset, req.n_samples,
            )
            for gs_name, gs_data in gs_raw["bodies"].items():
                raw["bodies"][gs_name] = gs_data
        except Exception as exc:
            raise HTTPException(400, detail=f"Ground station error: {exc}") from exc

    body_ephem = {
        name: data["positions"]
        for name, data in raw["bodies"].items()
    }

    # When a simulation result with trajectory data is already cached, do NOT
    # overwrite it — only update the ground-station entries so that a
    # subsequent /api/reframe includes them.  This avoids destroying the
    # trajectory states / frame bundle that the frontend relies on.
    if (
        _last_result is not None
        and _last_result.get("trajectory_states") is not None
    ):
        _update_cached_ground_stations(
            req.ground_stations or [],
            _last_result.get("sample_times_et"),
        )
    else:
        _cache_result(
            body_ephem,
            sample_times_et=list(raw.get("sample_times", [])),
        )

    return raw


@app.post("/api/transfers/lambert", response_model=LambertTransferResponse)
def lambert_transfer(req: LambertTransferRequest):
    try:
        result = solve_lambert_transfer(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except FileNotFoundError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc

    departure_et = epoch_to_et(req.departure_epoch)
    trajectory_times = list(result.get("times", []))
    trajectory_times_et = [departure_et + t for t in trajectory_times]
    _cache_result(
        result["body_ephemeris"],
        result.get("states"),
        trajectory_times,
        sample_times_et=trajectory_times_et,
        trajectory_times_et=trajectory_times_et,
    )
    return result


@app.post("/api/transfers/lambert/porkchop", response_model=LambertPorkchopResponse)
def lambert_porkchop(req: LambertPorkchopRequest):
    try:
        return solve_lambert_porkchop(req)
    except ImportError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except FileNotFoundError as exc:
        raise HTTPException(503, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/reframe")
def reframe(req: ReframeRequest):
    if _last_result is None:
        raise HTTPException(400, "no cached result to reframe; run a simulation or load ephemeris first")

    try:
        result = apply_frame(
            _last_result["body_ephemeris"],
            _last_result["trajectory_states"],
            req.frame_type,
            req.reference_body,
            sample_times_et=_last_result.get("sample_times_et"),
            trajectory_times_et=_last_result.get("trajectory_times_et"),
            frame_params=req.frame_params,
            native_bundle=_last_result.get("native_frame_bundle"),
        )
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc

    terminator = result.get("ground_track_terminator")
    if terminator is None:
        terminator = _safe_compute_ground_track_terminator(
            result["body_ephemeris"],
            req.reference_body,
            req.frame_type,
            len(_last_result["trajectory_times"]) if _last_result["trajectory_times"] else 0,
            frame_params=req.frame_params,
        )

    vectors = None
    try:
        raw = compute_frame_vectors(
            _last_result["body_ephemeris"],
            req.frame_type,
            req.reference_body,
            trajectory_states=_last_result.get("trajectory_states"),
            sample_times_et=_last_result.get("sample_times_et"),
            trajectory_times_et=_last_result.get("trajectory_times_et"),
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
        "trajectory_times": _last_result["trajectory_times"],
        "ground_track_terminator": terminator,
        "frame_vectors": vectors,
    }


@app.post("/api/validate", response_model=ValidateResponse)
def validate_equations(req: ValidateRequest):
    try:
        validate_dynamics_equations(req.equations, req.constants)
        return ValidateResponse(valid=True)
    except Exception as exc:
        return ValidateResponse(valid=False, error=str(exc))


@app.post("/api/transfers/tisserand", response_model=TisserandResponse)
def tisserand_graph(req: TisserandRequest):
    try:
        return compute_tisserand_graph(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/transfers/flyby", response_model=FlybyResponse)
def flyby_compute(req: FlybyRequest):
    try:
        return compute_flyby(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/transfers/mga/enumerate", response_model=MGAEnumerateResponse)
def mga_enumerate(req: MGAEnumerateRequest):
    try:
        return enumerate_mgadsm_sequences(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(422, detail=str(exc)) from exc


@app.post("/api/transfers/mgadsm/optimize", response_model=MGADSMOptimizeResponse)
def mgadsm_optimize(req: MGADSMOptimizeRequest):
    try:
        return optimize_mgadsm_sequence(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(500, detail=str(exc)) from exc


@app.post("/api/transfers/mga/optimize", response_model=MGADSMOptimizeResponse)
def mga_optimize(req: MGADSMOptimizeRequest):
    try:
        return optimize_mga_sequence(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(500, detail=str(exc)) from exc


@app.post("/api/transfers/mga/propagate", response_model=MGAPropagateResponse)
def mga_propagate(req: MGAPropagateRequest):
    try:
        result = propagate_mga_solution(req)
    except ValueError as exc:
        raise HTTPException(422, detail=str(exc)) from exc
    except Exception as exc:
        raise HTTPException(500, detail=str(exc)) from exc

    launch_et = float(req.launch_epoch_et)
    total_tof_s = float(req.total_tof_days) * 86400.0
    trajectory_times = result.get("times", [])
    trajectory_times_et = [launch_et + t for t in trajectory_times]
    _cache_result(
        result["body_ephemeris"],
        result.get("states"),
        trajectory_times,
        sample_times_et=trajectory_times_et,
        trajectory_times_et=trajectory_times_et,
    )
    return result


# ---------------------------------------------------------------------------
# Objective-based maneuver planning
# ---------------------------------------------------------------------------

from .schemas import (
    ListRecipesRequest,
    ListRecipesResponse,
    ObjectivePlanRequest,
    ObjectivePlanResponse,
    PlannedBurnSchema,
    RecipeInfoSchema,
    StepResultSchema,
)


@app.post("/api/objective/plan")
def objective_plan(req: ObjectivePlanRequest) -> ObjectivePlanResponse:
    """Plan a maneuver to achieve a declared objective."""
    try:
        from leibniz.objectives.service import plan_objective

        result = plan_objective(req)
        return ObjectivePlanResponse(
            burns=[
                PlannedBurnSchema(
                    epoch=b["epoch"],
                    delta_v=b["delta_v"],
                    magnitude=b["magnitude"],
                )
                for b in result.get("burns", [])
            ],
            total_delta_v=result.get("total_delta_v", 0.0),
            converged=result.get("converged", False),
            recipe_used=result.get("recipe_used", ""),
            steps=[
                StepResultSchema(
                    label=s["label"],
                    delta_v=s["delta_v"],
                    n_burns=s["n_burns"],
                )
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
                RecipeInfoSchema(
                    name=r["name"],
                    description=r["description"],
                    score=r["score"],
                )
                for r in recipes
            ]
        )
    except Exception as exc:
        raise HTTPException(500, detail=str(exc)) from exc


WEB_DIR = Path(__file__).resolve().parent.parent / "web"
if WEB_DIR.is_dir():
    app.mount("/", StaticFiles(directory=str(WEB_DIR), html=True), name="web")
