"""CR3BP analysis routes."""

from fastapi import APIRouter

from leibniz.api.cr3bp import CR3BP
from leibniz.catalog.cr3bp import CR3BP_SYSTEMS
from leibniz.types.requests.cr3bp import (
    CR3BPCenterManifoldMapLiftPointRequest,
    CR3BPCenterManifoldMapRequest,
    CR3BPCenterManifoldRequest,
    CR3BPHeteroclinicConnectionsRequest,
    CR3BPInitialConditionRequest,
    CR3BPLibrationPointsBulkRequest,
    CR3BPLibrationPointsRequest,
    CR3BPManifoldRequest,
    CR3BPOrbitFamilyRequest,
)
from leibniz.types.responses.cr3bp import (
    CR3BPCenterManifoldMapLiftPointResponse,
    CR3BPCenterManifoldMapResponse,
    CR3BPCenterManifoldResponse,
    CR3BPHeteroclinicConnectionsResponse,
    CR3BPInitialConditionResponse,
    CR3BPLibrationPointsBulkResponse,
    CR3BPLibrationPointsResponse,
    CR3BPManifoldResponse,
    CR3BPOrbitFamilyResponse,
)

from ..errors import handle_error

router = APIRouter(prefix="/api/cr3bp", tags=["cr3bp"])


@router.post("/libration-points")
@handle_error
def cr3bp_libration_points(req: CR3BPLibrationPointsRequest):
    cr3bp = CR3BP(req.system)
    info = cr3bp.system_info
    points = cr3bp.libration_points()
    return CR3BPLibrationPointsResponse(
        system=req.system,
        primary=info.get("primary", ""),
        secondary=info.get("secondary", ""),
        mu=cr3bp.mu,
        points=points,
    )


@router.post("/libration-points/bulk")
@handle_error
def cr3bp_libration_points_bulk(req: CR3BPLibrationPointsBulkRequest):
    """Compute L1-L5 for many systems in one round-trip (used for artifact preload)."""
    requested = [s.strip().lower() for s in req.systems if s and str(s).strip()]
    system_ids = list(dict.fromkeys(requested)) if requested else list(CR3BP_SYSTEMS.keys())
    results: list[CR3BPLibrationPointsResponse] = []
    for sid in system_ids:
        cr3bp = CR3BP(sid)
        info = cr3bp.system_info
        points = cr3bp.libration_points()
        results.append(
            CR3BPLibrationPointsResponse(
                system=sid,
                primary=info.get("primary", ""),
                secondary=info.get("secondary", ""),
                mu=cr3bp.mu,
                points=points,
            )
        )
    return CR3BPLibrationPointsBulkResponse(results=results)


@router.post("/initial-conditions")
@handle_error
def cr3bp_initial_conditions(req: CR3BPInitialConditionRequest):
    orbit = req.orbit
    cr3bp = CR3BP(orbit.system)
    ic = cr3bp.initial_condition(
        family=orbit.family,
        libration_point=orbit.libration_point,
        amplitude_x=orbit.amplitude_x,
        amplitude_y=orbit.amplitude_y,
        amplitude_z=orbit.amplitude_z,
        zenith=orbit.zenith,
        target_jacobi=orbit.target_jacobi,
        phi=req.phi,
        psi=req.psi,
    )
    return CR3BPInitialConditionResponse(
        system=orbit.system,
        mu=cr3bp.mu,
        initial_condition=ic,
    )


@router.post("/orbit-family")
@handle_error
def cr3bp_orbit_family(req: CR3BPOrbitFamilyRequest):
    orbit = req.orbit
    cr3bp = CR3BP(orbit.system)
    family = cr3bp.orbit_family(
        family=orbit.family,
        libration_point=orbit.libration_point,
        amplitude_x=orbit.amplitude_x,
        amplitude_y=orbit.amplitude_y,
        amplitude_z=orbit.amplitude_z,
        zenith=orbit.zenith,
        target_jacobi=orbit.target_jacobi,
        target_axis=req.target_axis,
        target_parameter=req.target_parameter,
        step_size=req.step_size,
        max_members=req.max_members,
        propagation_steps=req.propagation_steps,
    )
    return CR3BPOrbitFamilyResponse(system=orbit.system, orbit_family=family)


@router.post("/manifold")
@handle_error
def cr3bp_manifold(req: CR3BPManifoldRequest):
    orbit = req.orbit
    cr3bp = CR3BP(orbit.system)
    manifold = cr3bp.manifold(
        family=orbit.family,
        libration_point=orbit.libration_point,
        amplitude_x=orbit.amplitude_x,
        amplitude_y=orbit.amplitude_y,
        amplitude_z=orbit.amplitude_z,
        zenith=orbit.zenith,
        target_jacobi=orbit.target_jacobi,
        config=req.manifold,
    )
    return CR3BPManifoldResponse(system=orbit.system, manifold=manifold)


@router.post("/center-manifold")
@handle_error
def cr3bp_center_manifold(req: CR3BPCenterManifoldRequest):
    cr3bp = CR3BP(req.system)
    cm = cr3bp.center_manifold(
        libration_point=req.libration_point,
        degree=req.degree,
        energy=req.energy,
        section_coord=req.section_coord,
    )
    return CR3BPCenterManifoldResponse(system=req.system, center_manifold=cm)


@router.post("/center-manifold-map")
@handle_error
def cr3bp_center_manifold_map(req: CR3BPCenterManifoldMapRequest):
    cr3bp = CR3BP(req.system)
    cmm = cr3bp.center_manifold_map(
        libration_point=req.libration_point,
        degree=req.degree,
        energy=req.energy,
        section_coord=req.section_coord,
        axis_x=req.axis_x,
        axis_y=req.axis_y,
        seeding_strategy=req.seeding_strategy,
        n_seeds=req.n_seeds,
        iterations=req.iterations,
    )
    return CR3BPCenterManifoldMapResponse(system=req.system, manifold_map=cmm)


@router.post("/center-manifold-map/lift-point")
@handle_error
def cr3bp_center_manifold_map_lift_point(req: CR3BPCenterManifoldMapLiftPointRequest):
    cr3bp = CR3BP(req.system)
    lp = cr3bp.lift_point(
        req.point,
        libration_point=req.libration_point,
        degree=req.degree,
        energy=req.energy,
        section_coord=req.section_coord,
    )
    return CR3BPCenterManifoldMapLiftPointResponse(system=req.system, lift_point=lp)


@router.post("/heteroclinic-connections")
@handle_error
def cr3bp_heteroclinic_connections(req: CR3BPHeteroclinicConnectionsRequest):
    cr3bp = CR3BP(req.system)
    connections = cr3bp.heteroclinic_connections(
        source_seed=req.source_seed,
        target_seed=req.target_seed,
        source_manifold=req.source_manifold,
        target_manifold=req.target_manifold,
        section=req.section,
        search=req.search,
    )
    return CR3BPHeteroclinicConnectionsResponse(
        system=req.system, connection_set=connections,
    )
