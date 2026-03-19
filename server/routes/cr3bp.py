"""CR3BP analysis routes."""

import logging

from fastapi import APIRouter

logger = logging.getLogger(__name__)

from leibniz.api.cr3bp import CR3BP
from leibniz.types.requests.cr3bp import (
    CR3BPCenterManifoldMapLiftPointRequest,
    CR3BPCenterManifoldMapRequest,
    CR3BPCenterManifoldRequest,
    CR3BPHeteroclinicConnectionsRequest,
    CR3BPInitialConditionRequest,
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


@router.post("/initial-conditions")
@handle_error
def cr3bp_initial_conditions(req: CR3BPInitialConditionRequest):
    orbit = req.orbit
    logger.info(
        "cr3bp IC: system=%s family=%s LP=%s ax=%s ay=%s az=%s zenith=%s jacobi=%s phi=%s psi=%s",
        orbit.system, orbit.family, orbit.libration_point,
        orbit.amplitude_x, orbit.amplitude_y, orbit.amplitude_z,
        orbit.zenith, orbit.target_jacobi, req.phi, req.psi,
    )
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
    logger.info(
        "orbit-family: system=%s family=%s LP=%s ax=%s ay=%s az=%s zenith=%s jacobi=%s "
        "target_axis=%s target_param=%s step=%s max=%s",
        orbit.system, orbit.family, orbit.libration_point,
        orbit.amplitude_x, orbit.amplitude_y, orbit.amplitude_z,
        orbit.zenith, orbit.target_jacobi,
        req.target_axis, req.target_parameter, req.step_size, req.max_members,
    )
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
    logger.info(
        "orbit-family result: %d trajectories, accepted=%d rejected=%d",
        len(family.trajectories), family.accepted_count, family.rejected_count,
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
