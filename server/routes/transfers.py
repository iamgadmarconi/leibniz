"""Transfer analysis routes - Lambert, porkchop, Tisserand, flyby, MGA."""

import logging

from fastapi import APIRouter

from leibniz.api.transfers import Transfer
from leibniz.types.requests.flyby import FlybyRequest, TisserandRequest
from leibniz.types.requests.lambert import LambertPorkchopRequest, LambertTransferRequest
from leibniz.types.requests.mga import (
    MGADSMOptimizeRequest,
    MGAEnumerateRequest,
    MGAPropagateRequest,
)


from ..deps import state
from ..errors import handle_error

router = APIRouter(prefix="/api/transfers", tags=["transfers"])

_log = logging.getLogger(__name__)


def _transfer_from_lambert_req(req) -> Transfer:
    """Build a Transfer object from a Lambert-family request."""
    t = (
        Transfer(req.departure_body, req.arrival_body, central_body=req.central_body)
        .depart_at(req.departure_epoch)
        .arrive_at(req.arrival_epoch)
        .set_direction(req.direction)
        .set_path(req.path)
        .set_branch(req.branch)
        .set_revolutions(req.revolutions)
    )
    return t


@router.post("/lambert")
@handle_error
def lambert_transfer(req: LambertTransferRequest):
    _log.info(
        "POST /transfers/lambert: %s -> %s | central=%s (Lambert + arc integration use this mu only; "
        "departure/arrival are endpoints via ephemeris, not extra attractors)",
        req.departure_body,
        req.arrival_body,
        req.central_body,
    )
    t = _transfer_from_lambert_req(req)
    result = t.lambert(n_samples=req.n_samples)

    # Cache trajectory for reframe
    if result.trajectory and result.body_ephemeris:
        dep = req.departure_epoch.value
        traj_times = result.trajectory.times
        traj_times = [dep + tt for tt in traj_times]
        body_ephem = {
            name: [s[:3] for s in traj.states] if traj.states else []
            for name, traj in result.body_ephemeris.items()
        }
        state.cache_result(
            body_ephem,
            [result.trajectory] if result.trajectory else [],
            sample_times=traj_times,
            trajectory_times=traj_times,
        )

    return result.model_dump()


@router.post("/lambert/porkchop")
@handle_error
def lambert_porkchop(req: LambertPorkchopRequest):
    t = _transfer_from_lambert_req(req)
    result = t.porkchop(
        departure_window_days=req.departure_window_days,
        arrival_window_days=req.arrival_window_days,
        grid_size=req.grid_size,
    )
    return result.model_dump()


@router.post("/tisserand")
@handle_error
def tisserand_graph(req: TisserandRequest):
    t = Transfer(req.bodies[0], req.bodies[-1] if len(req.bodies) > 1 else req.bodies[0])
    grids = t.tisserand(
        req.bodies,
        v_inf_min=req.v_inf_min,
        v_inf_max=req.v_inf_max,
        n_contours=req.n_contours,
        n_points=req.n_points,
    )
    return {"grids": [g.model_dump() for g in grids]}


@router.post("/flyby")
@handle_error
def flyby_compute(req: FlybyRequest):
    t = Transfer("earth", "earth")  # bodies unused for flyby
    result = t.flyby(
        req.body, req.v_inf_in,
        periapsis_radius_km=req.periapsis_radius,
        beta=req.beta,
    )
    return result.model_dump()


@router.post("/mga/enumerate")
@handle_error
def mga_enumerate(req: MGAEnumerateRequest):
    t = Transfer(req.departure_body, req.arrival_body)
    result = t.enumerate_sequences(
        flyby_candidates=req.flyby_candidates,
        max_flybys=req.max_flybys,
        allow_resonant=req.allow_resonant,
    )
    return result.model_dump()


@router.post("/mga/optimize")
@handle_error
def mga_optimize(req: MGADSMOptimizeRequest):
    dep_body = req.sequence[0]
    arr_body = req.sequence[-1]
    t = Transfer(dep_body, arr_body)

    launch_window = (req.launch_window[0], req.launch_window[1])
    t.depart_at(launch_window[0])

    solutions = t.optimize_mga(
        req.sequence,
        launch_window=launch_window,
        trajectory_model=req.trajectory_model,
        mission_mode=req.mission_mode,
        departure_altitude_km=req.departure_altitude_km,
        arrival_altitude_km=req.arrival_altitude_km,
        arrival_eccentricity=req.arrival_eccentricity,
        max_revolutions=req.max_revolutions,
        allow_short_way=req.allow_short_way,
        allow_long_way=req.allow_long_way,
        allow_right_branch=req.allow_right_branch,
        allow_left_branch=req.allow_left_branch,
        max_family_combinations=req.max_family_combinations,
        decision_bounds=req.decision_bounds,
        constraints=req.constraints,
        algorithm=req.algorithm,
        custom_target=req.custom_target,
    )
    return {"solutions": [s.model_dump() for s in solutions]}


@router.post("/mga/propagate")
@handle_error
def mga_propagate(req: MGAPropagateRequest):
    dep_body = req.sequence[0]
    arr_body = req.sequence[-1]
    t = Transfer(dep_body, arr_body).depart_at(req.solution.launch_epoch)

    result = t.propagate_mga(req.solution, samples_per_leg=req.samples_per_leg)

    # Cache trajectory for reframe
    if result.trajectory:
        launch = req.solution.launch_epoch.value
        traj_times = result.trajectory.times
        traj_times = [launch + tt for tt in traj_times]
        body_ephem = {}
        if result.body_ephemeris:
            body_ephem = {
                name: [s[:3] for s in traj.states] if traj.states else []
                for name, traj in result.body_ephemeris.items()
            }
        state.cache_result(
            body_ephem,
            [result.trajectory] if result.trajectory else [],
            sample_times=traj_times,
            trajectory_times=traj_times,
        )

    return result.model_dump()
