"""Simulation, model listing, and equation validation routes."""

import time

import numpy as np
from fastapi import APIRouter, Request

from leibniz.api.elements import KeplerianElements, to_cartesian
from leibniz.api.propagator import Propagator
from leibniz.api.simulation import resample_cr3bp_for_display
from leibniz.types.requests.simulation import SimulationRequest, ValidateEquationsRequest
from leibniz.types.responses.diagnostics import DiagnosticsResponse

from ..binary import binary_response
from ..deps import state
from ..errors import handle_error

from leibniz.api.scenario import Scenario
from leibniz.api.spacecraft import Spacecraft
from leibniz.catalog.bodies import BODY_CATALOG
from leibniz.core.ephemeris import EphemerisService
from leibniz.types.models.dynamics import (
    TwoBodyDynamics, NBodyDynamics, CR3BPDynamics, CustomDynamics,
)
from leibniz.types.models.frames import StateType

router = APIRouter(prefix="/api", tags=["simulation"])


@router.get("/models")
@handle_error
def get_models():
    return Propagator.list_models()


@router.post("/simulate")
@handle_error
@binary_response
def simulate(req: SimulationRequest, request: Request):

    t0 = time.perf_counter()

    dynamics = req.scenario.dynamics

    # -- Build Scenario from request -------------------------------------------
    scenario = Scenario(epoch=req.scenario.epoch)

    if isinstance(dynamics, TwoBodyDynamics):
        scenario.add_body(req.scenario.central_body, central=True)
        scenario.set_two_body(mu=dynamics.mu)
    elif isinstance(dynamics, NBodyDynamics):
        scenario.add_body(req.scenario.central_body, central=True)
        for body in dynamics.bodies:
            scenario.add_body(body)
        scenario.set_nbody()
    elif isinstance(dynamics, CR3BPDynamics):
        scenario.set_cr3bp(system=dynamics.system)
    elif isinstance(dynamics, CustomDynamics):
        scenario.add_body(req.scenario.central_body, central=True)
        scenario.set_custom(dynamics.equations, dynamics.constants)

    # Perturbations may name bodies not yet in the scenario (e.g. Earth drag/SRP
    # while two-body central is Sun after a Lambert seed). Register those bodies
    # as non-central attractors / configs only — dynamics stay two-body/n-body/CR3BP.
    if req.scenario.perturbations:
        for body_name in req.scenario.perturbations:
            key = body_name.strip().lower()
            if key not in scenario.bodies:
                scenario.add_body(body_name, central=False)

    # -- Perturbations (per-body dict) ------------------------------------------
    if req.scenario.perturbations:
        for body_name, p in req.scenario.perturbations.items():
            if p.gravity.enabled:
                scenario.add_perturbation(body_name, gravity=p.gravity)
            if p.drag.enabled:
                scenario.add_perturbation(body_name, drag=p.drag)
            if p.srp.enabled:
                scenario.add_perturbation(body_name, srp=p.srp)

    # -- Build spacecraft and propagate in batch ---------------------------------
    prop = Propagator(
        config=req.propagator.integrator,
        diagnostics=req.propagator.diagnostics,
    )

    spacecraft_objects = []
    burns_per_spacecraft = []
    for sc_spec in req.spacecraft:
        sc = Spacecraft(
            sc_spec.name,
            mass_kg=sc_spec.mass_kg,
            area_m2=sc_spec.area_m2,
            cd=sc_spec.cd,
            cr=sc_spec.cr,
            color=sc_spec.color,
        )
        if sc_spec.state is not None:
            sv = sc_spec.state.state_vector
            if sc_spec.state_type == StateType.KEPLERIAN:
                mu = dynamics.mu if isinstance(dynamics, TwoBodyDynamics) else None
                if mu is None:
                    body_entry = scenario.bodies.get(req.scenario.central_body)
                    mu = body_entry.mu if body_entry and body_entry.mu else 398600.4418
                elems = KeplerianElements(
                    a=sv[0], e=sv[1], i_deg=sv[2],
                    raan_deg=sv[3], aop_deg=sv[4], ta_deg=sv[5],
                )
                cart = to_cartesian(elems, mu)
                sv = cart.to_list()
            sc.set_state(sv, frame=sc_spec.state.frame, epoch=sc_spec.state.epoch)
        spacecraft_objects.append(sc)

        planner_spec = (req.planner or {}).get(sc_spec.name)
        burns_per_spacecraft.append(
            planner_spec.burns if planner_spec and planner_spec.burns else None,
        )

    results = prop.propagate_batch(
        scenario, spacecraft_objects, req.time_span, req.num_points,
        burns_per_spacecraft=burns_per_spacecraft,
    )

    trajectories = []
    all_trajectory_objects = []
    diagnostics_list = []
    for sc_spec, result in zip(req.spacecraft, results):
        trajectory = result.trajectory
        all_trajectory_objects.append(trajectory)

        # Convert states/times to numpy so the decorator can pack them as binary.
        states = trajectory.states
        times = trajectory.times
        if isinstance(states, list) and len(states) > 0:
            states = np.array(states, dtype=np.float64)
        if isinstance(times, list) and len(times) > 0:
            times = np.array(times, dtype=np.float64)

        trajectories.append({
            "name": sc_spec.name,
            "color": sc_spec.color,
            "times": times,
            "states": states,
            "acceleration_diagnostics": (
                result.acceleration_diagnostics.model_dump()
                if result.acceleration_diagnostics else None
            ),
            "resolved_maneuver_epochs": result.resolved_maneuver_epochs,
        })

        # Cache flat-format diagnostics for the /reframe endpoint
        ad = result.acceleration_diagnostics
        if ad is not None:
            vf = []
            for i in range(len(ad.sample_times)):
                for tid in ad.term_ids:
                    vf.extend(ad.values_by_term[tid][i])
            diagnostics_list.append({
                "sample_times": ad.sample_times,
                "term_ids": ad.term_ids,
                "values_flat": vf,
            })
        else:
            diagnostics_list.append(None)

    wall_ms = (time.perf_counter() - t0) * 1000.0

    # -- Cache result for reframe endpoint ----------------------------------------
    body_ephem = None
    sample_times = None

    if all_trajectory_objects:
        ref_traj = all_trajectory_objects[0]
        if isinstance(dynamics, NBodyDynamics):
            epoch = dynamics.epoch.value
            sample_times = [epoch + t for t in ref_traj.times]
        elif req.scenario.epoch:
            epoch = req.scenario.epoch.value
            sample_times = [epoch + t for t in ref_traj.times]

        if sample_times:
            if isinstance(dynamics, CR3BPDynamics):
                ref_traj = resample_cr3bp_for_display(
                    ref_traj, dynamics.system, req.time_span, req.num_points,
                )
                sample_times = [epoch + t for t in ref_traj.times]

            ephemeris = EphemerisService.get()
            raw = ephemeris.get_body_positions_at_times(
                list(BODY_CATALOG.keys()), epoch, ref_traj.times,
            )
            body_ephem = {
                name: data["positions"]
                for name, data in raw["bodies"].items()
            }

        state.cache_result(
            body_ephem or {},
            all_trajectory_objects,
            sample_times=sample_times,
            trajectory_times=sample_times,
            diagnostics_list=diagnostics_list,
        )

    # Compute SPICE-exact spin angles at the epoch so the frontend can
    # anchor planet visual rotation to the authoritative source.
    body_rotations = None
    if sample_times:
        body_rotations = EphemerisService.get().compute_body_spin_angles(
            list(BODY_CATALOG.keys()), sample_times[0],
        )

    return {
        "trajectories": trajectories,
        "diagnostics": DiagnosticsResponse(
            accepted_steps=0,
            rejected_steps=0,
            wall_time_ms=round(wall_ms, 3),
        ).model_dump(),
        "body_ephemeris": body_ephem,
        "body_rotations": body_rotations,
    }


@router.post("/validate")
@handle_error
def validate_equations(req: ValidateEquationsRequest):
    try:
        Propagator.validate_equations(req.equations, req.constants)
        return {"valid": True}
    except Exception as exc:
        return {"valid": False, "error": str(exc)}
