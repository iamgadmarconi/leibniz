"""Simulation, model listing, and equation validation routes."""

import logging
import time

from fastapi import APIRouter

from leibniz.api.elements import KeplerianElements, to_cartesian
from leibniz.api.propagator import Propagator
from leibniz.api.simulation import resample_cr3bp_for_display
from leibniz.types.requests.simulation import SimulationRequest
from leibniz.types.responses.diagnostics import DiagnosticsResponse

from ..deps import state
from ..errors import handle_error

from leibniz.api.scenario import Scenario
from leibniz.api.spacecraft import Spacecraft
from leibniz.types.configs.perturbations import GravityGradientConfig, AtmosphericDragConfig, SolarRadiationPressureConfig
from leibniz.catalog.bodies import BODY_CATALOG
from leibniz.core.ephemeris import EphemerisService
from leibniz.types.models.dynamics import (
    TwoBodyDynamics, NBodyDynamics, CR3BPDynamics, CustomDynamics,
)
from leibniz.types.models.frames import StateType

logger = logging.getLogger(__name__)
router = APIRouter(prefix="/api", tags=["simulation"])


@router.get("/models")
@handle_error
def get_models():
    return Propagator.list_models()


@router.post("/simulate")
@handle_error
def simulate(req: SimulationRequest):

    t0 = time.perf_counter()

    dynamics = req.dynamics
    logger.info(
        "simulate: dynamics=%s central_body=%s state_type=%s epoch=%s",
        dynamics.type, req.central_body, req.state_type,
        req.epoch.model_dump() if req.epoch else None,
    )
    if isinstance(dynamics, TwoBodyDynamics):
        logger.info("  two_body: mu=%.4f", dynamics.mu)
    if req.initial_state is not None:
        logger.info("  initial_state: %s (frame=%s)", req.initial_state.state_vector, req.initial_state.frame)
    logger.info("  time_span=%s num_points=%d", req.time_span, req.num_points)

    # -- Build Scenario from request dynamics --------------------------------
    scenario = Scenario(epoch=req.epoch)

    if isinstance(dynamics, TwoBodyDynamics):
        scenario.add_body(req.central_body, central=True)
        scenario.set_two_body(mu=dynamics.mu)
    elif isinstance(dynamics, NBodyDynamics):
        scenario.add_body(req.central_body, central=True)
        for body in dynamics.bodies:
            scenario.add_body(body)
        scenario.set_nbody()
    elif isinstance(dynamics, CR3BPDynamics):
        scenario.set_cr3bp(system=dynamics.system)
    elif isinstance(dynamics, CustomDynamics):
        scenario.add_body(req.central_body, central=True)
        scenario.set_custom(dynamics.equations, dynamics.constants)

    logger.info("  scenario: %s", scenario)

    # -- Perturbations -------------------------------------------------------
    if req.perturbations:
        p = req.perturbations
        if p.gravity.enabled:
            scenario.add_perturbation(req.central_body, gravity=p.gravity)
        if p.drag.enabled:
            scenario.add_perturbation(req.central_body, drag=p.drag)
        if p.srp.enabled:
            scenario.add_perturbation(req.central_body, srp=p.srp)

    # -- Build Spacecraft from initial state ---------------------------------
    sc = Spacecraft("spacecraft")
    if req.initial_state is not None:
        sv = req.initial_state.state_vector
        if req.state_type == StateType.KEPLERIAN:
            mu = dynamics.mu if isinstance(dynamics, TwoBodyDynamics) else None
            if mu is None:
                body_entry = scenario.bodies.get(req.central_body)
                mu = body_entry.mu if body_entry and body_entry.mu else 398600.4418
            elems = KeplerianElements(
                a=sv[0], e=sv[1], i_deg=sv[2],
                raan_deg=sv[3], aop_deg=sv[4], ta_deg=sv[5],
            )
            cart = to_cartesian(elems, mu)
            sv = cart.to_list()
            logger.info("  keplerian→cartesian: %s", [round(x, 4) for x in sv])
        sc.set_state(
            sv,
            frame=req.initial_state.frame,
            epoch=req.initial_state.epoch,
        )

    # -- Build Propagator and run --------------------------------------------
    prop = Propagator(config=req.integrator, diagnostics=req.acceleration_diagnostics)
    burns = req.maneuvers if req.maneuvers else None
    result = prop.propagate(
        scenario, sc, req.time_span, req.num_points, burns=burns,
    )

    wall_ms = (time.perf_counter() - t0) * 1000.0

    # -- Cache result for reframe endpoint -----------------------------------
    trajectory = result.trajectory
    body_ephem = None
    sample_times = None

    if isinstance(dynamics, NBodyDynamics):
        epoch = dynamics.epoch.value
        sample_times = [epoch + t for t in trajectory.times]
    elif req.epoch:
        epoch = req.epoch.value
        sample_times = [epoch + t for t in trajectory.times]

    # For CR3BP, resample trajectory to Earth-Moon dimensionalized time so
    # ephemeris covers a consistent duration across all systems.
    if sample_times:
        if isinstance(dynamics, CR3BPDynamics):
            trajectory = resample_cr3bp_for_display(
                trajectory, dynamics.system, req.time_span, req.num_points,
            )
            sample_times = [epoch + t for t in trajectory.times]

        ephemeris = EphemerisService.get()
        raw = ephemeris.get_body_positions_at_times(
            list(BODY_CATALOG.keys()), epoch, trajectory.times,
        )
        body_ephem = {
            name: data["positions"]
            for name, data in raw["bodies"].items()
        }

    # Log trajectory diagnostics
    if trajectory.states:
        s0 = trajectory.states[0]
        s_mid = trajectory.states[len(trajectory.states) // 2]
        r0 = (s0[0]**2 + s0[1]**2 + s0[2]**2) ** 0.5
        r_mid = (s_mid[0]**2 + s_mid[1]**2 + s_mid[2]**2) ** 0.5
        logger.info(
            "  trajectory: %d points, t=[%.1f, %.1f], "
            "r0=%.1f km, r_mid=%.1f km, state0=%s",
            len(trajectory.states), trajectory.times[0], trajectory.times[-1],
            r0, r_mid, [round(x, 2) for x in s0[:6]],
        )

    if sample_times:
        logger.info(
            "  ephemeris: %d bodies, n_times=%d",
            len(BODY_CATALOG), len(trajectory.times),
        )

    # Always cache the result so reframe can work.
    # The propagator returns heliocentric trajectories for all dynamics types.
    state.cache_result(
        body_ephem or {},
        trajectory,
        sample_times=sample_times,
        trajectory_times=sample_times,
    )

    return {
        "times": trajectory.times,
        "states": trajectory.states,
        "diagnostics": DiagnosticsResponse(
            accepted_steps=0,
            rejected_steps=0,
            wall_time_ms=round(wall_ms, 3),
        ).model_dump(),
        "body_ephemeris": body_ephem,
        "acceleration_diagnostics": (
            result.acceleration_diagnostics.model_dump()
            if result.acceleration_diagnostics else None
        ),
        "resolved_maneuver_epochs": result.resolved_maneuver_epochs,
    }


@router.post("/validate")
@handle_error
def validate_equations(req: dict):
    equations = req.get("equations", [])
    constants = req.get("constants")
    try:
        Propagator.validate_equations(equations, constants)
        return {"valid": True}
    except Exception as exc:
        return {"valid": False, "error": str(exc)}
