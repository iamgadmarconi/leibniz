"""Shared helpers for ADCS examples using the unified simulation API."""

from __future__ import annotations

from leibniz.api import Context, Scenario, Simulation, Spacecraft, SpacecraftState
from leibniz.api.adcs import AdcsComponentSpec, AdcsResult


def run_adcs_component(
    adcs: AdcsComponentSpec,
    *,
    name: str = "sat",
    component_id: str = "adcs",
    time_span: tuple[float, float] | None = None,
    num_points: int = 2,
    max_threads: int | None = None,
):
    """Run an ADCS component through ``Simulation.run()`` and return its payload."""
    spec = adcs.to_spec_dict()
    spacecraft_spec = spec["spacecraft"]
    initial_state = spec["initial_state"]
    truth = spec["truth"]
    run = spec["run"]

    if time_span is None:
        start_s = float(run.get("t_start_s", 0.0))
        end_s = start_s + int(run["tick_count"]) * float(spec["fsw"]["control_dt_s"])
        time_span = (start_s, end_s)

    coupled_truth = truth["type"] == "coupled"
    if coupled_truth:
        r0_km = truth["r0_km"]
        v0_km_s = truth["v0_km_s"]
    elif truth["type"] == "attitude_only":
        orbit = truth["reference_orbit"]
        r0_km = orbit["r0_km"]
        v0_km_s = orbit["v0_km_s"]
    else:
        raise ValueError(f"unsupported ADCS truth type {truth['type']!r}")

    spacecraft = Spacecraft(
        name,
        mass_kg=float(spacecraft_spec["mass_kg"]),
        area_m2=float(spacecraft_spec["area_m2"]),
        cd=float(spacecraft_spec["cd"]),
        cr=float(spacecraft_spec["cr"]),
        attitude=spacecraft_spec["attitude"],
    )
    attitude_spec = spacecraft_spec["attitude"]
    wheel_momenta_nms = initial_state.get("wheel_momenta0_nms")
    if wheel_momenta_nms is None:
        wheel_momenta_nms = [0.0] * len(attitude_spec.get("reaction_wheels", []))
    gimbal_angles_rad = initial_state.get("gimbal_angles0_rad")
    if gimbal_angles_rad is None:
        gimbal_angles_rad = [0.0] * len(attitude_spec.get("cmgs", []))
    state_kwargs = {}
    if coupled_truth:
        state_kwargs = {
            "position_km": r0_km,
            "velocity_km_s": v0_km_s,
            "mass_kg": spacecraft.mass_kg if truth.get("carry_mass") else None,
        }
    state = SpacecraftState.rigid_body(
        q_bi=initial_state["q0_bi"],
        omega_b_rad_s=initial_state["omega0_b_rad_s"],
        frame="J2000",
        epoch=time_span[0],
        wheel_momenta_nms=wheel_momenta_nms,
        gimbal_angles_rad=gimbal_angles_rad,
        **state_kwargs,
    )
    scenario = (
        Scenario(epoch=time_span[0])
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )
    simulation = Simulation(scenario, ctx=Context.analytic())
    simulation.add_spacecraft(
        spacecraft,
        state,
        components=[{"type": "adcs", "id": component_id, "spec": adcs}],
    )
    run_result = simulation.run(
        time_span=time_span,
        num_points=num_points,
        max_threads=max_threads,
    )
    component = run_result[name].component(component_id)
    if component is None:
        raise RuntimeError(f"ADCS component {component_id!r} was not returned")
    return AdcsResult(component.payload)
