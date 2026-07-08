"""Shared helpers for ADCS examples using the unified simulation API.

K3 contract (kernel unification): truth is a LANE property, not a component
property. The caller builds the spacecraft hardware
(:class:`leibniz.api.Spacecraft`), the initial rigid-body state
(:class:`leibniz.api.SpacecraftState`), and a lane ``dynamics`` mapping
(two-body coupled, or an analytic reference orbit for attitude-only lanes),
and the ADCS component (:class:`leibniz.api.adcs.AdcsComponentSpec`) carries
FSW / environment / run options ONLY. ``run_adcs_component`` returns the FULL
:class:`SimulationRun`: the run trace is the only source of authoritative
state (positions come from ``run[name].trajectory``; attitude telemetry comes
from the ADCS component payload). Nothing here collapses the run to a single
payload — use :func:`adcs_result` to reach the ADCS telemetry.
"""

from __future__ import annotations

from leibniz.api import Context, Scenario, Simulation, Spacecraft, SpacecraftState
from leibniz.api.adcs import AdcsComponentSpec, AdcsResult


def run_adcs_component(
    adcs: AdcsComponentSpec,
    *,
    spacecraft: Spacecraft,
    state: SpacecraftState,
    dynamics,
    component_id: str = "adcs",
    time_span: tuple[float, float] | None = None,
    num_points: int = 2,
    max_threads: int | None = None,
):
    """Run one ADCS lane through ``Simulation.run()`` and return the full run.

    ``adcs`` carries the FSW/environment/run blocks only; ``spacecraft`` and
    ``state`` carry the hardware and initial rigid-body state (the lane id in
    the returned run is ``spacecraft.name`` — pass the same name to
    :func:`adcs_result`), and ``dynamics``
    is the lane-truth mapping (e.g.
    ``{"type": "two_body", "mu_km3_s2": MU, "torques": [...]}`` for a coupled
    lane or ``{"type": "reference_orbit", "orbit": {...}}`` for an
    attitude-only lane). The default ``time_span`` is derived from the ADCS
    run block as ``t_start_s + tick_count * fsw.control_dt_s``.
    """
    spec = adcs.to_spec_dict()
    run = spec["run"]

    if time_span is None:
        start_s = float(run.get("t_start_s", 0.0))
        end_s = start_s + int(run["tick_count"]) * float(spec["fsw"]["control_dt_s"])
        time_span = (start_s, end_s)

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
        dynamics=dynamics,
    )
    return simulation.run(
        time_span=time_span,
        num_points=num_points,
        max_threads=max_threads,
    )


def adcs_result(run, name: str = "sat", component_id: str = "adcs") -> AdcsResult:
    """Wrap the ADCS component payload from a finished run as an ``AdcsResult``.

    Fetches ``run[name].component(component_id)`` from the SimulationRun and
    wraps its payload. Raises :class:`RuntimeError` when the lane or the
    component is absent, so callers get a clear message instead of an
    ``AttributeError`` on ``None``.
    """
    component = run[name].component(component_id)
    if component is None:
        raise RuntimeError(
            f"ADCS component {component_id!r} was not returned for spacecraft "
            f"{name!r}"
        )
    return AdcsResult(component.payload)
