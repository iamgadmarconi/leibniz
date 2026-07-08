"""K6 visualization-contract tests for the kernel object-state trace surface.

OWNER: k6-python-surface.

Scope (plan section K6): the ``SimulationRun`` trace is the ONLY consumer
surface for authoritative absolute state. A run's full render inputs
(positions, attitudes, events, commands) must be constructible from the
``SimulationRun`` object alone — never from scenario/spec inputs and never
by analytic re-derivation of plotted truth.

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; translational km, km/s; rotational SI; grid times are
always the anchored expression t_start + n * dt.
"""

from pathlib import Path

import numpy as np

from leibniz.api.adcs.results import AdcsResult
from leibniz.api.mission.simulation import EventConfig, Simulation
from tests.api.mission.test_simulation import (
    _COUPLED_ADCS_DYNAMICS,
    _adcs_sim,
    _ctx,
    _leo_adcs_spacecraft,
    _leo_rigid_body_state,
    _leo_scenario,
    _leo_spacecraft,
    _leo_state,
    MU_EARTH,
    LEO_STATE,
)

# FROZEN forbidden-substring list: analytic re-derivation of plotted truth
# (``kepler_circular``) and the deleted payload truth fields
# (``final_state_flat`` / ``final_chaser_state_flat``) are contract
# violations. Extend this list, never weaken it.
_FORBIDDEN_EXAMPLE_SUBSTRINGS = (
    "kepler_circular",
    "final_state_flat",
    "final_chaser_state_flat",
)


def _render_inputs(run):
    """Construct full render inputs from a ``SimulationRun`` ALONE.

    Deliberately takes only the run object — no scenario, spec, or
    spacecraft inputs — so passing this function is the structural proof
    of the K6 visualization contract.
    """
    (spacecraft_id,) = run.spacecraft_ids
    result = run[spacecraft_id]

    layout = result.object_state_layout
    array = np.asarray(result.object_state_array)
    times = np.asarray(result.object_state_times_s)

    # (a) positions from the object-state trace.
    position_offset = layout["position_offset"]
    positions = array[:, position_offset:position_offset + 3]

    # (a) positions from the trajectory, matched on the shared grid.
    trajectory_times = np.asarray(result.trajectory.times)
    trajectory_states = np.asarray(result.trajectory.states)
    row_by_time = {float(t): index for index, t in enumerate(trajectory_times)}
    trajectory_rows = np.array(
        [row_by_time[float(t)] for t in times], dtype=np.intp
    )
    trajectory_positions = trajectory_states[
        trajectory_rows, position_offset:position_offset + 3
    ]

    # (b) attitudes from the quaternion block of the trace (None for
    # translational-only lanes, which carry no quaternion block).
    quat_offset = layout["quat_offset"]
    attitudes = (
        array[:, quat_offset:quat_offset + 4] if quat_offset is not None else None
    )

    # (c) commands from the ADCS component payload telemetry (None for
    # lanes without an ADCS component; the commands leg is then vacuous).
    adcs_components = result.components_by_kind("adcs")
    adcs = AdcsResult(adcs_components[0].payload) if adcs_components else None

    # (d) events: run-level event outcome plus events-channel records.
    event = result.event
    event_records = [
        record for record in result.state_records if record.channel == "events"
    ]

    return {
        "positions": positions,
        "trajectory_positions": trajectory_positions,
        "attitudes": attitudes,
        "adcs": adcs,
        "event": event,
        "event_records": event_records,
    }


def test_render_inputs_constructible_from_simulation_run_alone():
    # One coupled rigid-body ADCS lane; num_points matches the 1 s control
    # grid so the output grid and the tick grid coincide bit-identically
    # (anchored t_start + k * dt, dt = 1.0).
    simulation = Simulation(_leo_scenario(), ctx=_ctx())
    simulation.add_spacecraft(
        _leo_adcs_spacecraft(),
        _leo_rigid_body_state(),
        components=[{"type": "adcs", "id": "body-loop", "spec": _adcs_sim()}],
        dynamics=dict(_COUPLED_ADCS_DYNAMICS),
    )

    run = simulation.run(time_span=(0.0, 60.0), num_points=61)

    inputs = _render_inputs(run)

    # (a) positions: finite, (N, 3), and dual-source equal within
    # tolerance 0 on the shared grid (same integration source).
    positions = inputs["positions"]
    assert positions.ndim == 2 and positions.shape[1] == 3
    assert positions.shape[0] > 1
    assert np.isfinite(positions).all()
    assert np.isfinite(inputs["trajectory_positions"]).all()
    assert np.array_equal(positions, inputs["trajectory_positions"])

    # (b) attitudes: (N, 4), every row a unit quaternion within 1e-9
    # (renormalized truth handoff).
    attitudes = inputs["attitudes"]
    assert attitudes is not None
    assert attitudes.shape == (positions.shape[0], 4)
    norms = np.linalg.norm(attitudes, axis=1)
    assert np.abs(norms - 1.0).max() <= 1e-9

    # (c) commands: present, one row per control tick. The terminal
    # telemetry row repeats the last held command and is dropped here.
    adcs = inputs["adcs"]
    assert adcs is not None
    tick_count = adcs.times_s.shape[0] - 1
    assert tick_count > 0
    torque_cmd = adcs.torque_cmd
    wheel_torque = adcs.wheel_torque
    assert torque_cmd is not None
    assert wheel_torque is not None
    assert torque_cmd[:-1].shape == (tick_count, 3)
    assert wheel_torque[:-1].shape[0] == tick_count

    # (d) events: this fixture triggers none — the run-alone event leg is
    # exactly empty (outcome absent AND zero events-channel records). The
    # populated leg is pinned by
    # test_event_render_inputs_carry_a_real_event_from_the_run_alone.
    assert inputs["event"] is None
    assert inputs["event_records"] == []


def test_event_render_inputs_carry_a_real_event_from_the_run_alone():
    # A real propagation event: descending crossing of the x = 0 plane on
    # the circular LEO orbit, expected one quarter period after t0. The
    # event leg of the render inputs must carry the located outcome WITH
    # content — time, edge, surface value, and event state — constructed
    # from the SimulationRun alone.
    simulation = Simulation(_leo_scenario(), ctx=_ctx())
    simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

    run = simulation.run(
        time_span=(0.0, 3000.0),
        num_points=31,
        event=EventConfig(
            "plane_crossing", event_component=0, event_value=0.0, direction=-1
        ),
    )

    inputs = _render_inputs(run)

    # The located outcome is present and correct: falling edge through the
    # plane (surface value 0 within the root tolerance), the event state's
    # monitored component is on the plane, and the located time matches the
    # analytic quarter period of the circular orbit.
    event = inputs["event"]
    assert event is not None
    assert event.edge == "falling"
    assert abs(event.value) <= 1e-9
    event_state = np.asarray(event.state)
    assert event_state.shape == (6,)
    assert np.isfinite(event_state).all()
    assert abs(event_state[0]) <= 1e-9
    quarter_period = 0.25 * 2.0 * np.pi * np.sqrt(LEO_STATE[0] ** 3 / MU_EARTH)
    assert abs(event.time - quarter_period) < 1.0

    # The events channel carries the outcome as a typed record provenanced
    # to the lane dynamics component.
    event_records = inputs["event_records"]
    assert len(event_records) == 1
    (record,) = event_records
    assert record.quantity == "event"
    assert record.producer_component_id == "trajectory"
    assert "EventOutcome" in record.payload_type

    # The serialized run carries the same event content.
    serialized_event = run["sat"].to_dict()["event"]
    assert serialized_event is not None
    assert serialized_event["edge"] == "falling"
    assert serialized_event["time"] == event.time


def test_examples_contain_no_analytic_reconstruction_patterns():
    # The K6 plan gate scans ALL shipped examples — the forbidden substrings
    # are language-neutral, so the Python AND Rust example trees are both
    # in scope (build artifacts under any `target/` directory are not).
    examples_root = Path(__file__).resolve().parents[4] / "examples"
    python_dir = examples_root / "python"
    rust_dir = examples_root / "rust"
    assert python_dir.is_dir(), f"missing examples dir: {python_dir}"
    assert rust_dir.is_dir(), f"missing examples dir: {rust_dir}"
    python_files = sorted(python_dir.glob("*.py"))
    rust_files = sorted(
        path
        for path in rust_dir.rglob("*.rs")
        if "target" not in path.relative_to(rust_dir).parts
    )
    assert python_files, "no python example sources found to scan"
    assert rust_files, "no rust example sources found to scan"

    violations: list[str] = []
    for example in python_files + rust_files:
        source = example.read_text(encoding="utf-8")
        for forbidden in _FORBIDDEN_EXAMPLE_SUBSTRINGS:
            if forbidden in source:
                violations.append(
                    f"{example.relative_to(examples_root)}: {forbidden}"
                )

    assert not violations, (
        "examples must render kernel truth from the SimulationRun trace; "
        "forbidden analytic-reconstruction / deleted-field patterns found: "
        f"{violations}"
    )
