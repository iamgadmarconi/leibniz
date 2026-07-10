"""Migration tests for the spacecraft-centric simulation API.

These tests sit at the Python facade boundary and document the behavior that
must survive the end-to-end refactor: simulation outputs are keyed by stable
spacecraft id, and comms remains analysis over a completed run output.
"""

from types import SimpleNamespace

import numpy as np

import leibniz._native as _native
from leibniz.api import (
    CommsAnalyzer,
    Context,
    Scenario,
    Simulation,
    SimulationBudget,
    Spacecraft,
    SpacecraftState,
)
from leibniz.api.comms.specs import (
    Antenna,
    CommsSubsystem,
    GainPattern,
    GroundTerminal,
    LinkSelection,
    Receiver,
    Transmitter,
)
from leibniz.api.mission.ground_stations import GroundStation
from leibniz.api.mission import simulation as simulation_api


LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]


def _ctx() -> Context:
    return Context()


def _leo_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )


def _leo_state() -> SpacecraftState:
    return SpacecraftState.translational(LEO_STATE, frame="J2000", epoch=0.0)


def _native_response(num_points: int = 2):
    trajectory = _native.Trajectory(
        np.array([0.0, 1.0], dtype=np.float64),
        np.array(
            [
                [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
                [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            ],
            dtype=np.float64,
        ),
        central_body="earth",
        epoch_et=0.0,
        state_layout="translational6",
    )
    if num_points != 2:
        trajectory = trajectory.resample(num_points)
    return SimpleNamespace(
        trajectory=trajectory,
        event=None,
        accel_diagnostics=None,
        torque_diagnostics=None,
        maneuver_report=None,
    )


def _simulation_run(spacecraft_entries, *, num_points: int = 2):
    native_items = []
    for item in spacecraft_entries:
        spacecraft_id = item[0] if len(item) == 3 else item[0].name
        native_items.append(
            SimpleNamespace(
                id=spacecraft_id,
                trajectory=_native_response(num_points).trajectory,
                maneuver_report=None,
                components={},
            )
        )
    return simulation_api.SimulationRun(SimpleNamespace(spacecraft=native_items))


def _ground_terminal() -> GroundTerminal:
    return GroundTerminal(
        station=GroundStation(
            name="Migration Ground",
            code="MIG-GS",
            lat_deg=0.0,
            lon_deg=0.0,
            min_elevation_deg=5.0,
        ),
        antennas=(
            Antenna(
                name="dish",
                boresight_b=(0.0, 0.0, 1.0),
                reference_b=(1.0, 0.0, 0.0),
                pattern=GainPattern.isotropic(),
            ),
        ),
        receivers=(Receiver(name="rx", antenna="dish", g_over_t_db_k=0.0),),
    )


def _spacecraft_comms() -> CommsSubsystem:
    return CommsSubsystem(
        antennas=(
            Antenna(
                name="hga",
                boresight_b=(0.0, 0.0, 1.0),
                reference_b=(1.0, 0.0, 0.0),
                pattern=GainPattern.isotropic(),
            ),
        ),
        transmitters=(
            Transmitter(
                name="x-tx",
                frequency_hz=8.425e9,
                rf_power_w=20.0,
                antenna="hga",
            ),
        ),
    )


def _downlink() -> LinkSelection:
    return LinkSelection(
        direction="downlink",
        transmitter="x-tx",
        receiver="rx",
        bit_rate_bps=1.0e6,
        required_ebn0_db=0.0,
    )


def test_simulation_run_returns_outputs_keyed_by_spacecraft_id(monkeypatch):
    def fake_run_simulation(
        scenario,
        spacecraft,
        time_span,
        num_points=1000,
        *,
        ctx,
        config=None,
        diagnostics=None,
        event=None,
        maneuver_plans=None,
        components=None,
        dynamics=None,
        max_threads=None,
        budget=None,
        **extra,
    ):
        # K8: run_simulation is the only execution surface and dynamics= is the
        # only lane-truth forwarding; the deleted boolean lane flag must not
        # reappear as a keyword.
        assert "propa" + "gate" not in extra
        assert not extra
        assert isinstance(budget, SimulationBudget)
        assert dynamics == {
            "sat-a": {"model": {"type": "scenario"}},
            "sat-b": {"model": {"type": "scenario"}},
        }
        return _simulation_run(spacecraft, num_points=num_points)

    monkeypatch.setattr(simulation_api, "run_simulation", fake_run_simulation)

    simulation = Simulation(_leo_scenario(), ctx=_ctx())
    simulation.add_spacecraft(Spacecraft("sat-a", mass_kg=500.0), _leo_state())
    simulation.add_spacecraft(Spacecraft("sat-b", mass_kg=600.0), _leo_state())

    outputs = simulation.run(time_span=(0.0, 60.0), num_points=4)

    assert list(outputs.keys()) == ["sat-a", "sat-b"]
    assert outputs["sat-a"].trajectory.n_points == 4
    assert outputs["sat-b"].trajectory.n_points == 4


def test_comms_simulation_surfaces_are_retired():
    assert not hasattr(CommsAnalyzer, "simulate")
    assert not hasattr(CommsAnalyzer, "simulate_network")
    assert not hasattr(_native, "simulate_comms")
    assert not hasattr(_native, "simulate_comms_network")


def test_python_facade_has_component_hook():
    assert hasattr(Simulation, "add_component")
