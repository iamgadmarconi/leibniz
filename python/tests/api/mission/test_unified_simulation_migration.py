"""Migration tests for the spacecraft-centric simulation API.

These tests sit at the Python facade boundary and document the behavior that
must survive the end-to-end refactor: simulation outputs are keyed by stable
spacecraft id, and comms remains analysis over a completed run output.
"""

from types import SimpleNamespace

import numpy as np

import leibniz._native as _native
from leibniz.api import CommsAnalyzer, Context, Scenario, Simulation, Spacecraft, SpacecraftState
from leibniz.api.comms.specs import (
    Antenna,
    CommsSubsystem,
    DataGeneration,
    GainPattern,
    GroundTerminal,
    LinkSelection,
    Receiver,
    Recorder,
    Transmitter,
)
from leibniz.api.mission.ground_stations import GroundStation
from leibniz.api.mission import simulation as simulation_api


LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]


def _ctx() -> Context:
    return Context()


def _leo_scenario() -> Scenario:
    return Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")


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
        maneuver_report=None,
        provider_cache_stats=SimpleNamespace(sun=None, central_body=None, rotation=None),
        egm_cache_stats=SimpleNamespace(hits=0, misses=0, evictions=0, entries=0),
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
                adcs=None,
                rpo=None,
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


def _patch_comms_lowering(monkeypatch):
    def dummy_native(self):
        return SimpleNamespace()

    for cls in (GroundTerminal, CommsSubsystem, LinkSelection, Recorder, DataGeneration):
        monkeypatch.setattr(cls, "to_native", dummy_native)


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
        adcs=None,
        rpo=None,
        max_threads=None,
    ):
        return _simulation_run(spacecraft, num_points=num_points)

    monkeypatch.setattr(simulation_api, "run_simulation", fake_run_simulation)

    simulation = Simulation(_leo_scenario(), ctx=_ctx())
    simulation.add_spacecraft(Spacecraft("sat-a", mass_kg=500.0), _leo_state())
    simulation.add_spacecraft(Spacecraft("sat-b", mass_kg=600.0), _leo_state())

    outputs = simulation.run(time_span=(0.0, 60.0), num_points=4)

    assert list(outputs.keys()) == ["sat-a", "sat-b"]
    assert outputs["sat-a"].trajectory.n_points == 4
    assert outputs["sat-b"].trajectory.n_points == 4


def test_comms_analysis_consumes_simulation_run_output(monkeypatch):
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
        adcs=None,
        rpo=None,
        max_threads=None,
    ):
        return _simulation_run(spacecraft, num_points=num_points)

    captured = {}
    expected_sim = SimpleNamespace(sample_count=0, total_downlinked_bits=0.0)

    def fake_simulate_comms(trajectory, *args, **kwargs):
        captured["trajectory"] = trajectory
        captured["time_span"] = kwargs["time_span"]
        return expected_sim

    monkeypatch.setattr(simulation_api, "run_simulation", fake_run_simulation)
    monkeypatch.setattr(_native, "simulate_comms", fake_simulate_comms, raising=False)
    _patch_comms_lowering(monkeypatch)

    ctx = _ctx()
    simulation = Simulation(_leo_scenario(), ctx=ctx)
    simulation.add_spacecraft(Spacecraft("comms-sat", mass_kg=500.0), _leo_state())
    outputs = simulation.run(time_span=(0.0, 60.0), num_points=3)
    trajectory = outputs["comms-sat"].trajectory

    result = CommsAnalyzer().simulate(
        trajectory,
        _ground_terminal(),
        _spacecraft_comms(),
        _downlink(),
        Recorder(capacity_bits=1.0e9, initial_fill_bits=0.0),
        DataGeneration.constant_rate(1000.0),
        ctx=ctx,
        time_span=(0.0, 60.0),
        sample_step_s=30.0,
    )

    assert result is expected_sim
    assert captured["trajectory"] is trajectory
    assert captured["time_span"] == (0.0, 60.0)


def test_python_facade_has_mixed_propagation_adcs_hook():
    assert hasattr(Simulation, "add_adcs")
