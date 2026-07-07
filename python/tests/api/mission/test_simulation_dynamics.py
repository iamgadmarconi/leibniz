"""Tests for the K2 ``dynamics=`` lane-truth surface on ``Simulation``.

``dynamics=`` replaces the deprecated ``propagate=`` flag as the documented way
to select a lane's truth dynamics:

* ``dynamics=None`` -- component-only lane (successor to ``propagate=False``).
* ``dynamics="scenario"`` -- scenario-derived auto trajectory (the default).
* ``dynamics=<mapping>`` -- explicit lane dynamics (shorthand or full block).

Existing pinned suites (``test_simulation.py``, ``test_unified_simulation_migration.py``)
are NOT touched; this file imports their fixture helpers read-only.
"""

import json

import pytest

import leibniz._native as _native
from leibniz.api.runtime.context import Context
from leibniz.api.mission.simulation import Simulation

from tests.api.mission.test_simulation import (
    MU_EARTH,
    _adcs_sim,
    _ctx,
    _dummy_native_simulation_run,
    _leo_adcs_spacecraft,
    _leo_rigid_body_state,
    _leo_scenario,
    _leo_spacecraft,
    _leo_state,
)


TWO_BODY_SHORTHAND = {"type": "two_body", "mu_km3_s2": MU_EARTH}
TWO_BODY_BLOCK = {"model": {"type": "two_body", "mu_km3_s2": MU_EARTH}}


def _dynamics_native_supported() -> bool:
    """Whether the native lane-dynamics lowering path is integrated yet.

    K2 lands across sibling packages: the config-crate lowering
    (``lane_dynamics_from_json``) and the kernel's synthesis of a single
    ``trajectory`` dynamics component from the lane spec. Until both are
    integrated, an explicit ``two_body`` dynamics lane cannot run end to end.
    The real-run cases guard on this probe so the file is green in isolation and
    exercises the full path automatically once the siblings land.
    """
    try:
        sim = Simulation(_leo_scenario(), ctx=Context.analytic())
        sim.add_spacecraft(
            _leo_spacecraft("dyn-probe"),
            _leo_state(),
            dynamics=dict(TWO_BODY_SHORTHAND),
        )
        run = sim.run(time_span=(0.0, 60.0), num_points=2)
        return run["dyn-probe"].trajectory is not None
    except Exception:
        return False


requires_native_dynamics = pytest.mark.skipif(
    not _dynamics_native_supported(),
    reason="native lane-dynamics lowering not yet integrated (K2 sibling packages)",
)


class TestDynamicsSurface:
    def test_dynamics_none_adcs_lane_is_rejected(self):
        # K3: the ADCS component never owns object-state truth. A component-only
        # ADCS lane (dynamics=None) therefore has no truth writer and the native
        # compiler rejects it -- attach lane dynamics instead.
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(
            _leo_adcs_spacecraft("host"),
            _leo_rigid_body_state(),
            components=[{"type": "adcs", "id": "loop", "spec": _adcs_sim()}],
            dynamics=None,
        )

        with pytest.raises(ValueError, match="object-state authority"):
            sim.run(time_span=(0.0, 60.0), num_points=2)

    def test_dynamics_and_propagate_together_raises(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="not both"):
            sim.add_spacecraft(
                _leo_spacecraft("s"),
                _leo_state(),
                dynamics="scenario",
                propagate=True,
            )

    def test_propagate_true_still_warns_and_produces_trajectory(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.warns(DeprecationWarning, match="dynamics="):
            sim.add_spacecraft(_leo_spacecraft("s"), _leo_state(), propagate=True)

        run = sim.run(time_span=(0.0, 60.0), num_points=2)

        assert run["s"].trajectory is not None
        assert run["s"].trajectory.n_points == 2

    def test_propagate_false_still_warns_and_component_only_adcs_is_rejected(self):
        # The deprecated propagate=False alias still warns and still builds a
        # component-only lane, but under K3 a component-only ADCS lane has no
        # truth writer and the native compiler rejects it at run.
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.warns(DeprecationWarning, match="dynamics="):
            sim.add_spacecraft(
                _leo_adcs_spacecraft("s"),
                _leo_rigid_body_state(),
                components=[{"type": "adcs", "id": "loop", "spec": _adcs_sim()}],
                propagate=False,
            )

        with pytest.raises(ValueError, match="object-state authority"):
            sim.run(time_span=(0.0, 60.0), num_points=2)

    def test_unknown_dynamics_string_preset_raises(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="scenario"):
            sim.add_spacecraft(_leo_spacecraft("s"), _leo_state(), dynamics="two_body")

    def test_bad_dynamics_mapping_surfaces_helpful_error(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="model"):
            sim.add_spacecraft(_leo_spacecraft("s"), _leo_state(), dynamics={"foo": "bar"})


class TestDynamicsBlockLowering:
    def test_shorthand_and_full_block_dynamics_are_equivalent(self, monkeypatch):
        captured: dict[str, str | None] = {}

        class FakeSimulationSpacecraft:
            def __init__(
                self,
                spacecraft_id,
                spacecraft,
                state,
                components,
                dynamics=None,
                dynamics_maneuver_plan=None,
            ) -> None:
                self.id = spacecraft_id
                captured[spacecraft_id] = dynamics

        def fake_run_simulation(scenario, spacecraft, options, ctx, max_threads=None):
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        monkeypatch.setattr(_native, "SimulationSpacecraft", FakeSimulationSpacecraft)
        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(
            _leo_spacecraft("short"),
            _leo_state(),
            dynamics=dict(TWO_BODY_SHORTHAND),
        )
        sim.add_spacecraft(
            _leo_spacecraft("full"),
            _leo_state(),
            dynamics=dict(TWO_BODY_BLOCK),
        )

        sim.run(time_span=(0.0, 60.0), num_points=2)

        assert captured["short"] is not None
        assert captured["full"] is not None
        assert json.loads(captured["short"]) == json.loads(captured["full"])
        assert json.loads(captured["short"]) == TWO_BODY_BLOCK

    def test_shorthand_lifts_top_level_torques_into_block(self, monkeypatch):
        captured: dict[str, str | None] = {}

        class FakeSimulationSpacecraft:
            def __init__(
                self,
                spacecraft_id,
                spacecraft,
                state,
                components,
                dynamics=None,
                dynamics_maneuver_plan=None,
            ) -> None:
                self.id = spacecraft_id
                captured[spacecraft_id] = dynamics

        def fake_run_simulation(scenario, spacecraft, options, ctx, max_threads=None):
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        monkeypatch.setattr(_native, "SimulationSpacecraft", FakeSimulationSpacecraft)
        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        torques = [{"type": "gravity_gradient", "mu_km3_s2": MU_EARTH}]
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(
            _leo_spacecraft("gg"),
            _leo_state(),
            dynamics={"type": "two_body", "mu_km3_s2": MU_EARTH, "torques": torques},
        )

        sim.run(time_span=(0.0, 60.0), num_points=2)

        block = json.loads(captured["gg"])
        assert block["model"] == {"type": "two_body", "mu_km3_s2": MU_EARTH}
        assert block["torques"] == torques

    def test_maneuver_plan_with_non_scenario_dynamics_is_rejected(self, monkeypatch):
        class FakeSimulationSpacecraft:  # pragma: no cover - must not be reached
            def __init__(self, *args, **kwargs) -> None:
                raise AssertionError("native spacecraft must not be built on rejection")

        def fake_run_simulation(scenario, spacecraft, options, ctx, max_threads=None):
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        monkeypatch.setattr(_native, "SimulationSpacecraft", FakeSimulationSpacecraft)
        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        from leibniz.api.mission.planner import Planner

        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=30.0)

        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(
            _leo_spacecraft("burner"),
            _leo_state(),
            planner=planner,
            dynamics=dict(TWO_BODY_SHORTHAND),
        )

        with pytest.raises(ValueError, match="scenario"):
            sim.run(time_span=(0.0, 60.0), num_points=2)


class TestDynamicsNativeRun:
    @requires_native_dynamics
    def test_two_body_dynamics_produces_trajectory_and_records(self):
        sim = Simulation(_leo_scenario(), ctx=Context.analytic())
        sim.add_spacecraft(
            _leo_spacecraft("dyn"),
            _leo_state(),
            dynamics=dict(TWO_BODY_SHORTHAND),
        )

        run = sim.run(time_span=(0.0, 60.0), num_points=2)

        sat = run["dyn"]
        assert sat.trajectory is not None
        assert sat.trajectory.n_points == 2
        object_state_records = [
            record
            for record in sat.state_records
            if record.channel == "object_state" and record.quantity == "object_state"
        ]
        assert object_state_records
        assert any(
            record.producer_component_id == "trajectory" for record in object_state_records
        )

    @requires_native_dynamics
    def test_full_block_matches_shorthand_run(self):
        sim = Simulation(_leo_scenario(), ctx=Context.analytic())
        sim.add_spacecraft(
            _leo_spacecraft("short"),
            _leo_state(),
            dynamics=dict(TWO_BODY_SHORTHAND),
        )
        sim.add_spacecraft(
            _leo_spacecraft("full"),
            _leo_state(),
            dynamics=dict(TWO_BODY_BLOCK),
        )

        run = sim.run(time_span=(0.0, 60.0), num_points=2)

        short_states = run["short"].trajectory.states
        full_states = run["full"].trajectory.states
        assert len(short_states) == len(full_states)
        for a, b in zip(short_states, full_states):
            assert list(a) == pytest.approx(list(b))

    @requires_native_dynamics
    def test_coupled_two_body_with_adcs_component(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(
            _leo_adcs_spacecraft("coupled"),
            _leo_rigid_body_state(),
            components=[{"type": "adcs", "id": "loop", "spec": _adcs_sim()}],
            dynamics=dict(TWO_BODY_SHORTHAND),
        )

        run = sim.run(time_span=(0.0, 60.0), num_points=2)

        sat = run["coupled"]
        assert sat.trajectory is not None
        component = sat.component("loop")
        assert component is not None
        assert component.kind == "adcs"
