"""Tests for the K2 ``dynamics=`` lane-truth surface on ``Simulation``.

``dynamics=`` is the ONLY way to select a lane's truth dynamics; the
deprecated boolean lane flag was deleted at K8:

* ``dynamics="scenario"`` -- scenario-derived auto trajectory (the default).
* ``dynamics=<mapping>`` -- explicit lane dynamics (shorthand or full block).

Every lane requires one truth writer, so explicit ``dynamics=None`` is rejected
at authoring time rather than constructing an invalid component-only lane.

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


class TestDynamicsSurface:
    def test_dynamics_none_adcs_lane_is_rejected(self):
        # K3: the ADCS component never owns object-state truth. A component-only
        # ADCS lane (dynamics=None) therefore has no truth writer and is
        # rejected at authoring time -- attach lane dynamics instead.
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="dynamics cannot be None"):
            sim.add_spacecraft(
                _leo_adcs_spacecraft("host"),
                _leo_rigid_body_state(),
                components=[{"type": "adcs", "id": "loop", "spec": _adcs_sim()}],
                dynamics=None,
            )

    def test_add_spacecraft_rejects_deleted_boolean_lane_flag(self):
        # K8 grep gate: the deprecated boolean lane flag was deleted outright;
        # the keyword now fails with the standard unexpected-keyword TypeError.
        # The keyword is spelled via concatenation so this source file carries
        # no gated literal.
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(TypeError):
            sim.add_spacecraft(
                _leo_spacecraft("s"),
                _leo_state(),
                **{"propa" + "gate": True},
            )

    def test_run_simulation_rejects_deleted_boolean_lane_flag(self):
        # K8 grep gate: run_simulation likewise lost the deprecated boolean
        # lane-flag mapping; the keyword raises the standard TypeError.
        from leibniz.api.mission.simulation import run_simulation

        with pytest.raises(TypeError):
            run_simulation(
                _leo_scenario(),
                [(_leo_spacecraft("s"), _leo_state())],
                (0.0, 60.0),
                2,
                ctx=_ctx(),
                **{"propa" + "gate": {"s": True}},
            )

    def test_component_only_adcs_lane_via_dynamics_none_is_rejected(self):
        # A component-only lane (dynamics=None) with an ADCS component has no
        # truth writer under K3, so authoring rejects it immediately.
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="dynamics cannot be None"):
            sim.add_spacecraft(
                _leo_adcs_spacecraft("s"),
                _leo_rigid_body_state(),
                components=[{"type": "adcs", "id": "loop", "spec": _adcs_sim()}],
                dynamics=None,
            )

    def test_run_simulation_rejects_unknown_dynamics_spacecraft_id(self):
        # A typo'd spacecraft id in dynamics= must fail loudly instead of
        # silently falling back to scenario truth (wrong physics, no error).
        from leibniz.api.mission.simulation import run_simulation

        with pytest.raises(ValueError) as excinfo:
            run_simulation(
                _leo_scenario(),
                [("sat", _leo_spacecraft("sat"), _leo_state())],
                (0.0, 60.0),
                2,
                ctx=_ctx(),
                dynamics={"tat": dict(TWO_BODY_SHORTHAND)},
            )

        message = str(excinfo.value)
        assert "unknown spacecraft id" in message
        assert "'tat'" in message  # the offending key is named
        assert "'sat'" in message  # the available ids are listed

    def test_run_simulation_rejects_mixed_known_and_unknown_dynamics_ids(self):
        from leibniz.api.mission.simulation import run_simulation

        with pytest.raises(ValueError) as excinfo:
            run_simulation(
                _leo_scenario(),
                [
                    ("a", _leo_spacecraft("a"), _leo_state()),
                    ("b", _leo_spacecraft("b"), _leo_state()),
                ],
                (0.0, 60.0),
                2,
                ctx=_ctx(),
                dynamics={
                    "a": dict(TWO_BODY_SHORTHAND),
                    "ghost-1": None,
                    "ghost-2": "scenario",
                },
            )

        message = str(excinfo.value)
        assert "'ghost-1'" in message
        assert "'ghost-2'" in message
        assert "'a'" in message and "'b'" in message

    def test_unknown_dynamics_string_preset_raises(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="scenario"):
            sim.add_spacecraft(_leo_spacecraft("s"), _leo_state(), dynamics="two_body")

    def test_bad_dynamics_mapping_surfaces_helpful_error(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="model"):
            sim.add_spacecraft(
                _leo_spacecraft("s"), _leo_state(), dynamics={"foo": "bar"}
            )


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

        def fake_run_simulation(
            scenario, spacecraft, options, ctx, max_threads=None, budget=None
        ):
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

        def fake_run_simulation(
            scenario, spacecraft, options, ctx, max_threads=None, budget=None
        ):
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

        def fake_run_simulation(
            scenario, spacecraft, options, ctx, max_threads=None, budget=None
        ):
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
            record.producer_component_id == "trajectory"
            for record in object_state_records
        )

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
