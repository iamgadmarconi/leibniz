"""Tests for Planner plan/report separation and planner-to-simulation handoff."""

from types import SimpleNamespace

import numpy as np
import pytest

import leibniz._native as _native
import leibniz.api.mission.planner as planner_module
from leibniz.api.runtime.context import Context
from leibniz.api.mission.objectives import (
    ManeuverObjective,
    ObjectiveConstraints,
    circularize,
    constraints,
)
from leibniz.api.mission.planner import (
    BurnTrigger,
    EventTrigger,
    ImpulsiveBurn,
    ManeuverCommand,
    ManeuverPlan,
    Planner,
)
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import Simulation, run_simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState


def _leo_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )


def _leo_spacecraft(name: str = "sat") -> Spacecraft:
    return Spacecraft(name, mass_kg=500.0)


def _leo_state() -> SpacecraftState:
    return SpacecraftState.translational(
        [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        frame="J2000",
        epoch=0.0,
    )


def _ctx() -> Context:
    return Context()


def test_composite_objective_iterable_is_bounded_before_full_materialization():
    objective = ManeuverObjective.set_period(60.0)
    limit = int(_native.MAX_OBJECTIVE_TREE_NODES)
    consumed = 0

    def oversized_objectives():
        nonlocal consumed
        for _ in range(limit + 1):
            consumed += 1
            yield objective
        raise AssertionError("the iterable tail must not be consumed")

    with pytest.raises(ValueError, match="objective sequence size"):
        ManeuverObjective.sequence(oversized_objectives())
    assert consumed == limit + 1


def _dummy_native_plan_result():
    burn = _native.PyImpulsiveBurn(
        dv=[0.0, 0.1, 0.0],
        frame="vnb",
        trigger=_native.PyBurnTrigger.epoch(3000.0),
    )
    native_plan = _native.PyManeuverPlan(
        commands=[_native.PyManeuverCommand.impulsive(burn=burn)]
    )
    return SimpleNamespace(
        plan=native_plan,
        report=SimpleNamespace(
            converged=True,
            recipe_used="hohmann",
            steps=[],
            primer_refined=False,
            diagnostics=None,
            element_targets=None,
            capture_body=None,
        ),
    )


def _dummy_native_plan_result_with_finite_command():
    command = _native.PyManeuverCommand.finite(
        thruster_throttles=[("main", 0.5)],
        trigger=_native.PyBurnTrigger.epoch(120.0),
        frame="vnb",
        guidance="fixed",
        direction=[0.0, 1.0, 0.0],
        throttle=0.25,
        duration_seconds=45.0,
    )
    native_plan = _native.PyManeuverPlan(commands=[command])
    return SimpleNamespace(
        plan=native_plan,
        report=SimpleNamespace(
            converged=True,
            recipe_used="finite-test",
            steps=[],
            primer_refined=False,
            diagnostics={"iterations": 3},
            element_targets=None,
            capture_body="moon",
        ),
    )


def _dummy_native_plan_result_with_scalar_step():
    result = _dummy_native_plan_result()
    result.report.steps = [
        SimpleNamespace(
            label="coast-to-burn",
            plan=result.plan,
            delta_v=0.2,
            command_count=1,
            final_state=[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            final_epoch=3600.0,
            metadata=SimpleNamespace(
                v_inf_departure=[0.1, 0.2, 0.3],
                v_inf_arrival=None,
                c3_departure=12.5,
                v_inf_arrival_mag=None,
                dla=None,
                rla=None,
                e_departure=None,
                b_plane=SimpleNamespace(b_t=1.0, b_r=2.0, b_mag=3.0, theta=4.0),
            ),
        )
    ]
    return result


def _dummy_native_simulation_run(ids: list[str]):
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
    return SimpleNamespace(
        spacecraft=[
            SimpleNamespace(
                id=spacecraft_id,
                trajectory=trajectory,
                maneuver_report=None,
                components={},
                to_dict=lambda spacecraft_id=spacecraft_id: {
                    "id": spacecraft_id,
                    "trajectory": trajectory.to_dict(),
                    "maneuver_report": None,
                    "components": {},
                },
            )
            for spacecraft_id in ids
        ],
        to_dict=lambda: {"spacecraft": []},
    )


class TestPlannerSolve:
    def test_native_objective_boundary_uses_core_domain_invariants(self):
        with pytest.raises(ValueError, match="period"):
            _native.PyManeuverObjective.set_period(-1.0)

        with pytest.raises(ValueError, match="duration"):
            _native.PyManeuverObjective.wait_for_duration(0.0)

        with pytest.raises(ValueError, match="max_burns"):
            _native.PyObjectiveConstraints(max_burns=0)

    def test_objective_helpers_return_python_wrappers_not_native_dtos(self):
        objective = circularize()
        limit = constraints(max_burns=2)

        assert isinstance(objective, ManeuverObjective)
        assert isinstance(objective.native, _native.PyManeuverObjective)
        assert not isinstance(objective, _native.PyManeuverObjective)
        assert isinstance(limit, ObjectiveConstraints)
        assert isinstance(limit.native, _native.PyObjectiveConstraints)
        assert not isinstance(limit, _native.PyObjectiveConstraints)

    def test_objective_helpers_reject_raw_native_dtos(self):
        planner = Planner()
        objective = circularize()
        limit = constraints(max_burns=2)

        with pytest.raises(TypeError):
            ManeuverObjective.sequence([objective.native])

        with pytest.raises(TypeError):
            planner.add_objective(objective.native)

        with pytest.raises(TypeError):
            planner.set_constraints(limit.native)

    def test_add_objective_requires_a_typed_native_objective(self):
        planner = Planner()

        with pytest.raises(TypeError):
            planner.add_objective({"type": "circularize"})

    def test_solve_returns_executable_plan_and_report_separately(self, monkeypatch):
        monkeypatch.setattr(
            _native,
            "plan_objective",
            lambda *args, **kwargs: _dummy_native_plan_result(),
        )

        planner = Planner().add_objective(circularize())
        result = planner.solve(
            _leo_scenario(), _leo_spacecraft(), _leo_state(), ctx=_ctx()
        )

        assert isinstance(result.plan, ManeuverPlan)
        assert result.plan is not result.report
        assert result.report.converged is True
        assert result.report.recipe_used == "hohmann"
        assert result.plan.command_count == 1
        assert len(result.plan.commands) == 1
        assert not hasattr(result.report, "commands")
        assert not hasattr(result.report, "burns")
        assert not hasattr(result.report, "total_delta_v")

    def test_solve_returns_supplied_and_generated_commands_as_one_plan(self):
        planner = (
            Planner()
            .add_impulsive_burn(0.01, 0.0, 0.0, frame="vnb", epoch=10.0)
            .add_objective(circularize())
        )

        result = planner.solve(
            _leo_scenario(), _leo_spacecraft(), _leo_state(), ctx=_ctx()
        )

        assert result.steps[0].label == "Supplied maneuver commands"
        assert result.steps[0].plan.commands[0].delta_v == [0.01, 0.0, 0.0]
        assert result.plan.command_count == sum(
            step.command_count for step in result.steps
        )
        assert result.plan.command_count > 1

    def test_solve_applies_max_burns_to_complete_plan(self):
        planner = (
            Planner()
            .add_impulsive_burn(0.01, 0.0, 0.0, frame="vnb", epoch=10.0)
            .add_objective(circularize())
            .set_constraints(constraints(max_burns=1))
        )

        with pytest.raises(ValueError, match="exceeding max_burns 1"):
            planner.solve(
                _leo_scenario(), _leo_spacecraft(), _leo_state(), ctx=_ctx()
            )

    def test_solve_report_keeps_finite_commands_visible(self, monkeypatch):
        monkeypatch.setattr(
            _native,
            "plan_objective",
            lambda *args, **kwargs: _dummy_native_plan_result_with_finite_command(),
        )

        planner = Planner().add_objective(circularize())
        result = planner.solve(
            _leo_scenario(), _leo_spacecraft(), _leo_state(), ctx=_ctx()
        )

        assert [command.kind for command in result.plan.commands] == ["finite"]
        assert result.report.capture_body == "moon"
        assert result.report.diagnostics == {"iterations": 3}

    def test_solve_requires_canonical_native_report_field(self, monkeypatch):
        native_result = _dummy_native_plan_result()
        delattr(native_result, "report")

        monkeypatch.setattr(
            _native,
            "plan_objective",
            lambda *args, **kwargs: native_result,
        )

        planner = Planner().add_objective(circularize())

        with pytest.raises(AttributeError):
            planner.solve(_leo_scenario(), _leo_spacecraft(), _leo_state(), ctx=_ctx())

    def test_solve_report_steps_preserve_canonical_step_payload(self, monkeypatch):
        monkeypatch.setattr(
            _native,
            "plan_objective",
            lambda *args, **kwargs: _dummy_native_plan_result_with_scalar_step(),
        )

        planner = Planner().add_objective(circularize())
        result = planner.solve(
            _leo_scenario(), _leo_spacecraft(), _leo_state(), ctx=_ctx()
        )

        step = result.steps[0]

        assert step.delta_v == pytest.approx(0.2)
        assert isinstance(step.delta_v, float)
        assert step.command_count == 1
        assert isinstance(step.plan, ManeuverPlan)
        assert step.plan.command_count == 1
        assert step.final_state == [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0]
        assert step.final_epoch == pytest.approx(3600.0)
        assert step.metadata.c3_departure == pytest.approx(12.5)
        assert step.metadata.b_plane.b_t == pytest.approx(1.0)

    def test_solve_wraps_native_planning_result_instead_of_rebuilding_summary_objects(
        self, monkeypatch
    ):
        native_result = _dummy_native_plan_result_with_scalar_step()
        monkeypatch.setattr(
            _native,
            "plan_objective",
            lambda *args, **kwargs: native_result,
        )

        planner = Planner().add_objective(circularize())
        result = planner.solve(
            _leo_scenario(), _leo_spacecraft(), _leo_state(), ctx=_ctx()
        )

        assert result.native is native_result
        assert result.report.native is native_result.report
        assert result.steps[0].native is native_result.report.steps[0]

    def test_solve_passes_typed_planning_request(self, monkeypatch):
        captured: dict[str, object] = {}

        def fake_plan_objective(
            scenario,
            spacecraft,
            state,
            prior_plan,
            objective,
            constraints,
            strategy,
            ctx,
        ):
            captured["scenario"] = scenario
            captured["spacecraft"] = spacecraft
            captured["state"] = state
            captured["prior_plan"] = prior_plan
            captured["objective"] = objective
            captured["constraints"] = constraints
            captured["strategy"] = strategy
            captured["ctx"] = ctx
            return _dummy_native_plan_result()

        monkeypatch.setattr(_native, "plan_objective", fake_plan_objective)

        scenario = _leo_scenario()
        spacecraft = _leo_spacecraft()
        state = _leo_state()
        ctx = _ctx()
        planner = Planner().add_objective(circularize())

        planner.solve(scenario, spacecraft, state, ctx=ctx)

        assert not hasattr(_native, "PyPlanningRequest")
        assert isinstance(captured["scenario"], _native.PyScenarioSpec)
        assert isinstance(captured["spacecraft"], _native.PySpacecraftSpec)
        assert isinstance(captured["state"], _native.PySpacecraftState)
        assert captured["prior_plan"] is None
        assert isinstance(captured["objective"], _native.PyManeuverObjective)
        assert captured["constraints"] is None
        assert captured["strategy"] is None
        assert captured["ctx"] is ctx.native

    def test_manual_burns_build_executable_maneuver_plan(self):
        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)

        plan = planner.maneuver_plan

        assert isinstance(plan, ManeuverPlan)
        assert plan.command_count == 1
        assert len(plan.commands) == 1
        assert isinstance(plan.commands[0], ManeuverCommand)
        assert not isinstance(plan.commands[0], _native.PyManeuverCommand)

    def test_manual_finite_burns_build_native_finite_commands(self):
        planner = Planner()
        planner.add_finite_burn(
            thruster_throttles=[("main", 0.5)],
            frame="vnb",
            epoch=120.0,
            guidance="fixed",
            direction=[0.0, 1.0, 0.0],
            throttle=0.25,
            duration_seconds=45.0,
        )

        assert planner.commands[0].kind == "finite"
        assert isinstance(planner.commands[0], ManeuverCommand)
        assert isinstance(planner.maneuver_plan, ManeuverPlan)

    def test_public_finite_command_forwards_frame_origin_metadata(self, monkeypatch):
        captured: dict[str, object] = {}

        class FakePyManeuverCommand:
            @staticmethod
            def finite(**kwargs):
                captured["kwargs"] = kwargs
                return SimpleNamespace(kind="finite", forwarded=kwargs)

        monkeypatch.setattr(
            planner_module._native, "PyManeuverCommand", FakePyManeuverCommand
        )

        command = ManeuverCommand.finite(
            thruster_throttles=[("main", 0.4)],
            trigger=BurnTrigger.epoch(45.0),
            frame="vnb",
            body="moon",
            frame_origin="body",
            guidance="velocity_aligned",
            throttle=0.3,
            duration_seconds=15.0,
        )

        assert captured["kwargs"]["body"] == "moon"
        assert captured["kwargs"]["frame_origin"] == "body"
        assert command.native.forwarded["body"] == "moon"
        assert command.native.forwarded["frame_origin"] == "body"

    def test_eclipse_trigger_forwards_explicit_sun_argument(self, monkeypatch):
        captured: dict[str, object] = {}

        class FakePyEventTrigger:
            @staticmethod
            def eclipse_entry(body, sun, **kwargs):
                captured["body"] = body
                captured["sun"] = sun
                captured["kwargs"] = kwargs
                return SimpleNamespace(
                    kind="eclipse_entry", body=body, sun=sun, kwargs=kwargs
                )

        monkeypatch.setattr(
            planner_module._native, "PyEventTrigger", FakePyEventTrigger
        )

        trigger = EventTrigger.eclipse_entry(
            "moon",
            "sun",
            occurrence=2,
            offset=30.0,
            window=(10.0, 20.0),
        )

        assert captured["body"] == "moon"
        assert captured["sun"] == "sun"
        assert captured["kwargs"] == {
            "occurrence": 2,
            "offset": 30.0,
            "window": (10.0, 20.0),
        }
        assert trigger.native.sun == "sun"

    def test_public_maneuver_types_wrap_native_dtos(self):
        event = EventTrigger.periapsis()
        burn_trigger = BurnTrigger.event(event)
        burn = ImpulsiveBurn([0.0, 0.1, 0.0], frame="vnb", trigger=burn_trigger)
        command = ManeuverCommand.impulsive(burn)

        assert isinstance(event.native, _native.PyEventTrigger)
        assert isinstance(burn_trigger.native, _native.PyBurnTrigger)
        assert isinstance(burn.native, _native.PyImpulsiveBurn)
        assert isinstance(command.native, _native.PyManeuverCommand)
        assert command.kind == "impulsive"
        assert not isinstance(command, _native.PyManeuverCommand)

    def test_plane_crossing_event_uses_native_validated_normal(self):
        event = EventTrigger.plane_crossing((0.0, 1.0, 0.0))
        assert isinstance(event.native, _native.PyEventTrigger)
        with pytest.raises(ValueError, match="normal"):
            EventTrigger.plane_crossing((0.0, 0.0, 0.0))

    def test_orbital_event_can_bind_explicit_noncentral_body(self):
        event = EventTrigger.periapsis(body="moon")

        assert isinstance(event.native, _native.PyEventTrigger)
        assert "body=moon" in repr(event)

    def test_public_maneuver_types_reject_raw_native_dtos(self):
        planner = Planner()
        event = EventTrigger.periapsis()
        burn_trigger = BurnTrigger.event(event)
        burn = ImpulsiveBurn([0.0, 0.1, 0.0], frame="vnb", trigger=burn_trigger)
        command = ManeuverCommand.impulsive(burn)

        with pytest.raises(TypeError):
            BurnTrigger.event(event.native)

        with pytest.raises(TypeError):
            ImpulsiveBurn([0.0, 0.1, 0.0], frame="vnb", trigger=burn_trigger.native)

        with pytest.raises(TypeError):
            ManeuverCommand.impulsive(burn.native)

        with pytest.raises(TypeError):
            planner.add_command(command.native)


class TestPlannerToSimulation:
    def test_planner_plan_flows_to_spacecraft_lane_without_burn_conversion(
        self, monkeypatch
    ):
        calls: dict[str, object] = {}

        def fake_run_simulation(
            scenario, spacecraft, options, ctx, max_threads=None, budget=None
        ):
            calls["spacecraft"] = spacecraft
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)
        ctx = _ctx()
        simulation = Simulation(_leo_scenario(), ctx=ctx)
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state(), planner=planner)
        result = simulation.run(time_span=(0.0, 1.0), num_points=2)

        assert hasattr(result["sat"], "trajectory")
        assert len(calls["spacecraft"]) == 1
        assert calls["spacecraft"][0].components == []
        assert isinstance(
            calls["spacecraft"][0].dynamics_maneuver_plan,
            _native.PyManeuverPlan,
        )

    def test_add_command_accepts_native_canonical_command_objects(self):
        planner = Planner()
        command = ManeuverCommand.finite(
            thruster_throttles=[("main", 0.4)],
            trigger=BurnTrigger.epoch(45.0),
            frame="vnb",
            guidance="velocity_aligned",
            throttle=0.3,
            duration_seconds=15.0,
        )

        planner.add_command(command)

        assert planner.commands[0].kind == "finite"
        assert planner.has_burns is True

    def test_same_scenario_typed_spec_is_used_for_planning_and_simulation(
        self, monkeypatch
    ):
        original_to_native_spec = Scenario.to_native_spec
        scenario_specs: list[_native.PyScenarioSpec] = []

        def spy_to_native_spec(self):
            spec = original_to_native_spec(self)
            scenario_specs.append(spec)
            return spec

        monkeypatch.setattr(Scenario, "to_native_spec", spy_to_native_spec)
        monkeypatch.setattr(
            _native,
            "plan_objective",
            lambda *args, **kwargs: _dummy_native_plan_result(),
        )
        monkeypatch.setattr(
            _native,
            "run_simulation",
            lambda scenario, spacecraft, options, ctx, max_threads=None, budget=None: (
                _dummy_native_simulation_run([item.id for item in spacecraft])
            ),
        )
        monkeypatch.setattr(
            Spacecraft,
            "to_native_spec",
            lambda self: _native.PySpacecraftSpec(
                name=self.name,
                mass_kg=self.mass_kg,
                area_m2=self.area_m2,
                cd=self.cd,
                cr=self.cr,
            ),
        )

        scenario = _leo_scenario()
        spacecraft = _leo_spacecraft()
        state = _leo_state()
        ctx = _ctx()
        planner = Planner().add_objective(circularize())

        plan_result = planner.solve(scenario, spacecraft, state, ctx=ctx)
        run_simulation(
            scenario,
            [(spacecraft, state)],
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=ctx,
            maneuver_plans={"sat": plan_result.plan},
        )

        assert len(scenario_specs) == 2
        assert all(isinstance(spec, _native.PyScenarioSpec) for spec in scenario_specs)
        assert all(
            'central_body=Some("earth")' in repr(spec) for spec in scenario_specs
        )
        assert all("frame=J2000" in repr(spec) for spec in scenario_specs)


class TestPlannerRecipeListing:
    def test_list_recipes_passes_typed_planning_request(self, monkeypatch):
        captured: dict[str, object] = {}

        def fake_list_available_recipes(
            scenario, spacecraft, state, prior_plan, objective, ctx
        ):
            captured["scenario"] = scenario
            captured["spacecraft"] = spacecraft
            captured["state"] = state
            captured["prior_plan"] = prior_plan
            captured["objective"] = objective
            captured["ctx"] = ctx
            return [
                SimpleNamespace(
                    name="hohmann",
                    description="Two-burn transfer",
                    score=0.9,
                )
            ]

        monkeypatch.setattr(
            _native,
            "list_available_recipes",
            fake_list_available_recipes,
        )

        scenario = _leo_scenario()
        spacecraft = _leo_spacecraft()
        state = _leo_state()
        ctx = _ctx()
        planner = Planner().add_objective(circularize())

        recipes = planner.list_recipes(scenario, spacecraft, state, ctx=ctx)

        assert len(recipes) == 1
        assert recipes[0].name == "hohmann"
        assert not hasattr(_native, "PyPlanningRequest")
        assert isinstance(captured["scenario"], _native.PyScenarioSpec)
        assert isinstance(captured["spacecraft"], _native.PySpacecraftSpec)
        assert isinstance(captured["state"], _native.PySpacecraftState)
        assert captured["prior_plan"] is None
        assert isinstance(captured["objective"], _native.PyManeuverObjective)
        assert captured["ctx"] is ctx.native
