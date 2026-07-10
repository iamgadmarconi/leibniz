from types import SimpleNamespace

import pytest

import leibniz.api.analysis.coverage as coverage_module
import leibniz.api.dynamics.cr3bp as cr3bp_module
import leibniz.api.mission.simulation as simulation_module


_FALSY_WRONG_TYPES = ([], {}, 0, False, "")


class _Scenario:
    def with_context(self, _ctx):
        return self

    def to_native_spec(self):
        return "scenario"


class _Spacecraft:
    name = "sat"

    def to_native_spec(self):
        return "spacecraft"


class _State:
    state_vector = (0.0,) * 6

    def to_native_state(self):
        return "state"


class TestSimulationPresenceDefaults:
    def test_optional_defaults_apply_only_to_none(self, monkeypatch):
        captured: list[dict[str, object]] = []

        def fake_build_options(
            time_span,
            num_points,
            *,
            config,
            diagnostics,
            event,
        ):
            captured.append(
                {
                    "time_span": time_span,
                    "num_points": num_points,
                    "config": config,
                    "diagnostics": diagnostics,
                    "event": event,
                }
            )
            return "options"

        monkeypatch.setattr(
            simulation_module,
            "_build_native_options",
            fake_build_options,
        )
        monkeypatch.setattr(
            simulation_module,
            "_invoke_native_simulation",
            lambda *args: SimpleNamespace(
                spacecraft=[],
                schema_version="1",
                time_grid_s=[],
            ),
        )
        monkeypatch.setattr(
            simulation_module._native,
            "validate_simulation_work",
            lambda *args: None,
        )
        monkeypatch.setattr(
            simulation_module,
            "_native_spacecraft_object",
            lambda **kwargs: "spacecraft",
        )

        base = {
            "scenario": _Scenario(),
            "spacecraft": [(_Spacecraft(), _State())],
            "time_span": (0.0, 1.0),
            "num_points": 2,
            "ctx": SimpleNamespace(native="ctx"),
        }
        simulation_module.run_simulation(
            **base,
            config=None,
            maneuver_plans=None,
            components=None,
            dynamics=None,
        )
        simulation_module.run_simulation(
            **base,
            config=None,
            maneuver_plans={},
            components={},
            dynamics={},
        )
        assert all(
            isinstance(call["config"], simulation_module.IntegratorConfig)
            for call in captured
        )
        assert all(call["diagnostics"] is None for call in captured)

        for argument in ("maneuver_plans", "components", "dynamics"):
            for wrong_value in ([], 0, False, ""):
                with pytest.raises(TypeError, match=argument):
                    simulation_module.run_simulation(
                        **base,
                        **{argument: wrong_value},
                    )

        for wrong_value in _FALSY_WRONG_TYPES:
            with pytest.raises(TypeError, match="config"):
                simulation_module.run_simulation(
                    **base,
                    config=wrong_value,
                )
            with pytest.raises(TypeError, match="config"):
                simulation_module.Simulation(
                    _Scenario(),
                    ctx=SimpleNamespace(),
                    config=wrong_value,
                )
            with pytest.raises(TypeError, match="diagnostics"):
                simulation_module.run_simulation(
                    **base,
                    diagnostics=wrong_value,
                )

        simulation = simulation_module.Simulation(
            _Scenario(),
            ctx=SimpleNamespace(),
            config=None,
        )
        simulation.add_spacecraft(_Spacecraft(), _State(), components=[])
        assert simulation._components["sat"] == []
        simulation.add_component("sat", "adcs", {}, spec_kwargs={})
        assert simulation._components["sat"][-1]["spec_kwargs"] == {}

        for wrong_value in ({}, 0, False, ""):
            invalid = simulation_module.Simulation(
                _Scenario(),
                ctx=SimpleNamespace(),
            )
            with pytest.raises(TypeError, match="components"):
                invalid.add_spacecraft(
                    _Spacecraft(),
                    _State(),
                    components=wrong_value,
                )

        for wrong_value in ([], 0, False, ""):
            with pytest.raises(TypeError, match="spec_kwargs"):
                simulation.add_component(
                    "sat",
                    "adcs",
                    {},
                    spec_kwargs=wrong_value,
                )

        with pytest.raises(TypeError, match="diagnostics"):
            simulation.run((0.0, 1.0), num_points=2, diagnostics=False)


class TestCoveragePresenceDefaults:
    def test_optional_defaults_apply_only_to_none(self, monkeypatch):
        captured: list[dict[str, object]] = []

        class FakeCoverageGrid:
            def __init__(self, *, lat_bounds, lon_bounds, resolution_deg):
                captured.append(
                    {
                        "lat_bounds": lat_bounds,
                        "lon_bounds": lon_bounds,
                        "resolution_deg": resolution_deg,
                    }
                )

        monkeypatch.setattr(coverage_module._native, "CoverageGrid", FakeCoverageGrid)
        monkeypatch.setattr(
            coverage_module._native,
            "compute_scenario_coverage_grid",
            lambda *args, **kwargs: "coverage",
        )
        analyzer = coverage_module.CoverageAnalyzer()
        call = {
            "trajectory": "trajectory",
            "instrument": SimpleNamespace(to_native=lambda: "instrument"),
            "reference_body": "earth",
            "scenario": SimpleNamespace(to_native_spec=lambda: "scenario"),
            "ctx": SimpleNamespace(native="ctx"),
        }

        assert analyzer.coverage_grid(**call, grid=None) == "coverage"
        assert captured == [
            {
                "lat_bounds": [-90.0, 90.0],
                "lon_bounds": [-180.0, 180.0],
                "resolution_deg": 1.0,
            }
        ]

        for wrong_value in _FALSY_WRONG_TYPES:
            with pytest.raises(TypeError, match="grid"):
                analyzer.coverage_grid(**call, grid=wrong_value)


class TestCr3bpPresenceDefaults:
    def test_optional_defaults_apply_only_to_none(self, monkeypatch):
        manifold_configs: list[cr3bp_module.CR3BPManifoldConfig] = []
        connection_configs: dict[str, object] = {}

        monkeypatch.setattr(
            cr3bp_module,
            "_make_orbit_seed",
            lambda *args: object(),
        )

        def fake_manifold_config(config):
            manifold_configs.append(config)
            return config

        def fake_section_config(section, search):
            connection_configs["section"] = section
            connection_configs["search"] = search
            return object()

        monkeypatch.setattr(
            cr3bp_module,
            "_make_manifold_config",
            fake_manifold_config,
        )
        monkeypatch.setattr(
            cr3bp_module,
            "_make_section_config",
            fake_section_config,
        )
        monkeypatch.setattr(
            cr3bp_module._native,
            "generate_cr3bp_manifold",
            lambda *args: "manifold",
        )
        monkeypatch.setattr(
            cr3bp_module._native,
            "generate_cr3bp_heteroclinic_connections",
            lambda *args: "connections",
        )

        model = cr3bp_module.CR3BP("earth_moon")
        assert model.manifold(config=None) == "manifold"
        assert isinstance(manifold_configs[-1], cr3bp_module.CR3BPManifoldConfig)

        for wrong_value in _FALSY_WRONG_TYPES:
            with pytest.raises(TypeError, match="config"):
                model.manifold(config=wrong_value)

        assert (
            model.heteroclinic_connections(
                ctx=SimpleNamespace(native="ctx"),
                source_seed=None,
                target_seed=None,
                source_manifold=None,
                target_manifold=None,
                section=None,
                search=None,
            )
            == "connections"
        )
        source_manifold, target_manifold = manifold_configs[-2:]
        assert source_manifold.stable is False
        assert source_manifold.direction == "negative"
        assert target_manifold.stable is True
        assert target_manifold.direction == "positive"
        assert isinstance(
            connection_configs["section"],
            cr3bp_module.CR3BPSectionConfig,
        )
        assert isinstance(
            connection_configs["search"],
            cr3bp_module.CR3BPSearchConfig,
        )

        for argument in (
            "source_seed",
            "target_seed",
            "source_manifold",
            "target_manifold",
            "section",
            "search",
        ):
            for wrong_value in _FALSY_WRONG_TYPES:
                with pytest.raises(TypeError, match=argument):
                    model.heteroclinic_connections(
                        ctx=SimpleNamespace(native="ctx"),
                        **{argument: wrong_value},
                    )
