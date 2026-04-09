import leibniz._native as _native
from leibniz.api.scenario import Scenario


def test_cr3bp_builder_populates_world_membership_before_native_conversion():
    scenario = Scenario().set_cr3bp("earth_moon")

    assert scenario.body_names == ["earth", "moon"]

    spec = scenario.to_native_spec()

    assert isinstance(spec, _native.PyScenarioSpec)
    assert spec.dynamics.kind == "cr3bp"
