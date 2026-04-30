import inspect

import leibniz._native as _native
import pytest
from leibniz.api.mission import constellation
from leibniz.api.mission.scenario import _catalog_context
from leibniz.api.mission.scenario import Scenario


def test_cr3bp_builder_keeps_world_membership_explicit_for_named_systems():
    scenario = Scenario().set_cr3bp("earth_moon")

    assert scenario.body_names == []

    spec = scenario.to_native_spec()

    assert isinstance(spec, _native.PyScenarioSpec)
    assert spec.dynamics.kind == "cr3bp"


def test_cr3bp_builder_keeps_world_membership_explicit_for_typed_systems():
    scenario = Scenario().set_cr3bp(
        _native.Cr3bpSystem(
            "mars",
            "phobos",
            mu_primary=42828.375816,
            mu_secondary=0.0007112,
            distance_scale_km=9376.0,
        )
    )

    assert scenario.body_names == []

    spec = scenario.to_native_spec()

    assert isinstance(spec, _native.PyScenarioSpec)
    assert spec.dynamics.kind == "cr3bp"


def test_native_scenario_spec_no_longer_accepts_nbody_epoch_alias():
    with pytest.raises(TypeError):
        _native.PyScenarioSpec(
            dynamics=_native.PyDynamicsSpec.n_body(),
            body_names=["earth", "moon"],
            nbody_epoch=0.0,
            epoch_et=0.0,
            central_body="earth",
            frame="J2000",
        )


def test_nbody_builder_uses_canonical_n_body_identifier():
    scenario = Scenario(epoch=0.0).add_body("earth", central=True).add_body("moon").set_nbody()

    assert scenario.dynamics is not None
    assert scenario.dynamics.type == "n_body"


def test_scenario_canonicalizes_body_names_at_python_boundary():
    scenario = (
        Scenario(epoch=0.0)
        .add_body("Earth Orbit", central=True)
        .set_two_body(body="Earth Orbit")
        .add_drag("Earth Orbit", atmosphere="nrlmsis21")
    )

    assert scenario.body_names == ["earth_orbit"]
    assert scenario.central_body == "earth_orbit"

    spec = scenario.to_native_spec()

    assert isinstance(spec, _native.PyScenarioSpec)
    assert 'central_body=Some("earth_orbit")' in repr(spec)


def test_set_central_body_is_declarative_and_order_agnostic():
    scenario = Scenario(epoch=0.0).set_central_body("Earth")

    assert scenario.central_body == "earth"
    assert scenario.body_names == []

    spec = scenario.set_nbody().to_native_spec()

    assert isinstance(spec, _native.PyScenarioSpec)
    assert 'central_body=Some("earth")' in repr(spec)


def test_set_two_body_keeps_body_selection_symbolic_without_python_world_validation():
    scenario = Scenario(epoch=0.0).set_two_body(body="Earth")

    assert scenario.dynamics is not None
    assert scenario.dynamics.type == "two_body"
    assert scenario.central_body == "earth"
    assert scenario.body_names == []

    spec = scenario.to_native_spec()

    assert isinstance(spec, _native.PyScenarioSpec)
    assert 'central_body=Some("earth")' in repr(spec)


def test_set_two_body_without_body_defers_missing_central_body_validation():
    scenario = Scenario(epoch=0.0).set_two_body()

    assert scenario.dynamics is not None
    assert scenario.dynamics.type == "two_body"
    assert scenario.central_body is None

    spec = scenario.to_native_spec()

    assert isinstance(spec, _native.PyScenarioSpec)
    assert "central_body=None" in repr(spec)


def test_set_nbody_defers_epoch_and_body_membership_validation_to_native_core():
    scenario = Scenario().set_nbody()

    assert scenario.dynamics is not None
    assert scenario.dynamics.type == "n_body"
    assert scenario.body_names == []
    assert scenario.epoch is None

    spec = scenario.to_native_spec()

    assert isinstance(spec, _native.PyScenarioSpec)
    assert spec.dynamics.kind == "n_body"


def test_declarative_perturbations_are_not_dropped_when_python_body_membership_is_unset():
    scenario = Scenario(epoch=0.0).set_two_body(body="earth").add_drag("earth")

    perturbations = scenario.perturbations

    assert len(perturbations) == 1
    assert isinstance(perturbations[0], _native.ScenarioAtmosphericDrag)


def test_add_drag_is_declarative_only_and_does_not_expose_weather_policy():
    parameter_names = inspect.signature(Scenario.add_drag).parameters
    for name in (
        "f107",
        "f107a",
        "ap",
        "ap_history",
        "weather_sample_times",
        "f107_series",
        "f107a_series",
        "ap_series_flat",
    ):
        assert name not in parameter_names

    scenario = (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
        .add_drag("earth", atmosphere="nrlmsis21")
    )

    perturbations = scenario.perturbations

    assert len(perturbations) == 1
    assert isinstance(perturbations[0], _native.ScenarioAtmosphericDrag)


def test_add_gravity_egm2008_uses_spherical_harmonics_transport():
    scenario = (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
        .add_gravity("earth", model="egm2008", degree=8, order=6)
    )

    perturbations = scenario.perturbations

    assert len(perturbations) == 1
    assert isinstance(perturbations[0], _native.ScenarioSphericalHarmonics)


def test_nbody_builder_does_not_duplicate_world_metadata_on_python_dynamics():
    scenario = Scenario(epoch=0.0).add_body("earth", central=True).add_body("moon").set_nbody()

    assert scenario.dynamics is not None
    assert not hasattr(scenario.dynamics, "bodies")
    assert not hasattr(scenario.dynamics, "epoch")
    assert not hasattr(scenario.dynamics, "frame")


def test_catalog_context_uses_cached_python_context_facade():
    first = _catalog_context()
    second = _catalog_context()

    assert hasattr(first, "native")
    assert first is second


def test_constellation_body_helper_uses_shared_catalog_context_facade():
    source = inspect.getsource(constellation._body)

    assert "_native.Context()" not in source
