import inspect

import leibniz._native as _native
import pytest
from leibniz.api.mission import constellation
from leibniz.api.mission.simulation import Simulation
from leibniz.api.runtime.context import Context
from leibniz.api.mission.scenario import Scenario


def _analytic_body_elements() -> dict[str, float]:
    return {
        "sma_au": 1.2,
        "ecc": 0.1,
        "inc_deg": 5.0,
        "raan_deg": 40.0,
        "aop_deg": 10.0,
        "mean_anomaly_deg": 20.0,
    }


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
    scenario = (
        Scenario(epoch=0.0).add_body("earth", central=True).add_body("moon").set_nbody()
    )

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


def test_scenario_uses_native_body_key_whitespace_canonicalization():
    scenario = Scenario().add_body("  Earth\t  Orbit  ")

    assert scenario.body_names == ["earth_orbit"]


def test_scenario_rejects_empty_body_identity():
    with pytest.raises(ValueError, match="non-empty"):
        Scenario().add_body(" \t ")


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


def test_add_gravity_egm2008_rejects_degree_above_native_execution_ceiling():
    with pytest.raises(ValueError, match="execution ceiling of 360"):
        Scenario().add_gravity("earth", model="egm2008", degree=361, order=8)


def test_add_gravity_egm2008_rejects_order_above_degree_without_clamping():
    with pytest.raises(ValueError, match="order 9.*degree 8"):
        Scenario().add_gravity("earth", model="egm2008", degree=8, order=9)


def test_nbody_builder_does_not_duplicate_world_metadata_on_python_dynamics():
    scenario = (
        Scenario(epoch=0.0).add_body("earth", central=True).add_body("moon").set_nbody()
    )

    assert scenario.dynamics is not None
    assert not hasattr(scenario.dynamics, "bodies")
    assert not hasattr(scenario.dynamics, "epoch")
    assert not hasattr(scenario.dynamics, "frame")


def test_hamiltonian_runtime_layout_is_rejected_before_scenario_transport():
    scenario = Scenario(frame="CANONICAL").set_hamiltonian(
        [[[0.0]]] * 6,
        [[1]],
    )

    with pytest.raises(ValueError, match="explicit exponents sum"):
        scenario.to_native_spec()


def test_scenario_uses_its_explicit_context_for_body_queries():
    ctx = Context.analytic()
    scenario = Scenario(ctx=ctx).add_body("earth")

    assert scenario.context is ctx
    assert scenario.get_body("earth") is not None


def test_default_context_is_safe_analytic_and_advertises_no_spice_capabilities():
    assert Context().capabilities == frozenset()


def test_scenario_sees_custom_bodies_from_its_explicit_context():
    ctx = Context.analytic()
    key = ctx.add_body_from_elements(
        "Scenario Custom Body",
        elements=_analytic_body_elements(),
        epoch_et=0.0,
        mu_km3_s2=1.0,
        radius_km=2.0,
    )
    scenario = Scenario(ctx=ctx).add_body(key)

    assert scenario.get_body(key).radius_km == 2.0


def test_simulations_bind_shared_scenario_to_isolated_contexts():
    ctx_a = Context.analytic()
    ctx_b = Context.analytic()
    key_a = ctx_a.add_body_from_elements(
        "Shared Context Probe",
        elements=_analytic_body_elements(),
        epoch_et=0.0,
        radius_km=1.0,
    )
    key_b = ctx_b.add_body_from_elements(
        "Shared Context Probe",
        elements=_analytic_body_elements(),
        epoch_et=0.0,
        radius_km=2.0,
    )
    assert key_a == key_b

    source = Scenario().add_body(key_a)
    source_context = source.context
    simulation_a = Simulation(source, ctx=ctx_a)
    simulation_b = Simulation(source, ctx=ctx_b)

    assert source.context is source_context
    assert simulation_a.scenario is not source
    assert simulation_b.scenario is not source
    assert simulation_a.scenario is not simulation_b.scenario
    assert simulation_a.scenario.context is ctx_a
    assert simulation_b.scenario.context is ctx_b
    assert simulation_a.scenario.get_body(key_a).radius_km == 1.0
    assert simulation_b.scenario.get_body(key_b).radius_km == 2.0


def test_constellation_body_helper_accepts_explicit_context():
    source = inspect.getsource(constellation._body)

    assert "ctx or Context.analytic()" in source
