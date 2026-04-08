"""Tests for Propagator.propagate(), propagate_batch(), and custom-dynamics (integrate_jit)."""

import pytest
import numpy as np

from leibniz.api.scenario import Scenario, TwoBodyDynamics, CustomDynamics
from leibniz.api.spacecraft import Spacecraft
from leibniz.api.propagator import (
    IntegratorConfig,
    AccelerationDiagnosticsConfig,
    Propagator,
    PropagationResult,
    _scenario_to_native,
    _spacecraft_to_native,
)
from leibniz.core.errors import ValidationError

# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

MU_EARTH = 398600.4418  # km^3/s^2

LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]  # ~300 km circular LEO
ONE_ORBIT = 2 * np.pi * np.sqrt(6678.0**3 / MU_EARTH)  # period ~5580 s


def _leo_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )


def _leo_spacecraft(name: str = "sat") -> Spacecraft:
    sc = Spacecraft(name, mass_kg=500.0, area_m2=10.0)
    sc.set_state(LEO_STATE, epoch=0.0)
    return sc


# ---------------------------------------------------------------------------
# IntegratorConfig validation
# ---------------------------------------------------------------------------


class TestIntegratorConfig:
    def test_defaults(self):
        cfg = IntegratorConfig()
        assert cfg.method == "dop853"
        assert cfg.rtol == 1e-12
        assert cfg.atol == 1e-12
        assert cfg.order == 4

    def test_negative_rtol_raises(self):
        with pytest.raises(ValidationError, match="rtol"):
            IntegratorConfig(rtol=-1.0)

    def test_negative_atol_raises(self):
        with pytest.raises(ValidationError, match="atol"):
            IntegratorConfig(atol=-1.0)

    def test_bad_max_step_raises(self):
        with pytest.raises(ValidationError, match="max_step"):
            IntegratorConfig(max_step=0.0)

    def test_bad_max_steps_raises(self):
        with pytest.raises(ValidationError, match="max_steps"):
            IntegratorConfig(max_steps=0)

    def test_bad_order_raises(self):
        with pytest.raises(ValidationError, match="order"):
            IntegratorConfig(order=3)


# ---------------------------------------------------------------------------
# AccelerationDiagnosticsConfig validation
# ---------------------------------------------------------------------------


class TestAccelDiagConfig:
    def test_defaults(self):
        cfg = AccelerationDiagnosticsConfig()
        assert cfg.enabled is False
        assert cfg.max_points == 4000

    def test_zero_max_points_raises(self):
        with pytest.raises(ValidationError, match="max_points"):
            AccelerationDiagnosticsConfig(max_points=0)


# ---------------------------------------------------------------------------
# _scenario_to_native / _spacecraft_to_native helpers
# ---------------------------------------------------------------------------


class TestNativeConversion:
    def test_scenario_to_native_two_body(self):
        scenario = _leo_scenario()
        spec = _scenario_to_native(scenario)
        assert spec is not None

    def test_scenario_no_dynamics_raises(self):
        scenario = Scenario(epoch=0.0).add_body("earth")
        with pytest.raises(ValidationError, match="no dynamics"):
            _scenario_to_native(scenario)

    def test_spacecraft_to_native(self):
        sc = _leo_spacecraft()
        spec = _spacecraft_to_native(sc)
        assert spec is not None

    def test_spacecraft_no_state_raises(self):
        sc = Spacecraft("empty")
        with pytest.raises(ValidationError, match="no state"):
            _spacecraft_to_native(sc)


# ---------------------------------------------------------------------------
# Propagator.propagate() — single spacecraft, two-body
# ---------------------------------------------------------------------------


class TestPropagate:
    def test_basic_two_body(self):
        prop = Propagator()
        result = prop.propagate(_leo_scenario(), _leo_spacecraft(), time_span=(0, ONE_ORBIT))

        assert isinstance(result, PropagationResult)
        assert result.trajectory.n_points > 0

    def test_returns_correct_point_count(self):
        prop = Propagator()
        result = prop.propagate(
            _leo_scenario(), _leo_spacecraft(),
            time_span=(0, ONE_ORBIT), num_points=200,
        )
        assert result.trajectory.n_points == 200

    def test_orbit_closes(self):
        prop = Propagator()
        result = prop.propagate(
            _leo_scenario(), _leo_spacecraft(),
            time_span=(0, ONE_ORBIT), num_points=500,
        )
        states = np.asarray(result.trajectory.states)
        initial = states[0]
        final = states[-1]
        np.testing.assert_allclose(initial[:3], final[:3], atol=1.0)
        np.testing.assert_allclose(initial[3:], final[3:], atol=1e-3)

    def test_repr(self):
        prop = Propagator()
        assert "dop853" in repr(prop)

    def test_propagation_result_repr(self):
        prop = Propagator()
        result = prop.propagate(
            _leo_scenario(), _leo_spacecraft(),
            time_span=(0, 3600), num_points=50,
        )
        r = repr(result)
        assert "50 points" in r
        assert "no diagnostics" in r


# ---------------------------------------------------------------------------
# Propagator.propagate_batch() — multiple spacecraft
# ---------------------------------------------------------------------------


class TestPropagateBatch:
    def test_batch_two_spacecraft(self):
        prop = Propagator()
        sc1 = _leo_spacecraft("sat-1")
        sc2 = _leo_spacecraft("sat-2")
        results = prop.propagate_batch(
            _leo_scenario(), [sc1, sc2],
            time_span=(0, 3600), num_points=100,
        )
        assert len(results) == 2
        for r in results:
            assert isinstance(r, PropagationResult)
            assert r.trajectory.n_points == 100

    def test_empty_list_returns_empty(self):
        prop = Propagator()
        results = prop.propagate_batch(
            _leo_scenario(), [],
            time_span=(0, 3600),
        )
        assert results == []

    def test_burns_length_mismatch_raises(self):
        prop = Propagator()
        sc = _leo_spacecraft()
        with pytest.raises(ValidationError, match="burns_per_spacecraft length"):
            prop.propagate_batch(
                _leo_scenario(), [sc],
                time_span=(0, 3600),
                burns_per_spacecraft=[None, None],
            )


# ---------------------------------------------------------------------------
# Propagator — custom dynamics via integrate_jit
# ---------------------------------------------------------------------------


class TestCustomDynamics:
    def test_simple_harmonic_oscillator(self):
        scenario = Scenario(epoch=0.0)
        scenario._dynamics = CustomDynamics(
            equations=["y[2]", "y[3]", "-y[0]", "-y[1]"],
            constants={},
        )
        # 4 equations → 4-dimensional state (x, y, vx, vy)
        sc = Spacecraft("osc")
        sc.set_state([1.0, 0.0, 0.0, 1.0])

        prop = Propagator()
        result = prop.propagate(
            scenario, sc,
            time_span=(0, 2 * np.pi), num_points=200,
        )
        assert result.trajectory.n_points == 200
        states = np.asarray(result.trajectory.states)
        np.testing.assert_allclose(states[0, :2], states[-1, :2], atol=0.05)


# ---------------------------------------------------------------------------
# Propagator — model introspection
# ---------------------------------------------------------------------------


class TestModelIntrospection:
    def test_list_models_returns_list(self):
        models = Propagator.list_models()
        assert isinstance(models, list)
        assert len(models) > 0

    def test_validate_equations_valid(self):
        Propagator.validate_equations(["y[2]", "y[3]", "-y[0]", "-y[1]"])

    def test_validate_equations_invalid(self):
        with pytest.raises(Exception):
            Propagator.validate_equations(["bad_syntax!!!"])
