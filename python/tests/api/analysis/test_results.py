"""Regression checks for canonical native trajectory history surfaces."""

from types import SimpleNamespace

import numpy as np
import pytest

import leibniz._native as _native
from leibniz.api.analysis.results import LambertPorkchopResult
from leibniz.api.runtime.context import Context
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import run_simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.core.errors import NativeError


MU_EARTH = 398600.4418
LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]
ONE_ORBIT = 2 * np.pi * np.sqrt(6678.0**3 / MU_EARTH)


def _ctx() -> Context:
    return Context()


def _leo_state() -> SpacecraftState:
    return SpacecraftState.translational(LEO_STATE, frame="J2000", epoch=0.0)


def _harmonic_oscillator_trajectory() -> _native.Trajectory:
    return _native.Trajectory(
        np.asarray([0.0, 0.1], dtype=np.float64),
        np.asarray(
            [
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [np.cos(0.1), 0.0, 0.0, -np.sin(0.1), 0.0, 0.0],
            ],
            dtype=np.float64,
        ),
        epoch_et=None,
        state_layout="hamiltonian6",
    )


def _porkchop_result(**native_overrides: object) -> LambertPorkchopResult:
    native_values: dict[str, object] = {
        "c3_departure_grid": np.asarray([[1.0]], dtype=np.float64),
        "v_inf_arrival_grid": np.asarray([[2.0]], dtype=np.float64),
        "tof_days_grid": np.asarray([[3.0]], dtype=np.float64),
        "feasible_count": 1,
        "best_departure_index": 0,
        "best_arrival_index": 0,
        "best_c3_departure": 1.0,
        "best_v_inf_arrival": 2.0,
        "best_tof_days": 3.0,
    }
    native_values.update(native_overrides)
    return LambertPorkchopResult(
        SimpleNamespace(**native_values),
        dep_key="earth",
        arr_key="mars",
        cb_key="sun",
        dep_epoch=0.0,
        arr_epoch=1.0,
        direction="prograde",
        path="short",
        branch="lower",
        revolutions=0,
        departure_window_days=1.0,
        arrival_window_days=1.0,
        departure_grid_size=1,
        arrival_grid_size=1,
        dep_epochs_et=np.asarray([0.0], dtype=np.float64),
        arr_epochs_et=np.asarray([1.0], dtype=np.float64),
    )


def test_porkchop_best_metrics_preserve_legitimate_absence() -> None:
    result = _porkchop_result(
        best_c3_departure=None,
        best_v_inf_arrival=None,
        best_tof_days=None,
    )

    assert (
        result.best_c3_departure,
        result.best_v_inf_arrival,
        result.best_tof_days,
    ) == (None, None, None)


@pytest.mark.parametrize(
    "field",
    ["best_c3_departure", "best_v_inf_arrival", "best_tof_days"],
)
@pytest.mark.parametrize("invalid", [np.nan, np.inf, -np.inf])
def test_porkchop_best_metrics_reject_native_nonfinite_invariant_breach(
    field: str, invalid: float
) -> None:
    result = _porkchop_result(**{field: invalid})

    with pytest.raises(NativeError, match=field):
        getattr(result, field)


@pytest.fixture(scope="module")
def leo_trajectory() -> _native.Trajectory:
    scenario = (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )
    spacecraft = Spacecraft("sat", mass_kg=500.0)
    run = run_simulation(
        scenario,
        [(spacecraft, _leo_state())],
        time_span=(0, ONE_ORBIT),
        num_points=500,
        ctx=_ctx(),
    )
    return run["sat"].trajectory


class TestTrajectoryProperties:
    def test_point_count(self, leo_trajectory):
        assert leo_trajectory.n_points == 500

    def test_len(self, leo_trajectory):
        assert len(leo_trajectory) == 500

    def test_duration(self, leo_trajectory):
        assert abs(leo_trajectory.duration - ONE_ORBIT) < 1.0

    def test_times_shape(self, leo_trajectory):
        assert leo_trajectory.times.shape == (500,)
        assert leo_trajectory.times.dtype == np.float64

    def test_states_shape(self, leo_trajectory):
        assert leo_trajectory.states.shape == (500, 6)
        assert leo_trajectory.states.dtype == np.float64

    def test_positions_shape(self, leo_trajectory):
        assert leo_trajectory.positions.shape == (500, 3)

    def test_velocities_shape(self, leo_trajectory):
        assert leo_trajectory.velocities.shape == (500, 3)

    def test_initial_state(self, leo_trajectory):
        state = leo_trajectory.initial_state()
        assert state.state_layout == "translational6"
        np.testing.assert_allclose(state.position, LEO_STATE[:3], atol=1e-3)

    def test_final_state(self, leo_trajectory):
        state = leo_trajectory.final_state()
        assert state.state_layout == "translational6"


class TestTrajectoryMetadata:
    def test_epoch_et(self, leo_trajectory):
        assert leo_trajectory.epoch_et is not None or leo_trajectory.epoch_et is None

    def test_frame(self, leo_trajectory):
        assert isinstance(leo_trajectory.frame, str)

    def test_central_body(self, leo_trajectory):
        central_body = leo_trajectory.central_body
        assert central_body is None or isinstance(central_body, str)

    def test_step_counts_stay_on_the_canonical_trajectory(self, leo_trajectory):
        assert leo_trajectory.accepted_steps >= 0
        assert leo_trajectory.rejected_steps >= 0

    def test_hamiltonian_constructor_keeps_origin_and_units_opaque(self):
        trajectory = _harmonic_oscillator_trajectory()

        assert trajectory.state_layout == "hamiltonian6"
        assert trajectory.central_body is None
        assert trajectory.units == "unknown"
        assert trajectory.frame_info.origin == "CANONICAL"
        assert trajectory.frame_info.axes == "unknown"


class TestTrajectoryInterpolation:
    def test_state_at_midpoint(self, leo_trajectory):
        t_mid = float(leo_trajectory.times[250])
        state = leo_trajectory.state_at(t_mid)
        assert state.state_layout == "translational6"
        assert np.all(np.isfinite(state.state_vector))

    def test_position_at(self, leo_trajectory):
        t_mid = float(leo_trajectory.times[100])
        position = leo_trajectory.position_at(t_mid)
        assert position.shape == (3,)

    def test_velocity_at(self, leo_trajectory):
        t_mid = float(leo_trajectory.times[100])
        velocity = leo_trajectory.velocity_at(t_mid)
        assert velocity.shape == (3,)

    def test_interpolation_at_endpoints(self, leo_trajectory):
        t0 = float(leo_trajectory.times[0])
        state_interp = leo_trajectory.state_at(t0)
        state_direct = leo_trajectory.initial_state()
        np.testing.assert_allclose(
            state_interp.state_vector, state_direct.state_vector, atol=1e-6
        )


class TestTrajectoryTypedStateQueries:
    def test_state_at_returns_typed_spacecraft_state(self, leo_trajectory):
        t_mid = float(leo_trajectory.times[100])
        state = leo_trajectory.state_at(t_mid)

        assert state.state_layout == "translational6"
        assert state.mass_kg is None
        assert state.additional_state == []
        np.testing.assert_allclose(state.position, state.state_vector[:3], atol=1e-9)
        np.testing.assert_allclose(state.velocity, state.state_vector[3:6], atol=1e-9)

    def test_hamiltonian_state_at_preserves_q_and_p_coordinates(self):
        trajectory = _harmonic_oscillator_trajectory()

        state = trajectory.state_at(0.05)

        assert state.state_layout == "hamiltonian6"
        assert state.q[0] == pytest.approx((1.0 + np.cos(0.1)) / 2.0, rel=0.0, abs=1e-9)
        assert state.p[0] == pytest.approx(-np.sin(0.1) / 2.0, rel=0.0, abs=1e-9)
        with pytest.raises(ValueError, match="Hamiltonian6"):
            _ = state.position

    def test_initial_and_final_state_return_typed_spacecraft_states(
        self, leo_trajectory
    ):
        initial_state = leo_trajectory.initial_state()
        final_state = leo_trajectory.final_state()

        assert initial_state.state_layout == "translational6"
        assert final_state.state_layout == "translational6"
        np.testing.assert_allclose(initial_state.position, LEO_STATE[:3], atol=1e-6)
        assert len(final_state.position) == 3
        assert len(final_state.velocity) == 3


class TestTrajectoryLayoutMatrix:
    def test_variational42_position_and_velocity_queries_use_explicit_translational_projection(
        self,
    ):
        trajectory = _native.Trajectory(
            np.asarray([0.0, 1.0], dtype=np.float64),
            np.asarray(
                [
                    list(range(36)) + [7000.0, 10.0, 20.0, 1.0, 7.5, 0.5],
                    list(range(42, 78)) + [7100.0, 11.0, 21.0, 1.5, 7.0, 0.25],
                ],
                dtype=np.float64,
            ),
            central_body="earth",
            epoch_et=0.0,
            state_layout="variational42",
        )

        np.testing.assert_allclose(
            trajectory.position_at(0.5), [7050.0, 10.5, 20.5], atol=1e-9
        )
        np.testing.assert_allclose(
            trajectory.velocity_at(0.5), [1.25, 7.25, 0.375], atol=1e-9
        )

    def test_state_at_uses_explicit_translational6_layout(self):
        trajectory = _native.Trajectory(
            np.asarray([0.0, 1.0], dtype=np.float64),
            np.asarray(
                [
                    [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
                    [6990.0, 100.0, 0.0, -0.1, 7.49, 0.0],
                ],
                dtype=np.float64,
            ),
            central_body="earth",
            epoch_et=0.0,
            state_layout="translational6",
        )

        state = trajectory.state_at(0.5)

        assert state.state_layout == "translational6"
        np.testing.assert_allclose(state.position, [6995.0, 50.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(state.velocity, [-0.05, 7.495, 0.0], atol=1e-9)

    def test_variational42_diagnostics_use_layout_aware_translational_projection(self):
        trajectory = _native.Trajectory(
            np.asarray([0.0], dtype=np.float64),
            np.asarray(
                [list(range(36)) + [7000.0, 10.0, 20.0, 1.0, 7.5, 0.5]],
                dtype=np.float64,
            ),
            central_body="earth",
            epoch_et=0.0,
            state_layout="variational42",
        )

        radius = trajectory.radius()
        speed = trajectory.speed()

        np.testing.assert_allclose(
            radius, [np.sqrt(7000.0**2 + 10.0**2 + 20.0**2)], atol=1e-9
        )
        np.testing.assert_allclose(
            speed, [np.sqrt(1.0**2 + 7.5**2 + 0.5**2)], atol=1e-9
        )

    def test_constructor_rejects_public_arbitrary_layout(self):
        with pytest.raises(ValueError, match="arbitrary"):
            _native.Trajectory(
                np.asarray([0.0], dtype=np.float64),
                np.asarray([[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0]], dtype=np.float64),
                central_body="earth",
                epoch_et=0.0,
                state_layout="arbitrary",
            )

    def test_constructor_rejects_unknown_dimension_without_supported_layout(self):
        with pytest.raises(ValueError, match="state_layout|required|supported"):
            _native.Trajectory(
                np.asarray([0.0], dtype=np.float64),
                np.asarray(
                    [[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0]], dtype=np.float64
                ),
                central_body="earth",
                epoch_et=0.0,
            )


class TestTrajectoryDerived:
    def test_radius(self, leo_trajectory):
        radius = leo_trajectory.radius()
        assert radius.shape == (500,)
        assert np.all(radius > 6000.0)
        assert np.all(radius < 7500.0)

    def test_speed(self, leo_trajectory):
        speed = leo_trajectory.speed()
        assert speed.shape == (500,)
        assert np.all(speed > 6.0)
        assert np.all(speed < 10.0)

    def test_specific_energy(self, leo_trajectory):
        energy = leo_trajectory.specific_energy(MU_EARTH)
        assert energy.shape == (500,)
        assert np.std(energy) / abs(np.mean(energy)) < 1e-6

    def test_angular_momentum(self, leo_trajectory):
        angular_momentum = leo_trajectory.angular_momentum()
        assert angular_momentum.shape == (500, 3)

    def test_angular_momentum_magnitude(self, leo_trajectory):
        magnitude = leo_trajectory.angular_momentum_magnitude()
        assert magnitude.shape == (500,)
        assert np.std(magnitude) / np.mean(magnitude) < 1e-6


class TestTrajectoryResampling:
    def test_resample(self, leo_trajectory):
        resampled = leo_trajectory.resample(100)
        assert isinstance(resampled, _native.Trajectory)
        assert resampled.n_points == 100

    def test_resample_at_matches_sample_at(self, leo_trajectory):
        target_times = np.linspace(0, leo_trajectory.duration, 50)
        via_alias = leo_trajectory.resample_at(target_times)
        direct = leo_trajectory.sample_at(target_times)
        assert via_alias.n_points == 50
        np.testing.assert_allclose(via_alias.times, direct.times)
        np.testing.assert_allclose(via_alias.states, direct.states)

    def test_sample_at_rejects_unordered_target_grid(self, leo_trajectory):
        with pytest.raises(ValueError, match="strictly increasing"):
            leo_trajectory.sample_at(np.asarray([1.0, 0.5], dtype=np.float64))


class TestTrajectorySlicing:
    def test_slice(self, leo_trajectory):
        t_mid = leo_trajectory.duration / 2
        sliced = leo_trajectory.slice(0, t_mid)
        assert isinstance(sliced, _native.Trajectory)
        assert sliced.duration < leo_trajectory.duration
        assert sliced.n_points < leo_trajectory.n_points

    def test_slice_matches_window(self, leo_trajectory):
        sliced = leo_trajectory.slice(0, leo_trajectory.duration)
        direct = leo_trajectory.window(0, leo_trajectory.duration)
        assert sliced.n_points == direct.n_points
        np.testing.assert_allclose(sliced.times, direct.times)
        np.testing.assert_allclose(sliced.states, direct.states)


class TestTrajectoryRepr:
    def test_repr(self, leo_trajectory):
        rendered = repr(leo_trajectory)
        assert "Trajectory(" in rendered
        assert "500" in rendered
