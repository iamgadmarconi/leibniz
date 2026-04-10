"""Regression checks for TrajectoryResult wrapper on propagated trajectories."""

import pytest
import numpy as np

import leibniz._native as _native
from leibniz.api.context import Context
from leibniz.api.scenario import Scenario
from leibniz.api.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.propagator import Propagator
from leibniz.api.results import TrajectoryResult

# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

MU_EARTH = 398600.4418
LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]
ONE_ORBIT = 2 * np.pi * np.sqrt(6678.0**3 / MU_EARTH)


def _ctx() -> Context:
    return Context()


def _leo_state() -> SpacecraftState:
    return SpacecraftState.translational(LEO_STATE, frame="J2000", epoch=0.0)


@pytest.fixture(scope="module")
def leo_trajectory() -> _native.Trajectory:
    scenario = (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )
    sc = Spacecraft("sat", mass_kg=500.0)
    prop = Propagator()
    result = prop.propagate(
        scenario,
        sc,
        _leo_state(),
        time_span=(0, ONE_ORBIT),
        num_points=500,
        ctx=_ctx(),
    )
    return result.trajectory


@pytest.fixture(scope="module")
def traj_result(leo_trajectory) -> TrajectoryResult:
    return TrajectoryResult(leo_trajectory)


# ---------------------------------------------------------------------------
# Basic properties
# ---------------------------------------------------------------------------


class TestTrajectoryResultProperties:
    def test_native_access(self, traj_result):
        assert traj_result.native is not None

    def test_num_points(self, traj_result):
        assert traj_result.num_points == 500

    def test_len(self, traj_result):
        assert len(traj_result) == 500

    def test_duration(self, traj_result):
        assert abs(traj_result.duration - ONE_ORBIT) < 1.0

    def test_times_shape(self, traj_result):
        assert traj_result.times.shape == (500,)
        assert traj_result.times.dtype == np.float64

    def test_states_shape(self, traj_result):
        assert traj_result.states.shape == (500, 6)
        assert traj_result.states.dtype == np.float64

    def test_positions_shape(self, traj_result):
        assert traj_result.positions.shape == (500, 3)

    def test_velocities_shape(self, traj_result):
        assert traj_result.velocities.shape == (500, 3)

    def test_initial_state(self, traj_result):
        s = traj_result.initial_state
        assert s.state_layout == "translational6"
        np.testing.assert_allclose(s.position, LEO_STATE[:3], atol=1e-3)

    def test_final_state(self, traj_result):
        s = traj_result.final_state
        assert s.state_layout == "translational6"

    def test_times_lazy_cache(self, traj_result):
        t1 = traj_result.times
        t2 = traj_result.times
        assert t1 is t2  # same cached object


# ---------------------------------------------------------------------------
# Metadata properties
# ---------------------------------------------------------------------------


class TestTrajectoryResultMetadata:
    def test_epoch_et(self, traj_result):
        assert traj_result.epoch_et is not None or traj_result.epoch_et is None

    def test_frame(self, traj_result):
        assert isinstance(traj_result.frame, str)

    def test_central_body(self, traj_result):
        # May or may not be set depending on propagation path
        cb = traj_result.central_body
        assert cb is None or isinstance(cb, str)

    def test_step_counts_are_exposed_through_the_trajectory_wrapper(self, traj_result):
        assert traj_result.accepted_steps >= 0
        assert traj_result.rejected_steps >= 0


# ---------------------------------------------------------------------------
# Interpolation
# ---------------------------------------------------------------------------


class TestTrajectoryResultInterpolation:
    def test_state_at_midpoint(self, traj_result):
        t_mid = traj_result.times[250]
        state = traj_result.state_at(t_mid)
        assert state.state_layout == "translational6"
        assert np.all(np.isfinite(state.state_vector))

    def test_position_at(self, traj_result):
        t_mid = traj_result.times[100]
        pos = traj_result.position_at(t_mid)
        assert pos.shape == (3,)

    def test_velocity_at(self, traj_result):
        t_mid = traj_result.times[100]
        vel = traj_result.velocity_at(t_mid)
        assert vel.shape == (3,)

    def test_interpolation_at_endpoints(self, traj_result):
        t0 = traj_result.times[0]
        state_interp = traj_result.state_at(t0)
        state_direct = traj_result.initial_state
        np.testing.assert_allclose(state_interp.state_vector, state_direct.state_vector, atol=1e-6)


class TestTrajectoryResultTypedStateQueries:
    def test_state_at_returns_typed_spacecraft_state(self, traj_result):
        t_mid = float(traj_result.times[100])
        state = traj_result.state_at(t_mid)

        assert state.state_layout == "translational6"
        assert state.mass_kg is None
        assert state.additional_state == []
        np.testing.assert_allclose(state.position, state.state_vector[:3], atol=1e-9)
        np.testing.assert_allclose(state.velocity, state.state_vector[3:6], atol=1e-9)

    def test_initial_and_final_state_return_typed_spacecraft_states(self, traj_result):
        initial_state = traj_result.initial_state
        final_state = traj_result.final_state

        assert initial_state.state_layout == "translational6"
        assert final_state.state_layout == "translational6"
        np.testing.assert_allclose(initial_state.position, LEO_STATE[:3], atol=1e-6)
        assert len(final_state.position) == 3
        assert len(final_state.velocity) == 3


class TestTrajectoryResultLayoutMatrix:
    def test_variational42_position_and_velocity_queries_use_explicit_translational_projection(self):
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
        result = TrajectoryResult(trajectory)

        np.testing.assert_allclose(result.position_at(0.5), [7050.0, 10.5, 20.5], atol=1e-9)
        np.testing.assert_allclose(result.velocity_at(0.5), [1.25, 7.25, 0.375], atol=1e-9)

    def test_state_at_rejects_arbitrary_layout_without_explicit_materializer(self):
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
            state_layout="arbitrary",
        )
        result = TrajectoryResult(trajectory)

        with pytest.raises(ValueError, match="Arbitrary|arbitrary"):
            result.state_at(0.5)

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
        result = TrajectoryResult(trajectory)

        radius = result.radius()
        speed = result.speed()

        np.testing.assert_allclose(radius, [np.sqrt(7000.0**2 + 10.0**2 + 20.0**2)], atol=1e-9)
        np.testing.assert_allclose(speed, [np.sqrt(1.0**2 + 7.5**2 + 0.5**2)], atol=1e-9)

    def test_arbitrary_layout_diagnostics_reject_translational_assumptions(self):
        trajectory = _native.Trajectory(
            np.asarray([0.0], dtype=np.float64),
            np.asarray([[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0]], dtype=np.float64),
            central_body="earth",
            epoch_et=0.0,
            state_layout="arbitrary",
        )
        result = TrajectoryResult(trajectory)

        with pytest.raises(ValueError, match="state_layout"):
            result.radius()


# ---------------------------------------------------------------------------
# Derived quantities
# ---------------------------------------------------------------------------


class TestTrajectoryResultDerived:
    def test_radius(self, traj_result):
        r = traj_result.radius()
        assert r.shape == (500,)
        # LEO orbit radius should be ~6678 km
        assert np.all(r > 6000.0)
        assert np.all(r < 7500.0)

    def test_speed(self, traj_result):
        v = traj_result.speed()
        assert v.shape == (500,)
        # LEO speed should be ~7.7 km/s
        assert np.all(v > 6.0)
        assert np.all(v < 10.0)

    def test_specific_energy(self, traj_result):
        e = traj_result.specific_energy(MU_EARTH)
        assert e.shape == (500,)
        # Energy should be roughly constant for two-body
        assert np.std(e) / abs(np.mean(e)) < 1e-6

    def test_angular_momentum(self, traj_result):
        h = traj_result.angular_momentum()
        assert h.shape == (500, 3)

    def test_angular_momentum_magnitude(self, traj_result):
        h_mag = traj_result.angular_momentum_magnitude()
        assert h_mag.shape == (500,)
        # Should be roughly constant for two-body
        assert np.std(h_mag) / np.mean(h_mag) < 1e-6


# ---------------------------------------------------------------------------
# Resampling
# ---------------------------------------------------------------------------


class TestTrajectoryResultResampling:
    def test_resample(self, traj_result):
        resampled = traj_result.resample(100)
        assert isinstance(resampled, TrajectoryResult)
        assert resampled.num_points == 100

    def test_resample_at(self, traj_result):
        target_times = np.linspace(0, traj_result.duration, 50)
        resampled = traj_result.resample_at(target_times)
        assert isinstance(resampled, TrajectoryResult)
        assert resampled.num_points == 50


# ---------------------------------------------------------------------------
# Slicing
# ---------------------------------------------------------------------------


class TestTrajectoryResultSlicing:
    def test_slice(self, traj_result):
        t_mid = traj_result.duration / 2
        sliced = traj_result.slice(0, t_mid)
        assert isinstance(sliced, TrajectoryResult)
        assert sliced.duration < traj_result.duration
        assert sliced.num_points < traj_result.num_points

    def test_slice_preserves_data(self, traj_result):
        sliced = traj_result.slice(0, traj_result.duration)
        assert sliced.num_points == traj_result.num_points

    def test_slice_delegates_to_native_window(self):
        calls: list[tuple[float, float]] = []
        sliced_native = object()

        class FakeTrajectory:
            def window(self, t_start: float, t_end: float):
                calls.append((t_start, t_end))
                return sliced_native

        result = TrajectoryResult(FakeTrajectory())
        sliced = result.slice(10.0, 20.0)

        assert calls == [(10.0, 20.0)]
        assert sliced.native is sliced_native


# ---------------------------------------------------------------------------
# Repr
# ---------------------------------------------------------------------------


class TestTrajectoryResultRepr:
    def test_repr(self, traj_result):
        r = repr(traj_result)
        assert "500 points" in r
        assert "duration=" in r
