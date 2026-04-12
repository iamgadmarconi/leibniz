"""Regression checks for frame transforms and ground tracks on propagated trajectories."""

from types import SimpleNamespace

import pytest
import numpy as np

import leibniz._native as _native
from leibniz.api.runtime.context import Context
from leibniz.api.dynamics.propagator import Propagator
from leibniz.api.environment.frames import Frames, GroundTrack
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState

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


def _leo_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )


@pytest.fixture(scope="module")
def leo_trajectory() -> _native.Trajectory:
    scenario = _leo_scenario()
    sc = Spacecraft("sat", mass_kg=500.0)
    prop = Propagator()
    result = prop.propagate(
        scenario,
        sc,
        _leo_state(),
        time_span=(0, ONE_ORBIT),
        num_points=200,
        ctx=_ctx(),
    )
    return result.trajectory


# ---------------------------------------------------------------------------
# Frames construction
# ---------------------------------------------------------------------------


class TestFramesConstruction:
    def test_create_frames(self):
        f = Frames("earth")
        assert f.reference_body == "earth"
        assert not hasattr(f, "_ctx")

    def test_body_name_normalized(self):
        f = Frames("  EARTH  ")
        assert f.reference_body == "earth"

    def test_repr(self):
        f = Frames("earth")
        assert "earth" in repr(f)


# ---------------------------------------------------------------------------
# Frame transforms
# ---------------------------------------------------------------------------


class TestFrameTransform:
    def test_lvlh_transform(self, leo_trajectory):
        frames = Frames("earth")
        transformed = frames.transform(leo_trajectory, "lvlh", ctx=_ctx())
        assert transformed.n_points == leo_trajectory.n_points

    def test_vnb_transform(self, leo_trajectory):
        frames = Frames("earth")
        transformed = frames.transform(leo_trajectory, "vnb", ctx=_ctx())
        assert transformed.n_points == leo_trajectory.n_points

    def test_rtn_transform(self, leo_trajectory):
        frames = Frames("earth")
        transformed = frames.transform(leo_trajectory, "rtn", ctx=_ctx())
        assert transformed.n_points == leo_trajectory.n_points

    def test_unsupported_frame_raises(self, leo_trajectory):
        frames = Frames("earth")
        with pytest.raises(ValueError, match="Unsupported frame"):
            frames.transform(leo_trajectory, "nonexistent_frame", ctx=_ctx())

    def test_transform_forwards_explicit_context(self):
        frames = Frames("earth")
        ctx = _ctx()
        captured = {}

        class FakeTrajectory:
            def to_frame(self, target, native_ctx):
                captured["target"] = target
                captured["ctx"] = native_ctx
                return "transformed"

        transformed = frames.transform(FakeTrajectory(), "lvlh", ctx=ctx)

        assert transformed == "transformed"
        assert captured["ctx"] is ctx.native

    def test_variational42_transform_rejects_layout_in_python_surface(self):
        frames = Frames("earth")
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

        with pytest.raises(ValueError, match="Variational42"):
            frames.transform(trajectory, "lvlh", ctx=_ctx())

    def test_constructor_rejects_public_arbitrary_layout_in_python_surface(self):
        frames = Frames("earth")
        with pytest.raises(ValueError, match="arbitrary"):
            _native.Trajectory(
                np.asarray([0.0], dtype=np.float64),
                np.asarray([[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0]], dtype=np.float64),
                central_body="earth",
                epoch_et=0.0,
                state_layout="arbitrary",
            )


# ---------------------------------------------------------------------------
# Frame transforms via canonical Trajectory
# ---------------------------------------------------------------------------


class TestFrameTransformCanonicalTrajectory:
    def test_lvlh_result_type(self, leo_trajectory):
        frames = Frames("earth")
        transformed = frames.transform(leo_trajectory, "lvlh", ctx=_ctx())
        assert isinstance(transformed, _native.Trajectory)
        assert transformed.n_points == 200

    def test_transformed_states_differ(self, leo_trajectory):
        frames = Frames("earth")
        transformed = frames.transform(leo_trajectory, "lvlh", ctx=_ctx())

        orig_states = np.asarray(leo_trajectory.states)
        new_states = np.asarray(transformed.states)
        # Transformed states should differ from original J2000 states
        assert not np.allclose(orig_states, new_states)


# ---------------------------------------------------------------------------
# LVLH basis helper
# ---------------------------------------------------------------------------


class TestLvlhBasis:
    def test_lvlh_basis_uses_canonical_trajectory_projections(self):
        frames = Frames("earth")

        class FakeTrajectory:
            @property
            def times(self):
                return np.asarray([0.0, 1.0], dtype=np.float64)

            @property
            def positions(self):
                return np.asarray([[7000.0, 0.0, 0.0], [0.0, 7000.0, 0.0]], dtype=np.float64)

            @property
            def velocities(self):
                return np.asarray([[0.0, 7.5, 0.0], [-7.5, 0.0, 0.0]], dtype=np.float64)

            @property
            def states(self):
                raise AssertionError("lvlh_basis should not read raw trajectory.states")

        basis = frames.lvlh_basis(FakeTrajectory())

        assert np.asarray(basis.basis).shape == (2, 3, 3)

    def test_lvlh_basis_rejects_hamiltonian_layout_via_projection_helpers(self):
        frames = Frames("earth")
        trajectory = _native.Trajectory(
            np.asarray([0.0, 1.0], dtype=np.float64),
            np.asarray(
                [[1.0, 2.0, 3.0, 4.0, 5.0, 6.0], [7.0, 8.0, 9.0, 10.0, 11.0, 12.0]],
                dtype=np.float64,
            ),
            central_body="earth",
            epoch_et=0.0,
            state_layout="hamiltonian6",
        )

        with pytest.raises(ValueError, match="hamiltonian6"):
            frames.lvlh_basis(trajectory)


# ---------------------------------------------------------------------------
# Ground track
# ---------------------------------------------------------------------------


class TestGroundTrack:
    def test_ground_track_returns_data(self, leo_trajectory, monkeypatch):
        monkeypatch.setattr(
            _native,
            "compute_scenario_ground_track",
            lambda *args, **kwargs: SimpleNamespace(sc_lat=[1.0], sc_lon=[2.0]),
            raising=False,
        )
        monkeypatch.setattr(
            _native,
            "compute_terminator",
            lambda *args, **kwargs: None,
            raising=False,
        )
        frames = Frames("earth")
        gt = frames.ground_track(leo_trajectory, scenario=_leo_scenario(), ctx=_ctx())
        assert isinstance(gt, GroundTrack)
        assert gt.latitudes == [1.0]
        assert gt.longitudes == [2.0]

    def test_native_module_hides_context_backed_ground_track_batch_helper(self):
        assert not hasattr(_native, "compute_ground_tracks")

    def test_ground_track_default(self):
        gt = GroundTrack()
        assert gt.latitudes == []
        assert gt.longitudes == []
        assert gt.altitudes is None
        assert gt.terminator is None


# ---------------------------------------------------------------------------
# Resolve frame helper
# ---------------------------------------------------------------------------


class TestResolveFrame:
    def test_all_frame_types(self):
        frames = Frames("earth")
        for ft in ["lvlh", "vnb", "rtn", "body_fixed_rotating",
                    "body_inertial", "sun_inertial", "body_orbital_rotating"]:
            frame = frames._resolve_frame(ft)
            assert frame is not None

    def test_cr3bp_rotating(self):
        frames = Frames("earth", primary_body="earth", secondary_body="moon")
        frame = frames._resolve_frame("cr3bp_rotating")
        assert frame is not None
