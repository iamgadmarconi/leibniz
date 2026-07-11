"""Regression checks for frame transforms and ground tracks on propagated trajectories."""

import math
from types import SimpleNamespace

import pytest
import numpy as np

import leibniz._native as _native
from leibniz.api.runtime.context import Context
from leibniz.api.environment.frames import Frames, GroundTrack
from leibniz.api.analysis import AnalysisBudget
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import run_simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState

# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

MU_EARTH = 398600.4418
LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]
ONE_ORBIT = 2 * np.pi * np.sqrt(6678.0**3 / MU_EARTH)


def _ctx() -> Context:
    return Context.spice()


def _leo_state() -> SpacecraftState:
    return SpacecraftState.translational(LEO_STATE, frame="J2000", epoch=0.0)


def _leo_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )


@pytest.fixture(scope="module")
def leo_trajectory() -> _native.Trajectory:
    scenario = _leo_scenario()
    sc = Spacecraft("sat", mass_kg=500.0)
    run = run_simulation(
        scenario,
        [(sc, _leo_state())],
        time_span=(0, ONE_ORBIT),
        num_points=200,
        ctx=_ctx(),
    )
    return run["sat"].trajectory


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
                return np.asarray(
                    [[7000.0, 0.0, 0.0], [0.0, 7000.0, 0.0]], dtype=np.float64
                )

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

    def test_frame_facades_reject_oversized_trajectory_before_materialization(self):
        frames = Frames("earth")

        class OversizedTrajectory:
            n_points = int(_native.MAX_FRAME_TRAJECTORY_STATES) + 1

            @property
            def times(self):
                raise AssertionError(
                    "times must not materialize before cardinality preflight"
                )

            @property
            def positions(self):
                raise AssertionError(
                    "positions must not materialize before cardinality preflight"
                )

            @property
            def velocities(self):
                raise AssertionError(
                    "velocities must not materialize before cardinality preflight"
                )

            def to_frame(self, *_args, **_kwargs):
                raise AssertionError(
                    "frame transform must not run before cardinality preflight"
                )

        trajectory = OversizedTrajectory()
        with pytest.raises(ValueError, match="exceeds the supported limit"):
            frames.lvlh_basis(trajectory)
        with pytest.raises(ValueError, match="exceeds the supported limit"):
            frames.basis_vectors(trajectory, "lvlh", ctx=object())

    def test_basis_vectors_passes_contiguous_ndarray_without_python_row_repacking(
        self, monkeypatch
    ):
        frames = Frames("earth")
        captured = {}

        class FakeTrajectory:
            n_points = 2
            times = np.asarray([0.0, 1.0], dtype=np.float64)
            positions = np.asarray(
                [[7000.0, 0.0, 0.0], [0.0, 7000.0, 0.0]], dtype=np.float64
            )
            velocities = np.asarray(
                [[0.0, 7.5, 0.0], [-7.5, 0.0, 0.0]], dtype=np.float64
            )

            def to_frame(self, *_args, **_kwargs):
                return self

        def capture(*args, **_kwargs):
            captured["states"] = args[4]
            return SimpleNamespace(basis=np.zeros((2, 3, 3)))

        monkeypatch.setattr(_native, "compute_frame_xyz_basis", capture)
        frames.basis_vectors(
            FakeTrajectory(), "lvlh", ctx=SimpleNamespace(native=object())
        )
        assert isinstance(captured["states"], np.ndarray)
        assert captured["states"].flags.c_contiguous
        assert captured["states"].shape == (2, 6)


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

    def test_ground_track_forwards_one_explicit_budget_to_track_and_terminator(
        self, monkeypatch
    ):
        class FakeTrajectory:
            times = np.asarray([0.0, 1.0, 2.0])

        def forbidden(*_args, **_kwargs):
            raise AssertionError("native work must not run after budget rejection")

        monkeypatch.setattr(_native, "compute_scenario_ground_track", forbidden)
        monkeypatch.setattr(_native, "compute_terminator", forbidden)
        frames = Frames("earth")
        with pytest.raises(ValueError, match="limit of 2"):
            frames.ground_track(
                FakeTrajectory(),
                scenario=_leo_scenario(),
                ctx=SimpleNamespace(native=object()),
                budget=AnalysisBudget(max_samples=2),
            )
        with pytest.raises(ValueError, match="analysis total work 6"):
            frames.ground_track(
                FakeTrajectory(),
                scenario=_leo_scenario(),
                ctx=SimpleNamespace(native=object()),
                n_curve_points=2,
                budget=AnalysisBudget(max_samples=3, max_total_work=5),
            )

        captured = []

        def track(*_args, **kwargs):
            captured.append(kwargs["budget"])
            return SimpleNamespace(sc_lat=[1.0], sc_lon=[2.0])

        def terminator(*_args, **kwargs):
            captured.append(kwargs["budget"])
            return None

        monkeypatch.setattr(_native, "compute_scenario_ground_track", track)
        monkeypatch.setattr(_native, "compute_terminator", terminator)
        result = frames.ground_track(
            FakeTrajectory(),
            scenario=_leo_scenario(),
            ctx=SimpleNamespace(native=object()),
            budget=AnalysisBudget(max_samples=3),
        )
        assert result.latitudes == [1.0]
        assert len(captured) == 2
        assert captured[0].max_samples == 3
        assert captured[1].max_samples == 3

    def test_native_module_hides_context_backed_ground_track_batch_helper(self):
        assert not hasattr(_native, "compute_ground_tracks")

    def test_ground_track_default(self):
        gt = GroundTrack()
        assert gt.latitudes == []
        assert gt.longitudes == []
        assert gt.altitudes is None
        assert gt.terminator is None

    def test_ground_track_matches_body_fixed_latitudes_for_j2000_inclined_orbit(self):
        ctx = _ctx()
        earth = ctx.bodies().get("earth")
        inclination_deg = 55.4
        radius_km = earth.radius_km + 420.0
        circular_speed = np.sqrt(earth.mu / radius_km)
        state = SpacecraftState.translational(
            [
                radius_km,
                0.0,
                0.0,
                0.0,
                circular_speed * math.cos(math.radians(inclination_deg)),
                circular_speed * math.sin(math.radians(inclination_deg)),
            ],
            frame="J2000",
            epoch=0.0,
        )
        scenario = _leo_scenario()
        run = run_simulation(
            scenario,
            [(Spacecraft("iss-like", mass_kg=500.0), state)],
            time_span=(0, 2 * np.pi * np.sqrt(radius_km**3 / earth.mu)),
            num_points=300,
            ctx=ctx,
        )
        trajectory = run["iss-like"].trajectory
        frames = Frames("earth")
        ground_track = frames.ground_track(trajectory, scenario=scenario, ctx=ctx)
        body_fixed = frames.transform(trajectory, "body_fixed_rotating", ctx=ctx)

        max_ground_track_lat = max(abs(lat) for lat in ground_track.latitudes)
        max_body_fixed_lat = max(
            abs(math.degrees(math.atan2(state[2], np.hypot(state[0], state[1]))))
            for state in body_fixed.states
        )

        assert max_ground_track_lat == pytest.approx(inclination_deg, abs=0.3)
        assert max_ground_track_lat == pytest.approx(max_body_fixed_lat, abs=0.1)


# ---------------------------------------------------------------------------
# Resolve frame helper
# ---------------------------------------------------------------------------


class TestResolveFrame:
    def test_all_frame_types(self):
        frames = Frames("earth")
        for ft in [
            "lvlh",
            "vnb",
            "rtn",
            "body_fixed_rotating",
            "body_inertial",
            "sun_inertial",
            "body_orbital_rotating",
        ]:
            frame = frames._resolve_frame(ft)
            assert frame is not None

    def test_cr3bp_rotating(self):
        frames = Frames("earth", primary_body="earth", secondary_body="moon")
        frame = frames._resolve_frame("cr3bp_rotating")
        assert frame is not None
