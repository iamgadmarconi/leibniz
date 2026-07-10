from types import SimpleNamespace

import leibniz._native as _native
import numpy as np
import pytest
from leibniz.api.analysis.coverage import CoverageAnalyzer, CoverageGridConfig
from leibniz.api.mission.scenario import Scenario
from leibniz.api.runtime.context import Context


def _ctx() -> Context:
    return Context()


class TestCoverageAnalyzerContext:
    def test_create_analyzer_without_hidden_context(self):
        analyzer = CoverageAnalyzer()
        assert not hasattr(analyzer, "_ctx")

    def test_access_windows_requires_scenario_and_forwards_explicit_context(
        self, monkeypatch
    ):
        ctx = _ctx()
        captured: dict[str, object] = {}
        scenario = SimpleNamespace(to_native_spec=lambda: "native-scenario")

        def fake_compute_scenario_access_windows(
            scenario_spec,
            trajectory,
            stations,
            native_ctx,
            *,
            time_span=None,
            sample_step_s,
        ):
            captured["scenario"] = scenario_spec
            captured["trajectory"] = trajectory
            captured["stations"] = stations
            captured["ctx"] = native_ctx
            captured["time_span"] = time_span
            captured["sample_step_s"] = sample_step_s
            return [["window"]]

        monkeypatch.setattr(
            _native,
            "compute_scenario_access_windows",
            fake_compute_scenario_access_windows,
            raising=False,
        )

        station = SimpleNamespace(
            id="gs-1",
            lat_deg=1.0,
            lon_deg=2.0,
            min_elevation_deg=5.0,
            alt_km=0.1,
            to_native=lambda: "native-station",
        )
        analyzer = CoverageAnalyzer()

        result = analyzer.access_windows(
            "trajectory",
            [station],
            scenario=scenario,
            ctx=ctx,
            sample_step_s=45.0,
        )

        assert result == [["window"]]
        assert captured["scenario"] == "native-scenario"
        assert captured["trajectory"] == "trajectory"
        assert captured["stations"] == ["native-station"]
        assert captured["ctx"] is ctx.native
        assert "reference_body" not in captured
        assert captured["time_span"] is None
        assert captured["sample_step_s"] == 45.0

    def test_coverage_grid_requires_scenario_and_forwards_explicit_context(
        self, monkeypatch
    ):
        ctx = _ctx()
        captured: dict[str, object] = {}
        scenario = SimpleNamespace(to_native_spec=lambda: "native-scenario")

        class FakeCoverageGrid:
            def __init__(self, *, lat_bounds, lon_bounds, resolution_deg):
                captured["grid_spec"] = {
                    "lat_bounds": lat_bounds,
                    "lon_bounds": lon_bounds,
                    "resolution_deg": resolution_deg,
                }

        def fake_compute_scenario_coverage_grid(
            scenario_spec,
            trajectory,
            sensor,
            native_ctx,
            *,
            reference_body=None,
            time_span=None,
            grid=None,
            sample_step_s,
        ):
            captured["scenario"] = scenario_spec
            captured["trajectory"] = trajectory
            captured["sensor"] = sensor
            captured["ctx"] = native_ctx
            captured["reference_body"] = reference_body
            captured["time_span"] = time_span
            captured["grid"] = grid
            captured["sample_step_s"] = sample_step_s
            return "grid-result"

        monkeypatch.setattr(_native, "CoverageGrid", FakeCoverageGrid)
        monkeypatch.setattr(
            _native,
            "compute_scenario_coverage_grid",
            fake_compute_scenario_coverage_grid,
            raising=False,
        )

        instrument = SimpleNamespace(to_native=lambda: "native-instrument")
        analyzer = CoverageAnalyzer()

        result = analyzer.coverage_grid(
            "trajectory",
            instrument,
            reference_body="earth",
            scenario=scenario,
            ctx=ctx,
            grid=CoverageGridConfig(resolution_deg=2.5),
            sample_step_s=15.0,
        )

        assert result == "grid-result"
        assert captured["scenario"] == "native-scenario"
        assert captured["trajectory"] == "trajectory"
        assert captured["sensor"] == "native-instrument"
        assert captured["ctx"] is ctx.native
        assert captured["reference_body"] == "earth"
        assert captured["time_span"] is None
        assert captured["sample_step_s"] == 15.0
        assert captured["grid_spec"]["resolution_deg"] == 2.5

    def test_unbounded_coverage_dimensions_fail_before_native_work(self):
        class MustNotRun:
            def __getattr__(self, name):
                pytest.fail(f"invalid grid reached downstream native work: {name}")

        analyzer = CoverageAnalyzer()
        with pytest.raises(ValueError, match="coverage cell count"):
            analyzer.coverage_grid(
                "trajectory-must-not-be-read",
                MustNotRun(),
                reference_body="earth",
                scenario=MustNotRun(),
                ctx=MustNotRun(),
                grid=CoverageGridConfig(resolution_deg=0.001),
            )

    def test_provider_failure_and_zero_coverage_are_distinct(self, monkeypatch):
        analyzer = CoverageAnalyzer()
        ctx = _ctx()
        scenario = SimpleNamespace(to_native_spec=lambda: "native-scenario")
        instrument = SimpleNamespace(to_native=lambda: "native-instrument")
        zero_coverage = SimpleNamespace(
            cells=[], summary=SimpleNamespace(coverage_fraction=0.0)
        )

        def fail_coverage(*args, **kwargs):
            raise RuntimeError("coverage provider failed")

        monkeypatch.setattr(
            _native,
            "compute_scenario_coverage_grid",
            fail_coverage,
            raising=False,
        )
        with pytest.raises(RuntimeError, match="coverage provider failed"):
            analyzer.coverage_grid(
                "trajectory",
                instrument,
                reference_body="earth",
                scenario=scenario,
                ctx=ctx,
                grid=CoverageGridConfig(resolution_deg=10.0),
            )

        monkeypatch.setattr(
            _native,
            "compute_scenario_coverage_grid",
            lambda *args, **kwargs: zero_coverage,
            raising=False,
        )
        result = analyzer.coverage_grid(
            "trajectory",
            instrument,
            reference_body="earth",
            scenario=scenario,
            ctx=ctx,
            grid=CoverageGridConfig(resolution_deg=10.0),
        )

        assert result is zero_coverage

    def test_native_coverage_infrastructure_failure_is_an_error(self):
        trajectory = _native.Trajectory(
            np.asarray([0.0, 60.0], dtype=np.float64),
            np.asarray(
                [
                    [6878.137, 0.0, 0.0, 0.0, 7.5, 0.0],
                    [6863.0, 450.0, 0.0, -0.5, 7.48, 0.0],
                ],
                dtype=np.float64,
            ),
            central_body="earth",
            epoch_et=0.0,
            state_layout="translational6",
        )
        scenario = (
            Scenario(epoch=0.0)
            .add_body("earth", central=True)
            .set_two_body(body="earth")
        )
        instrument = SimpleNamespace(
            to_native=lambda: _native.Sensor.circular("camera", 1.0)
        )

        with pytest.raises(ValueError, match="frame transforms"):
            CoverageAnalyzer().coverage_grid(
                trajectory,
                instrument,
                reference_body="earth",
                scenario=scenario,
                ctx=Context.analytic(),
                grid=CoverageGridConfig(resolution_deg=10.0),
                sample_step_s=60.0,
            )


def test_legacy_and_primary_coverage_surfaces_are_exactly_equivalent_or_one_is_removed():
    assert callable(_native.compute_scenario_coverage_grid)
    assert callable(_native.compute_coverage_grid)

    legacy_grid = _native.CoverageGrid(
        lat_bounds=[-1.0, 1.0],
        lon_bounds=[-1.0, 1.0],
        resolution_deg=1.0,
    )
    with pytest.raises(ValueError, match="canonical access-based kernel"):
        _native.compute_sensor_coverage_batch([{"grid": legacy_grid}])


@pytest.mark.parametrize("half_angle_deg", [0.0, float("nan"), 90.0])
def test_python_sensor_construction_rejects_invalid_geometry(half_angle_deg):
    with pytest.raises(ValueError, match="half_angle_rad"):
        _native.Sensor.circular("camera", half_angle_deg)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"brent_tol_s": 0.0},
        {"brent_tol_s": float("nan")},
        {"tca_tol_s": float("inf")},
        {"brent_max_iter": 0},
        {"tca_max_iter": 10_001},
    ],
)
def test_python_access_config_rejects_invalid_or_unbounded_controls(kwargs):
    with pytest.raises(ValueError):
        _native.AccessConfig(**kwargs)


def test_footprint_series_rejects_cardinality_mismatch_before_native_conversion():
    instrument = SimpleNamespace(
        to_native=lambda: pytest.fail("invalid samples reached native conversion")
    )
    analyzer = CoverageAnalyzer(body_radius_km=6378.137)

    with pytest.raises(ValueError, match="times length 1 does not match"):
        analyzer.footprint_series_raw(
            np.zeros((4, 3)),
            np.zeros((4, 3)),
            np.zeros(1),
            instrument,
        )


@pytest.mark.parametrize(
    "times, message",
    [
        (np.asarray([0.0, np.nan]), "finite"),
        (np.asarray([0.0, 0.0]), "strictly increasing"),
        (np.asarray([1.0, 0.0]), "strictly increasing"),
    ],
)
def test_footprint_series_rejects_invalid_time_axis_before_native_conversion(
    times, message
):
    instrument = SimpleNamespace(
        to_native=lambda: pytest.fail("invalid times reached native conversion")
    )
    analyzer = CoverageAnalyzer(body_radius_km=6378.137)

    with pytest.raises(ValueError, match=message):
        analyzer.footprint_series_raw(
            np.zeros((2, 3)),
            np.ones((2, 3)),
            times,
            instrument,
        )


def test_footprint_series_projection_inputs_are_all_or_none_before_native_conversion():
    instrument = SimpleNamespace(
        to_native=lambda: pytest.fail("ragged projection reached native conversion")
    )
    analyzer = CoverageAnalyzer(body_radius_km=6378.137)

    with pytest.raises(ValueError, match="supplied together"):
        analyzer.footprint_series_raw(
            np.zeros((2, 3)),
            np.ones((2, 3)),
            np.asarray([0.0, 1.0]),
            instrument,
            frame_basis=np.repeat(np.eye(3)[None, :, :], 2, axis=0),
        )
