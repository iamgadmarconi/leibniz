from types import SimpleNamespace

import leibniz._native as _native
import leibniz.api.analysis.coverage as coverage_api
import numpy as np
import pytest
from leibniz.api.analysis.coverage import (
    AnalysisBudget,
    CoverageAnalyzer,
    CoverageGridConfig,
    _validate_explicit_sample_grid,
)
from leibniz.api.mission.scenario import Scenario
from leibniz.api.runtime.context import Context


def _ctx() -> Context:
    return Context()


@pytest.mark.parametrize(
    ("time_span", "sample_step_s", "expected"),
    [
        pytest.param((0.0, 0.5), 1.0, 2, id="span-shorter-than-step"),
        pytest.param((0.0, 63.0 * 0.1), 0.1, 64, id="rounded-above-integer"),
        pytest.param(
            (0.0, 99.9999),
            0.0001,
            1_000_000,
            id="million-sample-boundary",
        ),
    ],
)
def test_explicit_sample_grid_count_matches_rust_normalization(
    time_span, sample_step_s, expected
):
    assert coverage_api._sample_grid_count(time_span, sample_step_s) == expected


def test_raw_sample_preflight_accepts_a_budget_raised_above_the_default():
    raised_limit = int(_native.MAX_ANALYSIS_SAMPLES) + 1

    class RaisedSampleCount:
        def __len__(self):
            return raised_limit

    coverage_api._validate_sample_count(
        "positions_bf",
        RaisedSampleCount(),
        AnalysisBudget(max_samples=raised_limit),
    )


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

    def test_explicit_budget_is_shared_by_python_preflight_and_native_call(
        self, monkeypatch
    ):
        captured: dict[str, object] = {}

        class FakeNativeBudget:
            def __init__(self, **kwargs):
                self.values = kwargs

        def fake_compute(*args, **kwargs):
            captured.update(kwargs)
            return []

        monkeypatch.setattr(_native, "AnalysisBudget", FakeNativeBudget)
        monkeypatch.setattr(
            _native,
            "compute_scenario_access_windows",
            fake_compute,
            raising=False,
        )
        budget = AnalysisBudget(max_samples=300_000)
        analyzer = CoverageAnalyzer(budget=budget)
        scenario = SimpleNamespace(to_native_spec=lambda: "scenario")
        station = SimpleNamespace(to_native=lambda: "station")
        ctx = SimpleNamespace(native="ctx")

        analyzer.access_windows(
            "trajectory",
            [station],
            scenario=scenario,
            ctx=ctx,
            time_span=(0.0, 30.0 * 86_400.0),
            sample_step_s=10.0,
        )

        native_budget = captured["budget"]
        assert native_budget.values["max_samples"] == 300_000

    def test_explicit_small_sample_budget_rejects_before_native_inputs(self):
        class MustNotRun:
            def __getattr__(self, name):
                pytest.fail(f"small budget reached downstream input: {name}")

        analyzer = CoverageAnalyzer(budget=AnalysisBudget(max_samples=10))
        with pytest.raises(ValueError, match="sample count 11"):
            analyzer.access_windows(
                "trajectory-must-not-be-read",
                [],
                scenario=MustNotRun(),
                ctx=MustNotRun(),
                time_span=(0.0, 10.0),
                sample_step_s=1.0,
            )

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
            time_span=(0.0, 30.0 * 86_400.0),
            grid=CoverageGridConfig(resolution_deg=0.5),
            sample_step_s=10.0,
        )

        assert result == "grid-result"
        assert captured["scenario"] == "native-scenario"
        assert captured["trajectory"] == "trajectory"
        assert captured["sensor"] == "native-instrument"
        assert captured["ctx"] is ctx.native
        assert captured["reference_body"] == "earth"
        assert captured["time_span"] == (0.0, 30.0 * 86_400.0)
        assert captured["sample_step_s"] == 10.0
        assert captured["grid_spec"]["resolution_deg"] == 0.5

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

        with pytest.raises(ValueError, match="frame-transform capability"):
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


def test_native_sensor_batch_honors_explicit_low_and_exact_sample_budgets():
    positions = np.asarray(
        [[6878.137, 0.0, 0.0], [6878.137, 1.0, 0.0], [6878.137, 2.0, 0.0]]
    )
    item = {
        "positions": positions,
        "velocities": np.asarray([[0.0, 7.5, 0.0]] * 3),
        "times": np.asarray([0.0, 1.0, 2.0]),
        "sensor": _native.Sensor.circular("camera", 1.0),
        "body_radius_km": 6378.137,
        "footprint_stride": 3,
        "n_boundary": 4,
    }

    with pytest.raises(ValueError, match="supported limit of 2"):
        _native.compute_sensor_coverage_batch(
            [item], budget=_native.AnalysisBudget(max_samples=2)
        )

    result = _native.compute_sensor_coverage_batch(
        [item], budget=_native.AnalysisBudget(max_samples=3)
    )
    assert result.success_count == 1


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


@pytest.mark.parametrize(
    "method_name",
    ["elevation_series_raw", "swath_raw", "footprint_series_raw"],
)
def test_raw_series_methods_apply_a_lower_budget_before_native_conversion(method_name):
    class MustNotConvert:
        def to_native(self):
            pytest.fail("lower sample budget reached native input conversion")

    analyzer = CoverageAnalyzer(
        body_radius_km=6378.137,
        budget=AnalysisBudget(max_samples=2),
    )
    samples = np.zeros((3, 3))
    times = np.arange(3, dtype=np.float64)

    with pytest.raises(ValueError, match="supported limit of 2"):
        if method_name == "elevation_series_raw":
            analyzer.elevation_series_raw(samples, MustNotConvert())
        elif method_name == "swath_raw":
            analyzer.swath_raw(samples, samples, times, MustNotConvert())
        else:
            analyzer.footprint_series_raw(
                samples,
                samples,
                times,
                MustNotConvert(),
            )


def test_raw_series_methods_forward_the_same_budget_to_native(monkeypatch):
    class FakeNativeBudget:
        def __init__(self, **values):
            self.values = values

    captured: dict[str, FakeNativeBudget] = {}

    def capture(name, result):
        def fake_compute(**kwargs):
            captured[name] = kwargs["budget"]
            return result

        return fake_compute

    monkeypatch.setattr(_native, "AnalysisBudget", FakeNativeBudget)
    monkeypatch.setattr(
        _native,
        "compute_elevation_series",
        capture("elevation", np.zeros(2)),
    )
    monkeypatch.setattr(_native, "compute_swath", capture("swath", "swath"))
    monkeypatch.setattr(
        _native,
        "compute_footprint_series",
        capture("footprint_series", "footprints"),
    )

    budget = AnalysisBudget(max_samples=7)
    analyzer = CoverageAnalyzer(body_radius_km=6378.137, budget=budget)
    station = SimpleNamespace(to_native=lambda: "station")
    instrument = SimpleNamespace(to_native=lambda: "instrument")
    positions = np.asarray([[6878.137, 0.0, 0.0], [6878.137, 1.0, 0.0]])
    velocities = np.asarray([[0.0, 7.5, 0.0], [0.0, 7.5, 0.0]])
    times = np.asarray([0.0, 1.0])

    analyzer.elevation_series_raw(positions, station)
    analyzer.swath_raw(positions, velocities, times, instrument)
    analyzer.footprint_series_raw(positions, velocities, times, instrument)

    assert set(captured) == {"elevation", "swath", "footprint_series"}
    assert all(value.values["max_samples"] == 7 for value in captured.values())


@pytest.mark.parametrize(
    "function_name",
    ["compute_elevation_series", "compute_swath", "compute_footprint_series"],
)
def test_native_raw_series_bindings_apply_an_explicit_lower_budget(function_name):
    budget = _native.AnalysisBudget(max_samples=1)
    positions = np.asarray([[6878.137, 0.0, 0.0], [6878.137, 1.0, 0.0]])
    velocities = np.asarray([[0.0, 7.5, 0.0], [0.0, 7.5, 0.0]])
    times = np.asarray([0.0, 1.0])

    with pytest.raises(ValueError, match="supported limit of 1"):
        if function_name == "compute_elevation_series":
            _native.compute_elevation_series(
                _native.GroundStation(id="station", lat_deg=0.0, lon_deg=0.0),
                positions,
                budget=budget,
            )
        elif function_name == "compute_swath":
            _native.compute_swath(
                _native.Sensor.circular("camera", 1.0),
                positions,
                velocities,
                times,
                6378.137,
                budget=budget,
            )
        else:
            _native.compute_footprint_series(
                _native.Sensor.circular("camera", 1.0),
                positions,
                velocities,
                times,
                6378.137,
                budget=budget,
            )


def test_explicit_sample_grid_normalizes_integral_ratio_rounding(monkeypatch):
    monkeypatch.setattr(_native, "MAX_ANALYSIS_SAMPLES", 250_000)

    _validate_explicit_sample_grid((0.0, 9999.960000000001), 0.04)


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
