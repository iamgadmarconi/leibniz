from types import SimpleNamespace

import leibniz._native as _native
from leibniz.api.runtime.context import Context
from leibniz.api.analysis.coverage import CoverageAnalyzer, CoverageGridConfig


def _ctx() -> Context:
    return Context()


class TestCoverageAnalyzerContext:
    def test_create_analyzer_without_hidden_context(self):
        analyzer = CoverageAnalyzer(reference_body="earth")
        assert not hasattr(analyzer, "_ctx")

    def test_access_windows_requires_scenario_and_forwards_explicit_context(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}
        scenario = SimpleNamespace(to_native_spec=lambda: "native-scenario")

        def fake_compute_scenario_access_windows(
            scenario_spec,
            trajectory,
            stations,
            native_ctx,
            *,
            reference_body=None,
            time_span=None,
            sample_step_s,
        ):
            captured["scenario"] = scenario_spec
            captured["trajectory"] = trajectory
            captured["stations"] = stations
            captured["ctx"] = native_ctx
            captured["reference_body"] = reference_body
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
        analyzer = CoverageAnalyzer(reference_body="earth")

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
        assert captured["reference_body"] == "earth"
        assert captured["time_span"] is None
        assert captured["sample_step_s"] == 45.0

    def test_coverage_grid_requires_scenario_and_forwards_explicit_context(self, monkeypatch):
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
        analyzer = CoverageAnalyzer(reference_body="earth")

        result = analyzer.coverage_grid(
            "trajectory",
            instrument,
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
