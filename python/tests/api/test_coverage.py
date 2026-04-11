from types import SimpleNamespace

import leibniz._native as _native
from leibniz.api.context import Context
from leibniz.api.coverage import CoverageAnalyzer, CoverageGridConfig


def _ctx() -> Context:
    return Context()


class TestCoverageAnalyzerContext:
    def test_create_analyzer_without_hidden_context(self):
        analyzer = CoverageAnalyzer(body_radius_km=6378.137, reference_body="earth")
        assert not hasattr(analyzer, "_ctx")

    def test_access_windows_requires_and_forwards_explicit_context(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}

        class FakeObserver:
            def time_bounds(self):
                return (10.0, 20.0)

        class FakeStateProvider:
            @staticmethod
            def from_trajectory(trajectory):
                captured["trajectory"] = trajectory
                return FakeObserver()

            @staticmethod
            def ground_station(**kwargs):
                captured["ground_station"] = kwargs
                return "ground-target"

        class FakeAccessConstraint:
            @staticmethod
            def elevation(*, station):
                captured["native_station"] = station
                return "elevation-constraint"

        def fake_compute_access_windows(observer, target, constraints, time_span, native_ctx, *, sample_step_s):
            captured["observer"] = observer
            captured["target"] = target
            captured["constraints"] = constraints
            captured["time_span"] = time_span
            captured["ctx"] = native_ctx
            captured["sample_step_s"] = sample_step_s
            return [["window"]]

        monkeypatch.setattr(_native, "StateProvider", FakeStateProvider)
        monkeypatch.setattr(_native, "AccessConstraint", FakeAccessConstraint)
        monkeypatch.setattr(_native, "compute_access_windows", fake_compute_access_windows)

        station = SimpleNamespace(
            id="gs-1",
            lat_deg=1.0,
            lon_deg=2.0,
            min_elevation_deg=5.0,
            alt_km=0.1,
            to_native=lambda: "native-station",
        )
        analyzer = CoverageAnalyzer(body_radius_km=6378.137, reference_body="earth")

        result = analyzer.access_windows("trajectory", [station], ctx=ctx, sample_step_s=45.0)

        assert result == [[["window"]]]
        assert captured["ctx"] is ctx.native
        assert captured["time_span"] == (10.0, 20.0)
        assert captured["sample_step_s"] == 45.0

    def test_coverage_grid_requires_and_forwards_explicit_context(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}

        class FakeObserver:
            def time_bounds(self):
                return (0.0, 60.0)

        class FakeStateProvider:
            @staticmethod
            def from_trajectory(trajectory):
                captured["trajectory"] = trajectory
                return FakeObserver()

        class FakeCoverageGrid:
            def __init__(self, *, lat_bounds, lon_bounds, resolution_deg):
                captured["grid_spec"] = {
                    "lat_bounds": lat_bounds,
                    "lon_bounds": lon_bounds,
                    "resolution_deg": resolution_deg,
                }

        def fake_compute_coverage_grid(**kwargs):
            captured["coverage_kwargs"] = kwargs
            return "grid-result"

        monkeypatch.setattr(_native, "StateProvider", FakeStateProvider)
        monkeypatch.setattr(_native, "CoverageGrid", FakeCoverageGrid)
        monkeypatch.setattr(_native, "compute_coverage_grid", fake_compute_coverage_grid)

        instrument = SimpleNamespace(to_native=lambda: "native-instrument")
        analyzer = CoverageAnalyzer(body_radius_km=6378.137, reference_body="earth")

        result = analyzer.coverage_grid(
            "trajectory",
            instrument,
            ctx=ctx,
            grid=CoverageGridConfig(resolution_deg=2.5),
            sample_step_s=15.0,
        )

        assert result == "grid-result"
        assert captured["coverage_kwargs"]["ctx"] is ctx.native
        assert captured["coverage_kwargs"]["body_name"] == "earth"
        assert captured["coverage_kwargs"]["time_span"] == (0.0, 60.0)
        assert captured["coverage_kwargs"]["sample_step_s"] == 15.0
        assert captured["grid_spec"]["resolution_deg"] == 2.5
