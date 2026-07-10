from types import SimpleNamespace

import leibniz.api.dynamics.transfers as transfers_module
from leibniz.api.runtime.context import Context
from leibniz.api.dynamics.transfers import MgaOptimizeConfig, Transfer


def _ctx() -> Context:
    return Context()


class TestTransferContext:
    def test_native_module_does_not_export_legacy_raw_history_helpers(self):
        assert not hasattr(transfers_module._native, "propagate_mga")
        assert not hasattr(transfers_module._native, "KeplerArcSample")
        assert not hasattr(transfers_module._native, "MgaPropagationResult")
        assert not hasattr(transfers_module._native, "sample_two_body_kepler_arc")

    def test_create_transfer_without_hidden_context(self):
        transfer = Transfer("earth", "mars")
        assert not hasattr(transfer, "_ctx")

    def test_lambert_does_not_infer_central_body_in_python(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}

        def fake_solve_lambert_transfer(dep, arr, dep_epoch, arr_epoch, **kwargs):
            captured["dep"] = dep
            captured["arr"] = arr
            captured["ctx"] = kwargs.get("ctx")
            captured["kwargs"] = kwargs
            return SimpleNamespace(
                mu=1.0,
                departure_state=[0.0] * 6,
                arrival_state=[0.0] * 6,
                central_body="jupiter",
            )

        monkeypatch.setattr(
            transfers_module._native,
            "solve_lambert_transfer",
            fake_solve_lambert_transfer,
        )

        result = (
            Transfer("earth", "mars")
            .depart_at(0.0)
            .arrive_at(86_400.0)
            .lambert(ctx=ctx)
        )

        assert captured["ctx"] is ctx.native
        assert captured["kwargs"].get("central_body") is None
        assert result.central_body == "jupiter"

    def test_lambert_forwards_explicit_context(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}

        def fake_solve_lambert_transfer(dep, arr, dep_epoch, arr_epoch, **kwargs):
            captured["dep"] = dep
            captured["arr"] = arr
            captured["ctx"] = kwargs.get("ctx")
            captured["kwargs"] = kwargs
            return SimpleNamespace(
                mu=1.0,
                departure_state=[0.0] * 6,
                arrival_state=[0.0] * 6,
                central_body="sun",
            )

        monkeypatch.setattr(
            transfers_module._native,
            "solve_lambert_transfer",
            fake_solve_lambert_transfer,
        )

        result = (
            Transfer("earth", "mars", central_body="sun")
            .depart_at(0.0)
            .arrive_at(86_400.0)
            .lambert(ctx=ctx)
        )

        assert captured["ctx"] is ctx.native
        assert captured["kwargs"]["central_body"] == "sun"
        assert result.central_body == "sun"

    def test_lambert_context_mutation_never_reuses_stale_cache(self, monkeypatch):
        class MutableNativeContext:
            physics_revision = 0

        native_context = MutableNativeContext()
        ctx = SimpleNamespace(native=native_context)
        revisions: list[int] = []

        def fake_solve_lambert_transfer(*args, **kwargs):
            revision = kwargs["ctx"].physics_revision
            revisions.append(revision)
            return SimpleNamespace(physics_revision=revision)

        monkeypatch.setattr(
            transfers_module._native,
            "solve_lambert_transfer",
            fake_solve_lambert_transfer,
        )
        transfer = Transfer("earth", "mars").depart_at(0.0).arrive_at(86_400.0)

        first = transfer.lambert(ctx=ctx)
        native_context.physics_revision = 1
        second = transfer.lambert(ctx=ctx)

        assert revisions == [0, 1]
        assert first.physics_revision == 0
        assert second.physics_revision == 1

    def test_propagate_lambert_forwards_fractional_count_to_native_validation(
        self, monkeypatch
    ):
        captured: dict[str, object] = {}
        ctx = SimpleNamespace(native=object())

        def fake_solve_lambert_propagation_transfer(*args, **kwargs):
            captured["samples_per_arc"] = kwargs["samples_per_arc"]
            return SimpleNamespace()

        monkeypatch.setattr(
            transfers_module._native,
            "solve_lambert_propagation_transfer",
            fake_solve_lambert_propagation_transfer,
        )

        Transfer("earth", "mars").depart_at(0.0).arrive_at(1.0).propagate_lambert(
            ctx=ctx,
            samples_per_arc=1.5,
        )

        assert captured["samples_per_arc"] == 1.5

    def test_optimize_mga_does_not_infer_central_body_in_python(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}
        monkeypatch.setattr(
            transfers_module._native,
            "_validate_mga_sequence_length",
            lambda *args: None,
            raising=False,
        )
        native_result = SimpleNamespace(
            solutions=[],
            central_body="sun",
            mu_central=132_712_440_041.94,
            best_dv=None,
            has_feasible_solution=False,
            termination="max_iterations",
            mbh_outer_termination=None,
            mbh_incumbent_termination=None,
            converged=False,
        )

        def fake_solve_mga_transfer(**kwargs):
            captured["kwargs"] = kwargs
            return native_result

        monkeypatch.setattr(
            transfers_module._native, "solve_mga_transfer", fake_solve_mga_transfer
        )

        result = (
            Transfer("earth", "mars")
            .depart_at(0.0)
            .optimize_mga(["earth", "mars"], ctx=ctx)
        )

        assert result is native_result
        assert result.solutions == []
        assert result.central_body == "sun"
        assert result.mu_central == 132_712_440_041.94
        assert result.best_dv is None
        assert result.has_feasible_solution is False
        assert result.termination == "max_iterations"
        assert result.mbh_outer_termination is None
        assert result.mbh_incumbent_termination is None
        assert result.converged is False
        assert captured["kwargs"]["ctx"] is ctx.native
        assert captured["kwargs"].get("central_body") is None
        assert captured["kwargs"]["optimizer"].mbh_max_hops == 1000
        assert captured["kwargs"]["optimizer"].seed == 42

    def test_lambert_from_trajectories_routes_through_native_transfer_boundary(
        self, monkeypatch
    ):
        captured: dict[str, object] = {}
        ctx = _ctx()
        departure_trajectory = object()
        arrival_trajectory = object()

        def fake_solve_lambert_trajectory_transfer(
            departure,
            arrival,
            departure_epoch,
            arrival_epoch,
            mu,
            *,
            ctx,
            **kwargs,
        ):
            captured["departure"] = departure
            captured["arrival"] = arrival
            captured["departure_epoch"] = departure_epoch
            captured["arrival_epoch"] = arrival_epoch
            captured["mu"] = mu
            captured["ctx"] = ctx
            captured["kwargs"] = kwargs
            return SimpleNamespace(
                mu=mu, departure_state=[0.0] * 6, arrival_state=[0.0] * 6
            )

        monkeypatch.setattr(
            transfers_module._native,
            "solve_lambert_trajectory_transfer",
            fake_solve_lambert_trajectory_transfer,
            raising=False,
        )

        result = transfers_module.lambert_from_trajectories(
            departure_trajectory,
            arrival_trajectory,
            0.0,
            86_400.0,
            1.0,
            ctx=ctx,
            revolutions=2,
            prograde=False,
            path="long",
            branch="left",
        )

        assert captured["departure"] is departure_trajectory
        assert captured["arrival"] is arrival_trajectory
        assert captured["departure_epoch"] == 0.0
        assert captured["arrival_epoch"] == 86_400.0
        assert captured["mu"] == 1.0
        assert captured["ctx"] is ctx.native
        assert captured["kwargs"]["revolutions"] == 2
        assert captured["kwargs"]["prograde"] is False
        assert captured["kwargs"]["path"] == "long"
        assert captured["kwargs"]["branch"] == "left"
        assert result.mu == 1.0

    def test_propagate_mga_uses_native_transfer_materialization(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}
        fake_solution = SimpleNamespace()
        fake_trajectory = object()
        fake_body_ephemeris = {"sun": object()}

        def fake_propagate_mga_transfer_solution(
            solution, native_ctx, *, samples_per_leg=300
        ):
            captured["solution"] = solution
            captured["ctx"] = native_ctx
            captured["samples_per_leg"] = samples_per_leg
            return SimpleNamespace(
                trajectory=fake_trajectory,
                body_ephemeris=fake_body_ephemeris,
                sequence=["earth", "mars"],
                launch_epoch=12_345.0,
                total_tof_days=120.0,
            )

        monkeypatch.setattr(
            transfers_module._native,
            "propagate_mga_transfer_solution",
            fake_propagate_mga_transfer_solution,
            raising=False,
        )

        result = Transfer("earth", "mars").propagate_mga(
            fake_solution,
            ctx=ctx,
            samples_per_leg=1,
        )

        assert captured["solution"] is fake_solution
        assert captured["ctx"] is ctx.native
        assert captured["samples_per_leg"] == 1
        assert result.trajectory is fake_trajectory
        assert result.body_ephemeris is fake_body_ephemeris
        assert result.sequence == ["earth", "mars"]
        assert result.launch_epoch == 12_345.0
        assert result.total_tof_days == 120.0

    def test_propagate_mga_model_dump_delegates_to_native_serializer(self, monkeypatch):
        ctx = _ctx()
        fake_solution = SimpleNamespace()
        native_payload = {
            "trajectory": {"times": [0.0, 1.0]},
            "body_ephemeris": {"sun": {"times": [0.0, 1.0]}},
            "sequence": ["earth", "mars"],
            "launch_epoch": {"value": 12_345.0, "unit": "et_seconds"},
            "total_tof_days": 120.0,
        }

        class NativeResult:
            trajectory = object()
            body_ephemeris = {"sun": object()}
            sequence = ["earth", "mars"]
            launch_epoch = 12_345.0
            total_tof_days = 120.0

            def to_dict(self):
                return native_payload

        monkeypatch.setattr(
            transfers_module._native,
            "propagate_mga_transfer_solution",
            lambda *args, **kwargs: NativeResult(),
            raising=False,
        )

        result = Transfer("earth", "mars").propagate_mga(
            fake_solution,
            ctx=ctx,
            samples_per_leg=42,
        )

        assert result.model_dump() == native_payload

    def test_enumerate_sequences_routes_through_native_transfer_boundary(
        self, monkeypatch
    ):
        ctx = _ctx()
        captured: dict[str, object] = {}
        monkeypatch.setattr(
            transfers_module._native,
            "_validate_mga_sequence_enumeration",
            lambda *args: None,
            raising=False,
        )

        def fake_enumerate_mga_sequences_native(
            *,
            departure_body,
            arrival_body,
            flyby_candidates,
            max_flybys=2,
            allow_resonant=False,
            ctx,
        ):
            captured["departure_body"] = departure_body
            captured["arrival_body"] = arrival_body
            captured["flyby_candidates"] = flyby_candidates
            captured["max_flybys"] = max_flybys
            captured["allow_resonant"] = allow_resonant
            captured["ctx"] = ctx
            return SimpleNamespace(
                departure_body="earth",
                arrival_body="mars",
                flyby_candidates=["venus"],
                max_flybys=max_flybys,
                allow_resonant=allow_resonant,
                sequences=[["earth", "mars"], ["earth", "venus", "mars"]],
                count=2,
            )

        monkeypatch.setattr(
            transfers_module._native,
            "enumerate_mga_sequences_native",
            fake_enumerate_mga_sequences_native,
            raising=False,
        )

        result = Transfer("earth", "mars").enumerate_sequences(
            ctx=ctx,
            flyby_candidates=[" VeNuS "],
            max_flybys=1,
            allow_resonant=True,
        )

        assert captured["departure_body"] == "earth"
        assert captured["arrival_body"] == "mars"
        assert captured["flyby_candidates"] == ["venus"]
        assert captured["max_flybys"] == 1
        assert captured["allow_resonant"] is True
        assert captured["ctx"] is ctx.native
        assert result.departure_body == "earth"
        assert result.arrival_body == "mars"
        assert result.flyby_candidates == ["venus"]
        assert result.sequences == [["earth", "mars"], ["earth", "venus", "mars"]]
        assert result.count == 2

    def test_enumerate_sequences_preserves_explicit_empty_candidates(self, monkeypatch):
        captured: dict[str, object] = {}
        ctx = SimpleNamespace(native=object())
        monkeypatch.setattr(
            transfers_module._native,
            "_validate_mga_sequence_enumeration",
            lambda *args: None,
            raising=False,
        )

        def fake_enumerate_mga_sequences_native(**kwargs):
            captured.update(kwargs)
            return SimpleNamespace(
                departure_body="earth",
                arrival_body="mars",
                flyby_candidates=[],
                max_flybys=0,
                allow_resonant=False,
                sequences=[["earth", "mars"]],
                count=1,
            )

        monkeypatch.setattr(
            transfers_module._native,
            "enumerate_mga_sequences_native",
            fake_enumerate_mga_sequences_native,
            raising=False,
        )

        result = Transfer("earth", "mars").enumerate_sequences(
            ctx=ctx,
            flyby_candidates=[],
            max_flybys=0,
        )

        assert captured["flyby_candidates"] == []
        assert result.flyby_candidates == []
        assert result.sequences == [["earth", "mars"]]

    def test_enumerate_sequences_does_not_read_context_registry_in_python(
        self, monkeypatch
    ):
        captured: dict[str, object] = {}
        monkeypatch.setattr(
            transfers_module._native,
            "_validate_mga_sequence_enumeration",
            lambda *args: None,
            raising=False,
        )

        class NativeHandle:
            pass

        fake_ctx = SimpleNamespace(native=NativeHandle())

        def fake_enumerate_mga_sequences_native(
            *,
            departure_body,
            arrival_body,
            flyby_candidates,
            max_flybys=2,
            allow_resonant=False,
            ctx,
        ):
            captured["departure_body"] = departure_body
            captured["arrival_body"] = arrival_body
            captured["flyby_candidates"] = flyby_candidates
            captured["ctx"] = ctx
            return SimpleNamespace(
                departure_body="earth",
                arrival_body="mars",
                flyby_candidates=["venus"],
                max_flybys=max_flybys,
                allow_resonant=allow_resonant,
                sequences=[["earth", "mars"]],
                count=1,
            )

        monkeypatch.setattr(
            transfers_module._native,
            "enumerate_mga_sequences_native",
            fake_enumerate_mga_sequences_native,
            raising=False,
        )

        result = Transfer("earth", "mars").enumerate_sequences(
            ctx=fake_ctx,
            flyby_candidates=["venus"],
        )

        assert captured["departure_body"] == "earth"
        assert captured["arrival_body"] == "mars"
        assert captured["flyby_candidates"] == ["venus"]
        assert captured["ctx"] is fake_ctx.native
        assert result.sequences == [["earth", "mars"]]
        assert result.count == 1

    def test_mga_config_preserves_explicit_empty_bounds(self):
        config = MgaOptimizeConfig(
            tof_bounds_days=[],
            alpha_bounds_per_leg=[],
            rp_bounds_per_flyby=[],
            gamma_bounds_per_flyby=[],
            total_tof_bounds_days=[],
        )
        kwargs = config.to_native_kwargs(sequence_len=3)

        assert kwargs["tof_bounds_days"] == []
        assert kwargs["alpha_bounds_per_leg"] == []
        assert kwargs["rp_bounds_per_flyby"] == []
        assert kwargs["gamma_bounds_per_flyby"] == []
        assert kwargs["total_tof_bounds_days"] == []
        assert config.tof_upper_seconds(sequence_len=3) == 2 * 365.25 * 86_400.0

    def test_mga_config_defaults_and_mbh_hop_transport_match_core(self):
        config = MgaOptimizeConfig()
        kwargs = config.to_native_kwargs(sequence_len=2)

        assert config.seed == 42
        assert config.mbh_max_hops == 1000
        assert kwargs["seed"] == 42
        assert kwargs["mbh_max_hops"] == 1000
