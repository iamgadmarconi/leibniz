from types import SimpleNamespace

import leibniz.api.transfers as transfers_module
from leibniz.api.context import Context
from leibniz.api.transfers import Transfer


def _ctx() -> Context:
    return Context()


class TestTransferContext:
    def test_create_transfer_without_hidden_context(self):
        transfer = Transfer("earth", "mars")
        assert not hasattr(transfer, "_ctx")

    def test_lambert_does_not_infer_central_body_in_python(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}

        def fake_solve_lambert_transfer(dep, arr, dep_epoch, arr_epoch, native_ctx, **kwargs):
            captured["dep"] = dep
            captured["arr"] = arr
            captured["ctx"] = native_ctx
            captured["kwargs"] = kwargs
            return SimpleNamespace(
                mu=1.0,
                departure_state=[0.0] * 6,
                arrival_state=[0.0] * 6,
                central_body="jupiter",
            )

        class FakeLambertTransferResult:
            def __init__(self, native, **kwargs):
                self.native = native
                self.kwargs = kwargs

        monkeypatch.setattr(transfers_module._native, "solve_lambert_transfer", fake_solve_lambert_transfer)
        monkeypatch.setattr(transfers_module, "LambertTransferResult", FakeLambertTransferResult)

        result = (
            Transfer("earth", "mars")
            .depart_at(0.0)
            .arrive_at(86_400.0)
            .lambert(ctx=ctx)
        )

        assert captured["ctx"] is ctx.native
        assert captured["kwargs"].get("central_body") is None
        assert result.kwargs["cb_key"] == "jupiter"

    def test_lambert_forwards_explicit_context(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}

        def fake_solve_lambert_transfer(dep, arr, dep_epoch, arr_epoch, native_ctx, **kwargs):
            captured["dep"] = dep
            captured["arr"] = arr
            captured["ctx"] = native_ctx
            captured["kwargs"] = kwargs
            return SimpleNamespace(mu=1.0, departure_state=[0.0] * 6, arrival_state=[0.0] * 6)

        class FakeLambertTransferResult:
            def __init__(self, native, **kwargs):
                self.native = native
                self.kwargs = kwargs

        monkeypatch.setattr(transfers_module._native, "solve_lambert_transfer", fake_solve_lambert_transfer)
        monkeypatch.setattr(transfers_module, "LambertTransferResult", FakeLambertTransferResult)

        result = (
            Transfer("earth", "mars", central_body="sun")
            .depart_at(0.0)
            .arrive_at(86_400.0)
            .lambert(ctx=ctx)
        )

        assert captured["ctx"] is ctx.native
        assert captured["kwargs"]["central_body"] == "sun"
        assert result.kwargs["ctx"] is ctx.native

    def test_optimize_mga_does_not_infer_central_body_in_python(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}

        def fake_solve_mga_transfer(**kwargs):
            captured["kwargs"] = kwargs
            return SimpleNamespace(solutions=[])

        monkeypatch.setattr(transfers_module._native, "solve_mga_transfer", fake_solve_mga_transfer)

        result = (
            Transfer("earth", "mars")
            .depart_at(0.0)
            .optimize_mga(["earth", "mars"], ctx=ctx)
        )

        assert result == []
        assert captured["kwargs"]["ctx"] is ctx.native
        assert captured["kwargs"].get("central_body") is None
