from leibniz.api.context import Context
from leibniz.api.cr3bp import CR3BP
import leibniz.api.cr3bp as cr3bp_module


def _ctx() -> Context:
    return Context()


class TestCR3BPContext:
    def test_create_cr3bp_without_hidden_context(self):
        model = CR3BP("earth_moon")
        assert model.system == "earth_moon"
        assert not hasattr(model, "_ctx")

    def test_state_geometry_forwards_explicit_context(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}

        def fake_state_geometry(system, state, native_ctx):
            captured["system"] = system
            captured["state"] = state
            captured["ctx"] = native_ctx
            return {"jacobi": 3.1}

        monkeypatch.setattr(cr3bp_module._native, "cr3bp_state_geometry", fake_state_geometry)

        result = CR3BP("earth_moon").state_geometry([1, 0, 0, 0, 1, 0], ctx=ctx)

        assert result == {"jacobi": 3.1}
        assert captured["system"] == "earth_moon"
        assert captured["ctx"] is ctx.native
