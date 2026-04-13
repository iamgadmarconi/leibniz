from leibniz.api.runtime.context import Context
from leibniz.api.dynamics.cr3bp import CR3BP
import leibniz.api.dynamics.cr3bp as cr3bp_module
import leibniz._native as _native
import pytest


def _ctx() -> Context:
    return Context()


class TestCR3BPContext:
    def test_create_cr3bp_without_hidden_context(self):
        model = CR3BP("earth_moon")
        assert model.system == "earth_moon"
        assert not hasattr(model, "_ctx")

    def test_orbit_family_requires_explicit_context(self):
        with pytest.raises(TypeError):
            CR3BP("earth_moon").orbit_family(
                family="halo",
                libration_point=1,
                amplitude_z=0.01,
            )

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

    def test_initial_condition_accepts_typed_dynamic_system(self, monkeypatch):
        system = _native.Cr3bpSystem(
            "mars",
            "phobos",
            mu_primary=42828.375816,
            mu_secondary=0.0007112,
            distance_scale_km=9376.0,
        )
        captured: dict[str, object] = {}

        def fake_initial_condition(
            transported_system,
            family,
            libration_point,
            amplitude_x,
            amplitude_y,
            amplitude_z,
            zenith,
            target_jacobi,
            phi,
            psi,
        ):
            captured["system"] = transported_system
            return {"initial_state": [0.0] * 6}

        monkeypatch.setattr(
            cr3bp_module._native,
            "generate_cr3bp_initial_condition",
            fake_initial_condition,
        )

        CR3BP(system).initial_condition(
            family="halo",
            libration_point=1,
            amplitude_z=0.01,
        )

        assert captured["system"] is system

    def test_heteroclinic_forwards_distinct_source_and_target_manifold_configs(
        self,
        monkeypatch,
    ):
        ctx = _ctx()
        source_calls: list[object] = []
        target_calls: list[object] = []
        marker_to_role: dict[int, str] = {}
        captured: dict[str, object] = {}

        source_cfg = cr3bp_module.CR3BPManifoldConfig(
            stable=False,
            direction="negative",
            step=0.1,
            integration_fraction=0.2,
            eigenvector_index=1,
            displacement=1.0e-6,
            dt=1.0e-2,
            method="adaptive",
            order=8,
            propagation_steps=120,
        )
        target_cfg = cr3bp_module.CR3BPManifoldConfig(
            stable=True,
            direction="positive",
            step=0.25,
            integration_fraction=0.4,
            eigenvector_index=2,
            displacement=2.0e-6,
            dt=5.0e-3,
            method="fixed",
            order=6,
            propagation_steps=240,
        )

        def fake_make_manifold_config(config):
            marker = object()
            marker_to_role[id(marker)] = (
                "source" if config is source_cfg else "target" if config is target_cfg else "other"
            )
            if config is source_cfg:
                source_calls.append(config)
            if config is target_cfg:
                target_calls.append(config)
            return marker

        def fake_connections(
            system,
            source_seed,
            target_seed,
            source_native_config,
            target_native_config,
            section,
            native_ctx,
        ):
            captured["source_config_role"] = marker_to_role[id(source_native_config)]
            captured["target_config_role"] = marker_to_role[id(target_native_config)]
            captured["ctx"] = native_ctx
            return {"strategy": "manifold_connections"}

        monkeypatch.setattr(
            cr3bp_module,
            "_make_manifold_config",
            fake_make_manifold_config,
        )
        monkeypatch.setattr(
            cr3bp_module._native,
            "generate_cr3bp_heteroclinic_connections",
            fake_connections,
        )

        result = CR3BP("earth_moon").heteroclinic_connections(
            ctx=ctx,
            source_manifold=source_cfg,
            target_manifold=target_cfg,
        )

        assert result == {"strategy": "manifold_connections"}
        assert source_calls == [source_cfg]
        assert target_calls == [target_cfg]
        assert captured["source_config_role"] == "source"
        assert captured["target_config_role"] == "target"
        assert captured["ctx"] is ctx.native

    def test_center_manifold_map_forwards_native_system_keyword_and_valid_defaults(
        self,
        monkeypatch,
    ):
        captured: dict[str, object] = {}

        def fake_center_manifold_map(**kwargs):
            captured.update(kwargs)
            return {"points": []}

        monkeypatch.setattr(
            cr3bp_module._native,
            "generate_cr3bp_center_manifold_map",
            fake_center_manifold_map,
        )

        result = CR3BP("earth_moon").center_manifold_map()

        assert result == {"points": []}
        assert captured["system"] == "earth_moon"
        assert "system_id" not in captured
        assert captured["axis_x"] == "q2"
        assert captured["axis_y"] == "p2"

    def test_center_manifold_map_forwards_explicit_axes_without_rewriting(
        self,
        monkeypatch,
    ):
        captured: dict[str, object] = {}

        def fake_center_manifold_map(**kwargs):
            captured.update(kwargs)
            return {"points": []}

        monkeypatch.setattr(
            cr3bp_module._native,
            "generate_cr3bp_center_manifold_map",
            fake_center_manifold_map,
        )

        CR3BP("earth_moon").center_manifold_map(axis_x="q3", axis_y="p3")

        assert captured["axis_x"] == "q3"
        assert captured["axis_y"] == "p3"
