from leibniz.api.runtime.context import Context
from leibniz.api.dynamics.cr3bp import CR3BP
import leibniz.api.dynamics.cr3bp as cr3bp_module
import leibniz._native as _native
import pytest


def _ctx() -> Context:
    return Context()


def test_search_config_rejects_removed_phantom_worker_field() -> None:
    assert "n_workers" not in cr3bp_module.CR3BPSearchConfig.__dataclass_fields__
    with pytest.raises(TypeError, match="n_workers"):
        cr3bp_module.CR3BPSearchConfig(n_workers=2)


def test_default_manifold_step_budget_covers_default_branch_duration() -> None:
    config = cr3bp_module.CR3BPManifoldConfig()
    required_steps = config.integration_fraction * 2.0 * 3.141592653589793 / config.dt

    assert config.propagation_steps >= required_steps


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

    def test_orbit_family_reports_aligned_authoritative_outcomes(self):
        result = CR3BP("earth_moon").orbit_family(
            family="lyapunov",
            libration_point=1,
            amplitude_x=0.01,
            step_size=0.02,
            max_members=2,
            propagation_steps=32,
            ctx=_ctx(),
        )

        assert result.termination == "member_budget_exhausted"
        assert result.member_convergence == ["corrector_converged"] * len(
            result.trajectories
        )
        assert result.accepted_count == len(result.member_convergence)
        payload = result.to_dict()
        assert payload["termination"] == result.termination
        assert payload["member_convergence"] == result.member_convergence

    def test_orbit_family_rejects_oversized_grid_before_correction(self):
        with pytest.raises(ValueError, match="integration step limit per member"):
            CR3BP("earth_moon").orbit_family(
                family="lyapunov",
                libration_point=1,
                amplitude_x=0.01,
                max_members=1,
                propagation_steps=250_000,
                ctx=_ctx(),
            )

    @pytest.mark.parametrize(
        ("method", "order", "message"),
        [
            ("unknown", 8, "method must be"),
            ("fixed", 5, "orders 4, 6, and 8"),
            ("adaptive", 6, "requires order 8"),
            ("symplectic", 8, "symplectic"),
        ],
    )
    def test_manifold_integrators_are_never_silently_substituted(
        self,
        method,
        order,
        message,
    ):
        config = cr3bp_module.CR3BPManifoldConfig(method=method, order=order)
        with pytest.raises(ValueError, match=message):
            CR3BP("earth_moon").manifold(config=config)

    def test_manifold_rejects_adaptive_budget_that_cannot_reach_endpoint(self):
        config = cr3bp_module.CR3BPManifoldConfig(
            dt=1e-3,
            integration_fraction=0.5,
            propagation_steps=500,
        )

        with pytest.raises(
            ValueError,
            match=r"requires at least 3142 accepted steps because max_step=dt=0\.001",
        ):
            CR3BP("earth_moon").manifold(amplitude_z=0.01, config=config)

    def test_center_manifold_degree_is_bounded_before_polynomial_allocation(self):
        with pytest.raises(ValueError, match="normal-form degree"):
            CR3BP("earth_moon").center_manifold(degree=13)

    def test_state_geometry_forwards_explicit_context(self, monkeypatch):
        ctx = _ctx()
        captured: dict[str, object] = {}

        def fake_state_geometry(system, state, native_ctx):
            captured["system"] = system
            captured["state"] = state
            captured["ctx"] = native_ctx
            return {"jacobi": 3.1}

        monkeypatch.setattr(
            cr3bp_module._native, "cr3bp_state_geometry", fake_state_geometry
        )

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
                "source"
                if config is source_cfg
                else "target"
                if config is target_cfg
                else "other"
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

    def test_heteroclinic_section_rejects_invalid_direction_and_projection(self):
        search = cr3bp_module.CR3BPSearchConfig()

        with pytest.raises(ValueError, match="exactly two coordinates"):
            cr3bp_module._make_section_config(
                cr3bp_module.CR3BPSectionConfig(plane_coords=("y",)),
                search,
            )

        with pytest.raises(ValueError, match="crossing direction"):
            cr3bp_module._make_section_config(
                cr3bp_module.CR3BPSectionConfig(direction=2),
                search,
            )

        with pytest.raises(ValueError, match="projection axes must be distinct"):
            cr3bp_module._make_section_config(
                cr3bp_module.CR3BPSectionConfig(plane_coords=("y", "y")),
                search,
            )

    def test_center_manifold_map_forwards_native_system_keyword_without_python_map_defaults(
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
        assert captured["libration_point"] == 1
        assert captured["degree"] == 6
        assert captured["energy"] == 0.7
        assert captured["section_coord"] == "q3"
        assert captured["seeding_strategy"] is None
        assert captured["n_seeds"] is None
        assert captured["iterations"] is None
        assert "axis_x" not in captured
        assert "axis_y" not in captured
