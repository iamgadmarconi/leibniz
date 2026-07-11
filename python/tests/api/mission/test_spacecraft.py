"""Tests for the explicit spacecraft configuration/state API."""

from types import SimpleNamespace

import leibniz._native as _native
import pytest

from leibniz.api.runtime.context import Context
from leibniz.api.mission.instruments.instrument import Instrument
from leibniz.api.mission.spacecraft import (
    FuelTank,
    PropulsionSpec,
    Spacecraft,
    SpacecraftState,
    ThrusterSpec,
)


LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]


class TestContext:
    def test_wraps_native_context(self):
        ctx = Context()

        assert isinstance(ctx.native, _native.Context)
        assert "Context" in repr(ctx)

    def test_bodies_view_does_not_expose_registry_mutation(self):
        ctx = Context()

        registry = ctx.bodies()

        assert registry.get("earth") is not None
        assert not hasattr(registry, "register")


class TestSpacecraftState:
    def test_translational_state_converts_to_native(self):
        state = SpacecraftState.translational(
            LEO_STATE,
            frame="J2000",
            epoch=0.0,
        )

        native = state.to_native_state()

        assert isinstance(native, _native.PySpacecraftState)
        assert state.position == LEO_STATE[:3]
        assert state.velocity == LEO_STATE[3:]
        assert state.frame == "J2000"
        assert state.epoch == 0.0
        assert state.frame_semantics == "physical_cartesian"
        assert state.time_tag == "ephemeris_time"
        assert state.state_layout == "translational6"

    def test_cr3bp_state_carries_nondimensional_semantics(self):
        state = SpacecraftState.cr3bp(
            [0.8, 0.0, 0.05, 0.0, 0.2, 0.0],
            frame="EM_ROT",
            tau=0.25,
        )

        native = state.to_native_state()

        assert isinstance(native, _native.PySpacecraftState)
        assert state.frame_semantics == "rotating_nondimensional"
        assert state.time_tag == "nondimensional"
        assert state.epoch == 0.25

    def test_hamiltonian_state_carries_canonical_coordinates(self):
        state = SpacecraftState.hamiltonian(
            [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            frame="CANONICAL",
            time_value=0.0,
            time_tag="relative_seconds",
        )

        native = state.to_native_state()

        assert isinstance(native, _native.PySpacecraftState)
        assert state.state_layout == "hamiltonian6"
        assert state.q == [1.0, 2.0, 3.0]
        assert state.p == [4.0, 5.0, 6.0]

    def test_hamiltonian_state_rejects_translational_alias_properties(self):
        state = SpacecraftState.hamiltonian(
            [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            frame="BODY_FIXED",
            time_value=12.0,
            time_tag="relative_seconds",
        )

        native = state.to_native_state()
        roundtrip = SpacecraftState.from_native(native)

        assert isinstance(native, _native.PySpacecraftState)
        assert roundtrip.q == [1.0, 2.0, 3.0]
        assert roundtrip.p == [4.0, 5.0, 6.0]
        try:
            _ = roundtrip.position
            assert False, "hamiltonian state should not expose position"
        except ValueError:
            pass

    def test_from_state_vector_rejects_public_arbitrary_layout(self):
        with pytest.raises(ValueError, match="arbitrary"):
            SpacecraftState.from_state_vector(
                [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
                frame="J2000",
                time_value=0.0,
                state_layout="arbitrary",
                frame_semantics="physical_cartesian",
                time_tag="ephemeris_time",
            )


class TestSpacecraftSpec:
    def test_spacecraft_exposes_physical_properties_directly(self):
        spacecraft = Spacecraft("orbiter", mass_kg=500.0, area_m2=12.0, cd=2.3, cr=1.4)

        assert spacecraft.mass_kg == 500.0
        assert spacecraft.area_m2 == 12.0
        assert spacecraft.cd == 2.3
        assert spacecraft.cr == 1.4
        with pytest.raises(AttributeError):
            _ = spacecraft.satellite

    def test_spacecraft_accepts_typed_propulsion_spec(self, monkeypatch):
        captured: dict[str, object] = {}

        original = _native.PySpacecraftSpec

        def fake_py_spacecraft_spec(*args, **kwargs):
            captured.update(kwargs)
            return SimpleNamespace()

        monkeypatch.setattr(_native, "PySpacecraftSpec", fake_py_spacecraft_spec)
        spacecraft = Spacecraft(
            "thruster-bus",
            mass_kg=500.0,
            area_m2=10.0,
            propulsion=PropulsionSpec(
                thrusters=[
                    ThrusterSpec(
                        name="RCS-1",
                        position_b=[0.5, 0.0, 0.0],
                        direction_b=[0.0, 0.0, 1.0],
                        max_thrust_n=22.0,
                        isp_s=220.0,
                    )
                ],
                tanks=[FuelTank(name="main-tank", fuel_mass_kg=12.0)],
                thruster_tank_map=[0],
            ),
        )

        native = spacecraft.to_native_spec()

        assert isinstance(native, SimpleNamespace)
        assert isinstance(captured["propulsion"], _native.PropulsionSpec)
        monkeypatch.setattr(_native, "PySpacecraftSpec", original)

    def test_spacecraft_v1_transport_preserves_propulsion_and_payload_names(self):
        propulsion = PropulsionSpec(
            thrusters=[
                ThrusterSpec(
                    name="RCS-1",
                    position_b=[0.5, 0.0, 0.0],
                    direction_b=[0.0, 0.0, 1.0],
                    max_thrust_n=22.0,
                    isp_s=220.0,
                )
            ],
            tanks=[FuelTank(name="main-tank", fuel_mass_kg=12.0)],
            thruster_tank_map=[0],
        )
        spacecraft = Spacecraft("transport", propulsion=propulsion).add_instrument(
            Instrument.circular("camera", half_angle_deg=15.0)
        )

        payload = spacecraft.to_spec_dict()

        assert payload["propulsion"] == {
            "thrusters": [
                {
                    "name": "RCS-1",
                    "position_b": [0.5, 0.0, 0.0],
                    "direction_b": [0.0, 0.0, 1.0],
                    "max_thrust_n": 22.0,
                    "isp_s": 220.0,
                }
            ],
            "tanks": [{"name": "main-tank", "fuel_mass_kg": 12.0}],
            "thruster_tank_map": [0],
        }
        assert payload["payloads"] == ["camera"]
        assert spacecraft.to_native_spec().payloads == ["camera"]

    def test_spacecraft_rejects_explicit_propulsion_with_attitude_rcs(self):
        propulsion = PropulsionSpec(
            thrusters=[
                ThrusterSpec(
                    name="RCS-1",
                    position_b=[0.5, 0.0, 0.0],
                    direction_b=[0.0, 0.0, 1.0],
                    max_thrust_n=22.0,
                    isp_s=220.0,
                )
            ],
            tanks=[FuelTank(name="main-tank", fuel_mass_kg=12.0)],
            thruster_tank_map=[0],
        )

        with pytest.raises(ValueError, match="cannot define both propulsion"):
            Spacecraft(
                "ambiguous",
                propulsion=propulsion,
                attitude={"rcs": {"tanks": [], "thrusters": []}},
            )
