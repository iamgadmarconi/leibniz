"""Tests for the explicit spacecraft configuration/state API."""

from types import SimpleNamespace

import leibniz._native as _native

from leibniz.api.context import Context
from leibniz.api.spacecraft import (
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

    def test_arbitrary_state_supports_custom_dynamics_layout(self):
        state = SpacecraftState.arbitrary(
            [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0],
            frame="J2000",
            time_value=0.0,
            time_tag="relative_seconds",
        )

        native = state.to_native_state()

        assert isinstance(native, _native.PySpacecraftState)
        assert state.state_layout == "arbitrary"
        assert state.additional_state == [7.0, 8.0]

    def test_arbitrary_state_preserves_mass_attitude_and_angular_rate(self):
        state = SpacecraftState.arbitrary(
            [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            frame="BODY_FIXED",
            time_value=12.0,
            time_tag="relative_seconds",
            mass_kg=75.0,
            attitude=[1.0, 0.0, 0.0, 0.0],
            angular_rate=[0.1, 0.2, 0.3],
            additional_state=[9.0, 10.0],
        )

        native = state.to_native_state()
        roundtrip = SpacecraftState.from_native(native)

        assert isinstance(native, _native.PySpacecraftState)
        assert state.mass_kg == 75.0
        assert state.attitude == [1.0, 0.0, 0.0, 0.0]
        assert state.angular_rate == [0.1, 0.2, 0.3]
        assert state.additional_state == [9.0, 10.0]
        assert roundtrip.mass_kg == 75.0
        assert roundtrip.attitude == [1.0, 0.0, 0.0, 0.0]
        assert roundtrip.angular_rate == [0.1, 0.2, 0.3]
        assert roundtrip.additional_state == [9.0, 10.0]
        assert roundtrip.state_vector == [
            1.0,
            2.0,
            3.0,
            4.0,
            5.0,
            6.0,
            75.0,
            1.0,
            0.0,
            0.0,
            0.0,
            0.1,
            0.2,
            0.3,
            9.0,
            10.0,
        ]


class TestSpacecraftSpec:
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
