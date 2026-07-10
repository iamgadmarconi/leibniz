//! P5 actuator/payload electrical spec-surface integration tests.
//!
//! OWNER: p5-actuator-payload-specs. Locks the P5 optional electrical
//! params on the mission actuator/payload specs:
//!
//! - `WheelElectricalSpec` (motor_efficiency fraction in (0, 1],
//!   idle_power_w finite non-negative W);
//! - `MtqElectricalSpec` (moment_constant_a_m2_per_a A·m² per A and
//!   resistance_ohm ohm, both finite strictly positive);
//! - `PayloadSpec.power_w` (optional finite non-negative W);
//! - BACK-COMPAT FREEZE: the existing `ReactionWheelSpec::new` (5 args),
//!   `MagnetorquerSpec::new` (3 args) and `PayloadSpec::new` (1 arg)
//!   constructors keep working unchanged and default the new optional
//!   params to `None`.
//!
//! This file compiles as a separate crate: only `pub` items of
//! native-core are reachable, so it locks the public P5 spec surface.

use native_core::mission::{
    attitude::{
        AttitudeSubsystem, MagnetorquerSpec, MassProperties, MtqElectricalSpec, ReactionWheelSpec,
        WheelElectricalSpec,
    },
    spacecraft::PayloadSpec,
};

fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
    [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
}

fn mass_properties() -> MassProperties {
    MassProperties::new(diag(10.0, 20.0, 25.0), [0.0; 3])
        .expect("diagonal SPD inertia should build")
}

fn wheel(name: &str, spin_axis_b: [f64; 3]) -> ReactionWheelSpec {
    ReactionWheelSpec::new(name, spin_axis_b, 0.2, 15.0, 0.05)
        .expect("valid reaction wheel should build")
}

fn magnetorquer(name: &str) -> MagnetorquerSpec {
    MagnetorquerSpec::new(name, [0.0, 0.0, 1.0], 30.0).expect("valid magnetorquer should build")
}

// ---------------------------------------------------------------------
// (a) WheelElectricalSpec validation sweep
// ---------------------------------------------------------------------

#[test]
fn wheel_electrical_rejects_bad_motor_efficiency_naming_the_field() {
    for bad in [0.0, -0.5, 1.5, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let err = WheelElectricalSpec::new(bad, 1.0)
            .expect_err("motor_efficiency outside (0, 1] must be rejected");
        assert!(
            err.to_string().contains("motor_efficiency"),
            "message must name motor_efficiency for input {bad}: {err}"
        );
    }
}

#[test]
fn wheel_electrical_accepts_efficiency_exactly_one() {
    let spec = WheelElectricalSpec::new(1.0, 0.5)
        .expect("motor_efficiency exactly 1.0 is inside the half-open (0, 1] interval");
    assert_eq!(spec.motor_efficiency(), 1.0);
}

#[test]
fn wheel_electrical_rejects_bad_idle_power_naming_the_field() {
    for bad in [-1.0e-9, -3.0, f64::NAN, f64::INFINITY] {
        let err = WheelElectricalSpec::new(0.8, bad)
            .expect_err("negative / non-finite idle_power_w must be rejected");
        assert!(
            err.to_string().contains("idle_power_w"),
            "message must name idle_power_w for input {bad}: {err}"
        );
    }
}

#[test]
fn wheel_electrical_accepts_zero_idle_power() {
    let spec = WheelElectricalSpec::new(0.8, 0.0)
        .expect("idle_power_w exactly 0.0 is a valid non-negative draw");
    assert_eq!(spec.idle_power_w(), 0.0);
}

#[test]
fn wheel_electrical_getters_echo_inputs_exactly() {
    let spec = WheelElectricalSpec::new(0.85, 1.25).expect("valid wheel electrical should build");
    assert_eq!(spec.motor_efficiency(), 0.85);
    assert_eq!(spec.idle_power_w(), 1.25);
}

// ---------------------------------------------------------------------
// (b) MtqElectricalSpec validation sweep
// ---------------------------------------------------------------------

#[test]
fn mtq_electrical_rejects_bad_moment_constant_naming_the_field() {
    for bad in [0.0, -4.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let err = MtqElectricalSpec::new(bad, 25.0)
            .expect_err("zero / negative / non-finite moment constant must be rejected");
        assert!(
            err.to_string().contains("moment_constant_a_m2_per_a"),
            "message must name moment_constant_a_m2_per_a for input {bad}: {err}"
        );
    }
}

#[test]
fn mtq_electrical_rejects_bad_resistance_naming_the_field() {
    for bad in [0.0, -25.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let err = MtqElectricalSpec::new(4.0, bad)
            .expect_err("zero / negative / non-finite resistance must be rejected");
        assert!(
            err.to_string().contains("resistance_ohm"),
            "message must name resistance_ohm for input {bad}: {err}"
        );
    }
}

#[test]
fn mtq_electrical_getters_echo_inputs_exactly() {
    let spec = MtqElectricalSpec::new(4.0, 25.0).expect("valid mtq electrical should build");
    assert_eq!(spec.moment_constant_a_m2_per_a(), 4.0);
    assert_eq!(spec.resistance_ohm(), 25.0);
}

// ---------------------------------------------------------------------
// (c) Back-compat freeze: existing constructors unchanged, None defaults
// ---------------------------------------------------------------------

#[test]
fn reaction_wheel_five_arg_constructor_defaults_electrical_none() {
    let wheel = ReactionWheelSpec::new("rw1", [1.0, 0.0, 0.0], 0.2, 15.0, 0.05)
        .expect("frozen 5-arg wheel constructor should keep working");
    wheel
        .validate()
        .expect("wheel without electrical params validates");
    assert!(wheel.electrical().is_none());
}

#[test]
fn magnetorquer_three_arg_constructor_defaults_electrical_none() {
    let mtq = MagnetorquerSpec::new("mtq1", [0.0, 0.0, 1.0], 30.0)
        .expect("frozen 3-arg magnetorquer constructor should keep working");
    mtq.validate()
        .expect("mtq without electrical params validates");
    assert!(mtq.electrical().is_none());
}

#[test]
fn payload_one_arg_constructor_defaults_power_none() {
    let payload = PayloadSpec::new("cam").expect("frozen 1-arg payload constructor");
    payload
        .validate()
        .expect("payload without power_w validates");
    assert!(payload.power_w().is_none());
}

#[test]
fn attitude_subsystem_built_like_existing_fixtures_still_validates() {
    // Mirrors the `full_subsystem` fixture shape in mission/attitude.rs
    // tests (actuator portion): new() specs only, no electrical params.
    let subsystem = AttitudeSubsystem::new(mass_properties())
        .with_reaction_wheels(vec![
            wheel("rw1", [1.0, 0.0, 0.0]),
            wheel("rw2", [0.0, 1.0, 0.0]),
            wheel("rw3", [0.0, 0.0, 1.0]),
        ])
        .expect("reaction wheels should be accepted")
        .with_magnetorquers(vec![magnetorquer("mtq1")])
        .expect("magnetorquer should be accepted");
    subsystem
        .validate()
        .expect("pre-P5 fixture subsystem must keep validating");
    assert!(
        subsystem
            .reaction_wheels()
            .iter()
            .all(|w| w.electrical().is_none())
    );
    assert!(
        subsystem
            .magnetorquers()
            .iter()
            .all(|m| m.electrical().is_none())
    );
}

// ---------------------------------------------------------------------
// (d) with_electrical attachment and validation cascade
// ---------------------------------------------------------------------

#[test]
fn wheel_with_electrical_attaches_and_getter_returns_params() {
    let electrical = WheelElectricalSpec::new(0.8, 1.5).expect("valid params");
    let wheel = wheel("rw1", [1.0, 0.0, 0.0])
        .with_electrical(electrical)
        .expect("with_electrical should revalidate and attach");
    let attached = wheel.electrical().expect("params should be attached");
    assert_eq!(attached.motor_efficiency(), 0.8);
    assert_eq!(attached.idle_power_w(), 1.5);
    // The whole spec (including the attached group) revalidates OK.
    wheel
        .validate()
        .expect("cascade validate passes on valid params");
}

#[test]
fn mtq_with_electrical_attaches_and_getter_returns_params() {
    let electrical = MtqElectricalSpec::new(4.0, 25.0).expect("valid params");
    let mtq = magnetorquer("mtq1")
        .with_electrical(electrical)
        .expect("with_electrical should revalidate and attach");
    let attached = mtq.electrical().expect("params should be attached");
    assert_eq!(attached.moment_constant_a_m2_per_a(), 4.0);
    assert_eq!(attached.resistance_ohm(), 25.0);
    mtq.validate()
        .expect("cascade validate passes on valid params");
}

#[test]
fn invalid_electrical_params_fail_at_construction_before_attachment() {
    // An invalid WheelElectricalSpec / MtqElectricalSpec cannot exist:
    // new() validates, so rejection happens BEFORE any with_electrical
    // attachment (fields are private — no hand-built invalid inner
    // value is possible from outside the module).
    let err =
        WheelElectricalSpec::new(0.0, 1.0).expect_err("zero efficiency rejected at construction");
    assert!(err.to_string().contains("motor_efficiency"), "{err}");

    let err =
        MtqElectricalSpec::new(4.0, 0.0).expect_err("zero resistance rejected at construction");
    assert!(err.to_string().contains("resistance_ohm"), "{err}");
}

// ---------------------------------------------------------------------
// (e) PayloadSpec::with_power_w
// ---------------------------------------------------------------------

#[test]
fn payload_with_power_rejects_bad_values_naming_the_field() {
    for bad in [-1.0e-9, -12.0, f64::NAN, f64::INFINITY] {
        let err = PayloadSpec::new("cam")
            .expect("payload builds")
            .with_power_w(bad)
            .expect_err("negative / non-finite power_w must be rejected");
        assert!(
            err.to_string().contains("payload power_w"),
            "message must name payload power_w for input {bad}: {err}"
        );
    }
}

#[test]
fn payload_with_power_accepts_zero_and_positive_watts() {
    let payload = PayloadSpec::new("cam")
        .expect("payload builds")
        .with_power_w(0.0)
        .expect("a zero-watt payload is valid (zero channel downstream)");
    assert_eq!(payload.power_w(), Some(0.0));

    let payload = PayloadSpec::new("cam")
        .expect("payload builds")
        .with_power_w(42.5)
        .expect("positive power_w is valid");
    assert_eq!(payload.power_w(), Some(42.5));
}

#[test]
fn payload_power_builder_is_order_independent_with_boresight() {
    let power_first = PayloadSpec::new("cam")
        .expect("payload builds")
        .with_power_w(42.5)
        .expect("power first")
        .with_boresight([0.0, 0.0, 1.0])
        .expect("boresight after power");
    let boresight_first = PayloadSpec::new("cam")
        .expect("payload builds")
        .with_boresight([0.0, 0.0, 1.0])
        .expect("boresight first")
        .with_power_w(42.5)
        .expect("power after boresight");
    assert_eq!(power_first, boresight_first);
    assert_eq!(power_first.power_w(), Some(42.5));
    assert_eq!(power_first.boresight_b(), Some([0.0, 0.0, 1.0]));
}

// ---------------------------------------------------------------------
// (f) Clone / PartialEq round-trips
// ---------------------------------------------------------------------

#[test]
fn electrical_spec_clone_partial_eq_round_trips() {
    let wheel_electrical = WheelElectricalSpec::new(0.85, 1.25).expect("valid");
    assert_eq!(wheel_electrical.clone(), wheel_electrical);

    let mtq_electrical = MtqElectricalSpec::new(4.0, 25.0).expect("valid");
    assert_eq!(mtq_electrical.clone(), mtq_electrical);
}

#[test]
fn wheel_with_params_clone_partial_eq_round_trips() {
    let with_params = wheel("rw1", [1.0, 0.0, 0.0])
        .with_electrical(WheelElectricalSpec::new(0.85, 1.25).expect("valid"))
        .expect("attach");
    assert_eq!(with_params.clone(), with_params);

    // A wheel without params compares unequal to the same wheel with
    // params (the optional group participates in PartialEq).
    let without_params = wheel("rw1", [1.0, 0.0, 0.0]);
    assert_ne!(without_params, with_params);
}
