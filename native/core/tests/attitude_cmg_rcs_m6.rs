//! M6 CMG + coupled-RCS public-API integration tests (owned by the
//! m6-truth-cmg-rcs package).
//!
//! This file compiles as a separate crate: only `pub` items of native-core
//! are reachable, so the dynamics-level M6 key tests (CMG momentum
//! conservation, gimbal clamp/stop bit-compares, pure-couple RCS zero net
//! force, off-axis force coupling) live inline next to the `pub(crate)`
//! types they exercise (`dynamics/attitude/rigid_body.rs`,
//! `dynamics/attitude/actuators/`, `adcs/allocation/cmg.rs`). Here the
//! coverage is the PUBLIC surface:
//! - the frozen CMG spec / suite-spec shape,
//! - the M6 layout gate replacement (gimbal_count must match the suite CMG
//!   count — the M3 "pending M6" rejection is gone),
//! - a `PropagationService` smoke run of a coupled mass-carrying layout
//!   with a mixed 3-wheel + 2-CMG suite under a 3-tick ZOH schedule.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km, km/s; rotational SI (rad, rad/s,
//! N*m, N*m*s).

use native_core::{
    dynamics::{
        attitude::{
            ActuatorCommands, ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, ZohCommandSchedule,
        },
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::ManeuverPlan,
        propagation::{
            DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            PropagationRequest, PropagationService,
        },
    },
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    math::numerics::quaternion::{QUAT_IDENTITY, quat_norm},
    mission::{
        attitude::{CmgSpec, MassProperties, ReactionWheelSpec},
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
};

// ---------------------------------------------------------------------------
// Fixtures (mock-SPICE pattern copied from tests/attitude_actuators_m3.rs)
// ---------------------------------------------------------------------------

struct AuditSpice;

impl SpiceBackend for AuditSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let mut identity = [[0.0; 6]; 6];
        for (index, row) in identity.iter_mut().enumerate() {
            row[index] = 1.0;
        }
        Ok(identity)
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Ok([0.0; 6])
    }
}

fn earth_mu_km3_s2() -> f64 {
    BodyRegistry::default_solar_system()
        .get("earth")
        .expect("earth should exist in the default catalog")
        .mu_km3_s2
}

fn spacecraft() -> Spacecraft {
    Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("spacecraft physical properties should build"),
    )
    .expect("spacecraft should build")
}

fn earth_scenario() -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyId::new("earth").expect("earth body id should build")),
        vec![BodyId::new("earth").expect("earth body id should build")],
        Vec::new(),
    )
    .expect("two-body earth scenario should build")
}

/// Two orthogonal single-gimbal CMGs (unit + orthogonal axes by
/// construction).
fn two_cmgs() -> Vec<CmgSpec> {
    vec![
        CmgSpec::new("cmg-1", [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], 5.0, 1.5, None)
            .expect("cmg spec builds"),
        CmgSpec::new("cmg-2", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 5.0, 1.5, None)
            .expect("cmg spec builds"),
    ]
}

/// Mixed suite: 3 orthogonal reaction wheels plus 2 CMGs (no MTQ, no RCS).
fn mixed_suite() -> ActuatorSuiteSpec {
    ActuatorSuiteSpec {
        reaction_wheels: vec![
            ReactionWheelSpec::new("rw-x", [1.0, 0.0, 0.0], 0.2, 1.0, 0.05)
                .expect("wheel spec builds"),
            ReactionWheelSpec::new("rw-y", [0.0, 1.0, 0.0], 0.2, 1.0, 0.05)
                .expect("wheel spec builds"),
            ReactionWheelSpec::new("rw-z", [0.0, 0.0, 1.0], 0.2, 1.0, 0.05)
                .expect("wheel spec builds"),
        ],
        magnetorquers: Vec::new(),
        magnetic_field: None,
        cmgs: two_cmgs(),
        rcs: None,
    }
}

fn mass_properties() -> MassProperties {
    MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 12.0, 0.0], [0.0, 0.0, 14.0]],
        [0.0; 3],
    )
    .expect("SPD inertia builds")
}

fn dop853() -> IntegratorConfig {
    IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 4,
        rtol: 1.0e-10,
        atol: 1.0e-12,
        max_step: 1.0e6,
        min_step: 1.0e-12,
        max_steps: 1_000_000,
    }
}

fn options(t_eval: Vec<f64>) -> PropagationOptions {
    PropagationOptions::new(
        t_eval,
        dop853(),
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("propagation options should build")
}

// ---------------------------------------------------------------------------
// Test 1: frozen CMG spec / suite-spec public surface
// ---------------------------------------------------------------------------

#[test]
fn cmg_spec_surface_is_frozen_for_m6() {
    let cmg = CmgSpec::new("cmg-1", [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], 50.0, 1.5, None)
        .expect("cmg spec builds");
    assert_eq!(cmg.name(), "cmg-1");
    assert_eq!(cmg.gimbal_axis_b(), [0.0, 0.0, 1.0]);
    assert_eq!(cmg.wheel_axis_b_at_zero(), [1.0, 0.0, 0.0]);
    assert_eq!(cmg.rotor_momentum_nms(), 50.0);
    assert_eq!(cmg.max_gimbal_rate_rad_s(), 1.5);
    assert_eq!(cmg.gimbal_limits_rad(), None);

    let suite = ActuatorSuiteSpec {
        reaction_wheels: Vec::new(),
        magnetorquers: Vec::new(),
        magnetic_field: None,
        cmgs: vec![cmg],
        rcs: None,
    };
    suite
        .validate()
        .expect("a CMG-carrying suite spec validates structurally");
    assert_eq!(suite.cmg_count(), 1);
}

// ---------------------------------------------------------------------------
// Test 2: the M3 gimbal gate is replaced by the count-consistency rule
// ---------------------------------------------------------------------------

/// Gimbal states now require an actuator suite with a matching CMG count
/// (the old "pending M6" gate is gone); the mismatch names both counts, and
/// a matching suite validates.
#[test]
fn gimbal_states_require_matching_cmg_suite() {
    let reference_orbit = Some(ReferenceOrbit::Kepler {
        mu_km3_s2: 398600.4418,
        r0_km: [7000.0, 0.0, 0.0],
        v0_km_s: [0.0, (398600.4418_f64 / 7000.0).sqrt(), 0.0],
    });

    // Gimbal states without a suite: the CMG counts (1 vs 0) disagree.
    let spec = RigidBodySpec {
        mass_properties: mass_properties(),
        layout: RigidBodyLayout::new(false, false, 0, 1).expect("layout builds"),
        torques: Vec::new(),
        reference_orbit: reference_orbit.clone(),
        actuators: None,
    };
    let err = spec
        .validate()
        .expect_err("gimbal states without a CMG suite must be rejected");
    assert!(matches!(err, LeibnizError::Validation(_)));
    assert!(
        err.to_string().contains("gimbal_count 1") && err.to_string().contains("CMG count 0"),
        "the rejection must name both counts: {err}"
    );

    // A matching 2-CMG suite makes a 2-gimbal layout valid.
    let spec = RigidBodySpec {
        mass_properties: mass_properties(),
        layout: RigidBodyLayout::new(false, false, 3, 2).expect("layout builds"),
        torques: Vec::new(),
        reference_orbit,
        actuators: Some(mixed_suite()),
    };
    spec.validate()
        .expect("a matching wheel/CMG suite must validate");
}

// ---------------------------------------------------------------------------
// Test 3 (i): PropagationService smoke — coupled mass-carrying layout with
// a mixed wheel + CMG suite under a 3-tick ZOH schedule
// ---------------------------------------------------------------------------

#[test]
fn propagation_service_smoke_coupled_mass_wheels_and_cmgs() {
    let spice = AuditSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);

    // Coupled + mass + 3 wheels + 2 gimbals:
    // [r(3), v(3), m, q(4), omega(3), h(3), delta(2)] => dim 19.
    let layout = RigidBodyLayout::new(true, true, 3, 2).expect("layout builds");
    let dim = layout.dim();
    assert_eq!(dim, 19);

    let rigid_body = RigidBodySpec {
        mass_properties: mass_properties(),
        layout,
        torques: Vec::new(),
        reference_orbit: None,
        actuators: Some(mixed_suite()),
    };

    // 3-tick ZOH schedule: wheel torques and CMG gimbal rates change at
    // t = 0, 10, 20 s (throttle-free, dipole-free suite).
    let tick = |wheels: [f64; 3], gimbals: [f64; 2]| ActuatorCommands {
        wheel_torques_nm: wheels.to_vec(),
        mtq_dipoles_a_m2: Vec::new(),
        cmg_gimbal_rates_rad_s: gimbals.to_vec(),
        rcs_throttles: Vec::new(),
    };
    let schedule = ZohCommandSchedule::new(
        vec![0.0, 10.0, 20.0],
        vec![
            tick([0.02, -0.01, 0.015], [0.05, -0.04]),
            tick([-0.015, 0.02, -0.01], [-0.03, 0.06]),
            tick([0.01, 0.01, -0.02], [0.02, -0.02]),
        ],
    )
    .expect("3-tick schedule builds");

    let circular_speed = (earth_mu_km3_s2() / 7000.0_f64).sqrt();
    let initial_state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        layout,
        Some(([7000.0, 0.0, 0.0], [0.0, circular_speed, 0.0])),
        Some(500.0),
        QUAT_IDENTITY,
        [0.01, -0.02, 0.03],
        vec![0.0; 3],
        vec![0.0; 2],
    )
    .expect("coupled rigid-body state builds");

    let t_eval: Vec<f64> = (0..=6).map(|index| index as f64 * 5.0).collect();
    let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
        earth_scenario(),
        spacecraft(),
        initial_state,
        options(t_eval.clone()),
        ManeuverPlan::default(),
    )
    .expect("request construction defers validation to the service boundary")
    .with_rigid_body(rigid_body)
    .with_attitude_commands(schedule);

    let response = PropagationService::propagate(request, ctx)
        .expect("coupled wheel+CMG rigid-body propagation should succeed");
    let trajectory = &response.trajectory;
    assert_eq!(
        trajectory.times(),
        t_eval.as_slice(),
        "the response must resample onto the requested grid"
    );

    let states = trajectory.states_flat();
    assert_eq!(states.len(), t_eval.len() * dim);
    for (row_index, row) in states.chunks_exact(dim).enumerate() {
        // Every component finite; response trajectory validates.
        assert!(
            row.iter().all(|value| value.is_finite()),
            "row {row_index} must be finite: {row:?}"
        );
        // Quaternion norm within 1e-9 at all output rows (the service
        // renormalizes at ZOH segment handoffs; within-segment drift is
        // bounded by the integrator tolerance).
        let q = [row[7], row[8], row[9], row[10]];
        assert!(
            (quat_norm(q) - 1.0).abs() <= 1e-9,
            "row {row_index}: quaternion norm off unit by {:e}",
            (quat_norm(q) - 1.0).abs()
        );
        // The mass state must remain the untouched 500 kg (no RCS in the
        // suite, so nothing integrates mass flow).
        assert!(
            (row[6] - 500.0).abs() <= 1e-9,
            "row {row_index}: mass {} must stay 500 kg without an RCS",
            row[6]
        );
    }

    // The ZOH gimbal-rate bookkeeping holds through the public stack:
    // rate-limit-free constant rates integrate piecewise-linearly, so
    // delta(30 s) = 10 * (r0 + r1 + r2) per gimbal within the integrator
    // tolerance.
    let final_row = &states[(t_eval.len() - 1) * dim..];
    let expected_gimbals = [10.0 * (0.05 - 0.03 + 0.02), 10.0 * (-0.04 + 0.06 - 0.02)];
    for (j, expected) in expected_gimbals.iter().enumerate() {
        assert!(
            (final_row[17 + j] - expected).abs() <= 1e-9,
            "gimbal {j}: delta(30) = {} differs from the ZOH sum {expected}",
            final_row[17 + j]
        );
    }
    // Wheels bookkeep identically: h(30) = 10 * (u0 + u1 + u2).
    let expected_wheels = [
        10.0 * (0.02 - 0.015 + 0.01),
        10.0 * (-0.01 + 0.02 + 0.01),
        10.0 * (0.015 - 0.01 - 0.02),
    ];
    for (i, expected) in expected_wheels.iter().enumerate() {
        assert!(
            (final_row[14 + i] - expected).abs() <= 1e-9,
            "wheel {i}: h(30) = {} differs from the ZOH sum {expected}",
            final_row[14 + i]
        );
    }
}
