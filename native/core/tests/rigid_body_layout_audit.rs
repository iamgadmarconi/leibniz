//! M1/M3 StateLayout::RigidBody public-API audit integration tests.
//!
//! Locks in the public-API reject/accept seams for the rigid-body layout:
//! the propagation service rejects rigid-body initial states without an
//! attached `RigidBodySpec` (which covers batch propagation transitively,
//! since batch items never attach a spec), M3 coupled rigid-body requests
//! with a ZOH actuator command schedule propagate end to end, trajectory
//! frame conversion stays closed (`supports_frame_conversion() == false`),
//! typed trajectory point queries materialize rigid-body states, and the
//! `SpacecraftState::rigid_body` codec seam stays open for M4.
//!
//! Uses ONLY the public native-core API: this file compiles as a separate
//! crate, so `pub(crate)` items are unreachable by construction.

use native_core::{
    dynamics::{
        attitude::{ActuatorCommands, ActuatorSuiteSpec, RigidBodySpec, ZohCommandSchedule},
        dynamics::context::UnitSystem,
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::ManeuverPlan,
        propagation::{
            DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            PropagationRequest, PropagationService,
        },
        trajectory::{Trajectory, TrajectoryMetadata},
        transfers::{MultiRevBranch, TransferPath, TransferRequest, TransferSpec},
    },
    environment::{
        bodies::BodyRegistry,
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        spice::SpiceBackend,
    },
    math::numerics::quaternion::quat_rotate,
    mission::{
        attitude::{MassProperties, ReactionWheelSpec},
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context, errors::LeibnizResult, rigid_body_layout::RigidBodyLayout,
        state_layout::StateLayout, validation::Validated,
    },
};

const EARTH_MU_KM3_S2: f64 = 398_600.435_507;
const LEO_RADIUS_KM: f64 = 6_778.0;

// ---------------------------------------------------------------------------
// Fixtures (public API only; patterned on native/core/tests/validation.rs)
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
        Ok([
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ])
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

fn spacecraft() -> Spacecraft {
    Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("audit spacecraft properties should build"),
    )
    .expect("audit spacecraft should build")
}

fn earth_two_body_scenario() -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyId::new("earth").expect("earth body id should build")),
        vec![BodyId::new("earth").expect("earth body id should build")],
        Vec::new(),
    )
    .expect("audit two-body scenario should build")
}

fn propagation_options(t_eval: Vec<f64>) -> PropagationOptions {
    PropagationOptions::new(
        t_eval,
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 4,
            rtol: 1.0e-12,
            atol: 1.0e-12,
            max_step: 120.0,
            min_step: 1.0e-12,
            max_steps: 1_000_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("audit propagation options should build")
}

/// Coupled rigid-body layout without mass/wheel/gimbal blocks:
/// [r(3), v(3), q(4), omega(3)] => dim 13.
fn coupled_layout() -> RigidBodyLayout {
    RigidBodyLayout::new(true, false, 0, 0).expect("coupled rigid-body layout should build")
}

fn circular_leo_translational() -> ([f64; 3], [f64; 3]) {
    let circular_speed = (EARTH_MU_KM3_S2 / LEO_RADIUS_KM).sqrt();
    ([LEO_RADIUS_KM, 0.0, 0.0], [0.0, circular_speed, 0.0])
}

fn coupled_rigid_body_state() -> SpacecraftState {
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        coupled_layout(),
        Some(circular_leo_translational()),
        None,
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0e-3],
        Vec::new(),
        Vec::new(),
    )
    .expect("coupled rigid-body spacecraft state should build")
}

/// Attitude change between the two trajectory knots (rad, about +z). Large
/// enough that element-wise quaternion interpolation is visibly non-unit
/// (norm deficit ~ theta^2/16 ~ 2e-4, far beyond the 1e-9 state gate), so
/// typed mid-span queries only succeed if materialization renormalizes.
const KNOT_ROTATION_RAD: f64 = 0.06;

/// Scalar-first quaternion for a rotation about +z.
fn quat_about_z(angle_rad: f64) -> [f64; 4] {
    [(angle_rad / 2.0).cos(), 0.0, 0.0, (angle_rad / 2.0).sin()]
}

/// Two-knot rigid-body trajectory with linearly varying translational
/// components, a 0.06 rad attitude rotation between the knots (representative
/// of real rigid-body output, where element-wise interpolation shrinks the
/// quaternion norm), and linearly varying rates.
fn rigid_body_trajectory() -> Trajectory {
    let layout = coupled_layout();
    let dim = layout.dim();
    assert_eq!(
        dim, 13,
        "coupled no-mass rigid-body layout should be 13-dim"
    );

    let q0 = quat_about_z(0.0);
    let q1 = quat_about_z(KNOT_ROTATION_RAD);
    #[rustfmt::skip]
    let states_flat = vec![
        // t = 0: r, v, q, omega
        7_000.0, 10.0, -20.0, 0.0, 7.5, 0.1,
        q0[0], q0[1], q0[2], q0[3],
        1.0e-3, -2.0e-3, 3.0e-3,
        // t = 60: r, v, q, omega
        6_990.0, 460.0, -14.0, -0.5, 7.48, 0.1,
        q1[0], q1[1], q1[2], q1[3],
        2.0e-3, -1.0e-3, 4.0e-3,
    ];

    Trajectory::new(
        vec![0.0, 60.0],
        states_flat,
        dim,
        Frame::body_j2000("earth"),
        UnitSystem::DimensionalKm,
        TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::RigidBody(layout),
            accepted_steps: 2,
            rejected_steps: 0,
        },
        None,
    )
    .expect("rigid-body trajectory should build")
}

// ---------------------------------------------------------------------------
// Audit tests
// ---------------------------------------------------------------------------

#[test]
fn propagation_service_rejects_rigid_body_initial_state_without_spec() {
    // Rigid-body requests attach their composition spec via the
    // `with_rigid_body` builder AFTER aggregate construction, so the
    // constructor defers validation; the service boundary re-validates and
    // rejects the spec-less rigid-body state.
    let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
        earth_two_body_scenario(),
        spacecraft(),
        coupled_rigid_body_state(),
        propagation_options(vec![0.0, 60.0]),
        ManeuverPlan::default(),
    )
    .expect("rigid-body construction defers request validation to the service boundary");

    let spice = AuditSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let err = match PropagationService::propagate(request, ctx) {
        Ok(_) => panic!("rigid-body initial states without a spec must be rejected"),
        Err(err) => err,
    };

    let message = err.to_string();
    assert!(
        message.contains("rigid-body"),
        "rejection must name the rigid-body layout clearly, got: {message}"
    );
}

/// M3 end-to-end coverage of the full public path: a coupled rigid-body spec
/// with a 1-wheel actuator suite and a two-tick ZOH wheel-torque schedule
/// (equal and opposite pulses) propagates over a two-body scenario and lands
/// on the requested grid with finite states, unit output quaternions, zeroed
/// net wheel momentum, and conserved inertial angular momentum.
#[test]
fn public_rigid_body_propagation_with_wheel_schedule_round_trips() {
    const INERTIA_DIAG: [f64; 3] = [120.0, 100.0, 80.0];
    const WHEEL_AXIS: [f64; 3] = [0.0, 0.0, 1.0];
    const WHEEL_ROTOR_INERTIA_KG_M2: f64 = 0.05;
    const OMEGA0_RAD_S: [f64; 3] = [1.0e-3, -2.0e-3, 3.0e-3];

    let layout =
        RigidBodyLayout::new(true, false, 1, 0).expect("coupled 1-wheel layout should build");
    let mass_properties = MassProperties::new(
        [
            [INERTIA_DIAG[0], 0.0, 0.0],
            [0.0, INERTIA_DIAG[1], 0.0],
            [0.0, 0.0, INERTIA_DIAG[2]],
        ],
        [0.0; 3],
    )
    .expect("SPD inertia should build");
    let spec = RigidBodySpec {
        mass_properties,
        layout,
        torques: Vec::new(),
        reference_orbit: None,
        actuators: Some(ActuatorSuiteSpec {
            reaction_wheels: vec![
                ReactionWheelSpec::new("rw-z", WHEEL_AXIS, 0.2, 5.0, WHEEL_ROTOR_INERTIA_KG_M2)
                    .expect("wheel spec should build"),
            ],
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: Vec::new(),
        }),
    };
    let wheel_command = |torque_nm: f64| ActuatorCommands {
        wheel_torques_nm: vec![torque_nm],
        mtq_dipoles_a_m2: Vec::new(),
        rcs_throttles: Vec::new(),
        cmg_gimbal_rates_rad_s: Vec::new(),
    };
    let schedule = ZohCommandSchedule::new(
        vec![0.0, 60.0],
        vec![wheel_command(0.05), wheel_command(-0.05)],
    )
    .expect("schedule should build");

    let (position, velocity) = circular_leo_translational();
    let initial_state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        layout,
        Some((position, velocity)),
        None,
        [1.0, 0.0, 0.0, 0.0],
        OMEGA0_RAD_S,
        vec![0.0],
        Vec::new(),
    )
    .expect("coupled 1-wheel rigid-body state should build");

    // RK45 rather than DOP853, deliberately, for integrator-diversity
    // coverage of the ZOH path: the service's per-segment command hold
    // (documented on `ZohCommandSchedule`) resolves each segment's command
    // once at the segment start, so the closed-form momentum cancellation
    // below is exact for any integrator (final stages evaluated at the
    // segment's right endpoint can no longer see the NEXT command).
    let t_eval: Vec<f64> = (0..=6).map(|i| 20.0 * f64::from(i)).collect();
    let options = PropagationOptions::new(
        t_eval.clone(),
        IntegratorConfig {
            method: IntegratorMethod::Rk45,
            order: 4,
            rtol: 1.0e-12,
            atol: 1.0e-12,
            max_step: 120.0,
            min_step: 1.0e-12,
            max_steps: 1_000_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("audit rigid-body propagation options should build");
    let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
        earth_two_body_scenario(),
        spacecraft(),
        initial_state,
        options,
        ManeuverPlan::default(),
    )
    .expect("rigid-body construction defers request validation to the service boundary")
    .with_rigid_body(spec)
    .with_attitude_commands(schedule);

    let spice = AuditSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let response = PropagationService::propagate(request, ctx)
        .expect("public rigid-body ZOH propagation should succeed");
    let trajectory = &response.trajectory;

    // The response lands exactly on the requested grid.
    assert_eq!(trajectory.times(), t_eval.as_slice());
    let dim = layout.dim();
    assert_eq!(trajectory.dim(), dim);
    assert_eq!(trajectory.states_flat().len(), t_eval.len() * dim);
    assert!(
        trajectory
            .states_flat()
            .iter()
            .all(|value| value.is_finite()),
        "every output state component must be finite"
    );

    // Per-row invariants: unit quaternions and conserved H_I.
    let quat_offset = layout.quat_offset();
    let omega_offset = layout.omega_offset();
    let wheel_offset = layout.wheel_offset();
    let j_eff = [
        INERTIA_DIAG[0],
        INERTIA_DIAG[1],
        INERTIA_DIAG[2] - WHEEL_ROTOR_INERTIA_KG_M2,
    ];
    let h_inertial = |row: &[f64]| -> [f64; 3] {
        let q = [
            row[quat_offset],
            row[quat_offset + 1],
            row[quat_offset + 2],
            row[quat_offset + 3],
        ];
        let h_body = [
            j_eff[0] * row[omega_offset] + WHEEL_AXIS[0] * row[wheel_offset],
            j_eff[1] * row[omega_offset + 1] + WHEEL_AXIS[1] * row[wheel_offset],
            j_eff[2] * row[omega_offset + 2] + WHEEL_AXIS[2] * row[wheel_offset],
        ];
        quat_rotate(q, h_body)
    };
    let first_row = &trajectory.states_flat()[..dim];
    let h0 = h_inertial(first_row);
    let h0_norm = (h0[0].powi(2) + h0[1].powi(2) + h0[2].powi(2)).sqrt();
    assert!(h0_norm > 0.0, "the fixture must start with nonzero H_I");
    for sample in 0..t_eval.len() {
        let row = &trajectory.states_flat()[sample * dim..(sample + 1) * dim];
        let quat_norm = (row[quat_offset].powi(2)
            + row[quat_offset + 1].powi(2)
            + row[quat_offset + 2].powi(2)
            + row[quat_offset + 3].powi(2))
        .sqrt();
        assert!(
            (quat_norm - 1.0).abs() <= 1.0e-9,
            "output quaternion at sample {sample} has norm {quat_norm}, expected unit within 1e-9"
        );
        let h = h_inertial(row);
        let drift = ((h[0] - h0[0]).powi(2) + (h[1] - h0[1]).powi(2) + (h[2] - h0[2]).powi(2))
            .sqrt()
            / h0_norm;
        assert!(
            drift <= 1.0e-10,
            "H_I relative drift {drift:.3e} at sample {sample} exceeds 1e-10"
        );
    }

    // Equal and opposite 60 s pulses at +/- 0.05 N*m return the wheel
    // momentum to zero.
    let final_row = &trajectory.states_flat()[(t_eval.len() - 1) * dim..t_eval.len() * dim];
    let final_wheel_momentum = final_row[wheel_offset];
    assert!(
        final_wheel_momentum.abs() <= 1.0e-9,
        "final wheel momentum {final_wheel_momentum} must cancel to zero within 1e-9"
    );
}

#[test]
fn trajectory_state_at_materializes_rigid_body_states() {
    let trajectory = rigid_body_trajectory();
    let layout = coupled_layout();

    let mid = trajectory
        .state_at(30.0)
        .expect("mid-span rigid-body state query with rotating attitude should succeed");

    assert_eq!(mid.state_layout(), StateLayout::RigidBody(layout));
    let attitude = mid
        .attitude()
        .expect("materialized rigid-body state must carry an attitude quaternion");
    // The interpolated quaternion block must be projected back onto the unit
    // sphere; at the exact midpoint the renormalized linear interpolant
    // coincides with the slerp midpoint (half the knot rotation about +z).
    let attitude_norm = attitude.iter().map(|c| c * c).sum::<f64>().sqrt();
    assert!(
        (attitude_norm - 1.0).abs() <= 1.0e-15,
        "materialized quaternion must be unit-norm, got norm {attitude_norm}"
    );
    let expected_attitude = quat_about_z(KNOT_ROTATION_RAD / 2.0);
    for component in 0..4 {
        let error = (attitude[component] - expected_attitude[component]).abs();
        assert!(
            error <= 1.0e-12,
            "attitude[{component}] error {error:.3e} exceeds 1e-12 against the slerp midpoint"
        );
    }
    assert!(
        mid.angular_rate().is_some(),
        "materialized rigid-body state must carry an angular rate"
    );

    // Linear interpolant of the two knots at t = 30 (no derivative data).
    let expected_position = [
        (7_000.0 + 6_990.0) / 2.0,
        (10.0 + 460.0) / 2.0,
        (-20.0 + -14.0) / 2.0,
    ];
    let expected_velocity = [(0.0 + -0.5) / 2.0, (7.5 + 7.48) / 2.0, (0.1 + 0.1) / 2.0];
    let (position, velocity) = mid
        .translational_components()
        .expect("coupled rigid-body states expose translational components");
    for axis in 0..3 {
        let position_error = (position[axis] - expected_position[axis]).abs();
        assert!(
            position_error <= 1.0e-12,
            "position axis {axis} interpolation error {position_error:.3e} exceeds 1e-12 km"
        );
        let velocity_error = (velocity[axis] - expected_velocity[axis]).abs();
        assert!(
            velocity_error <= 1.0e-12,
            "velocity axis {axis} interpolation error {velocity_error:.3e} exceeds 1e-12 km/s"
        );
    }
}

#[test]
fn trajectory_frame_conversion_rejects_rigid_body_layout() {
    let spice = AuditSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let trajectory = rigid_body_trajectory();

    assert!(
        !trajectory.metadata().supports_frame_conversion(),
        "RigidBody layouts must not advertise frame conversion in M1"
    );

    let ecliptic = Frame::new(
        FrameOrigin::CentralBody("earth".into()),
        FrameAxes::Inertial(InertialAxes::EclipJ2000),
    );

    let transform_err = trajectory
        .transform_frame(&ecliptic, &ctx, None)
        .expect_err("transform_frame must reject rigid-body layouts");
    assert!(
        transform_err.to_string().contains("RigidBody"),
        "transform_frame rejection should name the layout, got: {transform_err}"
    );

    let target_err = trajectory
        .to_target_frame(&ecliptic, None, &ctx, None)
        .expect_err("to_target_frame must reject rigid-body layouts");
    assert!(
        target_err.to_string().contains("RigidBody"),
        "to_target_frame rejection should name the layout, got: {target_err}"
    );
}

#[test]
fn transfer_requests_reject_rigid_body_trajectories() {
    // The rigid-body trajectory carries epoch_et, dimensional km units, and an
    // inertial frame, so the only failing guard is the typed-layout audit arm.
    let spec = TransferSpec::lambert_trajectory_lookup(
        rigid_body_trajectory(),
        rigid_body_trajectory(),
        0.0,
        60.0,
        EARTH_MU_KM3_S2,
        0,
        true,
        TransferPath::ShortWay,
        MultiRevBranch::Right,
    );
    let err = match TransferRequest::from_spec(spec) {
        Ok(_) => panic!("rigid-body trajectories must be rejected by transfer validation"),
        Err(err) => err,
    };
    assert!(
        err.to_string().contains("rigid-body"),
        "transfer rejection must name the rigid-body layout clearly, got: {err}"
    );
}

#[test]
fn rigid_body_state_vector_dimension_mismatches_reject() {
    let layout = coupled_layout();
    let (position, velocity) = circular_leo_translational();

    // Wrong-length vector: 12 elements against a 13-dim layout.
    let mut short_vector = Vec::with_capacity(12);
    short_vector.extend_from_slice(&position);
    short_vector.extend_from_slice(&velocity);
    short_vector.extend_from_slice(&[1.0, 0.0, 0.0]); // truncated quaternion
    short_vector.extend_from_slice(&[0.0, 0.0, 1.0e-3]);
    assert_eq!(short_vector.len(), 12);
    let err = SpacecraftState::from_state_vector(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        StateLayout::RigidBody(layout),
        short_vector,
    )
    .expect_err("wrong-length rigid-body state vectors must be rejected");
    assert!(
        err.to_string().contains("length"),
        "dimension rejection should mention the length mismatch, got: {err}"
    );

    // Correct length, but the quaternion norm is off by 1e-3 (far outside the
    // 1e-9 unit-norm construction tolerance).
    let scale = 1.0 + 1.0e-3;
    let mut skewed_vector = Vec::with_capacity(13);
    skewed_vector.extend_from_slice(&position);
    skewed_vector.extend_from_slice(&velocity);
    skewed_vector.extend_from_slice(&[scale, 0.0, 0.0, 0.0]);
    skewed_vector.extend_from_slice(&[0.0, 0.0, 1.0e-3]);
    assert_eq!(skewed_vector.len(), 13);
    let err = SpacecraftState::from_state_vector(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        StateLayout::RigidBody(layout),
        skewed_vector,
    )
    .expect_err("non-unit rigid-body quaternions must be rejected at the state boundary");
    assert!(
        err.to_string().contains("unit-norm"),
        "quaternion rejection should mention the unit-norm requirement, got: {err}"
    );
}

#[test]
fn spacecraft_state_rigid_body_roundtrip_is_public_api() {
    // Full-featured layout: coupled translational + mass + 2 wheels =>
    // [r(3), v(3), m, q(4), omega(3), h(2)] = 16 elements. Smoke test that the
    // public construction/codec seam stays open for M3/M4 actuator states.
    let layout =
        RigidBodyLayout::new(true, true, 2, 0).expect("coupled+mass+wheels layout should build");
    let (position, velocity) = circular_leo_translational();
    let half = 0.5_f64;
    let state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        layout,
        Some((position, velocity)),
        Some(450.0),
        [half, half, half, half],
        [1.0e-3, -2.0e-3, 3.0e-3],
        vec![0.25, -0.125],
        Vec::new(),
    )
    .expect("public rigid-body construction should succeed");
    assert_eq!(state.state_layout(), StateLayout::RigidBody(layout));

    let encoded = state.to_state_vector();
    assert_eq!(encoded.len(), layout.dim());

    let decoded = SpacecraftState::from_state_vector(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        StateLayout::RigidBody(layout),
        encoded.clone(),
    )
    .expect("rigid-body state vector should decode through the public API");

    // Bit-exact roundtrip: every field and the re-encoded vector.
    assert_eq!(decoded.state_layout(), state.state_layout());
    let (decoded_position, decoded_velocity) = decoded
        .translational_components()
        .expect("decoded coupled rigid-body state exposes translational components");
    assert_eq!(decoded_position, position);
    assert_eq!(decoded_velocity, velocity);
    assert_eq!(decoded.mass_kg(), state.mass_kg());
    assert_eq!(decoded.attitude(), state.attitude());
    assert_eq!(decoded.angular_rate(), state.angular_rate());
    assert_eq!(decoded.additional_state(), state.additional_state());
    assert_eq!(decoded.to_state_vector(), encoded);
}
