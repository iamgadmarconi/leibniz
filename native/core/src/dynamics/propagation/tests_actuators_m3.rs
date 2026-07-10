//! M3 actuator + ZOH propagation internal-runtime regression tests.
//!
//! OWNER: m3-validation-docs. Scalar propagation is now an implementation
//! detail of the unified simulation boundary, so this regression lives beside
//! that runtime rather than advertising a second public execution path.
//!
//! FROZEN conventions under test: scalar-first Hamilton quaternion
//! [qw, qx, qy, qz], body-to-inertial (v_I = C_BI(q) v_B), single home
//! `math/numerics/quaternion.rs`; SI rotational units (wheel torques N*m,
//! wheel momenta N*m*s, dipoles A*m^2, magnetic field tesla, throttles
//! dimensionless in [0, 1]); right-continuous ZOH (command k held on
//! [tick_k, tick_{k+1}), None before the first tick, last command held
//! indefinitely).
//!
//! Cross-stack validation: an open-loop B-dot detumble driven as a chain of
//! 600 single-tick `PropagationService` calls must be reproducible as ONE
//! 600-tick `ZohCommandSchedule` replay, the replay must be bit-identical
//! across runs (plan invariant: bit-identical replays; M3 uses no RNG), and
//! the public `ZohCommandSchedule` lookup semantics are locked exactly.

use crate::{
    dynamics::{
        attitude::{
            ActuatorCommandSource, ActuatorCommands, ActuatorSuiteSpec, RigidBodySpec,
            ZohCommandSchedule,
        },
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::ManeuverPlan,
        propagation::{
            DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            PropagationRequest, PropagationService,
        },
    },
    environment::{
        bodies::BodyRegistry,
        magnetics::{DipoleFieldModel, MagneticFieldConfig, MagneticFieldModel},
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    math::numerics::quaternion::{QUAT_IDENTITY, Quat, quat_normalize, quat_rotate_inv},
    mission::{
        attitude::{MagnetorquerSpec, MassProperties},
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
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
// Fixture constants (plan-frozen B-dot scenario)
// ---------------------------------------------------------------------------

/// Spacecraft TOTAL inertia diagonal (kg*m^2); no wheels, so J_eff = J_total.
const INERTIA_DIAG: [f64; 3] = [8.0, 10.0, 12.0];
/// Initial body rate (rad/s) — the tumble the B-dot law dissipates.
const OMEGA0_RAD_S: [f64; 3] = [0.06, -0.05, 0.04];
/// Near-polar circular LEO radius (km).
const LEO_RADIUS_KM: f64 = 6_871.0;
/// Orbit inclination (deg): velocity along [0, cos 87°, sin 87°].
const INCLINATION_DEG: f64 = 87.0;
/// Control tick (s) and tick count: 600 ticks x 10 s = 6000 s span.
const TICK_DT_S: f64 = 10.0;
const TICK_COUNT: usize = 600;
/// B-dot gain (A*m^2 per T/s): m = -k * Bdot_B, per-axis projection.
const BDOT_GAIN: f64 = 2.0e6;
/// Per-magnetorquer dipole limit (A*m^2).
const MTQ_MAX_DIPOLE_A_M2: f64 = 20.0;
/// Dipole field model epoch / Greenwich sidereal angle at t = 0.
const FIELD_EPOCH_DECIMAL_YEAR: f64 = 2025.0;
const FIELD_GMST0_RAD: f64 = 0.0;
/// Earth rotation rate used by the dipole field model (rad/s). Duplicated
/// literal of the crate-private `environment::magnetics::OMEGA_EARTH_RAD_S`
/// so the per-tick GMST re-anchoring below matches the model bit-for-bit.
const OMEGA_EARTH_RAD_S: f64 = 7.2921150e-5;

// ---------------------------------------------------------------------------
// Fixtures (public API only; mock-SPICE pattern copied from
// native/core/tests/rigid_body_layout_audit.rs)
// ---------------------------------------------------------------------------

struct AuditSpice;

impl SpiceBackend for AuditSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
    }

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

/// Registry gravitational parameter for Earth (km^3/s^2). Scenario resolution
/// builds the two-body base from the body catalog, so the circular speed must
/// use the same value bit-for-bit (this catalog value plays the plan's
/// nominal mu = 398600.4418 role).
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

/// Two-body Earth scenario anchored at ephemeris epoch `epoch_et` (s).
fn earth_scenario_at(epoch_et: f64) -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(epoch_et),
        Some(BodyRegistryKey::new("earth").expect("earth body id should build")),
        vec![BodyRegistryKey::new("earth").expect("earth body id should build")],
        Vec::new(),
    )
    .expect("two-body earth scenario should build")
}

/// Coupled rigid-body layout without mass/wheel/gimbal blocks:
/// [r(3), v(3), q(4), omega(3)] => dim 13.
fn coupled_layout() -> RigidBodyLayout {
    RigidBodyLayout::new(true, false, 0, 0).expect("coupled rigid-body layout should build")
}

/// 3 orthogonal magnetorquers on x/y/z plus the shared dipole field model
/// (no wheels, no RCS).
///
/// `gmst0_rad` anchors the internal field at the REQUEST's epoch: the input
/// time-axis normalization (FROZEN rule, `dynamics/propagation/time_axis.rs`)
/// rebases an absolute-axis request onto epoch-relative integration time, so
/// a chain pass that re-anchors the scenario epoch at `t_k` must also
/// re-anchor the field's Earth orientation to GMST(`t_k`) for its internal
/// field to keep tracking the global model.
fn mtq_suite(gmst0_rad: f64) -> ActuatorSuiteSpec {
    ActuatorSuiteSpec {
        reaction_wheels: Vec::new(),
        magnetorquers: vec![
            MagnetorquerSpec::new("mtq-x", [1.0, 0.0, 0.0], MTQ_MAX_DIPOLE_A_M2)
                .expect("mtq spec should build"),
            MagnetorquerSpec::new("mtq-y", [0.0, 1.0, 0.0], MTQ_MAX_DIPOLE_A_M2)
                .expect("mtq spec should build"),
            MagnetorquerSpec::new("mtq-z", [0.0, 0.0, 1.0], MTQ_MAX_DIPOLE_A_M2)
                .expect("mtq spec should build"),
        ],
        magnetic_field: Some(MagneticFieldConfig::Dipole {
            epoch_decimal_year: FIELD_EPOCH_DECIMAL_YEAR,
            gmst0_rad,
        }),
        rcs: None,
        cmgs: Vec::new(),
    }
}

fn rigid_body_spec(gmst0_rad: f64) -> RigidBodySpec {
    RigidBodySpec {
        mass_properties: MassProperties::new(
            [
                [INERTIA_DIAG[0], 0.0, 0.0],
                [0.0, INERTIA_DIAG[1], 0.0],
                [0.0, 0.0, INERTIA_DIAG[2]],
            ],
            [0.0; 3],
        )
        .expect("SPD inertia should build"),
        layout: coupled_layout(),
        torques: Vec::new(),
        reference_orbit: None,
        actuators: Some(mtq_suite(gmst0_rad)),
    }
}

/// Plan-frozen integrator: DOP853 rtol 1e-10 atol 1e-12 (deliberately tight
/// so the chain-vs-replay comparison is dominated by the ZOH semantics, not
/// integration error).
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

/// Near-polar circular LEO initial translational state (km, km/s).
fn initial_translational() -> ([f64; 3], [f64; 3]) {
    let circular_speed = (earth_mu_km3_s2() / LEO_RADIUS_KM).sqrt();
    let inclination_rad = INCLINATION_DEG.to_radians();
    (
        [LEO_RADIUS_KM, 0.0, 0.0],
        [
            0.0,
            circular_speed * inclination_rad.cos(),
            circular_speed * inclination_rad.sin(),
        ],
    )
}

/// Coupled rigid-body `SpacecraftState` at epoch `t` (renormalized `q`
/// required: the constructor rejects quaternion norms off unit by > 1e-9).
fn rigid_body_state(
    t: f64,
    position_km: [f64; 3],
    velocity_km_s: [f64; 3],
    q_bi: Quat,
    omega_rad_s: [f64; 3],
) -> SpacecraftState {
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(t),
        FrameSpec::physical("J2000"),
        coupled_layout(),
        Some((position_km, velocity_km_s)),
        None,
        q_bi,
        omega_rad_s,
        Vec::new(),
        Vec::new(),
    )
    .expect("coupled rigid-body state should build")
}

/// MTQ-only command set (frozen shared `ActuatorCommands` struct).
fn mtq_command(dipoles_a_m2: [f64; 3]) -> ActuatorCommands {
    ActuatorCommands {
        wheel_torques_nm: Vec::new(),
        mtq_dipoles_a_m2: dipoles_a_m2.to_vec(),
        rcs_throttles: Vec::new(),
        cmg_gimbal_rates_rad_s: Vec::new(),
    }
}

/// Build a rigid-body propagation request (spec + optional ZOH schedule).
fn rigid_body_request(
    epoch_et: f64,
    initial_state: SpacecraftState,
    t_eval: Vec<f64>,
    schedule: ZohCommandSchedule,
) -> PropagationRequest {
    // The internal dipole field is anchored at the request's epoch (see
    // `mtq_suite`): GMST(epoch) = gmst0 + omega_earth * epoch.
    let gmst_at_epoch_rad = FIELD_GMST0_RAD + OMEGA_EARTH_RAD_S * epoch_et;
    PropagationRequest::from_scenario_spec_with_spacecraft_state(
        earth_scenario_at(epoch_et),
        spacecraft(),
        initial_state,
        options(t_eval),
        ManeuverPlan::default(),
    )
    .expect("rigid-body construction defers request validation to the service boundary")
    .with_rigid_body(rigid_body_spec(gmst_at_epoch_rad))
    .with_attitude_commands(schedule)
}

/// Rotational kinetic energy 0.5 * omega . (J omega) for the diagonal total
/// inertia (J, no wheels, so J_eff = J_total).
fn rotational_kinetic_energy(omega_rad_s: [f64; 3]) -> f64 {
    0.5 * (INERTIA_DIAG[0] * omega_rad_s[0] * omega_rad_s[0]
        + INERTIA_DIAG[1] * omega_rad_s[1] * omega_rad_s[1]
        + INERTIA_DIAG[2] * omega_rad_s[2] * omega_rad_s[2])
}

/// One per-tick propagation of `[t_k, t_k + dt]` under `schedule`; returns
/// the raw final trajectory row (dim components).
fn propagate_tick(
    ctx: Context<'_>,
    t_k: f64,
    position_km: [f64; 3],
    velocity_km_s: [f64; 3],
    q_bi: Quat,
    omega_rad_s: [f64; 3],
    schedule: ZohCommandSchedule,
) -> Vec<f64> {
    let dim = coupled_layout().dim();
    let request = rigid_body_request(
        t_k,
        rigid_body_state(t_k, position_km, velocity_km_s, q_bi, omega_rad_s),
        vec![0.0, TICK_DT_S],
        schedule,
    );
    let response = PropagationService::propagate(request, ctx)
        .expect("per-tick rigid-body propagation should succeed");
    let trajectory = &response.trajectory;
    // FROZEN time-axis convention: the request is authored epoch-RELATIVE
    // (t_eval `[0, dt]`, the recommended single-axis form — an absolute grid
    // starting at a mid-span epoch like t_k = 10 s makes payload ticks
    // ambiguous and is rejected at the request boundary), with
    // `metadata.epoch_et` carrying the absolute anchor from the scenario
    // epoch (absolute et = epoch_et + times).
    assert_eq!(
        trajectory.times(),
        &[0.0, TICK_DT_S],
        "each tick must land exactly on its epoch-relative two-point grid"
    );
    assert_eq!(
        trajectory.metadata().epoch_et,
        Some(t_k),
        "the tick's absolute anchor must ride the metadata epoch"
    );
    trajectory.states_flat()[(trajectory.times().len() - 1) * dim..].to_vec()
}

// ---------------------------------------------------------------------------
// Test 1: chained per-tick B-dot vs one-schedule replay + determinism
// ---------------------------------------------------------------------------

/// Closed-loop-style open-loop B-dot detumble as a service-level cross-check:
///
/// 1. CHAIN: 600 single-tick `PropagationService` calls, each re-anchoring
///    the scenario epoch, the rigid-body initial state, AND the internal
///    dipole-field GMST at `t_k` (each tick request is authored on the
///    epoch-RELATIVE axis — grid `[0, dt]`, schedule tick 0 — with the
///    absolute anchor riding the scenario epoch, so the field anchor must
///    advance with the epoch),
///    computing the B-dot dipole command from the public dipole field model
///    (`m_j = -k * ((B_B(t_k) - B_B(t_{k-1})) / dt) . axis_j`, first tick
///    zero) and holding it through the tick via a single-tick
///    `ZohCommandSchedule`. The quaternion handoff is renormalized between
///    ticks exactly like the service's segment handoff.
/// 2. ENERGY: the rotational kinetic energy after 6000 s must drop to at
///    most 0.5 of the initial value (open-loop B-dot rotational-energy
///    decrease at the service level).
/// 3. REPLAY: ONE request carrying the full 600-tick schedule reproduces the
///    per-tick chain's final state within 1e-8 per component (position km,
///    velocity km/s, quaternion, omega) — the service's ZOH tick
///    segmentation plus handoff renormalization is exactly the per-tick
///    chain semantics.
///
///    ZOH boundary-semantics note: the service resolves each segment's
///    command ONCE at the segment start and holds it over the CLOSED
///    segment (the per-segment hold on `ZohCommandSchedule`), so the
///    replay's segment ending at tick `t_{k+1}` integrates entirely under
///    command `k` — exact ZOH, identical to a single-tick per-tick chain.
///    The second chain below re-runs the SAME recorded commands with
///    two-tick sub-schedules `[t_k, t_{k+1}] -> [cmd_k, cmd_{k+1}]`
///    (single-tick for the last tick); under the per-segment hold it is
///    command-identical to the pass-1 chain and locks the replay's
///    boundary semantics from the public API.
/// 4. DETERMINISM: two replay runs are bit-identical via `f64::to_bits`
///    on the trajectory `states_flat` (plan invariant; M3 uses no RNG).
#[test]
fn service_bdot_replay_matches_per_tick_chain_and_is_deterministic() {
    const REPLAY_CHAIN_TOLERANCE: f64 = 1.0e-8;
    let spice = AuditSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let layout = coupled_layout();
    let dim = layout.dim();
    assert_eq!(
        dim, 13,
        "coupled no-mass no-wheel rigid-body layout is 13-dim"
    );

    // The SAME public dipole model the actuator suite evaluates internally
    // (single home: environment/magnetics).
    let field = DipoleFieldModel::new(FIELD_EPOCH_DECIMAL_YEAR, FIELD_GMST0_RAD)
        .expect("dipole field model should build");

    let (r0_km, v0_km_s) = initial_translational();
    let initial_energy = rotational_kinetic_energy(OMEGA0_RAD_S);
    assert!(initial_energy > 0.0, "the fixture must start tumbling");

    // -- CHAIN pass 1: 600 command-generating per-tick service calls ------
    let mut position_km = r0_km;
    let mut velocity_km_s = v0_km_s;
    let mut q_bi: Quat = QUAT_IDENTITY;
    let mut omega_rad_s = OMEGA0_RAD_S;
    let mut previous_b_b_t: Option<[f64; 3]> = None;
    let mut tick_times_s = Vec::with_capacity(TICK_COUNT);
    let mut recorded_commands = Vec::with_capacity(TICK_COUNT);

    for tick in 0..TICK_COUNT {
        let t_k = TICK_DT_S * tick as f64;

        // B-dot command from the public field model + frozen quat helpers:
        // B_B = C_BI(q)^T B_I; m = -k * (B_B(t_k) - B_B(t_{k-1})) / dt,
        // projected on the orthogonal x/y/z magnetorquer axes (identity
        // projection); the first tick commands zero dipole.
        let b_b_t = quat_rotate_inv(
            q_bi,
            field
                .b_field_i_t(t_k, position_km)
                .expect("valid magnetic-field evaluation"),
        );
        let dipoles_a_m2 = match previous_b_b_t {
            None => [0.0; 3],
            Some(previous) => [
                -BDOT_GAIN * (b_b_t[0] - previous[0]) / TICK_DT_S,
                -BDOT_GAIN * (b_b_t[1] - previous[1]) / TICK_DT_S,
                -BDOT_GAIN * (b_b_t[2] - previous[2]) / TICK_DT_S,
            ],
        };
        previous_b_b_t = Some(b_b_t);
        let command = mtq_command(dipoles_a_m2);
        tick_times_s.push(t_k);
        recorded_commands.push(command.clone());

        // Epoch-relative authoring: the tick request's clock starts at its
        // own scenario epoch t_k, so the single hold segment begins at 0.
        let schedule = ZohCommandSchedule::new(vec![0.0], vec![command])
            .expect("single-tick schedule should build");
        let row = propagate_tick(
            ctx.clone(),
            t_k,
            position_km,
            velocity_km_s,
            q_bi,
            omega_rad_s,
            schedule,
        );
        position_km = [row[0], row[1], row[2]];
        velocity_km_s = [row[3], row[4], row[5]];
        // Renormalize before re-entering SpacecraftState::rigid_body (unit
        // norm within 1e-9 required) — the same quat_normalize the service
        // applies at ZOH segment handoffs.
        q_bi = quat_normalize([row[6], row[7], row[8], row[9]])
            .expect("chain handoff quaternion should be non-degenerate");
        omega_rad_s = [row[10], row[11], row[12]];
    }

    // -- (a) Rotational-energy decrease ----------------------------------
    let final_energy = rotational_kinetic_energy(omega_rad_s);
    assert!(
        final_energy <= 0.5 * initial_energy,
        "B-dot must dissipate rotational energy: final {final_energy:.6e} J vs \
         initial {initial_energy:.6e} J (required factor <= 0.5, got {:.3})",
        final_energy / initial_energy
    );

    // -- CHAIN pass 2: boundary-consistent per-tick reference chain -------
    // The SAME recorded commands, re-chained with per-tick two-tick
    // sub-schedules; under the service's per-segment command hold each
    // sub-schedule holds cmd_k over its closed tick exactly like the
    // replay's segment k (see the doc comment).
    let mut position_km = r0_km;
    let mut velocity_km_s = v0_km_s;
    let mut q_bi: Quat = QUAT_IDENTITY;
    let mut omega_rad_s = OMEGA0_RAD_S;
    let mut chain_final_row = vec![0.0; dim];
    for tick in 0..TICK_COUNT {
        let t_k = TICK_DT_S * tick as f64;
        // Epoch-relative authoring (each tick request's clock starts at its
        // own scenario epoch t_k): segment boundaries at 0 and TICK_DT_S.
        let schedule = if tick + 1 < TICK_COUNT {
            ZohCommandSchedule::new(
                vec![0.0, TICK_DT_S],
                vec![
                    recorded_commands[tick].clone(),
                    recorded_commands[tick + 1].clone(),
                ],
            )
            .expect("two-tick sub-schedule should build")
        } else {
            // Final tick: the last command is held indefinitely in both the
            // per-tick chain and the full-schedule replay.
            ZohCommandSchedule::new(vec![0.0], vec![recorded_commands[tick].clone()])
                .expect("single-tick schedule should build")
        };
        let row = propagate_tick(
            ctx.clone(),
            t_k,
            position_km,
            velocity_km_s,
            q_bi,
            omega_rad_s,
            schedule,
        );
        chain_final_row.copy_from_slice(&row);
        position_km = [row[0], row[1], row[2]];
        velocity_km_s = [row[3], row[4], row[5]];
        q_bi = quat_normalize([row[6], row[7], row[8], row[9]])
            .expect("reference-chain handoff quaternion should be non-degenerate");
        omega_rad_s = [row[10], row[11], row[12]];
    }
    // The reference chain must satisfy the same detumble criterion (under
    // the per-segment hold it evaluates the same command as pass 1 at
    // every integrator stage, so it cannot undo the factor-2 decrease).
    let reference_energy = rotational_kinetic_energy(omega_rad_s);
    assert!(
        reference_energy <= 0.5 * initial_energy,
        "the boundary-consistent reference chain must also detumble \
         (factor {:.3})",
        reference_energy / initial_energy
    );

    // -- (b) One-schedule open-loop replay -------------------------------
    let full_schedule = ZohCommandSchedule::new(tick_times_s, recorded_commands)
        .expect("full 600-tick schedule should build");
    let span_s = TICK_DT_S * TICK_COUNT as f64;
    let replay_t_eval: Vec<f64> = (0..=60).map(|index| index as f64 * span_s / 60.0).collect();
    let replay_request = || {
        rigid_body_request(
            0.0,
            rigid_body_state(0.0, r0_km, v0_km_s, QUAT_IDENTITY, OMEGA0_RAD_S),
            replay_t_eval.clone(),
            full_schedule.clone(),
        )
    };
    let replay = PropagationService::propagate(replay_request(), ctx.clone())
        .expect("full-schedule replay propagation should succeed");
    let trajectory = &replay.trajectory;
    assert_eq!(
        trajectory.times(),
        replay_t_eval.as_slice(),
        "the replay must resample onto the requested grid"
    );
    let replay_final_row = &trajectory.states_flat()[(replay_t_eval.len() - 1) * dim..];
    const COMPONENT_LABELS: [&str; 13] = [
        "x_km", "y_km", "z_km", "vx_km_s", "vy_km_s", "vz_km_s", "qw", "qx", "qy", "qz", "omega_x",
        "omega_y", "omega_z",
    ];
    for (component, (&replayed, &chained)) in
        replay_final_row.iter().zip(&chain_final_row).enumerate()
    {
        assert!(
            (replayed - chained).abs() <= REPLAY_CHAIN_TOLERANCE,
            "final-state component {} ({}): replay {replayed} vs chain {chained} \
             differ by {:.3e} (tolerance {REPLAY_CHAIN_TOLERANCE:.1e})",
            COMPONENT_LABELS[component],
            component,
            (replayed - chained).abs()
        );
    }

    // -- (c) Bit-identical replay determinism ----------------------------
    let replay_again = PropagationService::propagate(replay_request(), ctx.clone())
        .expect("second replay propagation should succeed");
    assert_eq!(
        replay.trajectory.times(),
        replay_again.trajectory.times(),
        "replay time grids must be identical"
    );
    let first: Vec<u64> = replay
        .trajectory
        .states_flat()
        .iter()
        .map(|value| value.to_bits())
        .collect();
    let second: Vec<u64> = replay_again
        .trajectory
        .states_flat()
        .iter()
        .map(|value| value.to_bits())
        .collect();
    assert_eq!(
        first, second,
        "two identical replays must produce bit-identical states_flat \
         (plan invariant: bit-identical replays; M3 uses no RNG)"
    );
}

// ---------------------------------------------------------------------------
// Test 2: public ZOH lookup contract lock
// ---------------------------------------------------------------------------

/// Public smoke of the frozen truth<->FSW seam. Deliberately duplicates the
/// crate-internal coverage in `commands.rs`: this is the PUBLIC contract
/// lock, exercised through the `pub` surface only.
#[test]
fn zoh_schedule_public_surface_holds_frozen_lookup_semantics() {
    let c0 = mtq_command([1.0, -2.0, 3.0]);
    let c1 = mtq_command([-4.0, 5.0, -6.0]);
    let schedule = ZohCommandSchedule::new(vec![0.0, 10.0], vec![c0.clone(), c1.clone()])
        .expect("two-tick schedule should build");

    // None strictly before the first tick (zero actuation).
    assert_eq!(schedule.commands_at(-1.0e-9), None);
    assert_eq!(schedule.commands_at(-1.0e9), None);
    // Right-continuity at the first tick (inclusive).
    assert_eq!(schedule.commands_at(0.0), Some(&c0));
    // Held up to (but excluding) the next tick.
    assert_eq!(schedule.commands_at(9.999_999_999), Some(&c0));
    // Right-continuity at the interior boundary: exactly 10 sees the NEXT
    // command.
    assert_eq!(schedule.commands_at(10.0), Some(&c1));
    // The last command is held indefinitely (far beyond the last tick).
    assert_eq!(schedule.commands_at(1.0e12), Some(&c1));
    // Discontinuity times are exactly the tick times (segmentation seam).
    assert_eq!(schedule.discontinuity_times(), &[0.0, 10.0]);
    assert_eq!(schedule.tick_times_s(), &[0.0, 10.0]);

    // Construction rejection: non-increasing tick times (equal).
    let equal_times = ZohCommandSchedule::new(
        vec![0.0, 10.0, 10.0],
        vec![c0.clone(), c1.clone(), c0.clone()],
    );
    assert!(
        matches!(equal_times, Err(LeibnizError::Validation(_))),
        "equal tick times must be rejected with a validation error"
    );

    // Construction rejection: non-increasing tick times (decreasing).
    let decreasing_times =
        ZohCommandSchedule::new(vec![0.0, 10.0, 5.0], vec![c0.clone(), c1, c0.clone()]);
    assert!(
        matches!(decreasing_times, Err(LeibnizError::Validation(_))),
        "decreasing tick times must be rejected with a validation error"
    );

    // Construction rejection: ragged device counts across ticks (the second
    // command drops one magnetorquer entry).
    let ragged = ZohCommandSchedule::new(
        vec![0.0, 10.0],
        vec![
            c0,
            ActuatorCommands {
                wheel_torques_nm: Vec::new(),
                mtq_dipoles_a_m2: vec![1.0, 2.0],
                rcs_throttles: Vec::new(),
                cmg_gimbal_rates_rad_s: Vec::new(),
            },
        ],
    );
    let err = ragged.expect_err("ragged device counts must be rejected");
    assert!(
        matches!(err, LeibnizError::Validation(_)),
        "ragged device counts must be a validation error, got {err:?}"
    );
    assert!(
        err.to_string().contains("mtq_dipoles_a_m2"),
        "the rejection must name the ragged field, got: {err}"
    );
}
