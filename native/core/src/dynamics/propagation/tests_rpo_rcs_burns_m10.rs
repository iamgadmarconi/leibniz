//! M10 RCS finite-burn tests (owned by the rpo-rcs-finite-burns package):
//! pseudoinverse exactness, frozen duration-formula bit-exactness,
//! whole-tick decomposition, unreachable-direction rejections, the
//! realized-delta-v truth test through the internal propagation runtime, THE plan key
//! test (attitude error corrupts burn accuracy), and the commanded-delta-v
//! ledger extension.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km, km/s; forces N, masses kg; the
//! ledger counts COMMANDED delta-v; the planner's only km/s-to-m/s
//! conversion is the named point in `plan()` step (f).

use crate::{
    dynamics::{
        attitude::{ActuatorCommands, ActuatorSuiteSpec, RigidBodySpec, ZohCommandSchedule},
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::ManeuverPlan,
        propagation::{
            DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            PropagationRequest, PropagationService,
        },
        rpo::{
            ActiveRcsBurn, BurnExecutor, BurnKind, RcsFiniteBurnPlan, RcsFiniteBurnPlanner,
            RpoBurnModelConfig,
        },
    },
    environment::{
        bodies::{BodyPhysicalData, BodyRegistry, CelestialBody, EphemerisSource},
        spice::SpiceBackend,
    },
    math::numerics::{
        math::{dot3, norm3, normalize3, sub3},
        quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle, quat_rotate},
    },
    mission::{
        attitude::MassProperties,
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{
            FrameSpec, FuelTank, PhysicalProperties, PropulsionSystem, Spacecraft, SpacecraftState,
            ThrusterSpec, TimeTag,
        },
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
};

const MASS_KG: f64 = 500.0;
const DV_KM_S: [f64; 3] = [1.0e-3, 0.0, 0.0];
const CONTROL_DT_S: f64 = 1.0;
const MAX_BURN_TICKS: usize = 1_000;
const DIRECTION_TOL_RAD: f64 = 1.0e-3;

// ---------------------------------------------------------------------------
// Planner fixtures
// ---------------------------------------------------------------------------

fn thruster(name: &str, position_m: [f64; 3], direction: [f64; 3]) -> ThrusterSpec {
    ThrusterSpec::new(name, position_m, direction, 10.0, 220.0).expect("valid thruster")
}

fn propulsion(thrusters: Vec<ThrusterSpec>) -> PropulsionSystem {
    let map = vec![0; thrusters.len()];
    PropulsionSystem::new(
        vec![FuelTank::new("tank", 50.0).expect("tank builds")],
        thrusters,
        map,
    )
    .expect("propulsion builds")
}

/// Six 10 N thrusters with orthogonal +/- axis unit-force directions
/// through the COM (positions at the geometric origin: zero torque
/// columns, pure force set).
fn orthogonal_six() -> PropulsionSystem {
    propulsion(vec![
        thruster("t+x", [0.0; 3], [1.0, 0.0, 0.0]),
        thruster("t-x", [0.0; 3], [-1.0, 0.0, 0.0]),
        thruster("t+y", [0.0; 3], [0.0, 1.0, 0.0]),
        thruster("t-y", [0.0; 3], [0.0, -1.0, 0.0]),
        thruster("t+z", [0.0; 3], [0.0, 0.0, 1.0]),
        thruster("t-z", [0.0; 3], [0.0, 0.0, -1.0]),
    ])
}

/// Truth-test RCS: two parallel +x-force 10 N thrusters symmetric about
/// the COM (their torques cancel exactly), plus a +y and a +z thruster
/// through the COM so the force columns span three axes (the planner's
/// span guard); for a +x burn the extra thrusters stay at zero throttle.
fn truth_rcs() -> PropulsionSystem {
    propulsion(vec![
        thruster("t+x-a", [0.0, 0.5, 0.0], [1.0, 0.0, 0.0]),
        thruster("t+x-b", [0.0, -0.5, 0.0], [1.0, 0.0, 0.0]),
        thruster("t+y", [0.0; 3], [0.0, 1.0, 0.0]),
        thruster("t+z", [0.0; 3], [0.0, 0.0, 1.0]),
    ])
}

fn plan_x_burn(rcs: &PropulsionSystem) -> RcsFiniteBurnPlan {
    RcsFiniteBurnPlanner::new(rcs)
        .expect("planner builds")
        .plan(
            DV_KM_S,
            QUAT_IDENTITY,
            MASS_KG,
            CONTROL_DT_S,
            MAX_BURN_TICKS,
            DIRECTION_TOL_RAD,
        )
        .expect("+x burn plans")
}

// ---------------------------------------------------------------------------
// Test 1: pseudoinverse exactness on a 6-thruster orthogonal set
// ---------------------------------------------------------------------------

#[test]
fn pseudoinverse_allocation_is_exact_on_orthogonal_set() {
    let rcs = orthogonal_six();
    let plan = plan_x_burn(&rcs);

    // Throttle pattern [1, 0, 0, 0, 0, 0] within 1e-12.
    let expected = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    assert_eq!(plan.throttles.len(), 6);
    for (j, (&u, &e)) in plan.throttles.iter().zip(&expected).enumerate() {
        assert!(
            (u - e).abs() <= 1e-12,
            "throttle[{j}] = {u} must match {e} within 1e-12"
        );
    }

    // Achieved force recomputed from the throttles over the known columns
    // is exactly [10, 0, 0] N.
    let columns: [[f64; 3]; 6] = [
        [10.0, 0.0, 0.0],
        [-10.0, 0.0, 0.0],
        [0.0, 10.0, 0.0],
        [0.0, -10.0, 0.0],
        [0.0, 0.0, 10.0],
        [0.0, 0.0, -10.0],
    ];
    let mut f_ach_n = [0.0_f64; 3];
    for (axis, f) in f_ach_n.iter_mut().enumerate() {
        for (column, u) in columns.iter().zip(&plan.throttles) {
            *f += column[axis] * u;
        }
    }
    assert_eq!(f_ach_n, [10.0, 0.0, 0.0], "achieved force exactly 10 N +x");

    // Direction error 0 within 1e-12.
    assert!(
        plan.direction_error_rad.abs() <= 1e-12,
        "direction error {} must be 0 within 1e-12",
        plan.direction_error_rad
    );
    assert_eq!(plan.dv_inertial_km_s, DV_KM_S);
}

// ---------------------------------------------------------------------------
// Test 2: duration formula bit-exactness (frozen operation order)
// ---------------------------------------------------------------------------

#[test]
fn duration_formula_is_bit_exact_against_frozen_expression() {
    let plan = plan_x_burn(&orthogonal_six());

    // The frozen step-(f) operation order: dv_m_s = 1e3 * dv_mag (named
    // km/s-to-m/s conversion), duration = mass * dv_m_s / |f_ach|.
    let dv_mag_km_s = norm3(DV_KM_S);
    let dv_m_s = 1.0e3 * dv_mag_km_s;
    let f_ach_norm_n = norm3([10.0, 0.0, 0.0]);
    let expected_s = MASS_KG * dv_m_s / f_ach_norm_n;
    assert_eq!(
        plan.duration_s.to_bits(),
        expected_s.to_bits(),
        "duration {} must bit-match the frozen expression {} (500 kg * 1 m/s / 10 N = 50 s)",
        plan.duration_s,
        expected_s
    );
    assert_eq!(plan.duration_s, 50.0);
    assert_eq!(plan.dv_mag_km_s.to_bits(), dv_mag_km_s.to_bits());
}

// ---------------------------------------------------------------------------
// Test 3: whole-tick decomposition and the max_burn_ticks cap
// ---------------------------------------------------------------------------

#[test]
fn tick_decomposition_covers_exact_fractional_and_subtick_durations() {
    let planner = RcsFiniteBurnPlanner::new(&orthogonal_six()).expect("planner builds");
    let plan_dv = |dv_x_km_s: f64, max_ticks: usize| {
        planner.plan(
            [dv_x_km_s, 0.0, 0.0],
            QUAT_IDENTITY,
            MASS_KG,
            CONTROL_DT_S,
            max_ticks,
            DIRECTION_TOL_RAD,
        )
    };

    // 1 m/s at 10 N / 500 kg: duration exactly 50.0 s -> 50 whole ticks.
    let exact = plan_dv(1.0e-3, MAX_BURN_TICKS).expect("50 s burn plans");
    assert_eq!(exact.duration_s, 50.0);
    assert_eq!(exact.tick_count, 50);
    assert_eq!(exact.final_tick_scale, 1.0);

    // 1.006 m/s: duration 50.3 s -> 51 ticks, final scale 0.3 within 1e-9.
    let frac = plan_dv(1.006e-3, MAX_BURN_TICKS).expect("50.3 s burn plans");
    assert!(
        (frac.duration_s - 50.3).abs() <= 1e-9,
        "duration {} must be 50.3 within 1e-9",
        frac.duration_s
    );
    assert_eq!(frac.tick_count, 51);
    assert!(
        (frac.final_tick_scale - 0.3).abs() <= 1e-9,
        "final tick scale {} must be 0.3 within 1e-9",
        frac.final_tick_scale
    );

    // 8 mm/s: duration 0.4 s below one tick -> tick_count 1, scale 0.4
    // within 1e-12 (scale = duration / control_dt).
    let subtick = plan_dv(8.0e-6, MAX_BURN_TICKS).expect("0.4 s burn plans");
    assert_eq!(subtick.tick_count, 1);
    assert!(
        (subtick.final_tick_scale - 0.4).abs() <= 1e-12,
        "sub-tick scale {} must be 0.4 within 1e-12",
        subtick.final_tick_scale
    );

    // Cap: a 50-tick burn is rejected at max_burn_ticks 10 with a message
    // naming the duration and the cap.
    let err = plan_dv(1.0e-3, 10).expect_err("50-tick burn must exceed the 10-tick cap");
    assert!(matches!(err, LeibnizError::Validation(_)));
    let msg = err.to_string();
    assert!(
        msg.contains("50") && msg.contains("10"),
        "cap rejection must name the duration and the cap: {msg}"
    );
}

/// A burn whose duration is a sub-epsilon fraction of one control tick
/// (at or below the 1e-12 float-noise threshold, with NO whole tick to
/// absorb it into) keeps the duty-scaled fractional single tick instead
/// of promoting to a full-throttle whole tick: at 100 kg / 10 N / 60 s
/// ticks, a 2e-15 km/s delta-v (just above the null-burn floor) needs
/// 2e-11 s of thrust — realizing a full-throttle 60 s tick would deliver
/// ~6 m/s, twelve orders of magnitude above the command.
#[test]
fn sub_epsilon_duration_keeps_the_duty_scaled_fraction() {
    let planner = RcsFiniteBurnPlanner::new(&orthogonal_six()).expect("planner builds");
    let control_dt_s = 60.0;
    let mass_kg = 100.0;
    let plan = planner
        .plan(
            [2.0e-15, 0.0, 0.0],
            QUAT_IDENTITY,
            mass_kg,
            control_dt_s,
            MAX_BURN_TICKS,
            DIRECTION_TOL_RAD,
        )
        .expect("near-floor-magnitude burn plans");

    // duration = 100 kg * 2e-12 m/s / 10 N = 2e-11 s; frac ~ 3.33e-13.
    let expected_duration_s = mass_kg * 2.0e-12 / 10.0;
    assert!(
        (plan.duration_s - expected_duration_s).abs() <= 1e-6 * expected_duration_s,
        "duration {} must be ~{expected_duration_s} s",
        plan.duration_s,
    );
    assert_eq!(plan.tick_count, 1);
    let expected_scale = plan.duration_s / control_dt_s;
    assert!(
        plan.final_tick_scale > 0.0 && plan.final_tick_scale <= 1e-12,
        "final tick scale {} must stay the sub-epsilon duty fraction \
         (~{expected_scale}), not promote to 1.0",
        plan.final_tick_scale,
    );
    assert!(
        (plan.final_tick_scale - expected_scale).abs() <= 1e-6 * expected_scale,
        "final tick scale {} must equal duration / control_dt = {expected_scale}",
        plan.final_tick_scale,
    );
}

// ---------------------------------------------------------------------------
// Test 4: force-degenerate sets and unreachable directions
// ---------------------------------------------------------------------------

#[test]
fn planar_force_span_rejected_and_one_sided_set_rejects_opposite_direction() {
    // Force span only in the x-y plane: rejected at construction, naming
    // the force span.
    let planar = propulsion(vec![
        thruster("t+x", [0.0; 3], [1.0, 0.0, 0.0]),
        thruster("t-x", [0.0; 3], [-1.0, 0.0, 0.0]),
        thruster("t+y", [0.0; 3], [0.0, 1.0, 0.0]),
    ]);
    let err = RcsFiniteBurnPlanner::new(&planar).expect_err("planar force set rejected");
    assert!(matches!(err, LeibnizError::Validation(_)));
    let msg = err.to_string();
    assert!(
        msg.contains("force") && msg.contains("span"),
        "rejection must name the force span: {msg}"
    );

    // Three one-sided thrusters (+x, +y, +z only): a commanded -x
    // direction clamps every throttle to zero.
    let one_sided = propulsion(vec![
        thruster("t+x", [0.0; 3], [1.0, 0.0, 0.0]),
        thruster("t+y", [0.0; 3], [0.0, 1.0, 0.0]),
        thruster("t+z", [0.0; 3], [0.0, 0.0, 1.0]),
    ]);
    let planner = RcsFiniteBurnPlanner::new(&one_sided).expect("one-sided set spans three axes");
    let err = planner
        .plan(
            [-1.0e-3, 0.0, 0.0],
            QUAT_IDENTITY,
            MASS_KG,
            CONTROL_DT_S,
            MAX_BURN_TICKS,
            DIRECTION_TOL_RAD,
        )
        .expect_err("-x is outside the positive force cone");
    assert!(matches!(err, LeibnizError::Validation(_)));
    assert!(
        err.to_string().contains("unreachable"),
        "rejection must name the unreachable direction: {err}"
    );
}

// ---------------------------------------------------------------------------
// Truth harness (internal propagation runtime, mock-SPICE pattern from
// tests/attitude_cmg_rcs_m6.rs; a tiny-mu central body isolates the burn
// delta-v from gravity)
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

/// Registry with a single tiny-mu central body: gravity contributes about
/// 2e-16 km/s^2 at 7000 km, so the velocity delta over the run isolates
/// the realized burn delta-v to well below the assertion tolerances.
fn tiny_mu_registry() -> BodyRegistry {
    let mut registry = BodyRegistry::new();
    registry
        .register(
            CelestialBody {
                key: BodyRegistryKey::from_static("testbody"),
                name: "Testbody".to_string(),
                naif_id: 9_999_999,
                mu_km3_s2: 1.0e-8,
                radius_km: 1.0,
                physical: BodyPhysicalData::default(),
                ephemeris: EphemerisSource::Spice,
            },
            crate::environment::bodies::RegistrationPolicy::RejectExisting,
        )
        .expect("tiny-mu test body should register");
    registry
}

fn scenario() -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("testbody").expect("body id builds")),
        vec![BodyRegistryKey::new("testbody").expect("body id builds")],
        Vec::new(),
    )
    .expect("two-body scenario builds")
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
    .expect("propagation options build")
}

/// ZOH schedule realizing the plan's tick pattern through
/// [`ActiveRcsBurn`]: full throttles on every tick, the duty-scaled
/// throttles on the last, all-zero afterwards.
fn burn_schedule(plan: &RcsFiniteBurnPlan, rcs_count: usize) -> ZohCommandSchedule {
    let mut burn = ActiveRcsBurn::new(plan.clone());
    let mut tick_times = Vec::new();
    let mut commands = Vec::new();
    let mut tick = 0_usize;
    while burn.active() {
        tick_times.push(tick as f64 * CONTROL_DT_S);
        commands.push(ActuatorCommands {
            rcs_throttles: burn.throttles_for_next_tick(),
            ..ActuatorCommands::default()
        });
        burn.advance();
        tick += 1;
    }
    tick_times.push(tick as f64 * CONTROL_DT_S);
    commands.push(ActuatorCommands {
        rcs_throttles: vec![0.0; rcs_count],
        ..ActuatorCommands::default()
    });
    ZohCommandSchedule::new(tick_times, commands).expect("burn schedule builds")
}

/// Propagate the truth-RCS burn plan from initial TRUE attitude `q0_bi`
/// (plan computed at identity) and return the realized inertial velocity
/// delta, km/s.
fn realized_burn_dv(plan: &RcsFiniteBurnPlan, q0_bi: Quat) -> [f64; 3] {
    let spice = AuditSpice;
    let bodies = tiny_mu_registry();
    let ctx = Context::new(&spice, &bodies);

    // Coupled + mass, no wheels/gimbals: [r(3), v(3), m, q(4), omega(3)],
    // dim 14.
    let layout = RigidBodyLayout::new(true, true, 0, 0).expect("layout builds");
    let dim = layout.dim();
    assert_eq!(dim, 14);

    let rigid_body = RigidBodySpec {
        mass_properties: MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 12.0, 0.0], [0.0, 0.0, 14.0]],
            [0.0; 3],
        )
        .expect("SPD inertia builds"),
        layout,
        torques: Vec::new(),
        reference_orbit: None,
        actuators: Some(ActuatorSuiteSpec {
            reaction_wheels: Vec::new(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            cmgs: Vec::new(),
            rcs: Some(truth_rcs()),
        }),
    };
    let schedule = burn_schedule(plan, 4);

    let v0_km_s = [0.0, 0.0, 0.0];
    let initial_state = SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        layout,
        Some(([7000.0, 0.0, 0.0], v0_km_s)),
        Some(MASS_KG),
        q0_bi,
        [0.0; 3],
        Vec::new(),
        Vec::new(),
    )
    .expect("coupled rigid-body state builds");

    let t_end = (plan.tick_count as f64 + 5.0) * CONTROL_DT_S;
    let t_eval = vec![0.0, t_end];
    let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
        scenario(),
        Spacecraft::new(
            PhysicalProperties::new(MASS_KG, 10.0, 2.2, 1.2).expect("physical properties build"),
        )
        .expect("spacecraft builds"),
        initial_state,
        options(t_eval.clone()),
        ManeuverPlan::default(),
    )
    .expect("request builds")
    .with_rigid_body(rigid_body)
    .with_attitude_commands(schedule);

    let response =
        PropagationService::propagate(request, ctx).expect("coupled RCS burn propagation succeeds");
    let states = response.trajectory.states_flat();
    assert_eq!(states.len(), t_eval.len() * dim);
    let final_row = &states[(t_eval.len() - 1) * dim..];

    // Sanity: the burn consumed propellant (the mass state integrated a
    // negative flow while thrusting).
    assert!(
        final_row[6] < MASS_KG,
        "mass {} must have depleted below {MASS_KG} kg",
        final_row[6]
    );

    sub3([final_row[3], final_row[4], final_row[5]], v0_km_s)
}

fn angle_between_rad(a: [f64; 3], b: [f64; 3]) -> f64 {
    let a_hat = normalize3(a).expect("non-degenerate vector");
    let b_hat = normalize3(b).expect("non-degenerate vector");
    dot3(a_hat, b_hat).clamp(-1.0, 1.0).acos()
}

// ---------------------------------------------------------------------------
// Test 5: realized-delta-v truth test through the internal runtime
// ---------------------------------------------------------------------------

#[test]
fn realized_dv_matches_commanded_through_true_dynamics() {
    let plan = plan_x_burn(&truth_rcs());
    // Both parallel +x thrusters at full throttle (20 N total): 25 s.
    assert_eq!(plan.tick_count, 25);
    assert_eq!(plan.final_tick_scale, 1.0);
    assert_eq!(plan.duration_s, 25.0);

    let dv_real = realized_burn_dv(&plan, QUAT_IDENTITY);

    // Magnitude within 1e-3 relative: mass depletion over-delivery is of
    // order dv / (isp * g0), about 4.6e-4 relative here.
    let rel = (norm3(dv_real) - plan.dv_mag_km_s).abs() / plan.dv_mag_km_s;
    assert!(
        rel <= 1e-3,
        "realized |dv| {} km/s must match commanded {} within 1e-3 relative (got {rel:e})",
        norm3(dv_real),
        plan.dv_mag_km_s
    );

    // Direction within 1e-6 rad of the commanded inertial direction.
    let angle = angle_between_rad(dv_real, DV_KM_S);
    assert!(
        angle <= 1e-6,
        "realized direction must match commanded within 1e-6 rad (got {angle:e})"
    );
}

// ---------------------------------------------------------------------------
// Test 6 (THE plan key test): attitude error corrupts burn accuracy
// ---------------------------------------------------------------------------

#[test]
fn attitude_error_rotates_realized_dv_by_the_same_angle() {
    let plan = plan_x_burn(&truth_rcs());

    // TRUE initial attitude: the planning attitude (identity) rotated 5
    // degrees about +z. Zero-torque geometry (parallel thrusters symmetric
    // about the COM, torque-free config, omega0 = 0) keeps the attitude
    // constant through the burn.
    let error_rad = 5.0_f64.to_radians();
    let q_true = quat_from_axis_angle([0.0, 0.0, 1.0], error_rad).expect("error quat builds");
    let dv_real = realized_burn_dv(&plan, q_true);

    // The realized direction deviates from the commanded direction by the
    // attitude error: 5 degrees within 0.05 degrees.
    let angle = angle_between_rad(dv_real, DV_KM_S);
    assert!(
        (0.0864..=0.0882).contains(&angle),
        "realized direction must deviate by the 5 degree attitude error \
         (angle {angle} rad outside [0.0864, 0.0882])"
    );
    // And it points along the TRUE body +x rotated to inertial.
    let expected_dir = quat_rotate(q_true, [1.0, 0.0, 0.0]);
    assert!(
        angle_between_rad(dv_real, expected_dir) <= 1e-6,
        "realized direction must follow the TRUE attitude"
    );

    // Magnitude is unaffected by the pointing error: still within 1e-3
    // relative of the commanded magnitude.
    let rel = (norm3(dv_real) - plan.dv_mag_km_s).abs() / plan.dv_mag_km_s;
    assert!(
        rel <= 1e-3,
        "realized |dv| must stay within 1e-3 relative under attitude error (got {rel:e})"
    );
}

// ---------------------------------------------------------------------------
// Test 7: the commanded-delta-v ledger extension
// ---------------------------------------------------------------------------

#[test]
fn ledger_counts_commanded_dv_and_stamps_durations() {
    let mut executor = BurnExecutor::new();

    // record_finite accumulates the COMMANDED magnitude and stamps the
    // planned duration; it does NOT touch any state.
    let dv_lvlh = [3.0e-4, -4.0e-4, 0.0];
    let dv_inertial = [5.0e-4, 0.0, 0.0];
    let record = executor
        .record_finite(120.0, 2, "approach", dv_lvlh, dv_inertial, 25.0)
        .expect("finite burn records");
    assert_eq!(record.kind, BurnKind::RcsFinite);
    assert_eq!(record.t_s, 120.0);
    assert_eq!(record.phase_index, 2);
    assert_eq!(record.phase_name, "approach");
    assert_eq!(record.dv_lvlh_km_s, dv_lvlh);
    assert_eq!(record.dv_inertial_km_s, dv_inertial);
    assert_eq!(record.duration_s, 25.0);
    let commanded = norm3(dv_lvlh);
    assert_eq!(record.dv_mag_km_s.to_bits(), commanded.to_bits());
    assert_eq!(executor.total_dv_km_s().to_bits(), commanded.to_bits());

    // execute() still stamps duration_s = 0.0 for impulsive kinds.
    let layout = RigidBodyLayout::new(true, false, 0, 0).expect("layout builds");
    let mut state = vec![0.0; layout.dim()];
    state[7] = 1.0; // identity quaternion scalar
    let impulse = executor
        .execute(
            130.0,
            2,
            "approach",
            BurnKind::Impulse,
            [1.0e-4, 0.0, 0.0],
            [7000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            layout,
            &mut state,
        )
        .expect("impulse executes");
    assert_eq!(impulse.duration_s, 0.0);
    let total_after_impulse = commanded + 1.0e-4;
    assert!(
        (executor.total_dv_km_s() - total_after_impulse).abs() <= 1e-18,
        "ledger accumulates both kinds"
    );

    // Rejections: null commanded dv, non-finite dv vectors, bad durations;
    // nothing recorded, the total unchanged.
    let total_before = executor.total_dv_km_s();
    let record_count = executor.records().len();
    assert!(matches!(
        executor.record_finite(1.0, 0, "p", [0.0; 3], dv_inertial, 1.0),
        Err(LeibnizError::Validation(_)),
    ));
    assert!(matches!(
        executor.record_finite(1.0, 0, "p", [f64::NAN, 0.0, 0.0], dv_inertial, 1.0),
        Err(LeibnizError::Validation(_)),
    ));
    assert!(matches!(
        executor.record_finite(1.0, 0, "p", dv_lvlh, [f64::INFINITY, 0.0, 0.0], 1.0),
        Err(LeibnizError::Validation(_)),
    ));
    for bad_duration in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            executor.record_finite(1.0, 0, "p", dv_lvlh, dv_inertial, bad_duration),
            Err(LeibnizError::Validation(_)),
        ));
    }
    assert_eq!(executor.total_dv_km_s().to_bits(), total_before.to_bits());
    assert_eq!(executor.records().len(), record_count);

    // The burn-model config gate (used by the simulation transport).
    assert!(RpoBurnModelConfig::Impulsive.validate().is_ok());
    assert!(matches!(
        RpoBurnModelConfig::RcsFinite {
            max_burn_ticks: 0,
            direction_tolerance_rad: 0.1,
        }
        .validate(),
        Err(LeibnizError::Validation(_)),
    ));
}
