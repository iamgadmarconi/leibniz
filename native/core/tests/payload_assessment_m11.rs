//! M11 payload-assessment public-API integration tests.
//!
//! OWNER: core-assessment-service. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable.
//!
//! FROZEN conventions under test: scalar-first Hamilton quaternion
//! [qw, qx, qy, qz], body-to-inertial (v_I = C_BI(q) v_B), single home
//! `math/numerics/quaternion.rs`; units translational km/km/s, rotational SI
//! (rad, rad/s, N*m); epochs ET seconds past J2000, telemetry times seconds
//! relative to `epoch0_et`; determinism (identical requests give
//! bit-identical assessments); the FSW-to-analysis seam is
//! `AocsComponentRunResponse.telemetry`, consumed directly with no adapter.
//!
//! K5 delta: the FSW-request truth seeds (`q0_bi`, `omega0_b_rad_s`,
//! `wheel_momenta0_nms`) and the truth-segment integrator were removed from
//! `AocsComponentRunRequest`; the lane truth initial state and integrator
//! now enter through the harness truth struct (`AdcsHarnessTruth`). The
//! migration is value-preserving: every pinned number is byte-for-byte
//! unchanged.

use std::f64::consts::PI;

use native_core::{
    adcs::{
        AocsComponentRunResponse, AocsEnvironmentSpec, ControllerConfig, EstimatorConfig,
        GuidanceModeConfig, ModeTimeline, ModeTimelineEntry, PdGains, SensorSuiteSpec,
        WheelAllocatorConfig,
    },
    analysis::{
        access::AccessConfig,
        adcs::{
            AccessAssessmentSpec, AdcsTelemetryView, AgilityConfig, FixedTargetProvider,
            PayloadAssessmentReport, PayloadAssessmentRequest, PayloadAssessmentService,
            PointingReference, ReferenceOrbitProvider, WheelBudgetConfig,
        },
    },
    dynamics::attitude::{
        ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig,
    },
    environment::{bodies::BodyRegistry, frames::Frame, spice::SpiceBackend},
    math::numerics::quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle, quat_from_dcm},
    mission::{
        attitude::{MassProperties, ReactionWheelSpec},
        fov::FovGeometry,
        spacecraft::{PayloadSpec, PointingRequirement, PointingStabilityRequirement},
    },
    runtime::{context::Context, errors::LeibnizResult, rigid_body_layout::RigidBodyLayout},
};

mod simulation_component_harness;
use simulation_component_harness::{
    AdcsHarnessTruth, AocsComponentRunRequest, default_truth_integrator,
    run_adcs_component_attitude_only,
};

// ---------------------------------------------------------------------------
// Mock SPICE backend + context (established integration-test idiom)
// ---------------------------------------------------------------------------

struct MockSpice;

impl SpiceBackend for MockSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_uppercase()))
    }

    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let mut m = [[0.0f64; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        Ok(m)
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

// ---------------------------------------------------------------------------
// Shared fixture: canonical small closed-loop AOCS scenario (mirrors
// adcs_closed_loop_m4.rs, plus gravity-gradient torque)
// ---------------------------------------------------------------------------

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const ORBIT_RADIUS_KM: f64 = 7000.0;

/// TOTAL spacecraft inertia diagonal (kg*m^2), wheel rotors included.
const J_TOTAL_DIAG: [f64; 3] = [10.0, 10.0, 8.0];
/// Effective platform inertia (J_total minus three 0.05 kg*m^2 rotors).
const J_EFF_DIAG: [f64; 3] = [9.95, 9.95, 7.95];
const WHEEL_AXES: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Commanded z-rotation of the second inertial-hold entry, rad.
const SLEW_ANGLE_RAD: f64 = 0.1;
/// Declared pointing accuracy requirement, rad.
const ACCURACY_REQ_RAD: f64 = 0.05;

fn mass_properties() -> MassProperties {
    MassProperties::new(
        [
            [J_TOTAL_DIAG[0], 0.0, 0.0],
            [0.0, J_TOTAL_DIAG[1], 0.0],
            [0.0, 0.0, J_TOTAL_DIAG[2]],
        ],
        [0.0; 3],
    )
    .expect("SPD inertia builds")
}

fn wheel_suite() -> ActuatorSuiteSpec {
    ActuatorSuiteSpec {
        reaction_wheels: WHEEL_AXES
            .iter()
            .enumerate()
            .map(|(i, &axis)| {
                ReactionWheelSpec::new(format!("rw-{i}"), axis, 0.2, 50.0, 0.05)
                    .expect("wheel spec builds")
            })
            .collect(),
        magnetorquers: Vec::new(),
        magnetic_field: None,
        rcs: None,
        cmgs: Vec::new(),
    }
}

fn reference_orbit() -> ReferenceOrbit {
    ReferenceOrbit::Kepler {
        mu_km3_s2: MU_EARTH_KM3_S2,
        r0_km: [ORBIT_RADIUS_KM, 0.0, 0.0],
        v0_km_s: [0.0, (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt(), 0.0],
    }
}

/// Attitude-only rigid body over the Kepler reference orbit, with the
/// gravity-gradient torque enabled.
fn rigid_body() -> RigidBodySpec {
    RigidBodySpec {
        mass_properties: mass_properties(),
        layout: RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
        torques: vec![TorqueModelConfig::GravityGradient {
            mu_km3_s2: MU_EARTH_KM3_S2,
        }],
        reference_orbit: Some(reference_orbit()),
        actuators: Some(wheel_suite()),
    }
}

/// Plan-frozen PD gains (omega_n = 0.1 rad/s, critical damping).
fn pd_gains() -> PdGains {
    PdGains {
        kp_nm_per_rad: [
            J_EFF_DIAG[0] * 0.01,
            J_EFF_DIAG[1] * 0.01,
            J_EFF_DIAG[2] * 0.01,
        ],
        kd_nms_per_rad: [
            2.0 * J_EFF_DIAG[0] * 0.1,
            2.0 * J_EFF_DIAG[1] * 0.1,
            2.0 * J_EFF_DIAG[2] * 0.1,
        ],
    }
}

/// Guidance timeline with TWO inertial-hold entries: identity from 0 s, then
/// a 0.1 rad z-rotation target from 60 s.
fn two_hold_timeline() -> ModeTimeline {
    let q_target =
        quat_from_axis_angle([0.0, 0.0, 1.0], SLEW_ANGLE_RAD).expect("target quat builds");
    ModeTimeline::new(vec![
        ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            },
        },
        ModeTimelineEntry {
            start_s: 60.0,
            mode: GuidanceModeConfig::InertialHold { q_ri: q_target },
        },
    ])
    .expect("timeline builds")
}

/// Canonical small closed-loop request: 120 ticks at control_dt 1.0 s,
/// PerfectNav, quaternion-feedback PD, fixed seed.
fn closed_loop_request() -> AocsComponentRunRequest {
    AocsComponentRunRequest {
        rigid_body: rigid_body(),
        t_start_s: 0.0,
        control_dt_s: 1.0,
        tick_count: 120,
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec::default(),
        guidance: two_hold_timeline(),
        controller: ControllerConfig::QuaternionFeedbackPd { gains: pd_gains() },
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        seed: 42,
    }
}

/// The M11 lane truth: the K5-relocated initial-state seeds and
/// truth-segment integrator.
fn m11_truth() -> AdcsHarnessTruth {
    AdcsHarnessTruth {
        q0_bi: QUAT_IDENTITY,
        omega0_b_rad_s: [0.0; 3],
        wheel_momenta0_nms: vec![0.0; 3],
        integrator: default_truth_integrator(),
        dynamics: None,
        translational: None,
        mass0_kg: None,
    }
}

fn simulate() -> AocsComponentRunResponse {
    run_adcs_component_attitude_only(closed_loop_request(), m11_truth())
        .expect("closed-loop sim succeeds")
}

/// Payload with boresight [1,0,0], circular FOV 0.35 rad, pointing accuracy
/// 0.05 rad with stability (window 20 s, max rate RMS 0.05 rad/s).
fn payload() -> PayloadSpec {
    PayloadSpec::new("imager")
        .expect("payload builds")
        .with_boresight([1.0, 0.0, 0.0])
        .expect("boresight sets")
        .with_fov(FovGeometry::Circular {
            half_angle_rad: 0.35,
        })
        .expect("fov sets")
        .with_pointing(
            PointingRequirement::new(ACCURACY_REQ_RAD)
                .expect("pointing requirement builds")
                .with_stability(
                    PointingStabilityRequirement::new(20.0, Some(0.05), None)
                        .expect("stability requirement builds"),
                )
                .expect("requirement with stability builds"),
        )
        .expect("pointing sets")
}

/// Feed the closed-loop telemetry straight into the assessment (the frozen
/// FSW-to-analysis seam: `response.telemetry` IS the SoA view).
fn assess_closed_loop(telemetry: AdcsTelemetryView, ctx: &Context<'_>) -> PayloadAssessmentReport {
    let request = PayloadAssessmentRequest {
        telemetry,
        payload: payload(),
        epoch0_et: 0.0,
        pointing: Some(PointingReference::CommandedAttitude),
        agility: Some(AgilityConfig {
            settle_tolerance_rad: 0.01,
            settle_hold_s: 5.0,
        }),
        budgets: Some(WheelBudgetConfig::default()),
        access: None,
    };
    PayloadAssessmentService::assess(request, ctx).expect("assessment succeeds")
}

// ---------------------------------------------------------------------------
// 1. End-to-end off the real closed loop
// ---------------------------------------------------------------------------

#[test]
fn end_to_end_assessment_off_the_real_closed_loop() {
    let spice = MockSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);

    let response = simulate();
    let report = assess_closed_loop(response.telemetry, &ctx);
    assert_eq!(report.payload_name, "imager");

    // Pointing: consistent ordered statistics, finite p95.
    let pointing = report.pointing.as_ref().expect("pointing computed");
    assert!(
        0.0 <= pointing.mean_rad && pointing.mean_rad <= pointing.rms_rad,
        "0 <= mean ({}) <= rms ({})",
        pointing.mean_rad,
        pointing.rms_rad,
    );
    assert!(
        pointing.rms_rad <= pointing.max_rad,
        "rms ({}) <= max ({})",
        pointing.rms_rad,
        pointing.max_rad,
    );
    assert!(pointing.p95_rad.is_finite(), "p95 is finite");

    // Agility: exactly one slew (the 60 s retarget), commanded angle 0.1 rad.
    let agility = report.agility.as_ref().expect("agility computed");
    assert_eq!(agility.slews.len(), 1, "exactly one slew record");
    let slew = &agility.slews[0];
    assert!(
        (slew.commanded_angle_rad - SLEW_ANGLE_RAD).abs() <= 1e-9,
        "commanded angle {} rad must equal {SLEW_ANGLE_RAD} rad within 1e-9",
        slew.commanded_angle_rad,
    );

    // Budgets: one report per wheel, finite peaks.
    let budgets = report.budgets.as_ref().expect("budgets computed");
    assert_eq!(budgets.per_wheel.len(), 3, "one budget report per wheel");
    for (wheel, per_wheel) in budgets.per_wheel.iter().enumerate() {
        assert!(
            per_wheel.peak_momentum_nms.is_finite(),
            "wheel {wheel}: peak momentum finite",
        );
        assert!(
            per_wheel.torque_peak_nm.is_finite(),
            "wheel {wheel}: peak torque finite",
        );
    }

    // Requirements: pointing_accuracy verdict present, margin consistent
    // with the assessed max_rad within 1e-15.
    let requirements = report.requirements.as_ref().expect("requirements computed");
    let accuracy = requirements
        .verdicts
        .iter()
        .find(|verdict| verdict.name == "pointing_accuracy")
        .expect("pointing_accuracy verdict present");
    assert_eq!(accuracy.required, ACCURACY_REQ_RAD);
    assert_eq!(accuracy.achieved, Some(pointing.max_rad));
    let margin = accuracy.margin.expect("margin defined");
    assert!(
        (margin - (ACCURACY_REQ_RAD - pointing.max_rad)).abs() <= 1e-15,
        "margin {margin} must equal required - max_rad within 1e-15",
    );

    // No access spec: no access section.
    assert!(report.access.is_none(), "access skipped without a spec");
}

// ---------------------------------------------------------------------------
// 2. Determinism: identical seeds give identical assessments
// ---------------------------------------------------------------------------

#[test]
fn repeated_runs_are_deterministic() {
    let spice = MockSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);

    let first = assess_closed_loop(simulate().telemetry, &ctx);
    let second = assess_closed_loop(simulate().telemetry, &ctx);

    // Structural equality via the derived PartialEq of every section.
    assert_eq!(first.pointing, second.pointing, "pointing reports equal");
    assert_eq!(first.agility, second.agility, "agility reports equal");
    assert_eq!(first.budgets, second.budgets, "budget reports equal");
    assert_eq!(
        first.requirements, second.requirements,
        "requirements reports equal",
    );

    // Headline pointing statistics bit-identical.
    let a = first.pointing.as_ref().expect("pointing computed");
    let b = second.pointing.as_ref().expect("pointing computed");
    for (name, x, y) in [
        ("mean_rad", a.mean_rad, b.mean_rad),
        ("rms_rad", a.rms_rad, b.rms_rad),
        ("max_rad", a.max_rad, b.max_rad),
        ("p95_rad", a.p95_rad, b.p95_rad),
    ] {
        assert_eq!(
            x.to_bits(),
            y.to_bits(),
            "{name}: {x} vs {y} not bit-identical",
        );
    }
}

// ---------------------------------------------------------------------------
// 3. Service access-tier plumbing (synthetic exact-nadir telemetry)
// ---------------------------------------------------------------------------

/// Exact-nadir telemetry over the circular Kepler orbit: body x (the payload
/// boresight) points at nadir (-R_hat), body y is -S_hat, body z is the orbit
/// normal; perfect tracking (q_ref == q_true). One orbit, 1 s grid.
fn exact_nadir_telemetry() -> AdcsTelemetryView {
    let mean_motion = (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM.powi(3)).sqrt();
    let period_s = 2.0 * PI / mean_motion;
    let sample_count = period_s.floor() as usize + 1;

    let mut times_s = Vec::with_capacity(sample_count);
    let mut quats: Vec<Quat> = Vec::with_capacity(sample_count);
    let mut omegas = Vec::with_capacity(sample_count);
    for sample in 0..sample_count {
        let t = sample as f64;
        let theta = mean_motion * t;
        let (s, c) = theta.sin_cos();
        // C_BI columns are the body axes in inertial coordinates:
        // col0 = -R_hat, col1 = -S_hat, col2 = W_hat (right-handed).
        let c_bi = [[-c, s, 0.0], [-s, -c, 0.0], [0.0, 0.0, 1.0]];
        let q_bi = quat_from_dcm(c_bi).expect("nadir DCM is orthonormal");
        times_s.push(t);
        quats.push(q_bi);
        // The LVLH frame (and the locked body frame) rotates about the orbit
        // normal at the mean motion; body z IS the orbit normal.
        omegas.push([0.0, 0.0, mean_motion]);
    }

    AdcsTelemetryView {
        times_s,
        q_true_bi: quats.clone(),
        q_ref_bi: quats,
        omega_true_b_rad_s: omegas,
        ..Default::default()
    }
}

#[test]
fn access_tier_plumbing_over_exact_nadir_telemetry() {
    let spice = MockSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);

    let telemetry = exact_nadir_telemetry();
    let span_end_et = *telemetry.times_s.last().expect("non-empty telemetry");

    // Pointing requirement WITHOUT stability: the requirements section must
    // reflect only the perfect-tracking pointing error.
    let payload = PayloadSpec::new("imager")
        .expect("payload builds")
        .with_boresight([1.0, 0.0, 0.0])
        .expect("boresight sets")
        .with_fov(FovGeometry::Circular {
            half_angle_rad: 0.35,
        })
        .expect("fov sets")
        .with_pointing(PointingRequirement::new(ACCURACY_REQ_RAD).expect("requirement builds"))
        .expect("pointing sets");

    let frame = Frame::body_j2000("earth");
    let observer = ReferenceOrbitProvider::new(reference_orbit(), 0.0, frame.clone())
        .expect("reference orbit provider builds");
    let target = FixedTargetProvider::new([6378.0, 0.0, 0.0, 0.0, 0.0, 0.0], frame)
        .expect("fixed target provider builds");

    let request = PayloadAssessmentRequest {
        telemetry,
        payload,
        epoch0_et: 0.0,
        pointing: Some(PointingReference::CommandedAttitude),
        agility: None,
        budgets: None,
        access: Some(AccessAssessmentSpec {
            observer: Box::new(observer),
            target: Box::new(target),
            time_span_et: (0.0, span_end_et),
            sample_step_s: 30.0,
            config: AccessConfig {
                brent_tol_s: 1e-6,
                ..AccessConfig::default()
            },
        }),
    };
    let report = PayloadAssessmentService::assess(request, &ctx).expect("assessment succeeds");

    // Access: nadir attitude is exactly the geometric pointing law, so the
    // achieved windows must match the geometric ones with no loss.
    let access = report.access.as_ref().expect("access computed");
    assert!(
        !access.geometric.is_empty(),
        "the nadir pass over the target must open at least one window",
    );
    assert_eq!(
        access.geometric.len(),
        access.achieved.len(),
        "geometric and achieved window counts equal",
    );
    let efficiency = access.efficiency.expect("efficiency defined");
    assert!(
        (efficiency - 1.0).abs() <= 1e-12,
        "efficiency {efficiency} must be 1.0 within 1e-12",
    );
    assert_eq!(access.lost_duration_s, 0.0, "no duration lost to pointing");

    // Requirements: perfect tracking.
    let pointing = report.pointing.as_ref().expect("pointing computed");
    assert!(
        pointing.max_rad < 1e-9,
        "perfect tracking: max pointing error {} rad below 1e-9",
        pointing.max_rad,
    );
    let requirements = report.requirements.as_ref().expect("requirements computed");
    let accuracy = requirements
        .verdicts
        .iter()
        .find(|verdict| verdict.name == "pointing_accuracy")
        .expect("pointing_accuracy verdict present");
    assert!(
        accuracy.pass,
        "perfect tracking passes the accuracy requirement"
    );
}
