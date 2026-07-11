//! Closed-Loop ADCS Pointing — attitude simulation via the native core API.
//!
//! Demonstrates:
//!   - Building the attitude hardware specs (inertia + 3 reaction wheels)
//!   - Assembling an `AocsComponentRunRequest` (LVLH hold, PD control,
//!     gravity-gradient torque over an analytic Kepler reference orbit)
//!   - Running it through the unified spacecraft `Simulation` service
//!   - Assessing the pointing performance with `analysis::adcs`
//!
//! The scenario mirrors `examples/python/11_adcs_pointing.py` (identical
//! numbers). It deliberately differs from the canonical ADCS component
//! fixture in `native/config/src/operations/adcs.rs`: that fixture uses
//! identity inertial-hold guidance with `tick_count` 60, while this one
//! demonstrates an LVLH hold over `tick_count` 600.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; SI rotational units (rad, rad/s, N*m, N*m*s).
//!
//! K5: the truth initial-state seeds and truth-segment integrator moved from
//! the FSW request onto the example-side [`AdcsExampleTruth`] lane bundle.
//!
//! Run with: `cargo run --example 11_adcs_pointing`

use leibniz_examples::{
    AdcsExampleTruth, AocsComponentRunRequest, example_truth_integrator, run_adcs_request,
};
use native_core::{
    adcs::{
        AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig, ModeTimeline,
        ModeTimelineEntry, PdGains, SensorSuiteSpec, WheelAllocatorConfig,
    },
    analysis::adcs::{PointingConfig, PointingReference, assess_pointing},
    dynamics::attitude::{
        ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig,
    },
    mission::attitude::{MassProperties, ReactionWheelSpec},
    runtime::rigid_body_layout::RigidBodyLayout,
};

/// Earth gravitational parameter, km^3/s^2.
const MU_KM3_S2: f64 = 398600.4418;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // ── 1. Attitude hardware: inertia and a 3-wheel orthogonal cluster ──
    let mass_properties = MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0, 0.0, 0.0],
    )?;
    let reaction_wheels = vec![
        ReactionWheelSpec::new("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05)?,
    ];

    // ── 2. Truth dynamics: attitude-only rigid body on a Kepler orbit ──
    let layout = RigidBodyLayout::new(false, false, 3, 0)?;
    let rigid_body = RigidBodySpec {
        mass_properties,
        layout,
        torques: vec![TorqueModelConfig::GravityGradient {
            mu_km3_s2: MU_KM3_S2,
        }],
        reference_orbit: Some(ReferenceOrbit::Kepler {
            mu_km3_s2: MU_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, 7.546053, 0.0],
        }),
        actuators: Some(ActuatorSuiteSpec {
            reaction_wheels,
            magnetorquers: Vec::new(),
            magnetic_field: None,
            cmgs: Vec::new(),
            rcs: None,
        }),
    };

    // ── 3. FSW stack: PerfectNav, LVLH hold, quaternion-feedback PD ────
    let guidance = ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: GuidanceModeConfig::LvlhHold,
    }])?;
    let controller = ControllerConfig::QuaternionFeedbackPd {
        gains: PdGains {
            kp_nm_per_rad: [0.02, 0.02, 0.016],
            kd_nms_per_rad: [0.4, 0.4, 0.32],
        },
    };

    let request = AocsComponentRunRequest {
        rigid_body,
        t_start_s: 0.0,
        control_dt_s: 1.0,
        tick_count: 600,
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec::default(),
        guidance,
        controller,
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: None,
        cmg_allocator: None,
        momentum_manager: None,
        seed: 42,
    };
    // K5: the lane-truth initial-state seeds and truth-segment integrator
    // moved from the FSW request onto the example truth.
    let truth = AdcsExampleTruth {
        q0_bi: [1.0, 0.0, 0.0, 0.0],
        omega0_b_rad_s: [0.01, -0.005, 0.02],
        wheel_momenta0_nms: vec![0.0; 3],
        integrator: example_truth_integrator(),
    };

    // ── 4. Run the closed loop ─────────────────────────────────────────
    let response = run_adcs_request(request, truth)?;
    println!("=== Closed-loop ADCS pointing (LEO, LVLH hold) ===\n");
    println!("Samples   : {}", response.telemetry.times_s.len());
    println!("Final time: {:.1} s", response.t_final_s);
    println!("Seed      : {}", response.seed);

    // ── 5. Pointing assessment over the frozen telemetry contract ─────
    let pointing = assess_pointing(
        &response.telemetry,
        &PointingConfig {
            boresight_b: [0.0, 0.0, 1.0],
            reference: PointingReference::CommandedAttitude,
            accuracy_requirement_rad: Some(0.01),
            stability: None,
        },
    )?;
    println!("\n--- Pointing report (boresight +Z vs commanded attitude) ---");
    println!("Mean error: {:.6} rad", pointing.mean_rad);
    println!("RMS error : {:.6} rad", pointing.rms_rad);
    println!("Max error : {:.6} rad", pointing.max_rad);
    if let Some(fraction) = pointing.compliant_fraction {
        println!("Within 0.01 rad requirement: {:.1}%", 100.0 * fraction);
    }
    if let Some(pass) = pointing.accuracy_pass {
        println!("Accuracy requirement pass  : {pass}");
    }

    Ok(())
}
