//! ADCS Mode Timeline Slew - closed-loop attitude simulation with shaped retargets.
//!
//! Demonstrates:
//!   - A three-entry guidance timeline: inertial hold -> LVLH hold -> velocity aligned
//!   - Optional eigenaxis slew shaping on guidance mode transitions (`SlewConfig`)
//!   - Reaction-wheel closed-loop control with gravity-gradient truth torque
//!   - Pointing and agility post-processing via `analysis::adcs`
//!   - Pure-std SVG generation for pointing error and wheel momentum RSS
//!
//! Run from `examples/rust` with:
//!
//! ```text
//! cargo run --example 12_adcs_mode_slew
//! ```
//!
//! Plot output: `examples/rust/target/adcs_mode_slew.svg`.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km and km/s; SI rotational units (rad,
//! rad/s, N*m, N*m*s).
//!
//! K5: the truth initial-state seeds and truth-segment integrator moved from
//! the FSW request onto the example-side [`AdcsExampleTruth`] lane bundle.

use std::{error::Error, fmt::Write as _, fs, path::Path};

use leibniz_examples::{AdcsExampleTruth, example_truth_integrator, run_adcs_request};
use native_core::{
    adcs::{
        AocsComponentRunRequest, AocsEnvironmentSpec, ControllerConfig, EstimatorConfig,
        GuidanceModeConfig, ModeTimeline, ModeTimelineEntry, PdGains, SensorSuiteSpec, SlewConfig,
        WheelAllocatorConfig,
    },
    analysis::adcs::{
        AdcsTelemetryView, AgilityConfig, ModeTransitionRecord, PointingConfig, PointingReference,
        assess_agility, assess_pointing, pointing_error_series,
    },
    dynamics::attitude::{
        ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig,
    },
    mission::attitude::{MassProperties, ReactionWheelSpec},
    runtime::rigid_body_layout::RigidBodyLayout,
};

/// Earth gravitational parameter, km^3/s^2.
const MU_KM3_S2: f64 = 398600.4418;
const PLOT_RELATIVE_PATH: &str = "target/adcs_mode_slew.svg";

fn main() -> Result<(), Box<dyn Error>> {
    // 1. Spacecraft hardware: diagonal inertia and an orthogonal 3-wheel cluster.
    let mass_properties = MassProperties::new(
        [[11.0, 0.0, 0.0], [0.0, 13.0, 0.0], [0.0, 0.0, 9.0]],
        [0.0, 0.0, 0.0],
    )?;
    let reaction_wheels = vec![
        ReactionWheelSpec::new("rw-x", [1.0, 0.0, 0.0], 0.08, 3.0, 0.04)?,
        ReactionWheelSpec::new("rw-y", [0.0, 1.0, 0.0], 0.08, 3.0, 0.04)?,
        ReactionWheelSpec::new("rw-z", [0.0, 0.0, 1.0], 0.08, 3.0, 0.04)?,
    ];

    // 2. Truth dynamics: attitude-only rigid body riding an analytic LEO orbit.
    let reference_orbit = ReferenceOrbit::Kepler {
        mu_km3_s2: MU_KM3_S2,
        r0_km: [7000.0, 0.0, 0.0],
        v0_km_s: [0.0, 7.546053, 0.0],
    };
    let rigid_body = RigidBodySpec {
        mass_properties,
        layout: RigidBodyLayout::new(false, false, 3, 0)?,
        torques: vec![TorqueModelConfig::GravityGradient {
            mu_km3_s2: MU_KM3_S2,
        }],
        reference_orbit: Some(reference_orbit),
        actuators: Some(ActuatorSuiteSpec {
            reaction_wheels,
            magnetorquers: Vec::new(),
            magnetic_field: None,
            cmgs: Vec::new(),
            rcs: None,
        }),
    };

    // 3. FSW stack: the first activation never slews; later timeline entries do.
    let guidance = ModeTimeline::new(vec![
        ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: [1.0, 0.0, 0.0, 0.0],
            },
        },
        ModeTimelineEntry {
            start_s: 150.0,
            mode: GuidanceModeConfig::LvlhHold,
        },
        ModeTimelineEntry {
            start_s: 430.0,
            mode: GuidanceModeConfig::VelocityAligned {
                boresight_b: [0.0, 0.0, 1.0],
                secondary_b: [1.0, 0.0, 0.0],
            },
        },
    ])?;
    let controller = ControllerConfig::QuaternionFeedbackPd {
        gains: PdGains {
            kp_nm_per_rad: [0.035, 0.035, 0.028],
            kd_nms_per_rad: [0.75, 0.75, 0.60],
        },
    };

    let request = AocsComponentRunRequest {
        rigid_body,
        t_start_s: 0.0,
        control_dt_s: 1.0,
        tick_count: 720,
        estimator: EstimatorConfig::PerfectNav,
        sensors: SensorSuiteSpec::default(),
        environment: AocsEnvironmentSpec::default(),
        guidance,
        controller,
        allocator: WheelAllocatorConfig {
            null_space_unload_per_s: 0.0,
        },
        slew: Some(SlewConfig {
            max_rate_rad_s: 0.025,
            max_accel_rad_s2: 0.0015,
        }),
        cmg_allocator: None,
        momentum_manager: None,
        seed: 12012,
    };
    // K5: the lane-truth initial-state seeds and truth-segment integrator
    // moved from the FSW request onto the example truth.
    let truth = AdcsExampleTruth {
        q0_bi: [1.0, 0.0, 0.0, 0.0],
        omega0_b_rad_s: [0.002, -0.001, 0.0015],
        wheel_momenta0_nms: vec![0.02, -0.015, 0.01],
        integrator: example_truth_integrator(),
    };

    // 4. Run and assess the closed-loop timeline.
    let response = run_adcs_request(request, truth)?;
    let telemetry = &response.telemetry;
    let pointing_config = PointingConfig {
        boresight_b: [0.0, 0.0, 1.0],
        reference: PointingReference::CommandedAttitude,
        accuracy_requirement_rad: Some(0.02),
        stability: None,
    };
    let pointing = assess_pointing(telemetry, &pointing_config)?;
    let pointing_series = pointing_error_series(telemetry, &pointing_config)?;
    let agility = assess_agility(
        telemetry,
        &AgilityConfig {
            settle_tolerance_rad: 0.02,
            settle_hold_s: 20.0,
        },
    )?;

    println!("=== ADCS mode timeline with eigenaxis slew shaping ===\n");
    println!("Samples           : {}", telemetry.times_s.len());
    println!("Final time        : {:.1} s", response.t_final_s);
    println!("Seed              : {}", response.seed);
    println!("Mode transitions  : {}", telemetry.mode_transitions.len());

    println!("\n--- Mode transition records ---");
    for record in &telemetry.mode_transitions {
        println!(
            "t = {:6.1} s: {} -> {}",
            record.time_s, record.from_mode, record.to_mode
        );
    }

    println!("\n--- Pointing report (+Z body axis vs commanded attitude) ---");
    println!("Mean error        : {:.6} rad", pointing.mean_rad);
    println!("RMS error         : {:.6} rad", pointing.rms_rad);
    println!("P95 error         : {:.6} rad", pointing.p95_rad);
    println!("Max error         : {:.6} rad", pointing.max_rad);
    if let Some(fraction) = pointing.compliant_fraction {
        println!("Within 0.02 rad   : {:.1}%", 100.0 * fraction);
    }

    println!("\n--- Slew agility report ---");
    for slew in &agility.slews {
        println!(
            "t = {:6.1} s: {:>13} -> {:<16} angle = {:.4} rad, first entry = {}, settled = {}, peak rate = {:.5} rad/s, peak torque = {}",
            slew.start_time_s,
            slew.from_mode,
            slew.to_mode,
            slew.commanded_angle_rad,
            format_optional_seconds(slew.time_to_first_entry_s),
            format_optional_seconds(slew.settle_time_s),
            slew.peak_rate_rad_s,
            format_optional_torque(slew.peak_torque_nm),
        );
    }

    let plot_path = Path::new(PLOT_RELATIVE_PATH);
    write_svg_plot(plot_path, telemetry, &pointing_series)?;
    println!("\nPlot written      : {}", plot_path.display());
    println!(
        "Peak body rate    : {:.6} rad/s",
        telemetry
            .omega_true_b_rad_s
            .iter()
            .copied()
            .map(norm3)
            .fold(0.0, f64::max)
    );
    println!(
        "Final wheel RSS   : {:.6} N*m*s",
        wheel_momentum_rss(telemetry).last().copied().unwrap_or(0.0)
    );

    Ok(())
}

fn format_optional_seconds(value: Option<f64>) -> String {
    value
        .map(|seconds| format!("{seconds:.1} s"))
        .unwrap_or_else(|| "not reached".to_string())
}

fn format_optional_torque(value: Option<f64>) -> String {
    value
        .map(|torque| format!("{torque:.5} N*m"))
        .unwrap_or_else(|| "absent".to_string())
}

fn write_svg_plot(
    path: &Path,
    telemetry: &AdcsTelemetryView,
    pointing_series: &[native_core::analysis::adcs::PointingSample],
) -> Result<(), Box<dyn Error>> {
    let times = &telemetry.times_s;
    if times.len() != pointing_series.len() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            "plot input length mismatch between telemetry and pointing samples",
        )
        .into());
    }

    let pointing_mrad: Vec<f64> = pointing_series
        .iter()
        .map(|sample| 1000.0 * sample.total_error_rad)
        .collect();
    let momentum_rss = wheel_momentum_rss(telemetry);

    let svg = build_svg(
        times,
        &pointing_mrad,
        &momentum_rss,
        &telemetry.mode_transitions,
    )?;
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    fs::write(path, svg)?;
    Ok(())
}

fn build_svg(
    times_s: &[f64],
    pointing_mrad: &[f64],
    momentum_rss_nms: &[f64],
    transitions: &[ModeTransitionRecord],
) -> Result<String, Box<dyn Error>> {
    if times_s.is_empty() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            "cannot plot an empty time series",
        )
        .into());
    }
    if pointing_mrad.len() != times_s.len() || momentum_rss_nms.len() != times_s.len() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            "plot series must have the same length as the time axis",
        )
        .into());
    }

    let top = Panel {
        x: 82.0,
        y: 70.0,
        w: 820.0,
        h: 210.0,
    };
    let bottom = Panel {
        x: 82.0,
        y: 350.0,
        w: 820.0,
        h: 210.0,
    };
    let time_range = expand_range(range(times_s), 0.02);
    let pointing_range = expand_range((0.0, max_value(pointing_mrad)), 0.12);
    let momentum_range = expand_range((0.0, max_value(momentum_rss_nms)), 0.12);

    let mut svg = String::new();
    write!(
        &mut svg,
        r##"<svg xmlns="http://www.w3.org/2000/svg" width="980" height="640" viewBox="0 0 980 640">
  <rect width="980" height="640" fill="#fbfbfd"/>
  <text x="490" y="30" text-anchor="middle" font-family="sans-serif" font-size="22" font-weight="700">ADCS mode timeline with eigenaxis slew shaping</text>
  <text x="490" y="54" text-anchor="middle" font-family="sans-serif" font-size="13" fill="#555">Vertical markers show guidance mode transitions recorded by native-core telemetry.</text>
"##
    )?;
    draw_panel(
        &mut svg,
        top,
        time_range,
        pointing_range,
        "Pointing error vs commanded attitude",
        "time (s)",
        "error (mrad)",
    )?;
    draw_panel(
        &mut svg,
        bottom,
        time_range,
        momentum_range,
        "Reaction wheel momentum RSS",
        "time (s)",
        "RSS (N*m*s)",
    )?;
    draw_transition_markers(&mut svg, top, time_range, transitions)?;
    draw_transition_markers(&mut svg, bottom, time_range, transitions)?;
    draw_polyline(
        &mut svg,
        top,
        time_range,
        pointing_range,
        times_s,
        pointing_mrad,
        "#2563eb",
    )?;
    draw_polyline(
        &mut svg,
        bottom,
        time_range,
        momentum_range,
        times_s,
        momentum_rss_nms,
        "#dc2626",
    )?;
    write!(
        &mut svg,
        r##"
  <g font-family="sans-serif" font-size="13">
    <line x1="742" y1="596" x2="782" y2="596" stroke="#2563eb" stroke-width="3"/>
    <text x="790" y="600" fill="#222">pointing error</text>
    <line x1="742" y1="618" x2="782" y2="618" stroke="#dc2626" stroke-width="3"/>
    <text x="790" y="622" fill="#222">wheel momentum RSS</text>
  </g>
</svg>
"##
    )?;
    Ok(svg)
}

#[derive(Clone, Copy)]
struct Panel {
    x: f64,
    y: f64,
    w: f64,
    h: f64,
}

fn draw_panel(
    svg: &mut String,
    panel: Panel,
    x_range: (f64, f64),
    y_range: (f64, f64),
    title: &str,
    x_label: &str,
    y_label: &str,
) -> Result<(), Box<dyn Error>> {
    write!(
        svg,
        r##"
  <g font-family="sans-serif">
    <text x="{title_x:.1}" y="{title_y:.1}" text-anchor="middle" font-size="16" font-weight="700" fill="#222">{title}</text>
    <rect x="{x:.1}" y="{y:.1}" width="{w:.1}" height="{h:.1}" fill="#fff" stroke="#d4d4d8"/>
"##,
        title_x = panel.x + panel.w / 2.0,
        title_y = panel.y - 16.0,
        title = escape_xml(title),
        x = panel.x,
        y = panel.y,
        w = panel.w,
        h = panel.h,
    )?;

    for i in 0..=4 {
        let f = i as f64 / 4.0;
        let x = panel.x + f * panel.w;
        let value = x_range.0 + f * (x_range.1 - x_range.0);
        write!(
            svg,
            r##"
    <line x1="{x:.1}" y1="{y1:.1}" x2="{x:.1}" y2="{y2:.1}" stroke="#e5e7eb"/>
    <text x="{x:.1}" y="{label_y:.1}" text-anchor="middle" font-size="11" fill="#555">{value:.0}</text>
"##,
            x = x,
            y1 = panel.y,
            y2 = panel.y + panel.h,
            label_y = panel.y + panel.h + 18.0,
            value = value,
        )?;
    }

    for i in 0..=4 {
        let f = i as f64 / 4.0;
        let y = panel.y + panel.h - f * panel.h;
        let value = y_range.0 + f * (y_range.1 - y_range.0);
        write!(
            svg,
            r##"
    <line x1="{x1:.1}" y1="{y:.1}" x2="{x2:.1}" y2="{y:.1}" stroke="#e5e7eb"/>
    <text x="{label_x:.1}" y="{label_y:.1}" text-anchor="end" font-size="11" fill="#555">{value:.2}</text>
"##,
            x1 = panel.x,
            x2 = panel.x + panel.w,
            y = y,
            label_x = panel.x - 10.0,
            label_y = y + 4.0,
            value = value,
        )?;
    }

    write!(
        svg,
        r##"
    <text x="{x_label_x:.1}" y="{x_label_y:.1}" text-anchor="middle" font-size="12" fill="#333">{x_label}</text>
    <text transform="translate({y_label_x:.1} {y_label_y:.1}) rotate(-90)" text-anchor="middle" font-size="12" fill="#333">{y_label}</text>
  </g>
"##,
        x_label_x = panel.x + panel.w / 2.0,
        x_label_y = panel.y + panel.h + 42.0,
        x_label = escape_xml(x_label),
        y_label_x = panel.x - 58.0,
        y_label_y = panel.y + panel.h / 2.0,
        y_label = escape_xml(y_label),
    )?;
    Ok(())
}

fn draw_transition_markers(
    svg: &mut String,
    panel: Panel,
    time_range: (f64, f64),
    transitions: &[ModeTransitionRecord],
) -> Result<(), Box<dyn Error>> {
    for transition in transitions {
        let x = map_x(transition.time_s, time_range, panel);
        let label = format!("{} -> {}", transition.from_mode, transition.to_mode);
        write!(
            svg,
            r##"
  <g font-family="sans-serif">
    <line x1="{x:.1}" y1="{y1:.1}" x2="{x:.1}" y2="{y2:.1}" stroke="#7c3aed" stroke-width="1.5" stroke-dasharray="5 4"/>
    <text x="{text_x:.1}" y="{text_y:.1}" transform="rotate(-35 {text_x:.1} {text_y:.1})" font-size="10" fill="#5b21b6">{label}</text>
  </g>
"##,
            x = x,
            y1 = panel.y,
            y2 = panel.y + panel.h,
            text_x = x + 5.0,
            text_y = panel.y + 13.0,
            label = escape_xml(&label),
        )?;
    }
    Ok(())
}

fn draw_polyline(
    svg: &mut String,
    panel: Panel,
    x_range: (f64, f64),
    y_range: (f64, f64),
    xs: &[f64],
    ys: &[f64],
    color: &str,
) -> Result<(), Box<dyn Error>> {
    let mut points = String::new();
    for (&x_value, &y_value) in xs.iter().zip(ys) {
        write!(
            &mut points,
            "{:.2},{:.2} ",
            map_x(x_value, x_range, panel),
            map_y(y_value, y_range, panel)
        )?;
    }
    write!(
        svg,
        r##"  <polyline points="{points}" fill="none" stroke="{color}" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/>
"##
    )?;
    Ok(())
}

fn wheel_momentum_rss(view: &AdcsTelemetryView) -> Vec<f64> {
    if view.wheel_count == 0 || view.wheel_momentum_nms.is_empty() {
        return vec![0.0; view.times_s.len()];
    }
    view.wheel_momentum_nms
        .chunks_exact(view.wheel_count)
        .map(|row| row.iter().map(|h| h * h).sum::<f64>().sqrt())
        .collect()
}

fn map_x(value: f64, range: (f64, f64), panel: Panel) -> f64 {
    panel.x + (value - range.0) / (range.1 - range.0) * panel.w
}

fn map_y(value: f64, range: (f64, f64), panel: Panel) -> f64 {
    panel.y + panel.h - (value - range.0) / (range.1 - range.0) * panel.h
}

fn range(values: &[f64]) -> (f64, f64) {
    values
        .iter()
        .copied()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(min, max), value| {
            (min.min(value), max.max(value))
        })
}

fn max_value(values: &[f64]) -> f64 {
    values.iter().copied().fold(0.0, f64::max)
}

fn expand_range((min, max): (f64, f64), pad_fraction: f64) -> (f64, f64) {
    let span = max - min;
    if span.abs() <= f64::EPSILON {
        let pad = min.abs().max(1.0) * pad_fraction;
        (min - pad, max + pad)
    } else {
        let pad = span * pad_fraction;
        (min - pad, max + pad)
    }
}

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn escape_xml(input: &str) -> String {
    input
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}
