//! ADCS Controller Sweep - compare closed-loop pointing across controller gains.
//!
//! Demonstrates:
//!   - Building repeated `AocsComponentRunRequest` values for a gain sweep
//!   - Comparing three quaternion-feedback PD gain scales plus one LQR design
//!   - Running each case through the unified spacecraft `Simulation` service
//!   - Assessing pointing with `analysis::adcs`
//!   - Writing a pure-std SVG plot overlaying pointing error histories
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; SI rotational units (rad, rad/s, N*m, N*m*s).
//!
//! K5: the truth initial-state seeds and truth-segment integrator moved from
//! the FSW request onto the example-side [`AdcsExampleTruth`] lane bundle.
//!
//! Run from `examples/rust` with:
//! `cargo run --example 13_adcs_controller_sweep`
//!
//! Plot output:
//! `target/adcs_controller_sweep.svg`

use std::{error::Error, fmt::Write as _, fs};

use leibniz_examples::{
    AdcsExampleTruth, AocsComponentRunRequest, example_truth_integrator, run_adcs_request,
};
use native_core::{
    adcs::{
        AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig, LqrConfig,
        ModeTimeline, ModeTimelineEntry, PdGains, SensorSuiteSpec, WheelAllocatorConfig,
    },
    analysis::adcs::{
        PointingConfig, PointingReference, PointingSample, assess_pointing, pointing_error_series,
    },
    dynamics::attitude::{
        ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig,
    },
    mission::attitude::{MassProperties, ReactionWheelSpec},
    runtime::rigid_body_layout::RigidBodyLayout,
};

const MU_KM3_S2: f64 = 398600.4418;
const ACCURACY_REQUIREMENT_RAD: f64 = 0.01;
const PLOT_PATH: &str = "target/adcs_controller_sweep.svg";

struct ControllerCase {
    name: &'static str,
    color: &'static str,
    controller: ControllerConfig,
}

struct CaseResult {
    name: &'static str,
    color: &'static str,
    samples: Vec<PointingSample>,
    final_error_rad: f64,
    rms_error_rad: f64,
    max_error_rad: f64,
    peak_wheel_momentum_nms: f64,
    peak_wheel_torque_nm: f64,
    compliant_fraction: Option<f64>,
    accuracy_pass: Option<bool>,
}

fn main() -> Result<(), Box<dyn Error>> {
    let pointing_config = PointingConfig {
        boresight_b: [0.0, 0.0, 1.0],
        reference: PointingReference::CommandedAttitude,
        accuracy_requirement_rad: Some(ACCURACY_REQUIREMENT_RAD),
        stability: None,
    };

    let mut results = Vec::new();
    for case in controller_cases() {
        let ControllerCase {
            name,
            color,
            controller,
        } = case;
        let request = simulation_request(controller)?;
        let response = run_adcs_request(request, simulation_truth())?;
        let pointing = assess_pointing(&response.telemetry, &pointing_config)?;
        let samples = pointing_error_series(&response.telemetry, &pointing_config)?;
        let final_error_rad = samples
            .last()
            .map(|sample| sample.total_error_rad)
            .ok_or_else(|| empty_series_error(name))?;

        results.push(CaseResult {
            name,
            color,
            samples,
            final_error_rad,
            rms_error_rad: pointing.rms_rad,
            max_error_rad: pointing.max_rad,
            peak_wheel_momentum_nms: peak_abs(&response.telemetry.wheel_momentum_nms),
            peak_wheel_torque_nm: peak_abs(&response.telemetry.wheel_torque_nm),
            compliant_fraction: pointing.compliant_fraction,
            accuracy_pass: pointing.accuracy_pass,
        });
    }

    write_svg(PLOT_PATH, &results)?;
    print_table(&results);
    println!("\nSVG plot written to {PLOT_PATH}");

    Ok(())
}

fn controller_cases() -> Vec<ControllerCase> {
    vec![
        ControllerCase {
            name: "PD 0.50x",
            color: "#2563eb",
            controller: pd_controller(0.50),
        },
        ControllerCase {
            name: "PD 1.00x",
            color: "#16a34a",
            controller: pd_controller(1.00),
        },
        ControllerCase {
            name: "PD 1.75x",
            color: "#dc2626",
            controller: pd_controller(1.75),
        },
        ControllerCase {
            name: "LQR",
            color: "#7c3aed",
            controller: ControllerConfig::Lqr {
                config: LqrConfig {
                    inertia_b_kg_m2_diag: [10.0, 10.0, 8.0],
                    q_angle_per_rad2: [1.0, 1.0, 1.0],
                    q_rate_s2_per_rad2: [10.0, 10.0, 10.0],
                    r_per_n2m2: [2500.0, 2500.0, 2500.0],
                },
            },
        },
    ]
}

fn pd_controller(scale: f64) -> ControllerConfig {
    let base = PdGains {
        kp_nm_per_rad: [0.02, 0.02, 0.016],
        kd_nms_per_rad: [0.4, 0.4, 0.32],
    };
    ControllerConfig::QuaternionFeedbackPd {
        gains: PdGains {
            kp_nm_per_rad: scale_vec3(base.kp_nm_per_rad, scale),
            kd_nms_per_rad: scale_vec3(base.kd_nms_per_rad, scale),
        },
    }
}

fn simulation_request(
    controller: ControllerConfig,
) -> Result<AocsComponentRunRequest, Box<dyn Error>> {
    let mass_properties = MassProperties::new(
        [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        [0.0, 0.0, 0.0],
    )?;
    let reaction_wheels = vec![
        ReactionWheelSpec::new("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05)?,
        ReactionWheelSpec::new("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05)?,
    ];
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
    let guidance = ModeTimeline::new(vec![ModeTimelineEntry {
        start_s: 0.0,
        mode: GuidanceModeConfig::LvlhHold,
    }])?;

    Ok(AocsComponentRunRequest {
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
    })
}

/// K5: the lane-truth initial-state seeds and truth-segment integrator
/// moved from the FSW request onto the example truth (identical for every
/// controller case).
fn simulation_truth() -> AdcsExampleTruth {
    AdcsExampleTruth {
        q0_bi: [1.0, 0.0, 0.0, 0.0],
        omega0_b_rad_s: [0.01, -0.005, 0.02],
        wheel_momenta0_nms: vec![0.0; 3],
        integrator: example_truth_integrator(),
    }
}

fn print_table(results: &[CaseResult]) {
    println!("=== ADCS controller sweep: LVLH hold pointing ===\n");
    println!(
        "{:<10} {:>12} {:>12} {:>12} {:>13} {:>13} {:>10} {:>7}",
        "case", "final rad", "rms rad", "max rad", "peak h", "peak torque", "within %", "pass"
    );
    println!("{}", "-".repeat(96));
    for result in results {
        let compliant_percent = result
            .compliant_fraction
            .map(|fraction| format!("{:.1}", 100.0 * fraction))
            .unwrap_or_else(|| "n/a".to_string());
        println!(
            "{:<10} {:>12.6} {:>12.6} {:>12.6} {:>13.6} {:>13.6} {:>10} {:>7}",
            result.name,
            result.final_error_rad,
            result.rms_error_rad,
            result.max_error_rad,
            result.peak_wheel_momentum_nms,
            result.peak_wheel_torque_nm,
            compliant_percent,
            pass_label(result.accuracy_pass),
        );
    }
}

fn write_svg(path: &str, results: &[CaseResult]) -> Result<(), Box<dyn Error>> {
    fs::create_dir_all("target")?;

    let width = 960.0;
    let height = 620.0;
    let plot_x = 82.0;
    let plot_y = 58.0;
    let plot_w = 760.0;
    let plot_h = 300.0;
    let bar_y = 438.0;
    let bar_h = 110.0;
    let max_time_s = results
        .iter()
        .filter_map(|result| result.samples.last().map(|sample| sample.time_s))
        .fold(0.0, f64::max)
        .max(1.0);
    let max_error_mrad = nice_upper(
        results
            .iter()
            .flat_map(|result| result.samples.iter())
            .map(|sample| sample.total_error_rad * 1000.0)
            .fold(0.0, f64::max),
    );
    let max_torque_nm = nice_upper(
        results
            .iter()
            .map(|result| result.peak_wheel_torque_nm)
            .fold(0.0, f64::max),
    );

    let mut svg = String::new();
    write!(
        svg,
        r##"<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0}" height="{height:.0}" viewBox="0 0 {width:.0} {height:.0}">
<rect width="100%" height="100%" fill="#ffffff"/>
<text x="32" y="32" font-family="Arial, sans-serif" font-size="22" font-weight="700" fill="#111827">ADCS controller sweep</text>
<text x="32" y="54" font-family="Arial, sans-serif" font-size="13" fill="#4b5563">Pointing error vs commanded LVLH attitude; lower panel shows peak per-wheel torque.</text>
"##
    )?;

    draw_axes(
        &mut svg,
        plot_x,
        plot_y,
        plot_w,
        plot_h,
        "time (s)",
        "pointing error (mrad)",
    )?;
    for tick in 0..=6 {
        let fraction = tick as f64 / 6.0;
        let y = plot_y + plot_h - fraction * plot_h;
        let label = max_error_mrad * fraction;
        write!(
            svg,
            r##"<line x1="{plot_x:.1}" y1="{y:.1}" x2="{:.1}" y2="{y:.1}" stroke="#e5e7eb" stroke-width="1"/>
<text x="{:.1}" y="{:.1}" font-family="Arial, sans-serif" font-size="11" fill="#6b7280" text-anchor="end">{label:.1}</text>
"##,
            plot_x + plot_w,
            plot_x - 8.0,
            y + 4.0,
        )?;
    }
    for tick in 0..=6 {
        let fraction = tick as f64 / 6.0;
        let x = plot_x + fraction * plot_w;
        let label = max_time_s * fraction;
        write!(
            svg,
            r##"<line x1="{x:.1}" y1="{plot_y:.1}" x2="{x:.1}" y2="{:.1}" stroke="#f3f4f6" stroke-width="1"/>
<text x="{x:.1}" y="{:.1}" font-family="Arial, sans-serif" font-size="11" fill="#6b7280" text-anchor="middle">{label:.0}</text>
"##,
            plot_y + plot_h,
            plot_y + plot_h + 18.0,
        )?;
    }

    let requirement_y = y_to_svg(
        ACCURACY_REQUIREMENT_RAD * 1000.0,
        plot_y,
        plot_h,
        max_error_mrad,
    );
    write!(
        svg,
        r##"<line x1="{plot_x:.1}" y1="{requirement_y:.1}" x2="{:.1}" y2="{requirement_y:.1}" stroke="#111827" stroke-width="1" stroke-dasharray="5 5"/>
<text x="{:.1}" y="{:.1}" font-family="Arial, sans-serif" font-size="11" fill="#111827">10 mrad requirement</text>
"##,
        plot_x + plot_w,
        plot_x + plot_w - 128.0,
        requirement_y - 7.0,
    )?;

    for result in results {
        write!(
            svg,
            r#"<polyline fill="none" stroke="{}" stroke-width="2.25" points=""#,
            result.color,
        )?;
        for sample in &result.samples {
            let x = x_to_svg(sample.time_s, plot_x, plot_w, max_time_s);
            let y = y_to_svg(
                sample.total_error_rad * 1000.0,
                plot_y,
                plot_h,
                max_error_mrad,
            );
            write!(svg, "{x:.1},{y:.1} ")?;
        }
        svg.push_str("\"/>\n");
    }

    let legend_x = plot_x + plot_w + 24.0;
    for (index, result) in results.iter().enumerate() {
        let y = plot_y + 24.0 + index as f64 * 24.0;
        write!(
            svg,
            r##"<line x1="{legend_x:.1}" y1="{y:.1}" x2="{:.1}" y2="{y:.1}" stroke="{}" stroke-width="3"/>
<text x="{:.1}" y="{:.1}" font-family="Arial, sans-serif" font-size="12" fill="#111827">{}</text>
"##,
            legend_x + 28.0,
            result.color,
            legend_x + 36.0,
            y + 4.0,
            escape_xml(result.name),
        )?;
    }

    draw_axes(
        &mut svg,
        plot_x,
        bar_y,
        plot_w,
        bar_h,
        "controller case",
        "peak torque (N*m)",
    )?;
    for tick in 0..=4 {
        let fraction = tick as f64 / 4.0;
        let y = bar_y + bar_h - fraction * bar_h;
        let label = max_torque_nm * fraction;
        write!(
            svg,
            r##"<line x1="{plot_x:.1}" y1="{y:.1}" x2="{:.1}" y2="{y:.1}" stroke="#e5e7eb" stroke-width="1"/>
<text x="{:.1}" y="{:.1}" font-family="Arial, sans-serif" font-size="11" fill="#6b7280" text-anchor="end">{label:.3}</text>
"##,
            plot_x + plot_w,
            plot_x - 8.0,
            y + 4.0,
        )?;
    }

    let slot_w = plot_w / results.len().max(1) as f64;
    let bar_w = slot_w * 0.48;
    for (index, result) in results.iter().enumerate() {
        let x = plot_x + slot_w * (index as f64 + 0.5) - bar_w / 2.0;
        let bar_height = if max_torque_nm > 0.0 {
            result.peak_wheel_torque_nm / max_torque_nm * bar_h
        } else {
            0.0
        };
        let y = bar_y + bar_h - bar_height;
        write!(
            svg,
            r##"<rect x="{x:.1}" y="{y:.1}" width="{bar_w:.1}" height="{bar_height:.1}" fill="{}" opacity="0.82"/>
<text x="{:.1}" y="{:.1}" font-family="Arial, sans-serif" font-size="11" fill="#111827" text-anchor="middle">{:.3}</text>
<text x="{:.1}" y="{:.1}" font-family="Arial, sans-serif" font-size="11" fill="#374151" text-anchor="middle">{}</text>
"##,
            result.color,
            x + bar_w / 2.0,
            y - 6.0,
            result.peak_wheel_torque_nm,
            x + bar_w / 2.0,
            bar_y + bar_h + 18.0,
            escape_xml(result.name),
        )?;
    }

    svg.push_str("</svg>\n");
    fs::write(path, svg)?;
    Ok(())
}

fn draw_axes(
    svg: &mut String,
    x: f64,
    y: f64,
    width: f64,
    height: f64,
    x_label: &str,
    y_label: &str,
) -> Result<(), Box<dyn Error>> {
    write!(
        svg,
        r##"<rect x="{x:.1}" y="{y:.1}" width="{width:.1}" height="{height:.1}" fill="#ffffff" stroke="#d1d5db" stroke-width="1"/>
<text x="{:.1}" y="{:.1}" font-family="Arial, sans-serif" font-size="12" fill="#374151" text-anchor="middle">{}</text>
<text x="{:.1}" y="{:.1}" transform="rotate(-90 {:.1} {:.1})" font-family="Arial, sans-serif" font-size="12" fill="#374151" text-anchor="middle">{}</text>
"##,
        x + width / 2.0,
        y + height + 42.0,
        escape_xml(x_label),
        x - 58.0,
        y + height / 2.0,
        x - 58.0,
        y + height / 2.0,
        escape_xml(y_label),
    )?;
    Ok(())
}

fn x_to_svg(time_s: f64, x: f64, width: f64, max_time_s: f64) -> f64 {
    x + time_s / max_time_s * width
}

fn y_to_svg(value: f64, y: f64, height: f64, max_value: f64) -> f64 {
    y + height - value / max_value * height
}

fn nice_upper(value: f64) -> f64 {
    if value > 0.0 { value * 1.12 } else { 1.0 }
}

fn scale_vec3(values: [f64; 3], scale: f64) -> [f64; 3] {
    [values[0] * scale, values[1] * scale, values[2] * scale]
}

fn peak_abs(values: &[f64]) -> f64 {
    values.iter().map(|value| value.abs()).fold(0.0, f64::max)
}

fn pass_label(pass: Option<bool>) -> &'static str {
    match pass {
        Some(true) => "pass",
        Some(false) => "fail",
        None => "n/a",
    }
}

fn empty_series_error(name: &str) -> std::io::Error {
    std::io::Error::new(
        std::io::ErrorKind::InvalidData,
        format!("pointing series for {name} was empty"),
    )
}

fn escape_xml(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}
