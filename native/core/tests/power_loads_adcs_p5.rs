//! P5 ADCS actuator load-source integration tests.
//!
//! OWNER: p5-adcs-source. Compiles as a separate crate: only `pub`
//! items of native-core are reachable, so it locks the P5 re-export
//! wiring alongside the frozen semantics:
//!
//! - wheel electrical power `P = |τ·ω| / η_motor + P_idle` with the
//!   wheel rate DERIVED from momentum (ω = h / J — no wheel-speed
//!   telemetry channel exists) and the `abs()` regenerative-braking
//!   clamp (regen NOT credited, plan-frozen);
//! - MTQ closed form `P = (m / k)² · R` fed by the explicit
//!   `MtqDipoleSeries` (no telemetry dipole channel — scoped deferral);
//! - ZOH resampling onto the march grid with 0.0 W outside the source
//!   spans;
//! - full determinism (bit-identical replay, no RNG).

use native_core::{
    analysis::adcs::AdcsTelemetryView,
    mission::attitude::{
        MagnetorquerSpec, MtqElectricalSpec, ReactionWheelSpec, WheelElectricalSpec,
    },
    power::{AdcsActuatorSource, MarchGrid, MtqDipoleSeries, mtq_coil_power_w},
};

const IDENTITY_QUAT: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

/// Well-formed telemetry view over `times_s` with `wheel_count` wheels
/// and the given sample-major flat wheel channels; unused optional
/// channels stay empty (absent).
fn wheel_view(
    times_s: Vec<f64>,
    wheel_count: usize,
    wheel_momentum_nms: Vec<f64>,
    wheel_torque_nm: Vec<f64>,
) -> AdcsTelemetryView {
    let n = times_s.len();
    AdcsTelemetryView {
        times_s,
        q_true_bi: vec![IDENTITY_QUAT; n],
        q_ref_bi: vec![IDENTITY_QUAT; n],
        omega_true_b_rad_s: vec![[0.0; 3]; n],
        wheel_count,
        wheel_momentum_nms,
        wheel_torque_nm,
        ..Default::default()
    }
}

/// Telemetry view with no wheel channels (MTQ-only sources).
fn wheelless_view(times_s: Vec<f64>) -> AdcsTelemetryView {
    wheel_view(times_s, 0, Vec::new(), Vec::new())
}

fn wheel_spec(name: &str, rotor_inertia_kg_m2: f64) -> ReactionWheelSpec {
    ReactionWheelSpec::new(name, [1.0, 0.0, 0.0], 0.1, 1.0, rotor_inertia_kg_m2)
        .expect("test wheel spec should build")
}

fn wheel_spec_electrical(
    name: &str,
    rotor_inertia_kg_m2: f64,
    motor_efficiency: f64,
    idle_power_w: f64,
) -> ReactionWheelSpec {
    wheel_spec(name, rotor_inertia_kg_m2)
        .with_electrical(
            WheelElectricalSpec::new(motor_efficiency, idle_power_w)
                .expect("test wheel electrical spec should build"),
        )
        .expect("attaching wheel electrical params should validate")
}

fn mtq_spec(name: &str) -> MagnetorquerSpec {
    MagnetorquerSpec::new(name, [0.0, 0.0, 1.0], 5.0).expect("test mtq spec should build")
}

fn mtq_spec_electrical(
    name: &str,
    moment_constant_a_m2_per_a: f64,
    resistance_ohm: f64,
) -> MagnetorquerSpec {
    mtq_spec(name)
        .with_electrical(
            MtqElectricalSpec::new(moment_constant_a_m2_per_a, resistance_ohm)
                .expect("test mtq electrical spec should build"),
        )
        .expect("attaching mtq electrical params should validate")
}

/// Spin-up fixture shared by cases (a) and (b): one wheel, J = 0.05,
/// constant torque `torque_nm` over times 0..=10 s step 1 s, momentum
/// h(t) = 0.02·t (spin-up from rest at |τ| = 0.02), η = 0.8,
/// idle 1.5 W.
fn spinup_source(torque_nm: f64) -> AdcsActuatorSource {
    let times_s: Vec<f64> = (0..11).map(|i| i as f64).collect();
    let momentum: Vec<f64> = times_s.iter().map(|t| 0.02 * t).collect();
    let torque = vec![torque_nm; times_s.len()];
    let view = wheel_view(times_s, 1, momentum, torque);
    let wheels = vec![wheel_spec_electrical("rw-a", 0.05, 0.8, 1.5)];
    AdcsActuatorSource::new(view, wheels, Vec::new(), None).expect("spin-up source should validate")
}

fn assert_rel_close(actual: f64, expected: f64, rel_tol: f64, what: &str) {
    let scale = expected.abs().max(1.0);
    assert!(
        (actual - expected).abs() <= rel_tol * scale,
        "{what}: actual {actual} vs expected {expected} beyond {rel_tol} relative"
    );
}

// ---------------------------------------------------------------------------
// (a) PLAN KEY TEST: wheel spin-up analytic case — P(t) linear.
// ---------------------------------------------------------------------------

#[test]
fn a_wheel_spinup_constant_torque_power_is_linear() {
    let source = spinup_source(0.02);
    let grid = MarchGrid::new(0.0, 1.0, 11).expect("grid should build");
    let channel = source.evaluate(&grid).expect("evaluate should succeed");
    assert_eq!(channel.len(), 11);

    // Analytic: P(t) = idle + τ²·t / (J·η) = 1.5 + (0.02²·t)/(0.05·0.8)
    //                = 1.5 + 0.01·t (LINEAR in t).
    for (j, &power_w) in channel.iter().enumerate() {
        let t_j = j as f64;
        let expected = 1.5 + 0.01 * t_j;
        assert_rel_close(power_w, expected, 1e-12, "spin-up power sample");
    }

    // Exact linearity: consecutive differences constant within 1e-12
    // absolute.
    let first_diff = channel[1] - channel[0];
    for j in 1..channel.len() - 1 {
        let diff = channel[j + 1] - channel[j];
        assert!(
            (diff - first_diff).abs() <= 1e-12,
            "spin-up power must be exactly linear: diff at {j} is {diff} vs {first_diff}"
        );
    }
}

// ---------------------------------------------------------------------------
// (b) Regenerative-braking clamp: braking draws the same power.
// ---------------------------------------------------------------------------

#[test]
fn b_regen_braking_clamp_gives_bitwise_identical_power() {
    let spinup = spinup_source(0.02);
    let braking = spinup_source(-0.02);
    let grid = MarchGrid::new(0.0, 1.0, 11).expect("grid should build");
    let spinup_channel = spinup.evaluate(&grid).expect("evaluate should succeed");
    let braking_channel = braking.evaluate(&grid).expect("evaluate should succeed");
    assert_eq!(spinup_channel.len(), braking_channel.len());
    for (j, (a, b)) in spinup_channel.iter().zip(&braking_channel).enumerate() {
        // Bitwise: the abs() clamp charges braking exactly like spin-up
        // (regen NOT credited — plan-frozen v1).
        assert_eq!(
            a.to_bits(),
            b.to_bits(),
            "sample {j}: braking power {b} must be bitwise equal to spin-up power {a}"
        );
    }
}

// ---------------------------------------------------------------------------
// (c) Params-present rule: a wheel without electrical params
//     contributes 0.0 W.
// ---------------------------------------------------------------------------

#[test]
fn c_wheel_without_electrical_params_contributes_nothing() {
    let times_s: Vec<f64> = (0..6).map(|i| i as f64).collect();
    let n = times_s.len();
    // Two wheels, sample-major flat: wheel 0 spins up at τ = 0.02,
    // wheel 1 carries different (nonzero) data that must NOT count.
    let mut momentum = Vec::with_capacity(n * 2);
    let mut torque = Vec::with_capacity(n * 2);
    for t in &times_s {
        momentum.push(0.02 * t); // wheel 0
        momentum.push(0.5); // wheel 1 (ignored)
        torque.push(0.02); // wheel 0
        torque.push(0.07); // wheel 1 (ignored)
    }
    let view = wheel_view(times_s, 2, momentum, torque);
    let wheels = vec![
        wheel_spec_electrical("rw-a", 0.05, 0.8, 1.5),
        wheel_spec("rw-bare", 0.05), // no electrical params
    ];
    let source =
        AdcsActuatorSource::new(view, wheels, Vec::new(), None).expect("source should validate");
    let grid = MarchGrid::new(0.0, 1.0, 6).expect("grid should build");
    let channel = source.evaluate(&grid).expect("evaluate should succeed");
    for (j, &power_w) in channel.iter().enumerate() {
        let expected = 1.5 + 0.01 * j as f64; // wheel 0 only
        assert_rel_close(power_w, expected, 1e-12, "params-present mixed sample");
    }
}

// ---------------------------------------------------------------------------
// (d) Construction rejections.
// ---------------------------------------------------------------------------

fn simple_wheel_view(n: usize) -> AdcsTelemetryView {
    let times_s: Vec<f64> = (0..n).map(|i| i as f64).collect();
    wheel_view(times_s, 1, vec![0.1; n], vec![0.01; n])
}

#[test]
fn d_rejects_wheels_len_mismatch_vs_wheel_count() {
    let view = simple_wheel_view(4); // wheel_count == 1
    let wheels = vec![
        wheel_spec_electrical("rw-a", 0.05, 0.8, 1.5),
        wheel_spec_electrical("rw-b", 0.05, 0.8, 1.5),
    ];
    let err = AdcsActuatorSource::new(view, wheels, Vec::new(), None)
        .expect_err("wheel count mismatch must be rejected");
    assert!(
        err.to_string().contains("wheel_count"),
        "message must name wheel_count: {err}"
    );
}

#[test]
fn d_rejects_wheels_with_absent_wheel_channels() {
    // wheel_count = 1 but both wheel channels absent (empty) — a valid
    // view on its own, but useless for the wheel power path.
    let times_s: Vec<f64> = (0..4).map(|i| i as f64).collect();
    let view = wheel_view(times_s, 1, Vec::new(), Vec::new());
    let wheels = vec![wheel_spec_electrical("rw-a", 0.05, 0.8, 1.5)];
    let err = AdcsActuatorSource::new(view, wheels, Vec::new(), None)
        .expect_err("absent wheel channels must be rejected");
    assert!(
        err.to_string().contains("wheel_momentum_nms"),
        "message must name the missing channel: {err}"
    );
}

#[test]
fn d_rejects_source_with_no_contributing_path() {
    let view = simple_wheel_view(4);
    let wheels = vec![wheel_spec("rw-bare", 0.05)]; // no electrical params
    let err = AdcsActuatorSource::new(view, wheels, Vec::new(), None)
        .expect_err("a source with no electrical params must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("no electrical parameters") && message.contains("should be omitted"),
        "message must say the source has no electrical parameters and should be \
         omitted: {message}"
    );
}

#[test]
fn d_rejects_non_uniform_telemetry_times_naming_index() {
    let times_s = vec![0.0, 1.0, 2.5, 3.5];
    let n = times_s.len();
    let view = wheel_view(times_s, 1, vec![0.1; n], vec![0.01; n]);
    let wheels = vec![wheel_spec_electrical("rw-a", 0.05, 0.8, 1.5)];
    let err = AdcsActuatorSource::new(view, wheels, Vec::new(), None)
        .expect_err("non-uniform telemetry times must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("uniform") && message.contains("index 2"),
        "message must name the non-uniform step index: {message}"
    );
}

#[test]
fn d_rejects_single_sample_telemetry() {
    let view = wheel_view(vec![0.0], 1, vec![0.1], vec![0.01]);
    let wheels = vec![wheel_spec_electrical("rw-a", 0.05, 0.8, 1.5)];
    let err = AdcsActuatorSource::new(view, wheels, Vec::new(), None)
        .expect_err("single-sample telemetry must be rejected");
    assert!(
        err.to_string().contains("at least 2"),
        "message must require at least 2 samples: {err}"
    );
}

#[test]
fn d_wheel_path_accepts_uniform_product_rule_telemetry_at_fractional_et_epoch() {
    // Regression lock for the epoch-ulp defect: real ADCS runs record
    // times via the frozen product rule fl(start + i * dt) at absolute
    // et epochs with SPICE/UTC-derived FRACTIONAL starts, so the
    // consecutive differences of a genuinely uniform grid jitter at
    // the epoch ulp (~1.19e-7 s near et = 8e8 s). The wheel-path
    // uniformity check must still accept them, and the derived
    // telemetry step must be clean enough for ZOH resampling.
    let start = 806456123.183_922_4_f64;
    let step = 0.1_f64;
    let n = 64;
    let times_s: Vec<f64> = (0..n).map(|i| start + i as f64 * step).collect();
    // Mutation guard: the fixture actually exercises the ulp regime —
    // at least one consecutive difference deviates from the step by
    // more than the bare 1e-9-relative tolerance that used to reject
    // this telemetry.
    let worst = times_s
        .windows(2)
        .map(|w| ((w[1] - w[0]) - step).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        worst > 1e-9 * step,
        "fixture must exercise the epoch-ulp regime (worst deviation {worst})"
    );

    // Constant momentum 0.05 with J = 0.05 gives ω = 1 rad/s; with
    // η = 1 and idle 0 the power equals |τ| = 0.01 W at every covered
    // sample.
    let view = wheel_view(times_s, 1, vec![0.05; n], vec![0.01; n]);
    let wheels = vec![wheel_spec_electrical("rw-a", 0.05, 1.0, 0.0)];
    let source = AdcsActuatorSource::new(view, wheels, Vec::new(), None)
        .expect("genuinely uniform et-epoch telemetry must be accepted");

    // A march grid co-extensive with the telemetry grid stays fully in
    // span: every sample reads the constant wheel power.
    let grid = MarchGrid::new(start, step, n).expect("grid should build");
    let channel = source.evaluate(&grid).expect("evaluate should succeed");
    for (i, &power_w) in channel.iter().enumerate() {
        assert_rel_close(power_w, 0.01, 1e-12, &format!("et-epoch wheel sample {i}"));
    }
}

#[test]
fn d_mtq_only_source_places_no_grid_requirements_on_telemetry_times() {
    // The MTQ path resamples the MtqDipoleSeries' OWN grid and never
    // touches the telemetry times, so an MTQ-only source must accept
    // single-sample and non-uniform attitude telemetry (event-driven
    // ADCS logging) that the wheel path would reject.
    let magnetorquers = vec![mtq_spec_electrical("mtq-a", 1.2, 25.0)];
    let series =
        MtqDipoleSeries::new(0.0, 1.0, 1, vec![0.6, 0.6, 0.6]).expect("series should build");
    let grid = MarchGrid::new(0.0, 1.0, 4).expect("grid should build");
    // Samples 0..=2 sit inside the series span at 6.25 W each
    // (I = 0.6/1.2 = 0.5 A, P = 0.25·25); sample 3 is past the last
    // covered step -> exactly 0.0 W.
    let expected = vec![6.25, 6.25, 6.25, 0.0];

    // (a) single-sample telemetry.
    let single = wheelless_view(vec![5.0]);
    let source = AdcsActuatorSource::new(
        single,
        Vec::new(),
        magnetorquers.clone(),
        Some(series.clone()),
    )
    .expect("MTQ-only source must accept single-sample telemetry");
    assert_eq!(
        source.evaluate(&grid).expect("evaluate should succeed"),
        expected
    );

    // (b) non-uniform telemetry.
    let non_uniform = wheelless_view(vec![0.0, 1.0, 2.5, 3.5]);
    let source = AdcsActuatorSource::new(non_uniform, Vec::new(), magnetorquers, Some(series))
        .expect("MTQ-only source must accept non-uniform telemetry");
    assert_eq!(
        source.evaluate(&grid).expect("evaluate should succeed"),
        expected
    );
}

#[test]
fn d_rejects_magnetorquers_without_dipole_series() {
    let view = simple_wheel_view(4);
    let wheels = vec![wheel_spec_electrical("rw-a", 0.05, 0.8, 1.5)];
    let magnetorquers = vec![mtq_spec_electrical("mtq-a", 1.2, 25.0)];
    let err = AdcsActuatorSource::new(view, wheels, magnetorquers, None)
        .expect_err("magnetorquers without a dipole series must be rejected");
    assert!(
        err.to_string().contains("MtqDipoleSeries"),
        "message must name the missing dipole series: {err}"
    );
}

#[test]
fn d_rejects_series_coil_lacking_electrical_params_naming_coil() {
    let view = wheelless_view(vec![0.0, 1.0, 2.0]);
    let magnetorquers = vec![
        mtq_spec_electrical("mtq-a", 1.2, 25.0),
        mtq_spec("mtq-bare"), // coil 1: no electrical params
    ];
    let series = MtqDipoleSeries::new(0.0, 1.0, 2, vec![0.1; 6]).expect("test series should build");
    let err = AdcsActuatorSource::new(view, Vec::new(), magnetorquers, Some(series))
        .expect_err("a series coil without electrical params must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("mtq-bare") && message.contains("coil 1"),
        "message must name the offending coil: {message}"
    );
}

#[test]
fn d_rejects_series_coil_count_mismatch() {
    let view = wheelless_view(vec![0.0, 1.0, 2.0]);
    let magnetorquers = vec![mtq_spec_electrical("mtq-a", 1.2, 25.0)];
    let series = MtqDipoleSeries::new(0.0, 1.0, 2, vec![0.1; 6]).expect("test series should build");
    let err = AdcsActuatorSource::new(view, Vec::new(), magnetorquers, Some(series))
        .expect_err("magnetorquer/coil count mismatch must be rejected");
    assert!(
        err.to_string().contains("coil_count"),
        "message must name coil_count: {err}"
    );
}

// ---------------------------------------------------------------------------
// (e) PLAN KEY TEST: MTQ closed form.
// ---------------------------------------------------------------------------

#[test]
fn e_mtq_closed_form_exact_on_dyadic_values() {
    // I = m/k = 0.6/1.2 = 0.5 A; P = I²·R = 0.25·25 = 6.25 W — all
    // dyadic, so the closed form is EXACT.
    assert_eq!(mtq_coil_power_w(0.6, 1.2, 25.0), 6.25);
    // Zero dipole draws exactly nothing.
    assert_eq!(mtq_coil_power_w(0.0, 1.2, 25.0), 0.0);
}

#[test]
fn e_two_coil_series_sums_the_closed_forms() {
    let view = wheelless_view(vec![0.0, 1.0, 2.0]);
    let magnetorquers = vec![
        mtq_spec_electrical("mtq-a", 1.2, 25.0),
        mtq_spec_electrical("mtq-b", 2.0, 8.0),
    ];
    // Three samples, sample-major flat [m_a, m_b] per sample; the last
    // sample commands zero dipole on both coils.
    let dipoles = vec![0.6, 1.0, 0.6, 1.0, 0.0, 0.0];
    let series = MtqDipoleSeries::new(0.0, 1.0, 2, dipoles).expect("series should build");
    let source = AdcsActuatorSource::new(view, Vec::new(), magnetorquers, Some(series))
        .expect("MTQ source should validate");
    let grid = MarchGrid::new(0.0, 1.0, 3).expect("grid should build");
    let channel = source.evaluate(&grid).expect("evaluate should succeed");

    let expected = mtq_coil_power_w(0.6, 1.2, 25.0) + mtq_coil_power_w(1.0, 2.0, 8.0);
    assert_rel_close(channel[0], expected, 1e-12, "two-coil sample 0");
    assert_rel_close(channel[1], expected, 1e-12, "two-coil sample 1");
    // Zero dipole on every coil gives exactly 0.0 W.
    assert_eq!(channel[2], 0.0);
}

// ---------------------------------------------------------------------------
// (f) ZOH resampling of the telemetry grid onto the march grid.
// ---------------------------------------------------------------------------

/// One-wheel fixture whose power directly reveals the telemetry sample
/// read: constant momentum 0.05 with J = 0.05 gives ω = 1 rad/s, and
/// with η = 1, idle = 0 the power equals |τ_j| — the per-sample torque.
fn zoh_probe_source() -> AdcsActuatorSource {
    let times_s = vec![100.0, 102.0, 104.0, 106.0, 108.0]; // step 2 s
    let torque = vec![0.01, 0.02, 0.03, 0.04, 0.05];
    let momentum = vec![0.05; 5];
    let view = wheel_view(times_s, 1, momentum, torque);
    let wheels = vec![wheel_spec_electrical("rw-a", 0.05, 1.0, 0.0)];
    AdcsActuatorSource::new(view, wheels, Vec::new(), None).expect("source should validate")
}

#[test]
fn f_zoh_resampling_reads_the_covering_telemetry_sample() {
    let source = zoh_probe_source();
    // Grid step 1 s starting 1 s after the telemetry start; telemetry
    // sample j covers [100 + 2j, 102 + 2j), last covered instant is
    // just below 110.
    let grid = MarchGrid::new(101.0, 1.0, 12).expect("grid should build");
    let channel = source.evaluate(&grid).expect("evaluate should succeed");
    // Hand-checked mapping (grid time -> telemetry sample -> τ):
    // 101→0, 102→1, 103→1, 104→2, 105→2, 106→3, 107→3, 108→4, 109→4,
    // then 110/111/112 are past the final covered step -> exactly 0.0.
    let expected = [
        0.01, 0.02, 0.02, 0.03, 0.03, 0.04, 0.04, 0.05, 0.05, 0.0, 0.0, 0.0,
    ];
    assert_eq!(channel.len(), expected.len());
    for (i, (&actual, &want)) in channel.iter().zip(&expected).enumerate() {
        assert_rel_close(actual, want, 1e-12, &format!("zoh sample {i}"));
    }
    // Past-the-span samples are EXACTLY zero (no data, not epsilon).
    assert_eq!(channel[9], 0.0);
    assert_eq!(channel[10], 0.0);
    assert_eq!(channel[11], 0.0);
}

#[test]
fn f_grid_samples_before_telemetry_start_are_exactly_zero() {
    let source = zoh_probe_source();
    // Grid starts 1 s BEFORE the telemetry start (100 s).
    let grid = MarchGrid::new(99.0, 1.0, 2).expect("grid should build");
    let channel = source.evaluate(&grid).expect("evaluate should succeed");
    assert_eq!(channel[0], 0.0); // 99 s: before telemetry -> no data
    assert_rel_close(channel[1], 0.01, 1e-12, "sample at telemetry start");
}

// ---------------------------------------------------------------------------
// (g) MtqDipoleSeries validation.
// ---------------------------------------------------------------------------

#[test]
fn g_series_rejects_bad_step_naming_field() {
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let err =
            MtqDipoleSeries::new(0.0, bad, 1, vec![0.1]).expect_err("bad step must be rejected");
        assert!(
            err.to_string().contains("step_s"),
            "message must name step_s: {err}"
        );
    }
}

#[test]
fn g_series_rejects_non_finite_start_naming_field() {
    let err = MtqDipoleSeries::new(f64::NAN, 1.0, 1, vec![0.1])
        .expect_err("non-finite start must be rejected");
    assert!(
        err.to_string().contains("start_et_s"),
        "message must name start_et_s: {err}"
    );
}

#[test]
fn g_series_rejects_zero_coil_count_naming_field() {
    let err =
        MtqDipoleSeries::new(0.0, 1.0, 0, vec![0.1]).expect_err("zero coil_count must be rejected");
    assert!(
        err.to_string().contains("coil_count"),
        "message must name coil_count: {err}"
    );
}

#[test]
fn g_series_rejects_length_not_multiple_of_coil_count() {
    let err = MtqDipoleSeries::new(0.0, 1.0, 2, vec![0.1; 5])
        .expect_err("length not a multiple of coil_count must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("dipole_a_m2") && message.contains("coil_count"),
        "message must name dipole_a_m2 and coil_count: {message}"
    );
}

#[test]
fn g_series_rejects_non_finite_entry_naming_field() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let err = MtqDipoleSeries::new(0.0, 1.0, 2, vec![0.1, bad])
            .expect_err("non-finite dipole entry must be rejected");
        assert!(
            err.to_string().contains("dipole_a_m2[1]"),
            "message must name the offending entry: {err}"
        );
    }
}

#[test]
fn g_series_rejects_empty_data_naming_field() {
    let err =
        MtqDipoleSeries::new(0.0, 1.0, 1, Vec::new()).expect_err("empty data must be rejected");
    assert!(
        err.to_string().contains("dipole_a_m2"),
        "message must name dipole_a_m2: {err}"
    );
}

#[test]
fn g_series_sample_count_and_getters() {
    let series = MtqDipoleSeries::new(8.0e8, 10.0, 3, vec![0.0; 6]).expect("series should build");
    assert_eq!(series.start_et_s(), 8.0e8);
    assert_eq!(series.step_s(), 10.0);
    assert_eq!(series.coil_count(), 3);
    assert_eq!(series.dipole_a_m2().len(), 6);
    assert_eq!(series.sample_count(), 2);
}

// ---------------------------------------------------------------------------
// (h) Determinism: bit-identical replay.
// ---------------------------------------------------------------------------

#[test]
fn h_evaluate_is_bit_identical_across_calls() {
    // Combined wheel + MTQ source so both paths run.
    let times_s: Vec<f64> = (0..8).map(|i| i as f64 * 0.5).collect();
    let n = times_s.len();
    let momentum: Vec<f64> = times_s.iter().map(|t| 0.02 * t).collect();
    let torque = vec![0.02; n];
    let view = wheel_view(times_s, 1, momentum, torque);
    let wheels = vec![wheel_spec_electrical("rw-a", 0.05, 0.8, 1.5)];
    let magnetorquers = vec![mtq_spec_electrical("mtq-a", 1.2, 25.0)];
    let dipoles: Vec<f64> = (0..4).map(|i| 0.1 * i as f64).collect();
    let series = MtqDipoleSeries::new(0.0, 1.0, 1, dipoles).expect("series should build");
    let source = AdcsActuatorSource::new(view, wheels, magnetorquers, Some(series))
        .expect("combined source should validate");

    let grid = MarchGrid::new(-0.5, 0.25, 24).expect("grid should build");
    let first = source.evaluate(&grid).expect("first evaluate");
    let second = source.evaluate(&grid).expect("second evaluate");
    assert_eq!(first.len(), second.len());
    for (i, (a, b)) in first.iter().zip(&second).enumerate() {
        assert_eq!(
            a.to_bits(),
            b.to_bits(),
            "sample {i}: replay must be bit-identical ({a} vs {b})"
        );
    }
}
