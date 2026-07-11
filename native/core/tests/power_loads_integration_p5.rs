//! P5 all-sources load-composition integration test.
//!
//! OWNER: p5-docs-integration (runs after every other P5 package). This
//! is the final P5 package: it composes ALL FIVE `LoadSource` kinds —
//! `Base`, a 2-mode `ModeScheduleSpec`, a `CommsTransmitSource` derived
//! from synthetic `CommsTelemetry` (uniform grid with a DIFFERENT step
//! than the march grid, with a gated sample), an `AdcsActuatorSource`
//! (one wheel with electrical params on a spin-up profile plus a 1-coil
//! `MtqDipoleSeries`), and a `PayloadDutySource` built via
//! `from_payload` — into one `LoadTimeline` on one `MarchGrid`
//! (200 samples, et-scale start 8e8 s, step 10 s), asserting:
//!
//! (a) PLAN KEY TEST full-composition sum identity — at EVERY sample
//!     the total matches the sum of all five per-source channels within
//!     `1e-12 · max(1.0, total)`;
//! (b) every FROZEN channel name (`base`, `modes`, `comms:x-band`,
//!     `adcs_actuators`, `payload:cam`) present exactly once and
//!     reachable via `channel()`;
//! (c) bit-identical replay — compose twice, `f64::to_bits` equality on
//!     every channel, total, and times entry;
//! (d) cross-source quantization consistency — a payload window and a
//!     mode window with IDENTICAL `TimeInterval` endpoints activate the
//!     identical sample-index set (nonzero-mask comparison);
//! (e) the gated comms telemetry sample produces no transmit load on
//!     any march sample whose ZOH step maps into the gated telemetry
//!     step;
//! (f) `LoadTimeline::validate()` passes on the composed result.
//!
//! This file compiles as a separate crate: only `pub` items of
//! native-core are reachable, so it also locks the P5 re-export wiring.

use native_core::{
    analysis::{CommsTelemetry, adcs::AdcsTelemetryView},
    mission::{
        attitude::{MagnetorquerSpec, MtqElectricalSpec, ReactionWheelSpec, WheelElectricalSpec},
        power::LoadSpec,
        spacecraft::PayloadSpec,
    },
    power::{
        AdcsActuatorSource, CommsTransmitSource, LoadSource, LoadTimeline, MarchGrid,
        ModeScheduleSpec, ModeWindow, MtqDipoleSeries, PayloadDutySource, TimeInterval,
    },
};

// ---------------------------------------------------------------------------
// Fixture geometry (all epochs TDB et seconds past J2000, et scale).
// ---------------------------------------------------------------------------

/// March grid start: realistic et scale (ulp of order 1e-7 s).
const GRID_START_ET_S: f64 = 8.0e8;
/// March grid step, s.
const GRID_STEP_S: f64 = 10.0;
/// March grid sample count (about 200 per the plan).
const GRID_SAMPLES: usize = 200;

/// Comms telemetry step, s — deliberately DIFFERENT from the march step.
const TELEMETRY_STEP_S: f64 = 25.0;
/// Comms telemetry sample count.
const TELEMETRY_SAMPLES: usize = 40;
/// The single power-gated telemetry sample (inside the first
/// link-closed run, so the veto visibly splits the transmit energy
/// interval).
const GATED_TELEMETRY_SAMPLE: usize = 10;

/// The IDENTICAL half-open window shared by the science mode and the
/// payload duty cycle (relative to the grid start), for the
/// cross-source quantization consistency check (d).
const SHARED_WINDOW_START_REL_S: f64 = 330.0;
const SHARED_WINDOW_END_REL_S: f64 = 470.0;

fn interval(start_rel_s: f64, end_rel_s: f64) -> TimeInterval {
    TimeInterval::new(GRID_START_ET_S + start_rel_s, GRID_START_ET_S + end_rel_s)
        .expect("test interval should build")
}

fn march_grid() -> MarchGrid {
    MarchGrid::new(GRID_START_ET_S, GRID_STEP_S, GRID_SAMPLES).expect("march grid should build")
}

// ---------------------------------------------------------------------------
// Source fixtures — one per LoadSource kind.
// ---------------------------------------------------------------------------

/// (1) Base: constant 5 W bus load.
fn base_source() -> LoadSource {
    LoadSource::Base { load_w: 5.0 }
}

/// (2) Modes: a 2-mode schedule. `standby` draws exactly 0 W (legal —
/// finite non-negative) and `science` draws 12 W over the SHARED
/// window, so the modes channel's nonzero mask is exactly the shared
/// window's quantized sample set (used by check (d)).
fn mode_source() -> LoadSource {
    let modes = vec![("standby".to_string(), 0.0), ("science".to_string(), 12.0)];
    let schedule = vec![
        ModeWindow::new("standby", interval(0.0, SHARED_WINDOW_START_REL_S))
            .expect("standby window should build"),
        ModeWindow::new(
            "science",
            interval(SHARED_WINDOW_START_REL_S, SHARED_WINDOW_END_REL_S),
        )
        .expect("science window should build"),
    ];
    LoadSource::Modes(ModeScheduleSpec::new(modes, schedule).expect("mode schedule should build"))
}

/// Synthetic comms telemetry on a uniform 25 s grid (DIFFERENT step
/// than the 10 s march grid), et-scale times sharing the grid start.
///
/// `link_closed` is true over samples 8..=14 and 30..=33; the FULL
/// optional C7 power group is present (the group counts as present iff
/// ANY of the five fields is non-empty, and `validate` then requires
/// all four channels at length n — never a partial group) with exactly
/// one gated sample at `GATED_TELEMETRY_SAMPLE` (j = 10, inside the
/// first run). `transmit_gated[j] == true` means power vetoed that
/// whole ZOH step's drain (frozen C7 semantics), never link closure.
fn comms_telemetry_fixture() -> CommsTelemetry {
    let n = TELEMETRY_SAMPLES;
    let times_s: Vec<f64> = (0..n)
        .map(|j| GRID_START_ET_S + j as f64 * TELEMETRY_STEP_S)
        .collect();
    let link_closed: Vec<bool> = (0..n)
        .map(|j| (8..=14).contains(&j) || (30..=33).contains(&j))
        .collect();
    let transmit_gated: Vec<bool> = (0..n).map(|j| j == GATED_TELEMETRY_SAMPLE).collect();
    let telemetry = CommsTelemetry {
        times_s,
        capacity_bits: 1024.0,
        recorder_fill_bits: vec![0.0; n],
        generation_rate_bps: vec![0.0; n],
        downlink_rate_bps: vec![0.0; n],
        margin_db: vec![0.0; n],
        link_closed,
        cumulative_generated_bits: vec![0.0; n],
        cumulative_downlinked_bits: vec![0.0; n],
        cumulative_dropped_bits: vec![0.0; n],
        battery_wh: vec![100.0; n],
        solar_input_w: vec![0.0; n],
        load_w: vec![0.0; n],
        transmit_gated,
        transmit_gate_events: Vec::new(),
        ..CommsTelemetry::default()
    };
    telemetry
        .validate()
        .expect("fixture telemetry must validate");
    telemetry
}

/// (3) CommsTransmit: `x-band` at 40 W (the `LoadSpec` single home)
/// over the telemetry-derived intervals.
fn comms_source() -> LoadSource {
    let loads =
        LoadSpec::new(2.0, vec![("x-band".to_string(), 40.0)]).expect("load spec should build");
    let source = CommsTransmitSource::from_telemetry(&loads, "x-band", &comms_telemetry_fixture())
        .expect("comms transmit source should build");
    LoadSource::CommsTransmit(source)
}

/// (4) AdcsActuators: one wheel (J = 0.05 kg·m², η = 0.8, idle 1.5 W)
/// on a constant-torque spin-up profile (τ = 0.02 N·m, h growing
/// linearly from rest — ω derived as h / J, no wheel-speed channel
/// exists) over a uniform 20 s telemetry grid, plus a 1-coil
/// `MtqDipoleSeries` (k = 1.2 A·m²/A, R = 25 Ω) on its own 50 s grid.
fn adcs_source() -> LoadSource {
    let n = 50;
    let times_s: Vec<f64> = (0..n).map(|j| GRID_START_ET_S + j as f64 * 20.0).collect();
    // Spin-up from rest under constant torque: h_j = τ · (20 s · j).
    let momentum: Vec<f64> = (0..n).map(|j| 0.02 * (20.0 * j as f64) * 0.01).collect();
    let torque = vec![0.02; n];
    let view = AdcsTelemetryView {
        times_s,
        q_true_bi: vec![[1.0, 0.0, 0.0, 0.0]; n],
        q_ref_bi: vec![[1.0, 0.0, 0.0, 0.0]; n],
        omega_true_b_rad_s: vec![[0.0; 3]; n],
        wheel_count: 1,
        wheel_momentum_nms: momentum,
        wheel_torque_nm: torque,
        ..Default::default()
    };
    let wheels = vec![
        ReactionWheelSpec::new("rw-a", [1.0, 0.0, 0.0], 0.1, 1.0, 0.05)
            .expect("wheel spec should build")
            .with_electrical(
                WheelElectricalSpec::new(0.8, 1.5).expect("wheel electrical spec should build"),
            )
            .expect("attaching wheel electrical params should validate"),
    ];
    let magnetorquers = vec![
        MagnetorquerSpec::new("mtq-a", [0.0, 0.0, 1.0], 5.0)
            .expect("mtq spec should build")
            .with_electrical(
                MtqElectricalSpec::new(1.2, 25.0).expect("mtq electrical spec should build"),
            )
            .expect("attaching mtq electrical params should validate"),
    ];
    let dipoles: Vec<f64> = (0..12).map(|k| 0.05 * k as f64).collect();
    let series = MtqDipoleSeries::new(GRID_START_ET_S, 50.0, 1, dipoles)
        .expect("dipole series should build");
    let source = AdcsActuatorSource::new(view, wheels, magnetorquers, Some(series))
        .expect("adcs actuator source should build");
    LoadSource::AdcsActuators(source)
}

/// (5) PayloadDuty via `from_payload` on a `PayloadSpec` with
/// `with_power_w` (25 W over the SHARED window — identical endpoints
/// to the science mode window, for check (d)).
fn payload_source() -> LoadSource {
    let payload = PayloadSpec::new("cam")
        .expect("payload spec should build")
        .with_power_w(25.0)
        .expect("power_w attaches");
    let source = PayloadDutySource::from_payload(
        &payload,
        vec![interval(SHARED_WINDOW_START_REL_S, SHARED_WINDOW_END_REL_S)],
    )
    .expect("from_payload must succeed")
    .expect("source present when power_w is Some");
    LoadSource::PayloadDuty(source)
}

/// All five sources in the frozen declaration order used throughout.
fn all_sources() -> Vec<LoadSource> {
    vec![
        base_source(),
        mode_source(),
        comms_source(),
        adcs_source(),
        payload_source(),
    ]
}

/// The five FROZEN channel names, in source declaration order.
const CHANNEL_NAMES: [&str; 5] = [
    "base",
    "modes",
    "comms:x-band",
    "adcs_actuators",
    "payload:cam",
];

fn composed() -> LoadTimeline {
    LoadTimeline::compose(&march_grid(), &all_sources()).expect("composition must succeed")
}

// ---------------------------------------------------------------------------
// (a) PLAN KEY TEST: full-composition sum identity at every sample.
// ---------------------------------------------------------------------------

#[test]
fn a_full_composition_sum_identity_at_every_sample() {
    let timeline = composed();
    let channels: Vec<&[f64]> = CHANNEL_NAMES
        .iter()
        .map(|name| timeline.channel(name).expect("channel must be present"))
        .collect();
    assert_eq!(timeline.total_w().len(), GRID_SAMPLES);

    for i in 0..GRID_SAMPLES {
        let total = timeline.total_w()[i];
        let sum: f64 = channels.iter().map(|channel| channel[i]).sum();
        assert!(
            (total - sum).abs() <= 1e-12 * total.abs().max(1.0),
            "sample {i}: total {total} vs five-channel sum {sum} beyond 1e-12 relative"
        );
    }

    // Non-vacuity: every one of the five channels contributes a nonzero
    // sample somewhere, so the identity is exercised across all sources.
    for (name, channel) in CHANNEL_NAMES.iter().zip(&channels) {
        assert!(
            channel.iter().any(|&w| w != 0.0),
            "channel '{name}' must contribute at least one nonzero sample"
        );
    }
}

// ---------------------------------------------------------------------------
// (b) FROZEN channel names: present exactly once, channel() lookup works.
// ---------------------------------------------------------------------------

#[test]
fn b_frozen_channel_names_present_exactly_once_and_reachable() {
    let timeline = composed();
    assert_eq!(timeline.channels().len(), CHANNEL_NAMES.len());
    for name in CHANNEL_NAMES {
        let occurrences = timeline
            .channels()
            .iter()
            .filter(|channel| channel.name() == name)
            .count();
        assert_eq!(
            occurrences, 1,
            "frozen channel '{name}' must appear exactly once, got {occurrences}"
        );
        let series = timeline
            .channel(name)
            .unwrap_or_else(|| panic!("channel('{name}') lookup must succeed"));
        assert_eq!(series.len(), GRID_SAMPLES);
    }
    // Declaration order is preserved (frozen left-to-right summation
    // order is over channels in this order).
    let names: Vec<&str> = timeline
        .channels()
        .iter()
        .map(|channel| channel.name())
        .collect();
    assert_eq!(names.as_slice(), CHANNEL_NAMES.as_slice());
}

// ---------------------------------------------------------------------------
// (c) Determinism: bit-identical replay of the whole composition.
// ---------------------------------------------------------------------------

#[test]
fn c_compose_replay_is_bit_identical() {
    let first = composed();
    let second = composed();

    assert_eq!(first.times_s().len(), second.times_s().len());
    for (i, (a, b)) in first.times_s().iter().zip(second.times_s()).enumerate() {
        assert_eq!(
            a.to_bits(),
            b.to_bits(),
            "times_s[{i}] must replay bit-identically"
        );
    }
    assert_eq!(first.total_w().len(), second.total_w().len());
    for (i, (a, b)) in first.total_w().iter().zip(second.total_w()).enumerate() {
        assert_eq!(
            a.to_bits(),
            b.to_bits(),
            "total_w[{i}] must replay bit-identically"
        );
    }
    for name in CHANNEL_NAMES {
        let channel_a = first.channel(name).expect("channel must be present");
        let channel_b = second.channel(name).expect("channel must be present");
        assert_eq!(channel_a.len(), channel_b.len());
        for (i, (a, b)) in channel_a.iter().zip(channel_b).enumerate() {
            assert_eq!(
                a.to_bits(),
                b.to_bits(),
                "channel '{name}' sample {i} must replay bit-identically"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// (d) Cross-source quantization consistency: identical TimeInterval
//     endpoints activate the identical sample-index set.
// ---------------------------------------------------------------------------

#[test]
fn d_identical_windows_quantize_to_identical_sample_sets_across_sources() {
    let timeline = composed();
    // The payload window and the science mode window share IDENTICAL
    // TimeInterval endpoints; standby draws exactly 0 W, so the modes
    // channel's nonzero mask is exactly the science window's quantized
    // sample set. Both sources quantize through the same frozen
    // half-open rule, so the masks must match sample for sample.
    let modes = timeline.channel("modes").expect("modes channel present");
    let payload = timeline
        .channel("payload:cam")
        .expect("payload channel present");
    let modes_mask: Vec<bool> = modes.iter().map(|&w| w != 0.0).collect();
    let payload_mask: Vec<bool> = payload.iter().map(|&w| w != 0.0).collect();
    assert_eq!(
        modes_mask, payload_mask,
        "identical window endpoints must activate the identical sample-index set"
    );
    // Non-vacuity plus the frozen half-open hand check: [330, 470)
    // relative on a 10 s grid covers exactly samples 33..=46 (start
    // node inclusive, end node exclusive).
    let active: Vec<usize> = modes_mask
        .iter()
        .enumerate()
        .filter_map(|(i, &on)| on.then_some(i))
        .collect();
    assert_eq!(active.first(), Some(&33));
    assert_eq!(active.last(), Some(&46));
    assert_eq!(active.len(), 14);
}

// ---------------------------------------------------------------------------
// (e) The gated telemetry sample gates every march sample mapping into
//     its ZOH step.
// ---------------------------------------------------------------------------

#[test]
fn e_gated_telemetry_step_produces_no_transmit_load_on_covered_march_samples() {
    let timeline = composed();
    let comms = timeline
        .channel("comms:x-band")
        .expect("comms channel present");

    // March sample i (time rel = i · 10 s) ZOH-maps into telemetry step
    // j = floor(i · 10 / 25); both grids share the et start epoch, so
    // the relative-offset mapping is exact on this integer-second
    // fixture.
    let mut covered = Vec::new();
    for (i, &load_w) in comms.iter().enumerate() {
        let telemetry_index = (i as f64 * GRID_STEP_S / TELEMETRY_STEP_S).floor() as usize;
        if telemetry_index == GATED_TELEMETRY_SAMPLE {
            assert_eq!(
                load_w, 0.0,
                "march sample {i} maps into the gated telemetry step and must carry no \
                 transmit load, got {load_w}"
            );
            covered.push(i);
        }
    }
    // Non-vacuity: the 25 s telemetry step contains 10 s march samples
    // (rel times 250, 260, 270 → i = 25, 26, 27).
    assert_eq!(covered, vec![25, 26, 27]);

    // The immediately adjacent samples belong to UNgated link-closed
    // telemetry steps and draw the full 40 W — the veto is exactly one
    // telemetry step wide.
    assert_eq!(comms[24], 40.0, "sample 24 (telemetry step 9) stays active");
    assert_eq!(
        comms[28], 40.0,
        "sample 28 (telemetry step 11) stays active"
    );
}

// ---------------------------------------------------------------------------
// (f) LoadTimeline::validate() passes on the composed result.
// ---------------------------------------------------------------------------

#[test]
fn f_validate_passes_on_the_composed_timeline() {
    composed()
        .validate()
        .expect("the composed all-sources timeline must self-validate");
}
