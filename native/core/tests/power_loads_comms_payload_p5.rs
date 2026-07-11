//! P5 comms-transmit and payload-duty load-source integration tests.
//!
//! OWNER: p5-comms-payload-sources. Compiles as a separate crate: only
//! `pub` items of native-core are reachable, so it locks the P5
//! re-export wiring alongside the frozen semantics:
//!
//! - the per-transmitter wattage single home is
//!   `LoadSpec::transmit_load_w` (mirror of the comms power gate f4
//!   rule: no entry, no source);
//! - telemetry-derived transmit intervals are ENERGY intervals — each
//!   maximal `link_closed AND NOT gated` run ends one FULL ZOH step
//!   past its last true node (unlike `TransmitGateEvent::from_flags`,
//!   the reporting artifact that ends AT the last true node), EXCEPT a
//!   run reaching the FINAL telemetry sample: the frozen C7 flow
//!   simulates no step after that node (base-only, ungated load is
//!   recorded there), so such a run ends AT the final node and a run
//!   of only the final sample yields no interval;
//! - `transmit_gated[j] == true` means power vetoed the step's drain
//!   (frozen C7 semantics), never link closure; an empty channel means
//!   the power group is absent and gates nothing;
//! - intervals are half-open (start-inclusive, end-exclusive) and
//!   quantize onto the march grid at step START;
//! - the payload PARAMS-PRESENT rule: `PayloadSpec` without `power_w`
//!   yields NO source (`Ok(None)`), not a zero channel;
//! - full determinism (bit-identical replay, no RNG).
//!
//! Tolerances: channel values are exact products and interval endpoints
//! are pure f64 arithmetic on the fixture grid, so everything asserts
//! with `assert_eq`.

use native_core::{
    analysis::CommsTelemetry,
    mission::{power::LoadSpec, spacecraft::PayloadSpec},
    power::{
        CommsTransmitSource, LoadSource, MarchGrid, PayloadDutySource, TimeInterval,
        transmit_intervals_from_telemetry,
    },
};

fn interval(start: f64, end: f64) -> TimeInterval {
    TimeInterval::new(start, end).expect("test interval should build")
}

/// LoadSpec fixture with one configured transmitter, `x-band` at 40 W.
fn loads_fixture() -> LoadSpec {
    LoadSpec::new(2.0, vec![("x-band".to_string(), 40.0)]).expect("load spec should build")
}

/// A minimal uniform-grid telemetry fixture satisfying
/// `CommsTelemetry::validate`: `capacity_bits` positive, every required
/// C6 channel parallel to `times_s` (fills/rates/margins/cumulatives
/// all zeros), direction default, power group absent (all five power
/// fields empty).
fn telemetry_fixture(step_s: f64, link_closed: Vec<bool>) -> CommsTelemetry {
    let n = link_closed.len();
    let times_s: Vec<f64> = (0..n).map(|j| j as f64 * step_s).collect();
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
        ..CommsTelemetry::default()
    };
    telemetry
        .validate()
        .expect("fixture telemetry must validate");
    telemetry
}

/// Adds the FULL optional C7 power group (the group counts as present
/// iff ANY of the five fields is non-empty, and `validate` then
/// requires all four channels at length n — never populate a partial
/// group).
fn with_power_group(mut telemetry: CommsTelemetry, transmit_gated: Vec<bool>) -> CommsTelemetry {
    let n = telemetry.times_s.len();
    assert_eq!(
        transmit_gated.len(),
        n,
        "fixture gate flags must be parallel"
    );
    telemetry.battery_wh = vec![100.0; n];
    telemetry.solar_input_w = vec![0.0; n];
    telemetry.load_w = vec![0.0; n];
    telemetry.transmit_gated = transmit_gated;
    telemetry.transmit_gate_events = Vec::new();
    telemetry
        .validate()
        .expect("fixture power group must validate");
    telemetry
}

// ---------------------------------------------------------------------------
// (a) from_schedule: LoadSpec single home + schedule validation
// ---------------------------------------------------------------------------

#[test]
fn a_from_schedule_rejects_transmitter_missing_from_load_spec_naming_it() {
    let loads = loads_fixture();
    let err = CommsTransmitSource::from_schedule(&loads, "ka-band", vec![interval(0.0, 10.0)])
        .expect_err("transmitter without a LoadSpec entry must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("ka-band"),
        "message must name the transmitter: {message}"
    );
    assert!(
        message.contains("transmit_loads_w"),
        "message must say a matching transmit_loads_w entry is required: {message}"
    );
}

#[test]
fn a_from_schedule_picks_up_exactly_the_load_spec_wattage() {
    let loads = loads_fixture();
    let schedule = vec![interval(0.0, 10.0), interval(30.0, 40.0)];
    let source = CommsTransmitSource::from_schedule(&loads, "x-band", schedule.clone())
        .expect("configured transmitter must build");
    assert_eq!(source.transmitter(), "x-band");
    // Exactly LoadSpec::transmit_load_w — the single home, never re-derived.
    assert_eq!(
        source.load_w(),
        loads.transmit_load_w("x-band").expect("entry exists")
    );
    assert_eq!(source.intervals(), schedule.as_slice());
    // FROZEN channel name.
    assert_eq!(
        LoadSource::CommsTransmit(source).channel_name(),
        "comms:x-band"
    );
}

#[test]
fn a_from_schedule_rejects_overlapping_schedule() {
    let loads = loads_fixture();
    let overlapping = vec![interval(0.0, 20.0), interval(10.0, 30.0)];
    let err = CommsTransmitSource::from_schedule(&loads, "x-band", overlapping)
        .expect_err("overlapping schedule must be rejected");
    assert!(
        err.to_string().contains("disjoint"),
        "message must name the disjointness rule: {err}"
    );
}

// ---------------------------------------------------------------------------
// (b) transmit_intervals_from_telemetry: run collapse + energy end rule
// ---------------------------------------------------------------------------

#[test]
fn b_link_closed_runs_collapse_with_end_one_full_step_past_last_true_node() {
    // Pattern F T T F T F on a 10 s grid: t = 0 10 20 30 40 50.
    let telemetry = telemetry_fixture(10.0, vec![false, true, true, false, true, false]);
    let intervals =
        transmit_intervals_from_telemetry(&telemetry).expect("uniform telemetry must derive");
    // Two intervals: [t1, t2 + step) and [t4, t4 + step) — the run end
    // extends one FULL step past the last true node (sample j is
    // ZOH-active over [t_j, t_j + step)), unlike
    // TransmitGateEvent::from_flags which ends AT the last true node.
    assert_eq!(intervals.len(), 2);
    assert_eq!(intervals[0].start_et_s(), 10.0);
    assert_eq!(intervals[0].end_et_s(), 30.0);
    assert_eq!(intervals[1].start_et_s(), 40.0);
    assert_eq!(intervals[1].end_et_s(), 50.0);
}

#[test]
fn b_all_false_pattern_yields_no_intervals() {
    let telemetry = telemetry_fixture(10.0, vec![false; 6]);
    let intervals =
        transmit_intervals_from_telemetry(&telemetry).expect("uniform telemetry must derive");
    assert!(intervals.is_empty());
}

#[test]
fn b_all_true_pattern_yields_one_interval_ending_at_the_final_node() {
    let telemetry = telemetry_fixture(10.0, vec![true; 6]);
    let intervals =
        transmit_intervals_from_telemetry(&telemetry).expect("uniform telemetry must derive");
    assert_eq!(intervals.len(), 1);
    assert_eq!(intervals[0].start_et_s(), 0.0);
    // Frozen C7 semantics: the flow simulates NO step after the final
    // telemetry sample (t = 50) and records base-only load there, so
    // the energy interval ends AT the final node (half-open: t = 50 is
    // excluded), NOT one step past it (60 would book a step of transmit
    // energy the comms simulation never drew).
    assert_eq!(intervals[0].end_et_s(), 50.0);
}

#[test]
fn b_run_reaching_the_final_sample_carries_no_energy_at_the_final_node() {
    // F T T T on a 10 s grid: t = 0 10 20 30. The run reaches the FINAL
    // sample; C7 records base-only ungated load at t = 30 (no step
    // follows), so the interval is [10, 30) — the final node draws
    // nothing.
    let telemetry = telemetry_fixture(10.0, vec![false, true, true, true]);
    let intervals =
        transmit_intervals_from_telemetry(&telemetry).expect("uniform telemetry must derive");
    assert_eq!(intervals.len(), 1);
    assert_eq!(intervals[0].start_et_s(), 10.0);
    assert_eq!(intervals[0].end_et_s(), 30.0);

    // On a march grid co-extensive with the telemetry grid, the final
    // node carries 0 W — consistent with the run's own load_w channel
    // (base-only there), and no energy is booked past the telemetry
    // span on a longer grid either.
    let loads = loads_fixture();
    let source = CommsTransmitSource::from_telemetry(&loads, "x-band", &telemetry)
        .expect("telemetry source must build");
    let grid = MarchGrid::new(0.0, 10.0, 6).expect("grid should build"); // t = 0..50
    let series = source.evaluate(&grid).expect("evaluate must succeed");
    assert_eq!(series, vec![0.0, 40.0, 40.0, 0.0, 0.0, 0.0]);
}

#[test]
fn b_run_of_only_the_final_sample_yields_no_interval() {
    // F F F T: the only true sample is the final one, after which the
    // C7 flow simulates no step — no transmit energy exists to book.
    let telemetry = telemetry_fixture(10.0, vec![false, false, false, true]);
    let intervals =
        transmit_intervals_from_telemetry(&telemetry).expect("uniform telemetry must derive");
    assert!(
        intervals.is_empty(),
        "a final-sample-only run must yield no energy interval, got {intervals:?}"
    );
}

// ---------------------------------------------------------------------------
// (c) Gating: transmit_gated trims/splits runs; empty group gates nothing
// ---------------------------------------------------------------------------

#[test]
fn c_gated_mid_run_sample_trims_the_interval() {
    // Same F T T F T F pattern; gate the SECOND sample of the first run
    // (j = 2). transmit_gated true means power vetoed that whole step's
    // drain (frozen C7 semantics) — the energy interval must exclude it.
    let telemetry = telemetry_fixture(10.0, vec![false, true, true, false, true, false]);
    let telemetry = with_power_group(telemetry, vec![false, false, true, false, false, false]);
    let intervals =
        transmit_intervals_from_telemetry(&telemetry).expect("gated telemetry must derive");
    assert_eq!(intervals.len(), 2);
    // First run trimmed to its single ungated sample: [t1, t1 + step).
    assert_eq!(intervals[0].start_et_s(), 10.0);
    assert_eq!(intervals[0].end_et_s(), 20.0);
    assert_eq!(intervals[1].start_et_s(), 40.0);
    assert_eq!(intervals[1].end_et_s(), 50.0);
}

#[test]
fn c_gated_interior_sample_splits_the_run() {
    // Longer run F T T T F on a 10 s grid, gated at its middle (j = 2):
    // the single run splits into two energy intervals around the veto.
    let telemetry = telemetry_fixture(10.0, vec![false, true, true, true, false]);
    let telemetry = with_power_group(telemetry, vec![false, false, true, false, false]);
    let intervals =
        transmit_intervals_from_telemetry(&telemetry).expect("gated telemetry must derive");
    assert_eq!(intervals.len(), 2);
    assert_eq!(intervals[0].start_et_s(), 10.0);
    assert_eq!(intervals[0].end_et_s(), 20.0);
    assert_eq!(intervals[1].start_et_s(), 30.0);
    assert_eq!(intervals[1].end_et_s(), 40.0);
}

#[test]
fn c_empty_transmit_gated_power_group_absent_gates_nothing() {
    // All five power fields empty: the power group is ABSENT and nothing
    // is gated — identical intervals to the ungated derivation.
    let telemetry = telemetry_fixture(10.0, vec![false, true, true, false, true, false]);
    assert!(telemetry.transmit_gated.is_empty());
    assert!(telemetry.battery_wh.is_empty());
    let intervals =
        transmit_intervals_from_telemetry(&telemetry).expect("ungated telemetry must derive");
    assert_eq!(intervals.len(), 2);
    assert_eq!(intervals[0].start_et_s(), 10.0);
    assert_eq!(intervals[0].end_et_s(), 30.0);
    assert_eq!(intervals[1].start_et_s(), 40.0);
    assert_eq!(intervals[1].end_et_s(), 50.0);
}

// ---------------------------------------------------------------------------
// (d) Telemetry shape rejections
// ---------------------------------------------------------------------------

#[test]
fn d_non_uniform_times_rejected_naming_the_offending_index() {
    let mut telemetry = telemetry_fixture(10.0, vec![true, true, true, true]);
    // t = 0 10 25 30: strictly increasing (passes CommsTelemetry
    // validation) but NOT uniform; index 2 is the first offender.
    telemetry.times_s = vec![0.0, 10.0, 25.0, 30.0];
    telemetry
        .validate()
        .expect("strictly increasing times still validate");
    let err = transmit_intervals_from_telemetry(&telemetry)
        .expect_err("non-uniform telemetry grid must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("times_s[2]"),
        "message must name the first offending index: {message}"
    );
    assert!(
        message.contains("uniform"),
        "message must name the uniformity rule: {message}"
    );
}

#[test]
fn d_single_sample_telemetry_rejected() {
    let telemetry = telemetry_fixture(10.0, vec![true]);
    telemetry
        .validate()
        .expect("single-sample telemetry validates as shape");
    let err = transmit_intervals_from_telemetry(&telemetry)
        .expect_err("a single sample cannot define a ZOH step width");
    assert!(
        err.to_string().contains("at least 2 samples"),
        "message must state the 2-sample minimum: {err}"
    );
}

#[test]
fn d_uniform_product_rule_telemetry_at_fractional_et_epoch_is_accepted() {
    // Regression lock for the epoch-ulp defect: real C6/C7 runs record
    // times via the frozen product rule fl(start + j * dt) at absolute
    // et epochs with SPICE/UTC-derived FRACTIONAL starts, so the
    // consecutive differences of a genuinely uniform grid jitter at
    // the epoch ulp (~1.19e-7 s near et = 8e8 s) — the derivation must
    // still accept them.
    let start = 806456123.183_922_4_f64;
    let step = 0.1_f64;
    let mut telemetry = telemetry_fixture(step, vec![false, true, true, false, true, false]);
    telemetry.times_s = (0..6).map(|j| start + j as f64 * step).collect();
    telemetry
        .validate()
        .expect("product-rule et-epoch telemetry must validate");
    // Mutation guard: the fixture actually exercises the ulp regime —
    // at least one consecutive difference deviates from the step by
    // more than the bare 1e-9-relative tolerance that used to reject
    // this telemetry.
    let worst = telemetry
        .times_s
        .windows(2)
        .map(|w| ((w[1] - w[0]) - step).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        worst > 1e-9 * step,
        "fixture must exercise the epoch-ulp regime (worst deviation {worst})"
    );

    let intervals = transmit_intervals_from_telemetry(&telemetry)
        .expect("genuinely uniform et-epoch telemetry must be accepted");
    assert_eq!(intervals.len(), 2);
    // Run starts sit exactly on the recorded telemetry nodes.
    assert_eq!(intervals[0].start_et_s(), telemetry.times_s[1]);
    assert_eq!(intervals[1].start_et_s(), telemetry.times_s[4]);
    // Interior run ends extend one (canonical span-averaged) step past
    // the last true node — within a hair of the recorded next node.
    assert!((intervals[0].end_et_s() - telemetry.times_s[3]).abs() < 1e-6);
    assert!((intervals[1].end_et_s() - telemetry.times_s[5]).abs() < 1e-6);

    // The full from_telemetry path works end to end at et scale.
    let loads = loads_fixture();
    CommsTransmitSource::from_telemetry(&loads, "x-band", &telemetry)
        .expect("et-epoch telemetry source must build");
}

// ---------------------------------------------------------------------------
// (e) evaluate: quantization on a grid FINER than the telemetry step
// ---------------------------------------------------------------------------

#[test]
fn e_evaluate_from_telemetry_on_finer_grid_hand_checked_per_sample() {
    // Telemetry step 10 s (F T T F T F -> [10, 30) and [40, 50)),
    // march grid step 5 s: ZOH widths matter.
    let loads = loads_fixture();
    let telemetry = telemetry_fixture(10.0, vec![false, true, true, false, true, false]);
    let source = CommsTransmitSource::from_telemetry(&loads, "x-band", &telemetry)
        .expect("telemetry source must build");
    let grid = MarchGrid::new(0.0, 5.0, 12).expect("grid should build"); // t = 0..55
    let series = source.evaluate(&grid).expect("evaluate must succeed");
    // Hand-checked: [10, 30) covers nodes 10 15 20 25 (i = 2..=5);
    // [40, 50) covers nodes 40 45 (i = 8, 9). Half-open: nodes 30 and
    // 50 are OFF.
    let expected = [
        0.0, 0.0, 40.0, 40.0, 40.0, 40.0, 0.0, 0.0, 40.0, 40.0, 0.0, 0.0,
    ];
    assert_eq!(series.as_slice(), expected.as_slice());
}

#[test]
fn e_window_narrower_than_grid_step_containing_one_node_yields_one_sample() {
    // PLAN KEY TEST: a 2 s schedule interval on a 5 s grid.
    let loads = loads_fixture();
    // [9, 11) contains grid node 10 (i = 2) and nothing else.
    let source = CommsTransmitSource::from_schedule(&loads, "x-band", vec![interval(9.0, 11.0)])
        .expect("schedule source must build");
    let grid = MarchGrid::new(0.0, 5.0, 6).expect("grid should build"); // t = 0 5 10 15 20 25
    let series = source.evaluate(&grid).expect("evaluate must succeed");
    assert_eq!(series, vec![0.0, 0.0, 40.0, 0.0, 0.0, 0.0]);
    assert_eq!(
        series.iter().filter(|&&w| w != 0.0).count(),
        1,
        "exactly one active sample"
    );
}

#[test]
fn e_window_narrower_than_grid_step_between_nodes_yields_no_samples() {
    let loads = loads_fixture();
    // [11, 13) sits strictly between nodes 10 and 15: no node covered.
    let source = CommsTransmitSource::from_schedule(&loads, "x-band", vec![interval(11.0, 13.0)])
        .expect("schedule source must build");
    let grid = MarchGrid::new(0.0, 5.0, 6).expect("grid should build");
    let series = source.evaluate(&grid).expect("evaluate must succeed");
    assert_eq!(series, vec![0.0; 6]);
}

#[test]
fn e_window_straddling_grid_nodes_covers_start_inclusive_end_exclusive_set() {
    let loads = loads_fixture();
    // [10, 20) on a 5 s grid: nodes 10 and 15 active (start inclusive),
    // node 20 NOT active (end exclusive).
    let source = CommsTransmitSource::from_schedule(&loads, "x-band", vec![interval(10.0, 20.0)])
        .expect("schedule source must build");
    let grid = MarchGrid::new(0.0, 5.0, 6).expect("grid should build");
    let series = source.evaluate(&grid).expect("evaluate must succeed");
    assert_eq!(series, vec![0.0, 0.0, 40.0, 40.0, 0.0, 0.0]);
}

// ---------------------------------------------------------------------------
// (f) PayloadDuty: params-present rule + validation + evaluate
// ---------------------------------------------------------------------------

#[test]
fn f_from_payload_without_power_w_returns_ok_none() {
    // PARAMS-PRESENT rule: no power_w on the spec, no source at all.
    let payload = PayloadSpec::new("cam").expect("payload spec should build");
    assert!(payload.power_w().is_none());
    let source = PayloadDutySource::from_payload(&payload, vec![interval(0.0, 60.0)])
        .expect("from_payload must succeed");
    assert!(source.is_none());
}

#[test]
fn f_from_payload_with_power_w_evaluates_wattage_inside_windows() {
    let payload = PayloadSpec::new("cam")
        .expect("payload spec should build")
        .with_power_w(25.0)
        .expect("power_w attaches");
    let windows = vec![interval(10.0, 20.0)];
    let source = PayloadDutySource::from_payload(&payload, windows.clone())
        .expect("from_payload must succeed")
        .expect("source present when power_w is Some");
    assert_eq!(source.name(), "cam");
    assert_eq!(source.power_w(), 25.0);
    assert_eq!(source.windows(), windows.as_slice());
    assert_eq!(
        LoadSource::PayloadDuty(source.clone()).channel_name(),
        "payload:cam"
    );

    let grid = MarchGrid::new(0.0, 5.0, 6).expect("grid should build"); // t = 0 5 10 15 20 25
    let series = source.evaluate(&grid).expect("evaluate must succeed");
    // 25 W inside [10, 20) (nodes 10, 15), 0 W outside (node 20 is
    // end-exclusive).
    assert_eq!(series, vec![0.0, 0.0, 25.0, 25.0, 0.0, 0.0]);
}

#[test]
fn f_negative_power_w_rejected_via_new() {
    let err = PayloadDutySource::new("cam", -1.0, vec![interval(0.0, 10.0)])
        .expect_err("negative power_w must be rejected");
    assert!(
        err.to_string().contains("payload power_w"),
        "message must name payload power_w: {err}"
    );
}

#[test]
fn f_empty_name_rejected_via_new() {
    let err = PayloadDutySource::new("  ", 25.0, vec![interval(0.0, 10.0)])
        .expect_err("blank name must be rejected");
    assert!(
        err.to_string().contains("name must be non-empty"),
        "message must name the rule: {err}"
    );
}

#[test]
fn f_overlapping_windows_rejected_via_new() {
    let overlapping = vec![interval(0.0, 20.0), interval(10.0, 30.0)];
    let err = PayloadDutySource::new("cam", 25.0, overlapping)
        .expect_err("overlapping windows must be rejected");
    assert!(
        err.to_string().contains("disjoint"),
        "message must name the disjointness rule: {err}"
    );
}

// ---------------------------------------------------------------------------
// (g) Determinism: bit-identical replay
// ---------------------------------------------------------------------------

#[test]
fn g_evaluate_is_bit_identical_across_calls() {
    let loads = loads_fixture();
    let telemetry = telemetry_fixture(10.0, vec![false, true, true, false, true, false]);
    let comms = CommsTransmitSource::from_telemetry(&loads, "x-band", &telemetry)
        .expect("telemetry source must build");
    let payload = PayloadDutySource::new("cam", 25.0, vec![interval(7.5, 42.5)])
        .expect("payload source must build");
    let grid = MarchGrid::new(0.0, 5.0, 12).expect("grid should build");

    let comms_a = comms.evaluate(&grid).expect("evaluate must succeed");
    let comms_b = comms.evaluate(&grid).expect("evaluate must succeed");
    let payload_a = payload.evaluate(&grid).expect("evaluate must succeed");
    let payload_b = payload.evaluate(&grid).expect("evaluate must succeed");

    assert_eq!(comms_a.len(), comms_b.len());
    for (a, b) in comms_a.iter().zip(&comms_b) {
        assert_eq!(
            a.to_bits(),
            b.to_bits(),
            "comms replay must be bit-identical"
        );
    }
    assert_eq!(payload_a.len(), payload_b.len());
    for (a, b) in payload_a.iter().zip(&payload_b) {
        assert_eq!(
            a.to_bits(),
            b.to_bits(),
            "payload replay must be bit-identical"
        );
    }
}
