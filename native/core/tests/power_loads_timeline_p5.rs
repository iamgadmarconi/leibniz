//! P5 load-timeline composition integration tests.
//!
//! OWNER: p5-timeline-modes. Locks the [`LoadTimeline`] composition
//! core (FROZEN channel names, sum-equals-total identity, duplicate
//! channel rejection, determinism) and the [`ModeScheduleSpec`] source
//! (overlap rejection, half-open start-inclusive end-exclusive
//! quantization, unknown-mode / duplicate-mode / wattage validation).
//!
//! This file compiles as a separate crate: only `pub` items of
//! native-core are reachable, so it also locks the P5 re-export
//! wiring.

use native_core::power::{
    LoadSource, LoadTimeline, MarchGrid, ModeScheduleSpec, ModeWindow, TimeInterval,
};

/// Grid start well away from J2000 (epoch-magnitude realism), TDB et
/// seconds past J2000.
const START: f64 = 8.0e8;
/// Grid step, seconds.
const STEP: f64 = 10.0;

fn grid(sample_count: usize) -> MarchGrid {
    MarchGrid::new(START, STEP, sample_count).expect("test grid")
}

fn interval(rel_start_s: f64, rel_end_s: f64) -> TimeInterval {
    TimeInterval::new(START + rel_start_s, START + rel_end_s).expect("test interval")
}

fn three_mode_schedule() -> ModeScheduleSpec {
    let modes = vec![
        ("idle".to_string(), 3.0),
        ("science".to_string(), 42.5),
        ("downlink".to_string(), 17.25),
    ];
    let schedule = vec![
        ModeWindow::new("idle", interval(0.0, 200.0)).expect("idle window"),
        ModeWindow::new("science", interval(300.0, 500.0)).expect("science window"),
        ModeWindow::new("downlink", interval(600.0, 950.0)).expect("downlink window"),
    ];
    ModeScheduleSpec::new(modes, schedule).expect("three-mode schedule")
}

fn err_message(result: native_core::analysis::LeibnizResult<ModeScheduleSpec>) -> String {
    result.expect_err("expected validation error").to_string()
}

// (a) PLAN KEY TEST: sum identity — total equals base plus modes at
// every sample within 1e-12 * max(1.0, total).
#[test]
fn p5_sum_identity_base_plus_three_mode_schedule() {
    let grid = grid(100);
    let sources = vec![
        LoadSource::Base { load_w: 150.0 },
        LoadSource::Modes(three_mode_schedule()),
    ];
    let timeline = LoadTimeline::compose(&grid, &sources).expect("compose");

    let base = timeline.channel("base").expect("base channel");
    let modes = timeline.channel("modes").expect("modes channel");
    let total = timeline.total_w();
    assert_eq!(base.len(), 100);
    assert_eq!(modes.len(), 100);
    assert_eq!(total.len(), 100);

    for i in 0..100 {
        let resum = base[i] + modes[i];
        assert!(
            (total[i] - resum).abs() <= 1e-12 * total[i].abs().max(1.0),
            "sum identity violated at sample {i}: total {} vs re-sum {resum}",
            total[i]
        );
    }
    // The mode channel actually contributes somewhere (guards against a
    // vacuous identity over an all-zero mode channel).
    assert!(modes.iter().any(|&value| value > 0.0));
    assert!(total.iter().any(|&value| value > 150.0));
    timeline.validate().expect("composed timeline validates");
}

// (b) PLAN KEY TEST: overlapping schedule windows rejected (message
// names the schedule); unsorted rejected; touching accepted.
#[test]
fn p5_overlapping_schedule_rejected_touching_accepted() {
    let modes = vec![("idle".to_string(), 3.0), ("science".to_string(), 42.5)];

    // Overlap by half a step (5 s with a 10 s step).
    let overlapping = vec![
        ModeWindow::new("idle", interval(0.0, 100.0)).expect("window"),
        ModeWindow::new("science", interval(95.0, 200.0)).expect("window"),
    ];
    let message = err_message(ModeScheduleSpec::new(modes.clone(), overlapping));
    assert!(
        message.contains("mode schedule windows"),
        "overlap error must name the schedule, got: {message}"
    );

    // Unsorted windows rejected.
    let unsorted = vec![
        ModeWindow::new("science", interval(300.0, 400.0)).expect("window"),
        ModeWindow::new("idle", interval(0.0, 100.0)).expect("window"),
    ];
    let message = err_message(ModeScheduleSpec::new(modes.clone(), unsorted));
    assert!(
        message.contains("mode schedule windows"),
        "unsorted error must name the schedule, got: {message}"
    );

    // Touching windows (end exclusive) are legal.
    let touching = vec![
        ModeWindow::new("idle", interval(0.0, 100.0)).expect("window"),
        ModeWindow::new("science", interval(100.0, 200.0)).expect("window"),
    ];
    ModeScheduleSpec::new(modes, touching).expect("touching windows accepted");
}

// (c) Mode-table validation: unknown scheduled mode, duplicate mode
// names, negative / NaN wattage, empty modes list.
#[test]
fn p5_mode_schedule_validation_errors() {
    let modes = vec![("idle".to_string(), 3.0)];

    // Unknown scheduled mode rejected naming it.
    let ghost = vec![ModeWindow::new("ghost", interval(0.0, 100.0)).expect("window")];
    let message = err_message(ModeScheduleSpec::new(modes.clone(), ghost));
    assert!(
        message.contains("ghost"),
        "unknown-mode error must name the mode, got: {message}"
    );

    // Duplicate mode names rejected.
    let duplicated = vec![("idle".to_string(), 3.0), ("idle".to_string(), 5.0)];
    let message = err_message(ModeScheduleSpec::new(duplicated, Vec::new()));
    assert!(
        message.contains("duplicate") && message.contains("idle"),
        "duplicate-mode error must name the mode, got: {message}"
    );

    // Negative wattage rejected naming the mode.
    let negative = vec![("idle".to_string(), -1.0)];
    let message = err_message(ModeScheduleSpec::new(negative, Vec::new()));
    assert!(
        message.contains("idle"),
        "negative-wattage error must name the mode, got: {message}"
    );

    // NaN wattage rejected naming the mode.
    let nan = vec![("idle".to_string(), f64::NAN)];
    let message = err_message(ModeScheduleSpec::new(nan, Vec::new()));
    assert!(
        message.contains("idle"),
        "NaN-wattage error must name the mode, got: {message}"
    );

    // Empty modes list rejected.
    let message = err_message(ModeScheduleSpec::new(Vec::new(), Vec::new()));
    assert!(
        message.contains("modes"),
        "empty-modes error must mention modes, got: {message}"
    );
}

// (d) Hand-checked quantization: a window from node t3 to node t7 sets
// exactly samples 3,4,5,6 (end exclusive), everything else 0.
#[test]
fn p5_mode_window_quantization_end_exclusive() {
    let grid = grid(10);
    let modes = vec![("on".to_string(), 25.0)];
    let schedule = vec![ModeWindow::new("on", interval(30.0, 70.0)).expect("window")];
    let spec = ModeScheduleSpec::new(modes, schedule).expect("spec");

    let series = spec.evaluate(&grid).expect("evaluate");
    assert_eq!(series.len(), 10);
    for (i, value) in series.iter().enumerate() {
        if (3..7).contains(&i) {
            assert_eq!(*value, 25.0, "sample {i} must carry the mode wattage");
        } else {
            assert_eq!(*value, 0.0, "sample {i} must be 0.0 W outside the window");
        }
    }
}

// (e) Base source: negative / NaN load_w rejected naming base load_w;
// constant channel exact.
#[test]
fn p5_base_source_validation_and_constant_channel() {
    let grid = grid(20);

    let err = LoadTimeline::compose(&grid, &[LoadSource::Base { load_w: -0.5 }])
        .expect_err("negative base load_w must be rejected");
    assert!(
        err.to_string().contains("base load_w"),
        "negative base error must name base load_w, got: {err}"
    );

    let err = LoadTimeline::compose(&grid, &[LoadSource::Base { load_w: f64::NAN }])
        .expect_err("NaN base load_w must be rejected");
    assert!(
        err.to_string().contains("base load_w"),
        "NaN base error must name base load_w, got: {err}"
    );

    let timeline =
        LoadTimeline::compose(&grid, &[LoadSource::Base { load_w: 7.5 }]).expect("compose");
    let base = timeline.channel("base").expect("base channel");
    assert_eq!(base.len(), 20);
    for (i, value) in base.iter().enumerate() {
        assert_eq!(*value, 7.5, "base channel sample {i} must be exactly 7.5");
        assert_eq!(timeline.total_w()[i], 7.5);
    }
}

// (f) Duplicate channel names rejected: two Base sources in one
// compose.
#[test]
fn p5_duplicate_channel_names_rejected() {
    let grid = grid(5);
    let sources = vec![
        LoadSource::Base { load_w: 1.0 },
        LoadSource::Base { load_w: 2.0 },
    ];
    let err = LoadTimeline::compose(&grid, &sources)
        .expect_err("duplicate channel names must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("duplicate") && message.contains("base"),
        "duplicate-channel error must name the channel, got: {message}"
    );
}

// (g) Empty source list: no channels, total exactly 0.0 everywhere,
// validate() passes.
#[test]
fn p5_empty_sources_zero_total() {
    let grid = grid(7);
    let timeline = LoadTimeline::compose(&grid, &[]).expect("compose with no sources");
    assert!(timeline.channels().is_empty());
    assert_eq!(timeline.total_w().len(), 7);
    for value in timeline.total_w() {
        assert_eq!(*value, 0.0);
    }
    timeline.validate().expect("empty timeline validates");
}

// (h) channel() lookup: present and absent names.
#[test]
fn p5_channel_lookup_present_and_absent() {
    let grid = grid(4);
    let sources = vec![
        LoadSource::Base { load_w: 5.0 },
        LoadSource::Modes(three_mode_schedule()),
    ];
    let timeline = LoadTimeline::compose(&grid, &sources).expect("compose");
    assert!(timeline.channel("base").is_some());
    assert!(timeline.channel("modes").is_some());
    assert!(timeline.channel("payload:camera").is_none());
    assert!(timeline.channel("").is_none());
}

// (i) validate() on compose outputs: corruption paths are unreachable
// from outside (private fields), so validate is exercised through
// compose outputs (including clones) and must pass.
#[test]
fn p5_validate_passes_on_compose_outputs() {
    let grid = grid(50);
    let sources = vec![
        LoadSource::Base { load_w: 12.0 },
        LoadSource::Modes(three_mode_schedule()),
    ];
    let timeline = LoadTimeline::compose(&grid, &sources).expect("compose");
    timeline.validate().expect("composed timeline validates");
    let cloned = timeline.clone();
    cloned.validate().expect("cloned timeline validates");
    assert_eq!(timeline, cloned);
}

// (j) Determinism: two identical compose calls bit-identical on every
// channel and the total.
#[test]
fn p5_compose_bit_identical_replay() {
    let grid = grid(100);
    let sources = vec![
        LoadSource::Base { load_w: 150.0 },
        LoadSource::Modes(three_mode_schedule()),
    ];
    let first = LoadTimeline::compose(&grid, &sources).expect("first compose");
    let second = LoadTimeline::compose(&grid, &sources).expect("second compose");

    assert_eq!(first.channels().len(), second.channels().len());
    for (a, b) in first.channels().iter().zip(second.channels()) {
        assert_eq!(a.name(), b.name());
        assert_eq!(a.power_w().len(), b.power_w().len());
        for (x, y) in a.power_w().iter().zip(b.power_w()) {
            assert_eq!(x.to_bits(), y.to_bits());
        }
    }
    for (x, y) in first.total_w().iter().zip(second.total_w()) {
        assert_eq!(x.to_bits(), y.to_bits());
    }
    for (x, y) in first.times_s().iter().zip(second.times_s()) {
        assert_eq!(x.to_bits(), y.to_bits());
    }
}

// (k) times_s matches MarchGrid::times exactly.
#[test]
fn p5_times_match_grid_times_exactly() {
    let grid = grid(33);
    let timeline =
        LoadTimeline::compose(&grid, &[LoadSource::Base { load_w: 1.0 }]).expect("compose");
    let expected = grid.times();
    assert_eq!(timeline.times_s().len(), expected.len());
    for (a, b) in timeline.times_s().iter().zip(&expected) {
        assert_eq!(a.to_bits(), b.to_bits());
    }
}

// FROZEN channel names for the variants constructible without the
// sibling source implementations.
#[test]
fn p5_frozen_channel_names() {
    assert_eq!(LoadSource::Base { load_w: 5.0 }.channel_name(), "base");
    assert_eq!(
        LoadSource::Modes(three_mode_schedule()).channel_name(),
        "modes"
    );
}

// Empty mode window names are rejected at ModeWindow construction.
#[test]
fn p5_mode_window_empty_name_rejected() {
    let err = ModeWindow::new("", interval(0.0, 10.0)).expect_err("empty mode name rejected");
    assert!(err.to_string().contains("name must be non-empty"));
    let err = ModeWindow::new("   ", interval(0.0, 10.0)).expect_err("blank mode name rejected");
    assert!(err.to_string().contains("name must be non-empty"));
}
