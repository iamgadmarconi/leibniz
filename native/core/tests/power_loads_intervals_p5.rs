//! P5 grid/interval single-home public-API integration tests.
//!
//! OWNER: p5-interval-grid. Compiles as a separate crate: only `pub`
//! items of native-core are reachable, so it locks the P5 re-export
//! wiring alongside the frozen semantics:
//!
//! - grid times via the frozen PRODUCT rule `start + i as f64 * step`;
//! - intervals HALF-OPEN (start-inclusive, end-exclusive);
//! - quantization edges snapped with the single-home
//!   `SAMPLE_GRID_SNAP_REL_TOL` (1e-9 relative) rule from
//!   `math/numerics/grid.rs`;
//! - ZOH resample out-of-span contract: `None` before the source start
//!   and at/after the end of the last covered source step;
//! - full determinism (bit-identical replay, no RNG).

use native_core::power::{
    MarchGrid, TimeInterval, UNIFORM_GRID_REL_TOL, interval_flags, quantize_interval,
    uniform_grid_step, validate_disjoint_sorted, zoh_resample_index,
};

/// Realistic TDB et epoch (seconds past J2000, ~2025) used to lock the
/// relative-offset computation at epoch magnitude.
const ET_SCALE_START_S: f64 = 8.0e8;

fn interval(start: f64, end: f64) -> TimeInterval {
    TimeInterval::new(start, end).expect("test interval should build")
}

// ---------------------------------------------------------------------------
// (a) MarchGrid validation + product rule
// ---------------------------------------------------------------------------

#[test]
fn a_march_grid_rejects_non_finite_start_naming_field() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let err = MarchGrid::new(bad, 1.0, 1).expect_err("non-finite start must be rejected");
        assert!(
            err.to_string().contains("start_et_s"),
            "message must name start_et_s: {err}"
        );
    }
}

#[test]
fn a_march_grid_rejects_bad_step_naming_field() {
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let err = MarchGrid::new(0.0, bad, 1).expect_err("bad step must be rejected");
        assert!(
            err.to_string().contains("step_s"),
            "message must name step_s: {err}"
        );
    }
}

#[test]
fn a_march_grid_rejects_zero_sample_count_naming_field() {
    let err = MarchGrid::new(0.0, 1.0, 0).expect_err("zero sample_count must be rejected");
    assert!(
        err.to_string().contains("sample_count"),
        "message must name sample_count: {err}"
    );
}

#[test]
fn a_march_grid_product_rule_exact_on_integer_second_grid() {
    let grid = MarchGrid::new(ET_SCALE_START_S, 10.0, 6).expect("grid should build");
    assert_eq!(grid.start_et_s(), ET_SCALE_START_S);
    assert_eq!(grid.step_s(), 10.0);
    assert_eq!(grid.sample_count(), 6);
    for i in 0..6 {
        // Frozen product rule: start + i as f64 * step, exact (assert_eq
        // on f64) for an integer-second grid.
        assert_eq!(grid.time_at(i), ET_SCALE_START_S + i as f64 * 10.0);
    }
    let times = grid.times();
    assert_eq!(times.len(), 6);
    for (i, t) in times.iter().enumerate() {
        assert_eq!(*t, grid.time_at(i));
    }
}

// ---------------------------------------------------------------------------
// (b) TimeInterval validation
// ---------------------------------------------------------------------------

#[test]
fn b_time_interval_rejects_start_equal_to_end() {
    let err = TimeInterval::new(5.0, 5.0).expect_err("empty interval must be rejected");
    assert!(
        err.to_string().contains("start_et_s"),
        "message must name start_et_s: {err}"
    );
}

#[test]
fn b_time_interval_rejects_start_above_end() {
    let err = TimeInterval::new(10.0, 5.0).expect_err("reversed interval must be rejected");
    assert!(
        err.to_string().contains("strictly below"),
        "message must state the bound: {err}"
    );
}

#[test]
fn b_time_interval_rejects_non_finite() {
    let err = TimeInterval::new(f64::NAN, 5.0).expect_err("NaN start must be rejected");
    assert!(err.to_string().contains("start_et_s"), "message: {err}");
    let err = TimeInterval::new(0.0, f64::INFINITY).expect_err("inf end must be rejected");
    assert!(err.to_string().contains("end_et_s"), "message: {err}");
    let err = TimeInterval::new(f64::NEG_INFINITY, 5.0).expect_err("-inf start must be rejected");
    assert!(err.to_string().contains("start_et_s"), "message: {err}");
}

// ---------------------------------------------------------------------------
// (c) validate_disjoint_sorted
// ---------------------------------------------------------------------------

#[test]
fn c_disjoint_sorted_accepts_touching_intervals() {
    // Touching allowed: prev end == next start (end is exclusive).
    let intervals = [
        interval(0.0, 10.0),
        interval(10.0, 20.0),
        interval(25.0, 30.0),
    ];
    validate_disjoint_sorted(&intervals, "mode_windows").expect("touching intervals are legal");
    validate_disjoint_sorted(&[], "mode_windows").expect("empty list is legal");
}

#[test]
fn c_disjoint_sorted_rejects_overlap_naming_argument() {
    let intervals = [interval(0.0, 10.0), interval(5.0, 20.0)];
    let err =
        validate_disjoint_sorted(&intervals, "mode_windows").expect_err("overlap must be rejected");
    let msg = err.to_string();
    assert!(
        msg.contains("mode_windows"),
        "message must name argument: {msg}"
    );
    assert!(
        msg.contains('1') && msg.contains('0'),
        "message must name the offending index pair: {msg}"
    );
}

#[test]
fn c_disjoint_sorted_rejects_unsorted_order_naming_argument() {
    let intervals = [interval(10.0, 20.0), interval(0.0, 5.0)];
    let err = validate_disjoint_sorted(&intervals, "duty_windows")
        .expect_err("unsorted order must be rejected");
    let msg = err.to_string();
    assert!(
        msg.contains("duty_windows"),
        "message must name argument: {msg}"
    );
    assert!(msg.contains("sorted"), "message must state the rule: {msg}");
}

// ---------------------------------------------------------------------------
// (d) Quantization edge cases
// ---------------------------------------------------------------------------

/// Grid nodes at 0, 10, ..., 100 (11 samples, step 10).
fn small_grid() -> MarchGrid {
    MarchGrid::new(0.0, 10.0, 11).expect("grid should build")
}

#[test]
fn d_window_narrower_than_step_containing_one_node() {
    // [18, 25) contains exactly node 20 (index 2).
    let got = quantize_interval(&small_grid(), &interval(18.0, 25.0));
    assert_eq!(got, Some((2, 3)));
}

#[test]
fn d_window_narrower_than_step_between_nodes_is_none() {
    // [12, 18) lies strictly between nodes 10 and 20: no node covered,
    // the window quantizes to NOTHING (the documented None contract).
    let got = quantize_interval(&small_grid(), &interval(12.0, 18.0));
    assert_eq!(got, None);
}

#[test]
fn d_window_straddling_several_nodes_covers_exactly_those() {
    // [15, 47) covers nodes 20, 30, 40 (indices 2..5).
    let got = quantize_interval(&small_grid(), &interval(15.0, 47.0));
    assert_eq!(got, Some((2, 5)));
}

#[test]
fn d_start_exactly_on_node_is_included() {
    // Start exactly on node 2 (t=20): node 20 IS active (start inclusive).
    let got = quantize_interval(&small_grid(), &interval(20.0, 35.0));
    assert_eq!(got, Some((2, 4)));
}

#[test]
fn d_end_exactly_on_node_is_excluded() {
    // End exactly on node 4 (t=40): node 40 is NOT active (end exclusive).
    let got = quantize_interval(&small_grid(), &interval(5.0, 40.0));
    assert_eq!(got, Some((1, 4)));
}

#[test]
fn d_edge_within_snap_tolerance_behaves_as_on_node() {
    let grid = small_grid();
    // Start 1e-10 relative above node 2 (rel_start = 2 + 1e-10, inside
    // the 1e-9 single-home snap): behaves as exactly-on-node — included.
    let got = quantize_interval(&grid, &interval(10.0 * (2.0 + 1e-10), 45.0));
    assert_eq!(got, Some((2, 5)));
    // End 1e-10 relative above node 4 (rel_end = 4 + 1e-10): snaps to 4
    // and behaves as exactly-on-node — node 4 excluded.
    let got = quantize_interval(&grid, &interval(5.0, 10.0 * (4.0 + 1e-10)));
    assert_eq!(got, Some((1, 4)));
    // End 1e-10 relative BELOW node 4 also snaps to the node.
    let got = quantize_interval(&grid, &interval(5.0, 10.0 * (4.0 - 1e-10)));
    assert_eq!(got, Some((1, 4)));
}

#[test]
fn d_edge_far_outside_snap_tolerance_does_not_snap() {
    let grid = small_grid();
    // Start 1e-6 relative above node 2 (way outside the 1e-9 snap):
    // node 2 is NOT covered, first sample is node 3.
    let got = quantize_interval(&grid, &interval(10.0 * (2.0 + 1e-6), 45.0));
    assert_eq!(got, Some((3, 5)));
    // End 1e-6 relative above node 4: node 4 IS covered.
    let got = quantize_interval(&grid, &interval(5.0, 10.0 * (4.0 + 1e-6)));
    assert_eq!(got, Some((1, 5)));
}

#[test]
fn d_snap_case_at_realistic_et_scale() {
    // Locks the RELATIVE-offset computation: at epoch magnitude ~8e8 s
    // an absolute-time formulation would round at the epoch's ulp
    // (~1.2e-7 s) and misplace edges; the relative rule keeps node
    // coincidence exact.
    let grid = MarchGrid::new(ET_SCALE_START_S, 10.0, 11).expect("grid should build");
    // Start within snap of node 2, end exactly on node 5's epoch.
    let got = quantize_interval(
        &grid,
        &interval(
            ET_SCALE_START_S + 10.0 * (2.0 + 1e-10),
            ET_SCALE_START_S + 50.0,
        ),
    );
    assert_eq!(got, Some((2, 5)));
    // Start exactly on a node epoch at et scale is included.
    let got = quantize_interval(
        &grid,
        &interval(ET_SCALE_START_S + 30.0, ET_SCALE_START_S + 45.0),
    );
    assert_eq!(got, Some((3, 5)));
}

#[test]
fn d_sub_tolerance_window_straddling_a_node_covers_it() {
    let grid = small_grid();
    // Both edges within the snap tolerance of node 2 (t = 20): the raw
    // half-open window [20 - 1e-9, 20 + 1e-9) genuinely contains node
    // t = 20, so it must quantize to exactly that sample — NOT to the
    // empty snapped range (2, 2).
    let got = quantize_interval(&grid, &interval(20.0 - 1e-9, 20.0 + 1e-9));
    assert_eq!(got, Some((2, 3)));
    // Start exactly ON the node with a sub-tolerance width: contains
    // the node (start inclusive).
    let got = quantize_interval(&grid, &interval(20.0, 20.0 + 1e-9));
    assert_eq!(got, Some((2, 3)));
    // Sub-tolerance window entirely ABOVE the node contains no grid
    // node: None.
    let got = quantize_interval(&grid, &interval(20.0 + 4e-10, 20.0 + 8e-10));
    assert_eq!(got, None);
    // Sub-tolerance window entirely BELOW the node (end exactly on the
    // node is end-exclusive): None.
    let got = quantize_interval(&grid, &interval(20.0 - 8e-10, 20.0 - 4e-10));
    assert_eq!(got, None);
    let got = quantize_interval(&grid, &interval(20.0 - 8e-10, 20.0));
    assert_eq!(got, None);
    // The straddle rescue also composes through interval_flags.
    let flags = interval_flags(&grid, &[interval(20.0 - 1e-9, 20.0 + 1e-9)]);
    let mut expected = vec![false; grid.sample_count()];
    expected[2] = true;
    assert_eq!(flags, expected);
}

#[test]
fn d_sub_tolerance_window_straddling_the_first_node_covers_it() {
    let grid = small_grid();
    // Straddling node 0 (t = 0) with a start just BEFORE the grid: the
    // covered node is sample 0.
    let got = quantize_interval(&grid, &interval(-1e-10, 1e-10));
    assert_eq!(got, Some((0, 1)));
    // Straddling a node BEFORE the grid entirely (t = -10 is not a
    // grid node): None.
    let got = quantize_interval(&grid, &interval(-10.0 - 1e-10, -10.0 + 1e-10));
    assert_eq!(got, None);
    // Straddling a node PAST the grid end (t = 110 is not a grid
    // node; last node is t = 100): None.
    let got = quantize_interval(&grid, &interval(110.0 - 1e-10, 110.0 + 1e-10));
    assert_eq!(got, None);
}

#[test]
fn d_interval_entirely_off_grid_is_none() {
    let grid = small_grid();
    // Entirely before the grid.
    assert_eq!(quantize_interval(&grid, &interval(-100.0, -50.0)), None);
    // Entirely after the grid (last node is t=100).
    assert_eq!(quantize_interval(&grid, &interval(200.0, 300.0)), None);
}

#[test]
fn d_interval_covering_whole_grid_yields_full_range() {
    let grid = small_grid();
    let got = quantize_interval(&grid, &interval(-10.0, 150.0));
    assert_eq!(got, Some((0, grid.sample_count())));
}

// ---------------------------------------------------------------------------
// (e) interval_flags union
// ---------------------------------------------------------------------------

#[test]
fn e_interval_flags_equal_union_of_per_interval_quantizations() {
    let grid = small_grid();
    // Hand-built 3-interval fixture:
    // [0, 15)  -> nodes 0, 10        -> indices (0, 2)
    // [38, 52) -> nodes 40, 50       -> indices (4, 6)
    // [95, 99) -> no node covered    -> None
    let intervals = [
        interval(0.0, 15.0),
        interval(38.0, 52.0),
        interval(95.0, 99.0),
    ];
    assert_eq!(quantize_interval(&grid, &intervals[0]), Some((0, 2)));
    assert_eq!(quantize_interval(&grid, &intervals[1]), Some((4, 6)));
    assert_eq!(quantize_interval(&grid, &intervals[2]), None);

    let flags = interval_flags(&grid, &intervals);
    assert_eq!(flags.len(), grid.sample_count());

    // Union computed independently from the per-interval quantizations.
    let mut expected = vec![false; grid.sample_count()];
    for iv in &intervals {
        if let Some((first, end)) = quantize_interval(&grid, iv) {
            for flag in &mut expected[first..end] {
                *flag = true;
            }
        }
    }
    assert_eq!(flags, expected);
    assert_eq!(
        flags,
        vec![
            true, true, false, false, true, true, false, false, false, false, false
        ]
    );

    // No sortedness requirement: reversed input gives the same union.
    let reversed = [intervals[2], intervals[1], intervals[0]];
    assert_eq!(interval_flags(&grid, &reversed), expected);
}

// ---------------------------------------------------------------------------
// (f) zoh_resample_index
// ---------------------------------------------------------------------------

#[test]
fn f_shared_start_reproduces_plain_floor() {
    // Grid step 1 s, source step 2 s, shared start: index is
    // floor(i * 1.0 / 2.0) while in span.
    let grid = MarchGrid::new(0.0, 1.0, 12).expect("grid should build");
    let source_len = 5; // covers [0, 10)
    for i in 0..10 {
        assert_eq!(
            zoh_resample_index(&grid, i, 0.0, 2.0, source_len),
            Some((i as f64 * 1.0 / 2.0).floor() as usize),
            "sample {i}"
        );
    }
    // t = 10 = source_start + source_len * step: at/beyond span end -> None.
    assert_eq!(zoh_resample_index(&grid, 10, 0.0, 2.0, source_len), None);
    assert_eq!(zoh_resample_index(&grid, 11, 0.0, 2.0, source_len), None);
    // Last covered instant (t = 9, strictly inside the final source
    // step [8, 10)) maps to source_len - 1.
    assert_eq!(
        zoh_resample_index(&grid, 9, 0.0, 2.0, source_len),
        Some(source_len - 1)
    );
}

#[test]
fn f_offset_start_matches_hand_computed_indices() {
    // Grid starts 4 s after the source start; source step 2 s, grid
    // step 1 s, source covers [0, 10).
    let grid = MarchGrid::new(4.0, 1.0, 8).expect("grid should build");
    let expected: [Option<usize>; 8] = [
        Some(2), // t=4  -> floor(4/2)  = 2
        Some(2), // t=5  -> floor(5/2)  = 2
        Some(3), // t=6  -> floor(6/2)  = 3
        Some(3), // t=7
        Some(4), // t=8
        Some(4), // t=9
        None,    // t=10 = end of last covered step -> no data
        None,    // t=11
    ];
    for (i, want) in expected.iter().enumerate() {
        assert_eq!(
            zoh_resample_index(&grid, i, 0.0, 2.0, 5),
            *want,
            "sample {i}"
        );
    }
}

#[test]
fn f_grid_sample_before_source_start_is_none() {
    // Source starts at t=10; grid samples at t=0..=9 precede it.
    let grid = MarchGrid::new(0.0, 1.0, 15).expect("grid should build");
    for i in 0..10 {
        assert_eq!(
            zoh_resample_index(&grid, i, 10.0, 2.0, 4),
            None,
            "sample {i}"
        );
    }
    // t=10 is exactly the source start -> Some(0).
    assert_eq!(zoh_resample_index(&grid, 10, 10.0, 2.0, 4), Some(0));
}

#[test]
fn f_grid_time_within_snap_tolerance_of_source_start_maps_to_zero() {
    // Grid sample 0 at t=0 sits 1e-10 s BEFORE the source start: the
    // ratio (-5e-11) snaps to 0 (single-home snap rule) -> Some(0),
    // not None.
    let grid = MarchGrid::new(0.0, 1.0, 4).expect("grid should build");
    assert_eq!(zoh_resample_index(&grid, 0, 1e-10, 2.0, 3), Some(0));
    // Far outside the snap (0.5 s before the start) -> None.
    assert_eq!(zoh_resample_index(&grid, 0, 0.5, 2.0, 3), None);
}

#[test]
fn f_degenerate_source_guards_return_none() {
    let grid = MarchGrid::new(0.0, 1.0, 4).expect("grid should build");
    assert_eq!(zoh_resample_index(&grid, 0, 0.0, 0.0, 5), None);
    assert_eq!(zoh_resample_index(&grid, 0, 0.0, -1.0, 5), None);
    assert_eq!(zoh_resample_index(&grid, 0, 0.0, f64::NAN, 5), None);
    assert_eq!(zoh_resample_index(&grid, 0, 0.0, f64::INFINITY, 5), None);
    assert_eq!(zoh_resample_index(&grid, 0, 0.0, 2.0, 0), None);
}

#[test]
fn f_et_scale_offset_subtraction_happens_once() {
    // Grid and source both at epoch magnitude, grid starting 4 s after
    // the source: indices must match the small-scale hand values
    // exactly (the epoch subtraction happens once on the two starts).
    let grid = MarchGrid::new(ET_SCALE_START_S + 4.0, 1.0, 8).expect("grid should build");
    let expected: [Option<usize>; 8] = [
        Some(2),
        Some(2),
        Some(3),
        Some(3),
        Some(4),
        Some(4),
        None,
        None,
    ];
    for (i, want) in expected.iter().enumerate() {
        assert_eq!(
            zoh_resample_index(&grid, i, ET_SCALE_START_S, 2.0, 5),
            *want,
            "sample {i}"
        );
    }
}

// ---------------------------------------------------------------------------
// (h) uniform_grid_step: the single-home telemetry uniformity check
// ---------------------------------------------------------------------------

#[test]
fn h_uniform_grid_step_rejects_fewer_than_two_samples_naming_argument() {
    let err = uniform_grid_step(&[], "probe times_s").expect_err("empty grid must be rejected");
    assert!(
        err.to_string().contains("at least 2 samples") && err.to_string().contains("probe"),
        "message must state the 2-sample minimum and name the argument: {err}"
    );
    let err =
        uniform_grid_step(&[5.0], "probe times_s").expect_err("single sample must be rejected");
    assert!(
        err.to_string().contains("at least 2 samples"),
        "message must state the 2-sample minimum: {err}"
    );
}

#[test]
fn h_uniform_grid_step_rejects_non_positive_or_non_finite_first_step() {
    for times in [
        vec![0.0, 0.0, 1.0],
        vec![0.0, -1.0, -2.0],
        vec![0.0, f64::NAN, 2.0],
    ] {
        let err = uniform_grid_step(&times, "probe times_s")
            .expect_err("non-positive first step must be rejected");
        assert!(
            err.to_string().contains("strictly positive"),
            "message must state the positivity rule: {err}"
        );
    }
}

#[test]
fn h_uniform_grid_step_rejects_genuinely_non_uniform_grid_naming_index() {
    let err = uniform_grid_step(&[0.0, 10.0, 25.0, 30.0], "probe times_s")
        .expect_err("non-uniform grid must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("uniform")
            && message.contains("times_s[2]")
            && message.contains("index 2"),
        "message must name the uniformity rule and the first offending index: {message}"
    );
}

#[test]
fn h_uniform_grid_step_accepts_product_rule_grid_at_fractional_et_epoch() {
    // Regression lock for the epoch-ulp defect: telemetry times come
    // from the frozen product rule fl(start + i * dt) at ABSOLUTE et
    // epochs (comms/adcs simulation services), so consecutive
    // differences of a GENUINELY UNIFORM grid jitter at the epoch ulp
    // (~1.19e-7 s near et = 8e8 s) — far beyond a bare 1e-9-relative
    // step tolerance for sub-minute steps. Realistic SPICE/UTC-derived
    // fractional epochs, non-dyadic steps.
    for (start, step) in [
        (806456123.183_922_4_f64, 0.1_f64),
        (7.9e8, 0.3),
        (806843467.183_999_9, 0.7),
        (-806456123.183_922_4, 0.1), // pre-J2000 epochs jitter the same way
    ] {
        let n = 128;
        let times: Vec<f64> = (0..n).map(|i| start + i as f64 * step).collect();
        // The fixture must actually exercise the ulp regime: the worst
        // consecutive-difference deviation exceeds the bare relative
        // tolerance (this is what made the old check reject uniform
        // telemetry — mutation guard).
        let worst = times
            .windows(2)
            .map(|w| ((w[1] - w[0]) - step).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            worst > UNIFORM_GRID_REL_TOL * step,
            "fixture must exercise the epoch-ulp regime (worst deviation {worst})"
        );

        let derived = uniform_grid_step(&times, "probe times_s").unwrap_or_else(|err| {
            panic!(
                "genuinely uniform product-rule grid at start {start} step {step} must be \
                    accepted: {err}"
            )
        });
        // The canonical step is the span average — orders of magnitude
        // closer to the true step than the ulp-polluted first
        // difference (a couple of epoch ulps over the whole span).
        let span_ulp = f64::EPSILON * start.abs();
        assert!(
            (derived - step).abs() <= 2.0 * span_ulp / (n - 1) as f64 + f64::EPSILON * step,
            "derived step {derived} must reconstruct {step} within span-averaged ulp slack"
        );
    }
}

#[test]
fn h_uniform_grid_step_is_exact_on_exactly_representable_grids() {
    let times: Vec<f64> = (0..7).map(|i| 8.0e8 + i as f64 * 10.0).collect();
    let derived = uniform_grid_step(&times, "probe times_s").expect("exact grid must derive");
    assert_eq!(derived, 10.0);
}

// ---------------------------------------------------------------------------
// (g) Determinism
// ---------------------------------------------------------------------------

#[test]
fn g_quantization_is_bit_identical_across_calls() {
    let grid = MarchGrid::new(ET_SCALE_START_S, 7.5, 97).expect("grid should build");
    let intervals = [
        interval(ET_SCALE_START_S + 3.0, ET_SCALE_START_S + 41.0),
        interval(ET_SCALE_START_S + 41.0, ET_SCALE_START_S + 90.0),
        interval(ET_SCALE_START_S + 200.0, ET_SCALE_START_S + 200.1),
    ];
    for iv in &intervals {
        assert_eq!(quantize_interval(&grid, iv), quantize_interval(&grid, iv));
    }
    let first = interval_flags(&grid, &intervals);
    let second = interval_flags(&grid, &intervals);
    assert_eq!(first, second);
    // Grid times replay bit-identically too (product rule).
    let t1: Vec<u64> = grid.times().iter().map(|t| t.to_bits()).collect();
    let t2: Vec<u64> = grid.times().iter().map(|t| t.to_bits()).collect();
    assert_eq!(t1, t2);
}
