//! N1 directed-channel public-API integration tests.
//!
//! OWNER: P2-directed-channel. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the N1 channel layer (`Duplex`, `bits_per_step`,
//! `DirectedChannel`, `ChannelGrid`, `channel_from_contact`).
//!
//! ORACLES (the P2 contract; FROZEN in `comms/network/channel.rs`):
//! - `bits_per_step` flooring exactness: an integer `rate * dt`
//!   round-trips exactly, a fractional product floors down; rejections
//!   for non-finite/negative inputs and products above 2^53 (THE
//!   SINGLE ROUNDING POINT of the N1 accounting);
//! - `Duplex::validate` accept/reject sweep;
//! - `channel_from_contact` against a hand-built `ContactResult`:
//!   closed flags match gate-window membership incl. BOTH inclusive
//!   endpoints, ZOH floor-index behavior on an explicit finer grid
//!   (the single-home `zoh_source_index`), modem-present vs
//!   fallback-rate columns, overhead scaling;
//! - determinism: no RNG anywhere in the lowering — bit-identical
//!   replay asserted with full struct `==`.
//!
//! Fixtures are hand-built `ContactResult` / `AccessWindow` values (all
//! fields are `pub`) at a realistic TDB epoch, following the
//! `comms_dataflow_c6.rs` idiom of product-computed grid times.

use native_core::{
    analysis::access::AccessWindow,
    comms::{
        ContactResult, ContactSamplePoint, LinkDirection,
        network::{
            ChannelGrid, DirectedChannel, Duplex, NodeId, bits_per_step, channel_from_contact,
        },
    },
};

// ---------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------

/// A realistic TDB epoch (of order 8e8 s past J2000) so grid-time
/// arithmetic runs at flight-like float magnitudes.
const EPOCH_ET_S: f64 = 8.0e8;

/// The f64 exact-integer bound `2^53` (the crate-private
/// `MAX_EXACT_F64_BITS` restated as a literal — the integration crate
/// only sees `pub` items).
const TWO_POW_53: f64 = 9_007_199_254_740_992.0;

/// Hand-built contact sample: only `t_et_s` and
/// `achieved_info_rate_bps` matter to the channel lowering (the
/// geometry/Doppler/margin columns are inert here).
fn sample(t_et_s: f64, achieved_info_rate_bps: Option<f64>) -> ContactSamplePoint {
    ContactSamplePoint {
        t_et_s,
        azimuth_rad: 0.0,
        elevation_rad: 0.5,
        range_km: 1000.0,
        range_rate_km_s: 0.0,
        doppler_hz: 0.0,
        doppler_rate_hz_s: 0.0,
        selected_modcod: None,
        achieved_info_rate_bps,
        margin_db: 3.0,
        atmospheric_db: 0.0,
        off_boresight_rad: None,
        pointing_loss_db: None,
        above_min_elevation: true,
    }
}

/// Hand-built gate window (absolute `et` endpoints; the tca fields are
/// inert to the membership gate).
fn window(start_epoch_et: f64, end_epoch_et: f64) -> AccessWindow {
    AccessWindow {
        start_epoch_et,
        end_epoch_et,
        duration_s: end_epoch_et - start_epoch_et,
        tca_epoch_et: 0.5 * (start_epoch_et + end_epoch_et),
        tca_range_km: 1000.0,
        max_elevation_rad: None,
        observer_id: None,
        target_id: None,
    }
}

/// Contact result on a regular source grid: one sample per rate-column
/// entry at `step_s` starting at [`EPOCH_ET_S`].
fn contact(step_s: f64, rates: &[Option<f64>]) -> ContactResult {
    ContactResult {
        windows: Vec::new(),
        series: rates
            .iter()
            .enumerate()
            .map(|(i, &rate)| sample(EPOCH_ET_S + i as f64 * step_s, rate))
            .collect(),
    }
}

fn node(name: &str) -> NodeId {
    NodeId::new(name).expect("test node id is non-empty")
}

fn expect_validation_error<T: std::fmt::Debug>(
    result: Result<T, native_core::runtime::errors::LeibnizError>,
    needles: &[&str],
) {
    let err = result.expect_err("input should be rejected").to_string();
    for needle in needles {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}

// ---------------------------------------------------------------------------
// bits_per_step — THE SINGLE ROUNDING POINT
// ---------------------------------------------------------------------------

/// Integer products round-trip EXACTLY through the single rounding
/// point (the closed-form-oracle guarantee) and zero inputs yield zero
/// bits.
#[test]
fn bits_per_step_integer_products_round_trip_exactly() {
    for (rate_bps, dt_s, expected) in [
        (2.0e6, 64.0, 128_000_000_u64),
        (1.0, 1.0, 1),
        (9600.0, 10.0, 96_000),
        (1.0e9, 86_400.0, 86_400_000_000_000),
        (0.0, 512.0, 0),
        (1.0e9, 0.0, 0),
    ] {
        assert_eq!(
            bits_per_step(rate_bps, dt_s).expect("valid inputs should pass"),
            expected,
            "rate {rate_bps} bit/s over {dt_s} s"
        );
    }
}

/// Fractional products floor DOWN to whole bits — never round to
/// nearest, never up.
#[test]
fn bits_per_step_fractional_products_floor_down() {
    for (rate_bps, dt_s, expected) in [
        (1.5, 1.0, 1_u64),
        (0.999_999, 1.0, 0),
        (1.0e6, 0.5000004, 500_000),
        (10.0 / 3.0, 1.0, 3),
    ] {
        assert_eq!(
            bits_per_step(rate_bps, dt_s).expect("valid inputs should pass"),
            expected,
            "rate {rate_bps} bit/s over {dt_s} s"
        );
    }
}

/// The exact-integer bound: a product of exactly `2^53` is accepted
/// (still exactly representable); anything strictly above rejects
/// loudly — never silently saturates.
#[test]
fn bits_per_step_boundary_at_two_pow_53() {
    assert_eq!(
        bits_per_step(TWO_POW_53, 1.0).expect("2^53 exactly should pass"),
        9_007_199_254_740_992
    );
    expect_validation_error(bits_per_step(TWO_POW_53, 2.0), &["bits_per_step", "2^53"]);
    expect_validation_error(
        bits_per_step(f64::MAX, f64::MAX),
        &["bits_per_step", "2^53"],
    );
}

/// Non-finite / negative inputs reject with the field named — never
/// silently clamp.
#[test]
fn bits_per_step_rejects_invalid_inputs() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0] {
        expect_validation_error(bits_per_step(bad, 1.0), &["bits_per_step", "rate_bps"]);
        expect_validation_error(bits_per_step(1.0, bad), &["bits_per_step", "dt_s"]);
    }
}

// ---------------------------------------------------------------------------
// Duplex::validate
// ---------------------------------------------------------------------------

/// Accept/reject sweep: FDD is always valid; a half-duplex share is
/// valid on the CLOSED interval [0, 1] (both endpoints dedicate every
/// shared step to one direction) and rejected outside it or non-finite.
#[test]
fn duplex_validation_sweep() {
    Duplex::Fdd.validate().expect("FDD is always valid");
    for share in [0.0, 0.25, 0.5, 1.0] {
        Duplex::HalfDuplex {
            downlink_share: share,
        }
        .validate()
        .unwrap_or_else(|err| panic!("share {share} should validate: {err}"));
    }
    for share in [-0.1, 1.5, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        expect_validation_error(
            Duplex::HalfDuplex {
                downlink_share: share,
            }
            .validate(),
            &["downlink_share", "[0.0, 1.0]"],
        );
    }
}

// ---------------------------------------------------------------------------
// channel_from_contact — the C1-C4 capacity derivation
// ---------------------------------------------------------------------------

/// Default grid (`step_s == source_step_s`): closed flags match gate
/// window membership with BOTH endpoints inclusive (including a
/// degenerate single-instant window), and the edge identity fields
/// carry through unchanged.
#[test]
fn default_grid_closure_gate_membership_inclusive_endpoints() {
    let step_s = 10.0;
    let n = 13;
    let rates = vec![Some(2.0e6); n];
    let result = contact(step_s, &rates);
    // Window endpoints ON grid samples, computed as the PRODUCT — the
    // exact formula the lowering marches — plus a degenerate one-sample
    // window: i = 2..=5 and i = 10 must be closed.
    let gate_windows = [
        window(EPOCH_ET_S + 2.0 * step_s, EPOCH_ET_S + 5.0 * step_s),
        window(EPOCH_ET_S + 10.0 * step_s, EPOCH_ET_S + 10.0 * step_s),
    ];
    let grid = ChannelGrid {
        start_et_s: EPOCH_ET_S,
        step_s,
        sample_count: n,
        source_step_s: step_s,
    };
    let channel = channel_from_contact(
        &result,
        &gate_windows,
        grid,
        1.0,
        1.0e6,
        node("sc"),
        node("gs"),
        LinkDirection::Downlink,
    )
    .expect("default-grid lowering should succeed");

    assert_eq!(channel.from, node("sc"));
    assert_eq!(channel.to, node("gs"));
    assert_eq!(channel.direction, LinkDirection::Downlink);
    assert_eq!(channel.rate_bps.len(), n);
    assert_eq!(channel.closed.len(), n);
    channel.validate_shape().expect("lowered shape is valid");
    for (i, &closed) in channel.closed.iter().enumerate() {
        let t_i = EPOCH_ET_S + i as f64 * step_s;
        let inside = gate_windows
            .iter()
            .any(|w| t_i >= w.start_epoch_et && t_i <= w.end_epoch_et);
        assert_eq!(closed, inside, "closed[{i}] at t = {t_i}");
        assert_eq!(closed, (2..=5).contains(&i) || i == 10, "closed[{i}]");
    }
}

/// Window edges BETWEEN grid samples quantize to the grid (the
/// documented v1 ZOH approximation, identical to C6 step 5c): a window
/// [start + 15 s, start + 35 s] on a 10 s grid closes exactly the
/// t = 20 s and t = 30 s samples.
#[test]
fn window_edges_between_samples_quantize_to_the_grid() {
    let step_s = 10.0;
    let n = 6;
    let rates = vec![Some(1.0e6); n];
    let result = contact(step_s, &rates);
    let gate_windows = [window(EPOCH_ET_S + 15.0, EPOCH_ET_S + 35.0)];
    let channel = channel_from_contact(
        &result,
        &gate_windows,
        ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: n,
            source_step_s: step_s,
        },
        1.0,
        0.0,
        node("sc"),
        node("gs"),
        LinkDirection::Downlink,
    )
    .expect("lowering should succeed");

    assert_eq!(channel.closed, vec![false, false, true, true, false, false]);
}

/// The rate column: the C4 modem achieved rate when present
/// (`rate * (1 - FER)`), the raw information-rate fallback otherwise
/// (FER 0.0 — the FROZEN fallback), BOTH scaled by the overhead
/// efficiency — asserted with exact `==` (products of exactly
/// representable factors).
#[test]
fn rate_column_modem_present_vs_fallback_with_overhead_scaling() {
    let step_s = 10.0;
    let overhead_efficiency = 0.75;
    let fallback_rate_bps = 1.0e6;
    // Modem present on the first half of the pass, absent after.
    let rates: Vec<Option<f64>> = (0..8).map(|i| (i < 4).then_some(2.0e6)).collect();
    let result = contact(step_s, &rates);
    let channel = channel_from_contact(
        &result,
        &[window(EPOCH_ET_S, EPOCH_ET_S + 7.0 * step_s)],
        ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: 8,
            source_step_s: step_s,
        },
        overhead_efficiency,
        fallback_rate_bps,
        node("sc"),
        node("gs"),
        LinkDirection::Downlink,
    )
    .expect("lowering should succeed");

    for (i, &rate) in channel.rate_bps.iter().enumerate() {
        let expected = if i < 4 {
            2.0e6 * overhead_efficiency
        } else {
            fallback_rate_bps * overhead_efficiency
        };
        assert_eq!(rate, expected, "rate_bps[{i}]");
    }
    // Overhead of exactly 1.0 leaves the columns bit-identical to the
    // source rates (no hidden scaling).
    let unscaled = channel_from_contact(
        &result,
        &[],
        ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: 8,
            source_step_s: step_s,
        },
        1.0,
        fallback_rate_bps,
        node("sc"),
        node("gs"),
        LinkDirection::Downlink,
    )
    .expect("lowering should succeed");
    for (i, &rate) in unscaled.rate_bps.iter().enumerate() {
        let expected = rates[i].unwrap_or(fallback_rate_bps);
        assert_eq!(rate, expected, "unscaled rate_bps[{i}]");
    }
}

/// Explicit finer grid: the source index is the single-home ZOH floor
/// index (`floor(i * dt / source_step_s)`, clamped to the series end) —
/// each source sample's rate is held across its sub-steps, and sim
/// samples past the source span clamp to the last source sample.
#[test]
fn explicit_finer_grid_zoh_holds_source_samples_and_clamps() {
    let source_step_s = 8.0;
    let step_s = 2.0;
    // 4 source samples (offsets 0, 8, 16, 24 s) with distinct rates;
    // 17 sim samples (offsets 0..=32 s) run one source step PAST the
    // series end to exercise the clamp.
    let rates = [Some(1.0e6), Some(2.0e6), Some(3.0e6), Some(4.0e6)];
    let result = contact(source_step_s, &rates);
    let n = 17;
    let channel = channel_from_contact(
        &result,
        &[window(EPOCH_ET_S, EPOCH_ET_S + 32.0)],
        ChannelGrid {
            start_et_s: EPOCH_ET_S,
            step_s,
            sample_count: n,
            source_step_s,
        },
        1.0,
        0.5e6,
        node("sc"),
        node("gs"),
        LinkDirection::Downlink,
    )
    .expect("explicit-grid lowering should succeed");

    assert_eq!(channel.rate_bps.len(), n);
    assert_eq!(channel.closed.len(), n);
    for i in 0..n {
        // Hand-computed hold pattern: j = floor(i * 2 / 8) = floor(i/4),
        // clamped to the last source index 3 (exact binary steps — no
        // snap ambiguity).
        let j = (i / 4).min(3);
        assert_eq!(
            channel.rate_bps[i],
            rates[j].expect("fixture rates are all Some"),
            "rate_bps[{i}] should hold source sample {j}"
        );
        // The whole grid sits inside the single gate window.
        assert!(channel.closed[i], "closed[{i}]");
    }
}

/// Every lowering rejection names the offending field: grid scalars,
/// throughput scalars (the C6 rule-e bounds), an empty source series,
/// a default-grid length mismatch, and a non-finite series rate (the
/// defensive shape re-validation, naming the index).
#[test]
fn channel_from_contact_rejections() {
    let step_s = 10.0;
    let result = contact(step_s, &[Some(1.0e6), Some(1.0e6)]);
    let grid = ChannelGrid {
        start_et_s: EPOCH_ET_S,
        step_s,
        sample_count: 2,
        source_step_s: step_s,
    };
    let lower = |result: &ContactResult, grid: ChannelGrid, overhead: f64, fallback: f64| {
        channel_from_contact(
            result,
            &[],
            grid,
            overhead,
            fallback,
            node("sc"),
            node("gs"),
            LinkDirection::Downlink,
        )
    };

    // Grid scalar rules.
    for bad_start in [f64::NAN, f64::INFINITY] {
        let mut bad = grid;
        bad.start_et_s = bad_start;
        expect_validation_error(lower(&result, bad, 1.0, 0.0), &["start_et_s", "finite"]);
    }
    for bad_step in [f64::NAN, 0.0, -1.0] {
        let mut bad = grid;
        bad.step_s = bad_step;
        expect_validation_error(lower(&result, bad, 1.0, 0.0), &["step_s", "> 0"]);
    }
    for bad_step in [f64::NAN, 0.0, -1.0] {
        let mut bad = grid;
        bad.source_step_s = bad_step;
        expect_validation_error(lower(&result, bad, 1.0, 0.0), &["source_step_s", "> 0"]);
    }
    let mut bad = grid;
    bad.sample_count = 0;
    expect_validation_error(lower(&result, bad, 1.0, 0.0), &["sample_count", ">= 1"]);

    // Throughput scalar rules.
    for bad_overhead in [0.0, -0.25, 1.5, f64::NAN, f64::INFINITY] {
        expect_validation_error(
            lower(&result, grid, bad_overhead, 0.0),
            &["overhead_efficiency", "<= 1"],
        );
    }
    for bad_fallback in [-1.0, f64::NAN, f64::INFINITY] {
        expect_validation_error(
            lower(&result, grid, 1.0, bad_fallback),
            &["fallback_rate_bps", ">= 0"],
        );
    }

    // Empty source series.
    let empty = ContactResult {
        windows: Vec::new(),
        series: Vec::new(),
    };
    expect_validation_error(lower(&empty, grid, 1.0, 0.0), &["series", "non-empty"]);

    // Default-grid length mismatch (step_s == source_step_s but the
    // series is shorter than the grid).
    let mut mismatched = grid;
    mismatched.sample_count = 3;
    expect_validation_error(
        lower(&result, mismatched, 1.0, 0.0),
        &["series length 2", "sample_count 3"],
    );

    // A non-finite achieved rate in the series is caught by the
    // defensive shape re-validation, naming the index.
    let corrupted = contact(step_s, &[Some(1.0e6), Some(f64::NAN)]);
    expect_validation_error(lower(&corrupted, grid, 1.0, 0.0), &["rate_bps[1]"]);
}

/// `DirectedChannel::validate_shape` at the public seam: equal non-zero
/// lengths pass; empty, mismatched, and non-finite/negative rate series
/// reject naming the field (and index).
#[test]
fn directed_channel_validate_shape() {
    let valid = DirectedChannel {
        from: node("gs"),
        to: node("sc"),
        direction: LinkDirection::Uplink,
        rate_bps: vec![0.0, 1.0e6],
        closed: vec![false, true],
    };
    valid.validate_shape().expect("valid shape should pass");

    let mut empty = valid.clone();
    empty.rate_bps.clear();
    empty.closed.clear();
    expect_validation_error(empty.validate_shape(), &["rate_bps", "non-zero"]);

    let mut mismatched = valid.clone();
    mismatched.closed.push(true);
    expect_validation_error(mismatched.validate_shape(), &["rate_bps", "closed"]);

    for bad in [f64::NAN, f64::INFINITY, -1.0] {
        let mut invalid_rate = valid.clone();
        invalid_rate.rate_bps[0] = bad;
        expect_validation_error(invalid_rate.validate_shape(), &["rate_bps[0]"]);
    }
}

/// Bit-identical replay (the REQUIRED N1 determinism invariant): two
/// independent lowerings of the same inputs — including an uplink edge
/// and a half-open modem column — compare equal with full struct `==`.
#[test]
fn channel_from_contact_deterministic_replay() {
    let build = || {
        let step_s = 5.0;
        let rates: Vec<Option<f64>> = (0..9).map(|j| (j % 3 != 0).then_some(1.7e6)).collect();
        let result = contact(step_s, &rates);
        channel_from_contact(
            &result,
            &[window(EPOCH_ET_S + 10.0, EPOCH_ET_S + 30.0)],
            ChannelGrid {
                start_et_s: EPOCH_ET_S,
                step_s,
                sample_count: 9,
                source_step_s: step_s,
            },
            0.9,
            1.1e6,
            node("gs"),
            node("sc"),
            LinkDirection::Uplink,
        )
        .expect("lowering should succeed")
    };
    assert_eq!(build(), build(), "replay must be bit-identical");
}
