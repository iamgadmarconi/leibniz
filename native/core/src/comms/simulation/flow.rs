//! Recorder fill/drain data-flow march (C6, domain core).
//!
//! FROZEN conventions: time is TDB `et` seconds past J2000 (this module
//! works purely on the RELATIVE grid `i * step_s`; the C6 service
//! assembles absolute times); throughput convention `achieved_bits` =
//! integral of `rate * (1 - FER)` over scheduled-intersect-link-closed
//! intervals — the `drain_rate_bps` series handed in already embeds it;
//! margin sign `margin_db = achieved - required`; overflow policy v1 is
//! drop-new (overflow discards the NEWEST bits, applied AFTER the
//! step's drain); fully deterministic — no RNG anywhere (bit-identical
//! replay is a frozen test invariant). Fills/volumes are bits carried
//! as f64 (exact for integer counts up to 2^53).
//!
//! ZOH quantization is a documented v1 approximation: rates and the
//! closure gate are evaluated at each step-start sample and held across
//! the step, so window edges between grid points are quantized to the
//! grid.

use crate::{
    comms::simulation::profile::DataGenerationProfile,
    mission::comms::RecorderSpec,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Maximum number of samples one data-flow march may cover.
///
/// Every sample produces a full six-channel output row, so the cap is
/// per-row-cost calibrated (compare `MAX_LINK_BUDGET_SAMPLES` in
/// `comms/link/service.rs`, same value).
pub const MAX_DATA_FLOW_SAMPLES: usize = 1_000_000;

/// Borrowed input to one recorder fill/drain march.
#[derive(Debug, Clone, Copy)]
pub struct DataFlowInput<'a> {
    /// Onboard data-generation profile (times relative to sim start).
    pub profile: &'a DataGenerationProfile,
    /// Onboard recorder capacity / initial-fill spec.
    pub recorder: &'a RecorderSpec,
    /// Fixed march step, seconds.
    pub step_s: f64,
    /// Per-sample SCHEDULED drain (downlink) rate, bit/s — already
    /// carrying the modem achieved-rate semantics (`rate * (1 - FER)`).
    pub drain_rate_bps: &'a [f64],
    /// Per-sample link-closed flag (the recorder drains only while the
    /// link is closed).
    pub link_closed: &'a [bool],
}

/// Per-sample output series of one recorder fill/drain march (channels
/// parallel to the input sample grid; all six have exactly `n` entries).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DataFlowOutput {
    /// Recorder fill at each sample, bits.
    pub fill_bits: Vec<f64>,
    /// Generation rate at each sample, bit/s.
    pub generation_rate_bps: Vec<f64>,
    /// ACHIEVED downlink (drain) rate over the step starting at each
    /// sample, bit/s — after the starvation clamp, so its per-step
    /// integral equals `cumulative_downlinked_bits` exactly. The final
    /// sample is `0.0` (no step follows it).
    pub downlink_rate_bps: Vec<f64>,
    /// Running total of generated volume at each sample, bits.
    pub cumulative_generated_bits: Vec<f64>,
    /// Running total of downlinked volume at each sample, bits.
    pub cumulative_downlinked_bits: Vec<f64>,
    /// Running total of dropped (overflow) volume at each sample, bits.
    pub cumulative_dropped_bits: Vec<f64>,
}

/// Deterministic recorder fill/drain simulator (C6 data-volume core).
pub struct DataFlowSim;

impl DataFlowSim {
    /// March the recorder fill/drain over the sampled contact series.
    ///
    /// FROZEN march (tests replay it bit-identically), for each sample
    /// `i` in `0..n`:
    /// 1. Record state-at-sample: `fill_bits[i]`,
    ///    `cumulative_generated_bits[i]`,
    ///    `cumulative_downlinked_bits[i]`, `cumulative_dropped_bits[i]`.
    /// 2. `gen_rate = profile.rate_bps(i as f64 * step_s)` — the
    ///    relative grid time is computed as the PRODUCT, never by
    ///    repeated addition; `generation_rate_bps[i] = gen_rate`.
    /// 3. If `i == n - 1`: `downlink_rate_bps[i] = 0.0` (no step follows
    ///    the final sample) and stop. Otherwise execute the step
    ///    covering the interval from sample `i` to sample `i + 1`:
    ///    `generated = gen_rate * step_s`;
    ///    `scheduled_bps = if link_closed[i] { drain_rate_bps[i] } else { 0.0 }`;
    ///    `drained = min(scheduled_bps * step_s, fill + generated)` —
    ///    the never-negative-fill guarantee; pass-through is allowed
    ///    (documented v1 choice): bits generated within the step may be
    ///    downlinked within the same step;
    ///    `after = fill + generated - drained`;
    ///    `fill = min(after, capacity)` and `dropped = after - fill` —
    ///    drop-new policy: overflow discards the NEWEST bits, applied
    ///    AFTER the step's drain. The min form keeps the fill within
    ///    capacity EXACTLY BY CONSTRUCTION for every capacity (the
    ///    algebraically equivalent `fill = after - max(after - capacity,
    ///    0.0)` can round an ulp ABOVE a non-dyadic capacity); any
    ///    rounding lands in `dropped` instead. Accumulate the three
    ///    running totals; `downlink_rate_bps[i] = drained / step_s` (the
    ///    ACHIEVED rate after the starvation clamp).
    ///
    /// Invariants guaranteed by construction:
    /// - `fill` stays within `0.0..=capacity` at every sample (exact:
    ///   the fill is assigned `min(after, capacity)` directly).
    /// - Per-step conservation `generated = drained + dropped + Δfill`
    ///   holds exactly in real arithmetic, so the sampled identity
    ///   `cumulative_generated - cumulative_downlinked -
    ///   cumulative_dropped - (fill - fill_bits[0])` is zero up to f64
    ///   rounding.
    /// - `dropped` in a step never exceeds that step's `generated` bits
    ///   (the drain and the at-most-capacity start bound it), so the
    ///   accepted stream (`generated - dropped`) is non-decreasing —
    ///   the analysis latency metric relies on this.
    ///
    /// # Errors
    ///
    /// Rejects loudly (`LeibnizError::validation` naming the field):
    /// invalid profile or recorder (re-run defensively); `step_s` not
    /// finite or not strictly positive; `n = drain_rate_bps.len()` of
    /// zero, unequal to `link_closed.len()`, or above
    /// [`MAX_DATA_FLOW_SAMPLES`]; any non-finite or negative
    /// `drain_rate_bps` entry. Additionally, a step whose per-step
    /// volume overflows f64 (a validated-finite rate times a huge step,
    /// or the generated volume added to the fill) rejects at the
    /// offending sample instead of poisoning the output channels with
    /// NaN/inf.
    pub fn run(input: &DataFlowInput<'_>) -> LeibnizResult<DataFlowOutput> {
        input.profile.validate()?;
        input.recorder.validate()?;
        if !input.step_s.is_finite() || input.step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "data-flow step_s must be finite and > 0, got {}",
                input.step_s
            )));
        }
        let n = input.drain_rate_bps.len();
        if n == 0 {
            return Err(LeibnizError::validation(
                "data-flow drain_rate_bps must contain at least 1 sample, got 0".to_string(),
            ));
        }
        if input.link_closed.len() != n {
            return Err(LeibnizError::validation(format!(
                "data-flow link_closed length ({}) must equal drain_rate_bps length ({n})",
                input.link_closed.len()
            )));
        }
        if n > MAX_DATA_FLOW_SAMPLES {
            return Err(LeibnizError::validation(format!(
                "data-flow sample count ({n}) exceeds the supported limit \
                 MAX_DATA_FLOW_SAMPLES = {MAX_DATA_FLOW_SAMPLES}"
            )));
        }
        for (index, &rate_bps) in input.drain_rate_bps.iter().enumerate() {
            if !rate_bps.is_finite() || rate_bps < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "data-flow drain_rate_bps[{index}] must be finite and >= 0, got {rate_bps}"
                )));
            }
        }

        let capacity = input.recorder.capacity_bits();
        let mut fill = input.recorder.initial_fill_bits();
        let mut gen_cum = 0.0;
        let mut down_cum = 0.0;
        let mut drop_cum = 0.0;

        let mut output = DataFlowOutput {
            fill_bits: Vec::with_capacity(n),
            generation_rate_bps: Vec::with_capacity(n),
            downlink_rate_bps: Vec::with_capacity(n),
            cumulative_generated_bits: Vec::with_capacity(n),
            cumulative_downlinked_bits: Vec::with_capacity(n),
            cumulative_dropped_bits: Vec::with_capacity(n),
        };

        for i in 0..n {
            // (1) State-at-sample.
            output.fill_bits.push(fill);
            output.cumulative_generated_bits.push(gen_cum);
            output.cumulative_downlinked_bits.push(down_cum);
            output.cumulative_dropped_bits.push(drop_cum);
            // (2) Rates on the relative grid (product, never repeated
            // addition — keeps the grid time exact for dyadic steps;
            // the index cast is exact below MAX_DATA_FLOW_SAMPLES).
            let gen_rate = input.profile.rate_bps(i as f64 * input.step_s);
            output.generation_rate_bps.push(gen_rate);
            // (3) Step to sample i + 1 (none follows the final sample).
            if i == n - 1 {
                output.downlink_rate_bps.push(0.0);
                break;
            }
            // Overflow guards: every rate is validated finite, but a
            // finite rate times a huge step (or added to the fill) can
            // still overflow f64 and would poison the remaining channels
            // with NaN/inf under an Ok status — reject loudly instead.
            let generated = gen_rate * input.step_s;
            if !generated.is_finite() || !(fill + generated).is_finite() {
                return Err(LeibnizError::validation(format!(
                    "data-flow generated volume over the step starting at sample {i} \
                     overflows f64 (generation rate {gen_rate} bit/s over step_s = {} s \
                     on fill {fill} bits)",
                    input.step_s
                )));
            }
            let scheduled_bps = if input.link_closed[i] {
                input.drain_rate_bps[i]
            } else {
                0.0
            };
            let scheduled_bits = scheduled_bps * input.step_s;
            if !scheduled_bits.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "data-flow scheduled drain volume over the step starting at sample {i} \
                     overflows f64 (drain_rate_bps[{i}] = {scheduled_bps} bit/s over \
                     step_s = {} s)",
                    input.step_s
                )));
            }
            let drained = f64::min(scheduled_bits, fill + generated);
            let after = fill + generated - drained;
            // Drop-new clamp, exact by construction: the fill is assigned
            // `min(after, capacity)` directly (never `after - dropped`,
            // whose rounding can land an ulp above a non-dyadic
            // capacity); the rounding, if any, lands in `dropped`.
            let clamped = f64::min(after, capacity);
            let dropped = after - clamped;
            fill = clamped;
            gen_cum += generated;
            down_cum += drained;
            drop_cum += dropped;
            output.downlink_rate_bps.push(drained / input.step_s);
        }
        Ok(output)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Run the march over explicit series, panicking on rejection.
    fn run_flow(
        profile: &DataGenerationProfile,
        recorder: &RecorderSpec,
        step_s: f64,
        drain_rate_bps: &[f64],
        link_closed: &[bool],
    ) -> DataFlowOutput {
        DataFlowSim::run(&DataFlowInput {
            profile,
            recorder,
            step_s,
            drain_rate_bps,
            link_closed,
        })
        .expect("data-flow march should run")
    }

    fn assert_bits_identical(a: &[f64], b: &[f64], channel: &str) {
        assert_eq!(a.len(), b.len(), "channel {channel} length");
        for (i, (x, y)) in a.iter().zip(b).enumerate() {
            assert_eq!(
                x.to_bits(),
                y.to_bits(),
                "channel {channel} sample {i}: {x} vs {y}"
            );
        }
    }

    /// MILESTONE KEY TEST (plan oracle, tolerance 1e-12 RELATIVE):
    /// per-sample conservation over a run exercising overflow between
    /// contact windows AND starvation inside one.
    #[test]
    fn conservation_generated_equals_downlinked_plus_stored_plus_dropped() {
        let profile = DataGenerationProfile::DutyCycled {
            rate_bps: 1234.567,
            period_s: 300.0,
            duty_fraction: 0.7,
        };
        let recorder = RecorderSpec::new(200_000.0, 250.0).expect("recorder should build");
        let n = 4000;
        let step_s = 1.5;
        let drain_rate_bps = vec![5678.9; n];
        let mut link_closed = vec![false; n];
        link_closed[500..900].fill(true);
        link_closed[1800..2000].fill(true);
        link_closed[3000..3600].fill(true);

        let out = run_flow(&profile, &recorder, step_s, &drain_rate_bps, &link_closed);

        // All six channels carry exactly n entries.
        assert_eq!(out.fill_bits.len(), n);
        assert_eq!(out.generation_rate_bps.len(), n);
        assert_eq!(out.downlink_rate_bps.len(), n);
        assert_eq!(out.cumulative_generated_bits.len(), n);
        assert_eq!(out.cumulative_downlinked_bits.len(), n);
        assert_eq!(out.cumulative_dropped_bits.len(), n);

        // The case must exercise both overflow (dropped bits accrued) and
        // starvation (fill clamped to exactly 0.0 inside a window).
        assert!(
            out.cumulative_dropped_bits[n - 1] > 0.0,
            "case must exercise overflow"
        );
        assert!(
            out.fill_bits.contains(&0.0),
            "case must exercise starvation"
        );

        for i in 0..n {
            let residual = (out.cumulative_generated_bits[i]
                - out.cumulative_downlinked_bits[i]
                - out.cumulative_dropped_bits[i]
                - (out.fill_bits[i] - out.fill_bits[0]))
                .abs();
            let tolerance = 1e-12 * f64::max(1.0, out.cumulative_generated_bits[i]);
            assert!(
                residual <= tolerance,
                "conservation residual {residual} above tolerance {tolerance} at sample {i}"
            );
        }
    }

    /// MILESTONE KEY TEST (plan oracle: analytic constant-rate
    /// fill/drain, single rectangular contact window, closed-form fill
    /// trajectory, exact). Dyadic numbers make every f64 op exact, so
    /// strict equality against the closed form holds sample by sample.
    #[test]
    fn constant_rate_fill_drain_matches_closed_form_exactly() {
        let rate_bps = 1024.0;
        let drain_bps = 4096.0;
        let step_s = 0.5;
        let profile = DataGenerationProfile::ConstantRate { rate_bps };
        let recorder = RecorderSpec::new(1_048_576.0, 0.0).expect("recorder should build");
        let n = 1000;
        let (k1, k2) = (400_usize, 700_usize); // window [k1, k2)
        let drain_rate_bps = vec![drain_bps; n];
        let mut link_closed = vec![false; n];
        link_closed[k1..k2].fill(true);

        let out = run_flow(&profile, &recorder, step_s, &drain_rate_bps, &link_closed);

        // Closed form in t_i = i * 0.5: linear fill at r before the
        // window, linear decrease at (d - r) clamped at 0.0 inside it,
        // linear refill at r after it. Window times: t = 200.0 s to
        // t = 350.0 s; fill at window start r * 200 = 204800 bits.
        for (i, &fill) in out.fill_bits.iter().enumerate() {
            let t_i = i as f64 * step_s;
            let expected = if i <= k1 {
                rate_bps * t_i
            } else if i <= k2 {
                f64::max(204_800.0 - (drain_bps - rate_bps) * (t_i - 200.0), 0.0)
            } else {
                rate_bps * (t_i - 350.0)
            };
            assert_eq!(
                fill, expected,
                "fill_bits[{i}] = {fill} must equal closed form {expected} exactly"
            );
        }
    }

    /// MILESTONE KEY TEST (plan oracle: overflow onset epoch closed
    /// form, exact). No drain; onset at t* = (capacity - fill0) / rate.
    #[test]
    fn overflow_onset_epoch_matches_closed_form() {
        let rate_bps = 512.0;
        let capacity = 65_536.0;
        let step_s = 1.0;
        let n = 300;
        let profile = DataGenerationProfile::ConstantRate { rate_bps };
        let drain_rate_bps = vec![0.0; n];
        let link_closed = vec![false; n];

        // (fill0, closed-form onset t* = (capacity - fill0) / rate)
        for (fill0, t_star) in [(0.0, 128.0), (16_384.0, 96.0)] {
            let recorder = RecorderSpec::new(capacity, fill0).expect("recorder should build");
            let out = run_flow(&profile, &recorder, step_s, &drain_rate_bps, &link_closed);

            let onset_index = (t_star / step_s) as usize;
            assert_eq!(
                out.fill_bits[onset_index], capacity,
                "fill must reach capacity exactly at t* = {t_star}"
            );
            for (i, &dropped) in out.cumulative_dropped_bits.iter().enumerate() {
                let t_i = i as f64 * step_s;
                let expected = if i <= onset_index {
                    0.0
                } else {
                    (t_i - t_star) * rate_bps
                };
                assert_eq!(
                    dropped, expected,
                    "cumulative_dropped_bits[{i}] for fill0 = {fill0}"
                );
            }
            // The first step with a cumulative-dropped increase starts
            // exactly at t = t*.
            let first_dropping_step = (0..n - 1)
                .find(|&i| out.cumulative_dropped_bits[i + 1] > out.cumulative_dropped_bits[i])
                .expect("overflow must occur");
            assert_eq!(first_dropping_step as f64 * step_s, t_star);
        }
    }

    /// MILESTONE KEY TEST (determinism, to_bits tolerance 0): two runs
    /// on identical inputs replay bit-identically across all channels.
    #[test]
    fn two_identical_runs_bit_identical() {
        let profile = DataGenerationProfile::PiecewiseTimeline {
            steps: vec![
                (0.0, 3333.3),
                (100.0, 0.0),
                (250.0, 7777.7),
                (400.0, 123.456),
                (600.0, 4321.0),
            ],
        };
        let recorder = RecorderSpec::new(50_000.0, 1000.0).expect("recorder should build");
        let n = 1500;
        let step_s = 0.7;
        let drain_rate_bps = vec![9999.9; n];
        let mut link_closed = vec![false; n];
        link_closed[200..400].fill(true);
        link_closed[900..1100].fill(true);

        let first = run_flow(&profile, &recorder, step_s, &drain_rate_bps, &link_closed);
        let second = run_flow(&profile, &recorder, step_s, &drain_rate_bps, &link_closed);

        // The case must exercise both overflow and starvation.
        assert!(first.cumulative_dropped_bits[n - 1] > 0.0);
        assert!(first.fill_bits.contains(&0.0));

        assert_bits_identical(&first.fill_bits, &second.fill_bits, "fill_bits");
        assert_bits_identical(
            &first.generation_rate_bps,
            &second.generation_rate_bps,
            "generation_rate_bps",
        );
        assert_bits_identical(
            &first.downlink_rate_bps,
            &second.downlink_rate_bps,
            "downlink_rate_bps",
        );
        assert_bits_identical(
            &first.cumulative_generated_bits,
            &second.cumulative_generated_bits,
            "cumulative_generated_bits",
        );
        assert_bits_identical(
            &first.cumulative_downlinked_bits,
            &second.cumulative_downlinked_bits,
            "cumulative_downlinked_bits",
        );
        assert_bits_identical(
            &first.cumulative_dropped_bits,
            &second.cumulative_dropped_bits,
            "cumulative_dropped_bits",
        );
    }

    /// Starvation clamp: fill bottoms out at exactly 0.0, the starving
    /// step downlinks exactly (fill + generated) / step, and afterwards
    /// the achieved rate equals the generation rate (pass-through).
    #[test]
    fn drain_never_makes_fill_negative_and_supports_pass_through() {
        let rate_bps = 100.0;
        let step_s = 0.25;
        let profile = DataGenerationProfile::ConstantRate { rate_bps };
        let recorder = RecorderSpec::new(1_000_000.0, 500.0).expect("recorder should build");
        let n = 100;
        let window_start = 10;
        let drain_rate_bps = vec![10_000.0; n];
        let mut link_closed = vec![false; n];
        link_closed[window_start..].fill(true);

        let out = run_flow(&profile, &recorder, step_s, &drain_rate_bps, &link_closed);

        // The single starving step: everything available goes down.
        let generated_per_step = rate_bps * step_s;
        assert_eq!(
            out.downlink_rate_bps[window_start],
            (out.fill_bits[window_start] + generated_per_step) / step_s,
            "starving step must downlink exactly fill + generated"
        );
        // Afterwards fill is exactly 0.0 and stays there while the
        // window persists; the achieved rate equals the generation rate
        // (pass-through of bits generated within the step).
        for i in window_start + 1..n {
            assert_eq!(out.fill_bits[i], 0.0, "fill_bits[{i}] must be exactly 0.0");
            if i < n - 1 {
                assert_eq!(
                    out.downlink_rate_bps[i], out.generation_rate_bps[i],
                    "pass-through achieved rate at sample {i}"
                );
            }
        }
    }

    /// Drop-new accounting: saturation holds fill at capacity exactly
    /// and drops exactly the generated bits each step; the drain is
    /// applied BEFORE the drop, so dropping stops in the same step a
    /// drain window opens.
    #[test]
    fn drop_new_holds_fill_at_capacity() {
        let rate_bps = 1000.0;
        let capacity = 10_000.0;
        let step_s = 0.5;
        let profile = DataGenerationProfile::ConstantRate { rate_bps };
        // Start full: every no-drain step overflows immediately.
        let recorder = RecorderSpec::new(capacity, capacity).expect("recorder should build");
        let n = 60;
        let window_start = 30;
        let window_end = 50;
        let drain_rate_bps = vec![8000.0; n];
        let mut link_closed = vec![false; n];
        link_closed[window_start..window_end].fill(true);

        let out = run_flow(&profile, &recorder, step_s, &drain_rate_bps, &link_closed);

        let generated_per_step = rate_bps * step_s;
        for i in 0..=window_start {
            assert_eq!(
                out.fill_bits[i], capacity,
                "fill_bits[{i}] must sit at capacity bit-exactly"
            );
            assert_eq!(
                out.cumulative_dropped_bits[i],
                generated_per_step * i as f64,
                "dropped must accrue at exactly the generation rate per step"
            );
        }
        // Drain-before-drop order observable: the step at which the
        // window opens drains 4000 bits and drops nothing.
        assert_eq!(
            out.cumulative_dropped_bits[window_start + 1],
            out.cumulative_dropped_bits[window_start],
            "dropping must stop in the same step the drain begins"
        );
        assert_eq!(
            out.fill_bits[window_start + 1],
            capacity + generated_per_step - 8000.0 * step_s,
            "the window-opening step must drain, not drop"
        );
    }

    /// REGRESSION (drop-new clamp rounding): a fractional capacity finer
    /// than the ulp grid of the step's inflow must never leave the fill
    /// above capacity. With capacity 12345.678 bits and one 60 s step at
    /// 1e6 bit/s, the historical `fill = after - max(after - capacity,
    /// 0.0)` form rounds the fill to 12345.6780000031 (ABOVE capacity,
    /// later hard-rejected by the telemetry shape validation); the min
    /// form assigns the capacity exactly.
    #[test]
    fn overflow_clamp_holds_fill_at_fractional_capacity_exactly() {
        let capacity = 12_345.678;
        let profile = DataGenerationProfile::ConstantRate { rate_bps: 1.0e6 };
        let recorder = RecorderSpec::new(capacity, 0.0).expect("recorder should build");
        let out = run_flow(&profile, &recorder, 60.0, &[0.0; 3], &[false; 3]);

        for (i, &fill) in out.fill_bits.iter().enumerate() {
            assert!(
                fill <= capacity,
                "fill_bits[{i}] = {fill} must never exceed capacity {capacity}"
            );
        }
        // Every overflowing step clamps to capacity bit-exactly.
        assert_eq!(out.fill_bits[1], capacity);
        assert_eq!(out.fill_bits[2], capacity);
        assert!(
            out.cumulative_dropped_bits[2] > 0.0,
            "the case must exercise overflow"
        );
    }

    /// REGRESSION: validated-finite inputs whose per-step volume products
    /// overflow f64 are rejected loudly (naming the offending rate and
    /// step) instead of returning Ok with NaN fill / infinite dropped
    /// channels.
    #[test]
    fn per_step_volume_overflow_rejected() {
        let recorder = RecorderSpec::new(1000.0, 0.0).expect("recorder should build");

        // Generation-side overflow: 1e300 bit/s over a 1e10 s step.
        let hot_profile = DataGenerationProfile::ConstantRate { rate_bps: 1.0e300 };
        let err = DataFlowSim::run(&DataFlowInput {
            profile: &hot_profile,
            recorder: &recorder,
            step_s: 1.0e10,
            drain_rate_bps: &[0.0, 0.0],
            link_closed: &[false, false],
        })
        .expect_err("overflowing generated volume must be rejected")
        .to_string();
        for needle in ["generated volume", "overflows", "sample 0"] {
            assert!(err.contains(needle), "error '{err}' should contain '{needle}'");
        }

        // Drain-side overflow: quiet generation, 1e300 bit/s scheduled
        // drain over a 1e10 s step with the link closed.
        let quiet_profile = DataGenerationProfile::ConstantRate { rate_bps: 0.0 };
        let err = DataFlowSim::run(&DataFlowInput {
            profile: &quiet_profile,
            recorder: &recorder,
            step_s: 1.0e10,
            drain_rate_bps: &[1.0e300, 1.0e300],
            link_closed: &[true, true],
        })
        .expect_err("overflowing scheduled drain volume must be rejected")
        .to_string();
        for needle in ["scheduled drain volume", "overflows", "drain_rate_bps[0]"] {
            assert!(err.contains(needle), "error '{err}' should contain '{needle}'");
        }

        // Fill-plus-generated overflow: both individually finite, the sum
        // is not (huge recorder pre-loaded near f64::MAX).
        let big = 1.7e308;
        let full_recorder = RecorderSpec::new(big, big).expect("recorder should build");
        let warm_profile = DataGenerationProfile::ConstantRate { rate_bps: 1.7e307 };
        let err = DataFlowSim::run(&DataFlowInput {
            profile: &warm_profile,
            recorder: &full_recorder,
            step_s: 10.0,
            drain_rate_bps: &[0.0, 0.0],
            link_closed: &[false, false],
        })
        .expect_err("overflowing fill + generated must be rejected")
        .to_string();
        for needle in ["generated volume", "overflows", "fill"] {
            assert!(err.contains(needle), "error '{err}' should contain '{needle}'");
        }
    }

    /// A single-sample input records state only: no step follows.
    #[test]
    fn single_sample_input_produces_state_only() {
        let profile = DataGenerationProfile::ConstantRate { rate_bps: 777.0 };
        let recorder = RecorderSpec::new(1000.0, 123.0).expect("recorder should build");
        let out = run_flow(&profile, &recorder, 1.0, &[500.0], &[true]);

        assert_eq!(out.fill_bits, vec![123.0]);
        assert_eq!(out.generation_rate_bps, vec![777.0]);
        assert_eq!(out.downlink_rate_bps, vec![0.0]);
        assert_eq!(out.cumulative_generated_bits, vec![0.0]);
        assert_eq!(out.cumulative_downlinked_bits, vec![0.0]);
        assert_eq!(out.cumulative_dropped_bits, vec![0.0]);
    }

    /// Every input-validation rule rejects with a message naming the
    /// offending field.
    #[test]
    fn validation_rejections() {
        let profile = DataGenerationProfile::ConstantRate { rate_bps: 100.0 };
        let recorder = RecorderSpec::new(1000.0, 0.0).expect("recorder should build");

        fn expect_rejects(input: &DataFlowInput<'_>, needles: &[&str]) {
            let err = DataFlowSim::run(input)
                .expect_err("input should be rejected")
                .to_string();
            for needle in needles {
                assert!(
                    err.contains(needle),
                    "error '{err}' should contain '{needle}'"
                );
            }
        }

        let good = |drain: &'static [f64], closed: &'static [bool], step_s: f64| DataFlowInput {
            profile: &profile,
            recorder: &recorder,
            step_s,
            drain_rate_bps: drain,
            link_closed: closed,
        };

        // Zero / negative / NaN step_s.
        expect_rejects(&good(&[1.0], &[true], 0.0), &["step_s", "> 0"]);
        expect_rejects(&good(&[1.0], &[true], -0.5), &["step_s", "> 0"]);
        expect_rejects(&good(&[1.0], &[true], f64::NAN), &["step_s", "finite"]);

        // Empty slices.
        expect_rejects(&good(&[], &[], 1.0), &["drain_rate_bps", "at least 1"]);

        // Length mismatch.
        expect_rejects(
            &good(&[1.0, 2.0], &[true], 1.0),
            &["link_closed", "drain_rate_bps"],
        );

        // NaN and negative drain entries name the sample index.
        expect_rejects(
            &good(&[1.0, f64::NAN], &[true, true], 1.0),
            &["drain_rate_bps[1]", "finite"],
        );
        expect_rejects(
            &good(&[-1.0, 2.0], &[true, true], 1.0),
            &["drain_rate_bps[0]", ">= 0"],
        );

        // n above MAX_DATA_FLOW_SAMPLES.
        let oversize_drain = vec![0.0; MAX_DATA_FLOW_SAMPLES + 1];
        let oversize_closed = vec![false; MAX_DATA_FLOW_SAMPLES + 1];
        expect_rejects(
            &DataFlowInput {
                profile: &profile,
                recorder: &recorder,
                step_s: 1.0,
                drain_rate_bps: &oversize_drain,
                link_closed: &oversize_closed,
            },
            &["MAX_DATA_FLOW_SAMPLES", "exceeds"],
        );

        // Bubbled profile violation (defensive re-validation). An
        // invalid RecorderSpec cannot be constructed through its public
        // API (private fields, validating constructor), so the recorder
        // re-validation is defense in depth with no reachable test path.
        let bad_profile = DataGenerationProfile::ConstantRate { rate_bps: -5.0 };
        expect_rejects(
            &DataFlowInput {
                profile: &bad_profile,
                recorder: &recorder,
                step_s: 1.0,
                drain_rate_bps: &[1.0],
                link_closed: &[true],
            },
            &["ConstantRate", "rate_bps"],
        );
    }
}
