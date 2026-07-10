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
//!
//! C7 power extension (FROZEN):
//! - Power-gate ZOH rule: the transmit gate is decided at step start and
//!   held across the whole step — a gated step suppresses the WHOLE
//!   step's drain (its `scheduled_bps` becomes `0.0`).
//! - The battery march start state is spec-driven since P3:
//!   [`PowerFlowInput::initial_battery_wh`] (sourced from
//!   `PowerSubsystem::initial_battery_wh`, `initial_soc * capacity_wh`),
//!   validated within `[floor_wh, capacity_wh]`. The default
//!   `initial_soc = 1.0` starts the battery FULL (at `capacity_wh`) —
//!   bit-identical to the frozen pre-P3 behavior.
//! - The battery state is clamped with the direct min/max ASSIGNMENT
//!   form ([`battery_step_wh`]), so it lies within the closed interval
//!   `floor_wh..=capacity_wh` EXACTLY by construction at every sample.
//! - `transmit_gated[i] == true` means the drain at step `i` was
//!   suppressed by power: the link was closed and data was scheduled,
//!   power said no.
//! - When `power` is `None` the executed float operations are
//!   BIT-IDENTICAL to the C6 march (regression-locked) and the three
//!   power output channels stay empty.

use crate::{
    comms::simulation::{
        power::{PowerFlowInput, battery_delta_wh, battery_step_wh, transmit_gate_allows},
        profile::DataGenerationProfile,
    },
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
    /// Optional C7 power model gating the transmit (drain) side. `None`
    /// means ungated — the exact C6 behavior (regression-locked).
    pub power: Option<PowerFlowInput<'a>>,
}

/// Per-sample output series of one recorder fill/drain march (channels
/// parallel to the input sample grid; all six C6 channels have exactly
/// `n` entries; the OPTIONAL C7 power group is empty when the run had no
/// power input).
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
    /// OPTIONAL C7 power group: battery energy at each sample, Wh (empty
    /// `Vec` means the run had no power input).
    pub battery_wh: Vec<f64>,
    /// OPTIONAL C7 power group: total electrical load at each sample, W
    /// (empty `Vec` means the run had no power input).
    pub load_w: Vec<f64>,
    /// OPTIONAL C7 power group: whether the transmit gate BLOCKED the
    /// drain at each sample (empty `Vec` means the run had no power
    /// input).
    pub transmit_gated: Vec<bool>,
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
    /// FROZEN C7 power extension, active only when `power` is `Some(p)`
    /// (with `power: None` the executed float operations are
    /// BIT-IDENTICAL to the C6 march above — regression-locked). State:
    /// the battery `b` starts at `p.initial_battery_wh` (spec-driven
    /// since P3, validated within `[floor_wh, capacity_wh]`; the default
    /// subsystem value equals `capacity_wh` exactly — the frozen pre-P3
    /// start-FULL behavior, bit-identical). Starting EXACTLY at the
    /// floor is accepted: the gate's strictly-above-floor rule then
    /// keeps the first step gated (no special case). Per sample `i`:
    /// 1. State-at-sample additionally pushes `battery_wh[i] = b`
    ///    (before any update, mirroring `fill_bits`).
    /// 3. Final sample (`i == n - 1`): push the downlink `0.0` as today,
    ///    plus `load_w[n - 1] = p.base_load_w` and
    ///    `transmit_gated[n - 1] = false` (FROZEN: no step follows the
    ///    final sample; the recorded load is the base load only), then
    ///    stop. Step body, FROZEN order:
    ///    (a) `scheduled_bps` computed exactly as C6 (zero when
    ///    `link_closed[i]` is false);
    ///    (b) `want_transmit = scheduled_bps > 0.0`;
    ///    (c) `allowed = transmit_gate_allows(p.battery, b,
    ///    p.solar_input_w[i], p.base_load_w, p.transmit_load_w, step_s)`;
    ///    (d) `transmitting = want_transmit && allowed`; when
    ///    `want_transmit && !allowed`, `scheduled_bps` becomes `0.0` —
    ///    the power gate suppresses the WHOLE step's drain (ZOH: the
    ///    gate is decided at step start and held across the step);
    ///    (e) `transmit_gated[i] = want_transmit && !allowed`;
    ///    (f) the drain proceeds through the unchanged C6 code path
    ///    (overflow guards, starvation clamp, drop-new);
    ///    (g) `load_w_step = p.base_load_w` plus `p.transmit_load_w`
    ///    when transmitting; `load_w[i] = load_w_step`;
    ///    (h) battery update `b = battery_step_wh(p.battery, b,
    ///    p.solar_input_w[i] - load_w_step, step_s)`, clamped within
    ///    `floor_wh..=capacity_wh` exactly by construction; a non-finite
    ///    unclamped intermediate `b + delta` rejects loudly naming the
    ///    sample (mirroring the C6 per-step overflow guard).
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
    /// `drain_rate_bps` entry. When `power` is `Some(p)`: an invalid
    /// `p.battery` (re-run defensively); a `p.initial_battery_wh` that
    /// is non-finite, below `p.battery.floor_wh()`, or above
    /// `p.battery.capacity_wh()` (getters, never re-derived; exactly
    /// floor and exactly capacity are ACCEPTED); a non-finite or
    /// negative `p.base_load_w` or `p.transmit_load_w`; a `p.solar_input_w`
    /// length unequal to `n`; any non-finite or negative solar entry
    /// (naming the index). Additionally, a step whose per-step volume
    /// overflows f64 (a validated-finite rate times a huge step, the
    /// generated volume added to the fill, or the battery update)
    /// rejects at the offending sample instead of poisoning the output
    /// channels with NaN/inf.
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
        if let Some(p) = &input.power {
            p.battery.validate()?;
            // P3 march start state: within the closed battery interval
            // (both bounds through the single-home getters, never
            // re-derived). Exactly-floor and exactly-capacity are
            // accepted — starting exactly at the floor simply leaves
            // the first step gated (the strictly-above-floor gate rule).
            let floor_wh = p.battery.floor_wh();
            let capacity_wh = p.battery.capacity_wh();
            if !p.initial_battery_wh.is_finite()
                || p.initial_battery_wh < floor_wh
                || p.initial_battery_wh > capacity_wh
            {
                return Err(LeibnizError::validation(format!(
                    "data-flow power initial_battery_wh must be finite and within \
                     [floor_wh = {floor_wh}, capacity_wh = {capacity_wh}], got {}",
                    p.initial_battery_wh
                )));
            }
            if !p.base_load_w.is_finite() || p.base_load_w < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "data-flow power base_load_w must be finite and >= 0, got {}",
                    p.base_load_w
                )));
            }
            if !p.transmit_load_w.is_finite() || p.transmit_load_w < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "data-flow power transmit_load_w must be finite and >= 0, got {}",
                    p.transmit_load_w
                )));
            }
            if p.solar_input_w.len() != n {
                return Err(LeibnizError::validation(format!(
                    "data-flow power solar_input_w length ({}) must equal drain_rate_bps \
                     length ({n})",
                    p.solar_input_w.len()
                )));
            }
            for (index, &solar_w) in p.solar_input_w.iter().enumerate() {
                if !solar_w.is_finite() || solar_w < 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "data-flow power solar_input_w[{index}] must be finite and >= 0, \
                         got {solar_w}"
                    )));
                }
            }
        }

        let capacity = input.recorder.capacity_bits();
        let mut fill = input.recorder.initial_fill_bits();
        let mut gen_cum = 0.0;
        let mut down_cum = 0.0;
        let mut drop_cum = 0.0;
        // C7 power state: the march start is spec-driven since P3
        // (`initial_battery_wh`, validated within [floor_wh,
        // capacity_wh] above; the default subsystem value is full
        // capacity — the frozen pre-P3 behavior, bit-identical). The
        // value is unused (and the channels stay empty) when `power` is
        // `None`.
        let mut battery_state_wh = match &input.power {
            Some(p) => p.initial_battery_wh,
            None => 0.0,
        };
        let power_len = if input.power.is_some() { n } else { 0 };

        let mut output = DataFlowOutput {
            fill_bits: Vec::with_capacity(n),
            generation_rate_bps: Vec::with_capacity(n),
            downlink_rate_bps: Vec::with_capacity(n),
            cumulative_generated_bits: Vec::with_capacity(n),
            cumulative_downlinked_bits: Vec::with_capacity(n),
            cumulative_dropped_bits: Vec::with_capacity(n),
            battery_wh: Vec::with_capacity(power_len),
            load_w: Vec::with_capacity(power_len),
            transmit_gated: Vec::with_capacity(power_len),
        };

        for i in 0..n {
            // (1) State-at-sample.
            output.fill_bits.push(fill);
            output.cumulative_generated_bits.push(gen_cum);
            output.cumulative_downlinked_bits.push(down_cum);
            output.cumulative_dropped_bits.push(drop_cum);
            if input.power.is_some() {
                // C7: battery state BEFORE any update (mirrors fill_bits).
                output.battery_wh.push(battery_state_wh);
            }
            // (2) Rates on the relative grid (product, never repeated
            // addition — keeps the grid time exact for dyadic steps;
            // the index cast is exact below MAX_DATA_FLOW_SAMPLES).
            let gen_rate = input.profile.rate_bps(i as f64 * input.step_s);
            output.generation_rate_bps.push(gen_rate);
            // (3) Step to sample i + 1 (none follows the final sample).
            if i == n - 1 {
                output.downlink_rate_bps.push(0.0);
                if let Some(p) = &input.power {
                    // FROZEN: no step follows the final sample; the
                    // recorded load is the base load only, ungated.
                    output.load_w.push(p.base_load_w);
                    output.transmit_gated.push(false);
                }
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
            // (a) Scheduled rate exactly as C6 (zero when the link is
            // open at the step-start sample).
            let mut scheduled_bps = if input.link_closed[i] {
                input.drain_rate_bps[i]
            } else {
                0.0
            };
            // C7 power gate (ZOH: decided at step start, held across the
            // step). A gated step suppresses the WHOLE step's drain.
            let mut transmitting = false;
            if let Some(p) = &input.power {
                // (b) The step wants to transmit iff data is scheduled.
                let want_transmit = scheduled_bps > 0.0;
                // (c) Frozen gate rule, evaluated on the step-start state.
                let allowed = transmit_gate_allows(
                    p.battery,
                    battery_state_wh,
                    p.solar_input_w[i],
                    p.base_load_w,
                    p.transmit_load_w,
                    input.step_s,
                );
                // (d) Suppress the whole step's drain when power says no.
                transmitting = want_transmit && allowed;
                if want_transmit && !allowed {
                    scheduled_bps = 0.0;
                }
                // (e) Gated means: link closed, data scheduled, power no.
                output.transmit_gated.push(want_transmit && !allowed);
            }
            // (f) The drain proceeds through the unchanged C6 code path.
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
            if let Some(p) = &input.power {
                // (g) Electrical load over the step: the base load plus
                // the transmit load while actually transmitting.
                let load_w_step =
                    p.base_load_w + if transmitting { p.transmit_load_w } else { 0.0 };
                output.load_w.push(load_w_step);
                // (h) Battery update, clamped within floor..=capacity
                // exactly by construction; a non-finite unclamped
                // intermediate rejects loudly (mirrors the C6 per-step
                // overflow guard) instead of poisoning the channels.
                let net_power_w = p.solar_input_w[i] - load_w_step;
                let delta_wh = battery_delta_wh(p.battery, net_power_w, input.step_s);
                if !(battery_state_wh + delta_wh).is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "data-flow battery update over the step starting at sample {i} \
                         overflows f64 (net power {net_power_w} W over step_s = {} s on \
                         battery {battery_state_wh} Wh)",
                        input.step_s
                    )));
                }
                battery_state_wh =
                    battery_step_wh(p.battery, battery_state_wh, net_power_w, input.step_s);
            }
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
            power: None,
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
            power: None,
        })
        .expect_err("overflowing generated volume must be rejected")
        .to_string();
        for needle in ["generated volume", "overflows", "sample 0"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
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
            power: None,
        })
        .expect_err("overflowing scheduled drain volume must be rejected")
        .to_string();
        for needle in ["scheduled drain volume", "overflows", "drain_rate_bps[0]"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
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
            power: None,
        })
        .expect_err("overflowing fill + generated must be rejected")
        .to_string();
        for needle in ["generated volume", "overflows", "fill"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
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
            power: None,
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
                power: None,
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
                power: None,
            },
            &["ConstantRate", "rate_bps"],
        );
    }

    // ------------------------------------------------------------------
    // C7 power extension tests.
    // ------------------------------------------------------------------

    use crate::{math::rng::SeededRng, mission::power::BatterySpec};

    fn power_battery(
        capacity_wh: f64,
        dod: f64,
        charge_eff: f64,
        discharge_eff: f64,
    ) -> BatterySpec {
        BatterySpec::new(capacity_wh, dod, charge_eff, discharge_eff)
            .expect("battery spec should build")
    }

    fn assert_bools_identical(a: &[bool], b: &[bool], channel: &str) {
        assert_eq!(a.len(), b.len(), "channel {channel} length");
        for (i, (x, y)) in a.iter().zip(b).enumerate() {
            assert_eq!(x, y, "channel {channel} sample {i}");
        }
    }

    /// MILESTONE KEY TEST (plan oracle: energy balance over a synthetic
    /// orbit with a rectangular eclipse, tolerance 1e-9 RELATIVE per
    /// sample). Constant solar while lit, a contiguous zeroed block (the
    /// eclipse), constant base load, link always open: the battery
    /// trajectory is piecewise linear — slope
    /// `(S - base) * charge_eff / 3600` Wh/s while lit and charging
    /// (until the capacity clamp breakpoint) and
    /// `-base / discharge_eff / 3600` Wh/s in eclipse (until the floor
    /// clamp breakpoint) — with exact breakpoint sample indices. The
    /// chosen dyadic parameters make every f64 op exact, so the closed
    /// form holds far inside the 1e-9 tolerance.
    #[test]
    fn energy_balance_matches_rectangular_eclipse_closed_form() {
        // capacity 128 Wh, DoD 0.75: floor exactly 32 Wh. Charging step:
        // (240 - 120) W * 60 s / 3600 * 0.5 = +1 Wh; eclipse discharge
        // step: -120 W * 60 s / 3600 / 0.5 = -4 Wh.
        let battery = power_battery(128.0, 0.75, 0.5, 0.5);
        let solar_lit_w = 240.0;
        let base_load_w = 120.0;
        let step_s = 60.0;
        let n = 200;
        let (e1, e2) = (20_usize, 60_usize); // eclipse steps [e1, e2)
        let mut solar_input_w = vec![solar_lit_w; n];
        solar_input_w[e1..e2].fill(0.0);

        let profile = DataGenerationProfile::ConstantRate { rate_bps: 0.0 };
        let recorder = RecorderSpec::new(1000.0, 0.0).expect("recorder should build");
        let drain_rate_bps = vec![0.0; n];
        let link_closed = vec![false; n];
        let out = DataFlowSim::run(&DataFlowInput {
            profile: &profile,
            recorder: &recorder,
            step_s,
            drain_rate_bps: &drain_rate_bps,
            link_closed: &link_closed,
            power: Some(PowerFlowInput {
                battery: &battery,
                base_load_w,
                transmit_load_w: 50.0,
                initial_battery_wh: battery.capacity_wh(),
                solar_input_w: &solar_input_w,
            }),
        })
        .expect("power march should run");

        assert_eq!(out.battery_wh.len(), n);
        assert_eq!(out.load_w.len(), n);
        assert_eq!(out.transmit_gated.len(), n);

        // Closed-form breakpoints: eclipse entry at sample e1 = 20;
        // floor clamp onset 24 discharge steps later (96 Wh headroom /
        // 4 Wh per step) at sample 44; eclipse exit at sample e2 = 60;
        // capacity clamp onset 96 charge steps later at sample 156.
        let floor_onset = 44_usize;
        let capacity_onset = 156_usize;
        for (i, &got) in out.battery_wh.iter().enumerate() {
            let expected = if i <= e1 {
                128.0
            } else if i <= floor_onset {
                128.0 - 4.0 * (i - e1) as f64
            } else if i <= e2 {
                32.0
            } else if i <= capacity_onset {
                32.0 + (i - e2) as f64
            } else {
                128.0
            };
            let tolerance = 1e-9 * expected;
            assert!(
                (got - expected).abs() <= tolerance,
                "battery_wh[{i}] = {got}, closed form {expected}"
            );
        }
        // Exact breakpoint sample indices.
        assert_eq!(out.battery_wh[e1], 128.0, "eclipse entry state");
        assert_eq!(out.battery_wh[e1 + 1], 124.0, "first eclipse step");
        assert_eq!(out.battery_wh[floor_onset - 1], 36.0);
        assert_eq!(out.battery_wh[floor_onset], 32.0, "floor clamp onset");
        assert_eq!(out.battery_wh[e2], 32.0, "eclipse exit state");
        assert_eq!(out.battery_wh[e2 + 1], 33.0, "first recharge step");
        assert_eq!(out.battery_wh[capacity_onset - 1], 127.0);
        assert_eq!(
            out.battery_wh[capacity_onset], 128.0,
            "capacity clamp onset"
        );

        // Link always open: never transmitting, the load is the base
        // load at every sample (including the final one).
        for i in 0..n {
            assert_eq!(out.load_w[i], base_load_w, "load_w[{i}]");
            assert!(!out.transmit_gated[i], "transmit_gated[{i}]");
        }
    }

    /// MILESTONE KEY TEST (property, deterministic seeded sweep): over
    /// 64 generated scenarios of at least 256 samples each, the battery
    /// never violates its bounds — `floor_wh <= battery_wh[i] <=
    /// capacity_wh` EXACTLY (the min/max clamp guarantees it by
    /// construction), the battery starts full, a gated sample implies
    /// the link was closed and the achieved downlink is exactly zero,
    /// and the three power channels have exactly `n` entries.
    #[test]
    fn battery_bounds_hold_over_seeded_scenario_sweep() {
        let mut rng = SeededRng::substream(42, "comms.power.test.bounds");
        let mut gated_samples = 0_usize;
        for scenario in 0..64 {
            let capacity_wh = rng.uniform_range(50.0, 500.0);
            let dod = rng.uniform_range(0.1, 0.9);
            let charge_eff = rng.uniform_range(0.5, 1.0);
            let discharge_eff = rng.uniform_range(0.5, 1.0);
            let battery = power_battery(capacity_wh, dod, charge_eff, discharge_eff);
            let base_load_w = rng.uniform_range(0.0, 200.0);
            let transmit_load_w = rng.uniform_range(0.0, 300.0);
            let step_s = rng.uniform_range(0.5, 120.0);
            let n = 256 + (rng.next_u64() % 64) as usize;

            // Solar series: constant lit level with a contiguous eclipse
            // gap zeroed.
            let lit_w = rng.uniform_range(0.0, 800.0);
            let mut solar_input_w = vec![lit_w; n];
            let gap_start = (rng.next_u64() as usize) % n;
            let gap_len = 1 + (rng.next_u64() as usize) % (n / 2);
            let gap_end = usize::min(gap_start + gap_len, n);
            solar_input_w[gap_start..gap_end].fill(0.0);

            let link_closed: Vec<bool> = (0..n).map(|_| rng.uniform() < 0.6).collect();
            let drain_rate_bps = vec![rng.uniform_range(0.0, 2.0e6); n];
            let profile = DataGenerationProfile::ConstantRate {
                rate_bps: rng.uniform_range(0.0, 1.0e5),
            };
            let recorder = RecorderSpec::new(1.0e9, rng.uniform_range(0.0, 1.0e9))
                .expect("recorder should build");

            let out = DataFlowSim::run(&DataFlowInput {
                profile: &profile,
                recorder: &recorder,
                step_s,
                drain_rate_bps: &drain_rate_bps,
                link_closed: &link_closed,
                power: Some(PowerFlowInput {
                    battery: &battery,
                    base_load_w,
                    transmit_load_w,
                    initial_battery_wh: battery.capacity_wh(),
                    solar_input_w: &solar_input_w,
                }),
            })
            .expect("power march should run");

            assert_eq!(out.battery_wh.len(), n, "scenario {scenario} battery_wh");
            assert_eq!(out.load_w.len(), n, "scenario {scenario} load_w");
            assert_eq!(
                out.transmit_gated.len(),
                n,
                "scenario {scenario} transmit_gated"
            );
            // Start-full convention, bit-exact.
            assert_eq!(
                out.battery_wh[0].to_bits(),
                battery.capacity_wh().to_bits(),
                "scenario {scenario} must start full"
            );
            let floor_wh = battery.floor_wh();
            for (i, (&wh, &gated)) in out.battery_wh.iter().zip(&out.transmit_gated).enumerate() {
                assert!(
                    floor_wh <= wh && wh <= capacity_wh,
                    "scenario {scenario} battery_wh[{i}] = {wh} outside [{floor_wh}, \
                     {capacity_wh}]"
                );
                if gated {
                    gated_samples += 1;
                    assert!(
                        link_closed[i],
                        "scenario {scenario} sample {i}: gated implies link closed"
                    );
                    assert_eq!(
                        out.downlink_rate_bps[i], 0.0,
                        "scenario {scenario} sample {i}: gated implies zero drain"
                    );
                }
            }
        }
        assert!(
            gated_samples > 0,
            "the sweep must exercise the transmit gate"
        );
    }

    /// Gate suppression closed form (dyadic, exact): zero solar, zero
    /// base load, per-step transmit drop 50 Wh against 250 Wh of
    /// headroom — exactly k = 5 transmit steps fit; the k-th in-window
    /// step flips the gate, and the battery sits at the floor bit-exactly
    /// afterwards.
    #[test]
    fn gate_suppression_stops_drain_after_exact_headroom_steps() {
        // capacity 500 Wh, DoD 0.5: floor exactly 250 Wh. Per transmit
        // step: -25 W * 3600 s / 3600 / 0.5 = -50 Wh.
        let battery = power_battery(500.0, 0.5, 1.0, 0.5);
        let k = 5_usize;
        let n = 10_usize;
        let solar_input_w = vec![0.0; n];
        let profile = DataGenerationProfile::ConstantRate { rate_bps: 0.0 };
        let recorder = RecorderSpec::new(1.0e9, 1.0e8).expect("recorder should build");
        let drain_rate_bps = vec![1000.0; n];
        let link_closed = vec![true; n];
        let out = DataFlowSim::run(&DataFlowInput {
            profile: &profile,
            recorder: &recorder,
            step_s: 3600.0,
            drain_rate_bps: &drain_rate_bps,
            link_closed: &link_closed,
            power: Some(PowerFlowInput {
                battery: &battery,
                base_load_w: 0.0,
                transmit_load_w: 25.0,
                initial_battery_wh: battery.capacity_wh(),
                solar_input_w: &solar_input_w,
            }),
        })
        .expect("power march should run");

        for i in 0..n {
            // Battery: 500, 450, ..., 250, then held at the floor.
            let expected_wh = f64::max(500.0 - 50.0 * i as f64, 250.0);
            assert_eq!(
                out.battery_wh[i].to_bits(),
                expected_wh.to_bits(),
                "battery_wh[{i}]"
            );
            // Draining stops at exactly the k-th in-window step.
            let expected_rate = if i < k { 1000.0 } else { 0.0 };
            assert_eq!(out.downlink_rate_bps[i], expected_rate, "downlink[{i}]");
            // The gate flips true there and stays true for every further
            // step (the final sample is ungated by convention).
            let expected_gated = i >= k && i < n - 1;
            assert_eq!(out.transmit_gated[i], expected_gated, "transmit_gated[{i}]");
            // Load: transmit while transmitting, base (zero) otherwise.
            let expected_load = if i < k { 25.0 } else { 0.0 };
            assert_eq!(out.load_w[i], expected_load, "load_w[{i}]");
        }
        // Bit-exact floor hold after the k-th step.
        for &wh in &out.battery_wh[k..] {
            assert_eq!(wh.to_bits(), 250.0_f64.to_bits());
        }
    }

    /// REGRESSION LOCK: `power: None` leaves the three power channels
    /// EMPTY and the six C6 channels bit-identical between two identical
    /// ungated constructions; a power input whose gate never trips is
    /// also bit-identical to the ungated run on every C6 channel.
    #[test]
    fn power_none_is_bit_identical_c6_with_empty_power_channels() {
        let profile = DataGenerationProfile::DutyCycled {
            rate_bps: 4321.9,
            period_s: 240.0,
            duty_fraction: 0.6,
        };
        let recorder = RecorderSpec::new(300_000.0, 500.0).expect("recorder should build");
        let n = 800;
        let step_s = 1.25;
        let drain_rate_bps = vec![7777.7; n];
        let mut link_closed = vec![false; n];
        link_closed[100..300].fill(true);
        link_closed[500..700].fill(true);

        let base_input = DataFlowInput {
            profile: &profile,
            recorder: &recorder,
            step_s,
            drain_rate_bps: &drain_rate_bps,
            link_closed: &link_closed,
            power: None,
        };
        let ungated = DataFlowSim::run(&base_input).expect("ungated march should run");
        let ungated_again = DataFlowSim::run(&base_input).expect("ungated march should run");

        assert!(ungated.battery_wh.is_empty());
        assert!(ungated.load_w.is_empty());
        assert!(ungated.transmit_gated.is_empty());

        for (a, b, channel) in [
            (&ungated.fill_bits, &ungated_again.fill_bits, "fill_bits"),
            (
                &ungated.generation_rate_bps,
                &ungated_again.generation_rate_bps,
                "generation_rate_bps",
            ),
            (
                &ungated.downlink_rate_bps,
                &ungated_again.downlink_rate_bps,
                "downlink_rate_bps",
            ),
            (
                &ungated.cumulative_generated_bits,
                &ungated_again.cumulative_generated_bits,
                "cumulative_generated_bits",
            ),
            (
                &ungated.cumulative_downlinked_bits,
                &ungated_again.cumulative_downlinked_bits,
                "cumulative_downlinked_bits",
            ),
            (
                &ungated.cumulative_dropped_bits,
                &ungated_again.cumulative_dropped_bits,
                "cumulative_dropped_bits",
            ),
        ] {
            assert_bits_identical(a, b, channel);
        }

        // A never-tripping gate (huge battery, abundant solar) leaves
        // every C6 channel bit-identical to the ungated run.
        let battery = power_battery(1.0e6, 0.5, 0.9, 0.9);
        let solar_input_w = vec![1000.0; n];
        let gated_never = DataFlowSim::run(&DataFlowInput {
            power: Some(PowerFlowInput {
                battery: &battery,
                base_load_w: 10.0,
                transmit_load_w: 20.0,
                initial_battery_wh: battery.capacity_wh(),
                solar_input_w: &solar_input_w,
            }),
            ..base_input
        })
        .expect("never-gating power march should run");
        assert!(gated_never.transmit_gated.iter().all(|&gated| !gated));
        assert_bits_identical(&ungated.fill_bits, &gated_never.fill_bits, "fill_bits");
        assert_bits_identical(
            &ungated.downlink_rate_bps,
            &gated_never.downlink_rate_bps,
            "downlink_rate_bps",
        );
        assert_bits_identical(
            &ungated.cumulative_downlinked_bits,
            &gated_never.cumulative_downlinked_bits,
            "cumulative_downlinked_bits",
        );
        assert_bits_identical(
            &ungated.cumulative_dropped_bits,
            &gated_never.cumulative_dropped_bits,
            "cumulative_dropped_bits",
        );
    }

    /// MILESTONE KEY TEST (determinism, to_bits tolerance 0): two
    /// identical power runs replay bit-identically across ALL channels,
    /// including the three power channels.
    #[test]
    fn two_identical_power_runs_bit_identical() {
        let battery = power_battery(100.0, 0.6, 0.9, 0.8);
        let profile = DataGenerationProfile::DutyCycled {
            rate_bps: 9876.5,
            period_s: 173.3,
            duty_fraction: 0.55,
        };
        let recorder = RecorderSpec::new(80_000.0, 2500.0).expect("recorder should build");
        let n = 400;
        let step_s = 45.5;
        let drain_rate_bps = vec![5.0e5; n];
        let mut link_closed = vec![false; n];
        link_closed[40..160].fill(true);
        link_closed[250..380].fill(true);
        let mut solar_input_w = vec![120.0; n];
        solar_input_w[90..210].fill(0.0);

        let input = DataFlowInput {
            profile: &profile,
            recorder: &recorder,
            step_s,
            drain_rate_bps: &drain_rate_bps,
            link_closed: &link_closed,
            power: Some(PowerFlowInput {
                battery: &battery,
                base_load_w: 30.0,
                transmit_load_w: 70.0,
                initial_battery_wh: battery.capacity_wh(),
                solar_input_w: &solar_input_w,
            }),
        };
        let first = DataFlowSim::run(&input).expect("power march should run");
        let second = DataFlowSim::run(&input).expect("power march should run");

        // The case must exercise the gate.
        assert!(
            first.transmit_gated.iter().any(|&gated| gated),
            "case must exercise the transmit gate"
        );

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
        assert_bits_identical(&first.battery_wh, &second.battery_wh, "battery_wh");
        assert_bits_identical(&first.load_w, &second.load_w, "load_w");
        assert_bools_identical(
            &first.transmit_gated,
            &second.transmit_gated,
            "transmit_gated",
        );
    }

    /// Every power input-validation rule rejects with a message naming
    /// the offending field (and index/lengths where applicable).
    #[test]
    fn power_validation_rejections() {
        let profile = DataGenerationProfile::ConstantRate { rate_bps: 100.0 };
        let recorder = RecorderSpec::new(1000.0, 0.0).expect("recorder should build");
        let battery = power_battery(100.0, 0.5, 0.9, 0.9);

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

        fn powered_input<'a>(
            profile: &'a DataGenerationProfile,
            recorder: &'a RecorderSpec,
            battery: &'a BatterySpec,
            base_load_w: f64,
            transmit_load_w: f64,
            solar: &'a [f64],
        ) -> DataFlowInput<'a> {
            DataFlowInput {
                profile,
                recorder,
                step_s: 1.0,
                drain_rate_bps: &[1.0, 2.0, 3.0],
                link_closed: &[true, true, true],
                power: Some(PowerFlowInput {
                    battery,
                    base_load_w,
                    transmit_load_w,
                    initial_battery_wh: battery.capacity_wh(),
                    solar_input_w: solar,
                }),
            }
        }

        // Solar length mismatch names both lengths.
        expect_rejects(
            &powered_input(&profile, &recorder, &battery, 1.0, 1.0, &[100.0, 100.0]),
            &["solar_input_w length (2)", "drain_rate_bps length (3)"],
        );
        // Negative solar entry names the index.
        expect_rejects(
            &powered_input(
                &profile,
                &recorder,
                &battery,
                1.0,
                1.0,
                &[100.0, 100.0, -5.0],
            ),
            &["solar_input_w[2]", ">= 0"],
        );
        // Non-finite solar entry names the index.
        expect_rejects(
            &powered_input(
                &profile,
                &recorder,
                &battery,
                1.0,
                1.0,
                &[100.0, f64::NAN, 100.0],
            ),
            &["solar_input_w[1]", "finite"],
        );
        // Negative / non-finite loads name the field.
        let good_solar = [100.0, 100.0, 100.0];
        expect_rejects(
            &powered_input(&profile, &recorder, &battery, -1.0, 1.0, &good_solar),
            &["base_load_w", ">= 0"],
        );
        expect_rejects(
            &powered_input(&profile, &recorder, &battery, 1.0, f64::NAN, &good_solar),
            &["transmit_load_w", "finite"],
        );
        expect_rejects(
            &powered_input(
                &profile,
                &recorder,
                &battery,
                f64::INFINITY,
                1.0,
                &good_solar,
            ),
            &["base_load_w", "finite"],
        );
        expect_rejects(
            &powered_input(&profile, &recorder, &battery, 1.0, -0.5, &good_solar),
            &["transmit_load_w", ">= 0"],
        );
    }

    /// The battery-update overflow guard rejects loudly naming the
    /// sample instead of poisoning the channels (mirrors the C6 per-step
    /// overflow guards). A huge-but-valid battery driven by a huge solar
    /// input over a huge step overflows `b + delta` to +inf.
    #[test]
    fn battery_update_overflow_rejected() {
        let profile = DataGenerationProfile::ConstantRate { rate_bps: 0.0 };
        let recorder = RecorderSpec::new(1000.0, 0.0).expect("recorder should build");
        let battery = power_battery(1.7e308, 0.5, 1.0, 1.0);
        let solar_input_w = [1.0e300, 1.0e300];
        let err = DataFlowSim::run(&DataFlowInput {
            profile: &profile,
            recorder: &recorder,
            step_s: 1.0e12,
            drain_rate_bps: &[0.0, 0.0],
            link_closed: &[false, false],
            power: Some(PowerFlowInput {
                battery: &battery,
                base_load_w: 0.0,
                transmit_load_w: 0.0,
                initial_battery_wh: battery.capacity_wh(),
                solar_input_w: &solar_input_w,
            }),
        })
        .expect_err("overflowing battery update must be rejected")
        .to_string();
        for needle in ["battery update", "overflows", "sample 0"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }
}
