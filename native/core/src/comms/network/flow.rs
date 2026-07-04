//! Deterministic 2-node directed integer-bit flow march (N1, plan
//! DOMAIN layer): per-direction generation into a source buffer,
//! capacity-and-backpressure-limited transfer over a
//! [`DirectedChannel`], delivery into a destination store.
//!
//! FROZEN N1 semantic decisions (implementers MUST NOT diverge):
//! - INTEGER-BIT accounting: buffers and per-step transfers are whole
//!   `u64` bits; [`bits_per_step`](super::channel::bits_per_step) is
//!   the ONLY rounding point (per-step capacity AND generation); all `u64`
//!   arithmetic is checked (`checked_add` / `checked_sub`) with a loud
//!   `LeibnizError` on overflow — never wraps.
//! - GUARANTEED conservation invariant, EXACT `==` per direction (no
//!   float tolerance): `initial_source_fill + sum(generated) ==
//!   sum(delivered) + source_fill_end + sum(dropped)`, and
//!   `sum(delivered) == destination_fill_end -
//!   initial_destination_fill`.
//! - FROZEN march per sample `i` (mirrors the C6 `DataFlowSim` order,
//!   integer bits):
//!   1. record state-at-sample (fills and the three cumulative
//!      channels);
//!   2. final sample (`i == n - 1`): `transferred_bits_step[i] = 0`, no
//!      step follows and the per-step generated VOLUME is never
//!      evaluated — nothing accumulates it, and its `2^53`
//!      [`bits_per_step`](super::channel::bits_per_step) bound must not
//!      reject a run over a value the accounting never uses (C6
//!      likewise records only the generation RATE at the final sample
//!      and skips its fallible rate-times-step volume);
//!   3. otherwise `generated = bits_per_step(profile.rate_bps(i as f64 *
//!      step_s), step_s)` — grid time as the PRODUCT, never repeated
//!      addition — and the step executes:
//!   4. per-direction allocated transmit time from [`Duplex`] (FROZEN
//!      rule): `Fdd` = the full `step_s` for each direction;
//!      `HalfDuplex { downlink_share }` — BOTH directions closed:
//!      `step_s * share` down / `step_s * (1 - share)` up; exactly ONE
//!      closed: the full `step_s` to it; NEITHER: zero;
//!   5. `cap_bits = bits_per_step(channel.rate_bps[i],
//!      allocated_time)` when `channel.closed[i]`, else `0`;
//!   6. `transfer = min(cap_bits, source_fill + generated, dest_free)`
//!      — backpressure explicit; PASS-THROUGH within a step is allowed
//!      (the documented C6 choice: bits generated within the step may
//!      transfer within the same step);
//!   7. `after = source_fill + generated - transfer`; `source_fill =
//!      min(after, capacity)`; `dropped = after - source_fill` —
//!      drop-new overflow applied AFTER the step's transfer (the C6
//!      order);
//!   8. delivered bits land in the destination store; in the 2-node
//!      case the destination IS the final destination — delivered and
//!      stored simultaneously; v1 has no onboard consumption, so a full
//!      store backpressures PERMANENTLY.
//! - Buffers are PER-DESTINATION per node (`comms/network/node.rs`):
//!   ground buffers
//!   [`BufferCapacity::Infinite`](super::node::BufferCapacity::Infinite)
//!   (source/sink), spacecraft buffers finite.
//! - Sample cap: the same `MAX_DATA_FLOW_SAMPLES` imported from
//!   `comms::simulation::flow` — never a new const.
//! - Fully deterministic — no `Context`, no RNG; bit-identical replay
//!   is a REQUIRED test invariant (`PartialEq` output, replay asserted
//!   with `==`).
//! - Errors only via `LeibnizError::validation` / `runtime` naming the
//!   field — never silent clamps or placeholders.

use crate::{
    comms::{
        network::{
            channel::{DirectedChannel, Duplex, bits_per_step},
            node::{BufferCapacity, BufferSpec},
        },
        simulation::{flow::MAX_DATA_FLOW_SAMPLES, profile::DataGenerationProfile},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// One direction of the 2-node flow: the directed channel, the
/// generation profile feeding the SOURCE node's buffer, and the two
/// endpoint buffer specs.
#[derive(Debug, Clone, PartialEq)]
pub struct DirectedFlowSpec<'a> {
    /// Directed capacity/closure series on the shared sim grid.
    pub channel: &'a DirectedChannel,
    /// Data-generation profile at the SOURCE node (times relative to
    /// sim start — the C6 convention).
    pub generation: &'a DataGenerationProfile,
    /// Source-node buffer for this direction's traffic
    /// ([`BufferCapacity::Infinite`](super::node::BufferCapacity::Infinite)
    /// for a ground queue, finite for a
    /// spacecraft recorder).
    pub source_buffer: BufferSpec,
    /// Destination-node store (the FINAL destination in the 2-node
    /// case: delivered == stored; a full finite store backpressures
    /// permanently — v1 has no onboard consumption).
    pub destination_store: BufferSpec,
}

/// Borrowed input to one 2-node directed-flow march: the shared step,
/// the duplex scheme, and up to two directions (at least one present).
#[derive(Debug, Clone, PartialEq)]
pub struct TwoNodeFlowInput<'a> {
    /// Fixed march step, seconds (finite, strictly positive).
    pub step_s: f64,
    /// Duplex scheme allocating transmit time between the directions
    /// (the FROZEN half-duplex rule in the module header).
    pub duplex: Duplex,
    /// Downlink direction (space to ground), when present.
    pub downlink: Option<DirectedFlowSpec<'a>>,
    /// Uplink direction (ground to space), when present.
    pub uplink: Option<DirectedFlowSpec<'a>>,
}

/// Per-sample output series of one direction (all channels parallel to
/// the shared sim grid, whole bits; state-at-sample recording — see the
/// FROZEN march in the module header).
#[derive(Debug, Clone, PartialEq)]
pub struct DirectedFlowSeries {
    /// Source-buffer fill at each sample, bits.
    pub source_fill_bits: Vec<u64>,
    /// Destination-store fill at each sample, bits.
    pub destination_fill_bits: Vec<u64>,
    /// Bits transferred over the step STARTING at each sample (the
    /// final sample is `0` — no step follows it).
    pub transferred_bits_step: Vec<u64>,
    /// Running total of generated bits at each sample.
    pub cumulative_generated_bits: Vec<u64>,
    /// Running total of delivered (transferred-to-destination) bits at
    /// each sample.
    pub cumulative_delivered_bits: Vec<u64>,
    /// Running total of dropped (drop-new overflow) bits at each
    /// sample.
    pub cumulative_dropped_bits: Vec<u64>,
}

/// Output of one 2-node directed-flow march: one series per present
/// direction (`PartialEq` so bit-identical replay is asserted with
/// `==`).
#[derive(Debug, Clone, PartialEq)]
pub struct TwoNodeFlowOutput {
    /// Downlink series, when the input carried that direction.
    pub downlink: Option<DirectedFlowSeries>,
    /// Uplink series, when the input carried that direction.
    pub uplink: Option<DirectedFlowSeries>,
}

/// Deterministic 2-node integer-bit directed-flow simulator (the N1
/// core the N2/N3 network march generalizes).
pub struct TwoNodeFlowSim;

impl TwoNodeFlowSim {
    /// March both present directions over the shared sim grid (the
    /// FROZEN march order and the EXACT conservation invariant in the
    /// module header).
    ///
    /// The two directions are fully independent buffer-wise (downlink:
    /// spacecraft source to ground sink; uplink: ground queue to
    /// spacecraft store) — they interact only through the [`Duplex`]
    /// transmit-time allocation, which reads BOTH closure gates at each
    /// step start (an absent direction counts as never closed, so a
    /// half-duplex run with one direction present grants it the full
    /// step while closed).
    ///
    /// # Errors
    ///
    /// `LeibnizError::validation` naming the field: no direction
    /// present; `step_s` not finite or not strictly positive; a
    /// channel's `rate_bps` / `closed` series of unequal, zero, or
    /// above-`MAX_DATA_FLOW_SAMPLES` length (the cap imported from
    /// `comms::simulation::flow` — never a new const), or lengths
    /// differing between the two present directions; non-finite or
    /// negative rates; invalid profile / buffer specs / duplex flag
    /// (re-validated defensively). `u64` overflow anywhere in the
    /// accounting is a LOUD error — never wraps.
    pub fn run(input: &TwoNodeFlowInput<'_>) -> LeibnizResult<TwoNodeFlowOutput> {
        if !input.step_s.is_finite() || input.step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "network flow step_s must be finite and > 0, got {}",
                input.step_s
            )));
        }
        input.duplex.validate()?;
        if let Some(spec) = &input.downlink {
            validate_direction_spec("downlink", spec)?;
        }
        if let Some(spec) = &input.uplink {
            validate_direction_spec("uplink", spec)?;
        }
        // One shared sim grid: the present directions' series lengths
        // must agree (and at least one direction must be present).
        let downlink_len = input.downlink.as_ref().map(|s| s.channel.rate_bps.len());
        let uplink_len = input.uplink.as_ref().map(|s| s.channel.rate_bps.len());
        let n = match (downlink_len, uplink_len) {
            (Some(down_len), Some(up_len)) => {
                if down_len != up_len {
                    return Err(LeibnizError::validation(format!(
                        "network flow downlink channel length ({down_len}) must equal \
                         uplink channel length ({up_len}) — both directions march one \
                         shared sim grid"
                    )));
                }
                down_len
            }
            (Some(down_len), None) => down_len,
            (None, Some(up_len)) => up_len,
            (None, None) => {
                return Err(LeibnizError::validation(
                    "network flow input must carry at least one direction \
                     (downlink and uplink both absent)",
                ));
            }
        };
        if n > MAX_DATA_FLOW_SAMPLES {
            return Err(LeibnizError::validation(format!(
                "network flow sample count ({n}) exceeds the supported limit \
                 MAX_DATA_FLOW_SAMPLES = {MAX_DATA_FLOW_SAMPLES}"
            )));
        }

        let mut downlink = input
            .downlink
            .as_ref()
            .map(|spec| DirectionState::new("downlink", spec, n));
        let mut uplink = input
            .uplink
            .as_ref()
            .map(|spec| DirectionState::new("uplink", spec, n));

        for i in 0..n {
            // (1) Record state-at-sample (fills and the three cumulative
            // channels; the transferred channel is pushed by the step or
            // the final-sample rule below).
            if let Some(state) = downlink.as_mut() {
                state.record_sample();
            }
            if let Some(state) = uplink.as_mut() {
                state.record_sample();
            }
            // (2) Final sample: transferred = 0, no step follows. The
            // per-step generated volume is NEVER evaluated here (the
            // frozen order): nothing accumulates it, and its 2^53
            // bits_per_step bound must not reject the run over a value
            // the accounting never uses (C6 records only the rate at
            // the final sample).
            if i == n - 1 {
                if let Some(state) = downlink.as_mut() {
                    state.series.transferred_bits_step.push(0);
                }
                if let Some(state) = uplink.as_mut() {
                    state.series.transferred_bits_step.push(0);
                }
                break;
            }
            // (3) Per-step generated volume for the step ahead.
            let downlink_generated = downlink
                .as_ref()
                .map(|state| state.generated_bits(i, input.step_s))
                .transpose()?;
            let uplink_generated = uplink
                .as_ref()
                .map(|state| state.generated_bits(i, input.step_s))
                .transpose()?;
            // (4) Duplex transmit-time allocation from the two closure
            // gates at the step-start sample (an absent direction is
            // never closed).
            let downlink_closed = downlink.as_ref().is_some_and(|state| state.closed(i));
            let uplink_closed = uplink.as_ref().is_some_and(|state| state.closed(i));
            let (downlink_time_s, uplink_time_s) = allocated_transmit_time_s(
                input.duplex,
                input.step_s,
                downlink_closed,
                uplink_closed,
            );
            // (5)-(8) Execute the step per direction (independent buffer
            // states; the order between directions is not observable).
            if let (Some(state), Some(generated)) = (downlink.as_mut(), downlink_generated) {
                state.step(i, generated, downlink_time_s)?;
            }
            if let (Some(state), Some(generated)) = (uplink.as_mut(), uplink_generated) {
                state.step(i, generated, uplink_time_s)?;
            }
        }

        Ok(TwoNodeFlowOutput {
            downlink: downlink.map(|state| state.series),
            uplink: uplink.map(|state| state.series),
        })
    }
}

/// Defensive validation of one direction's spec: profile, buffer specs,
/// and the channel series shape (every rejection names the direction and
/// field).
fn validate_direction_spec(direction: &str, spec: &DirectedFlowSpec<'_>) -> LeibnizResult<()> {
    spec.generation.validate()?;
    spec.source_buffer.validate()?;
    spec.destination_store.validate()?;
    let n = spec.channel.rate_bps.len();
    if n == 0 {
        return Err(LeibnizError::validation(format!(
            "network flow {direction} channel rate_bps must contain at least 1 sample, got 0"
        )));
    }
    if spec.channel.closed.len() != n {
        return Err(LeibnizError::validation(format!(
            "network flow {direction} channel closed length ({}) must equal rate_bps \
             length ({n})",
            spec.channel.closed.len()
        )));
    }
    for (index, &rate_bps) in spec.channel.rate_bps.iter().enumerate() {
        if !rate_bps.is_finite() || rate_bps < 0.0 {
            return Err(LeibnizError::validation(format!(
                "network flow {direction} channel rate_bps[{index}] must be finite and \
                 >= 0, got {rate_bps}"
            )));
        }
    }
    Ok(())
}

/// FROZEN duplex allocation rule (module header): per-step transmit time
/// `(downlink_s, uplink_s)` from the duplex scheme and the two closure
/// gates at the step-start sample. `Fdd` grants each direction the full
/// step independently; `HalfDuplex` shares it — BOTH closed:
/// `step_s * share` down / `step_s * (1 - share)` up; exactly ONE
/// closed: the full step to it; NEITHER: zero.
fn allocated_transmit_time_s(
    duplex: Duplex,
    step_s: f64,
    downlink_closed: bool,
    uplink_closed: bool,
) -> (f64, f64) {
    match duplex {
        Duplex::Fdd => (step_s, step_s),
        Duplex::HalfDuplex { downlink_share } => match (downlink_closed, uplink_closed) {
            (true, true) => (step_s * downlink_share, step_s * (1.0 - downlink_share)),
            (true, false) => (step_s, 0.0),
            (false, true) => (0.0, step_s),
            (false, false) => (0.0, 0.0),
        },
    }
}

/// Live integer-bit accounting state of one direction during the march
/// (buffer capacities copied out of the validated specs; fills seeded
/// from the initial fills).
struct DirectionState<'a> {
    /// Direction label for error messages (`"downlink"` / `"uplink"`).
    label: &'static str,
    /// Directed capacity/closure series on the shared sim grid.
    channel: &'a DirectedChannel,
    /// Generation profile feeding the source buffer.
    generation: &'a DataGenerationProfile,
    /// Source-buffer capacity (drop-new clamp bound).
    source_capacity: BufferCapacity,
    /// Destination-store capacity (backpressure bound).
    destination_capacity: BufferCapacity,
    /// Live source-buffer fill, bits.
    source_fill_bits: u64,
    /// Live destination-store fill, bits.
    destination_fill_bits: u64,
    /// Running total of generated bits.
    generated_cum_bits: u64,
    /// Running total of delivered bits.
    delivered_cum_bits: u64,
    /// Running total of dropped bits.
    dropped_cum_bits: u64,
    /// Output series under construction.
    series: DirectedFlowSeries,
}

impl<'a> DirectionState<'a> {
    /// Seed the state from a validated spec, pre-sizing the six output
    /// channels for `sample_count` entries.
    fn new(label: &'static str, spec: &DirectedFlowSpec<'a>, sample_count: usize) -> Self {
        Self {
            label,
            channel: spec.channel,
            generation: spec.generation,
            source_capacity: spec.source_buffer.capacity,
            destination_capacity: spec.destination_store.capacity,
            source_fill_bits: spec.source_buffer.initial_fill_bits,
            destination_fill_bits: spec.destination_store.initial_fill_bits,
            generated_cum_bits: 0,
            delivered_cum_bits: 0,
            dropped_cum_bits: 0,
            series: DirectedFlowSeries {
                source_fill_bits: Vec::with_capacity(sample_count),
                destination_fill_bits: Vec::with_capacity(sample_count),
                transferred_bits_step: Vec::with_capacity(sample_count),
                cumulative_generated_bits: Vec::with_capacity(sample_count),
                cumulative_delivered_bits: Vec::with_capacity(sample_count),
                cumulative_dropped_bits: Vec::with_capacity(sample_count),
            },
        }
    }

    /// March step (1): record state-at-sample on the five state
    /// channels.
    fn record_sample(&mut self) {
        self.series.source_fill_bits.push(self.source_fill_bits);
        self.series
            .destination_fill_bits
            .push(self.destination_fill_bits);
        self.series
            .cumulative_generated_bits
            .push(self.generated_cum_bits);
        self.series
            .cumulative_delivered_bits
            .push(self.delivered_cum_bits);
        self.series
            .cumulative_dropped_bits
            .push(self.dropped_cum_bits);
    }

    /// March step (3): whole bits generated over the step starting at
    /// sample `i` — through [`bits_per_step`], THE single rounding
    /// point, at the grid time computed as the PRODUCT (the cast is
    /// exact below `MAX_DATA_FLOW_SAMPLES`).
    fn generated_bits(&self, i: usize, step_s: f64) -> LeibnizResult<u64> {
        bits_per_step(self.generation.rate_bps(i as f64 * step_s), step_s)
    }

    /// Closure gate at sample `i` (validated in range by the shared
    /// grid-length checks).
    fn closed(&self, i: usize) -> bool {
        self.channel.closed[i]
    }

    /// March steps (5)-(8) for the step starting at sample `i`: capacity
    /// over the duplex-allocated transmit time, transfer with explicit
    /// backpressure, drop-new clamp AFTER the transfer, delivery into
    /// the destination store, and the cumulative accounting — all `u64`
    /// arithmetic checked, loud on overflow.
    fn step(&mut self, i: usize, generated: u64, allocated_time_s: f64) -> LeibnizResult<()> {
        // (5) Channel capacity over the allocated transmit time, only
        // while the closure gate holds.
        let cap_bits = if self.channel.closed[i] {
            bits_per_step(self.channel.rate_bps[i], allocated_time_s)?
        } else {
            0
        };
        // (6) transfer = min(cap, source fill + generated, dest free) —
        // backpressure explicit; pass-through within the step allowed
        // (the documented C6 choice).
        let available_bits = self.checked_add(
            self.source_fill_bits,
            generated,
            i,
            "source fill + generated",
        )?;
        let mut transfer_bits = u64::min(cap_bits, available_bits);
        if let BufferCapacity::FiniteBits(capacity_bits) = self.destination_capacity {
            // fill <= capacity by construction; cannot underflow.
            transfer_bits = u64::min(transfer_bits, capacity_bits - self.destination_fill_bits);
        }
        // (7) Drop-new overflow applied AFTER the step's transfer.
        // transfer <= available by the min above, so the subtraction
        // cannot underflow — checked anyway (never wraps).
        let after_bits = self.checked_sub(
            available_bits,
            transfer_bits,
            i,
            "source fill after transfer",
        )?;
        let clamped_bits = match self.source_capacity {
            BufferCapacity::Infinite => after_bits,
            BufferCapacity::FiniteBits(capacity_bits) => u64::min(after_bits, capacity_bits),
        };
        // clamped <= after by the min above; cannot underflow — checked
        // anyway (never wraps).
        let dropped_bits = self.checked_sub(after_bits, clamped_bits, i, "dropped bits")?;
        self.source_fill_bits = clamped_bits;
        // (8) Delivered bits land in the destination store (2-node: the
        // destination IS the final destination — delivered and stored
        // simultaneously). For a finite store the transfer is bounded by
        // the free space above; for an infinite one the u64 add is the
        // only bound — checked, loud on overflow.
        self.destination_fill_bits = self.checked_add(
            self.destination_fill_bits,
            transfer_bits,
            i,
            "destination fill",
        )?;
        self.generated_cum_bits = self.checked_add(
            self.generated_cum_bits,
            generated,
            i,
            "cumulative generated",
        )?;
        self.delivered_cum_bits = self.checked_add(
            self.delivered_cum_bits,
            transfer_bits,
            i,
            "cumulative delivered",
        )?;
        self.dropped_cum_bits =
            self.checked_add(self.dropped_cum_bits, dropped_bits, i, "cumulative dropped")?;
        self.series.transferred_bits_step.push(transfer_bits);
        Ok(())
    }

    /// Checked `u64` add naming the direction, quantity, and sample on
    /// overflow — never wraps.
    fn checked_add(&self, a: u64, b: u64, sample: usize, what: &str) -> LeibnizResult<u64> {
        a.checked_add(b).ok_or_else(|| {
            LeibnizError::validation(format!(
                "network flow {} {what} overflows u64 over the step starting at sample \
                 {sample} ({a} + {b} bits)",
                self.label
            ))
        })
    }

    /// Checked `u64` subtract naming the direction, quantity, and sample
    /// on underflow — never wraps (the march's min-bounds make underflow
    /// unreachable; the checked form keeps the convention explicit).
    fn checked_sub(&self, a: u64, b: u64, sample: usize, what: &str) -> LeibnizResult<u64> {
        a.checked_sub(b).ok_or_else(|| {
            LeibnizError::validation(format!(
                "network flow {} {what} underflows u64 over the step starting at sample \
                 {sample} ({a} - {b} bits)",
                self.label
            ))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::{link::budget::LinkDirection, network::node::NodeId};

    fn node(name: &str) -> NodeId {
        NodeId::new(name).expect("node id should build")
    }

    /// Hand-built directed channel: constant rate, explicit closure.
    fn channel(direction: LinkDirection, rate_bps: f64, closed: Vec<bool>) -> DirectedChannel {
        let (from, to) = match direction {
            LinkDirection::Downlink => (node("sc-1"), node("gs-1")),
            LinkDirection::Uplink => (node("gs-1"), node("sc-1")),
            LinkDirection::Crosslink => (node("sc-1"), node("sc-2")),
        };
        DirectedChannel {
            from,
            to,
            direction,
            rate_bps: vec![rate_bps; closed.len()],
            closed,
        }
    }

    fn finite(capacity_bits: u64, initial_fill_bits: u64) -> BufferSpec {
        BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
            .expect("buffer spec should build")
    }

    fn infinite(initial_fill_bits: u64) -> BufferSpec {
        BufferSpec::new(BufferCapacity::Infinite, initial_fill_bits)
            .expect("buffer spec should build")
    }

    /// Assert the EXACT per-direction conservation identity at EVERY
    /// sample (state-at-sample: the cumulative channels at sample `i`
    /// cover the steps before it).
    fn assert_exact_conservation(series: &DirectedFlowSeries, direction: &str) {
        let n = series.source_fill_bits.len();
        for channel_len in [
            series.destination_fill_bits.len(),
            series.transferred_bits_step.len(),
            series.cumulative_generated_bits.len(),
            series.cumulative_delivered_bits.len(),
            series.cumulative_dropped_bits.len(),
        ] {
            assert_eq!(channel_len, n, "{direction} channel lengths");
        }
        let initial_source = series.source_fill_bits[0];
        let initial_destination = series.destination_fill_bits[0];
        for i in 0..n {
            assert_eq!(
                initial_source + series.cumulative_generated_bits[i],
                series.cumulative_delivered_bits[i]
                    + series.source_fill_bits[i]
                    + series.cumulative_dropped_bits[i],
                "{direction} source-side conservation at sample {i}"
            );
            assert_eq!(
                series.cumulative_delivered_bits[i],
                series.destination_fill_bits[i] - initial_destination,
                "{direction} destination-side conservation at sample {i}"
            );
        }
        // The transferred channel integrates to the delivered total
        // (the final entry is 0 by the frozen final-sample rule).
        assert_eq!(series.transferred_bits_step[n - 1], 0);
        assert_eq!(
            series.transferred_bits_step.iter().sum::<u64>(),
            series.cumulative_delivered_bits[n - 1],
            "{direction} transferred integrates to delivered"
        );
    }

    /// MILESTONE KEY TEST (downlink-only closed form, exact): constant
    /// generation into a spacecraft recorder draining to an infinite
    /// ground sink over one rectangular window.
    #[test]
    fn downlink_only_constant_rate_closed_form_exact() {
        // 1000 bits generated per step; 4000 bits capacity per closed
        // step; window [4, 8) of a 12-sample grid; recorder starts at
        // 2000 bits.
        let n = 12;
        let (k1, k2) = (4_usize, 8_usize);
        let mut closed = vec![false; n];
        closed[k1..k2].fill(true);
        let ch = channel(LinkDirection::Downlink, 4000.0, closed);
        let generation = DataGenerationProfile::ConstantRate { rate_bps: 1000.0 };
        let input = TwoNodeFlowInput {
            step_s: 1.0,
            duplex: Duplex::Fdd,
            downlink: Some(DirectedFlowSpec {
                channel: &ch,
                generation: &generation,
                source_buffer: finite(1_000_000, 2000),
                destination_store: infinite(0),
            }),
            uplink: None,
        };
        let output = TwoNodeFlowSim::run(&input).expect("march should run");
        assert!(output.uplink.is_none());
        let series = output.downlink.expect("downlink series present");

        // Closed form: fill rises 1000/step to 6000 at sample 4; the
        // window drains min(4000, fill + 1000): 6000 -> 3000 -> 0 ->
        // pass-through 1000/step; after the window fill refills.
        assert_eq!(
            series.source_fill_bits,
            vec![
                2000, 3000, 4000, 5000, 6000, 3000, 0, 0, 0, 1000, 2000, 3000
            ]
        );
        assert_eq!(
            series.transferred_bits_step,
            vec![0, 0, 0, 0, 4000, 4000, 1000, 1000, 0, 0, 0, 0]
        );
        assert_eq!(
            series.destination_fill_bits,
            vec![0, 0, 0, 0, 0, 4000, 8000, 9000, 10000, 10000, 10000, 10000]
        );
        // Generation accrues per STEP: the final sample adds none.
        assert_eq!(
            series.cumulative_generated_bits[n - 1],
            1000 * (n as u64 - 1)
        );
        assert_eq!(series.cumulative_dropped_bits[n - 1], 0);
        assert_exact_conservation(&series, "downlink");
    }

    /// Pass-through within a step (the documented C6 choice): an empty
    /// source still transfers the bits generated within the step.
    #[test]
    fn pass_through_within_step_from_empty_source() {
        let ch = channel(LinkDirection::Uplink, 1000.0, vec![true; 5]);
        let generation = DataGenerationProfile::ConstantRate { rate_bps: 100.0 };
        let input = TwoNodeFlowInput {
            step_s: 1.0,
            duplex: Duplex::Fdd,
            downlink: None,
            uplink: Some(DirectedFlowSpec {
                channel: &ch,
                generation: &generation,
                source_buffer: infinite(0),
                destination_store: finite(10_000, 0),
            }),
        };
        let series = TwoNodeFlowSim::run(&input)
            .expect("march should run")
            .uplink
            .expect("uplink series present");
        assert_eq!(series.source_fill_bits, vec![0; 5], "source never buffers");
        assert_eq!(series.transferred_bits_step, vec![100, 100, 100, 100, 0]);
        assert_exact_conservation(&series, "uplink");
    }

    /// Destination backpressure: the transfer stops EXACTLY at the free
    /// space; the remaining bits wait at the source (a full store
    /// backpressures permanently — no consumption in v1).
    #[test]
    fn destination_backpressure_stops_transfer_exactly() {
        // Source holds 10000 bits, no generation; cap 1000/step; the
        // store only has 2500 bits of free space (capacity 3000, 500
        // pre-filled).
        let ch = channel(LinkDirection::Downlink, 1000.0, vec![true; 8]);
        let generation = DataGenerationProfile::ConstantRate { rate_bps: 0.0 };
        let input = TwoNodeFlowInput {
            step_s: 1.0,
            duplex: Duplex::Fdd,
            downlink: Some(DirectedFlowSpec {
                channel: &ch,
                generation: &generation,
                source_buffer: infinite(10_000),
                destination_store: finite(3000, 500),
            }),
            uplink: None,
        };
        let series = TwoNodeFlowSim::run(&input)
            .expect("march should run")
            .downlink
            .expect("downlink series present");
        // 1000, 1000, then exactly the 500 bits of remaining free space,
        // then zero forever: the transfer stops exactly at the free
        // space, never one bit beyond.
        assert_eq!(
            series.transferred_bits_step,
            vec![1000, 1000, 500, 0, 0, 0, 0, 0]
        );
        assert_eq!(series.destination_fill_bits[7], 3000, "store pinned full");
        assert_eq!(
            series.source_fill_bits[7], 7500,
            "undelivered bits wait at the source"
        );
        assert_eq!(series.cumulative_dropped_bits[7], 0, "no drops anywhere");
        assert_exact_conservation(&series, "downlink");
    }

    /// Drop-new overflow applied AFTER the step's transfer (the C6
    /// order): dropping stops in the same step the window opens.
    #[test]
    fn drop_new_overflow_applied_after_transfer() {
        // Full 1000-bit source, 500 bits generated per step: every
        // no-transfer step drops exactly 500. The window opens at step 3
        // with cap 800: after = 1000 + 500 - 800 = 700 <= 1000 — that
        // step drops NOTHING (transfer before clamp).
        let n = 6;
        let mut closed = vec![false; n];
        closed[3..].fill(true);
        let ch = channel(LinkDirection::Downlink, 800.0, closed);
        let generation = DataGenerationProfile::ConstantRate { rate_bps: 500.0 };
        let input = TwoNodeFlowInput {
            step_s: 1.0,
            duplex: Duplex::Fdd,
            downlink: Some(DirectedFlowSpec {
                channel: &ch,
                generation: &generation,
                source_buffer: finite(1000, 1000),
                destination_store: infinite(0),
            }),
            uplink: None,
        };
        let series = TwoNodeFlowSim::run(&input)
            .expect("march should run")
            .downlink
            .expect("downlink series present");
        assert_eq!(
            series.cumulative_dropped_bits,
            vec![0, 500, 1000, 1500, 1500, 1500]
        );
        assert_eq!(series.transferred_bits_step, vec![0, 0, 0, 800, 800, 0]);
        assert_eq!(
            series.source_fill_bits,
            vec![1000, 1000, 1000, 1000, 700, 400]
        );
        assert_exact_conservation(&series, "downlink");
    }

    /// FROZEN half-duplex allocation rule: both closed splits the step
    /// by `downlink_share`; exactly one closed takes the full step;
    /// neither closed moves nothing. Share endpoint 1.0 dedicates the
    /// shared step entirely to the downlink.
    #[test]
    fn half_duplex_allocation_rule_exact() {
        // Grid regions: [0,2) both closed, [2,4) downlink only, [4,6)
        // uplink only, [6,8) neither; sample 8 final. Rate 4096 bit/s,
        // step 1 s, share 0.25 -> both-closed caps 1024 down / 3072 up.
        let n = 9;
        let mut down_closed = vec![false; n];
        down_closed[0..4].fill(true);
        let mut up_closed = vec![false; n];
        up_closed[0..2].fill(true);
        up_closed[4..6].fill(true);
        let down_ch = channel(LinkDirection::Downlink, 4096.0, down_closed);
        let up_ch = channel(LinkDirection::Uplink, 4096.0, up_closed);
        // Abundant prefilled sources and infinite stores: the transfer
        // equals the allocated capacity exactly.
        let generation = DataGenerationProfile::ConstantRate { rate_bps: 0.0 };
        let input = TwoNodeFlowInput {
            step_s: 1.0,
            duplex: Duplex::HalfDuplex {
                downlink_share: 0.25,
            },
            downlink: Some(DirectedFlowSpec {
                channel: &down_ch,
                generation: &generation,
                source_buffer: infinite(1_000_000),
                destination_store: infinite(0),
            }),
            uplink: Some(DirectedFlowSpec {
                channel: &up_ch,
                generation: &generation,
                source_buffer: infinite(1_000_000),
                destination_store: infinite(0),
            }),
        };
        let output = TwoNodeFlowSim::run(&input).expect("march should run");
        let down = output.downlink.expect("downlink series present");
        let up = output.uplink.expect("uplink series present");
        assert_eq!(
            down.transferred_bits_step,
            vec![1024, 1024, 4096, 4096, 0, 0, 0, 0, 0],
            "downlink: share while both closed, full step alone, zero open"
        );
        assert_eq!(
            up.transferred_bits_step,
            vec![3072, 3072, 0, 0, 4096, 4096, 0, 0, 0],
            "uplink: complement share while both closed, full step alone"
        );
        assert_exact_conservation(&down, "downlink");
        assert_exact_conservation(&up, "uplink");

        // Share endpoint 1.0: the whole shared step goes downlink.
        let both_closed = vec![true; 3];
        let down_ch = channel(LinkDirection::Downlink, 4096.0, both_closed.clone());
        let up_ch = channel(LinkDirection::Uplink, 4096.0, both_closed);
        let input = TwoNodeFlowInput {
            step_s: 1.0,
            duplex: Duplex::HalfDuplex {
                downlink_share: 1.0,
            },
            downlink: Some(DirectedFlowSpec {
                channel: &down_ch,
                generation: &generation,
                source_buffer: infinite(1_000_000),
                destination_store: infinite(0),
            }),
            uplink: Some(DirectedFlowSpec {
                channel: &up_ch,
                generation: &generation,
                source_buffer: infinite(1_000_000),
                destination_store: infinite(0),
            }),
        };
        let output = TwoNodeFlowSim::run(&input).expect("march should run");
        assert_eq!(
            output.downlink.expect("downlink").transferred_bits_step,
            vec![4096, 4096, 0]
        );
        assert_eq!(
            output.uplink.expect("uplink").transferred_bits_step,
            vec![0, 0, 0]
        );
    }

    /// FDD independence: the downlink series is bit-identical whether or
    /// not an uplink marches alongside it.
    #[test]
    fn fdd_directions_independent() {
        let n = 20;
        let mut closed = vec![false; n];
        closed[5..15].fill(true);
        let down_ch = channel(LinkDirection::Downlink, 2048.0, closed);
        let up_ch = channel(LinkDirection::Uplink, 512.0, vec![true; n]);
        let down_gen = DataGenerationProfile::ConstantRate { rate_bps: 300.0 };
        let up_gen = DataGenerationProfile::ConstantRate { rate_bps: 100.0 };
        let downlink_spec = DirectedFlowSpec {
            channel: &down_ch,
            generation: &down_gen,
            source_buffer: finite(100_000, 12_345),
            destination_store: infinite(0),
        };
        let alone = TwoNodeFlowSim::run(&TwoNodeFlowInput {
            step_s: 2.0,
            duplex: Duplex::Fdd,
            downlink: Some(downlink_spec.clone()),
            uplink: None,
        })
        .expect("downlink-only march should run");
        let together = TwoNodeFlowSim::run(&TwoNodeFlowInput {
            step_s: 2.0,
            duplex: Duplex::Fdd,
            downlink: Some(downlink_spec),
            uplink: Some(DirectedFlowSpec {
                channel: &up_ch,
                generation: &up_gen,
                source_buffer: infinite(0),
                destination_store: finite(1_000_000, 0),
            }),
        })
        .expect("FDD march should run");
        assert_eq!(
            alone.downlink, together.downlink,
            "FDD: the uplink's presence must not perturb the downlink"
        );
        assert_exact_conservation(&together.uplink.expect("uplink series present"), "uplink");
    }

    /// Bit-identical replay: two runs on identical inputs compare equal
    /// with `==` (full struct equality).
    #[test]
    fn bit_identical_replay() {
        let n = 300;
        let mut down_closed = vec![false; n];
        down_closed[40..120].fill(true);
        down_closed[200..260].fill(true);
        let mut up_closed = vec![false; n];
        up_closed[80..160].fill(true);
        let down_ch = channel(LinkDirection::Downlink, 12_345.6, down_closed);
        let up_ch = channel(LinkDirection::Uplink, 6_789.1, up_closed);
        let down_gen = DataGenerationProfile::DutyCycled {
            rate_bps: 4321.0,
            period_s: 120.0,
            duty_fraction: 0.4,
        };
        let up_gen = DataGenerationProfile::PiecewiseTimeline {
            steps: vec![(0.0, 500.0), (100.0, 0.0), (250.0, 2500.0)],
        };
        let input = TwoNodeFlowInput {
            step_s: 1.5,
            duplex: Duplex::HalfDuplex {
                downlink_share: 0.625,
            },
            downlink: Some(DirectedFlowSpec {
                channel: &down_ch,
                generation: &down_gen,
                source_buffer: finite(400_000, 1000),
                destination_store: infinite(0),
            }),
            uplink: Some(DirectedFlowSpec {
                channel: &up_ch,
                generation: &up_gen,
                source_buffer: infinite(0),
                destination_store: finite(150_000, 0),
            }),
        };
        let first = TwoNodeFlowSim::run(&input).expect("march should run");
        let second = TwoNodeFlowSim::run(&input).expect("march should run");
        assert_eq!(first, second, "replay must be bit-identical");
        assert_exact_conservation(first.downlink.as_ref().expect("downlink"), "downlink");
        assert_exact_conservation(first.uplink.as_ref().expect("uplink"), "uplink");
    }

    /// REGRESSION: the final grid sample's generation volume is never
    /// evaluated (no step follows, nothing accumulates it) — a profile
    /// whose rate at the final grid time puts `rate * dt` above the
    /// `bits_per_step` `2^53` bound must NOT reject the run (the C6
    /// `DataFlowSim` accepts the identical profile, recording only the
    /// rate at the final sample; the two engines must accept the same
    /// inputs).
    #[test]
    fn final_sample_generation_volume_never_evaluated() {
        let ch = channel(LinkDirection::Downlink, 1000.0, vec![true; 2]);
        // Last knot lands exactly on the final grid time (1.0 s) with
        // rate * dt = 1e16 > 2^53.
        let generation = DataGenerationProfile::PiecewiseTimeline {
            steps: vec![(0.0, 0.0), (1.0, 1.0e16)],
        };
        let input = TwoNodeFlowInput {
            step_s: 1.0,
            duplex: Duplex::Fdd,
            downlink: Some(DirectedFlowSpec {
                channel: &ch,
                generation: &generation,
                source_buffer: infinite(0),
                destination_store: infinite(0),
            }),
            uplink: None,
        };
        let series = TwoNodeFlowSim::run(&input)
            .expect("the final sample's generation volume is unused and must not reject")
            .downlink
            .expect("downlink series present");
        // The only step (starting at sample 0) generates 0 bits; the
        // final sample accumulates nothing.
        assert_eq!(series.cumulative_generated_bits, vec![0, 0]);
        assert_eq!(series.transferred_bits_step, vec![0, 0]);
        assert_exact_conservation(&series, "downlink");
    }

    /// A single-sample grid records state only: no step follows.
    #[test]
    fn single_sample_records_state_only() {
        let ch = channel(LinkDirection::Downlink, 1000.0, vec![true]);
        let generation = DataGenerationProfile::ConstantRate { rate_bps: 777.0 };
        let input = TwoNodeFlowInput {
            step_s: 1.0,
            duplex: Duplex::Fdd,
            downlink: Some(DirectedFlowSpec {
                channel: &ch,
                generation: &generation,
                source_buffer: finite(1000, 123),
                destination_store: infinite(7),
            }),
            uplink: None,
        };
        let series = TwoNodeFlowSim::run(&input)
            .expect("march should run")
            .downlink
            .expect("downlink series present");
        assert_eq!(series.source_fill_bits, vec![123]);
        assert_eq!(series.destination_fill_bits, vec![7]);
        assert_eq!(series.transferred_bits_step, vec![0]);
        assert_eq!(series.cumulative_generated_bits, vec![0]);
        assert_eq!(series.cumulative_delivered_bits, vec![0]);
        assert_eq!(series.cumulative_dropped_bits, vec![0]);
    }

    /// Every validation rule rejects with a message naming the offending
    /// field (and direction/index where applicable).
    #[test]
    fn validation_rejections() {
        let good_ch = channel(LinkDirection::Downlink, 1000.0, vec![true; 3]);
        let generation = DataGenerationProfile::ConstantRate { rate_bps: 100.0 };

        fn expect_rejects(input: &TwoNodeFlowInput<'_>, needles: &[&str]) {
            let err = TwoNodeFlowSim::run(input)
                .expect_err("input should be rejected")
                .to_string();
            for needle in needles {
                assert!(
                    err.contains(needle),
                    "error '{err}' should contain '{needle}'"
                );
            }
        }

        fn make_input<'a>(
            step_s: f64,
            duplex: Duplex,
            down: Option<DirectedFlowSpec<'a>>,
            up: Option<DirectedFlowSpec<'a>>,
        ) -> TwoNodeFlowInput<'a> {
            TwoNodeFlowInput {
                step_s,
                duplex,
                downlink: down,
                uplink: up,
            }
        }

        let down_spec = DirectedFlowSpec {
            channel: &good_ch,
            generation: &generation,
            source_buffer: finite(1000, 0),
            destination_store: infinite(0),
        };

        // step_s: zero / negative / NaN.
        for bad_step in [0.0, -1.0, f64::NAN] {
            expect_rejects(
                &make_input(bad_step, Duplex::Fdd, Some(down_spec.clone()), None),
                &["step_s"],
            );
        }

        // No direction present.
        expect_rejects(
            &make_input(1.0, Duplex::Fdd, None, None),
            &["at least one direction"],
        );

        // Invalid duplex share (defensive re-validation).
        expect_rejects(
            &make_input(
                1.0,
                Duplex::HalfDuplex {
                    downlink_share: 1.5,
                },
                Some(down_spec.clone()),
                None,
            ),
            &["downlink_share", "[0.0, 1.0]"],
        );

        // Empty channel series.
        let empty_ch = channel(LinkDirection::Downlink, 1000.0, vec![]);
        expect_rejects(
            &make_input(
                1.0,
                Duplex::Fdd,
                Some(DirectedFlowSpec {
                    channel: &empty_ch,
                    ..down_spec.clone()
                }),
                None,
            ),
            &["downlink", "rate_bps", "at least 1"],
        );

        // closed / rate_bps length mismatch.
        let ragged_ch = DirectedChannel {
            closed: vec![true, true],
            ..channel(LinkDirection::Downlink, 1000.0, vec![true; 3])
        };
        expect_rejects(
            &make_input(
                1.0,
                Duplex::Fdd,
                Some(DirectedFlowSpec {
                    channel: &ragged_ch,
                    ..down_spec.clone()
                }),
                None,
            ),
            &["downlink", "closed length (2)", "rate_bps length (3)"],
        );

        // Non-finite / negative rate names the direction and index.
        let mut nan_ch = channel(LinkDirection::Uplink, 1000.0, vec![true; 3]);
        nan_ch.rate_bps[1] = f64::NAN;
        expect_rejects(
            &make_input(
                1.0,
                Duplex::Fdd,
                None,
                Some(DirectedFlowSpec {
                    channel: &nan_ch,
                    ..down_spec.clone()
                }),
            ),
            &["uplink", "rate_bps[1]", "finite"],
        );
        let mut negative_ch = channel(LinkDirection::Downlink, 1000.0, vec![true; 3]);
        negative_ch.rate_bps[2] = -0.5;
        expect_rejects(
            &make_input(
                1.0,
                Duplex::Fdd,
                Some(DirectedFlowSpec {
                    channel: &negative_ch,
                    ..down_spec.clone()
                }),
                None,
            ),
            &["downlink", "rate_bps[2]", ">= 0"],
        );

        // Lengths differing between the two present directions.
        let up_ch = channel(LinkDirection::Uplink, 1000.0, vec![true; 4]);
        expect_rejects(
            &make_input(
                1.0,
                Duplex::Fdd,
                Some(down_spec.clone()),
                Some(DirectedFlowSpec {
                    channel: &up_ch,
                    ..down_spec.clone()
                }),
            ),
            &["downlink channel length (3)", "uplink channel length (4)"],
        );

        // Above the shared MAX_DATA_FLOW_SAMPLES cap.
        let oversize_ch = channel(
            LinkDirection::Downlink,
            0.0,
            vec![false; MAX_DATA_FLOW_SAMPLES + 1],
        );
        expect_rejects(
            &make_input(
                1.0,
                Duplex::Fdd,
                Some(DirectedFlowSpec {
                    channel: &oversize_ch,
                    ..down_spec.clone()
                }),
                None,
            ),
            &["MAX_DATA_FLOW_SAMPLES", "exceeds"],
        );

        // Invalid profile bubbled (defensive re-validation).
        let bad_generation = DataGenerationProfile::ConstantRate { rate_bps: -5.0 };
        expect_rejects(
            &make_input(
                1.0,
                Duplex::Fdd,
                Some(DirectedFlowSpec {
                    generation: &bad_generation,
                    ..down_spec.clone()
                }),
                None,
            ),
            &["ConstantRate", "rate_bps"],
        );

        // Hand-built invalid buffer spec (public fields) caught by the
        // defensive re-validation.
        expect_rejects(
            &make_input(
                1.0,
                Duplex::Fdd,
                Some(DirectedFlowSpec {
                    source_buffer: BufferSpec {
                        capacity: BufferCapacity::FiniteBits(5),
                        initial_fill_bits: 6,
                    },
                    ..down_spec.clone()
                }),
                None,
            ),
            &["initial_fill_bits", "5 bits"],
        );
    }

    /// `u64` overflow in the accounting rejects loudly instead of
    /// wrapping: an extreme 2^53 bit/s source with no drain overflows
    /// the source fill after 2048 steps.
    #[test]
    fn u64_overflow_rejected_loudly() {
        let n = 2049;
        let ch = channel(LinkDirection::Downlink, 0.0, vec![false; n]);
        let generation = DataGenerationProfile::ConstantRate {
            rate_bps: 9_007_199_254_740_992.0,
        };
        let input = TwoNodeFlowInput {
            step_s: 1.0,
            duplex: Duplex::Fdd,
            downlink: Some(DirectedFlowSpec {
                channel: &ch,
                generation: &generation,
                source_buffer: infinite(0),
                destination_store: infinite(0),
            }),
            uplink: None,
        };
        let err = TwoNodeFlowSim::run(&input)
            .expect_err("u64 overflow must be rejected")
            .to_string();
        for needle in ["downlink", "overflows u64", "sample 2047"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }
}
