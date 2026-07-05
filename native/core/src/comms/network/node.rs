//! Network nodes and per-destination integer-bit buffers (N1, plan
//! DOMAIN layer): [`NodeId`] / [`NodeKind`] identify the 2-node
//! endpoints, and [`BufferSpec`] / [`BufferCapacity`] describe one
//! node's per-destination buffer. [`BufferCapacity::headroom_bits`] /
//! [`BufferCapacity::drop_over_capacity_bits`] are the SINGLE HOME of
//! the buffer arithmetic (free-space headroom and the drop-new
//! overflow computation) every flow layer delegates to.
//!
//! FROZEN N1 conventions restated (the accounting contract lives in
//! `comms/network/flow.rs`): buffers and per-step transfers are WHOLE
//! BITS (`u64`); `bits_per_step` in `comms/network/channel.rs` is the
//! SINGLE rounding point of the whole N1 accounting — this module never
//! rounds; ground stations are effectively infinite source/sink
//! ([`BufferCapacity::Infinite`]) while spacecraft carry finite
//! recorders ([`BufferCapacity::FiniteBits`]); overflow policy is
//! drop-new applied AFTER the step's transfer; all `u64` arithmetic is
//! checked (`checked_add` / `checked_sub`) with loud
//! `LeibnizError` — never wraps; underflow on withdraw is a loud error,
//! never silent; errors via `LeibnizError::validation` naming the field
//! — never silent clamps; fully deterministic (`BTreeMap` keyed by
//! [`NodeId`] for deterministic iteration order — no RNG anywhere;
//! bit-identical replay is a REQUIRED test invariant).

use crate::{
    comms::network::channel::MAX_EXACT_F64_BITS,
    mission::comms::RecorderSpec,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Stable identifier of one network node (newtype over `String`).
///
/// Non-empty by construction; `Ord + Eq + Hash` so per-destination
/// buffer maps iterate deterministically (`BTreeMap` order).
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct NodeId(String);

impl NodeId {
    /// Build a validated node id: the name must be non-empty.
    pub fn new(name: impl Into<String>) -> LeibnizResult<Self> {
        let name = name.into();
        if name.is_empty() {
            return Err(LeibnizError::validation(
                "network node id must be non-empty, got \"\"",
            ));
        }
        Ok(Self(name))
    }

    /// The node id as a string slice.
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl std::fmt::Display for NodeId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

/// Kind of one network node (FROZEN N1 buffer convention: ground
/// stations are effectively infinite source/sink, spacecraft carry
/// finite recorders).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NodeKind {
    /// Spacecraft node: finite onboard recorder buffers.
    Spacecraft,
    /// Ground-station node: effectively infinite source/sink buffers.
    GroundStation,
}

/// Capacity of one per-destination buffer, whole bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BufferCapacity {
    /// Effectively infinite buffer (the FROZEN ground source/sink
    /// convention): deposits always accept, free space is unbounded.
    Infinite,
    /// Finite buffer of exactly this many bits (the spacecraft recorder
    /// convention).
    FiniteBits(u64),
}

impl BufferCapacity {
    /// Free space above `fill_bits`, whole bits — THE single-home
    /// headroom rule of the N1 buffer arithmetic (the flow marches and
    /// the max-flow boundary arcs all delegate here, never re-derive):
    ///
    /// - [`BufferCapacity::Infinite`]: the `u64` representability
    ///   headroom `u64::MAX - fill_bits` — the hard bound even for an
    ///   "infinite" buffer, so deposits never wrap;
    /// - [`BufferCapacity::FiniteBits`]: `capacity - fill_bits`,
    ///   SATURATING at 0 — a generation-overfilled origin reports zero
    ///   free space until the drop-new pass restores the invariant.
    pub fn headroom_bits(self, fill_bits: u64) -> u64 {
        match self {
            Self::Infinite => u64::MAX - fill_bits,
            Self::FiniteBits(capacity_bits) => capacity_bits.saturating_sub(fill_bits),
        }
    }

    /// Bits `fill_bits` exceeds a FINITE capacity by — THE single-home
    /// drop-new overflow computation (0 when the fill is within
    /// capacity, and always 0 for [`BufferCapacity::Infinite`]): the
    /// amount the drop-new policy removes AFTER a step's transfers.
    pub fn drop_over_capacity_bits(self, fill_bits: u64) -> u64 {
        match self {
            Self::Infinite => 0,
            Self::FiniteBits(capacity_bits) => fill_bits.saturating_sub(capacity_bits),
        }
    }
}

/// Validated spec of one per-destination buffer: capacity plus the
/// initial fill, whole bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BufferSpec {
    /// Buffer capacity ([`BufferCapacity::Infinite`] is the ground
    /// source/sink).
    pub capacity: BufferCapacity,
    /// Initial fill, whole bits; at most the finite capacity (any fill
    /// is valid against an infinite capacity).
    pub initial_fill_bits: u64,
}

impl BufferSpec {
    /// Build a validated buffer spec.
    pub fn new(capacity: BufferCapacity, initial_fill_bits: u64) -> LeibnizResult<Self> {
        let spec = Self {
            capacity,
            initial_fill_bits,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the spec: a finite capacity bounds the initial fill
    /// (`initial_fill_bits <= capacity`, equality allowed — a full
    /// buffer is valid); an infinite capacity accepts any initial fill.
    ///
    /// Public (not just enforced at construction) so downstream inputs
    /// embedding a spec can re-validate defensively — the fields are
    /// public and the flow/sim layers never trust them silently.
    pub fn validate(&self) -> LeibnizResult<()> {
        if let BufferCapacity::FiniteBits(capacity_bits) = self.capacity
            && self.initial_fill_bits > capacity_bits
        {
            return Err(LeibnizError::validation(format!(
                "network buffer initial_fill_bits must be <= the finite capacity \
                 ({capacity_bits} bits), got {}",
                self.initial_fill_bits
            )));
        }
        Ok(())
    }
}

/// Bridge the C6 float-bit [`RecorderSpec`] into the N1 integer-bit
/// [`BufferSpec`] (finite capacity).
///
/// REJECTS (`LeibnizError::validation` naming the field) a capacity or
/// initial fill that is not a whole number of bits or exceeds `2^53`
/// (the f64 exact-integer bound — the integer-engine boundary) — this
/// bridge NEVER rounds: `bits_per_step` in `comms/network/channel.rs`
/// stays the single rounding point of the N1 accounting.
pub fn buffer_spec_from_recorder(recorder: &RecorderSpec) -> LeibnizResult<BufferSpec> {
    // Defensive re-validation (finite, capacity > 0, fill within it) —
    // the fields below are then guaranteed finite and non-negative.
    recorder.validate()?;
    let capacity_bits = exact_whole_bits(recorder.capacity_bits(), "recorder capacity_bits")?;
    let initial_fill_bits =
        exact_whole_bits(recorder.initial_fill_bits(), "recorder initial_fill_bits")?;
    BufferSpec::new(BufferCapacity::FiniteBits(capacity_bits), initial_fill_bits)
}

/// Convert a validated-finite non-negative float bit count into the
/// integer engine EXACTLY: rejects (`LeibnizError::validation` naming
/// `field`) a value above `2^53` (the f64 exact-integer bound) or one
/// that is not a whole number of bits — NEVER rounds (`bits_per_step` in
/// `comms/network/channel.rs` stays the single rounding point).
fn exact_whole_bits(value_bits: f64, field: &str) -> LeibnizResult<u64> {
    if value_bits > MAX_EXACT_F64_BITS {
        return Err(LeibnizError::validation(format!(
            "network buffer {field} = {value_bits} bits exceeds 2^53 \
             ({MAX_EXACT_F64_BITS} bits), the f64 exact-integer bound of the \
             integer-bit accounting — never rounded"
        )));
    }
    if value_bits.floor() != value_bits {
        return Err(LeibnizError::validation(format!(
            "network buffer {field} = {value_bits} bits must be a whole number of \
             bits for the integer-bit accounting — never rounded"
        )));
    }
    // Whole, finite, non-negative, and at most 2^53: the cast is exact.
    Ok(value_bits as u64)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The single-home headroom rule: a finite buffer reports exactly
    /// its free space (saturating at 0 above capacity — the
    /// generation-overfilled origin case), an infinite one the `u64`
    /// representability headroom.
    #[test]
    fn headroom_bits_finite_and_infinite() {
        let finite = BufferCapacity::FiniteBits(100);
        assert_eq!(finite.headroom_bits(0), 100);
        assert_eq!(finite.headroom_bits(30), 70);
        assert_eq!(finite.headroom_bits(100), 0, "a full buffer has none");
        assert_eq!(
            finite.headroom_bits(140),
            0,
            "over-capacity fill saturates to 0 free space — never wraps"
        );

        let infinite = BufferCapacity::Infinite;
        assert_eq!(infinite.headroom_bits(0), u64::MAX);
        assert_eq!(
            infinite.headroom_bits(u64::MAX - 5),
            5,
            "the u64 representability headroom is the hard bound"
        );
        assert_eq!(infinite.headroom_bits(u64::MAX), 0);
    }

    /// The single-home drop-new computation: only a finite buffer's
    /// over-capacity fill drops, exactly the excess.
    #[test]
    fn drop_over_capacity_bits_finite_and_infinite() {
        let finite = BufferCapacity::FiniteBits(100);
        assert_eq!(finite.drop_over_capacity_bits(0), 0);
        assert_eq!(finite.drop_over_capacity_bits(100), 0, "full is not over");
        assert_eq!(
            finite.drop_over_capacity_bits(130),
            30,
            "exactly the excess"
        );

        let infinite = BufferCapacity::Infinite;
        assert_eq!(infinite.drop_over_capacity_bits(0), 0);
        assert_eq!(infinite.drop_over_capacity_bits(u64::MAX), 0);
    }

    /// The two primitives conserve by construction: for any fill and
    /// deposit, accepted (up to the headroom) plus dropped equals the
    /// deposit, and the drop-new pass restores fill <= capacity.
    #[test]
    fn headroom_and_drop_new_compose_conservatively() {
        let capacity = BufferCapacity::FiniteBits(100);
        let fill = 90_u64;
        let deposit = 25_u64;
        let accepted = deposit.min(capacity.headroom_bits(fill));
        assert_eq!(accepted, 10, "accepts exactly the free space");
        assert_eq!(deposit - accepted, 15, "drop-new overflow visible");

        // The N1 drop-AFTER-transfer order: an unclamped deposit
        // overfills, then the drop-new pass removes exactly the excess.
        let overfilled = fill + deposit;
        assert_eq!(capacity.drop_over_capacity_bits(overfilled), 15);
        assert_eq!(
            overfilled - capacity.drop_over_capacity_bits(overfilled),
            100
        );
    }

    #[test]
    fn buffer_spec_from_recorder_converts_exactly() {
        let recorder = RecorderSpec::new(1_000_000.0, 4096.0).expect("recorder should build");
        let spec = buffer_spec_from_recorder(&recorder).expect("whole-bit recorder converts");
        assert_eq!(spec.capacity, BufferCapacity::FiniteBits(1_000_000));
        assert_eq!(spec.initial_fill_bits, 4096);

        // Exactly 2^53 is the last exactly-representable whole count and
        // is accepted.
        let recorder = RecorderSpec::new(MAX_EXACT_F64_BITS, MAX_EXACT_F64_BITS)
            .expect("recorder should build");
        let spec = buffer_spec_from_recorder(&recorder).expect("2^53 converts exactly");
        assert_eq!(
            spec.capacity,
            BufferCapacity::FiniteBits(9_007_199_254_740_992)
        );
        assert_eq!(spec.initial_fill_bits, 9_007_199_254_740_992);
    }

    #[test]
    fn buffer_spec_from_recorder_rejections_never_round() {
        fn expect_rejects(capacity_bits: f64, initial_fill_bits: f64, needles: &[&str]) {
            let recorder =
                RecorderSpec::new(capacity_bits, initial_fill_bits).expect("recorder should build");
            let err = buffer_spec_from_recorder(&recorder)
                .expect_err("recorder should be rejected")
                .to_string();
            for needle in needles {
                assert!(
                    err.contains(needle),
                    "error '{err}' should contain '{needle}'"
                );
            }
        }

        // Fractional capacity / fill: never rounded.
        expect_rejects(
            12_345.678,
            0.0,
            &["capacity_bits", "whole number", "never rounded"],
        );
        expect_rejects(
            65_536.0,
            0.5,
            &["initial_fill_bits", "whole number", "never rounded"],
        );

        // Above 2^53 (2^54 is whole but beyond the exact-integer bound).
        expect_rejects(
            18_014_398_509_481_984.0,
            0.0,
            &["capacity_bits", "2^53", "never rounded"],
        );
        expect_rejects(
            18_014_398_509_481_984.0,
            18_014_398_509_481_984.0,
            &["capacity_bits", "2^53"],
        );
    }
}
