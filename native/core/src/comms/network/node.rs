//! Network nodes and per-destination integer-bit buffers (N1, plan
//! DOMAIN layer): [`NodeId`] / [`NodeKind`] identify the 2-node
//! endpoints, [`BufferSpec`] / [`BufferCapacity`] describe one node's
//! per-destination buffer, and [`NodeBuffers`] holds the live
//! integer-bit buffer states keyed by FINAL destination.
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

use std::collections::BTreeMap;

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

/// Outcome of one [`NodeBuffers::deposit`]: how many bits the buffer
/// accepted and how many it dropped (drop-new overflow).
///
/// Conservation by construction: `accepted_bits + dropped_bits` equals
/// the deposited amount exactly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DepositOutcome {
    /// Bits accepted into the buffer.
    pub accepted_bits: u64,
    /// Bits dropped by the drop-new overflow policy.
    pub dropped_bits: u64,
}

/// Live per-destination buffer state of one node, whole bits.
///
/// State of ONE per-destination buffer (private: the map entry of
/// [`NodeBuffers`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DestinationBuffer {
    /// Buffer capacity.
    capacity: BufferCapacity,
    /// Current fill, whole bits; within the finite capacity by
    /// construction.
    fill_bits: u64,
}

/// The live buffers of one node, keyed by FINAL DESTINATION (the FROZEN
/// per-destination granularity decision), whole bits.
///
/// `BTreeMap` keyed by [`NodeId`] for deterministic iteration order
/// (bit-identical replay is a REQUIRED test invariant). Destinations are
/// registered at construction ([`NodeBuffers::from_specs`]); an
/// unregistered destination behaves as a zero-capacity buffer — it holds
/// nothing (`available_bits` = 0, `free_bits` = `Some(0)`) and a deposit
/// to it drops every bit (drop-new; the drop is visible in the
/// conservation accounting, never silent).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NodeBuffers {
    /// Per-destination buffer states, keyed by final destination.
    buffers: BTreeMap<NodeId, DestinationBuffer>,
}

impl NodeBuffers {
    /// Build the node's buffers from per-destination specs (each spec
    /// re-validated defensively — the fields are public).
    pub fn from_specs(specs: BTreeMap<NodeId, BufferSpec>) -> LeibnizResult<Self> {
        let mut buffers = BTreeMap::new();
        for (destination, spec) in specs {
            spec.validate()?;
            buffers.insert(
                destination,
                DestinationBuffer {
                    capacity: spec.capacity,
                    fill_bits: spec.initial_fill_bits,
                },
            );
        }
        Ok(Self { buffers })
    }

    /// Bits currently buffered for `dest`, whole bits (0 for an
    /// unregistered destination).
    pub fn available_bits(&self, dest: &NodeId) -> u64 {
        self.buffers.get(dest).map_or(0, |buffer| buffer.fill_bits)
    }

    /// Free space of the `dest` buffer, whole bits: `None` means
    /// infinite (the ground source/sink); `Some(0)` for a full — or
    /// unregistered — destination.
    pub fn free_bits(&self, dest: &NodeId) -> Option<u64> {
        match self.buffers.get(dest) {
            None => Some(0),
            Some(buffer) => match buffer.capacity {
                BufferCapacity::Infinite => None,
                // fill <= capacity by construction; the subtraction
                // cannot underflow.
                BufferCapacity::FiniteBits(capacity_bits) => Some(capacity_bits - buffer.fill_bits),
            },
        }
    }

    /// Deposit `bits` into the `dest` buffer (drop-new overflow: bits
    /// beyond the free space are dropped, never the already-buffered
    /// ones), returning exactly how many were accepted and dropped
    /// (`accepted_bits + dropped_bits == bits` by construction).
    ///
    /// A [`BufferCapacity::Infinite`] buffer accepts every bit up to the
    /// `u64` representability headroom (`u64::MAX - fill`); bits beyond
    /// it are reported dropped in the outcome rather than wrapping —
    /// never silent (the drop stays visible in the conservation
    /// accounting) and unreachable through `bits_per_step`-bounded
    /// inputs on the capped sim grid. An unregistered destination
    /// behaves as a zero-capacity buffer: every bit drops.
    pub fn deposit(&mut self, dest: &NodeId, bits: u64) -> DepositOutcome {
        let Some(buffer) = self.buffers.get_mut(dest) else {
            // Unregistered destination: zero-capacity buffer — every
            // bit drops (visible in the outcome, never silent).
            return DepositOutcome {
                accepted_bits: 0,
                dropped_bits: bits,
            };
        };
        let headroom_bits = match buffer.capacity {
            // The u64 headroom is the hard representability bound even
            // for an "infinite" buffer — deposits never wrap.
            BufferCapacity::Infinite => u64::MAX - buffer.fill_bits,
            // fill <= capacity by construction; the subtraction cannot
            // underflow.
            BufferCapacity::FiniteBits(capacity_bits) => capacity_bits - buffer.fill_bits,
        };
        let accepted_bits = u64::min(bits, headroom_bits);
        // accepted <= headroom by the min above, so the sum stays within
        // u64 (and within a finite capacity) — the add cannot wrap.
        buffer.fill_bits += accepted_bits;
        DepositOutcome {
            accepted_bits,
            // accepted <= bits by the min above; cannot underflow.
            dropped_bits: bits - accepted_bits,
        }
    }

    /// Withdraw `bits` from the `dest` buffer; a withdrawal beyond the
    /// buffered amount is a LOUD `LeibnizError` naming the destination
    /// and amounts — never a silent clamp. An unregistered destination
    /// holds nothing: any non-zero withdrawal from it is rejected.
    pub fn withdraw(&mut self, dest: &NodeId, bits: u64) -> LeibnizResult<()> {
        let Some(buffer) = self.buffers.get_mut(dest) else {
            if bits == 0 {
                return Ok(());
            }
            return Err(LeibnizError::validation(format!(
                "network buffer withdraw of {bits} bits for destination \"{dest}\" \
                 exceeds the buffered 0 bits (unregistered destination) — never \
                 clamped silently"
            )));
        };
        let fill_bits = buffer.fill_bits;
        match fill_bits.checked_sub(bits) {
            Some(remaining_bits) => {
                buffer.fill_bits = remaining_bits;
                Ok(())
            }
            None => Err(LeibnizError::validation(format!(
                "network buffer withdraw of {bits} bits for destination \"{dest}\" \
                 exceeds the buffered {fill_bits} bits — never clamped silently"
            ))),
        }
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

    fn node(name: &str) -> NodeId {
        NodeId::new(name).expect("node id should build")
    }

    fn buffers(specs: &[(&str, BufferCapacity, u64)]) -> NodeBuffers {
        let map: BTreeMap<NodeId, BufferSpec> = specs
            .iter()
            .map(|&(name, capacity, initial_fill_bits)| {
                (
                    node(name),
                    BufferSpec::new(capacity, initial_fill_bits).expect("spec should build"),
                )
            })
            .collect();
        NodeBuffers::from_specs(map).expect("buffers should build")
    }

    #[test]
    fn deposit_accepts_up_to_free_space_and_drops_the_rest() {
        let ground = node("gs-1");
        let mut nb = buffers(&[("gs-1", BufferCapacity::FiniteBits(100), 30)]);

        // Fits entirely: everything accepted, nothing dropped.
        assert_eq!(
            nb.deposit(&ground, 50),
            DepositOutcome {
                accepted_bits: 50,
                dropped_bits: 0
            }
        );
        assert_eq!(nb.available_bits(&ground), 80);
        assert_eq!(nb.free_bits(&ground), Some(20));

        // Overflows: exactly the free space accepted, the rest dropped
        // (drop-new: the buffered bits stay).
        assert_eq!(
            nb.deposit(&ground, 50),
            DepositOutcome {
                accepted_bits: 20,
                dropped_bits: 30
            }
        );
        assert_eq!(nb.available_bits(&ground), 100);
        assert_eq!(nb.free_bits(&ground), Some(0));

        // Full buffer: everything dropped.
        assert_eq!(
            nb.deposit(&ground, 10),
            DepositOutcome {
                accepted_bits: 0,
                dropped_bits: 10
            }
        );
        assert_eq!(nb.available_bits(&ground), 100);
    }

    #[test]
    fn deposit_infinite_accepts_everything_up_to_the_u64_headroom() {
        let sink = node("gs-1");
        let mut nb = buffers(&[("gs-1", BufferCapacity::Infinite, 0)]);

        // An infinite buffer accepts arbitrarily large deposits.
        assert_eq!(
            nb.deposit(&sink, 1 << 60),
            DepositOutcome {
                accepted_bits: 1 << 60,
                dropped_bits: 0
            }
        );
        assert_eq!(nb.available_bits(&sink), 1 << 60);
        assert_eq!(nb.free_bits(&sink), None, "infinite free space is None");

        // The u64 representability headroom is the hard bound: bits
        // beyond it report as dropped (visible, never wrapped).
        let mut near_full = buffers(&[("gs-1", BufferCapacity::Infinite, u64::MAX - 5)]);
        assert_eq!(
            near_full.deposit(&sink, 10),
            DepositOutcome {
                accepted_bits: 5,
                dropped_bits: 5
            }
        );
        assert_eq!(near_full.available_bits(&sink), u64::MAX);
    }

    #[test]
    fn deposit_to_unregistered_destination_drops_every_bit() {
        let mut nb = buffers(&[("gs-1", BufferCapacity::FiniteBits(100), 0)]);
        let stranger = node("sc-9");
        assert_eq!(
            nb.deposit(&stranger, 42),
            DepositOutcome {
                accepted_bits: 0,
                dropped_bits: 42
            }
        );
        assert_eq!(nb.available_bits(&stranger), 0);
        assert_eq!(nb.free_bits(&stranger), Some(0));
    }

    #[test]
    fn withdraw_happy_path_and_loud_underflow() {
        let dest = node("gs-1");
        let mut nb = buffers(&[("gs-1", BufferCapacity::FiniteBits(100), 60)]);

        nb.withdraw(&dest, 25).expect("withdraw within the fill");
        assert_eq!(nb.available_bits(&dest), 35);
        nb.withdraw(&dest, 35).expect("withdraw to exactly empty");
        assert_eq!(nb.available_bits(&dest), 0);
        nb.withdraw(&dest, 0).expect("zero withdraw is a no-op");

        // Underflow rejects loudly naming destination and amounts, and
        // leaves the state untouched.
        let mut loaded = buffers(&[("gs-1", BufferCapacity::FiniteBits(100), 10)]);
        let err = loaded
            .withdraw(&dest, 11)
            .expect_err("underflowing withdraw must be rejected")
            .to_string();
        for needle in ["11 bits", "gs-1", "10 bits", "never clamped"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
        assert_eq!(
            loaded.available_bits(&dest),
            10,
            "failed withdraw is a no-op"
        );

        // Unregistered destination: zero withdraw fine, non-zero loud.
        let stranger = node("sc-9");
        loaded
            .withdraw(&stranger, 0)
            .expect("zero withdraw from an unregistered destination is a no-op");
        let err = loaded
            .withdraw(&stranger, 1)
            .expect_err("non-zero withdraw from an unregistered destination must reject")
            .to_string();
        for needle in ["sc-9", "unregistered"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }

    #[test]
    fn from_specs_revalidates_defensively() {
        // The fields are public: a hand-built spec can violate the
        // fill-within-capacity rule and must be caught by from_specs.
        let bad = BufferSpec {
            capacity: BufferCapacity::FiniteBits(5),
            initial_fill_bits: 6,
        };
        let err = NodeBuffers::from_specs(BTreeMap::from([(node("gs-1"), bad)]))
            .expect_err("invalid spec must be rejected")
            .to_string();
        for needle in ["initial_fill_bits", "5 bits", "6"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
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
