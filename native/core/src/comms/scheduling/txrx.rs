//! Generalized (Tx node x Rx antenna) contact scheduling (N4): the C8
//! greedy contention scheduler lifted from (spacecraft x ground
//! antenna) to ANY transmitting node against ANY receiving node's
//! antenna pool — ground downlink contention AND inter-satellite-link
//! antenna contention through ONE core.
//!
//! FROZEN N4 shapes and semantics (owner: P3-txrx-scheduler). The
//! FROZEN generalized invariants restate C8 verbatim with
//! (spacecraft_id, station_id) generalized to (tx_id, rx_id):
//! - DETERMINISTIC GREEDY scheduling over the TOTAL processing order
//!   [`TxRxOpportunity::total_order`] (priority descending, start
//!   ascending, tx id, rx id, end, mean rate, peak rate, source index —
//!   EVERY field compared, the permutation-stability guarantee);
//! - per-Rx-NODE antenna occupancy: `antenna_count` simultaneous
//!   contacts with setup/teardown busy gaps
//!   (`busy = [start - setup_s, end + teardown_s]`), TOUCHING busy
//!   endpoints allowed, deterministic first-free antenna assignment
//!   (indices scanned ascending);
//! - per-Tx-NODE exclusivity (v1: one transmit chain per Tx node): the
//!   placed contact intervals of one Tx node never overlap across
//!   receivers/antennas (touching allowed; no Tx-side setup/teardown
//!   gaps);
//! - NO PREEMPTION: once placed, a contact is never displaced;
//! - optional TRIMMING: a blocked opportunity may be shortened to the
//!   free capacity, but never below a `min_contact_s` floor;
//! - the strict-overlap rule (`s1 < e2 && s2 < e1`) and the
//!   sorted-occupancy insertion reuse the C8 forms verbatim;
//! - FROZEN v1 RESOURCE MODEL: a node's Tx chain and its Rx antenna
//!   pool are SEPARATE resources — a spacecraft may RECEIVE on one of
//!   its ISL antennas while its own Tx chain transmits elsewhere (the
//!   documented v1 simplification; half-duplex terminals are a
//!   documented v2);
//! - time is TDB `et` seconds past J2000; rates are bit/s; FULLY
//!   DETERMINISTIC — no RNG anywhere.
//!
//! The C8 `GreedyPriorityScheduler` (`scheduling/scheduler.rs`) is a
//! BIT-IDENTICAL thin wrapper over [`GreedyTxRxScheduler`]
//! (spacecraft_id -> tx_id, station_id -> rx_id) — the P3 regression
//! invariant; the frozen algorithm is single-homed HERE.

use std::collections::HashMap;

use crate::{
    comms::network::terminal::{GroundTerminalSpec, MAX_ANTENNA_COUNT},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// One schedulable Tx-to-Rx contact candidate: the transmitting node,
/// the receiving node, its RF-feasible window, the mean/peak achievable
/// information rates over that window (from the C4 contact series), a
/// scheduling priority, and the caller's provenance index.
///
/// FROZEN N4 shape (owner: P3-txrx-scheduler; `source_index` added by
/// the N4 review fix — contacts must be attributable to the exact
/// opportunity source, or parallel same-endpoint edges alias).
#[derive(Debug, Clone, PartialEq)]
pub struct TxRxOpportunity {
    /// Transmitting node id (spacecraft or ground station).
    pub tx_id: String,
    /// Receiving node id (the antenna-pool owner).
    pub rx_id: String,
    /// Window start, absolute `et` seconds (TDB past J2000).
    pub start_et_s: f64,
    /// Window end, absolute `et` seconds (TDB past J2000).
    pub end_et_s: f64,
    /// Mean achievable information rate over the window, bit/s.
    pub mean_rate_bps: f64,
    /// Peak achievable information rate over the window, bit/s.
    pub peak_rate_bps: f64,
    /// Scheduling priority (higher schedules first — FROZEN: priority
    /// descending is the first key of the total processing order).
    pub priority: f64,
    /// Caller-side provenance index (e.g. the originating network edge
    /// index): OPAQUE to the scheduler, echoed verbatim on the placed
    /// [`TxRxScheduledContact`] (and inside the rejected opportunity)
    /// so every contact is attributable to the exact source that
    /// submitted it — two nodes may carry PARALLEL channels between the
    /// same endpoint pair, and `(tx_id, rx_id)` alone cannot tell their
    /// contacts apart. Also the FINAL total-order tie-break: callers
    /// must assign it deterministically (an input-slot or edge index).
    pub source_index: usize,
}

impl TxRxOpportunity {
    /// Validate the opportunity.
    ///
    /// FROZEN rules (the C8 `ContactOpportunity::validate` field rules
    /// verbatim, plus one): non-empty `tx_id` / `rx_id`; ADDITIONALLY
    /// `tx_id != rx_id` (a node never schedules a contact with
    /// itself); finite times with `start < end`; finite non-negative
    /// rates with `mean <= peak`; finite priority.
    ///
    /// # Errors
    ///
    /// `LeibnizError::validation` naming the offending field for every
    /// rejection above.
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.tx_id.is_empty() {
            return Err(LeibnizError::validation(
                "txrx opportunity tx_id must be non-empty".to_string(),
            ));
        }
        if self.rx_id.is_empty() {
            return Err(LeibnizError::validation(
                "txrx opportunity rx_id must be non-empty".to_string(),
            ));
        }
        if self.tx_id == self.rx_id {
            return Err(LeibnizError::validation(format!(
                "txrx opportunity tx_id and rx_id must differ (a node never schedules a \
                 contact with itself), got '{}' for both",
                self.tx_id
            )));
        }
        for (value, field) in [(self.start_et_s, "start_et_s"), (self.end_et_s, "end_et_s")] {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "txrx opportunity {field} must be finite, got {value}"
                )));
            }
        }
        if self.start_et_s >= self.end_et_s {
            return Err(LeibnizError::validation(format!(
                "txrx opportunity start_et_s must be strictly before end_et_s, got \
                 start_et_s {} and end_et_s {}",
                self.start_et_s, self.end_et_s
            )));
        }
        for (value, field) in [
            (self.mean_rate_bps, "mean_rate_bps"),
            (self.peak_rate_bps, "peak_rate_bps"),
        ] {
            if !value.is_finite() || value < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "txrx opportunity {field} must be finite and >= 0, got {value}"
                )));
            }
        }
        if self.peak_rate_bps < self.mean_rate_bps {
            return Err(LeibnizError::validation(format!(
                "txrx opportunity peak_rate_bps must be at least mean_rate_bps, got \
                 peak_rate_bps {} and mean_rate_bps {}",
                self.peak_rate_bps, self.mean_rate_bps
            )));
        }
        if !self.priority.is_finite() {
            return Err(LeibnizError::validation(format!(
                "txrx opportunity priority must be finite, got {}",
                self.priority
            )));
        }
        Ok(())
    }

    /// Window duration, seconds (`end_et_s - start_et_s`).
    pub fn duration_s(&self) -> f64 {
        self.end_et_s - self.start_et_s
    }

    /// The FROZEN total processing order (the C8
    /// `ContactOpportunity::total_order` comparator chain VERBATIM with
    /// `(spacecraft_id, station_id)` generalized to `(tx_id, rx_id)`):
    /// priority DESCENDING (via `f64::total_cmp`), then `start_et_s`
    /// ascending, then `tx_id` ascending, then `rx_id` ascending, then
    /// `end_et_s` ascending, then `mean_rate_bps` ascending, then
    /// `peak_rate_bps` ascending, then `source_index` ascending (the
    /// N4 review-fix addendum: RF-identical opportunities from PARALLEL
    /// same-endpoint sources still process in a caller-controlled
    /// deterministic order).
    ///
    /// The chain compares EVERY field, so two opportunities that
    /// compare `Equal` are field-identical: any stable or unstable
    /// sort therefore yields the same output sequence regardless of
    /// the input permutation — the permutation-stability guarantee
    /// that makes the greedy pass bit-identical across replays
    /// (callers assign `source_index` deterministically, so the
    /// guarantee carries over unchanged).
    pub fn total_order(a: &Self, b: &Self) -> std::cmp::Ordering {
        b.priority
            .total_cmp(&a.priority)
            .then_with(|| a.start_et_s.total_cmp(&b.start_et_s))
            .then_with(|| a.tx_id.cmp(&b.tx_id))
            .then_with(|| a.rx_id.cmp(&b.rx_id))
            .then_with(|| a.end_et_s.total_cmp(&b.end_et_s))
            .then_with(|| a.mean_rate_bps.total_cmp(&b.mean_rate_bps))
            .then_with(|| a.peak_rate_bps.total_cmp(&b.peak_rate_bps))
            .then_with(|| a.source_index.cmp(&b.source_index))
    }
}

/// Per-receiving-node scheduling capacity: how many simultaneous
/// contacts the node's antenna pool supports and the setup/teardown
/// busy gaps around each (the C8 `StationCapacity` generalized to any
/// Rx node — ground station OR spacecraft ISL antenna pool).
///
/// FROZEN N4 shape (owner: P3-txrx-scheduler).
#[derive(Debug, Clone, PartialEq)]
pub struct RxAntennaCapacity {
    /// Receiving node id (matches `TxRxOpportunity::rx_id`).
    pub rx_id: String,
    /// Number of independently steerable antennas (simultaneous-contact
    /// capacity); at least 1 and at most [`MAX_ANTENNA_COUNT`](crate::comms::network::terminal::MAX_ANTENNA_COUNT).
    pub antenna_count: usize,
    /// Pre-contact setup gap, seconds (antenna busy from
    /// `start - setup_s`).
    pub setup_s: f64,
    /// Post-contact teardown gap, seconds (antenna busy until
    /// `end + teardown_s`).
    pub teardown_s: f64,
}

impl RxAntennaCapacity {
    /// Validate the capacity.
    ///
    /// FROZEN rules (the C8 `StationCapacity::validate` rules
    /// verbatim): non-empty `rx_id`; `antenna_count` between 1 and
    /// [`MAX_ANTENNA_COUNT`](crate::comms::network::terminal::MAX_ANTENNA_COUNT) (the single-home resource cap from
    /// `network/terminal.rs` — the scheduler allocates and scans one
    /// occupancy list per antenna, so the user-controlled cardinality
    /// needs the explicit cap); finite non-negative setup/teardown
    /// gaps.
    ///
    /// # Errors
    ///
    /// `LeibnizError::validation` naming the offending field for every
    /// rejection above.
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.rx_id.is_empty() {
            return Err(LeibnizError::validation(
                "rx antenna capacity rx_id must be non-empty".to_string(),
            ));
        }
        if self.antenna_count < 1 {
            return Err(LeibnizError::validation(format!(
                "rx antenna capacity '{}' antenna_count must be at least 1, got {}",
                self.rx_id, self.antenna_count
            )));
        }
        if self.antenna_count > MAX_ANTENNA_COUNT {
            return Err(LeibnizError::validation(format!(
                "rx antenna capacity '{}' antenna_count must be at most {MAX_ANTENNA_COUNT}, \
                 got {}",
                self.rx_id, self.antenna_count
            )));
        }
        for (value, field) in [(self.setup_s, "setup_s"), (self.teardown_s, "teardown_s")] {
            if !value.is_finite() || value < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "rx antenna capacity '{}' {field} must be finite and >= 0, got {value}",
                    self.rx_id
                )));
            }
        }
        Ok(())
    }

    /// Read the capacity off a ground terminal spec (the C8
    /// `antenna_count` / `setup_s` / `teardown_s` terminal fields —
    /// mirrors `StationCapacity::from_terminal`).
    ///
    /// Infallible: the terminal's builders already validated the
    /// capacity fields (`antenna_count >= 1`, finite non-negative
    /// gaps).
    pub fn from_terminal(terminal: &GroundTerminalSpec) -> Self {
        Self {
            rx_id: terminal.station().id.clone(),
            antenna_count: terminal.antenna_count(),
            setup_s: terminal.setup_s(),
            teardown_s: terminal.teardown_s(),
        }
    }
}

/// One scheduled Tx-to-Rx contact: the placed opportunity plus its
/// antenna assignment, busy interval, and scheduled volume (the C8
/// `ScheduledContact` generalized).
///
/// FROZEN N4 shape (owner: P3-txrx-scheduler).
#[derive(Debug, Clone, PartialEq)]
pub struct TxRxScheduledContact {
    /// Transmitting node id.
    pub tx_id: String,
    /// Receiving node id.
    pub rx_id: String,
    /// Zero-based antenna index at the receiving node (deterministic
    /// first-free assignment).
    pub antenna_index: usize,
    /// Scheduled contact start, absolute `et` seconds (possibly
    /// trimmed).
    pub start_et_s: f64,
    /// Scheduled contact end, absolute `et` seconds (possibly
    /// trimmed).
    pub end_et_s: f64,
    /// Antenna busy start, `start_et_s - setup_s`.
    pub busy_start_et_s: f64,
    /// Antenna busy end, `end_et_s + teardown_s`.
    pub busy_end_et_s: f64,
    /// Whether the contact was trimmed from its opportunity window.
    pub trimmed: bool,
    /// Mean achievable information rate over the opportunity, bit/s.
    pub mean_rate_bps: f64,
    /// Peak achievable information rate over the opportunity, bit/s.
    pub peak_rate_bps: f64,
    /// Scheduling priority of the placed opportunity.
    pub priority: f64,
    /// Scheduled volume, bits: `mean_rate_bps * (end - start)`.
    pub scheduled_volume_bits: f64,
    /// Provenance index of the PLACED opportunity, echoed verbatim
    /// (the N4 review-fix addendum): the caller attributes this
    /// contact to the exact source that submitted the opportunity —
    /// `(tx_id, rx_id)` alone aliases parallel same-endpoint sources.
    pub source_index: usize,
}

/// Why the greedy pass rejected a Tx-to-Rx opportunity (the C8
/// `RejectionReason` generalized: `SpacecraftBusy` becomes
/// [`TxRxRejectionReason::TxNodeBusy`]).
///
/// FROZEN N4 shape (owner: P3-txrx-scheduler).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxRxRejectionReason {
    /// Every antenna of the receiving node is busy over the
    /// opportunity's busy interval and trimming is disabled (or cannot
    /// free capacity).
    NoFreeAntenna,
    /// The receiving node had free capacity, but the TRANSMITTING node
    /// is already committed to another scheduled contact over the
    /// window (one transmit chain per Tx node — the v1 Tx-exclusivity
    /// rule).
    TxNodeBusy,
    /// Trimming to the free capacity would shorten the contact below
    /// the `min_contact_s` floor.
    TrimBelowFloor,
}

impl TxRxRejectionReason {
    /// Stable snake_case id of the reason (transport rows — the FROZEN
    /// spellings the P5 DTO mirrors).
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::NoFreeAntenna => "no_free_antenna",
            Self::TxNodeBusy => "tx_node_busy",
            Self::TrimBelowFloor => "trim_below_floor",
        }
    }
}

/// One rejected Tx-to-Rx opportunity with its rejection reason.
///
/// FROZEN N4 shape (owner: P3-txrx-scheduler).
#[derive(Debug, Clone, PartialEq)]
pub struct TxRxRejectedOpportunity {
    /// The opportunity that could not be placed.
    pub opportunity: TxRxOpportunity,
    /// Why the greedy pass rejected it.
    pub reason: TxRxRejectionReason,
}

/// The Tx-to-Rx scheduling result: placed contacts plus rejected
/// opportunities (no two contacts on one antenna overlap, and no two
/// contacts of one Tx NODE overlap — the frozen no-overlap invariants;
/// touching endpoints allowed).
///
/// FROZEN N4 shape (owner: P3-txrx-scheduler).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TxRxSchedule {
    /// Scheduled contacts, emitted in the frozen processing order.
    pub contacts: Vec<TxRxScheduledContact>,
    /// Rejected opportunities with reasons, same order.
    pub rejected: Vec<TxRxRejectedOpportunity>,
}

/// FROZEN strict-overlap rule (the C8 form verbatim): two busy
/// intervals `[s1, e1]` and `[s2, e2]` conflict iff `s1 < e2 && s2 < e1`.
/// Touching endpoints (one busy end exactly equal to the next busy
/// start) do NOT conflict.
///
/// `pub(crate)` so the C8 wrapper's regression tests assert against the
/// single-homed rule instead of a copy.
pub(crate) fn busy_conflict(a: (f64, f64), b: (f64, f64)) -> bool {
    a.0 < b.1 && b.0 < a.1
}

/// Insert `busy` into an occupancy list (one antenna's busy intervals
/// or one Tx node's contact intervals), keeping the list sorted by
/// start (intervals in one list never overlap, so starts are unique and
/// the plain `<` partition is deterministic).
fn insert_busy_sorted(occupancy: &mut Vec<(f64, f64)>, busy: (f64, f64)) {
    let position = occupancy.partition_point(|&(start, _)| start < busy.0);
    occupancy.insert(position, busy);
}

/// Greedy Tx-to-Rx priority scheduler (N4, strategy id
/// `"greedy-txrx-v1"`): the C8 greedy algorithm generalized to any
/// (Tx node x Rx antenna) — the module header restates the FROZEN
/// invariants; the C8 `GreedyPriorityScheduler` wraps this core
/// bit-identically.
///
/// FROZEN N4 shape (owner: P3-txrx-scheduler).
#[derive(Debug, Clone, PartialEq)]
pub struct GreedyTxRxScheduler {
    /// Trimming floor, seconds; `None` disables trimming (blocked
    /// opportunities are rejected whole).
    trim_min_contact_s: Option<f64>,
}

impl GreedyTxRxScheduler {
    /// Scheduler without trimming (blocked opportunities are rejected
    /// whole).
    pub fn new() -> Self {
        Self {
            trim_min_contact_s: None,
        }
    }

    /// Scheduler with trimming enabled: blocked opportunities may be
    /// shortened to the free capacity, but never below `min_contact_s`
    /// (finite, strictly positive — the C8 rule verbatim).
    pub fn with_trimming(min_contact_s: f64) -> LeibnizResult<Self> {
        if !min_contact_s.is_finite() || min_contact_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "txrx scheduler min_contact_s must be finite and > 0, got {min_contact_s}"
            )));
        }
        Ok(Self {
            trim_min_contact_s: Some(min_contact_s),
        })
    }

    /// The trimming floor, seconds; `None` means trimming is disabled.
    pub fn trim_min_contact_s(&self) -> Option<f64> {
        self.trim_min_contact_s
    }

    /// Stable strategy id (deterministic-replay provenance — the P4
    /// schedule report echoes it).
    pub fn strategy_id(&self) -> &'static str {
        "greedy-txrx-v1"
    }

    /// Schedule the opportunities against the receiving nodes' antenna
    /// capacities.
    ///
    /// The FROZEN greedy algorithm (the C8
    /// `GreedyPriorityScheduler::schedule` steps (a)-(f) verbatim,
    /// generalized; deterministic, no RNG anywhere):
    ///
    /// (a) Validation first, loud errors: every receiver validates via
    ///     [`RxAntennaCapacity::validate`]; receiver ids must be unique
    ///     (the error names the duplicate id); every opportunity
    ///     validates via [`TxRxOpportunity::validate`]; every
    ///     `opportunity.rx_id` must resolve against `receivers` (the
    ///     error names the missing id). An empty `opportunities` slice
    ///     is Ok (empty [`TxRxSchedule`]).
    ///
    /// (b) A copy of the opportunities is sorted with
    ///     [`TxRxOpportunity::total_order`] — the FROZEN processing
    ///     order (priority descending, start ascending, tx id, rx id,
    ///     end, mean rate, peak rate). Both `contacts` and `rejected`
    ///     are emitted in this order.
    ///
    /// (c) Each receiving node keeps `antenna_count` occupancy lists of
    ///     busy intervals. The candidate busy interval of an opportunity
    ///     is `B = [start_et_s - setup_s, end_et_s + teardown_s]`. Two
    ///     busy intervals `[s1, e1]` / `[s2, e2]` CONFLICT iff `s1 < e2`
    ///     AND `s2 < e1` — touching endpoints (a teardown end equal to
    ///     the next setup start) do NOT conflict. No preemption ever: a
    ///     placed contact is never displaced. TX-NODE EXCLUSIVITY (v1:
    ///     one transmit chain per Tx node): each Tx node additionally
    ///     keeps ONE occupancy list of its placed CONTACT intervals
    ///     `[start, end]` (no setup/teardown on the Tx side — those
    ///     model Rx antenna reconfiguration). A candidate conflicts
    ///     with the Tx node's occupancy under the SAME strict-overlap
    ///     rule (touching allowed), so one Tx node is never scheduled
    ///     to two receivers (or two antennas) at overlapping times.
    ///     FROZEN v1 resource model: a node's Tx chain and its Rx
    ///     antenna pool are SEPARATE resources — receiving on an ISL
    ///     antenna never blocks the node's own transmit chain (module
    ///     header).
    ///
    /// (d) Full fit: antenna indices are scanned `0..antenna_count`
    ///     ascending; when the opportunity's full window is free of the
    ///     Tx node's occupancy, the opportunity is assigned to the FIRST
    ///     antenna where `B` conflicts with nothing; `B` joins that
    ///     antenna's occupancy and `[start, end]` joins the Tx node's;
    ///     the emitted [`TxRxScheduledContact`] has `trimmed = false`
    ///     and the full opportunity window.
    ///
    /// (e) Trim (only when built via
    ///     [`GreedyTxRxScheduler::with_trimming`]; otherwise skip to
    ///     (f)): for each antenna ascending, the free gaps of that
    ///     antenna are the complement of its busy intervals sorted by
    ///     start, with `-inf` / `+inf` sentinels at the ends; each gap
    ///     `[g0, g1]` in increasing time bounds the contact to
    ///     `[max(start_et_s, g0 + setup_s), min(end_et_s, g1 - teardown_s)]`,
    ///     further intersected with the Tx node's free gaps (the
    ///     complement of its placed contact intervals, `-inf` / `+inf`
    ///     sentinels, increasing time) giving the candidate `[cs, ce]`;
    ///     the FIRST candidate (antenna ascending, then antenna gap
    ///     time ascending, then Tx-node gap time ascending) with
    ///     `ce - cs >= min_contact_s` is accepted and emitted with
    ///     `trimmed = true`, contact interval `[cs, ce]`, busy interval
    ///     `[cs - setup_s, ce + teardown_s]`, rates/priority copied
    ///     unchanged from the opportunity (documented approximation:
    ///     mean/peak are window-level statistics), and
    ///     `scheduled_volume_bits = mean_rate_bps * (ce - cs)`.
    ///
    /// (f) Reject: reason [`TxRxRejectionReason::TrimBelowFloor`] when
    ///     trimming found at least one strictly positive candidate but
    ///     none reached the floor; otherwise
    ///     [`TxRxRejectionReason::TxNodeBusy`] when the receiver had
    ///     free capacity (a conflict-free antenna without trimming, or
    ///     a strictly positive antenna-only trim candidate with
    ///     trimming) that the Tx node's own occupancy erased; otherwise
    ///     [`TxRxRejectionReason::NoFreeAntenna`].
    ///
    /// No float tricks: plain comparisons everywhere; determinism
    /// follows from the total-order sort and the fixed antenna/gap scan
    /// orders (the Tx-node occupancy map is only ever queried by the
    /// current opportunity's id — no map iteration anywhere).
    ///
    /// # Errors
    ///
    /// Loud `LeibnizError::validation` per rule (a) above.
    pub fn schedule(
        &self,
        opportunities: &[TxRxOpportunity],
        receivers: &[RxAntennaCapacity],
    ) -> LeibnizResult<TxRxSchedule> {
        // (a) Validation first, loud errors.
        let mut receiver_index: HashMap<&str, usize> = HashMap::with_capacity(receivers.len());
        for (index, receiver) in receivers.iter().enumerate() {
            receiver.validate()?;
            if receiver_index
                .insert(receiver.rx_id.as_str(), index)
                .is_some()
            {
                return Err(LeibnizError::validation(format!(
                    "duplicate receiver id '{}' in txrx scheduler receivers",
                    receiver.rx_id
                )));
            }
        }
        for opportunity in opportunities {
            opportunity.validate()?;
            if !receiver_index.contains_key(opportunity.rx_id.as_str()) {
                return Err(LeibnizError::validation(format!(
                    "txrx opportunity rx_id '{}' does not match any scheduler receiver",
                    opportunity.rx_id
                )));
            }
        }

        Ok(self.schedule_validated(opportunities, receivers))
    }

    /// Steps (b)-(f) of the FROZEN algorithm (see
    /// [`GreedyTxRxScheduler::schedule`]) after step (a) validation.
    ///
    /// `pub(crate)` seam for the BIT-IDENTICAL C8 wrapper
    /// (`GreedyPriorityScheduler`): the wrapper keeps the original C8
    /// validation surface (its own error messages, and NO
    /// `tx_id != rx_id` rule — C8 spacecraft and station ids live in
    /// separate namespaces, so a shared spelling is legal there) and
    /// enters the core below it. Preconditions (callers guarantee):
    /// every receiver satisfies [`RxAntennaCapacity::validate`] with
    /// unique `rx_id`s, and every opportunity satisfies the
    /// field-level C8 rules with a resolving `rx_id`.
    pub(crate) fn schedule_validated(
        &self,
        opportunities: &[TxRxOpportunity],
        receivers: &[RxAntennaCapacity],
    ) -> TxRxSchedule {
        let receiver_index: HashMap<&str, usize> = receivers
            .iter()
            .enumerate()
            .map(|(index, receiver)| (receiver.rx_id.as_str(), index))
            .collect();

        // (b) The FROZEN processing order.
        let mut ordered = opportunities.to_vec();
        ordered.sort_by(TxRxOpportunity::total_order);

        // (c) Per-receiver, per-antenna occupancy lists of busy
        //     intervals (kept sorted by busy start), plus one per-Tx-node
        //     occupancy list of placed CONTACT intervals (the v1
        //     Tx-exclusivity rule: one transmit chain per Tx node). The
        //     map is only ever queried by the current opportunity's id —
        //     never iterated — so determinism holds.
        let mut occupancy: Vec<Vec<Vec<(f64, f64)>>> = receivers
            .iter()
            .map(|receiver| vec![Vec::new(); receiver.antenna_count])
            .collect();
        let mut tx_occupancy: HashMap<String, Vec<(f64, f64)>> = HashMap::new();

        let mut contacts = Vec::new();
        let mut rejected = Vec::new();

        for opportunity in ordered {
            let receiver_slot = receiver_index[opportunity.rx_id.as_str()];
            let receiver = &receivers[receiver_slot];
            let antennas = &mut occupancy[receiver_slot];
            let busy = (
                opportunity.start_et_s - receiver.setup_s,
                opportunity.end_et_s + receiver.teardown_s,
            );
            let window = (opportunity.start_et_s, opportunity.end_et_s);
            let tx_busy: &[(f64, f64)] = tx_occupancy
                .get(opportunity.tx_id.as_str())
                .map_or(&[], Vec::as_slice);

            // (d) Full fit on the first conflict-free antenna
            //     (ascending), gated on the Tx node being free over the
            //     full window.
            let full_fit = antennas.iter().position(|antenna| {
                antenna
                    .iter()
                    .all(|&occupied| !busy_conflict(busy, occupied))
            });
            let tx_free = tx_busy
                .iter()
                .all(|&occupied| !busy_conflict(window, occupied));
            if tx_free && let Some(antenna_index) = full_fit {
                insert_busy_sorted(&mut antennas[antenna_index], busy);
                insert_busy_sorted(
                    tx_occupancy.entry(opportunity.tx_id.clone()).or_default(),
                    window,
                );
                contacts.push(TxRxScheduledContact {
                    tx_id: opportunity.tx_id.clone(),
                    rx_id: opportunity.rx_id.clone(),
                    antenna_index,
                    start_et_s: opportunity.start_et_s,
                    end_et_s: opportunity.end_et_s,
                    busy_start_et_s: busy.0,
                    busy_end_et_s: busy.1,
                    trimmed: false,
                    mean_rate_bps: opportunity.mean_rate_bps,
                    peak_rate_bps: opportunity.peak_rate_bps,
                    priority: opportunity.priority,
                    scheduled_volume_bits: opportunity.mean_rate_bps
                        * (opportunity.end_et_s - opportunity.start_et_s),
                    source_index: opportunity.source_index,
                });
                continue;
            }

            // (e) Trim to the first acceptable free gap (antenna
            //     ascending, then antenna gap time ascending, then
            //     Tx-node gap time ascending).
            let Some(floor) = self.trim_min_contact_s else {
                // (f) Trimming disabled: reject whole. TxNodeBusy when
                // an antenna was free but the Tx node was not.
                let reason = if full_fit.is_some() {
                    TxRxRejectionReason::TxNodeBusy
                } else {
                    TxRxRejectionReason::NoFreeAntenna
                };
                rejected.push(TxRxRejectedOpportunity {
                    opportunity,
                    reason,
                });
                continue;
            };

            let mut accepted: Option<(usize, f64, f64)> = None;
            let mut any_positive = false;
            let mut any_positive_rx_only = false;
            'antennas: for (antenna_index, antenna) in antennas.iter().enumerate() {
                // Free gaps: complement of the (sorted) busy intervals
                // with -inf / +inf sentinels at the ends.
                let mut free_start = f64::NEG_INFINITY;
                let mut gap_index = 0usize;
                while gap_index <= antenna.len() {
                    let free_end = if gap_index < antenna.len() {
                        antenna[gap_index].0
                    } else {
                        f64::INFINITY
                    };
                    // The antenna-only contact bound for this gap.
                    let a0 = opportunity.start_et_s.max(free_start + receiver.setup_s);
                    let a1 = opportunity.end_et_s.min(free_end - receiver.teardown_s);
                    if a1 - a0 > 0.0 {
                        any_positive_rx_only = true;
                    }
                    // Intersect with the Tx node's free gaps (the
                    // complement of its placed contact intervals, same
                    // sentinel construction, increasing time).
                    let mut tx_free_start = f64::NEG_INFINITY;
                    let mut tx_gap_index = 0usize;
                    while tx_gap_index <= tx_busy.len() {
                        let tx_free_end = if tx_gap_index < tx_busy.len() {
                            tx_busy[tx_gap_index].0
                        } else {
                            f64::INFINITY
                        };
                        let cs = a0.max(tx_free_start);
                        let ce = a1.min(tx_free_end);
                        let trimmed_duration = ce - cs;
                        if trimmed_duration >= floor {
                            accepted = Some((antenna_index, cs, ce));
                            break 'antennas;
                        }
                        if trimmed_duration > 0.0 {
                            any_positive = true;
                        }
                        if tx_gap_index < tx_busy.len() {
                            tx_free_start = tx_busy[tx_gap_index].1;
                        }
                        tx_gap_index += 1;
                    }
                    if gap_index < antenna.len() {
                        free_start = antenna[gap_index].1;
                    }
                    gap_index += 1;
                }
            }

            if let Some((antenna_index, cs, ce)) = accepted {
                let trimmed_busy = (cs - receiver.setup_s, ce + receiver.teardown_s);
                insert_busy_sorted(&mut antennas[antenna_index], trimmed_busy);
                insert_busy_sorted(
                    tx_occupancy.entry(opportunity.tx_id.clone()).or_default(),
                    (cs, ce),
                );
                contacts.push(TxRxScheduledContact {
                    tx_id: opportunity.tx_id.clone(),
                    rx_id: opportunity.rx_id.clone(),
                    antenna_index,
                    start_et_s: cs,
                    end_et_s: ce,
                    busy_start_et_s: trimmed_busy.0,
                    busy_end_et_s: trimmed_busy.1,
                    trimmed: true,
                    mean_rate_bps: opportunity.mean_rate_bps,
                    peak_rate_bps: opportunity.peak_rate_bps,
                    priority: opportunity.priority,
                    scheduled_volume_bits: opportunity.mean_rate_bps * (ce - cs),
                    source_index: opportunity.source_index,
                });
            } else {
                // (f) Trimming found nothing acceptable.
                let reason = if any_positive {
                    TxRxRejectionReason::TrimBelowFloor
                } else if any_positive_rx_only {
                    // Free receiver capacity existed; the Tx node's own
                    // occupancy erased every candidate.
                    TxRxRejectionReason::TxNodeBusy
                } else {
                    TxRxRejectionReason::NoFreeAntenna
                };
                rejected.push(TxRxRejectedOpportunity {
                    opportunity,
                    reason,
                });
            }
        }

        TxRxSchedule { contacts, rejected }
    }
}

impl Default for GreedyTxRxScheduler {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use std::cmp::Ordering;

    use super::*;
    use crate::{analysis::coverage::station::GroundStationSpec, math::rng::SeededRng};

    /// Master seed / substream name for the seeded property tests (the
    /// frozen substream idiom from `math/rng.rs`).
    const MASTER_SEED: u64 = 0x1444;
    const SUBSTREAM: &str = "comms.tests.scheduling.txrx";

    fn opportunity(
        tx_id: &str,
        rx_id: &str,
        start_et_s: f64,
        end_et_s: f64,
        rate_bps: f64,
        priority: f64,
    ) -> TxRxOpportunity {
        TxRxOpportunity {
            tx_id: tx_id.to_string(),
            rx_id: rx_id.to_string(),
            start_et_s,
            end_et_s,
            mean_rate_bps: rate_bps,
            peak_rate_bps: rate_bps,
            priority,
            source_index: 0,
        }
    }

    fn receiver(
        rx_id: &str,
        antenna_count: usize,
        setup_s: f64,
        teardown_s: f64,
    ) -> RxAntennaCapacity {
        RxAntennaCapacity {
            rx_id: rx_id.to_string(),
            antenna_count,
            setup_s,
            teardown_s,
        }
    }

    fn expect_opportunity_rejection(op: &TxRxOpportunity, needle: &str) {
        let err = op.validate().expect_err("expected a validation rejection");
        let msg = err.to_string();
        assert!(
            msg.contains(needle),
            "error message '{msg}' should contain '{needle}'"
        );
    }

    fn expect_schedule_rejection(
        scheduler: &GreedyTxRxScheduler,
        opportunities: &[TxRxOpportunity],
        receivers: &[RxAntennaCapacity],
        needle: &str,
    ) {
        let err = scheduler
            .schedule(opportunities, receivers)
            .expect_err("expected a validation rejection");
        let msg = err.to_string();
        assert!(
            msg.contains(needle),
            "error message '{msg}' should contain '{needle}'"
        );
    }

    #[test]
    fn valid_opportunity_accepted() {
        let op = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        op.validate().expect("baseline opportunity must validate");
        assert_eq!(op.duration_s().to_bits(), 600.0f64.to_bits());
    }

    #[test]
    fn opportunity_validation_rejects_bad_fields() {
        // Empty ids name the field.
        let mut op = opportunity("", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        expect_opportunity_rejection(&op, "tx_id");
        op = opportunity("sat-a", "", 1000.0, 1600.0, 8.0e6, 2.0);
        expect_opportunity_rejection(&op, "rx_id");

        // The N4 addition: a node never schedules a contact with itself.
        op = opportunity("node-x", "node-x", 1000.0, 1600.0, 8.0e6, 2.0);
        expect_opportunity_rejection(&op, "must differ");
        expect_opportunity_rejection(&op, "node-x");

        // Non-finite times name the field.
        op = opportunity("sat-a", "gs-1", f64::NAN, 1600.0, 8.0e6, 2.0);
        expect_opportunity_rejection(&op, "start_et_s");
        op = opportunity("sat-a", "gs-1", 1000.0, f64::INFINITY, 8.0e6, 2.0);
        expect_opportunity_rejection(&op, "end_et_s");

        // Inverted or empty window.
        op = opportunity("sat-a", "gs-1", 1600.0, 1000.0, 8.0e6, 2.0);
        expect_opportunity_rejection(&op, "strictly before");
        op = opportunity("sat-a", "gs-1", 1000.0, 1000.0, 8.0e6, 2.0);
        expect_opportunity_rejection(&op, "strictly before");

        // Bad rates.
        op = opportunity("sat-a", "gs-1", 1000.0, 1600.0, f64::NAN, 2.0);
        expect_opportunity_rejection(&op, "mean_rate_bps");
        op = opportunity("sat-a", "gs-1", 1000.0, 1600.0, -1.0, 2.0);
        expect_opportunity_rejection(&op, "mean_rate_bps");
        op = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        op.peak_rate_bps = f64::INFINITY;
        expect_opportunity_rejection(&op, "peak_rate_bps");
        op = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        op.peak_rate_bps = 4.0e6;
        expect_opportunity_rejection(&op, "peak_rate_bps must be at least mean_rate_bps");

        // Non-finite priority.
        op = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, f64::NAN);
        expect_opportunity_rejection(&op, "priority");

        // Zero rates and negative priority remain valid (C8 rule).
        op = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 0.0, -3.5);
        op.validate()
            .expect("zero rates and negative priority are valid");
    }

    #[test]
    fn total_order_generalizes_the_c8_chain() {
        // Priority DESCENDS first.
        let hi = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        let lo = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 1.0);
        assert_eq!(TxRxOpportunity::total_order(&hi, &lo), Ordering::Less);
        assert_eq!(TxRxOpportunity::total_order(&lo, &hi), Ordering::Greater);

        // Equal priority: earlier start sorts first, even against a
        // "better looking" id.
        let early = opportunity("sat-z", "gs-9", 1000.0, 1600.0, 8.0e6, 2.0);
        let late = opportunity("sat-0", "gs-0", 1200.0, 1600.0, 8.0e6, 2.0);
        assert_eq!(TxRxOpportunity::total_order(&early, &late), Ordering::Less);

        // Then tx id, then rx id ascending.
        let a = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        let b = opportunity("sat-b", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        assert_eq!(TxRxOpportunity::total_order(&a, &b), Ordering::Less);
        let r1 = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        let r2 = opportunity("sat-a", "gs-2", 1000.0, 1600.0, 8.0e6, 2.0);
        assert_eq!(TxRxOpportunity::total_order(&r1, &r2), Ordering::Less);

        // Deeper tie-breaks: end, then mean rate, then peak rate
        // ascending.
        let base = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        let longer = opportunity("sat-a", "gs-1", 1000.0, 1700.0, 8.0e6, 2.0);
        assert_eq!(TxRxOpportunity::total_order(&base, &longer), Ordering::Less);
        let mut faster_mean = base.clone();
        faster_mean.mean_rate_bps = 9.0e6;
        faster_mean.peak_rate_bps = 9.0e6;
        let mut slower_mean = base.clone();
        slower_mean.peak_rate_bps = 9.0e6;
        assert_eq!(
            TxRxOpportunity::total_order(&slower_mean, &faster_mean),
            Ordering::Less
        );
        let mut faster_peak = base.clone();
        faster_peak.peak_rate_bps = 2.0e7;
        assert_eq!(
            TxRxOpportunity::total_order(&base, &faster_peak),
            Ordering::Less
        );

        // Equal on ALL fields compares Equal (field-identical
        // guarantee), and antisymmetry holds on a hand triple.
        assert_eq!(
            TxRxOpportunity::total_order(&base, &base.clone()),
            Ordering::Equal
        );
        let x = opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0);
        let y = opportunity("sat-a", "gs-1", 900.0, 1500.0, 8.0e6, 1.0);
        let z = opportunity("sat-a", "gs-1", 1100.0, 1700.0, 8.0e6, 1.0);
        for (p, q) in [(&x, &y), (&y, &z), (&x, &z)] {
            assert_eq!(
                TxRxOpportunity::total_order(p, q),
                TxRxOpportunity::total_order(q, p).reverse()
            );
        }
        assert_eq!(TxRxOpportunity::total_order(&x, &y), Ordering::Less);
        assert_eq!(TxRxOpportunity::total_order(&y, &z), Ordering::Less);
        assert_eq!(TxRxOpportunity::total_order(&x, &z), Ordering::Less);
    }

    #[test]
    fn rx_capacity_validation_rejections() {
        receiver("gs", 2, 30.0, 45.0)
            .validate()
            .expect("valid capacity");

        let err = receiver("", 2, 30.0, 45.0)
            .validate()
            .expect_err("empty rx id");
        assert!(err.to_string().contains("rx_id"));

        let err = receiver("gs", 0, 30.0, 45.0)
            .validate()
            .expect_err("zero antenna_count");
        assert!(err.to_string().contains("antenna_count"));

        // Above the single-home resource cap: a huge user-controlled
        // antenna_count must be a loud validation error, never a
        // multi-terabyte occupancy allocation inside `schedule`.
        let err = receiver("gs", MAX_ANTENNA_COUNT + 1, 30.0, 45.0)
            .validate()
            .expect_err("over-cap antenna_count");
        let msg = err.to_string();
        assert!(msg.contains("antenna_count") && msg.contains("at most"));
        receiver("gs", 100_000_000_000_000, 0.0, 0.0)
            .validate()
            .expect_err("absurd antenna_count must be rejected");
        // The scheduler rejects it BEFORE building any occupancy.
        let err = GreedyTxRxScheduler::new()
            .schedule(&[], &[receiver("gs", 100_000_000_000_000, 0.0, 0.0)])
            .expect_err("schedule must reject an over-cap receiver");
        assert!(err.to_string().contains("antenna_count"));
        // The cap itself validates (boundary).
        receiver("gs", MAX_ANTENNA_COUNT, 30.0, 45.0)
            .validate()
            .expect("antenna_count at the cap");

        for (setup_s, teardown_s, field) in [
            (-1.0, 45.0, "setup_s"),
            (f64::INFINITY, 45.0, "setup_s"),
            (30.0, f64::NAN, "teardown_s"),
            (30.0, -0.5, "teardown_s"),
        ] {
            let err = receiver("gs", 2, setup_s, teardown_s)
                .validate()
                .expect_err("bad gap");
            assert!(err.to_string().contains(field));
        }
    }

    #[test]
    fn from_terminal_copies_capacity_fields() {
        let terminal = GroundTerminalSpec::new(GroundStationSpec::new("dss-14", 35.4, -116.9))
            .with_antenna_count(3)
            .expect("antenna count 3")
            .with_setup_teardown_s(30.0, 45.0)
            .expect("setup/teardown");
        let capacity = RxAntennaCapacity::from_terminal(&terminal);
        assert_eq!(capacity.rx_id, "dss-14");
        assert_eq!(capacity.antenna_count, 3);
        assert_eq!(capacity.setup_s.to_bits(), 30.0f64.to_bits());
        assert_eq!(capacity.teardown_s.to_bits(), 45.0f64.to_bits());
        capacity.validate().expect("terminal-derived capacity");
    }

    /// MILESTONE KEY TEST: the C8 known-optimum contention case run on
    /// an ISL receiver — two Tx spacecraft against ONE Rx spacecraft
    /// antenna (antenna_count 1): the higher-priority Tx places
    /// untrimmed, the lower-priority Tx is rejected `NoFreeAntenna`
    /// without trimming, trims to the exact remaining gap with a
    /// permissive floor, and rejects `TrimBelowFloor` with a strict
    /// one. Dyadic epochs, zero float tolerance.
    #[test]
    fn isl_antenna_contention_known_outcome() {
        let receivers = [receiver("relay-sat", 1, 60.0, 60.0)];
        // Processing order: sat-a first (priority 2.0 > 1.0).
        let opportunities = [
            opportunity("sat-b", "relay-sat", 1200.0, 1800.0, 4.0e6, 1.0),
            opportunity("sat-a", "relay-sat", 1000.0, 1600.0, 8.0e6, 2.0),
        ];

        // Without trimming: sat-a scheduled untrimmed, sat-b rejected.
        let schedule = GreedyTxRxScheduler::new()
            .schedule(&opportunities, &receivers)
            .expect("schedule without trimming");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.rejected.len(), 1);
        let placed = &schedule.contacts[0];
        assert_eq!(placed.tx_id, "sat-a");
        assert_eq!(placed.rx_id, "relay-sat");
        assert_eq!(placed.antenna_index, 0);
        assert!(!placed.trimmed);
        assert_eq!(placed.start_et_s.to_bits(), 1000.0f64.to_bits());
        assert_eq!(placed.end_et_s.to_bits(), 1600.0f64.to_bits());
        assert_eq!(placed.busy_start_et_s.to_bits(), 940.0f64.to_bits());
        assert_eq!(placed.busy_end_et_s.to_bits(), 1660.0f64.to_bits());
        assert_eq!(
            placed.scheduled_volume_bits.to_bits(),
            (8.0e6f64 * 600.0).to_bits()
        );
        let lost = &schedule.rejected[0];
        assert_eq!(lost.opportunity.tx_id, "sat-b");
        assert_eq!(lost.reason, TxRxRejectionReason::NoFreeAntenna);

        // With trimming floor 60 s: sat-b trims to exactly [1720, 1800]
        // (cs = 1660 + 60), busy [1660, 1860], volume 4e6 * 80.
        let scheduler = GreedyTxRxScheduler::with_trimming(60.0).expect("floor 60");
        let schedule = scheduler
            .schedule(&opportunities, &receivers)
            .expect("schedule with trimming floor 60");
        assert_eq!(schedule.contacts.len(), 2);
        assert_eq!(schedule.rejected.len(), 0);
        let trimmed = &schedule.contacts[1];
        assert_eq!(trimmed.tx_id, "sat-b");
        assert!(trimmed.trimmed);
        assert_eq!(trimmed.start_et_s.to_bits(), 1720.0f64.to_bits());
        assert_eq!(trimmed.end_et_s.to_bits(), 1800.0f64.to_bits());
        assert_eq!(trimmed.busy_start_et_s.to_bits(), 1660.0f64.to_bits());
        assert_eq!(trimmed.busy_end_et_s.to_bits(), 1860.0f64.to_bits());
        assert_eq!(
            trimmed.scheduled_volume_bits.to_bits(),
            (4.0e6f64 * 80.0).to_bits()
        );

        // With trimming floor 120 s: the 80 s candidate is positive but
        // below the floor — TrimBelowFloor.
        let scheduler = GreedyTxRxScheduler::with_trimming(120.0).expect("floor 120");
        let schedule = scheduler
            .schedule(&opportunities, &receivers)
            .expect("schedule with trimming floor 120");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].opportunity.tx_id, "sat-b");
        assert_eq!(
            schedule.rejected[0].reason,
            TxRxRejectionReason::TrimBelowFloor
        );
    }

    /// MILESTONE KEY TEST: Tx-node exclusivity across a ground downlink
    /// and an ISL from the SAME node (v1: one transmit chain per Tx
    /// node) — the node is never double-booked across a ground station
    /// and a peer spacecraft; trimming shortens around its own
    /// commitment; touching intervals are allowed; the v1 resource
    /// model keeps the node's Rx antenna pool independent of its Tx
    /// chain. Dyadic epochs, zero float tolerance.
    #[test]
    fn tx_node_never_double_booked_across_ground_and_isl() {
        let receivers = [
            receiver("gs-1", 1, 0.0, 0.0),
            receiver("sat-b", 1, 0.0, 0.0),
        ];
        let opportunities = [
            opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-a", "sat-b", 1200.0, 1800.0, 4.0e6, 1.0),
        ];

        // (a) Without trimming: sat-b has a free ISL antenna, but
        // sat-a's transmit chain is committed to gs-1 over the overlap.
        let schedule = GreedyTxRxScheduler::new()
            .schedule(&opportunities, &receivers)
            .expect("schedule without trimming");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.contacts[0].rx_id, "gs-1");
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].opportunity.rx_id, "sat-b");
        assert_eq!(schedule.rejected[0].reason, TxRxRejectionReason::TxNodeBusy);

        // (b) A permissive 100 s floor trims the ISL contact to AFTER
        // the ground commitment: exactly [1600, 1800] (touching).
        let scheduler = GreedyTxRxScheduler::with_trimming(100.0).expect("floor 100");
        let schedule = scheduler
            .schedule(&opportunities, &receivers)
            .expect("schedule with trimming");
        assert_eq!(schedule.rejected.len(), 0);
        assert_eq!(schedule.contacts.len(), 2);
        let second = &schedule.contacts[1];
        assert_eq!(second.rx_id, "sat-b");
        assert!(second.trimmed);
        assert_eq!(second.start_et_s.to_bits(), 1600.0f64.to_bits());
        assert_eq!(second.end_et_s.to_bits(), 1800.0f64.to_bits());
        assert_eq!(
            second.scheduled_volume_bits.to_bits(),
            (4.0e6f64 * 200.0).to_bits()
        );

        // (c) A strict 300 s floor: the 200 s candidate is positive but
        // below the floor — TrimBelowFloor.
        let strict = GreedyTxRxScheduler::with_trimming(300.0).expect("floor 300");
        let schedule = strict
            .schedule(&opportunities, &receivers)
            .expect("schedule with the strict floor");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(
            schedule.rejected[0].reason,
            TxRxRejectionReason::TrimBelowFloor
        );

        // (d) An ISL window fully inside the ground commitment has free
        // Rx capacity but NO positive Tx-free candidate: TxNodeBusy
        // even with trimming enabled.
        let covered = [
            opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-a", "sat-b", 1100.0, 1500.0, 4.0e6, 1.0),
        ];
        let schedule = scheduler
            .schedule(&covered, &receivers)
            .expect("schedule with a covered window");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].reason, TxRxRejectionReason::TxNodeBusy);

        // (e) TOUCHING contact intervals of one Tx node are allowed
        // (retarget at the shared instant).
        let touching = [
            opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-a", "sat-b", 1600.0, 1900.0, 4.0e6, 1.0),
        ];
        let schedule = GreedyTxRxScheduler::new()
            .schedule(&touching, &receivers)
            .expect("touching contacts of one Tx node");
        assert_eq!(schedule.contacts.len(), 2);
        assert_eq!(schedule.rejected.len(), 0);
    }

    /// MILESTONE KEY TEST (v1 resource model): a node's Tx chain and
    /// its Rx antenna pool are SEPARATE resources — sat-b RECEIVES an
    /// ISL contact on its own antenna while its Tx chain simultaneously
    /// transmits a downlink to ground. Both place; the same overlap on
    /// the TX side (sat-a both transmitting twice) is refused.
    #[test]
    fn rx_pool_independent_of_own_tx_chain() {
        let receivers = [
            receiver("gs-1", 1, 0.0, 0.0),
            receiver("sat-b", 1, 0.0, 0.0),
        ];
        // sat-b transmits to ground over [1000, 1600] while RECEIVING
        // from sat-a over the fully-overlapping [1100, 1500].
        let opportunities = [
            opportunity("sat-b", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-a", "sat-b", 1100.0, 1500.0, 4.0e6, 1.0),
        ];
        let schedule = GreedyTxRxScheduler::new()
            .schedule(&opportunities, &receivers)
            .expect("rx-while-tx must schedule");
        assert_eq!(schedule.rejected.len(), 0);
        assert_eq!(schedule.contacts.len(), 2);
        assert_eq!(schedule.contacts[0].tx_id, "sat-b");
        assert_eq!(schedule.contacts[0].rx_id, "gs-1");
        assert_eq!(schedule.contacts[1].tx_id, "sat-a");
        assert_eq!(schedule.contacts[1].rx_id, "sat-b");

        // Control: the SAME overlap on the Tx side is refused (sat-b
        // cannot transmit to ground and to sat-c at once).
        let receivers = [
            receiver("gs-1", 1, 0.0, 0.0),
            receiver("sat-c", 1, 0.0, 0.0),
        ];
        let double_tx = [
            opportunity("sat-b", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-b", "sat-c", 1100.0, 1500.0, 4.0e6, 1.0),
        ];
        let schedule = GreedyTxRxScheduler::new()
            .schedule(&double_tx, &receivers)
            .expect("double-tx case must schedule");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].reason, TxRxRejectionReason::TxNodeBusy);
    }

    /// Ground stations can TRANSMIT too (uplink contention): two ground
    /// stations competing for one spacecraft Rx antenna behave exactly
    /// like the downlink case with the roles swapped.
    #[test]
    fn uplink_contention_over_one_spacecraft_antenna() {
        let receivers = [receiver("sat-a", 1, 0.0, 0.0)];
        let opportunities = [
            opportunity("gs-1", "sat-a", 1000.0, 1600.0, 2.0e6, 2.0),
            opportunity("gs-2", "sat-a", 1200.0, 1800.0, 2.0e6, 1.0),
        ];
        let schedule = GreedyTxRxScheduler::new()
            .schedule(&opportunities, &receivers)
            .expect("uplink contention must schedule");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.contacts[0].tx_id, "gs-1");
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].opportunity.tx_id, "gs-2");
        assert_eq!(
            schedule.rejected[0].reason,
            TxRxRejectionReason::NoFreeAntenna
        );
    }

    #[test]
    fn schedule_rejects_duplicate_and_unknown_receiver_ids() {
        let scheduler = GreedyTxRxScheduler::new();

        // Duplicate receiver ids: names the duplicate.
        let duplicated = [
            receiver("rx-dup", 1, 0.0, 0.0),
            receiver("rx-dup", 2, 0.0, 0.0),
        ];
        expect_schedule_rejection(&scheduler, &[], &duplicated, "rx-dup");
        expect_schedule_rejection(&scheduler, &[], &duplicated, "duplicate receiver id");

        // Unknown opportunity rx id: names the missing id.
        let receivers = [receiver("rx-known", 1, 0.0, 0.0)];
        let orphan = [opportunity("sat-a", "rx-missing", 0.0, 100.0, 1.0e6, 1.0)];
        expect_schedule_rejection(&scheduler, &orphan, &receivers, "rx-missing");

        // Invalid receiver and invalid opportunity propagate loudly.
        let bad_receiver = [receiver("rx", 0, 0.0, 0.0)];
        expect_schedule_rejection(&scheduler, &[], &bad_receiver, "antenna_count");
        let bad_opportunity = [opportunity("sat-a", "rx-known", 100.0, 100.0, 1.0e6, 1.0)];
        expect_schedule_rejection(&scheduler, &bad_opportunity, &receivers, "strictly before");
        let self_contact = [opportunity("rx-known", "rx-known", 0.0, 100.0, 1.0e6, 1.0)];
        expect_schedule_rejection(&scheduler, &self_contact, &receivers, "must differ");
    }

    #[test]
    fn empty_opportunities_ok() {
        let scheduler = GreedyTxRxScheduler::new();
        let receivers = [receiver("gs", 2, 30.0, 30.0)];
        let schedule = scheduler
            .schedule(&[], &receivers)
            .expect("empty opportunities must be Ok");
        assert!(schedule.contacts.is_empty());
        assert!(schedule.rejected.is_empty());

        // No receivers either: still an empty Ok schedule.
        let schedule = scheduler
            .schedule(&[], &[])
            .expect("empty opportunities and receivers must be Ok");
        assert_eq!(schedule, TxRxSchedule::default());
    }

    #[test]
    fn touching_busy_intervals_allowed() {
        // One antenna, setup/teardown 60 s. Contact A busy [940, 1660];
        // contact B window [1720, 2000] gives busy [1660, 2060] — the
        // busy end of A EQUALS the busy start of B, which must NOT
        // conflict (frozen strict-overlap rule).
        let receivers = [receiver("relay-sat", 1, 60.0, 60.0)];
        let opportunities = [
            opportunity("sat-a", "relay-sat", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-b", "relay-sat", 1720.0, 2000.0, 4.0e6, 1.0),
        ];
        let schedule = GreedyTxRxScheduler::new()
            .schedule(&opportunities, &receivers)
            .expect("touching busy intervals must both schedule");
        assert_eq!(schedule.rejected.len(), 0);
        assert_eq!(schedule.contacts.len(), 2);
        assert_eq!(
            schedule.contacts[0].busy_end_et_s.to_bits(),
            1660.0f64.to_bits()
        );
        assert_eq!(
            schedule.contacts[1].busy_start_et_s.to_bits(),
            1660.0f64.to_bits()
        );
        assert!(!busy_conflict((940.0, 1660.0), (1660.0, 2060.0)));
    }

    #[test]
    fn with_trimming_validation_and_accessors() {
        for bad_floor in [0.0, -5.0, f64::NAN, f64::INFINITY] {
            let err =
                GreedyTxRxScheduler::with_trimming(bad_floor).expect_err("invalid trimming floor");
            assert!(
                err.to_string().contains("min_contact_s"),
                "message should name min_contact_s for floor {bad_floor}"
            );
        }
        let scheduler = GreedyTxRxScheduler::with_trimming(60.0).expect("valid floor");
        assert_eq!(scheduler.trim_min_contact_s(), Some(60.0));
        assert_eq!(GreedyTxRxScheduler::new().trim_min_contact_s(), None);
        assert_eq!(GreedyTxRxScheduler::default().trim_min_contact_s(), None);
        assert_eq!(scheduler.strategy_id(), "greedy-txrx-v1");
    }

    #[test]
    fn rejection_reason_stable_ids() {
        // The FROZEN snake_case spellings the P5 DTO mirrors.
        assert_eq!(
            TxRxRejectionReason::NoFreeAntenna.as_str(),
            "no_free_antenna"
        );
        assert_eq!(TxRxRejectionReason::TxNodeBusy.as_str(), "tx_node_busy");
        assert_eq!(
            TxRxRejectionReason::TrimBelowFloor.as_str(),
            "trim_below_floor"
        );
    }

    /// Draw a dyadic value (multiple of 1/8) in [lo, hi): sums and
    /// differences of dyadic multiples at these magnitudes are EXACT in
    /// f64, so the frozen interval arithmetic incurs no rounding and
    /// the invariants below hold bit-exactly.
    fn dyadic(rng: &mut SeededRng, lo: f64, hi: f64) -> f64 {
        let steps = ((hi - lo) * 8.0) as u64;
        lo + (rng.next_u64() % steps) as f64 / 8.0
    }

    struct RandomCase {
        receivers: Vec<RxAntennaCapacity>,
        opportunities: Vec<TxRxOpportunity>,
    }

    /// Random MIXED contention case: ground-station receivers AND
    /// spacecraft ISL receivers; transmitting nodes are spacecraft plus
    /// (for spacecraft receivers) other spacecraft — self-contacts are
    /// filtered by re-rolling the Tx node.
    fn random_case(rng: &mut SeededRng) -> RandomCase {
        let ground_count = 1 + (rng.next_u64() % 2) as usize;
        let isl_count = 1 + (rng.next_u64() % 2) as usize;
        let mut receivers: Vec<RxAntennaCapacity> = (0..ground_count)
            .map(|index| RxAntennaCapacity {
                rx_id: format!("gs-{index}"),
                antenna_count: 1 + (rng.next_u64() % 3) as usize,
                setup_s: dyadic(rng, 0.0, 120.0),
                teardown_s: dyadic(rng, 0.0, 120.0),
            })
            .collect();
        receivers.extend((0..isl_count).map(|index| RxAntennaCapacity {
            rx_id: format!("sat-{index}"),
            antenna_count: 1 + (rng.next_u64() % 2) as usize,
            setup_s: dyadic(rng, 0.0, 30.0),
            teardown_s: dyadic(rng, 0.0, 30.0),
        }));
        let receiver_count = receivers.len();
        let opportunity_count = (rng.next_u64() % 41) as usize;
        let opportunities: Vec<TxRxOpportunity> = (0..opportunity_count)
            .map(|_| {
                let rx_slot = rng.next_u64() as usize % receiver_count;
                let rx_id = receivers[rx_slot].rx_id.clone();
                // Re-roll the Tx node until it differs from the
                // receiver (sat-N receivers are also potential Tx ids).
                let tx_id = loop {
                    let candidate = format!("sat-{}", rng.next_u64() % 7);
                    if candidate != rx_id {
                        break candidate;
                    }
                };
                let start_et_s = dyadic(rng, 0.0, 5000.0);
                let duration_s = dyadic(rng, 1.0, 900.0);
                let mean_rate_bps = rng.uniform_range(0.0, 1.0e7);
                let peak_rate_bps = mean_rate_bps * rng.uniform_range(1.0, 2.0);
                TxRxOpportunity {
                    tx_id,
                    rx_id,
                    start_et_s,
                    end_et_s: start_et_s + duration_s,
                    mean_rate_bps,
                    peak_rate_bps,
                    priority: rng.uniform_range(-5.0, 5.0),
                    source_index: 0,
                }
            })
            .collect();
        RandomCase {
            receivers,
            opportunities,
        }
    }

    /// Assert every frozen schedule invariant on a property-test case.
    fn assert_schedule_invariants(
        schedule: &TxRxSchedule,
        opportunities: &[TxRxOpportunity],
        receivers: &[RxAntennaCapacity],
        floor: Option<f64>,
    ) {
        // Every input opportunity appears exactly once across contacts
        // plus rejected.
        assert_eq!(
            schedule.contacts.len() + schedule.rejected.len(),
            opportunities.len(),
            "each opportunity must land in exactly one output list"
        );
        let mut used = vec![false; opportunities.len()];
        for rejection in &schedule.rejected {
            let index = opportunities
                .iter()
                .enumerate()
                .position(|(k, candidate)| !used[k] && candidate == &rejection.opportunity)
                .expect("rejected opportunity must match an unused input");
            used[index] = true;
        }
        for contact in &schedule.contacts {
            let index = opportunities
                .iter()
                .enumerate()
                .position(|(k, candidate)| {
                    !used[k]
                        && candidate.tx_id == contact.tx_id
                        && candidate.rx_id == contact.rx_id
                        && candidate.mean_rate_bps.to_bits() == contact.mean_rate_bps.to_bits()
                        && candidate.peak_rate_bps.to_bits() == contact.peak_rate_bps.to_bits()
                        && candidate.priority.to_bits() == contact.priority.to_bits()
                        && if contact.trimmed {
                            // Contact interval contained in the window.
                            candidate.start_et_s <= contact.start_et_s
                                && contact.end_et_s <= candidate.end_et_s
                        } else {
                            // Untrimmed reproduces the window bit-exactly.
                            candidate.start_et_s.to_bits() == contact.start_et_s.to_bits()
                                && candidate.end_et_s.to_bits() == contact.end_et_s.to_bits()
                        }
                })
                .expect("scheduled contact must match an unused input opportunity");
            used[index] = true;
        }
        assert!(used.iter().all(|&flag| flag));

        for contact in &schedule.contacts {
            let capacity = receivers
                .iter()
                .find(|candidate| candidate.rx_id == contact.rx_id)
                .expect("contact receiver must exist");
            assert!(contact.antenna_index < capacity.antenna_count);
            // Busy interval fields equal contact interval +- setup /
            // teardown bit-exactly.
            assert_eq!(
                contact.busy_start_et_s.to_bits(),
                (contact.start_et_s - capacity.setup_s).to_bits()
            );
            assert_eq!(
                contact.busy_end_et_s.to_bits(),
                (contact.end_et_s + capacity.teardown_s).to_bits()
            );
            // Scheduled volume equals mean_rate * duration bit-exactly.
            assert_eq!(
                contact.scheduled_volume_bits.to_bits(),
                (contact.mean_rate_bps * (contact.end_et_s - contact.start_et_s)).to_bits()
            );
            // Trimmed contacts have duration at least the floor.
            if contact.trimmed {
                let floor = floor.expect("trimmed contact requires a trimming floor");
                assert!(contact.end_et_s - contact.start_et_s >= floor);
            }
        }

        // Per receiver-antenna: assigned busy intervals are pairwise
        // non-conflicting; per Tx NODE: contact intervals are pairwise
        // non-conflicting across ALL receivers and antennas (the frozen
        // strict-overlap rule; touching allowed).
        for (index_a, contact_a) in schedule.contacts.iter().enumerate() {
            for contact_b in schedule.contacts.iter().skip(index_a + 1) {
                if contact_a.rx_id == contact_b.rx_id
                    && contact_a.antenna_index == contact_b.antenna_index
                {
                    assert!(
                        !busy_conflict(
                            (contact_a.busy_start_et_s, contact_a.busy_end_et_s),
                            (contact_b.busy_start_et_s, contact_b.busy_end_et_s),
                        ),
                        "busy intervals on one antenna must not conflict: \
                         [{}, {}] vs [{}, {}]",
                        contact_a.busy_start_et_s,
                        contact_a.busy_end_et_s,
                        contact_b.busy_start_et_s,
                        contact_b.busy_end_et_s,
                    );
                }
                if contact_a.tx_id == contact_b.tx_id {
                    assert!(
                        !busy_conflict(
                            (contact_a.start_et_s, contact_a.end_et_s),
                            (contact_b.start_et_s, contact_b.end_et_s),
                        ),
                        "contact intervals of one Tx node must not conflict: \
                         '{}' [{}, {}] vs [{}, {}]",
                        contact_a.tx_id,
                        contact_a.start_et_s,
                        contact_a.end_et_s,
                        contact_b.start_et_s,
                        contact_b.end_et_s,
                    );
                }
            }
        }
    }

    /// MILESTONE KEY TEST: seeded property test — per-antenna no-overlap
    /// plus the full frozen invariant set over randomized MIXED
    /// (ground + ISL receiver) contention cases, both with and without
    /// trimming.
    #[test]
    fn no_overlap_per_antenna_and_per_tx_node_property() {
        let mut rng = SeededRng::substream(MASTER_SEED, SUBSTREAM);
        for case_index in 0..120 {
            let case = random_case(&mut rng);
            let scheduler = if case_index % 2 == 0 {
                GreedyTxRxScheduler::new()
            } else {
                GreedyTxRxScheduler::with_trimming(30.0).expect("floor 30")
            };
            let schedule = scheduler
                .schedule(&case.opportunities, &case.receivers)
                .expect("property case must schedule");
            assert_schedule_invariants(
                &schedule,
                &case.opportunities,
                &case.receivers,
                scheduler.trim_min_contact_s(),
            );
        }
    }

    fn assert_schedules_bit_identical(a: &TxRxSchedule, b: &TxRxSchedule) {
        assert_eq!(a, b, "schedules must be PartialEq-equal");
        for (contact_a, contact_b) in a.contacts.iter().zip(&b.contacts) {
            for (x, y) in [
                (contact_a.start_et_s, contact_b.start_et_s),
                (contact_a.end_et_s, contact_b.end_et_s),
                (contact_a.busy_start_et_s, contact_b.busy_start_et_s),
                (contact_a.busy_end_et_s, contact_b.busy_end_et_s),
                (contact_a.mean_rate_bps, contact_b.mean_rate_bps),
                (contact_a.peak_rate_bps, contact_b.peak_rate_bps),
                (contact_a.priority, contact_b.priority),
                (
                    contact_a.scheduled_volume_bits,
                    contact_b.scheduled_volume_bits,
                ),
            ] {
                assert_eq!(x.to_bits(), y.to_bits());
            }
        }
        for (rejected_a, rejected_b) in a.rejected.iter().zip(&b.rejected) {
            assert_eq!(rejected_a.reason, rejected_b.reason);
            for (x, y) in [
                (
                    rejected_a.opportunity.start_et_s,
                    rejected_b.opportunity.start_et_s,
                ),
                (
                    rejected_a.opportunity.end_et_s,
                    rejected_b.opportunity.end_et_s,
                ),
                (
                    rejected_a.opportunity.mean_rate_bps,
                    rejected_b.opportunity.mean_rate_bps,
                ),
                (
                    rejected_a.opportunity.peak_rate_bps,
                    rejected_b.opportunity.peak_rate_bps,
                ),
                (
                    rejected_a.opportunity.priority,
                    rejected_b.opportunity.priority,
                ),
            ] {
                assert_eq!(x.to_bits(), y.to_bits());
            }
        }
    }

    /// Seeded Fisher-Yates shuffle (deterministic via the substream).
    fn shuffle(rng: &mut SeededRng, items: &mut [TxRxOpportunity]) {
        for index in (1..items.len()).rev() {
            let other = (rng.next_u64() % (index as u64 + 1)) as usize;
            items.swap(index, other);
        }
    }

    /// MILESTONE KEY TEST: (i) two identical `schedule()` calls produce
    /// PartialEq-equal schedules with to_bits-identical f64 fields, and
    /// (ii) every seeded shuffle of the opportunity slice yields the
    /// identical schedule (the total-order sort restores the frozen
    /// processing order).
    #[test]
    fn deterministic_and_permutation_stable() {
        let mut rng = SeededRng::substream(MASTER_SEED, SUBSTREAM);
        for case_index in 0..20 {
            let case = random_case(&mut rng);
            let scheduler = if case_index % 2 == 0 {
                GreedyTxRxScheduler::new()
            } else {
                GreedyTxRxScheduler::with_trimming(30.0).expect("floor 30")
            };
            let baseline = scheduler
                .schedule(&case.opportunities, &case.receivers)
                .expect("baseline schedule");

            // (i) Bit-identical replay.
            let replay = scheduler
                .schedule(&case.opportunities, &case.receivers)
                .expect("replay schedule");
            assert_schedules_bit_identical(&baseline, &replay);

            // (ii) Permutation stability across seeded shuffles.
            let mut shuffled = case.opportunities.clone();
            for _ in 0..10 {
                shuffle(&mut rng, &mut shuffled);
                let permuted = scheduler
                    .schedule(&shuffled, &case.receivers)
                    .expect("permuted schedule");
                assert_schedules_bit_identical(&baseline, &permuted);
            }
        }
    }
}
