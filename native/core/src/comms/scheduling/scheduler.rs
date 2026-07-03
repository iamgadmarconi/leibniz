//! `ContactScheduler` (C8): deterministic greedy priority scheduling of
//! contact opportunities against per-station antenna capacity.
//!
//! FROZEN conventions: the total processing order is the
//! [`ContactOpportunity::total_order`] comparator chain (priority
//! descending, start ascending, spacecraft id, station id, ...);
//! per-station capacity is `antenna_count` simultaneous contacts with
//! setup/teardown busy gaps and TOUCHING busy endpoints allowed;
//! per-SPACECRAFT exclusivity (v1: one transmit chain per spacecraft) —
//! the placed contact intervals of one spacecraft never overlap, across
//! stations and antennas alike (touching allowed, no spacecraft-side
//! setup/teardown gaps); no preemption; optional trimming with a
//! `min_contact_s` floor; time is TDB `et` seconds; rates are bit/s;
//! fully deterministic — no RNG.

use std::collections::HashMap;

use super::opportunity::ContactOpportunity;
use crate::{
    comms::network::terminal::{GroundTerminalSpec, MAX_ANTENNA_COUNT},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Per-station scheduling capacity: how many simultaneous contacts the
/// station supports and the setup/teardown busy gaps around each.
#[derive(Debug, Clone, PartialEq)]
pub struct StationCapacity {
    /// Ground station id (matches `ContactOpportunity::station_id`).
    pub station_id: String,
    /// Number of independently steerable antennas (simultaneous-contact
    /// capacity); at least 1 and at most [`MAX_ANTENNA_COUNT`] (the
    /// scheduler allocates and scans one occupancy list per antenna).
    pub antenna_count: usize,
    /// Pre-contact setup gap, seconds (antenna busy from
    /// `start - setup_s`).
    pub setup_s: f64,
    /// Post-contact teardown gap, seconds (antenna busy until
    /// `end + teardown_s`).
    pub teardown_s: f64,
}

impl StationCapacity {
    /// Validate the capacity: non-empty station id, `antenna_count`
    /// between 1 and [`MAX_ANTENNA_COUNT`] (the single-home resource cap
    /// from `network/terminal.rs`), finite non-negative setup/teardown
    /// gaps.
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.station_id.is_empty() {
            return Err(LeibnizError::validation(
                "station capacity station_id must be non-empty".to_string(),
            ));
        }
        if self.antenna_count < 1 {
            return Err(LeibnizError::validation(format!(
                "station capacity '{}' antenna_count must be at least 1, got {}",
                self.station_id, self.antenna_count
            )));
        }
        if self.antenna_count > MAX_ANTENNA_COUNT {
            return Err(LeibnizError::validation(format!(
                "station capacity '{}' antenna_count must be at most {MAX_ANTENNA_COUNT}, got {}",
                self.station_id, self.antenna_count
            )));
        }
        for (value, field) in [(self.setup_s, "setup_s"), (self.teardown_s, "teardown_s")] {
            if !value.is_finite() || value < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "station capacity '{}' {field} must be finite and >= 0, got {value}",
                    self.station_id
                )));
            }
        }
        Ok(())
    }

    /// Read the capacity off a ground terminal spec (the C8
    /// `antenna_count` / `setup_s` / `teardown_s` terminal fields).
    ///
    /// Infallible: the terminal's builders already validated the
    /// capacity fields (`antenna_count >= 1`, finite non-negative gaps).
    pub fn from_terminal(terminal: &GroundTerminalSpec) -> Self {
        Self {
            station_id: terminal.station().id.clone(),
            antenna_count: terminal.antenna_count(),
            setup_s: terminal.setup_s(),
            teardown_s: terminal.teardown_s(),
        }
    }
}

/// Why the greedy pass rejected an opportunity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RejectionReason {
    /// Every antenna of the station is busy over the opportunity's busy
    /// interval and trimming is disabled (or cannot free capacity).
    NoFreeAntenna,
    /// The station had a free antenna (or free trimmed capacity), but
    /// the SPACECRAFT is already committed to another scheduled contact
    /// over the opportunity's window (one transmit chain per spacecraft
    /// — the v1 spacecraft-exclusivity rule).
    SpacecraftBusy,
    /// Trimming to the free capacity would shorten the contact below the
    /// `min_contact_s` floor.
    TrimBelowFloor,
}

impl RejectionReason {
    /// Stable snake_case id of the reason (transport rows).
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::NoFreeAntenna => "no_free_antenna",
            Self::SpacecraftBusy => "spacecraft_busy",
            Self::TrimBelowFloor => "trim_below_floor",
        }
    }
}

/// One scheduled contact: the placed opportunity plus its antenna
/// assignment, busy interval, and scheduled volume.
#[derive(Debug, Clone, PartialEq)]
pub struct ScheduledContact {
    /// Spacecraft id.
    pub spacecraft_id: String,
    /// Ground station id.
    pub station_id: String,
    /// Zero-based antenna index at the station (deterministic
    /// first-free assignment).
    pub antenna_index: usize,
    /// Scheduled contact start, absolute `et` seconds (possibly trimmed).
    pub start_et_s: f64,
    /// Scheduled contact end, absolute `et` seconds (possibly trimmed).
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
}

/// One rejected opportunity with its rejection reason.
#[derive(Debug, Clone, PartialEq)]
pub struct RejectedOpportunity {
    /// The opportunity that could not be placed.
    pub opportunity: ContactOpportunity,
    /// Why the greedy pass rejected it.
    pub reason: RejectionReason,
}

/// The scheduling result: placed contacts plus rejected opportunities.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Schedule {
    /// Scheduled contacts (no two on one antenna overlap, and no two of
    /// one SPACECRAFT overlap — the frozen no-overlap invariants;
    /// touching endpoints allowed).
    pub contacts: Vec<ScheduledContact>,
    /// Rejected opportunities with reasons.
    pub rejected: Vec<RejectedOpportunity>,
}

/// A deterministic contact-scheduling strategy.
///
/// Strategy seam: [`GreedyPriorityScheduler`] is v1; a MILP/CP optimizer
/// is the documented v2 behind this same trait.
pub trait ContactScheduler: Send + Sync {
    /// Stable strategy id (deterministic-replay provenance).
    fn strategy_id(&self) -> &'static str;

    /// Schedule the opportunities against the station capacities.
    fn schedule(
        &self,
        opportunities: &[ContactOpportunity],
        stations: &[StationCapacity],
    ) -> LeibnizResult<Schedule>;
}

/// Greedy priority scheduler v1 (FROZEN): process opportunities in the
/// [`ContactOpportunity::total_order`] total order, placing each on the
/// first free antenna of its station provided its spacecraft is not
/// already committed elsewhere over the window (one transmit chain per
/// spacecraft); no preemption; optional trimming with a `min_contact_s`
/// floor.
#[derive(Debug, Clone, PartialEq)]
pub struct GreedyPriorityScheduler {
    /// Trimming floor, seconds; `None` disables trimming (blocked
    /// opportunities are rejected whole).
    trim_min_contact_s: Option<f64>,
}

impl GreedyPriorityScheduler {
    /// Scheduler without trimming (blocked opportunities are rejected
    /// whole).
    pub fn new() -> Self {
        Self {
            trim_min_contact_s: None,
        }
    }

    /// Scheduler with trimming enabled: blocked opportunities may be
    /// shortened to the free capacity, but never below `min_contact_s`
    /// (finite, strictly positive).
    pub fn with_trimming(min_contact_s: f64) -> LeibnizResult<Self> {
        if !min_contact_s.is_finite() || min_contact_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "scheduler min_contact_s must be finite and > 0, got {min_contact_s}"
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
}

impl Default for GreedyPriorityScheduler {
    fn default() -> Self {
        Self::new()
    }
}

/// FROZEN strict-overlap rule: two busy intervals `[s1, e1]` and
/// `[s2, e2]` conflict iff `s1 < e2 && s2 < e1`. Touching endpoints
/// (one busy end exactly equal to the next busy start) do NOT conflict.
fn busy_conflict(a: (f64, f64), b: (f64, f64)) -> bool {
    a.0 < b.1 && b.0 < a.1
}

/// Insert `busy` into an occupancy list (one antenna's busy intervals
/// or one spacecraft's contact intervals), keeping the list sorted by
/// start (intervals in one list never overlap, so starts are unique and
/// the plain `<` partition is deterministic).
fn insert_busy_sorted(occupancy: &mut Vec<(f64, f64)>, busy: (f64, f64)) {
    let position = occupancy.partition_point(|&(start, _)| start < busy.0);
    occupancy.insert(position, busy);
}

impl ContactScheduler for GreedyPriorityScheduler {
    fn strategy_id(&self) -> &'static str {
        "greedy-priority-v1"
    }

    /// The FROZEN greedy algorithm (deterministic, no RNG anywhere):
    ///
    /// (a) Validation first, loud errors: every station validates via
    ///     [`StationCapacity::validate`]; station ids must be unique (the
    ///     error names the duplicate id); every opportunity validates via
    ///     [`ContactOpportunity::validate`]; every
    ///     `opportunity.station_id` must resolve against `stations` (the
    ///     error names the missing id). An empty `opportunities` slice is
    ///     Ok (empty [`Schedule`]).
    ///
    /// (b) A copy of the opportunities is sorted with
    ///     [`ContactOpportunity::total_order`] — the FROZEN processing
    ///     order (priority descending, start ascending, spacecraft id,
    ///     station id, end, mean rate, peak rate). Both `contacts` and
    ///     `rejected` are emitted in this order.
    ///
    /// (c) Each station keeps `antenna_count` occupancy lists of busy
    ///     intervals. The candidate busy interval of an opportunity is
    ///     `B = [start_et_s - setup_s, end_et_s + teardown_s]`. Two busy
    ///     intervals `[s1, e1]` / `[s2, e2]` CONFLICT iff `s1 < e2` AND
    ///     `s2 < e1` — touching endpoints (a teardown end equal to the
    ///     next setup start) do NOT conflict. No preemption ever: a
    ///     placed contact is never displaced. SPACECRAFT EXCLUSIVITY
    ///     (v1: one transmit chain per spacecraft): each spacecraft
    ///     additionally keeps ONE occupancy list of its placed CONTACT
    ///     intervals `[start, end]` (no setup/teardown on the
    ///     spacecraft side — those model ground antenna
    ///     reconfiguration). A candidate conflicts with the
    ///     spacecraft's occupancy under the SAME strict-overlap rule
    ///     (touching allowed), so one spacecraft is never scheduled to
    ///     two stations (or two antennas) at overlapping times.
    ///
    /// (d) Full fit: antenna indices are scanned `0..antenna_count`
    ///     ascending; when the opportunity's full window is free of the
    ///     spacecraft's occupancy, the opportunity is assigned to the
    ///     FIRST antenna where `B` conflicts with nothing; `B` joins that
    ///     antenna's occupancy and `[start, end]` joins the spacecraft's;
    ///     the emitted [`ScheduledContact`] has `trimmed = false` and the
    ///     full opportunity window.
    ///
    /// (e) Trim (only when built via
    ///     [`GreedyPriorityScheduler::with_trimming`]; otherwise skip to
    ///     (f)): for each antenna ascending, the free gaps of that antenna
    ///     are the complement of its busy intervals sorted by start, with
    ///     `-inf` / `+inf` sentinels at the ends; each gap `[g0, g1]` in
    ///     increasing time bounds the contact to
    ///     `[max(start_et_s, g0 + setup_s), min(end_et_s, g1 - teardown_s)]`,
    ///     further intersected with the spacecraft's free gaps (the
    ///     complement of its placed contact intervals, `-inf` / `+inf`
    ///     sentinels, increasing time) giving the candidate `[cs, ce]`;
    ///     the FIRST candidate (antenna ascending, then antenna gap time
    ///     ascending, then spacecraft gap time ascending) with
    ///     `ce - cs >= min_contact_s` is accepted and emitted with
    ///     `trimmed = true`, contact interval `[cs, ce]`, busy interval
    ///     `[cs - setup_s, ce + teardown_s]`, rates/priority copied
    ///     unchanged from the opportunity (documented approximation:
    ///     mean/peak are window-level statistics), and
    ///     `scheduled_volume_bits = mean_rate_bps * (ce - cs)`.
    ///
    /// (f) Reject: reason [`RejectionReason::TrimBelowFloor`] when
    ///     trimming found at least one strictly positive candidate but
    ///     none reached the floor; otherwise
    ///     [`RejectionReason::SpacecraftBusy`] when the station had free
    ///     capacity (a conflict-free antenna without trimming, or a
    ///     strictly positive antenna-only trim candidate with trimming)
    ///     that the spacecraft's own occupancy erased; otherwise
    ///     [`RejectionReason::NoFreeAntenna`].
    ///
    /// No float tricks: plain comparisons everywhere; determinism follows
    /// from the total-order sort and the fixed antenna/gap scan orders
    /// (the spacecraft occupancy map is only ever queried by the current
    /// opportunity's id — no map iteration anywhere).
    fn schedule(
        &self,
        opportunities: &[ContactOpportunity],
        stations: &[StationCapacity],
    ) -> LeibnizResult<Schedule> {
        // (a) Validation first, loud errors.
        let mut station_index: HashMap<&str, usize> = HashMap::with_capacity(stations.len());
        for (index, station) in stations.iter().enumerate() {
            station.validate()?;
            if station_index
                .insert(station.station_id.as_str(), index)
                .is_some()
            {
                return Err(LeibnizError::validation(format!(
                    "duplicate station id '{}' in scheduler stations",
                    station.station_id
                )));
            }
        }
        for opportunity in opportunities {
            opportunity.validate()?;
            if !station_index.contains_key(opportunity.station_id.as_str()) {
                return Err(LeibnizError::validation(format!(
                    "contact opportunity station_id '{}' does not match any scheduler station",
                    opportunity.station_id
                )));
            }
        }

        // (b) The FROZEN processing order.
        let mut ordered = opportunities.to_vec();
        ordered.sort_by(ContactOpportunity::total_order);

        // (c) Per-station, per-antenna occupancy lists of busy intervals
        //     (kept sorted by busy start), plus one per-spacecraft
        //     occupancy list of placed CONTACT intervals (the v1
        //     spacecraft-exclusivity rule: one transmit chain per
        //     spacecraft). The map is only ever queried by the current
        //     opportunity's id — never iterated — so determinism holds.
        let mut occupancy: Vec<Vec<Vec<(f64, f64)>>> = stations
            .iter()
            .map(|station| vec![Vec::new(); station.antenna_count])
            .collect();
        let mut spacecraft_occupancy: HashMap<String, Vec<(f64, f64)>> = HashMap::new();

        let mut contacts = Vec::new();
        let mut rejected = Vec::new();

        for opportunity in ordered {
            let station_slot = station_index[opportunity.station_id.as_str()];
            let station = &stations[station_slot];
            let antennas = &mut occupancy[station_slot];
            let busy = (
                opportunity.start_et_s - station.setup_s,
                opportunity.end_et_s + station.teardown_s,
            );
            let window = (opportunity.start_et_s, opportunity.end_et_s);
            let spacecraft_busy: &[(f64, f64)] = spacecraft_occupancy
                .get(opportunity.spacecraft_id.as_str())
                .map_or(&[], Vec::as_slice);

            // (d) Full fit on the first conflict-free antenna
            //     (ascending), gated on the spacecraft being free over
            //     the full window.
            let full_fit = antennas.iter().position(|antenna| {
                antenna
                    .iter()
                    .all(|&occupied| !busy_conflict(busy, occupied))
            });
            let spacecraft_free = spacecraft_busy
                .iter()
                .all(|&occupied| !busy_conflict(window, occupied));
            if spacecraft_free && let Some(antenna_index) = full_fit {
                insert_busy_sorted(&mut antennas[antenna_index], busy);
                insert_busy_sorted(
                    spacecraft_occupancy
                        .entry(opportunity.spacecraft_id.clone())
                        .or_default(),
                    window,
                );
                contacts.push(ScheduledContact {
                    spacecraft_id: opportunity.spacecraft_id.clone(),
                    station_id: opportunity.station_id.clone(),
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
                });
                continue;
            }

            // (e) Trim to the first acceptable free gap (antenna
            //     ascending, then antenna gap time ascending, then
            //     spacecraft gap time ascending).
            let Some(floor) = self.trim_min_contact_s else {
                // (f) Trimming disabled: reject whole. SpacecraftBusy
                // when an antenna was free but the spacecraft was not.
                let reason = if full_fit.is_some() {
                    RejectionReason::SpacecraftBusy
                } else {
                    RejectionReason::NoFreeAntenna
                };
                rejected.push(RejectedOpportunity {
                    opportunity,
                    reason,
                });
                continue;
            };

            let mut accepted: Option<(usize, f64, f64)> = None;
            let mut any_positive = false;
            let mut any_positive_station_only = false;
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
                    let a0 = opportunity.start_et_s.max(free_start + station.setup_s);
                    let a1 = opportunity.end_et_s.min(free_end - station.teardown_s);
                    if a1 - a0 > 0.0 {
                        any_positive_station_only = true;
                    }
                    // Intersect with the spacecraft's free gaps (the
                    // complement of its placed contact intervals, same
                    // sentinel construction, increasing time).
                    let mut sc_free_start = f64::NEG_INFINITY;
                    let mut sc_gap_index = 0usize;
                    while sc_gap_index <= spacecraft_busy.len() {
                        let sc_free_end = if sc_gap_index < spacecraft_busy.len() {
                            spacecraft_busy[sc_gap_index].0
                        } else {
                            f64::INFINITY
                        };
                        let cs = a0.max(sc_free_start);
                        let ce = a1.min(sc_free_end);
                        let trimmed_duration = ce - cs;
                        if trimmed_duration >= floor {
                            accepted = Some((antenna_index, cs, ce));
                            break 'antennas;
                        }
                        if trimmed_duration > 0.0 {
                            any_positive = true;
                        }
                        if sc_gap_index < spacecraft_busy.len() {
                            sc_free_start = spacecraft_busy[sc_gap_index].1;
                        }
                        sc_gap_index += 1;
                    }
                    if gap_index < antenna.len() {
                        free_start = antenna[gap_index].1;
                    }
                    gap_index += 1;
                }
            }

            if let Some((antenna_index, cs, ce)) = accepted {
                let trimmed_busy = (cs - station.setup_s, ce + station.teardown_s);
                insert_busy_sorted(&mut antennas[antenna_index], trimmed_busy);
                insert_busy_sorted(
                    spacecraft_occupancy
                        .entry(opportunity.spacecraft_id.clone())
                        .or_default(),
                    (cs, ce),
                );
                contacts.push(ScheduledContact {
                    spacecraft_id: opportunity.spacecraft_id.clone(),
                    station_id: opportunity.station_id.clone(),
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
                });
            } else {
                // (f) Trimming found nothing acceptable.
                let reason = if any_positive {
                    RejectionReason::TrimBelowFloor
                } else if any_positive_station_only {
                    // Free station capacity existed; the spacecraft's
                    // own occupancy erased every candidate.
                    RejectionReason::SpacecraftBusy
                } else {
                    RejectionReason::NoFreeAntenna
                };
                rejected.push(RejectedOpportunity {
                    opportunity,
                    reason,
                });
            }
        }

        Ok(Schedule { contacts, rejected })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{analysis::coverage::station::GroundStationSpec, math::rng::SeededRng};

    /// Master seed / substream name for the seeded property tests (the
    /// frozen substream idiom from `math/rng.rs`).
    const MASTER_SEED: u64 = 0xC8C8;
    const SUBSTREAM: &str = "comms.tests.scheduling.core";

    fn opportunity(
        spacecraft_id: &str,
        station_id: &str,
        start_et_s: f64,
        end_et_s: f64,
        rate_bps: f64,
        priority: f64,
    ) -> ContactOpportunity {
        ContactOpportunity {
            spacecraft_id: spacecraft_id.to_string(),
            station_id: station_id.to_string(),
            start_et_s,
            end_et_s,
            mean_rate_bps: rate_bps,
            peak_rate_bps: rate_bps,
            priority,
        }
    }

    fn station(
        station_id: &str,
        antenna_count: usize,
        setup_s: f64,
        teardown_s: f64,
    ) -> StationCapacity {
        StationCapacity {
            station_id: station_id.to_string(),
            antenna_count,
            setup_s,
            teardown_s,
        }
    }

    fn expect_schedule_rejection(
        scheduler: &GreedyPriorityScheduler,
        opportunities: &[ContactOpportunity],
        stations: &[StationCapacity],
        needle: &str,
    ) {
        let err = scheduler
            .schedule(opportunities, stations)
            .expect_err("expected a validation rejection");
        let msg = err.to_string();
        assert!(
            msg.contains(needle),
            "error message '{msg}' should contain '{needle}'"
        );
    }

    /// MILESTONE KEY TEST: the plan's constructed 2-spacecraft/1-station
    /// contention with the known greedy outcome asserted EXACTLY (dyadic
    /// epochs, zero float tolerance).
    #[test]
    fn greedy_two_sat_one_station_known_optimum() {
        let stations = [station("gs", 1, 60.0, 60.0)];
        // Processing order: sat-a first (priority 2.0 > 1.0).
        let opportunities = [
            opportunity("sat-b", "gs", 1200.0, 1800.0, 4.0e6, 1.0),
            opportunity("sat-a", "gs", 1000.0, 1600.0, 8.0e6, 2.0),
        ];

        // Without trimming: sat-a scheduled untrimmed, sat-b rejected.
        let schedule = GreedyPriorityScheduler::new()
            .schedule(&opportunities, &stations)
            .expect("schedule without trimming");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.rejected.len(), 1);
        let placed = &schedule.contacts[0];
        assert_eq!(placed.spacecraft_id, "sat-a");
        assert_eq!(placed.station_id, "gs");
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
        assert_eq!(placed.mean_rate_bps.to_bits(), 8.0e6f64.to_bits());
        assert_eq!(placed.priority.to_bits(), 2.0f64.to_bits());
        let lost = &schedule.rejected[0];
        assert_eq!(lost.opportunity.spacecraft_id, "sat-b");
        assert_eq!(lost.reason, RejectionReason::NoFreeAntenna);

        // With trimming floor 60 s: sat-b trims to exactly [1720, 1800]
        // (cs = 1660 + 60), busy [1660, 1860], volume 4e6 * 80.
        let scheduler = GreedyPriorityScheduler::with_trimming(60.0).expect("floor 60");
        let schedule = scheduler
            .schedule(&opportunities, &stations)
            .expect("schedule with trimming floor 60");
        assert_eq!(schedule.contacts.len(), 2);
        assert_eq!(schedule.rejected.len(), 0);
        // Emission order = processing order: sat-a first.
        assert_eq!(schedule.contacts[0].spacecraft_id, "sat-a");
        assert!(!schedule.contacts[0].trimmed);
        let trimmed = &schedule.contacts[1];
        assert_eq!(trimmed.spacecraft_id, "sat-b");
        assert_eq!(trimmed.antenna_index, 0);
        assert!(trimmed.trimmed);
        assert_eq!(trimmed.start_et_s.to_bits(), 1720.0f64.to_bits());
        assert_eq!(trimmed.end_et_s.to_bits(), 1800.0f64.to_bits());
        assert_eq!(trimmed.busy_start_et_s.to_bits(), 1660.0f64.to_bits());
        assert_eq!(trimmed.busy_end_et_s.to_bits(), 1860.0f64.to_bits());
        assert_eq!(
            trimmed.scheduled_volume_bits.to_bits(),
            (4.0e6f64 * 80.0).to_bits()
        );
        assert_eq!(trimmed.mean_rate_bps.to_bits(), 4.0e6f64.to_bits());
        assert_eq!(trimmed.peak_rate_bps.to_bits(), 4.0e6f64.to_bits());
        assert_eq!(trimmed.priority.to_bits(), 1.0f64.to_bits());

        // With trimming floor 120 s: the 80 s candidate is positive but
        // below the floor — sat-b rejected TrimBelowFloor.
        let scheduler = GreedyPriorityScheduler::with_trimming(120.0).expect("floor 120");
        let schedule = scheduler
            .schedule(&opportunities, &stations)
            .expect("schedule with trimming floor 120");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.contacts[0].spacecraft_id, "sat-a");
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].opportunity.spacecraft_id, "sat-b");
        assert_eq!(schedule.rejected[0].reason, RejectionReason::TrimBelowFloor);
    }

    /// MILESTONE KEY TEST: spacecraft-side exclusivity (v1: one transmit
    /// chain per spacecraft) — one spacecraft visible from two stations
    /// at overlapping times is never double-booked, across stations AND
    /// across antennas of one station; trimming shortens around the
    /// spacecraft's own commitments; touching contact intervals are
    /// allowed; distinct spacecraft are unaffected. Dyadic epochs, zero
    /// float tolerance.
    #[test]
    fn spacecraft_never_double_booked() {
        let stations = [station("gs-1", 1, 0.0, 0.0), station("gs-2", 1, 0.0, 0.0)];
        let opportunities = [
            opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-a", "gs-2", 1200.0, 1800.0, 4.0e6, 1.0),
        ];

        // (a) Without trimming: gs-2 has a free antenna, but the
        // spacecraft is committed to gs-1 over the overlap.
        let schedule = GreedyPriorityScheduler::new()
            .schedule(&opportunities, &stations)
            .expect("schedule without trimming");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.contacts[0].spacecraft_id, "sat-a");
        assert_eq!(schedule.contacts[0].station_id, "gs-1");
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].opportunity.station_id, "gs-2");
        assert_eq!(schedule.rejected[0].reason, RejectionReason::SpacecraftBusy);

        // (b) A permissive 100 s floor trims the gs-2 contact to AFTER
        // the spacecraft's gs-1 commitment: exactly [1600, 1800]
        // (touching the gs-1 contact end).
        let scheduler = GreedyPriorityScheduler::with_trimming(100.0).expect("floor 100");
        let schedule = scheduler
            .schedule(&opportunities, &stations)
            .expect("schedule with trimming");
        assert_eq!(schedule.rejected.len(), 0);
        assert_eq!(schedule.contacts.len(), 2);
        let second = &schedule.contacts[1];
        assert_eq!(second.station_id, "gs-2");
        assert!(second.trimmed);
        assert_eq!(second.start_et_s.to_bits(), 1600.0f64.to_bits());
        assert_eq!(second.end_et_s.to_bits(), 1800.0f64.to_bits());
        assert_eq!(
            second.scheduled_volume_bits.to_bits(),
            (4.0e6f64 * 200.0).to_bits()
        );

        // (c) A strict 300 s floor: the 200 s intersected candidate is
        // positive but below the floor — TrimBelowFloor.
        let strict = GreedyPriorityScheduler::with_trimming(300.0).expect("floor 300");
        let schedule = strict
            .schedule(&opportunities, &stations)
            .expect("schedule with the strict floor");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].reason, RejectionReason::TrimBelowFloor);

        // (d) A window fully inside the spacecraft's commitment has free
        // station capacity but NO positive spacecraft-free candidate:
        // SpacecraftBusy even with trimming enabled.
        let covered = [
            opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-a", "gs-2", 1100.0, 1500.0, 4.0e6, 1.0),
        ];
        let schedule = scheduler
            .schedule(&covered, &stations)
            .expect("schedule with a covered window");
        assert_eq!(schedule.contacts.len(), 1);
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].reason, RejectionReason::SpacecraftBusy);

        // (e) TOUCHING contact intervals of one spacecraft are allowed
        // (retarget at the shared instant), and DISTINCT spacecraft on
        // two stations at the same time both place.
        let touching = [
            opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-a", "gs-2", 1600.0, 1900.0, 4.0e6, 1.0),
        ];
        let schedule = GreedyPriorityScheduler::new()
            .schedule(&touching, &stations)
            .expect("touching contacts of one spacecraft");
        assert_eq!(schedule.contacts.len(), 2);
        assert_eq!(schedule.rejected.len(), 0);

        let distinct = [
            opportunity("sat-a", "gs-1", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-b", "gs-2", 1000.0, 1600.0, 4.0e6, 1.0),
        ];
        let schedule = GreedyPriorityScheduler::new()
            .schedule(&distinct, &stations)
            .expect("distinct spacecraft simultaneously");
        assert_eq!(schedule.contacts.len(), 2);
        assert_eq!(schedule.rejected.len(), 0);

        // (f) Same station, TWO antennas: antenna 1 is free but one
        // spacecraft cannot occupy both; another spacecraft can.
        let two_antennas = [station("gs", 2, 0.0, 0.0)];
        let same_station = [
            opportunity("sat-a", "gs", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-a", "gs", 1200.0, 1800.0, 4.0e6, 1.0),
            opportunity("sat-b", "gs", 1200.0, 1800.0, 4.0e6, 0.5),
        ];
        let schedule = GreedyPriorityScheduler::new()
            .schedule(&same_station, &two_antennas)
            .expect("two-antenna station");
        assert_eq!(schedule.contacts.len(), 2);
        assert_eq!(schedule.contacts[0].spacecraft_id, "sat-a");
        assert_eq!(schedule.contacts[0].antenna_index, 0);
        assert_eq!(schedule.contacts[1].spacecraft_id, "sat-b");
        assert_eq!(schedule.contacts[1].antenna_index, 1);
        assert_eq!(schedule.rejected.len(), 1);
        assert_eq!(schedule.rejected[0].opportunity.spacecraft_id, "sat-a");
        assert_eq!(schedule.rejected[0].reason, RejectionReason::SpacecraftBusy);

        // The stable transport id of the new reason.
        assert_eq!(RejectionReason::SpacecraftBusy.as_str(), "spacecraft_busy");
    }

    /// Draw a dyadic value (multiple of 1/8) in [lo, hi): sums and
    /// differences of dyadic multiples at these magnitudes are EXACT in
    /// f64, so the frozen interval arithmetic incurs no rounding and the
    /// invariants below hold bit-exactly.
    fn dyadic(rng: &mut SeededRng, lo: f64, hi: f64) -> f64 {
        let steps = ((hi - lo) * 8.0) as u64;
        lo + (rng.next_u64() % steps) as f64 / 8.0
    }

    struct RandomCase {
        stations: Vec<StationCapacity>,
        opportunities: Vec<ContactOpportunity>,
    }

    fn random_case(rng: &mut SeededRng) -> RandomCase {
        let station_count = 1 + (rng.next_u64() % 3) as usize;
        let stations: Vec<StationCapacity> = (0..station_count)
            .map(|index| StationCapacity {
                station_id: format!("gs-{index}"),
                antenna_count: 1 + (rng.next_u64() % 3) as usize,
                setup_s: dyadic(rng, 0.0, 120.0),
                teardown_s: dyadic(rng, 0.0, 120.0),
            })
            .collect();
        let opportunity_count = (rng.next_u64() % 41) as usize;
        let opportunities: Vec<ContactOpportunity> = (0..opportunity_count)
            .map(|index| {
                let start_et_s = dyadic(rng, 0.0, 5000.0);
                let duration_s = dyadic(rng, 1.0, 900.0);
                let mean_rate_bps = rng.uniform_range(0.0, 1.0e7);
                let peak_rate_bps = mean_rate_bps * rng.uniform_range(1.0, 2.0);
                ContactOpportunity {
                    spacecraft_id: format!("sat-{}", index % 7),
                    station_id: format!("gs-{}", rng.next_u64() as usize % station_count),
                    start_et_s,
                    end_et_s: start_et_s + duration_s,
                    mean_rate_bps,
                    peak_rate_bps,
                    priority: rng.uniform_range(-5.0, 5.0),
                }
            })
            .collect();
        RandomCase {
            stations,
            opportunities,
        }
    }

    /// Assert every frozen schedule invariant on a property-test case.
    fn assert_schedule_invariants(
        schedule: &Schedule,
        opportunities: &[ContactOpportunity],
        stations: &[StationCapacity],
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
                        && candidate.spacecraft_id == contact.spacecraft_id
                        && candidate.station_id == contact.station_id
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
            let capacity = stations
                .iter()
                .find(|candidate| candidate.station_id == contact.station_id)
                .expect("contact station must exist");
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

        // Per station-antenna: assigned busy intervals are pairwise
        // non-conflicting under the frozen strict-overlap rule (touching
        // allowed).
        for (index_a, contact_a) in schedule.contacts.iter().enumerate() {
            for contact_b in schedule.contacts.iter().skip(index_a + 1) {
                if contact_a.station_id == contact_b.station_id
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
                // Per SPACECRAFT: contact intervals are pairwise
                // non-conflicting across ALL stations and antennas (the
                // v1 spacecraft-exclusivity rule; touching allowed).
                if contact_a.spacecraft_id == contact_b.spacecraft_id {
                    assert!(
                        !busy_conflict(
                            (contact_a.start_et_s, contact_a.end_et_s),
                            (contact_b.start_et_s, contact_b.end_et_s),
                        ),
                        "contact intervals of one spacecraft must not conflict: \
                         '{}' [{}, {}] vs [{}, {}]",
                        contact_a.spacecraft_id,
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
    /// plus the full frozen invariant set over randomized contention
    /// cases, both with and without trimming.
    #[test]
    fn no_overlap_per_antenna_property() {
        let mut rng = SeededRng::substream(MASTER_SEED, SUBSTREAM);
        for case_index in 0..120 {
            let case = random_case(&mut rng);
            let scheduler = if case_index % 2 == 0 {
                GreedyPriorityScheduler::new()
            } else {
                GreedyPriorityScheduler::with_trimming(30.0).expect("floor 30")
            };
            let schedule = scheduler
                .schedule(&case.opportunities, &case.stations)
                .expect("property case must schedule");
            assert_schedule_invariants(
                &schedule,
                &case.opportunities,
                &case.stations,
                scheduler.trim_min_contact_s(),
            );
        }
    }

    fn assert_schedules_bit_identical(a: &Schedule, b: &Schedule) {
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
    fn shuffle(rng: &mut SeededRng, items: &mut [ContactOpportunity]) {
        for index in (1..items.len()).rev() {
            let other = (rng.next_u64() % (index as u64 + 1)) as usize;
            items.swap(index, other);
        }
    }

    /// MILESTONE KEY TEST: (i) two identical `schedule()` calls produce
    /// PartialEq-equal Schedules with to_bits-identical f64 fields, and
    /// (ii) every seeded shuffle of the opportunity slice yields the
    /// identical Schedule (the total-order sort restores the frozen
    /// processing order).
    #[test]
    fn deterministic_and_permutation_stable() {
        let mut rng = SeededRng::substream(MASTER_SEED, SUBSTREAM);
        for case_index in 0..20 {
            let case = random_case(&mut rng);
            let scheduler = if case_index % 2 == 0 {
                GreedyPriorityScheduler::new()
            } else {
                GreedyPriorityScheduler::with_trimming(30.0).expect("floor 30")
            };
            let baseline = scheduler
                .schedule(&case.opportunities, &case.stations)
                .expect("baseline schedule");

            // (i) Bit-identical replay.
            let replay = scheduler
                .schedule(&case.opportunities, &case.stations)
                .expect("replay schedule");
            assert_schedules_bit_identical(&baseline, &replay);

            // (ii) Permutation stability across seeded shuffles.
            let mut shuffled = case.opportunities.clone();
            for _ in 0..10 {
                shuffle(&mut rng, &mut shuffled);
                let permuted = scheduler
                    .schedule(&shuffled, &case.stations)
                    .expect("permuted schedule");
                assert_schedules_bit_identical(&baseline, &permuted);
            }
        }
    }

    #[test]
    fn station_capacity_validation_rejections() {
        let valid = station("gs", 2, 30.0, 45.0);
        valid.validate().expect("valid capacity");

        let mut capacity = station("", 2, 30.0, 45.0);
        let err = capacity.validate().expect_err("empty station id");
        assert!(err.to_string().contains("station_id"));

        capacity = station("gs", 0, 30.0, 45.0);
        let err = capacity.validate().expect_err("zero antenna_count");
        assert!(err.to_string().contains("antenna_count"));

        // Above the single-home resource cap: a huge user-controlled
        // antenna_count must be a loud validation error, never a
        // multi-terabyte occupancy allocation (or an all-antenna scan
        // hang) inside `schedule`.
        capacity = station("gs", MAX_ANTENNA_COUNT + 1, 30.0, 45.0);
        let err = capacity.validate().expect_err("over-cap antenna_count");
        let msg = err.to_string();
        assert!(msg.contains("antenna_count") && msg.contains("at most"));
        capacity = station("gs", 100_000_000_000_000, 30.0, 45.0);
        capacity
            .validate()
            .expect_err("absurd antenna_count must be rejected");
        // The scheduler rejects it BEFORE building any occupancy.
        let err = GreedyPriorityScheduler::new()
            .schedule(&[], &[station("gs", 100_000_000_000_000, 0.0, 0.0)])
            .expect_err("schedule must reject an over-cap station");
        assert!(err.to_string().contains("antenna_count"));
        // The cap itself validates (boundary).
        station("gs", MAX_ANTENNA_COUNT, 30.0, 45.0)
            .validate()
            .expect("antenna_count at the cap");

        capacity = station("gs", 2, -1.0, 45.0);
        let err = capacity.validate().expect_err("negative setup");
        assert!(err.to_string().contains("setup_s"));

        capacity = station("gs", 2, f64::INFINITY, 45.0);
        let err = capacity.validate().expect_err("infinite setup");
        assert!(err.to_string().contains("setup_s"));

        capacity = station("gs", 2, 30.0, f64::NAN);
        let err = capacity.validate().expect_err("NaN teardown");
        assert!(err.to_string().contains("teardown_s"));
    }

    #[test]
    fn with_trimming_validation_rejections() {
        for bad_floor in [0.0, -5.0, f64::NAN, f64::INFINITY] {
            let err = GreedyPriorityScheduler::with_trimming(bad_floor)
                .expect_err("invalid trimming floor");
            assert!(
                err.to_string().contains("min_contact_s"),
                "message should name min_contact_s for floor {bad_floor}"
            );
        }
        let scheduler = GreedyPriorityScheduler::with_trimming(60.0).expect("valid floor");
        assert_eq!(scheduler.trim_min_contact_s(), Some(60.0));
        assert_eq!(GreedyPriorityScheduler::new().trim_min_contact_s(), None);
        assert_eq!(
            GreedyPriorityScheduler::default().trim_min_contact_s(),
            None
        );
        assert_eq!(scheduler.strategy_id(), "greedy-priority-v1");
    }

    #[test]
    fn schedule_rejects_duplicate_and_unknown_station_ids() {
        let scheduler = GreedyPriorityScheduler::new();

        // Duplicate station ids: names the duplicate.
        let duplicated = [
            station("gs-dup", 1, 0.0, 0.0),
            station("gs-dup", 2, 0.0, 0.0),
        ];
        expect_schedule_rejection(&scheduler, &[], &duplicated, "gs-dup");
        expect_schedule_rejection(&scheduler, &[], &duplicated, "duplicate station id");

        // Unknown opportunity station id: names the missing id.
        let stations = [station("gs-known", 1, 0.0, 0.0)];
        let orphan = [opportunity("sat-a", "gs-missing", 0.0, 100.0, 1.0e6, 1.0)];
        expect_schedule_rejection(&scheduler, &orphan, &stations, "gs-missing");

        // Invalid station and invalid opportunity propagate loudly.
        let bad_station = [station("gs", 0, 0.0, 0.0)];
        expect_schedule_rejection(&scheduler, &[], &bad_station, "antenna_count");
        let bad_opportunity = [opportunity("sat-a", "gs-known", 100.0, 100.0, 1.0e6, 1.0)];
        expect_schedule_rejection(&scheduler, &bad_opportunity, &stations, "strictly before");
    }

    #[test]
    fn empty_opportunities_ok() {
        let scheduler = GreedyPriorityScheduler::new();
        let stations = [station("gs", 2, 30.0, 30.0)];
        let schedule = scheduler
            .schedule(&[], &stations)
            .expect("empty opportunities must be Ok");
        assert!(schedule.contacts.is_empty());
        assert!(schedule.rejected.is_empty());

        // No stations either: still an empty Ok schedule.
        let schedule = scheduler
            .schedule(&[], &[])
            .expect("empty opportunities and stations must be Ok");
        assert_eq!(schedule, Schedule::default());
    }

    #[test]
    fn touching_busy_intervals_allowed() {
        // One antenna, setup/teardown 60 s. Contact A busy [940, 1660];
        // contact B window [1720, 2000] gives busy [1660, 2060] — the
        // busy end of A EQUALS the busy start of B, which must NOT
        // conflict (frozen strict-overlap rule).
        let stations = [station("gs", 1, 60.0, 60.0)];
        let opportunities = [
            opportunity("sat-a", "gs", 1000.0, 1600.0, 8.0e6, 2.0),
            opportunity("sat-b", "gs", 1720.0, 2000.0, 4.0e6, 1.0),
        ];
        let schedule = GreedyPriorityScheduler::new()
            .schedule(&opportunities, &stations)
            .expect("touching busy intervals must both schedule");
        assert_eq!(schedule.rejected.len(), 0);
        assert_eq!(schedule.contacts.len(), 2);
        let first = &schedule.contacts[0];
        let second = &schedule.contacts[1];
        assert_eq!(first.spacecraft_id, "sat-a");
        assert_eq!(second.spacecraft_id, "sat-b");
        assert_eq!(first.antenna_index, 0);
        assert_eq!(second.antenna_index, 0);
        assert!(!first.trimmed);
        assert!(!second.trimmed);
        assert_eq!(first.busy_start_et_s.to_bits(), 940.0f64.to_bits());
        assert_eq!(first.busy_end_et_s.to_bits(), 1660.0f64.to_bits());
        assert_eq!(second.busy_start_et_s.to_bits(), 1660.0f64.to_bits());
        assert_eq!(second.busy_end_et_s.to_bits(), 2060.0f64.to_bits());
        assert_eq!(second.start_et_s.to_bits(), 1720.0f64.to_bits());
        assert_eq!(second.end_et_s.to_bits(), 2000.0f64.to_bits());
    }

    #[test]
    fn from_terminal_copies_capacity_fields() {
        let terminal = GroundTerminalSpec::new(GroundStationSpec::new("dss-14", 35.4, -116.9))
            .with_antenna_count(3)
            .expect("antenna count 3")
            .with_setup_teardown_s(30.0, 45.0)
            .expect("setup/teardown");
        let capacity = StationCapacity::from_terminal(&terminal);
        assert_eq!(capacity.station_id, "dss-14");
        assert_eq!(capacity.antenna_count, 3);
        assert_eq!(capacity.setup_s.to_bits(), 30.0f64.to_bits());
        assert_eq!(capacity.teardown_s.to_bits(), 45.0f64.to_bits());
        capacity.validate().expect("terminal-derived capacity");
    }
}
