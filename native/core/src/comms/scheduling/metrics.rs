//! Schedule-quality metrics (C8): station utilization, per-spacecraft
//! scheduled volume, and satisfaction/conflict counts over a
//! [`Schedule`].
//!
//! FROZEN conventions: time is TDB `et` seconds past J2000; rates are
//! bit/s; volumes are bits; fully deterministic — no RNG.

use std::collections::{BTreeMap, HashSet};

use super::scheduler::{Schedule, StationCapacity};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Per-station utilization over the metrics horizon.
#[derive(Debug, Clone, PartialEq)]
pub struct StationUtilization {
    /// Ground station id.
    pub station_id: String,
    /// Number of contacts scheduled at this station.
    pub scheduled_contacts: usize,
    /// Total antenna-busy time (setup + contact + teardown), seconds.
    pub busy_s: f64,
    /// Busy time as a fraction of the station's total antenna-time over
    /// the horizon (`busy_s / (antenna_count * horizon_duration)`).
    pub utilization: f64,
}

/// Per-spacecraft scheduled downlink volume.
#[derive(Debug, Clone, PartialEq)]
pub struct SpacecraftVolume {
    /// Spacecraft id.
    pub spacecraft_id: String,
    /// Number of contacts scheduled for this spacecraft.
    pub scheduled_contacts: usize,
    /// Total scheduled volume, bits.
    pub scheduled_volume_bits: f64,
}

/// Scalar quality metrics of one [`Schedule`].
#[derive(Debug, Clone, PartialEq)]
pub struct ScheduleMetrics {
    /// Number of scheduled contacts.
    pub scheduled_count: usize,
    /// Number of rejected opportunities.
    pub rejected_count: usize,
    /// `scheduled_count / (scheduled_count + rejected_count)`; exactly
    /// `0.0` when there were no opportunities at all (FROZEN: never NaN).
    pub satisfied_fraction: f64,
    /// Number of opportunities lost to contention (rejected with reason
    /// `NoFreeAntenna` or `TrimBelowFloor`).
    pub conflict_count: usize,
    /// Per-station utilization rows (deterministic station order).
    pub station_utilization: Vec<StationUtilization>,
    /// Per-spacecraft volume rows (deterministic spacecraft order).
    pub spacecraft_volume: Vec<SpacecraftVolume>,
}

impl ScheduleMetrics {
    /// Compute the metrics of a schedule against the station capacities
    /// over the `(start_et_s, end_et_s)` metrics horizon.
    ///
    /// Validation (loud): the horizon must be finite with start strictly
    /// before end; every station must validate; station ids must be
    /// unique; every scheduled contact's `station_id` must resolve in
    /// `stations`.
    ///
    /// FROZEN arithmetic:
    /// - `satisfied_fraction = scheduled_count / (scheduled_count +
    ///   rejected_count)`, and exactly `0.0` when there were zero
    ///   opportunities (never NaN);
    /// - `conflict_count = rejected.len()`: all v1 rejection reasons
    ///   (`NoFreeAntenna`, `SpacecraftBusy`, `TrimBelowFloor`) are
    ///   contention outcomes, so the definition is total over the
    ///   current reason set — a future non-contention reason variant
    ///   must revisit this line;
    /// - `station_utilization` rows come back in the INPUT `stations`
    ///   order (one entry per station, zero-contact stations included);
    ///   per-contact busy time (contact plus setup/teardown) is clipped
    ///   to the horizon: `max(0, min(busy_end, h1) - max(busy_start,
    ///   h0))`; `utilization = busy_s / (antenna_count * (h1 - h0))`;
    /// - `spacecraft_volume` rows cover the union of spacecraft ids over
    ///   contacts AND rejected opportunities, sorted ascending
    ///   lexicographically (deterministic); rejected-only spacecraft get
    ///   an all-zero entry.
    pub fn compute(
        schedule: &Schedule,
        stations: &[StationCapacity],
        horizon_et_s: (f64, f64),
    ) -> LeibnizResult<Self> {
        let (h0, h1) = horizon_et_s;
        if !h0.is_finite() || !h1.is_finite() || h0 >= h1 {
            return Err(LeibnizError::validation(format!(
                "metrics horizon_et_s must be finite with start < end, got ({h0}, {h1})"
            )));
        }
        let mut seen_ids = HashSet::with_capacity(stations.len());
        for station in stations {
            station.validate()?;
            if !seen_ids.insert(station.station_id.as_str()) {
                return Err(LeibnizError::validation(format!(
                    "metrics stations contain duplicate station id '{}'",
                    station.station_id
                )));
            }
        }
        for contact in &schedule.contacts {
            if !seen_ids.contains(contact.station_id.as_str()) {
                return Err(LeibnizError::validation(format!(
                    "scheduled contact for spacecraft '{}' references station id '{}' \
                     not present in the metrics stations",
                    contact.spacecraft_id, contact.station_id
                )));
            }
        }

        let scheduled_count = schedule.contacts.len();
        let rejected_count = schedule.rejected.len();
        let opportunity_count = scheduled_count + rejected_count;
        // FROZEN: exactly 0.0 (not NaN) when there were zero
        // opportunities.
        let satisfied_fraction = if opportunity_count == 0 {
            0.0
        } else {
            scheduled_count as f64 / opportunity_count as f64
        };
        // FROZEN: all v1 rejection reasons are contention outcomes.
        let conflict_count = rejected_count;

        let horizon_duration_s = h1 - h0;
        let station_utilization = stations
            .iter()
            .map(|station| {
                let mut scheduled_contacts = 0_usize;
                let mut busy_s = 0.0_f64;
                for contact in &schedule.contacts {
                    if contact.station_id != station.station_id {
                        continue;
                    }
                    scheduled_contacts += 1;
                    // Busy time clipped to the horizon; fully-outside
                    // contacts contribute exactly 0.0.
                    busy_s +=
                        (contact.busy_end_et_s.min(h1) - contact.busy_start_et_s.max(h0)).max(0.0);
                }
                let utilization = busy_s / (station.antenna_count as f64 * horizon_duration_s);
                StationUtilization {
                    station_id: station.station_id.clone(),
                    scheduled_contacts,
                    busy_s,
                    utilization,
                }
            })
            .collect();

        // Union of spacecraft ids over contacts AND rejected
        // opportunities; BTreeMap iteration gives the FROZEN ascending
        // lexicographic order.
        let mut per_spacecraft: BTreeMap<&str, (usize, f64)> = BTreeMap::new();
        for contact in &schedule.contacts {
            let entry = per_spacecraft
                .entry(contact.spacecraft_id.as_str())
                .or_insert((0, 0.0));
            entry.0 += 1;
            entry.1 += contact.scheduled_volume_bits;
        }
        for rejected in &schedule.rejected {
            per_spacecraft
                .entry(rejected.opportunity.spacecraft_id.as_str())
                .or_insert((0, 0.0));
        }
        let spacecraft_volume = per_spacecraft
            .into_iter()
            .map(
                |(spacecraft_id, (scheduled_contacts, scheduled_volume_bits))| SpacecraftVolume {
                    spacecraft_id: spacecraft_id.to_string(),
                    scheduled_contacts,
                    scheduled_volume_bits,
                },
            )
            .collect();

        Ok(Self {
            scheduled_count,
            rejected_count,
            satisfied_fraction,
            conflict_count,
            station_utilization,
            spacecraft_volume,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::scheduling::{
        opportunity::ContactOpportunity,
        scheduler::{RejectedOpportunity, RejectionReason, ScheduledContact},
    };

    fn capacity(station_id: &str, antenna_count: usize) -> StationCapacity {
        StationCapacity {
            station_id: station_id.to_string(),
            antenna_count,
            setup_s: 0.0,
            teardown_s: 0.0,
        }
    }

    /// Hand-built contact whose busy interval equals its contact
    /// interval (zero setup/teardown) and whose volume is set directly.
    fn contact(
        spacecraft_id: &str,
        station_id: &str,
        antenna_index: usize,
        busy_start_et_s: f64,
        busy_end_et_s: f64,
        scheduled_volume_bits: f64,
    ) -> ScheduledContact {
        ScheduledContact {
            spacecraft_id: spacecraft_id.to_string(),
            station_id: station_id.to_string(),
            antenna_index,
            start_et_s: busy_start_et_s,
            end_et_s: busy_end_et_s,
            busy_start_et_s,
            busy_end_et_s,
            trimmed: false,
            mean_rate_bps: 1.0e6,
            peak_rate_bps: 2.0e6,
            priority: 1.0,
            scheduled_volume_bits,
        }
    }

    fn rejected(spacecraft_id: &str, station_id: &str) -> RejectedOpportunity {
        RejectedOpportunity {
            opportunity: ContactOpportunity {
                spacecraft_id: spacecraft_id.to_string(),
                station_id: station_id.to_string(),
                start_et_s: 0.0,
                end_et_s: 64.0,
                mean_rate_bps: 1.0e6,
                peak_rate_bps: 2.0e6,
                priority: 1.0,
            },
            reason: RejectionReason::NoFreeAntenna,
        }
    }

    /// MILESTONE KEY TEST: dyadic closed-form utilization arithmetic —
    /// clipping, per-antenna normalization, exact fractions, sorted
    /// per-spacecraft volumes with a rejected-only spacecraft at zero.
    #[test]
    fn utilization_arithmetic_closed_form() {
        // Horizon (0, 4096); station A (2 antennas) with busy [0, 512]
        // and [256, 768] on DIFFERENT antennas (overlap in time is fine
        // across antennas); station B (1 antenna) with busy [4000, 4200]
        // clipped to [4000, 4096] = exactly 96 s.
        let schedule = Schedule {
            contacts: vec![
                contact("sc-b", "A", 0, 0.0, 512.0, 2048.0),
                contact("sc-b", "A", 1, 256.0, 768.0, 1024.0),
                contact("sc-c", "B", 0, 4000.0, 4200.0, 96.0),
            ],
            rejected: vec![rejected("sc-a", "A")],
        };
        let stations = [capacity("A", 2), capacity("B", 1)];

        let metrics = ScheduleMetrics::compute(&schedule, &stations, (0.0, 4096.0))
            .expect("metrics should compute");

        assert_eq!(metrics.scheduled_count, 3);
        assert_eq!(metrics.rejected_count, 1);
        // 3 / 4 is exact in f64.
        assert_eq!(metrics.satisfied_fraction.to_bits(), 0.75_f64.to_bits());
        assert_eq!(metrics.conflict_count, 1);

        // Station rows in INPUT order with exact dyadic arithmetic.
        assert_eq!(metrics.station_utilization.len(), 2);
        let a = &metrics.station_utilization[0];
        assert_eq!(a.station_id, "A");
        assert_eq!(a.scheduled_contacts, 2);
        assert_eq!(a.busy_s.to_bits(), 1024.0_f64.to_bits());
        // 1024 / (2 * 4096) = 0.125 exactly.
        assert_eq!(a.utilization.to_bits(), 0.125_f64.to_bits());
        let b = &metrics.station_utilization[1];
        assert_eq!(b.station_id, "B");
        assert_eq!(b.scheduled_contacts, 1);
        assert_eq!(b.busy_s.to_bits(), 96.0_f64.to_bits());
        // 96 / (1 * 4096) = 0.0234375 exactly.
        assert_eq!(b.utilization.to_bits(), (96.0_f64 / 4096.0).to_bits());
        assert_eq!(b.utilization.to_bits(), 0.023_437_5_f64.to_bits());

        // Spacecraft ids sorted ascending; the rejected-only spacecraft
        // sc-a is present with all-zero volume.
        assert_eq!(
            metrics.spacecraft_volume,
            vec![
                SpacecraftVolume {
                    spacecraft_id: "sc-a".to_string(),
                    scheduled_contacts: 0,
                    scheduled_volume_bits: 0.0,
                },
                SpacecraftVolume {
                    spacecraft_id: "sc-b".to_string(),
                    scheduled_contacts: 2,
                    scheduled_volume_bits: 3072.0,
                },
                SpacecraftVolume {
                    spacecraft_id: "sc-c".to_string(),
                    scheduled_contacts: 1,
                    scheduled_volume_bits: 96.0,
                },
            ]
        );
    }

    /// An empty schedule yields exactly-0.0 fractions and utilizations
    /// (never NaN) with one all-zero row per input station.
    #[test]
    fn zero_opportunities_gives_zero_fractions() {
        let schedule = Schedule::default();
        let stations = [capacity("A", 2), capacity("B", 1)];

        let metrics = ScheduleMetrics::compute(&schedule, &stations, (0.0, 4096.0))
            .expect("metrics should compute");

        assert_eq!(metrics.scheduled_count, 0);
        assert_eq!(metrics.rejected_count, 0);
        // FROZEN: exactly 0.0, never NaN.
        assert_eq!(metrics.satisfied_fraction.to_bits(), 0.0_f64.to_bits());
        assert_eq!(metrics.conflict_count, 0);
        assert!(metrics.spacecraft_volume.is_empty());
        assert_eq!(metrics.station_utilization.len(), 2);
        for row in &metrics.station_utilization {
            assert_eq!(row.scheduled_contacts, 0);
            assert_eq!(row.busy_s.to_bits(), 0.0_f64.to_bits());
            assert_eq!(row.utilization.to_bits(), 0.0_f64.to_bits());
            assert!(!row.utilization.is_nan());
        }
    }

    #[test]
    fn rejections_name_the_offender() {
        let stations = [capacity("A", 2)];

        // Inverted horizon names the field and values.
        let err = ScheduleMetrics::compute(&Schedule::default(), &stations, (10.0, 5.0))
            .expect_err("inverted horizon should reject");
        let msg = err.to_string();
        assert!(msg.contains("horizon_et_s"), "message: {msg}");
        assert!(msg.contains("(10, 5)"), "message: {msg}");

        // NaN horizon rejects too.
        let err = ScheduleMetrics::compute(&Schedule::default(), &stations, (f64::NAN, 5.0))
            .expect_err("NaN horizon should reject");
        assert!(err.to_string().contains("horizon_et_s"));

        // Duplicate station ids name the id.
        let dup = [capacity("A", 2), capacity("A", 1)];
        let err = ScheduleMetrics::compute(&Schedule::default(), &dup, (0.0, 4096.0))
            .expect_err("duplicate station ids should reject");
        let msg = err.to_string();
        assert!(msg.contains("duplicate station id 'A'"), "message: {msg}");

        // A contact referencing an unknown station names the missing id.
        let schedule = Schedule {
            contacts: vec![contact("sc-a", "GHOST", 0, 0.0, 512.0, 1.0)],
            rejected: Vec::new(),
        };
        let err = ScheduleMetrics::compute(&schedule, &stations, (0.0, 4096.0))
            .expect_err("unknown station id should reject");
        let msg = err.to_string();
        assert!(msg.contains("'GHOST'"), "message: {msg}");
    }
}
