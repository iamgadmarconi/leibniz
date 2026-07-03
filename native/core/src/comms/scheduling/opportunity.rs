//! `ContactOpportunity` (C8): one schedulable spacecraft-station contact
//! candidate with its achievable-rate statistics and priority.
//!
//! FROZEN conventions: time is TDB `et` seconds past J2000; rates are
//! bit/s; the total processing order is the frozen comparator chain of
//! [`ContactOpportunity::total_order`] — fully deterministic, no RNG.

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// One schedulable contact opportunity: a spacecraft-station pair, its
/// RF-feasible window, the mean/peak achievable information rates over
/// that window (from the C4 contact series), and a scheduling priority.
#[derive(Debug, Clone, PartialEq)]
pub struct ContactOpportunity {
    /// Spacecraft id (the batch item's id).
    pub spacecraft_id: String,
    /// Ground station id (the terminal's station id).
    pub station_id: String,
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
}

impl ContactOpportunity {
    /// Validate the opportunity: finite times with `start < end`, finite
    /// non-negative rates with `mean <= peak`, finite priority, non-empty
    /// ids.
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.spacecraft_id.is_empty() {
            return Err(LeibnizError::validation(
                "contact opportunity spacecraft_id must be non-empty".to_string(),
            ));
        }
        if self.station_id.is_empty() {
            return Err(LeibnizError::validation(
                "contact opportunity station_id must be non-empty".to_string(),
            ));
        }
        for (value, field) in [(self.start_et_s, "start_et_s"), (self.end_et_s, "end_et_s")] {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "contact opportunity {field} must be finite, got {value}"
                )));
            }
        }
        if self.start_et_s >= self.end_et_s {
            return Err(LeibnizError::validation(format!(
                "contact opportunity start_et_s must be strictly before end_et_s, got \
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
                    "contact opportunity {field} must be finite and >= 0, got {value}"
                )));
            }
        }
        if self.peak_rate_bps < self.mean_rate_bps {
            return Err(LeibnizError::validation(format!(
                "contact opportunity peak_rate_bps must be at least mean_rate_bps, got \
                 peak_rate_bps {} and mean_rate_bps {}",
                self.peak_rate_bps, self.mean_rate_bps
            )));
        }
        if !self.priority.is_finite() {
            return Err(LeibnizError::validation(format!(
                "contact opportunity priority must be finite, got {}",
                self.priority
            )));
        }
        Ok(())
    }

    /// Window duration, seconds (`end_et_s - start_et_s`).
    pub fn duration_s(&self) -> f64 {
        self.end_et_s - self.start_et_s
    }

    /// The FROZEN total processing order (deterministic greedy replay):
    /// priority DESCENDING (via `f64::total_cmp`), then `start_et_s`
    /// ascending, then `spacecraft_id` ascending, then `station_id`
    /// ascending, then `end_et_s` ascending, then `mean_rate_bps`
    /// ascending, then `peak_rate_bps` ascending.
    ///
    /// The chain compares EVERY field, so two opportunities that compare
    /// `Equal` are field-identical: any stable or unstable sort therefore
    /// yields the same output sequence regardless of the input
    /// permutation — this is the permutation-stability guarantee that
    /// makes the greedy pass bit-identical across replays.
    pub fn total_order(a: &Self, b: &Self) -> std::cmp::Ordering {
        b.priority
            .total_cmp(&a.priority)
            .then_with(|| a.start_et_s.total_cmp(&b.start_et_s))
            .then_with(|| a.spacecraft_id.cmp(&b.spacecraft_id))
            .then_with(|| a.station_id.cmp(&b.station_id))
            .then_with(|| a.end_et_s.total_cmp(&b.end_et_s))
            .then_with(|| a.mean_rate_bps.total_cmp(&b.mean_rate_bps))
            .then_with(|| a.peak_rate_bps.total_cmp(&b.peak_rate_bps))
    }
}

#[cfg(test)]
mod tests {
    use std::cmp::Ordering;

    use super::*;

    /// A valid baseline opportunity for mutation-based rejection tests.
    fn opportunity() -> ContactOpportunity {
        ContactOpportunity {
            spacecraft_id: "sat-a".to_string(),
            station_id: "gs-1".to_string(),
            start_et_s: 1000.0,
            end_et_s: 1600.0,
            mean_rate_bps: 8.0e6,
            peak_rate_bps: 1.0e7,
            priority: 2.0,
        }
    }

    fn expect_rejection(op: &ContactOpportunity, needle: &str) {
        let err = op.validate().expect_err("expected a validation rejection");
        let msg = err.to_string();
        assert!(
            msg.contains(needle),
            "error message '{msg}' should contain '{needle}'"
        );
    }

    #[test]
    fn valid_opportunity_accepted() {
        let op = opportunity();
        op.validate().expect("baseline opportunity must validate");
        assert_eq!(op.duration_s().to_bits(), 600.0f64.to_bits());
    }

    #[test]
    fn validation_rejects_empty_ids() {
        let mut op = opportunity();
        op.spacecraft_id = String::new();
        expect_rejection(&op, "spacecraft_id");

        let mut op = opportunity();
        op.station_id = String::new();
        expect_rejection(&op, "station_id");
    }

    #[test]
    fn validation_rejects_non_finite_times() {
        let mut op = opportunity();
        op.start_et_s = f64::NAN;
        expect_rejection(&op, "start_et_s");

        let mut op = opportunity();
        op.end_et_s = f64::INFINITY;
        expect_rejection(&op, "end_et_s");

        let mut op = opportunity();
        op.start_et_s = f64::NEG_INFINITY;
        expect_rejection(&op, "start_et_s");
    }

    #[test]
    fn validation_rejects_inverted_or_empty_window() {
        let mut op = opportunity();
        op.start_et_s = 1600.0;
        op.end_et_s = 1000.0;
        expect_rejection(&op, "strictly before");

        let mut op = opportunity();
        op.start_et_s = 1000.0;
        op.end_et_s = 1000.0;
        expect_rejection(&op, "strictly before");
    }

    #[test]
    fn validation_rejects_bad_rates() {
        let mut op = opportunity();
        op.mean_rate_bps = f64::NAN;
        expect_rejection(&op, "mean_rate_bps");

        let mut op = opportunity();
        op.mean_rate_bps = -1.0;
        expect_rejection(&op, "mean_rate_bps");

        let mut op = opportunity();
        op.peak_rate_bps = f64::INFINITY;
        expect_rejection(&op, "peak_rate_bps");

        let mut op = opportunity();
        op.peak_rate_bps = -2.0;
        expect_rejection(&op, "peak_rate_bps");

        // peak below mean: names the bound.
        let mut op = opportunity();
        op.mean_rate_bps = 5.0e6;
        op.peak_rate_bps = 4.0e6;
        expect_rejection(&op, "peak_rate_bps must be at least mean_rate_bps");
    }

    #[test]
    fn validation_rejects_non_finite_priority() {
        let mut op = opportunity();
        op.priority = f64::NAN;
        expect_rejection(&op, "priority");

        let mut op = opportunity();
        op.priority = f64::INFINITY;
        expect_rejection(&op, "priority");
    }

    #[test]
    fn validation_accepts_zero_rates_and_negative_priority() {
        let mut op = opportunity();
        op.mean_rate_bps = 0.0;
        op.peak_rate_bps = 0.0;
        op.priority = -3.5;
        op.validate()
            .expect("zero rates and negative priority are valid");
    }

    #[test]
    fn total_order_properties() {
        // Priority DESCENDS first: higher priority sorts before lower.
        let hi = opportunity(); // priority 2.0
        let mut lo = opportunity();
        lo.priority = 1.0;
        assert_eq!(ContactOpportunity::total_order(&hi, &lo), Ordering::Less);
        assert_eq!(ContactOpportunity::total_order(&lo, &hi), Ordering::Greater);

        // Equal priority: earlier start sorts first.
        let early = opportunity();
        let mut late = opportunity();
        late.start_et_s = 1200.0;
        assert_eq!(
            ContactOpportunity::total_order(&early, &late),
            Ordering::Less
        );
        // ... even when the later-start one has a "better looking" id.
        let mut late_better_id = late;
        late_better_id.spacecraft_id = "sat-0".to_string();
        assert_eq!(
            ContactOpportunity::total_order(&early, &late_better_id),
            Ordering::Less
        );

        // Equal priority and start: spacecraft id ascending.
        let a = opportunity(); // sat-a
        let mut b = opportunity();
        b.spacecraft_id = "sat-b".to_string();
        assert_eq!(ContactOpportunity::total_order(&a, &b), Ordering::Less);

        // Equal priority, start, spacecraft: station id ascending.
        let s1 = opportunity(); // gs-1
        let mut s2 = opportunity();
        s2.station_id = "gs-2".to_string();
        assert_eq!(ContactOpportunity::total_order(&s1, &s2), Ordering::Less);

        // Deeper tie-breaks: end, then mean rate, then peak rate ascending.
        let base = opportunity();
        let mut longer = opportunity();
        longer.end_et_s = 1700.0;
        assert_eq!(
            ContactOpportunity::total_order(&base, &longer),
            Ordering::Less
        );
        let mut faster_mean = opportunity();
        faster_mean.mean_rate_bps = 9.0e6;
        assert_eq!(
            ContactOpportunity::total_order(&base, &faster_mean),
            Ordering::Less
        );
        let mut faster_peak = opportunity();
        faster_peak.peak_rate_bps = 2.0e7;
        assert_eq!(
            ContactOpportunity::total_order(&base, &faster_peak),
            Ordering::Less
        );

        // Equal on ALL fields compares Equal (field-identical guarantee).
        assert_eq!(
            ContactOpportunity::total_order(&opportunity(), &opportunity()),
            Ordering::Equal
        );
    }

    #[test]
    fn total_order_antisymmetry_and_transitivity() {
        // Hand triple: a before b on priority, b before c on start.
        let a = opportunity(); // priority 2.0, start 1000
        let mut b = opportunity();
        b.priority = 1.0;
        b.start_et_s = 900.0;
        b.end_et_s = 1500.0;
        let mut c = opportunity();
        c.priority = 1.0;
        c.start_et_s = 1100.0;
        c.end_et_s = 1700.0;

        // Antisymmetry: order(x, y) is the reverse of order(y, x).
        for (x, y) in [(&a, &b), (&b, &c), (&a, &c)] {
            assert_eq!(
                ContactOpportunity::total_order(x, y),
                ContactOpportunity::total_order(y, x).reverse()
            );
        }

        // Transitivity spot check: a < b and b < c implies a < c.
        assert_eq!(ContactOpportunity::total_order(&a, &b), Ordering::Less);
        assert_eq!(ContactOpportunity::total_order(&b, &c), Ordering::Less);
        assert_eq!(ContactOpportunity::total_order(&a, &c), Ordering::Less);
    }
}
