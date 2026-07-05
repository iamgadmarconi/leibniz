//! `ContactOpportunity` (C8): one schedulable spacecraft-station contact
//! candidate with its achievable-rate statistics and priority.
//!
//! FROZEN conventions: time is TDB `et` seconds past J2000; rates are
//! bit/s; the total processing order is the frozen comparator chain of
//! the N4 core `TxRxOpportunity::total_order` (`scheduling/txrx.rs` —
//! the single home since N4; the C8 wrapper maps `spacecraft_id ->
//! tx_id`, `station_id -> rx_id`) — fully deterministic, no RNG.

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
}

#[cfg(test)]
mod tests {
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

    // The total-order property suite (priority-descending chain,
    // permutation stability, antisymmetry, transitivity) lives on the
    // single-homed core comparator — `TxRxOpportunity::total_order` in
    // `scheduling/txrx.rs` (`total_order_generalizes_the_c8_chain`).
}
