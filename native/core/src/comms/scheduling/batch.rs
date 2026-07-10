//! Contact-opportunity batch (C8): one C2/C4 contact search per
//! spacecraft-station pair over a rayon batch, producing the
//! [`ContactOpportunity`] pool the scheduler consumes.
//!
//! FROZEN conventions: per-item failure isolation (an item error never
//! aborts the batch; results preserve input order); mean/peak achievable
//! rates from the C4 contact series (`rate * (1 - FER)` when the modem
//! layer is present, else the raw information bit rate); time is TDB
//! `et` seconds past J2000; rates are bit/s; fully deterministic — no
//! RNG.

use std::time::Instant;

use rayon::prelude::*;

use super::opportunity::ContactOpportunity;
use crate::{
    analysis::access::AccessPass,
    comms::{
        contacts::{ContactRequest, ContactSamplePoint, ContactService},
        link::service::{MAX_LINK_BUDGET_SAMPLES, sample_count},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        parallelism::ParallelismLimit,
    },
};

/// Maximum number of items in a single contact batch (per-item cost is
/// one full contact search, matching the coverage-batch calibration).
pub const MAX_CONTACT_BATCH_SIZE: usize = 1_000;

/// Maximum aggregate sample evaluations across a contact-operation batch.
///
/// This matches the single-request row budget: batching partitions that
/// budget; it does not multiply it once per terminal. An attitude-aware
/// station analysis performs both geometric and achieved-contact passes and
/// therefore declares two service runs per item.
pub const MAX_CONTACT_BATCH_SAMPLE_WORK: usize = MAX_LINK_BUDGET_SAMPLES;

/// Checked Cartesian shape of a spacecraft-by-terminal contact batch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContactBatchShape {
    item_count: usize,
    sample_work: Option<usize>,
}

impl ContactBatchShape {
    /// Validate the Cartesian product without materializing any batch items.
    pub fn new(spacecraft_count: usize, terminal_count: usize) -> LeibnizResult<Self> {
        if spacecraft_count == 0 {
            return Err(LeibnizError::validation(
                "contact batch requires at least one spacecraft",
            ));
        }
        if terminal_count == 0 {
            return Err(LeibnizError::validation(
                "contact batch requires at least one ground terminal",
            ));
        }
        let item_count = spacecraft_count.checked_mul(terminal_count).ok_or_else(|| {
            LeibnizError::validation(format!(
                "contact batch size arithmetic overflow for {spacecraft_count} spacecraft and {terminal_count} ground terminals"
            ))
        })?;
        if item_count > MAX_CONTACT_BATCH_SIZE {
            return Err(LeibnizError::validation(format!(
                "contact batch size ({spacecraft_count} spacecraft x {terminal_count} ground terminals = {item_count} contact searches) exceeds the supported limit of {MAX_CONTACT_BATCH_SIZE}"
            )));
        }
        Ok(Self {
            item_count,
            sample_work: None,
        })
    }

    /// Number of flattened batch items implied by the validated shape.
    pub const fn item_count(self) -> usize {
        self.item_count
    }

    fn samples_per_run(time_span: (f64, f64), sample_step_s: f64) -> LeibnizResult<usize> {
        let (start, end) = time_span;
        if !start.is_finite() || !end.is_finite() || start >= end {
            return Err(LeibnizError::validation(format!(
                "contact batch time span must be finite with start < end, got [{start}, {end}]"
            )));
        }
        if !sample_step_s.is_finite() || sample_step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "contact batch sample_step_s must be finite and positive, got {sample_step_s}"
            )));
        }
        let samples_per_run = sample_count(start, end, sample_step_s);
        if !samples_per_run.is_finite()
            || samples_per_run < 1.0
            || samples_per_run > MAX_LINK_BUDGET_SAMPLES as f64
        {
            return Err(LeibnizError::validation(format!(
                "contact batch samples per service run ({samples_per_run}) must be in 1..={MAX_LINK_BUDGET_SAMPLES}"
            )));
        }
        Ok(samples_per_run as usize)
    }

    /// Bind possibly heterogeneous item grids to this shape. The iterator
    /// must describe exactly one grid per flattened item.
    pub fn with_item_sample_work<I>(mut self, grids: I) -> LeibnizResult<Self>
    where
        I: IntoIterator<Item = ((f64, f64), f64, usize)>,
    {
        let mut grid_count = 0usize;
        let mut sample_work = 0usize;
        for (time_span, sample_step_s, service_runs) in grids {
            if service_runs == 0 {
                return Err(LeibnizError::validation(
                    "contact batch service runs per item must be at least one",
                ));
            }
            grid_count = grid_count.checked_add(1).ok_or_else(|| {
                LeibnizError::validation("contact batch grid count overflowed usize")
            })?;
            if grid_count > self.item_count {
                return Err(LeibnizError::validation(format!(
                    "contact batch grid count exceeds item count {}",
                    self.item_count
                )));
            }
            let item_work = Self::samples_per_run(time_span, sample_step_s)?
                .checked_mul(service_runs)
                .ok_or_else(|| {
                    LeibnizError::validation("contact batch per-item sample work overflowed usize")
                })?;
            sample_work = sample_work.checked_add(item_work).ok_or_else(|| {
                LeibnizError::validation("contact batch aggregate sample work overflowed usize")
            })?;
            if sample_work > MAX_CONTACT_BATCH_SAMPLE_WORK {
                return Err(LeibnizError::validation(format!(
                    "contact batch aggregate sample work {sample_work} exceeds the supported limit of {MAX_CONTACT_BATCH_SAMPLE_WORK}"
                )));
            }
        }
        if grid_count != self.item_count {
            return Err(LeibnizError::validation(format!(
                "contact batch grid count {grid_count} does not match item count {}",
                self.item_count
            )));
        }
        self.sample_work = Some(sample_work);
        Ok(self)
    }

    /// Bind a uniform sample grid and per-item service-run multiplier to the
    /// already validated Cartesian shape, before any batch allocation or
    /// service loop begins.
    pub fn with_sample_work(
        self,
        time_span: (f64, f64),
        sample_step_s: f64,
        service_runs_per_item: usize,
    ) -> LeibnizResult<Self> {
        let item_count = self.item_count;
        self.with_item_sample_work(
            (0..item_count).map(|_| (time_span, sample_step_s, service_runs_per_item)),
        )
    }

    pub const fn sample_work(self) -> Option<usize> {
        self.sample_work
    }
}

/// One spacecraft-station contact search within a batch.
#[derive(Debug, Clone)]
pub struct ContactBatchItem {
    /// Spacecraft id carried onto the produced opportunities.
    pub spacecraft_id: String,
    /// Scheduling priority carried onto the produced opportunities.
    pub priority: f64,
    /// The embedded C2 contact search request.
    pub request: ContactRequest,
}

/// Result for one item within a batch (per-item failure isolation).
// `allow`, not the batch-precedent `expect`: the Ok variant is currently
// too close in size to `LeibnizError` for `large_enum_variant` to fire,
// which would make an `expect` an unfulfilled-expectation warning.
#[allow(
    clippy::large_enum_variant,
    reason = "Ok path is the hot path; boxing adds indirection"
)]
#[derive(Debug)]
pub enum ContactBatchItemResult {
    /// The item's contact search succeeded.
    Ok(ContactItemResponse),
    /// The item's contact search failed (the batch continues).
    Err(LeibnizError),
}

impl ContactBatchItemResult {
    /// Whether this item succeeded.
    pub fn is_ok(&self) -> bool {
        matches!(self, Self::Ok(_))
    }

    /// Whether this item failed.
    pub fn is_err(&self) -> bool {
        matches!(self, Self::Err(_))
    }
}

/// Successful result for one spacecraft-station contact search.
#[derive(Debug, Clone)]
pub struct ContactItemResponse {
    /// Spacecraft id of the batch item.
    pub spacecraft_id: String,
    /// Ground station id of the searched terminal.
    pub station_id: String,
    /// Schedulable opportunities derived from the item's contact windows.
    pub opportunities: Vec<ContactOpportunity>,
}

/// Response from a batch contact-opportunity search.
pub struct ContactBatchResponse {
    /// Per-item results in the same order as input.
    pub results: Vec<ContactBatchItemResult>,
    /// Wall-clock time for the entire batch in milliseconds.
    pub wall_time_ms: u64,
}

impl std::fmt::Debug for ContactBatchResponse {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ContactBatchResponse")
            .field("n_results", &self.results.len())
            .field("wall_time_ms", &self.wall_time_ms)
            .finish()
    }
}

impl ContactBatchResponse {
    /// Number of successful items.
    pub fn success_count(&self) -> usize {
        self.results.iter().filter(|r| r.is_ok()).count()
    }

    /// Number of failed items.
    pub fn failure_count(&self) -> usize {
        self.results.iter().filter(|r| r.is_err()).count()
    }
}

/// Batch contact-opportunity service: runs one contact search per item
/// in parallel using rayon; individual failures are captured without
/// aborting the batch.
pub struct ContactBatchService;

impl ContactBatchService {
    /// Run a batch of contact searches using the global rayon pool.
    pub fn run(
        items: Vec<ContactBatchItem>,
        ctx: Context<'_>,
    ) -> LeibnizResult<ContactBatchResponse> {
        Self::run_with_parallelism(items, ctx, None)
    }

    /// Run a batch of contact searches with an explicit thread cap
    /// (`Some(1)` sequential; `None` the global pool).
    ///
    /// Items are independent and there is no cross-item float reduction,
    /// so the results are bit-identical across thread counts (a test
    /// invariant); `collect` on the indexed parallel iterator preserves
    /// the input order.
    pub fn run_with_parallelism(
        items: Vec<ContactBatchItem>,
        ctx: Context<'_>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<ContactBatchResponse> {
        let parallelism = ParallelismLimit::new(max_threads)?;
        if items.is_empty() {
            return Ok(ContactBatchResponse {
                results: Vec::new(),
                wall_time_ms: 0,
            });
        }
        if items.len() > MAX_CONTACT_BATCH_SIZE {
            return Err(LeibnizError::validation(format!(
                "contact batch size ({}) exceeds the supported limit of {MAX_CONTACT_BATCH_SIZE}",
                items.len()
            )));
        }
        ContactBatchShape::new(1, items.len())?.with_item_sample_work(items.iter().map(
            |item| {
                (
                    item.request.link.time_span,
                    item.request.link.sample_step_s,
                    1,
                )
            },
        ))?;

        let max_threads = parallelism.effective_for_work_items(items.len());
        run_observed("comms.contacts.batch", || {
            Self::run_inner(items, ctx, max_threads)
        })
    }

    fn run_inner(
        items: Vec<ContactBatchItem>,
        ctx: Context<'_>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<ContactBatchResponse> {
        let started = Instant::now();

        // Each item gets a cheap clone of the immutable context handles.
        let run_one = move |item: ContactBatchItem| -> ContactBatchItemResult {
            match Self::process_item(item, ctx.clone()) {
                Ok(resp) => ContactBatchItemResult::Ok(resp),
                Err(e) => ContactBatchItemResult::Err(e),
            }
        };

        let results: Vec<ContactBatchItemResult> = match max_threads {
            Some(1) => items.into_iter().map(run_one).collect(),
            Some(n) => {
                let pool = rayon::ThreadPoolBuilder::new()
                    .num_threads(n)
                    .build()
                    .map_err(|e| {
                        LeibnizError::Runtime(format!("failed to create thread pool: {e}"))
                    })?;
                pool.install(|| items.into_par_iter().map(run_one).collect())
            }
            None => items.into_par_iter().map(run_one).collect(),
        };

        let wall_time_ms = started.elapsed().as_millis() as u64;

        Ok(ContactBatchResponse {
            results,
            wall_time_ms,
        })
    }

    fn process_item(
        item: ContactBatchItem,
        ctx: Context<'_>,
    ) -> LeibnizResult<ContactItemResponse> {
        let ContactBatchItem {
            spacecraft_id,
            priority,
            request,
        } = item;
        // Read the station id and the modem-absent fallback rate BEFORE
        // the request moves into the contact service.
        let station_id = request.link.terminal.station().id().to_owned();
        let fallback_rate_bps = request.link.bit_rate_bps;

        // The contact service validates the request internally (loud).
        let result = ContactService::compute(request, &[], ctx)?;

        let opportunities = opportunities_from_windows(
            &spacecraft_id,
            &station_id,
            priority,
            &result.windows,
            &result.series,
            fallback_rate_bps,
        );

        Ok(ContactItemResponse {
            spacecraft_id,
            station_id,
            opportunities,
        })
    }
}

#[cfg(test)]
mod shape_tests {
    use super::*;

    #[test]
    fn contact_batch_shape_accepts_exact_limit_and_rejects_plus_one_and_overflow() {
        assert_eq!(ContactBatchShape::new(10, 100).unwrap().item_count(), 1_000);
        assert!(ContactBatchShape::new(1, 1_001).is_err());
        assert!(ContactBatchShape::new(usize::MAX, 2).is_err());
    }

    #[test]
    fn contact_batch_shape_bounds_aggregate_sample_work_before_batch_allocation() {
        let exact = ContactBatchShape::new(1, 10)
            .unwrap()
            .with_sample_work((0.0, 99_999.0), 1.0, 1)
            .expect("ten terminals and one hundred thousand samples each reach the limit");
        assert_eq!(exact.sample_work(), Some(MAX_CONTACT_BATCH_SAMPLE_WORK));

        assert!(
            ContactBatchShape::new(1, 10)
                .unwrap()
                .with_sample_work((0.0, 99_999.0), 1.0, 2)
                .is_err(),
            "the attitude two-pass multiplier must count toward aggregate work"
        );
        assert!(
            ContactBatchShape::new(1, 1)
                .unwrap()
                .with_sample_work((0.0, f64::MAX), f64::MIN_POSITIVE, 1)
                .is_err(),
            "non-representable sample grids must fail before integer conversion"
        );
    }
}

/// Derive schedulable opportunities from one contact search's windows
/// and per-sample series: one [`ContactOpportunity`] per window (engine
/// order), with mean/peak achievable information rates reduced from the
/// series samples inside the window (`achieved_info_rate_bps` when the
/// modem layer is present, else `fallback_rate_bps` — the FROZEN
/// modem-absent fallback, exactly the `SourceSeries` scheduled-drain
/// convention).
///
/// FROZEN derivation (the C4 mean/peak achievable rate):
/// - window membership is `start_epoch_et <= t_et_s <= end_epoch_et`,
///   both endpoints INCLUSIVE (the C6 gate convention);
/// - `mean_rate_bps` is the plain arithmetic mean (sum in series order
///   divided by count) CLAMPED to `peak_rate_bps`; `peak_rate_bps` is
///   the `f64::max` fold. The clamp is a one-ulp FP guard: a
///   repeated-add sum over identical non-dyadic rates (the common
///   high-margin modem case, where every sample clamps to the same
///   BER-curve plateau) can round the mean one ulp ABOVE the true max,
///   which would violate the `mean <= peak` opportunity invariant and
///   fail [`ContactOpportunity`] validation downstream;
/// - when NO series sample falls inside the window (a short
///   Brent-refined window between grid samples), the single series
///   sample nearest the window midpoint `0.5 * (start + end)` supplies
///   both mean and peak, ties resolved to the EARLIER sample;
/// - an empty series with non-empty windows cannot happen through
///   [`ContactService`]; as a documented defensive fallback (never a
///   panic) `fallback_rate_bps` then supplies both mean and peak.
///
/// Values are finite by engine construction; fully deterministic.
pub fn opportunities_from_windows(
    spacecraft_id: &str,
    station_id: &str,
    priority: f64,
    windows: &[AccessPass],
    series: &[ContactSamplePoint],
    fallback_rate_bps: f64,
) -> Vec<ContactOpportunity> {
    // The FROZEN per-sample rule extracted into the generic view; the
    // reduction itself is single-homed in [`window_mean_peak_rates`]
    // (the N4 network contention pass reduces through the SAME home).
    let samples: Vec<(f64, f64)> = series
        .iter()
        .map(|sample| {
            (
                sample.t_et_s,
                sample.achieved_info_rate_bps.unwrap_or(fallback_rate_bps),
            )
        })
        .collect();
    windows
        .iter()
        .zip(window_mean_peak_rates(windows, &samples, fallback_rate_bps))
        .map(
            |(window, (mean_rate_bps, peak_rate_bps))| ContactOpportunity {
                spacecraft_id: spacecraft_id.to_string(),
                station_id: station_id.to_string(),
                start_et_s: window.start_epoch_et(),
                end_et_s: window.end_epoch_et(),
                mean_rate_bps,
                peak_rate_bps,
                priority,
            },
        )
        .collect()
}

/// Per-window `(mean, peak)` achievable information rates over a
/// generic `(t_et_s, rate_bps)` sample view — the SINGLE HOME of the
/// FROZEN C4 mean/peak opportunity-rate derivation shared by the C8
/// batch surface ([`opportunities_from_windows`] delegates here) and
/// the N4 network contention pass (which reduces its per-edge contact
/// and crosslink series through this same function, so the rule can
/// never drift between the two surfaces):
/// - window membership is both endpoints INCLUSIVE (the C6 gate
///   convention);
/// - `peak` is the `f64::max` fold; `mean` is the series-order
///   repeated-add arithmetic mean CLAMPED to `peak` (the one-ulp FP
///   guard documented in [`opportunities_from_windows`]);
/// - a window with NO sample inside takes both rates from the sample
///   nearest its midpoint `0.5 * (start + end)`, exact-distance ties
///   to the EARLIER sample (strict `<` over the increasing-time
///   series);
/// - an empty sample view falls back to `fallback_rate_bps` for both —
///   documented defensive, never a panic.
pub fn window_mean_peak_rates(
    windows: &[AccessPass],
    samples: &[(f64, f64)],
    fallback_rate_bps: f64,
) -> Vec<(f64, f64)> {
    windows
        .iter()
        .map(|window| {
            let mut count = 0_usize;
            let mut sum_bps = 0.0_f64;
            let mut peak_bps = f64::NEG_INFINITY;
            for &(t_et_s, rate_bps) in samples {
                // FROZEN membership: both endpoints inclusive.
                if t_et_s >= window.start_epoch_et() && t_et_s <= window.end_epoch_et() {
                    count += 1;
                    sum_bps += rate_bps;
                    peak_bps = peak_bps.max(rate_bps);
                }
            }
            if count > 0 {
                // FROZEN one-ulp FP guard: the repeated-add mean can
                // round one ulp above the true max when every in-window
                // rate is the same non-dyadic value; clamp so the
                // `mean <= peak` opportunity invariant always holds.
                ((sum_bps / count as f64).min(peak_bps), peak_bps)
            } else {
                // Nearest-to-midpoint fallback, exact-distance ties to
                // the EARLIER sample (strict `<` in series order).
                let midpoint_et_s = 0.5 * (window.start_epoch_et() + window.end_epoch_et());
                let mut best: Option<(f64, f64)> = None;
                for &(t_et_s, rate_bps) in samples {
                    let distance_s = (t_et_s - midpoint_et_s).abs();
                    if best.is_none_or(|(best_distance_s, _)| distance_s < best_distance_s) {
                        best = Some((distance_s, rate_bps));
                    }
                }
                match best {
                    Some((_, rate_bps)) => (rate_bps, rate_bps),
                    // Defensive fallback: an empty series alongside
                    // windows cannot happen through `ContactService`
                    // (documented, never a panic).
                    None => (fallback_rate_bps, fallback_rate_bps),
                }
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::{access::AccessConfig, coverage::station::GroundStationSpec},
        comms::{
            link::{budget::LinkDirection, pattern::GainPattern, service::LinkBudgetRequest},
            modem::{ModemConfig, acm::AcmConfig},
            network::terminal::GroundTerminalSpec,
        },
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::{
            bodies::BodyRegistry,
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
            rf::RfPropagationConfig,
            spice::SpiceBackend,
        },
        mission::comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
        },
    };

    // -----------------------------------------------------------------
    // Hand-built windows/series (no engine)
    // -----------------------------------------------------------------

    fn sample(t_et_s: f64, achieved_info_rate_bps: Option<f64>) -> ContactSamplePoint {
        ContactSamplePoint {
            t_et_s,
            azimuth_rad: 0.0,
            elevation_rad: 0.5,
            range_km: 1000.0,
            range_rate_km_s: 0.0,
            doppler_hz: 0.0,
            doppler_rate_hz_s: 0.0,
            selected_modcod: None,
            achieved_info_rate_bps,
            margin_db: 3.0,
            atmospheric_db: 0.0,
            off_boresight_rad: None,
            pointing_loss_db: None,
            above_min_elevation: true,
        }
    }

    fn window(start_et_s: f64, end_et_s: f64) -> AccessPass {
        AccessPass::new(
            crate::analysis::interval::EphemerisInterval::new(start_et_s, end_et_s).unwrap(),
            Some(
                crate::analysis::access::AccessCharacterization::new(
                    0.5 * (start_et_s + end_et_s),
                    1000.0,
                    None,
                )
                .unwrap(),
            ),
        )
        .unwrap()
    }

    /// Hand-built oracle for the FROZEN mean/peak derivation: inclusive
    /// endpoint membership, exact dyadic mean/peak, the modem-absent
    /// fallback, the midpoint-nearest zero-sample rule with its
    /// earlier-sample tie-break, and the defensive empty-series path.
    #[test]
    fn opportunities_from_windows_oracle() {
        let series = [
            sample(0.0, Some(2.0e6)),
            sample(60.0, Some(4.0e6)),
            sample(120.0, Some(6.0e6)),
        ];

        // (a) Window covering all three samples, with the first and last
        // sitting EXACTLY on the window endpoints (inclusive membership):
        // mean = 12e6 / 3 = 4e6 exactly, peak = 6e6 exactly.
        let opportunities =
            opportunities_from_windows("sc", "gs", 2.5, &[window(0.0, 120.0)], &series, 1.0e6);
        assert_eq!(opportunities.len(), 1);
        let opportunity = &opportunities[0];
        assert_eq!(opportunity.spacecraft_id, "sc");
        assert_eq!(opportunity.station_id, "gs");
        assert_eq!(opportunity.priority.to_bits(), 2.5_f64.to_bits());
        assert_eq!(opportunity.start_et_s.to_bits(), 0.0_f64.to_bits());
        assert_eq!(opportunity.end_et_s.to_bits(), 120.0_f64.to_bits());
        assert_eq!(opportunity.mean_rate_bps.to_bits(), 4.0e6_f64.to_bits());
        assert_eq!(opportunity.peak_rate_bps.to_bits(), 6.0e6_f64.to_bits());

        // (b) Modem absent everywhere: the fallback rate is used for mean
        // AND peak bit-exactly.
        let series_no_modem = [sample(0.0, None), sample(60.0, None), sample(120.0, None)];
        let opportunities = opportunities_from_windows(
            "sc",
            "gs",
            1.0,
            &[window(0.0, 120.0)],
            &series_no_modem,
            3.0e6,
        );
        assert_eq!(
            opportunities[0].mean_rate_bps.to_bits(),
            3.0e6_f64.to_bits()
        );
        assert_eq!(
            opportunities[0].peak_rate_bps.to_bits(),
            3.0e6_f64.to_bits()
        );

        // (c) Zero-sample window between grid points with an EXACT tie:
        // window [80, 100] has midpoint 90, equidistant (30 s) from the
        // samples at 60 and 120 — the EARLIER sample (rate 4e6) wins.
        let opportunities =
            opportunities_from_windows("sc", "gs", 1.0, &[window(80.0, 100.0)], &series, 1.0e6);
        assert_eq!(
            opportunities[0].mean_rate_bps.to_bits(),
            4.0e6_f64.to_bits()
        );
        assert_eq!(
            opportunities[0].peak_rate_bps.to_bits(),
            4.0e6_f64.to_bits()
        );

        // (c2) Non-tied zero-sample window picks the strictly nearest
        // sample: midpoint 75 is 15 s from t=60 and 45 s from t=120.
        let opportunities =
            opportunities_from_windows("sc", "gs", 1.0, &[window(70.0, 80.0)], &series, 1.0e6);
        assert_eq!(
            opportunities[0].mean_rate_bps.to_bits(),
            4.0e6_f64.to_bits()
        );
        assert_eq!(
            opportunities[0].peak_rate_bps.to_bits(),
            4.0e6_f64.to_bits()
        );

        // (d) Defensive guard: empty series alongside a window uses the
        // fallback for both mean and peak (never a panic).
        let opportunities =
            opportunities_from_windows("sc", "gs", 1.0, &[window(0.0, 120.0)], &[], 5.0e5);
        assert_eq!(
            opportunities[0].mean_rate_bps.to_bits(),
            5.0e5_f64.to_bits()
        );
        assert_eq!(
            opportunities[0].peak_rate_bps.to_bits(),
            5.0e5_f64.to_bits()
        );
    }

    /// The one-ulp FP guard: identical NON-DYADIC in-window rates (the
    /// common high-margin modem case — every sample clamps to the same
    /// BER-curve plateau, and MODCOD spectral efficiencies are
    /// non-dyadic) make the repeated-add mean round one ulp above the
    /// `f64::max` peak; the frozen derivation clamps the mean to the
    /// peak so the produced opportunity still satisfies its
    /// `mean <= peak` validation invariant.
    #[test]
    fn mean_clamped_to_peak_for_identical_nondyadic_rates() {
        // A realistic symbol-rate-times-efficiency product, chosen so
        // that summing it 7 times and dividing by 7 rounds UP one ulp
        // (verified: naive mean = 4999998.720930218 > rate =
        // 4999998.720930217).
        let rate_bps = 4_999_998.720_930_217_f64;
        let naive_mean = {
            let mut sum = 0.0_f64;
            for _ in 0..7 {
                sum += rate_bps;
            }
            sum / 7.0
        };
        assert!(
            naive_mean > rate_bps,
            "fixture must exhibit the one-ulp flip: {naive_mean} vs {rate_bps}"
        );

        let series: Vec<ContactSamplePoint> = (0..7)
            .map(|i| sample(60.0 * i as f64, Some(rate_bps)))
            .collect();
        let opportunities =
            opportunities_from_windows("sc", "gs", 1.0, &[window(0.0, 360.0)], &series, 1.0e6);
        assert_eq!(opportunities.len(), 1);
        let opportunity = &opportunities[0];
        assert!(
            opportunity.mean_rate_bps <= opportunity.peak_rate_bps,
            "mean ({}) must not exceed peak ({})",
            opportunity.mean_rate_bps,
            opportunity.peak_rate_bps
        );
        // The clamp lands exactly on the peak (bit-exact).
        assert_eq!(opportunity.mean_rate_bps.to_bits(), rate_bps.to_bits());
        assert_eq!(opportunity.peak_rate_bps.to_bits(), rate_bps.to_bits());
        // The produced opportunity passes its own validation (the
        // scheduler rejects the whole schedule otherwise).
        opportunity
            .validate()
            .expect("clamped opportunity must validate");
    }

    // -----------------------------------------------------------------
    // Engine-backed fixtures (the contacts.rs cfg(test) idiom:
    // IdentitySpice + the analytic straight-line flyby)
    // -----------------------------------------------------------------

    fn identity6() -> [[f64; 6]; 6] {
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        m
    }

    /// SPICE stub whose body-fixed rotation is the identity, so ECEF
    /// equals J2000 and the topocentric geometry has a closed-form
    /// oracle.
    struct IdentitySpice;
    impl SpiceBackend for IdentitySpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
            Ok("IAU_EARTH".to_string())
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            unimplemented!()
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok(identity6())
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    const GROUND_FREQUENCY_HZ: f64 = 7.15e9;
    const GROUND_POWER_W: f64 = 100.0;
    const GROUND_PEAK_GAIN_DBI: f64 = 60.0;
    const GROUND_TEMP_K: f64 = 100.0;
    const SC_FREQUENCY_HZ: f64 = 8.425e9;
    const SC_POWER_W: f64 = 20.0;
    const SC_LINE_LOSS_DB: f64 = 1.5;
    const SC_PEAK_GAIN_DBI: f64 = 40.0;
    const BIT_RATE_BPS: f64 = 2.0e6;
    const REQUIRED_EBN0_DB: f64 = 4.4;

    /// Flyby geometry: `y(t) = FLYBY_Y0 + FLYBY_VY * t` km with the
    /// spacecraft pinned 1000 km above the station under the identity
    /// rotation.
    const FLYBY_Y0_KM: f64 = -3000.0;
    const FLYBY_VY_KM_S: f64 = 5.0;

    fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad,
        }
    }

    fn ground_terminal_with_mask(min_elevation_deg: f64) -> GroundTerminalSpec {
        let station =
            GroundStationSpec::new("gs", 0.0, 0.0, 0.0, min_elevation_deg, "earth", 6378.137)
                .expect("test ground station should be valid");
        GroundTerminalSpec::new(station)
            .with_antennas(vec![
                AntennaSpec::new(
                    "dish",
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    gaussian(GROUND_PEAK_GAIN_DBI, 0.01),
                    Polarization::Rhcp,
                )
                .expect("ground antenna should build"),
            ])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("gs-tx", GROUND_FREQUENCY_HZ, GROUND_POWER_W, 0.0, "dish")
                    .expect("ground transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "gs-rx",
                    "dish",
                    ReceiverNoise::SystemNoiseTemperature {
                        temp_k: GROUND_TEMP_K,
                    },
                    0.0,
                )
                .expect("ground receiver should build"),
            ])
            .expect("receivers should validate")
    }

    fn spacecraft_subsystem() -> CommsSubsystem {
        CommsSubsystem::new()
            .with_antennas(vec![
                AntennaSpec::new(
                    "hga",
                    [0.0, 0.0, 1.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    gaussian(SC_PEAK_GAIN_DBI, 0.02),
                    Polarization::Rhcp,
                )
                .expect("spacecraft antenna should build"),
            ])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("sc-tx", SC_FREQUENCY_HZ, SC_POWER_W, SC_LINE_LOSS_DB, "hga")
                    .expect("spacecraft transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "sc-rx",
                    "hga",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                    0.5,
                )
                .expect("spacecraft receiver should build"),
            ])
            .expect("receivers should validate")
    }

    /// Earth-centered J2000 trajectory with a knot every 60 s holding
    /// the straight-line flyby `[7378.137, y0 + vy*t, 0]` km (linear
    /// resampling reproduces a linear path exactly).
    fn flyby_trajectory() -> Trajectory {
        let n_knots = (1200.0_f64 / 60.0) as usize;
        let times: Vec<f64> = (0..=n_knots).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for &t in &times {
            states.extend_from_slice(&[
                7378.137,
                FLYBY_Y0_KM + FLYBY_VY_KM_S * t,
                0.0,
                0.0,
                FLYBY_VY_KM_S,
                0.0,
            ]);
        }
        let frame = Frame {
            origin: FrameOrigin::CentralBody("earth".into()),
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        };
        let meta = TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: times.len(),
            rejected_steps: 0,
        };
        Trajectory::new(
            times,
            states,
            6,
            frame,
            UnitSystem::DimensionalKm,
            meta,
            None,
        )
        .expect("fixture trajectory should build")
    }

    /// C4 modem fixture: the 4-rung DVB-S2 ladder under
    /// threshold-hysteresis ACM (mirrors the contacts.rs test fixture),
    /// so `achieved_info_rate_bps` is present and rung-dependent.
    fn modem_config() -> ModemConfig {
        ModemConfig {
            symbol_rate_hz: 5.0e6,
            modcod_ids: [
                "dvbs2-qpsk-1/2",
                "dvbs2-qpsk-3/4",
                "dvbs2-8psk-3/4",
                "dvbs2-16apsk-3/4",
            ]
            .iter()
            .map(|id| id.to_string())
            .collect(),
            acm: AcmConfig::ThresholdHysteresis {
                up_threshold_db: 3.0,
                down_threshold_db: -1.0,
                initial_modcod_id: None,
            },
        }
    }

    /// Flyby downlink with a hugely negative closure threshold (the link
    /// gate never binds), so the windows equal the elevation-only
    /// windows and are guaranteed non-empty.
    fn flyby_contact_request(min_elevation_deg: f64, with_modem: bool) -> ContactRequest {
        ContactRequest {
            link: LinkBudgetRequest {
                trajectory: flyby_trajectory(),
                terminal: ground_terminal_with_mask(min_elevation_deg),
                spacecraft_comms: spacecraft_subsystem(),
                direction: LinkDirection::Downlink,
                transmitter: "sc-tx".to_string(),
                receiver: "gs-rx".to_string(),
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: REQUIRED_EBN0_DB,
                time_span: (0.0, 1200.0),
                sample_step_s: 60.0,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                central_mu_km3_s2: 0.0,
                modem: with_modem.then(modem_config),
            },
            closure_threshold_db: -1.0e6,
            access_config: AccessConfig::default(),
            attitude: None,
        }
    }

    fn item(spacecraft_id: &str, priority: f64, request: ContactRequest) -> ContactBatchItem {
        ContactBatchItem {
            spacecraft_id: spacecraft_id.to_string(),
            priority,
            request,
        }
    }

    // -----------------------------------------------------------------
    // Batch guards (no engine work)
    // -----------------------------------------------------------------

    #[test]
    fn batch_empty_returns_immediately() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let resp = ContactBatchService::run(Vec::new(), ctx).expect("empty batch should succeed");
        assert!(resp.results.is_empty());
        assert_eq!(resp.wall_time_ms, 0);
    }

    #[test]
    fn batch_rejects_oversized() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let items =
            vec![item("sc", 1.0, flyby_contact_request(30.0, false)); MAX_CONTACT_BATCH_SIZE + 1];
        let err = ContactBatchService::run(items, ctx).expect_err("oversized batch should fail");
        assert!(err.to_string().contains("exceeds the supported limit"));
    }

    #[test]
    fn batch_rejects_zero_parallelism_even_when_empty() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let error = ContactBatchService::run_with_parallelism(vec![], ctx, Some(0))
            .expect_err("zero parallelism must be rejected before the empty fast path");
        assert!(error.to_string().contains("max_threads"));
    }

    // -----------------------------------------------------------------
    // Engine-backed batch behavior
    // -----------------------------------------------------------------

    #[test]
    fn batch_preserves_order_and_isolates_failures() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);

        // The middle item fails request validation (non-finite closure
        // threshold); its failure must not abort the batch.
        let mut bad_request = flyby_contact_request(30.0, false);
        bad_request.closure_threshold_db = f64::NAN;

        let items = vec![
            item("sc-0", 1.0, flyby_contact_request(30.0, false)),
            item("sc-1", 2.0, bad_request),
            item("sc-2", 3.0, flyby_contact_request(45.0, false)),
        ];
        let resp = ContactBatchService::run(items, ctx).expect("batch should succeed");

        assert_eq!(resp.results.len(), 3);
        assert_eq!(resp.success_count(), 2);
        assert_eq!(resp.failure_count(), 1);
        assert!(resp.results[1].is_err(), "middle item should fail");
        for (index, expected_id) in [(0_usize, "sc-0"), (2_usize, "sc-2")] {
            match &resp.results[index] {
                ContactBatchItemResult::Ok(r) => {
                    assert_eq!(r.spacecraft_id, expected_id, "item {index} spacecraft id");
                    assert_eq!(r.station_id, "gs", "item {index} station id");
                }
                ContactBatchItemResult::Err(e) => panic!("item {index} should succeed: {e}"),
            }
        }
    }

    #[test]
    fn sequential_matches_parallel_bit_identically() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);

        let make_items = || {
            vec![
                item("sc-0", 1.5, flyby_contact_request(30.0, true)),
                item("sc-1", 2.5, flyby_contact_request(45.0, true)),
            ]
        };

        let seq = ContactBatchService::run_with_parallelism(make_items(), ctx.clone(), Some(1))
            .expect("sequential batch should succeed");
        let par = ContactBatchService::run_with_parallelism(make_items(), ctx, None)
            .expect("parallel batch should succeed");

        assert_eq!(seq.results.len(), par.results.len());
        assert_eq!(seq.success_count(), 2);
        assert_eq!(par.success_count(), 2);
        for (i, (s, p)) in seq.results.iter().zip(par.results.iter()).enumerate() {
            let (s, p) = match (s, p) {
                (ContactBatchItemResult::Ok(s), ContactBatchItemResult::Ok(p)) => (s, p),
                _ => panic!("item {i} should succeed on both runs"),
            };
            assert_eq!(s.spacecraft_id, p.spacecraft_id, "item {i} spacecraft id");
            assert_eq!(s.station_id, p.station_id, "item {i} station id");
            assert_eq!(s.opportunities.len(), p.opportunities.len(), "item {i}");
            assert!(
                !s.opportunities.is_empty(),
                "item {i} should produce opportunities"
            );
            for (j, (a, b)) in s
                .opportunities
                .iter()
                .zip(p.opportunities.iter())
                .enumerate()
            {
                assert_eq!(a.spacecraft_id, b.spacecraft_id, "item {i} opportunity {j}");
                assert_eq!(a.station_id, b.station_id, "item {i} opportunity {j}");
                assert_eq!(
                    a.start_et_s.to_bits(),
                    b.start_et_s.to_bits(),
                    "item {i} opportunity {j} start"
                );
                assert_eq!(
                    a.end_et_s.to_bits(),
                    b.end_et_s.to_bits(),
                    "item {i} opportunity {j} end"
                );
                assert_eq!(
                    a.mean_rate_bps.to_bits(),
                    b.mean_rate_bps.to_bits(),
                    "item {i} opportunity {j} mean"
                );
                assert_eq!(
                    a.peak_rate_bps.to_bits(),
                    b.peak_rate_bps.to_bits(),
                    "item {i} opportunity {j} peak"
                );
                assert_eq!(
                    a.priority.to_bits(),
                    b.priority.to_bits(),
                    "item {i} opportunity {j} priority"
                );
            }
        }
    }

    #[test]
    fn engine_item_produces_expected_opportunities() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);

        let resp = ContactBatchService::run(
            vec![item("sc", 4.0, flyby_contact_request(30.0, true))],
            ctx.clone(),
        )
        .expect("batch should succeed");
        let response = match &resp.results[0] {
            ContactBatchItemResult::Ok(r) => r,
            ContactBatchItemResult::Err(e) => panic!("item should succeed: {e}"),
        };
        assert_eq!(response.spacecraft_id, "sc");
        assert_eq!(response.station_id, "gs");
        assert!(!response.opportunities.is_empty());

        // Direct oracle: run the IDENTICAL request through the contact
        // service and recompute mean/peak through the same FROZEN
        // membership rule (inclusive endpoints, plain sum / count
        // clamped to the peak, f64::max fold).
        let direct = ContactService::compute(flyby_contact_request(30.0, true), &[], ctx)
            .expect("direct compute should succeed");
        assert_eq!(response.opportunities.len(), direct.windows.len());
        for (i, (opportunity, window)) in response
            .opportunities
            .iter()
            .zip(direct.windows.iter())
            .enumerate()
        {
            assert_eq!(
                opportunity.start_et_s.to_bits(),
                window.start_epoch_et().to_bits(),
                "opportunity {i} start"
            );
            assert_eq!(
                opportunity.end_et_s.to_bits(),
                window.end_epoch_et().to_bits(),
                "opportunity {i} end"
            );
            assert_eq!(opportunity.priority.to_bits(), 4.0_f64.to_bits());

            let rates: Vec<f64> = direct
                .series
                .iter()
                .filter(|s| {
                    s.t_et_s >= window.start_epoch_et() && s.t_et_s <= window.end_epoch_et()
                })
                .map(|s| s.achieved_info_rate_bps.unwrap_or(BIT_RATE_BPS))
                .collect();
            assert!(
                !rates.is_empty(),
                "window {i} should contain series samples"
            );
            let peak = rates.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let mean = (rates.iter().sum::<f64>() / rates.len() as f64).min(peak);
            assert_eq!(
                opportunity.mean_rate_bps.to_bits(),
                mean.to_bits(),
                "opportunity {i} mean"
            );
            assert_eq!(
                opportunity.peak_rate_bps.to_bits(),
                peak.to_bits(),
                "opportunity {i} peak"
            );
        }
    }
}
