//! Transparent-transponder relay contact computation (C5, plan
//! APPLICATION layer): per-leg contact results plus end-to-end windows
//! under the FROZEN closure convention, and an end-to-end series
//! composed with the single-home
//! `comms::link::units::combined_cn0_dbhz`
//! (`1/(c/n0)_total = sum over legs of 1/(c/n0)_leg`, linear domain).
//!
//! FROZEN conventions restated: every leg is unidirectional (uplink =
//! ground to space, downlink = space to ground, crosslink = space to
//! space); `margin_db = achieved - required` and the access switching
//! function is `g = closure_threshold_db - margin_db` with `g < 0` =
//! access; Doppler `f_rx = f_tx * (1 - range_rate/c)` with positive
//! range rate = opening; time is TDB `et` seconds past J2000; all dB
//! arithmetic via the single-home helpers in `comms/link/units.rs`.
//! Fully deterministic (no RNG): bit-identical replay is a test
//! invariant.
//!
//! End-to-end window semantics (the FROZEN margin rule applies to the
//! COMPOSED margin): the end-to-end windows are the INTERSECTION of the
//! per-leg closed windows (`comms::intervals` — the geometry-and-
//! per-leg-closure envelope) further intersected with the Brent-refined
//! closed intervals of the composed transparent-transponder margin
//! (`margin_db >= closure_threshold_db`, switching function
//! `g = closure_threshold_db - margin_db`). Combining two equal closing
//! legs costs exactly `10*log10(2)` dB, so the per-leg intersection
//! alone would report windows whose composed margin sits BELOW the
//! threshold; the composed-margin gate guarantees every instant inside
//! an end-to-end window is closed end to end (up to the Brent edge
//! tolerance). Composed closure implies per-leg closure (the composed
//! C/N0 is strictly below every leg's), so the gate never loses a
//! genuinely closed instant.

use crate::{
    analysis::{
        access::{
            AccessConfig, AccessConstraint, AccessPass, OcclusionConstraint, StateProvider,
            switching::find_switching_windows,
        },
        budget::SampleGrid,
    },
    comms::{
        constraints::LinkClosureConstraint,
        contacts::{ContactRequest, ContactResult, ContactService},
        crosslink::{CrosslinkContactRequest, CrosslinkContactResult, CrosslinkContactService},
        input_budget::CommsInputBudget,
        intervals::{intersect_all, intersect_windows},
        link::{
            budget::LinkDirection,
            units::{combined_cn0_dbhz, db},
        },
        network::{
            link::{LinkEnd, LinkSpec},
            relay::RelayPath,
        },
    },
    mission::scenario::BodyRegistryKey,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::{Validatable, Validated},
    },
};

/// Validated-input request for one end-to-end relay contact search: a
/// bent-pipe [`RelayPath`] plus occlusion geometry, the closure
/// threshold, the evaluation span/step, and access-engine tuning.
#[derive(Debug, Clone)]
pub struct RelayContactRequest {
    /// The bent-pipe relay path (legs in signal order, one named
    /// transponder per intermediate spacecraft).
    pub path: RelayPath,
    /// Bodies that occlude the line of sight on the crosslink legs
    /// (applied to EVERY crosslink leg); an empty list means the geometry
    /// is never blocked.
    pub occluders: Vec<BodyRegistryKey>,
    /// Grazing altitude added to each occluder radius, km (line-of-sight
    /// skimming margin).
    pub skimming_altitude_km: f64,
    /// Closure threshold, dB: the end-to-end link closes iff
    /// `margin_db >= closure_threshold_db` (FROZEN margin sign; switching
    /// function `g = closure_threshold_db - margin_db`, `g < 0` = access).
    pub closure_threshold_db: f64,
    /// Absolute `(start_et_s, end_et_s)` evaluation span, TDB seconds.
    pub time_span: (f64, f64),
    /// Sample step, seconds (strictly positive).
    pub sample_step_s: f64,
    /// Two-body gravitational parameter `mu` about the trajectory frame
    /// center used for the analytic Doppler-rate acceleration, km^3/s^2;
    /// `0.0` means force-free.
    pub central_mu_km3_s2: f64,
    /// Root-finder / TCA tuning forwarded to the access engine.
    pub access_config: AccessConfig,
}

impl Validatable for RelayContactRequest {
    /// Validate the request: the path (already validated by construction
    /// of [`RelayPath`], re-run defensively), the closure threshold, the
    /// access-engine tuning, the occlusion/Doppler-model scalars, and the
    /// span/step numeric bounds. Catalog-backed occluders are resolved by
    /// [`RelayContactService::compute`] against its caller-supplied context.
    ///
    /// Leg-level span containment and sample caps are DELEGATED to the
    /// per-leg sub-request validations inside
    /// [`RelayContactService::compute`]: [`ContactRequest`] and
    /// [`CrosslinkContactRequest`] validate at their own boundaries, and
    /// compute validates EVERY leg's sub-request before running any of
    /// them — errors still surface before any windows are computed.
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        CommsInputBudget
            .validate_relay_path_shape(self.path.legs().len(), self.path.transponders().len())?;
        crate::analysis::budget::validate_occluder_count(self.occluders.len())?;
        // (a) The path (constructed valid; re-run at the service
        //     boundary).
        self.path.validate()?;

        // (b) Closure threshold must be finite (the FROZEN switching
        //     function g = closure_threshold_db - margin_db must stay
        //     meaningful for Brent).
        if !self.closure_threshold_db.is_finite() {
            return Err(LeibnizError::validation(format!(
                "relay request closure_threshold_db must be finite, got {}",
                self.closure_threshold_db
            )));
        }

        // (c) Shared access-engine tuning, including A02's upper iteration
        //     bound. No relay-specific partial validation is permitted.
        self.access_config.validate()?;

        // (d) Skimming altitude: finite and non-negative.
        if !self.skimming_altitude_km.is_finite() || self.skimming_altitude_km < 0.0 {
            return Err(LeibnizError::validation(format!(
                "relay request skimming_altitude_km must be finite and >= 0, got {}",
                self.skimming_altitude_km
            )));
        }

        // (e) Doppler-rate acceleration model: `mu` must be finite and
        //     non-negative (`0.0` = force-free).
        if !self.central_mu_km3_s2.is_finite() || self.central_mu_km3_s2 < 0.0 {
            return Err(LeibnizError::validation(format!(
                "relay request central_mu_km3_s2 must be finite and >= 0, got {}",
                self.central_mu_km3_s2
            )));
        }

        // (f) Time span and step numeric bounds (containment per leg is
        //     delegated, see above).
        let (start, end) = self.time_span;
        if !start.is_finite() || !end.is_finite() || start >= end {
            return Err(LeibnizError::validation(format!(
                "relay request time_span ({start}, {end}) must have finite endpoints with start \
                 strictly less than end"
            )));
        }
        if !self.sample_step_s.is_finite() || self.sample_step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "relay request sample_step_s must be finite and > 0, got {}",
                self.sample_step_s
            )));
        }
        let sample_grid = SampleGrid::new(self.time_span, self.sample_step_s)?;
        let crosslink_leg_count =
            self.path
                .legs()
                .iter()
                .try_fold(0usize, |count, leg| -> LeibnizResult<usize> {
                    Ok(count + usize::from(leg.direction()? == LinkDirection::Crosslink))
                })?;
        CommsInputBudget.validate_relay_execution(
            self.path.legs().len(),
            crosslink_leg_count,
            self.occluders.len(),
            sample_grid.sample_count(),
        )?;

        Ok(Validated::new(self))
    }
}

/// One relay leg's contact result: a ground leg (uplink/downlink through
/// the C2 contact engine) or a crosslink leg (C5 ISL engine).
#[derive(Debug, Clone)]
pub enum RelayLegContact {
    /// Ground leg (uplink or downlink): the C2 contact result.
    Ground(ContactResult),
    /// Crosslink leg (space to space): the C5 crosslink contact result.
    Crosslink(CrosslinkContactResult),
}

/// One evaluated end-to-end sample instant of the relay series: the
/// transparent-transponder composed chain values and feasibility flags.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayEndToEndSample {
    /// Sample time, absolute `et` seconds (TDB past J2000).
    pub t_et_s: f64,
    /// End-to-end C/N0, dB-Hz (transparent-transponder composition via
    /// the single-home `combined_cn0_dbhz`). Per-leg C/N0 values are
    /// recovered by the exact algebraic inversion of the frozen chain
    /// tail (`cn0 = margin + required + db(rate)`), which introduces at
    /// most a few ulp vs the unexposed per-leg breakdown C/N0
    /// (`ContactSamplePoint` deliberately stays frozen — no new field on
    /// the C2/C4 types).
    pub cn0_dbhz: f64,
    /// End-to-end Eb/N0, dB.
    pub ebn0_db: f64,
    /// End-to-end margin, dB (FROZEN sign: `margin_db = achieved -
    /// required`).
    pub margin_db: f64,
    /// Whether the end-to-end link closes at this instant
    /// (`margin_db >= closure_threshold_db` — the pure RF flag; the
    /// end-to-end windows gate on the SAME composed margin, so samples
    /// inside a window are closed).
    pub closed: bool,
    /// Whether EVERY leg is geometrically feasible at this instant: every
    /// ground-leg sample is above its station mask AND every
    /// crosslink-leg sample is not occluded. When false, the composed
    /// chain values on this row are physically meaningless (the C1
    /// self-describing-row convention).
    pub all_legs_feasible: bool,
}

/// The relay contact search result: per-leg contacts, end-to-end
/// windows under the FROZEN closure convention, and the composed
/// end-to-end series (samples in strictly increasing time order).
#[derive(Debug, Clone)]
pub struct RelayContactResult {
    /// Per-leg contact results, in signal order (matching
    /// `RelayPath::legs`).
    pub legs: Vec<RelayLegContact>,
    /// End-to-end windows: the intersection of every leg's windows (AND
    /// across legs via `comms::intervals` — geometry AND per-leg
    /// closure) further gated on the composed transparent-transponder
    /// margin (`margin_db >= closure_threshold_db`, Brent-refined
    /// edges): every instant inside a window closes END TO END.
    pub end_to_end_windows: Vec<AccessPass>,
    /// The composed end-to-end per-sample series.
    pub series: Vec<RelayEndToEndSample>,
}

/// One built-and-validated per-leg sub-request, dispatched by leg
/// direction (module-private).
enum LegRequest {
    /// Uplink/downlink leg through the C2 contact engine.
    Ground(ContactRequest),
    /// Space-to-space leg through the C5 crosslink engine.
    Crosslink(CrosslinkContactRequest),
}

/// The number of samples in a leg's series.
fn leg_series_len(leg: &RelayLegContact) -> usize {
    match leg {
        RelayLegContact::Ground(result) => result.series.len(),
        RelayLegContact::Crosslink(result) => result.series.len(),
    }
}

/// `(t_et_s, margin_db, feasible)` of sample `i` of a leg — feasible
/// means above the station mask (ground legs) / not occluded (crosslink
/// legs).
fn leg_sample(leg: &RelayLegContact, i: usize) -> (f64, f64, bool) {
    match leg {
        RelayLegContact::Ground(result) => {
            let sample = &result.series[i];
            (sample.t_et_s, sample.margin_db, sample.above_min_elevation)
        }
        RelayLegContact::Crosslink(result) => {
            let sample = &result.series[i];
            (sample.t_et_s, sample.margin_db, !sample.occluded)
        }
    }
}

/// The windows of a leg's contact result.
fn leg_windows(leg: &RelayLegContact) -> &[AccessPass] {
    match leg {
        RelayLegContact::Ground(result) => &result.windows,
        RelayLegContact::Crosslink(result) => &result.windows,
    }
}

/// Keep the relay composition boundary free of numeric sentinels. Per-leg
/// services guarantee finite samples, but recovering and combining C/N0 adds
/// new arithmetic that can still overflow for extreme finite inputs.
fn finite_relay_value(label: &str, value: f64, epoch_et: f64) -> LeibnizResult<f64> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(LeibnizError::runtime(format!(
            "relay {label} is non-finite ({value}) at epoch {epoch_et}"
        )))
    }
}

/// One leg's CONTINUOUS margin evaluator (module-private): the SAME
/// budget + [`LinkClosureConstraint`] machinery the per-leg engines
/// Brent-refine their windows against, evaluated at arbitrary `t` so
/// the composed end-to-end margin can be refined consistently with the
/// per-leg edges.
struct LegMarginEvaluator<'a> {
    /// The threshold the constraint was built with:
    /// `margin_db = closure_threshold_db - g` inverts the FROZEN
    /// switching function exactly.
    closure_threshold_db: f64,
    /// The leg's link-closure switching function (the leg's
    /// `rf_propagation` model on ground legs — the same model the
    /// per-leg window engine refines against; free space on crosslink
    /// legs, the FROZEN v1 crosslink rule).
    constraint: LinkClosureConstraint,
    /// Observer provider: the spacecraft trajectory on ground legs, the
    /// TRANSMIT trajectory on crosslink legs (the per-leg engine
    /// pairings).
    observer: &'a dyn StateProvider,
    /// Target provider: the ground station on ground legs (the
    /// ground-anchored end the atmospheric model needs), the RECEIVE
    /// trajectory on crosslink legs.
    target: &'a dyn StateProvider,
}

impl<'a> LegMarginEvaluator<'a> {
    /// Build the evaluator for one leg (the leg already passed
    /// `LinkSpec::validate` through the request's path validation).
    fn build(leg: &'a LinkSpec, closure_threshold_db: f64) -> LeibnizResult<Self> {
        let budget = leg.budget()?;
        let constraint = LinkClosureConstraint::new(budget, closure_threshold_db)?;
        match (&leg.tx, &leg.rx) {
            // Ground leg (uplink or downlink): observer = the spacecraft
            // trajectory, target = the station — the ContactService
            // `compute_access` pairing, with the leg's RF propagation
            // model on the gate.
            (
                LinkEnd::GroundTerminal { terminal },
                LinkEnd::SpacecraftAntenna { trajectory, .. },
            )
            | (
                LinkEnd::SpacecraftAntenna { trajectory, .. },
                LinkEnd::GroundTerminal { terminal },
            ) => Ok(Self {
                closure_threshold_db,
                constraint: constraint.with_rf_propagation(leg.rf_propagation)?,
                observer: trajectory,
                target: terminal.station(),
            }),
            // Crosslink leg: observer = the transmit end, target = the
            // receive end — the CrosslinkContactService pairing
            // (`FreeSpaceOnly` is already the constraint default and the
            // FROZEN v1 crosslink rule).
            (
                LinkEnd::SpacecraftAntenna {
                    trajectory: tx_trajectory,
                    ..
                },
                LinkEnd::SpacecraftAntenna {
                    trajectory: rx_trajectory,
                    ..
                },
            ) => Ok(Self {
                closure_threshold_db,
                constraint,
                observer: tx_trajectory,
                target: rx_trajectory,
            }),
            // Defensive: ground-to-ground legs are rejected by
            // `LinkSpec::validate` long before compute.
            (LinkEnd::GroundTerminal { .. }, LinkEnd::GroundTerminal { .. }) => {
                Err(LeibnizError::validation(
                    "relay leg has a ground terminal at both ends; ground-to-ground legs are \
                     not supported",
                ))
            }
        }
    }

    /// The leg margin at `t` (dB, FROZEN sign): `closure_threshold_db -
    /// g(t)`, inverting the switching function exactly. Provider and
    /// constraint failures are propagated.
    fn margin_db_at(&self, t_et_s: f64, ctx: &Context<'_>) -> LeibnizResult<f64> {
        let observer = self.observer.state_at(t_et_s, ctx).map_err(|error| {
            LeibnizError::runtime(format!(
                "relay observer state provider failed at epoch {t_et_s}: {error}"
            ))
        })?;
        let target = self.target.state_at(t_et_s, ctx).map_err(|error| {
            LeibnizError::runtime(format!(
                "relay target state provider failed at epoch {t_et_s}: {error}"
            ))
        })?;
        let g = self.constraint.g(t_et_s, &observer, &target, ctx)?;
        finite_relay_value("leg margin", self.closure_threshold_db - g, t_et_s)
    }
}

fn composed_switching_value(
    epoch_et: f64,
    evaluators: &[LegMarginEvaluator<'_>],
    closure_threshold_db: f64,
    required_ebn0_db: f64,
    rate_db: f64,
    ctx: &Context<'_>,
) -> LeibnizResult<f64> {
    let leg_cn0_dbhz = evaluators
        .iter()
        .map(|leg| {
            let margin_db = leg.margin_db_at(epoch_et, ctx)?;
            finite_relay_value(
                "recovered leg C/N0",
                margin_db + required_ebn0_db + rate_db,
                epoch_et,
            )
        })
        .collect::<LeibnizResult<Vec<_>>>()?;
    let cn0_dbhz = finite_relay_value("composed C/N0", combined_cn0_dbhz(&leg_cn0_dbhz), epoch_et)?;
    let ebn0_db = finite_relay_value("composed Eb/N0", cn0_dbhz - rate_db, epoch_et)?;
    let margin_db = finite_relay_value("composed margin", ebn0_db - required_ebn0_db, epoch_et)?;
    finite_relay_value(
        "composed switching value",
        closure_threshold_db - margin_db,
        epoch_et,
    )
}

/// Application service computing end-to-end bent-pipe relay contacts:
/// per-leg windows/series, their intersection, and the
/// transparent-transponder composed chain.
pub struct RelayContactService;

impl RelayContactService {
    /// Validate the request, compute every leg's contact result, then
    /// derive the end-to-end windows (per-leg window intersection gated
    /// on the composed margin — the FROZEN closure convention applied
    /// end to end) and compose the end-to-end series through the
    /// single-home `combined_cn0_dbhz`.
    ///
    /// Every per-leg sub-request is built and validated at its own
    /// boundary BEFORE any leg runs, so leg-level errors (span
    /// containment, sample caps) surface before any windows are
    /// computed.
    pub fn compute(
        request: RelayContactRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<RelayContactResult> {
        run_observed("comms.relay", || {
            let request = request.validate()?.into_inner();
            let sample_grid = SampleGrid::new(request.time_span, request.sample_step_s)?;
            let access_config = request.access_config.validate()?;

            // Resolve even for an all-ground path: those legs do not consume
            // occluders, but an unknown caller-supplied identity must still
            // fail loudly instead of being silently discarded.
            OcclusionConstraint::validate_bodies_in(&request.occluders, &ctx)?;

            // (1) Build EVERY per-leg sub-request by leg direction and
            //     validate each at its own boundary first (delegated
            //     leg-level validation; errors surface before any windows
            //     are computed).
            let mut leg_requests = Vec::with_capacity(request.path.legs().len());
            for (i, leg) in request.path.legs().iter().enumerate() {
                let leg_request = match leg.direction()? {
                    LinkDirection::Uplink | LinkDirection::Downlink => {
                        let contact_request = ContactRequest {
                            link: leg.to_link_budget_request(
                                request.time_span,
                                request.sample_step_s,
                                request.central_mu_km3_s2,
                            )?,
                            closure_threshold_db: request.closure_threshold_db,
                            access_config: request.access_config.clone(),
                            // Relay ground legs stay ideal pointing (frozen v1).
                            attitude: None,
                        };
                        LegRequest::Ground(
                            contact_request
                                .validate()
                                .map_err(|e| {
                                    LeibnizError::validation(format!("relay path leg {i}: {e}"))
                                })?
                                .into_inner(),
                        )
                    }
                    LinkDirection::Crosslink => {
                        let crosslink_request = CrosslinkContactRequest {
                            link: leg.clone(),
                            occluders: request.occluders.clone(),
                            skimming_altitude_km: request.skimming_altitude_km,
                            closure_threshold_db: request.closure_threshold_db,
                            time_span: request.time_span,
                            sample_step_s: request.sample_step_s,
                            central_mu_km3_s2: request.central_mu_km3_s2,
                            access_config: request.access_config.clone(),
                        };
                        LegRequest::Crosslink(
                            crosslink_request
                                .validate()
                                .map_err(|e| {
                                    LeibnizError::validation(format!("relay path leg {i}: {e}"))
                                })?
                                .into_inner(),
                        )
                    }
                };
                leg_requests.push(leg_request);
            }

            // (2) Run every leg through its own engine, in signal order.
            let mut legs = Vec::with_capacity(leg_requests.len());
            for leg_request in leg_requests {
                let contact = match leg_request {
                    LegRequest::Ground(contact_request) => RelayLegContact::Ground(
                        ContactService::compute(contact_request, &[], ctx.clone())?,
                    ),
                    LegRequest::Crosslink(crosslink_request) => RelayLegContact::Crosslink(
                        CrosslinkContactService::compute(crosslink_request, ctx.clone())?,
                    ),
                };
                legs.push(contact);
            }

            // The shared end-to-end rate/requirement (RelayPath rule 8:
            // bit-equal across legs; use the path's values).
            let bit_rate_bps = request.path.legs()[0].bit_rate_bps;
            let required_ebn0_db = request.path.legs()[0].required_ebn0_db;
            let rate_db = db(bit_rate_bps);

            // (3) End-to-end windows under the FROZEN closure convention
            //     (`margin_db >= closure_threshold_db`, `g = threshold -
            //     margin`), in two steps:
            //     (3a) the per-leg window intersection — the geometry-
            //          and-per-leg-closure envelope (composed closure
            //          implies per-leg closure, so no closed instant
            //          lies outside it);
            //     (3b) gate the envelope on the Brent-refined closed
            //          intervals of the COMPOSED transparent-transponder
            //          margin: two equal closing legs compose exactly
            //          10*log10(2) dB lower, so the envelope alone would
            //          report windows whose composed margin sits below
            //          the threshold at every sample.
            let per_leg_windows: Vec<Vec<AccessPass>> =
                legs.iter().map(|leg| leg_windows(leg).to_vec()).collect();
            let envelope = intersect_all(&per_leg_windows);

            // The continuous composed margin: per-leg margins through
            // the SAME budget/constraint machinery the per-leg engines
            // refine their windows against, composed EXACTLY like the
            // series below (leg C/N0 recovered through the frozen chain
            // tail, combined in the linear domain, converted back).
            let leg_margin_evaluators = request
                .path
                .legs()
                .iter()
                .map(|leg| LegMarginEvaluator::build(leg, request.closure_threshold_db))
                .collect::<LeibnizResult<Vec<_>>>()?;
            let composed_closed = find_switching_windows(
                sample_grid,
                &access_config,
                |point| {
                    composed_switching_value(
                        point.epoch_et(),
                        &leg_margin_evaluators,
                        request.closure_threshold_db,
                        required_ebn0_db,
                        rate_db,
                        &ctx,
                    )
                },
                |interval| Ok(AccessPass::interval_only(interval)),
            )?;
            // The intersection algebra intentionally clears characterization;
            // no leg TCA provenance survives an end-to-end interval change.
            let end_to_end_windows = intersect_windows(&envelope, &composed_closed);

            // (4) End-to-end series. Every leg shares (time_span,
            //     sample_step_s), so the deterministic grids are identical
            //     by the single-home `sample_count` contract — assert the
            //     lengths and per-sample times defensively.
            let n = leg_series_len(&legs[0]);
            for (k, leg) in legs.iter().enumerate() {
                let len = leg_series_len(leg);
                if len != n {
                    return Err(LeibnizError::runtime(format!(
                        "relay end-to-end series: leg {k} series length {len} differs from leg \
                         0's {n}; the shared deterministic sample grid contract was violated"
                    )));
                }
            }
            let mut leg_cn0_dbhz = vec![0.0_f64; legs.len()];
            let mut series = Vec::with_capacity(n);
            for i in 0..n {
                let (t_et_s, _, _) = leg_sample(&legs[0], i);
                let mut all_legs_feasible = true;
                for (k, leg) in legs.iter().enumerate() {
                    let (t_leg, margin_db, feasible) = leg_sample(leg, i);
                    if t_leg.to_bits() != t_et_s.to_bits() {
                        return Err(LeibnizError::runtime(format!(
                            "relay end-to-end series: sample {i} time {t_leg} of leg {k} is not \
                             bit-equal to leg 0's {t_et_s}; the shared deterministic sample grid \
                             contract was violated"
                        )));
                    }
                    // Recover the leg C/N0 by the EXACT algebraic
                    // inversion of the frozen chain tail
                    // (ebn0 = cn0 - db(rate), margin = ebn0 - required),
                    // at most a few ulp from the unexposed per-leg
                    // breakdown C/N0.
                    leg_cn0_dbhz[k] = finite_relay_value(
                        "recovered leg C/N0",
                        margin_db + required_ebn0_db + rate_db,
                        t_et_s,
                    )?;
                    all_legs_feasible &= feasible;
                }
                // Transparent-transponder composition in the LINEAR
                // domain through the single named helper, then back down
                // the frozen chain tail.
                let cn0_dbhz =
                    finite_relay_value("composed C/N0", combined_cn0_dbhz(&leg_cn0_dbhz), t_et_s)?;
                let ebn0_db = finite_relay_value("composed Eb/N0", cn0_dbhz - rate_db, t_et_s)?;
                let margin_db =
                    finite_relay_value("composed margin", ebn0_db - required_ebn0_db, t_et_s)?;
                series.push(RelayEndToEndSample {
                    t_et_s,
                    cn0_dbhz,
                    ebn0_db,
                    margin_db,
                    closed: margin_db >= request.closure_threshold_db,
                    all_legs_feasible,
                });
            }

            Ok(RelayContactResult {
                legs,
                end_to_end_windows,
                series,
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::coverage::station::GroundStationSpec,
        comms::{
            intervals::intersect_windows,
            link::{
                budget::{LinkBudget, LinkSample, fspl_db},
                pattern::GainPattern,
                units::undb,
            },
            network::{
                link::{LinkEnd, LinkSpec},
                terminal::GroundTerminalSpec,
            },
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
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec,
            TransmitterSpec, TransponderSpec,
        },
    };

    // -----------------------------------------------------------------
    // Per-module SpiceBackend stub (contacts.rs test idiom)
    // -----------------------------------------------------------------

    fn identity6() -> [[f64; 6]; 6] {
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        m
    }

    /// SPICE stub whose body-fixed rotation is the identity, so ECEF
    /// equals J2000 and the flyby geometry has closed forms.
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

    // -----------------------------------------------------------------
    // Fixtures: symmetric bent pipe over the analytic straight-line
    // flyby (both legs' budgets identical: equal powers/gains/noise/line
    // losses both directions, translation 0 so the carriers match —
    // allowed) plus asymmetric and crosslink variants.
    // -----------------------------------------------------------------

    /// One shared carrier both directions (translation 0.0 — allowed).
    const F_HZ: f64 = 8.425e9;
    const POWER_W: f64 = 20.0;
    const TX_LINE_LOSS_DB: f64 = 1.5;
    const PEAK_GAIN_DBI: f64 = 40.0;
    const TEMP_K: f64 = 300.0;
    const RX_LINE_LOSS_DB: f64 = 0.5;
    const BIT_RATE_BPS: f64 = 2.0e6;
    const REQUIRED_EBN0_DB: f64 = 4.4;
    const MASK_DEG: f64 = 30.0;

    /// Flyby geometry constants: `y(t) = FLYBY_Y0 + FLYBY_VY * t` km with
    /// the spacecraft x pinned 1000 km above the station under the
    /// identity rotation, so `range = sqrt(1000^2 + y^2)`.
    const FLYBY_Y0_KM: f64 = -3000.0;
    const FLYBY_VY_KM_S: f64 = 5.0;
    const FLYBY_ALT_KM: f64 = 1000.0;
    const SPAN: (f64, f64) = (0.0, 1200.0);
    const STEP_S: f64 = 60.0;

    /// `10*log10(2)`, the exact two-equal-leg combination cost (plan
    /// closed form).
    const TEN_LOG10_2_DB: f64 = 3.010_299_956_639_812;

    fn gaussian() -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi: PEAK_GAIN_DBI,
            half_power_beamwidth_rad: 0.02,
        }
    }

    fn antenna(name: &str) -> AntennaSpec {
        AntennaSpec::new(
            name,
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            gaussian(),
            Polarization::Rhcp,
        )
        .expect("antenna should build")
    }

    /// Ground terminal mirroring the relay chain (same gain/noise/line
    /// losses), with a parametric transmit power for the asymmetric
    /// fixtures.
    fn ground_terminal(tx_power_w: f64) -> GroundTerminalSpec {
        let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, MASK_DEG, "earth", 6378.137)
            .expect("test ground station should be valid");
        GroundTerminalSpec::new(station)
            .with_antennas(vec![antenna("dish")])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("gs-tx", F_HZ, tx_power_w, TX_LINE_LOSS_DB, "dish")
                    .expect("ground transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "gs-rx",
                    "dish",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: TEMP_K },
                    RX_LINE_LOSS_DB,
                )
                .expect("ground receiver should build"),
            ])
            .expect("receivers should validate")
    }

    /// Relay node: uplink receiver on `up-ant`, downlink transmitter on
    /// `down-ant` (parametric power), junction transponder wiring
    /// `up-ant` to `down-ant` with translation `f_down - f_up = 0`.
    fn relay_subsystem(tx_power_w: f64) -> CommsSubsystem {
        CommsSubsystem::new()
            .with_antennas(vec![antenna("up-ant"), antenna("down-ant")])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("relay-tx", F_HZ, tx_power_w, TX_LINE_LOSS_DB, "down-ant")
                    .expect("relay transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "relay-rx",
                    "up-ant",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: TEMP_K },
                    RX_LINE_LOSS_DB,
                )
                .expect("relay receiver should build"),
            ])
            .expect("receivers should validate")
            .with_transponders(vec![
                TransponderSpec::new("xpond", "up-ant", "down-ant", 0.0, 100.0)
                    .expect("transponder should build"),
            ])
            .expect("transponders should validate")
    }

    /// User endpoint of the crosslink variant: its own subsystem with one
    /// antenna and a receiver.
    fn user_subsystem() -> CommsSubsystem {
        CommsSubsystem::new()
            .with_antennas(vec![antenna("user-ant")])
            .expect("antennas should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "user-rx",
                    "user-ant",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: TEMP_K },
                    RX_LINE_LOSS_DB,
                )
                .expect("user receiver should build"),
            ])
            .expect("receivers should validate")
    }

    /// Earth-centered J2000 trajectory with a knot every 60 s of
    /// `[0, t_end]` holding the given per-knot state closure (the
    /// `comms/contacts.rs` fixture idiom; linear interpolation reproduces
    /// a linear path exactly).
    fn knotted_trajectory(t_end_s: f64, state_at: impl Fn(f64) -> [f64; 6]) -> Trajectory {
        let n_knots = (t_end_s / 60.0) as usize;
        let times: Vec<f64> = (0..=n_knots).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for &t in &times {
            states.extend_from_slice(&state_at(t));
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

    /// Straight-line flyby over [0, 1200] s: position
    /// `[7378.137, y0 + vy*t, 0]`, velocity `[0, vy, 0]`. With the
    /// station ECEF [6378.137, 0, 0] under the identity rotation, the 30
    /// degree mask window is approximately [253.59, 946.41] s.
    fn flyby_trajectory() -> Trajectory {
        knotted_trajectory(1200.0, |t| {
            [
                7378.137,
                FLYBY_Y0_KM + FLYBY_VY_KM_S * t,
                0.0,
                0.0,
                FLYBY_VY_KM_S,
                0.0,
            ]
        })
    }

    /// The crosslink user, pinned at [0, 10000, 0] km: the relay-to-user
    /// chord dips inside the earth limb early in the flyby (blocked for
    /// t below ~818 s) and clears afterwards.
    fn user_trajectory() -> Trajectory {
        knotted_trajectory(1200.0, |_| [0.0, 10000.0, 0.0, 0.0, 0.0, 0.0])
    }

    fn leg_fields(tx: LinkEnd, transmitter: &str, rx: LinkEnd, receiver: &str) -> LinkSpec {
        LinkSpec {
            tx,
            transmitter: transmitter.to_string(),
            rx,
            receiver: receiver.to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: REQUIRED_EBN0_DB,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            modem: None,
        }
    }

    /// The two-leg ground-relay-ground bent pipe over the SAME station
    /// with mirrored chains; `ground_power_w == relay_power_w` makes both
    /// legs' budgets IDENTICAL (the symmetric premise).
    fn bent_pipe_path(ground_power_w: f64, relay_power_w: f64) -> RelayPath {
        let uplink = leg_fields(
            LinkEnd::GroundTerminal {
                terminal: ground_terminal(ground_power_w),
            },
            "gs-tx",
            LinkEnd::SpacecraftAntenna {
                trajectory: flyby_trajectory(),
                comms: relay_subsystem(relay_power_w),
            },
            "relay-rx",
        );
        let downlink = leg_fields(
            LinkEnd::SpacecraftAntenna {
                trajectory: flyby_trajectory(),
                comms: relay_subsystem(relay_power_w),
            },
            "relay-tx",
            LinkEnd::GroundTerminal {
                terminal: ground_terminal(ground_power_w),
            },
            "gs-rx",
        );
        RelayPath::new(vec![uplink, downlink], vec!["xpond".to_string()])
            .expect("bent-pipe path should build")
    }

    /// The uplink-plus-crosslink variant: ground to relay (uplink), then
    /// relay to user (crosslink) through the junction transponder on the
    /// relay.
    fn uplink_crosslink_path() -> RelayPath {
        let relay = relay_subsystem(POWER_W);
        let uplink = leg_fields(
            LinkEnd::GroundTerminal {
                terminal: ground_terminal(POWER_W),
            },
            "gs-tx",
            LinkEnd::SpacecraftAntenna {
                trajectory: flyby_trajectory(),
                comms: relay.clone(),
            },
            "relay-rx",
        );
        let crosslink = leg_fields(
            LinkEnd::SpacecraftAntenna {
                trajectory: flyby_trajectory(),
                comms: relay,
            },
            "relay-tx",
            LinkEnd::SpacecraftAntenna {
                trajectory: user_trajectory(),
                comms: user_subsystem(),
            },
            "user-rx",
        );
        RelayPath::new(vec![uplink, crosslink], vec!["xpond".to_string()])
            .expect("uplink-crosslink path should build")
    }

    fn relay_request(path: RelayPath, closure_threshold_db: f64) -> RelayContactRequest {
        RelayContactRequest {
            path,
            occluders: Vec::new(),
            skimming_altitude_km: 0.0,
            closure_threshold_db,
            time_span: SPAN,
            sample_step_s: STEP_S,
            central_mu_km3_s2: 0.0,
            access_config: AccessConfig::default(),
        }
    }

    fn compute_with_identity_spice(
        request: RelayContactRequest,
    ) -> LeibnizResult<RelayContactResult> {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        RelayContactService::compute(request, ctx)
    }

    fn ground_result(leg: &RelayLegContact) -> &ContactResult {
        match leg {
            RelayLegContact::Ground(result) => result,
            RelayLegContact::Crosslink(_) => panic!("expected a ground leg"),
        }
    }

    fn crosslink_result(leg: &RelayLegContact) -> &CrosslinkContactResult {
        match leg {
            RelayLegContact::Crosslink(result) => result,
            RelayLegContact::Ground(_) => panic!("expected a crosslink leg"),
        }
    }

    fn earth_occluders() -> Vec<BodyRegistryKey> {
        vec![BodyRegistryKey::new("earth").expect("earth id should build")]
    }

    #[test]
    fn relay_composition_rejects_nonfinite_intermediates_before_series_output() {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(finite_relay_value("test value", value, 42.0).is_err());
        }
        assert_eq!(
            finite_relay_value("test value", 12.5, 42.0)
                .expect("finite relay value should pass")
                .to_bits(),
            12.5_f64.to_bits()
        );

        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        assert!(
            composed_switching_value(42.0, &[], 0.0, 0.0, 0.0, &ctx).is_err(),
            "the raw combination helper's empty-chain infinity sentinel must not escape relay evaluation"
        );
    }

    /// `M0 = margin_db + fspl_db` of any evaluated breakdown (constant in
    /// range under IdealPointing free space): margin >= T iff
    /// range <= r_star with `fspl_db(r_star, f) = M0 - T` (the
    /// contacts.rs m0 trick).
    fn m0_of(budget: &LinkBudget) -> f64 {
        let sample = LinkSample::ideal_free_space(1000.0).expect("valid probe sample");
        let probe = budget.evaluate(&sample).expect("valid probe evaluation");
        probe.margin_db + probe.fspl_db
    }

    /// Transmit power so the leg's closure range at `threshold_db` is
    /// `r_star_km` (M0 scales as db(power) with everything else fixed).
    fn power_for_r_star(
        probe_budget: &LinkBudget,
        probe_power_w: f64,
        r_star_km: f64,
        threshold_db: f64,
    ) -> f64 {
        let m0_target = threshold_db
            + fspl_db(r_star_km, probe_budget.frequency_hz()).expect("valid closure path loss");
        probe_power_w * undb(m0_target - m0_of(probe_budget))
    }

    /// Recompute a leg's actual closure range from its (tuned) budget:
    /// invert `fspl_db(r_star, f) = M0 - T` through the `20*log10(r)`
    /// range dependence about the 1000 km reference.
    fn r_star_of(budget: &LinkBudget, threshold_db: f64) -> f64 {
        let fspl_target = m0_of(budget) - threshold_db;
        1000.0
            * 10f64.powf(
                (fspl_target
                    - fspl_db(1000.0, budget.frequency_hz()).expect("valid reference path loss"))
                    / 20.0,
            )
    }

    fn assert_windows_bit_identical(got: &[AccessPass], oracle: &[AccessPass]) {
        assert_eq!(got.len(), oracle.len(), "window counts differ");
        for (i, (a, b)) in got.iter().zip(oracle.iter()).enumerate() {
            assert_eq!(
                a.start_epoch_et().to_bits(),
                b.start_epoch_et().to_bits(),
                "window {i} start: {} vs {}",
                a.start_epoch_et(),
                b.start_epoch_et()
            );
            assert_eq!(
                a.end_epoch_et().to_bits(),
                b.end_epoch_et().to_bits(),
                "window {i} end: {} vs {}",
                a.end_epoch_et(),
                b.end_epoch_et()
            );
            assert_eq!(
                a.duration_s().to_bits(),
                b.duration_s().to_bits(),
                "window {i} duration"
            );
        }
    }

    /// All four numeric end-to-end columns plus the two flags for
    /// bit-identical replay assertions.
    fn relay_sample_bits(sample: &RelayEndToEndSample) -> ([u64; 4], bool, bool) {
        (
            [
                sample.t_et_s,
                sample.cn0_dbhz,
                sample.ebn0_db,
                sample.margin_db,
            ]
            .map(f64::to_bits),
            sample.closed,
            sample.all_legs_feasible,
        )
    }

    fn expect_rejection(request: RelayContactRequest, needle: &str) {
        let err = request
            .validate()
            .map(|_| ())
            .expect_err("expected a validation rejection");
        let msg = err.to_string();
        assert!(
            msg.contains(needle),
            "message '{msg}' should contain '{needle}'"
        );
    }

    // -----------------------------------------------------------------
    // Tests
    // -----------------------------------------------------------------

    /// MILESTONE KEY TEST (plan chained-C/N0 closed form, 1e-9): a
    /// symmetric two-leg bent pipe (identical leg budgets, mirrored
    /// chains over the SAME station, translation 0) loses exactly
    /// `10*log10(2) = 3.010299956639812` dB end to end — at every sample
    /// where all legs are feasible the composed C/N0 and margin sit
    /// exactly that far below one leg, and the end-to-end windows
    /// bit-equal the (identical) per-leg windows.
    #[test]
    fn symmetric_bent_pipe_loses_exactly_3_010_db() {
        let path = bent_pipe_path(POWER_W, POWER_W);
        // The symmetric premise: both legs' budgets are IDENTICAL.
        assert_eq!(
            path.legs()[0].budget().expect("uplink budget should build"),
            path.legs()[1]
                .budget()
                .expect("downlink budget should build"),
        );

        let result = compute_with_identity_spice(relay_request(path, 0.0))
            .expect("relay compute should succeed");
        assert_eq!(result.legs.len(), 2);
        let up = ground_result(&result.legs[0]);
        let down = ground_result(&result.legs[1]);
        assert_eq!(up.series.len(), down.series.len());
        assert_eq!(result.series.len(), up.series.len());

        let mut feasible_count = 0usize;
        for (i, sample) in result.series.iter().enumerate() {
            // Symmetric premise per sample: bit-identical leg margins.
            let leg_margin_db = up.series[i].margin_db;
            assert_eq!(
                leg_margin_db.to_bits(),
                down.series[i].margin_db.to_bits(),
                "sample {i}: the legs must be exactly symmetric"
            );
            if !sample.all_legs_feasible {
                continue;
            }
            feasible_count += 1;
            // Leg-recovered C/N0 (the exact frozen chain-tail inversion).
            let leg_cn0_dbhz = leg_margin_db + REQUIRED_EBN0_DB + db(BIT_RATE_BPS);
            let cn0_err = (sample.cn0_dbhz - (leg_cn0_dbhz - TEN_LOG10_2_DB)).abs();
            assert!(
                cn0_err <= 1e-9,
                "sample {i}: end-to-end cn0 {} vs leg {} - 3.010299956639812, err {cn0_err}",
                sample.cn0_dbhz,
                leg_cn0_dbhz
            );
            let margin_err = (sample.margin_db - (leg_margin_db - TEN_LOG10_2_DB)).abs();
            assert!(
                margin_err <= 1e-9,
                "sample {i}: end-to-end margin {} vs leg {leg_margin_db} - \
                 3.010299956639812, err {margin_err}",
                sample.margin_db
            );
        }
        assert!(
            feasible_count >= 5,
            "non-vacuous: only {feasible_count} feasible samples"
        );

        // Windows: the per-leg windows are identical, and the end-to-end
        // intersection reproduces them bit-for-bit (idempotence).
        assert!(!result.end_to_end_windows.is_empty());
        assert_windows_bit_identical(&up.windows, &down.windows);
        assert_windows_bit_identical(&result.end_to_end_windows, &up.windows);
    }

    /// Independent linear-domain oracle: recompute each leg's C/N0
    /// directly via `LinkSpec::budget` (`LinkBudget::from_ends`) at the
    /// closed-form flyby range and hand-combine with raw `powf`/`log10`
    /// f64 ops — the series C/N0 agrees within 1e-9 (asymmetric legs so
    /// the combination is non-trivial).
    #[test]
    fn end_to_end_cn0_matches_raw_linear_oracle() {
        let path = bent_pipe_path(POWER_W, 5.0);
        let up_budget = path.legs()[0].budget().expect("uplink budget");
        let down_budget = path.legs()[1].budget().expect("downlink budget");
        assert_ne!(up_budget, down_budget, "the legs must be asymmetric");

        let result = compute_with_identity_spice(relay_request(path, 0.0))
            .expect("relay compute should succeed");
        assert_eq!(result.series.len(), 21);

        for (i, sample) in result.series.iter().enumerate() {
            let t = SPAN.0 + STEP_S * i as f64;
            assert_eq!(sample.t_et_s.to_bits(), t.to_bits(), "sample {i} time");
            let y_km = FLYBY_Y0_KM + FLYBY_VY_KM_S * t;
            let range_km = (FLYBY_ALT_KM * FLYBY_ALT_KM + y_km * y_km).sqrt();
            let link_sample =
                LinkSample::ideal_free_space(range_km).expect("valid free-space sample");
            let cn0_up = up_budget
                .evaluate(&link_sample)
                .expect("valid uplink evaluation")
                .cn0_dbhz;
            let cn0_down = down_budget
                .evaluate(&link_sample)
                .expect("valid downlink evaluation")
                .cn0_dbhz;
            // Raw-f64 linear-domain combination (no units.rs helpers).
            let inv_sum = 10f64.powf(-cn0_up / 10.0) + 10f64.powf(-cn0_down / 10.0);
            let expected = 10.0 * (1.0 / inv_sum).log10();
            let err = (sample.cn0_dbhz - expected).abs();
            assert!(
                err <= 1e-9,
                "sample {i}: series cn0 {} vs raw linear oracle {expected}, err {err}",
                sample.cn0_dbhz
            );
        }
    }

    /// Asymmetric legs, closed-form end-to-end window (1e-6 s): the
    /// downlink transmit power is tuned so its per-leg closure range is
    /// 1500 km while the uplink's is 1800 km. Under IdealPointing free
    /// space the COMPOSED margin is `M0_e2e - fspl(r)` with
    /// `M0_e2e = -db(undb(-M0_up) + undb(-M0_down))`, so the end-to-end
    /// window edges land on the COMPOSED closed-form epochs
    /// `(3000 -+ sqrt(r_star_e2e^2 - 1e6))/5` — strictly inside the
    /// downlink window (which itself sits inside the uplink window):
    /// the frozen closure rule applies to the composed margin, never to
    /// the per-leg intersection alone.
    #[test]
    fn asymmetric_legs_close_at_composed_margin_closed_form() {
        let threshold_db = 0.0;
        // Tune the powers off the symmetric probe budgets.
        let probe = bent_pipe_path(POWER_W, POWER_W);
        let ground_power_w = power_for_r_star(
            &probe.legs()[0].budget().expect("uplink probe budget"),
            POWER_W,
            1800.0,
            threshold_db,
        );
        let relay_power_w = power_for_r_star(
            &probe.legs()[1].budget().expect("downlink probe budget"),
            POWER_W,
            1500.0,
            threshold_db,
        );
        let path = bent_pipe_path(ground_power_w, relay_power_w);

        // Recompute each leg's actual r_star numerically (the m0 trick),
        // absorbing any tuning float error into the closed forms.
        let up_budget = path.legs()[0].budget().expect("uplink budget");
        let down_budget = path.legs()[1].budget().expect("downlink budget");
        let r_star_up = r_star_of(&up_budget, threshold_db);
        let r_star_down = r_star_of(&down_budget, threshold_db);
        assert!((r_star_up - 1800.0).abs() <= 1e-6, "r_star_up {r_star_up}");
        assert!(
            (r_star_down - 1500.0).abs() <= 1e-6,
            "r_star_down {r_star_down}"
        );
        // Composed closure range: margin_e2e(r) = M0_e2e - fspl(r) with
        // M0_e2e the linear-domain combination of the per-leg M0s (raw
        // f64 ops, not the units.rs helpers).
        let m0_e2e = -(10.0
            * (10f64.powf(-m0_of(&up_budget) / 10.0) + 10f64.powf(-m0_of(&down_budget) / 10.0))
                .log10());
        let frequency_hz = up_budget.frequency_hz();
        let r_star_e2e = 1000.0
            * 10f64.powf(
                ((m0_e2e - threshold_db)
                    - fspl_db(1000.0, frequency_hz).expect("valid reference path loss"))
                    / 20.0,
            );
        assert!(
            1000.0 < r_star_e2e && r_star_e2e < r_star_down,
            "fixture geometry: composed closure range {r_star_e2e} must sit strictly inside \
             the downlink's {r_star_down}"
        );

        let mut request = relay_request(path, threshold_db);
        request.access_config = AccessConfig {
            brent_tol_s: 1e-8,
            ..AccessConfig::default()
        };
        let result = compute_with_identity_spice(request).expect("relay compute should succeed");

        // Closed-form crossing epochs: y = -+sqrt(r_star^2 - 1000^2) at
        // y(t) = -3000 + 5 t.
        let half_chord_km = |r_star: f64| (r_star * r_star - 1.0e6).sqrt();
        let expected_e2e = (
            (3000.0 - half_chord_km(r_star_e2e)) / 5.0,
            (3000.0 + half_chord_km(r_star_e2e)) / 5.0,
        );
        let expected_down = (
            (3000.0 - half_chord_km(r_star_down)) / 5.0,
            (3000.0 + half_chord_km(r_star_down)) / 5.0,
        );

        assert_eq!(result.end_to_end_windows.len(), 1);
        let window = &result.end_to_end_windows[0];
        assert!(
            (window.start_epoch_et() - expected_e2e.0).abs() <= 1e-6,
            "end-to-end start {} vs composed closed form {}",
            window.start_epoch_et(),
            expected_e2e.0
        );
        assert!(
            (window.end_epoch_et() - expected_e2e.1).abs() <= 1e-6,
            "end-to-end end {} vs composed closed form {}",
            window.end_epoch_et(),
            expected_e2e.1
        );

        // The downlink window matches ITS closed form and strictly
        // contains the end-to-end window (mutation guard: the old
        // per-leg-intersection semantics put the edges HERE).
        let down_windows = leg_windows(&result.legs[1]);
        assert_eq!(down_windows.len(), 1);
        assert!(
            (down_windows[0].start_epoch_et() - expected_down.0).abs() <= 1e-6,
            "downlink start {} vs closed form {}",
            down_windows[0].start_epoch_et(),
            expected_down.0
        );
        assert!(
            (down_windows[0].end_epoch_et() - expected_down.1).abs() <= 1e-6,
            "downlink end {} vs closed form {}",
            down_windows[0].end_epoch_et(),
            expected_down.1
        );
        assert!(
            down_windows[0].start_epoch_et() < window.start_epoch_et() - 1.0
                && window.end_epoch_et() < down_windows[0].end_epoch_et() - 1.0,
            "the end-to-end window must sit strictly inside the downlink window"
        );

        // The frozen closure invariant the window semantics now
        // guarantee: every series sample INSIDE an end-to-end window is
        // closed, and every closed sample lies inside one (non-vacuous:
        // both closed and open samples exist).
        let (mut inside_count, mut closed_count) = (0usize, 0usize);
        for sample in &result.series {
            let inside = result
                .end_to_end_windows
                .iter()
                .any(|w| sample.t_et_s >= w.start_epoch_et() && sample.t_et_s <= w.end_epoch_et());
            assert_eq!(
                inside, sample.closed,
                "sample at {} s: inside-window {inside} vs closed {}",
                sample.t_et_s, sample.closed
            );
            inside_count += inside as usize;
            closed_count += sample.closed as usize;
        }
        assert!(inside_count >= 2, "non-vacuous: {inside_count} inside");
        assert!(
            closed_count < result.series.len(),
            "non-vacuous: some samples must be open"
        );
    }

    /// The composed margin can open and close entirely between adjacent
    /// coarse samples. The shared switching-window finder must recover that
    /// end-to-end window instead of treating the two positive samples as an
    /// always-open gap.
    #[test]
    fn relay_detects_composed_window_narrower_than_sample_step() {
        let threshold_db = 0.0;
        let probe = bent_pipe_path(POWER_W, POWER_W);
        // For two identical legs the linear-domain C/N0 composition costs
        // sqrt(2) in range. Tune each leg so the composed closure range has a
        // 25 km half chord about the 1000 km closest approach.
        let composed_r_star_km = (1_000_000.0_f64 + 25.0_f64.powi(2)).sqrt();
        let leg_r_star_km = composed_r_star_km * 2.0_f64.sqrt();
        let ground_power_w = power_for_r_star(
            &probe.legs()[0].budget().expect("uplink probe budget"),
            POWER_W,
            leg_r_star_km,
            threshold_db,
        );
        let relay_power_w = power_for_r_star(
            &probe.legs()[1].budget().expect("downlink probe budget"),
            POWER_W,
            leg_r_star_km,
            threshold_db,
        );

        let mut request =
            relay_request(bent_pipe_path(ground_power_w, relay_power_w), threshold_db);
        // Samples occur at 570 and 630 seconds around the 600 second TCA;
        // both are outside the expected [595, 605] second window.
        request.time_span = (30.0, 1170.0);
        request.sample_step_s = 60.0;
        request.access_config = AccessConfig {
            brent_tol_s: 1e-8,
            ..AccessConfig::default()
        };

        let result = compute_with_identity_spice(request).expect("relay compute should succeed");
        assert_eq!(result.end_to_end_windows.len(), 1);
        let window = &result.end_to_end_windows[0];
        assert!(
            (window.start_epoch_et() - 595.0).abs() <= 1e-5,
            "sub-sample relay window starts at {}, expected 595",
            window.start_epoch_et()
        );
        assert!(
            (window.end_epoch_et() - 605.0).abs() <= 1e-5,
            "sub-sample relay window ends at {}, expected 605",
            window.end_epoch_et()
        );
    }

    /// MUTATION KEY TEST for the frozen closure rule on windows: a
    /// symmetric bent pipe whose per-leg PEAK margin sits only 1 dB
    /// above the threshold — less than the `10*log10(2) = 3.0103` dB
    /// two-leg composition cost — has non-empty per-leg windows but a
    /// composed margin BELOW the threshold at every instant, so the
    /// end-to-end windows must be EMPTY and every series sample open
    /// (the per-leg intersection alone would report a full pass that
    /// never closes end to end).
    #[test]
    fn sub_composition_margin_bent_pipe_has_no_end_to_end_window() {
        let path = bent_pipe_path(POWER_W, POWER_W);
        let budget = path.legs()[0].budget().expect("budget should build");
        // Peak per-leg margin occurs at the 1000 km TCA; the threshold
        // sits 1.0 dB below it.
        let threshold_db = m0_of(&budget)
            - fspl_db(1000.0, budget.frequency_hz()).expect("valid closure path loss")
            - 1.0;
        let result = compute_with_identity_spice(relay_request(path, threshold_db))
            .expect("relay compute should succeed");

        // Each leg individually closes around TCA...
        assert!(
            !leg_windows(&result.legs[0]).is_empty() && !leg_windows(&result.legs[1]).is_empty(),
            "non-vacuous: both per-leg windows must be non-empty"
        );
        // ...but the composed margin never reaches the threshold.
        for (i, sample) in result.series.iter().enumerate() {
            assert!(
                !sample.closed,
                "sample {i} at {} s: composed margin {} must sit below threshold \
                 {threshold_db}",
                sample.t_et_s, sample.margin_db
            );
        }
        assert!(
            result.end_to_end_windows.is_empty(),
            "an end-to-end window with zero closed samples violates the frozen closure rule: \
             {:?}",
            result.end_to_end_windows
        );
    }

    /// Crosslink middle leg: ground-to-relay uplink plus relay-to-user
    /// crosslink. With empty occluders and a huge negative threshold the
    /// end-to-end windows bit-equal `intersect_windows(leg0, leg1)`; the
    /// earth-occluded variant (which blocks the early part of the pass)
    /// strictly shrinks the intersection (non-vacuous).
    #[test]
    fn crosslink_leg_windows_and_occlusion_shrink() {
        // Variant A: never blocked.
        let clear = compute_with_identity_spice(relay_request(uplink_crosslink_path(), -1.0e6))
            .expect("clear variant should compute");
        assert!(matches!(clear.legs[0], RelayLegContact::Ground(_)));
        assert!(matches!(clear.legs[1], RelayLegContact::Crosslink(_)));
        let oracle = intersect_windows(leg_windows(&clear.legs[0]), leg_windows(&clear.legs[1]));
        assert_windows_bit_identical(&clear.end_to_end_windows, &oracle);
        assert!(!clear.end_to_end_windows.is_empty());
        for sample in &crosslink_result(&clear.legs[1]).series {
            assert!(!sample.occluded, "empty occluders never block");
        }

        // Variant B: the earth blocks the relay-to-user chord early in
        // the flyby.
        let mut request = relay_request(uplink_crosslink_path(), -1.0e6);
        request.occluders = earth_occluders();
        let blocked = compute_with_identity_spice(request).expect("blocked variant should compute");
        let oracle =
            intersect_windows(leg_windows(&blocked.legs[0]), leg_windows(&blocked.legs[1]));
        assert_windows_bit_identical(&blocked.end_to_end_windows, &oracle);

        // Non-vacuous: the crosslink leg sees both blocked and clear
        // samples, and the intersection strictly shrinks yet stays
        // non-empty.
        let crosslink_series = &crosslink_result(&blocked.legs[1]).series;
        assert!(crosslink_series.iter().any(|s| s.occluded));
        assert!(crosslink_series.iter().any(|s| !s.occluded));
        assert!(!blocked.end_to_end_windows.is_empty());
        let clear_total_s: f64 = clear
            .end_to_end_windows
            .iter()
            .map(|w| w.duration_s())
            .sum();
        let blocked_total_s: f64 = blocked
            .end_to_end_windows
            .iter()
            .map(|w| w.duration_s())
            .sum();
        assert!(
            blocked_total_s < clear_total_s - 1.0,
            "occluders must strictly shrink the intersection: {blocked_total_s} s vs \
             {clear_total_s} s"
        );
    }

    /// Per-leg embedding regression: the embedded ground leg result is
    /// bit-identical (windows including enrichment, every series column)
    /// to a direct `ContactService::compute` of the equivalently
    /// constructed `ContactRequest`.
    #[test]
    fn ground_leg_embeds_direct_contact_service_run() {
        let path = bent_pipe_path(POWER_W, 5.0);
        let leg0 = path.legs()[0].clone();
        let request = relay_request(path, 0.0);
        let access_config = request.access_config.clone();
        let closure_threshold_db = request.closure_threshold_db;
        let result = compute_with_identity_spice(request).expect("relay compute should succeed");
        let embedded = ground_result(&result.legs[0]);

        let direct_request = ContactRequest {
            link: leg0
                .to_link_budget_request(SPAN, STEP_S, 0.0)
                .expect("bridge should build"),
            closure_threshold_db,
            access_config,
            attitude: None,
        };
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let direct =
            ContactService::compute(direct_request, &[], ctx).expect("direct compute should run");

        // Windows bit-identical, including the C2 enrichment fields.
        assert!(!direct.windows.is_empty());
        assert_windows_bit_identical(&embedded.windows, &direct.windows);
        for (a, b) in embedded.windows.iter().zip(&direct.windows) {
            assert_eq!(
                a.tca_epoch_et().map(f64::to_bits),
                b.tca_epoch_et().map(f64::to_bits)
            );
            assert_eq!(
                a.tca_range_km().map(f64::to_bits),
                b.tca_range_km().map(f64::to_bits)
            );
            assert_eq!(
                a.max_elevation_rad().map(f64::to_bits),
                b.max_elevation_rad().map(f64::to_bits)
            );
            assert_eq!(a.target_id(), b.target_id());
            assert_eq!(a.observer_id(), b.observer_id());
        }

        // Series bit-identical across every column.
        assert_eq!(embedded.series.len(), direct.series.len());
        assert!(!direct.series.is_empty());
        for (i, (a, b)) in embedded.series.iter().zip(&direct.series).enumerate() {
            let columns = |s: &crate::comms::contacts::ContactSamplePoint| {
                (
                    [
                        s.t_et_s,
                        s.azimuth_rad,
                        s.elevation_rad,
                        s.range_km,
                        s.range_rate_km_s,
                        s.doppler_hz,
                        s.doppler_rate_hz_s,
                        s.margin_db,
                        s.atmospheric_db,
                    ]
                    .map(f64::to_bits),
                    s.achieved_info_rate_bps.map(f64::to_bits),
                    s.selected_modcod,
                    s.above_min_elevation,
                )
            };
            assert_eq!(columns(a), columns(b), "sample {i} differs");
        }
    }

    /// `all_legs_feasible` mirrors the per-leg flags: false on below-mask
    /// ground samples (the flyby shoulders) and on occluded crosslink
    /// samples, true otherwise — both flips exercised non-vacuously.
    #[test]
    fn all_legs_feasible_mirrors_leg_flags() {
        // Ground-relay-ground: the 30 degree mask flips the shoulders.
        let result =
            compute_with_identity_spice(relay_request(bent_pipe_path(POWER_W, POWER_W), 0.0))
                .expect("relay compute should succeed");
        let up = ground_result(&result.legs[0]);
        let down = ground_result(&result.legs[1]);
        let (mut saw_feasible, mut saw_infeasible) = (false, false);
        for (i, sample) in result.series.iter().enumerate() {
            let expected = up.series[i].above_min_elevation && down.series[i].above_min_elevation;
            assert_eq!(sample.all_legs_feasible, expected, "sample {i}");
            if expected {
                saw_feasible = true;
            } else {
                saw_infeasible = true;
            }
        }
        assert!(
            saw_feasible && saw_infeasible,
            "the flyby must exercise both flag values"
        );

        // Uplink plus occluded crosslink: occlusion flips the flag too.
        let mut request = relay_request(uplink_crosslink_path(), -1.0e6);
        request.occluders = earth_occluders();
        let result = compute_with_identity_spice(request).expect("relay compute should succeed");
        let up = ground_result(&result.legs[0]);
        let crosslink = crosslink_result(&result.legs[1]);
        let mut saw_occluded = false;
        for (i, sample) in result.series.iter().enumerate() {
            let expected = up.series[i].above_min_elevation && !crosslink.series[i].occluded;
            assert_eq!(sample.all_legs_feasible, expected, "sample {i}");
            if crosslink.series[i].occluded {
                assert!(!sample.all_legs_feasible, "sample {i}: occluded row");
                saw_occluded = true;
            }
        }
        assert!(saw_occluded, "the fixture must exercise occluded samples");
    }

    /// The `closed` flag equals `margin_db >= closure_threshold_db` at
    /// every sample, with both states exercised (the threshold is tuned
    /// to a 2000 km per-leg closure range, so the end-to-end margin
    /// crosses it inside the pass).
    #[test]
    fn closed_flag_equals_margin_at_least_threshold() {
        let path = bent_pipe_path(POWER_W, POWER_W);
        let budget = path.legs()[0].budget().expect("budget should build");
        let threshold_db = m0_of(&budget)
            - fspl_db(2000.0, budget.frequency_hz()).expect("valid closure path loss");
        let result = compute_with_identity_spice(relay_request(path, threshold_db))
            .expect("relay compute should succeed");

        let (mut saw_closed, mut saw_open) = (false, false);
        for (i, sample) in result.series.iter().enumerate() {
            assert_eq!(
                sample.closed,
                sample.margin_db >= threshold_db,
                "sample {i}: closed {} vs margin {} against threshold {threshold_db}",
                sample.closed,
                sample.margin_db
            );
            if sample.closed {
                saw_closed = true;
            } else {
                saw_open = true;
            }
        }
        assert!(
            saw_closed && saw_open,
            "the fixture must exercise both closed states"
        );
    }

    /// MILESTONE KEY TEST (determinism invariant): two identical computes
    /// are bit-identical across every end-to-end series column, both
    /// flags, the end-to-end window epochs, and every per-leg window.
    #[test]
    fn two_identical_computes_bit_identical() {
        let request = || {
            let mut request = relay_request(uplink_crosslink_path(), 0.0);
            request.occluders = earth_occluders();
            request
        };
        let first = compute_with_identity_spice(request()).expect("first run should succeed");
        let second = compute_with_identity_spice(request()).expect("second run should succeed");

        assert_eq!(first.series.len(), second.series.len());
        assert!(!first.series.is_empty());
        for (i, (a, b)) in first.series.iter().zip(&second.series).enumerate() {
            assert_eq!(relay_sample_bits(a), relay_sample_bits(b), "sample {i}");
        }
        assert_windows_bit_identical(&first.end_to_end_windows, &second.end_to_end_windows);
        assert_eq!(first.legs.len(), second.legs.len());
        for (leg_a, leg_b) in first.legs.iter().zip(&second.legs) {
            assert_windows_bit_identical(leg_windows(leg_a), leg_windows(leg_b));
        }
    }

    /// Request-boundary validation rejections, each naming its field.
    #[test]
    fn request_validation_rejections() {
        let base = || relay_request(bent_pipe_path(POWER_W, POWER_W), 0.0);

        // NaN closure threshold names the field.
        let mut request = base();
        request.closure_threshold_db = f64::NAN;
        expect_rejection(request, "closure_threshold_db");

        // Access-engine tuning fields.
        let mut request = base();
        request.access_config.brent_tol_s = 0.0;
        expect_rejection(request, "brent_tol_s");

        let mut request = base();
        request.access_config.brent_max_iter = 0;
        expect_rejection(request, "brent_max_iter");

        let mut request = base();
        request.access_config.tca_tol_s = f64::NAN;
        expect_rejection(request, "tca_tol_s");

        let mut request = base();
        request.access_config.tca_max_iter = 0;
        expect_rejection(request, "tca_max_iter");

        // Negative skimming altitude names the field.
        let mut request = base();
        request.skimming_altitude_km = -1.0;
        expect_rejection(request, "skimming_altitude_km");

        // NaN mu names the field.
        let mut request = base();
        request.central_mu_km3_s2 = f64::NAN;
        expect_rejection(request, "central_mu_km3_s2");

        // Even a path with no crosslink leg resolves occluders against the
        // service's caller context instead of silently discarding them.
        let mut request = base();
        request.occluders = vec![BodyRegistryKey::new("mun").expect("id should build")];
        request
            .clone()
            .validate()
            .expect("a canonical body identity is structurally valid");
        let error = compute_with_identity_spice(request)
            .expect_err("a body absent from the caller context must be rejected");
        assert!(error.to_string().contains("mun"));

        // Inverted span names the field.
        let mut request = base();
        request.time_span = (1200.0, 0.0);
        expect_rejection(request, "time_span");

        // Zero sample step names the field.
        let mut request = base();
        request.sample_step_s = 0.0;
        expect_rejection(request, "sample_step_s");
    }

    /// Delegated leg-level validation surfaces from compute BEFORE any
    /// windows are computed, naming the offending leg (span containment
    /// is a per-leg sub-request rule).
    #[test]
    fn leg_level_span_containment_surfaces_from_compute() {
        let mut request = relay_request(bent_pipe_path(POWER_W, POWER_W), 0.0);
        request.time_span = (0.0, 1300.0); // past the 1200 s trajectory end
        let err = compute_with_identity_spice(request)
            .map(|_| ())
            .expect_err("an uncontained span must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("relay path leg 0") && msg.contains("trajectory time bounds"),
            "message '{msg}'"
        );
    }
}
