//! Inter-satellite-link (ISL) contact computation (C5, plan APPLICATION
//! layer): RF-feasible crosslink windows (mutual line-of-sight AND link
//! closure through the unchanged access engine) plus a per-sample series
//! between two trajectory-backed ends.
//!
//! FROZEN conventions restated: crosslink = space to space (every
//! `LinkSpec` is unidirectional); `margin_db = achieved - required` and
//! the access switching function is `g = closure_threshold_db -
//! margin_db` with `g < 0` = access; Doppler `f_rx = f_tx * (1 -
//! range_rate/c)` with positive range rate = opening; time is TDB `et`
//! seconds past J2000; all dB arithmetic via the single-home helpers in
//! `comms/link/units.rs`. Fully deterministic (no RNG): bit-identical
//! replay is a test invariant. Constraint failures propagate through the
//! service instead of being encoded as no-access samples.
//!
//! Series columns per sample: `t_et_s` (absolute `et` s), `range_km`
//! (km), `range_rate_km_s` (km/s, positive = opening), `doppler_hz` (Hz,
//! first-order shift `f_rx - f_tx`), `doppler_rate_hz_s` (Hz/s, the exact
//! analytic derivative through the shared `comms/modem/doppler.rs`
//! helpers — relative-acceleration projection, no finite differences),
//! `selected_modcod` / `achieved_info_rate_bps` (the C4 modem columns,
//! `None` when `link.modem` is `None`), `margin_db` (dB, IdealPointing
//! free space — the C9 seam), and `occluded` (self-describing-row flag
//! mirroring `above_min_elevation`: occluded rows carry physically
//! meaningless margins). The grid-snap and modem-column logic is reused
//! from `comms/link/service.rs` (single home), never duplicated here.

use crate::{
    analysis::{
        access::{
            AccessConfig, AccessConstraint, AccessPass, OcclusionConstraint, StateProvider,
            compute_access,
        },
        budget::validate_occluder_count,
    },
    comms::{
        constraints::LinkClosureConstraint,
        link::{
            budget::{LinkBudget, LinkDirection, LinkSample},
            service::{
                MAX_LINK_BUDGET_SAMPLES, ModemSeriesState, TRAJECTORY_CONTAINMENT_TOL_S,
                sample_count, two_body_acceleration_km_s2,
            },
        },
        modem::doppler::{
            DEGENERATE_RANGE_KM, doppler_rate_hz_s, doppler_shift_hz, range_acceleration_km_s2,
        },
        network::link::{LinkEnd, LinkSpec},
    },
    dynamics::{dynamics::context::UnitSystem, trajectory::Trajectory},
    environment::frames::FrameOrigin,
    math::numerics::math::{dot3, norm3, sub3},
    mission::scenario::BodyRegistryKey,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::{Validatable, Validated},
    },
};

// The degenerate-range threshold is imported from
// `comms/modem/doppler.rs` (single home, mirroring `topocentric.rs`),
// and the per-end acceleration of the documented v1 Doppler-rate model —
// a two-body point mass about the shared frame center, applied at BOTH
// ends WITHOUT the station/rotation branch (no SPICE inside the series
// loop; kinematic non-two-body accelerations of externally supplied
// trajectories are deliberately absent) — is the shared
// `two_body_acceleration_km_s2` single home in `comms/link/service.rs`.

/// Whether two trajectory frame origins name the same translational
/// center (case-insensitive body names; `Sun` and `CentralBody("sun")`
/// are the same center, mirroring the C1 station-body origin check in
/// `comms/link/service.rs`).
fn same_frame_origin(a: &FrameOrigin, b: &FrameOrigin) -> bool {
    match (a, b) {
        (FrameOrigin::CentralBody(x), FrameOrigin::CentralBody(y)) => x == y,
        (FrameOrigin::Sun, FrameOrigin::Sun) => true,
        (FrameOrigin::CentralBody(name), FrameOrigin::Sun)
        | (FrameOrigin::Sun, FrameOrigin::CentralBody(name)) => name.as_str() == "sun",
        (
            FrameOrigin::SystemBarycenter {
                primary: pa,
                secondary: sa,
            },
            FrameOrigin::SystemBarycenter {
                primary: pb,
                secondary: sb,
            },
        ) => pa == pb && sa == sb,
        (FrameOrigin::Opaque(x), FrameOrigin::Opaque(y)) => x == y,
        // Mixed kinds (and any future variant: FrameOrigin is
        // non-exhaustive) are conservatively DIFFERENT centers.
        _ => false,
    }
}

/// Extract the transmit/receive trajectories of a space-to-space link.
///
/// Defensive: callers gate on `link.direction()` being `Crosslink`, which
/// implies both ends are trajectory-backed; anything else errors loudly.
fn crosslink_trajectories(link: &LinkSpec) -> LeibnizResult<(&Trajectory, &Trajectory)> {
    match (&link.tx, &link.rx) {
        (
            LinkEnd::SpacecraftAntenna {
                trajectory: tx_trajectory,
                ..
            },
            LinkEnd::SpacecraftAntenna {
                trajectory: rx_trajectory,
                ..
            },
        ) => Ok((tx_trajectory, rx_trajectory)),
        _ => Err(LeibnizError::validation(
            "crosslink request link must have trajectory-backed spacecraft ends at both the \
             transmit and receive ends",
        )),
    }
}

/// Validated-input request for one crosslink contact search: a
/// space-to-space [`LinkSpec`] plus occlusion geometry, the closure
/// threshold, the evaluation span/step, and access-engine tuning.
#[derive(Debug, Clone)]
pub struct CrosslinkContactRequest {
    /// The unidirectional space-to-space link (both ends trajectory
    /// backed).
    pub link: LinkSpec,
    /// Bodies that occlude the line of sight between the two ends; an
    /// empty list means the geometry is never blocked
    /// ([`OcclusionConstraint`] returns the finite sentinel `-f64::MAX`).
    pub occluders: Vec<BodyRegistryKey>,
    /// Grazing altitude added to each occluder radius, km (line-of-sight
    /// skimming margin).
    pub skimming_altitude_km: f64,
    /// Closure threshold, dB: the link closes iff
    /// `margin_db >= closure_threshold_db` (FROZEN margin sign; switching
    /// function `g = closure_threshold_db - margin_db`, `g < 0` = access).
    pub closure_threshold_db: f64,
    /// Absolute `(start_et_s, end_et_s)` evaluation span, TDB seconds.
    pub time_span: (f64, f64),
    /// Sample step, seconds (strictly positive).
    pub sample_step_s: f64,
    /// Two-body gravitational parameter `mu` about the trajectory frame
    /// center used for the analytic Doppler-rate acceleration at BOTH
    /// ends, km^3/s^2; `0.0` means force-free.
    pub central_mu_km3_s2: f64,
    /// Root-finder / TCA tuning forwarded to the access engine.
    pub access_config: AccessConfig,
}

impl Validatable for CrosslinkContactRequest {
    /// Validate the request (link spec, occluders, numeric bounds,
    /// matching frame origins at both ends, span containment in both
    /// trajectories).
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        validate_occluder_count(self.occluders.len())?;
        // (a) The heavy lifting: full C5 link-spec validation, then the
        //     crosslink direction gate (naming the actual direction).
        self.link.validate()?;
        let direction = self.link.direction()?;
        if direction != LinkDirection::Crosslink {
            return Err(LeibnizError::validation(format!(
                "crosslink request link direction must be crosslink (space to space), got {}",
                direction.as_str()
            )));
        }

        // (b) Closure threshold must be finite (the FROZEN switching
        //     function g = closure_threshold_db - margin_db must stay
        //     meaningful for Brent).
        if !self.closure_threshold_db.is_finite() {
            return Err(LeibnizError::validation(format!(
                "crosslink request closure_threshold_db must be finite, got {}",
                self.closure_threshold_db
            )));
        }

        // (c) Access-engine tuning: tolerances finite and strictly
        //     positive, iteration budgets at least 1 (the
        //     `comms/contacts.rs` checks).
        for (value, field) in [
            (self.access_config.brent_tol_s, "brent_tol_s"),
            (self.access_config.tca_tol_s, "tca_tol_s"),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "crosslink request access_config.{field} must be finite and > 0, got {value}"
                )));
            }
        }
        for (value, field) in [
            (self.access_config.brent_max_iter, "brent_max_iter"),
            (self.access_config.tca_max_iter, "tca_max_iter"),
        ] {
            if value < 1 {
                return Err(LeibnizError::validation(format!(
                    "crosslink request access_config.{field} must be at least 1, got {value}"
                )));
            }
        }

        // (d) Skimming altitude: finite and non-negative.
        if !self.skimming_altitude_km.is_finite() || self.skimming_altitude_km < 0.0 {
            return Err(LeibnizError::validation(format!(
                "crosslink request skimming_altitude_km must be finite and >= 0, got {}",
                self.skimming_altitude_km
            )));
        }

        // (e) Doppler-rate acceleration model: `mu` must be finite and
        //     non-negative (`0.0` = force-free).
        if !self.central_mu_km3_s2.is_finite() || self.central_mu_km3_s2 < 0.0 {
            return Err(LeibnizError::validation(format!(
                "crosslink request central_mu_km3_s2 must be finite and >= 0, got {}",
                self.central_mu_km3_s2
            )));
        }

        // (f) Frame-origin rules. FIRST, unconditionally: both end
        //     trajectories must share ONE frame origin — the series and
        //     the access constraints difference the two ends' raw states
        //     (`StateProvider` normalizes AXES to J2000 but preserves
        //     each trajectory's own origin), so a mixed-origin pair
        //     (e.g. earth-centered vs moon-centered) would silently omit
        //     the body-to-body offset from every range/FSPL/Doppler/
        //     window value. This mirrors the loud C1 rejection of a
        //     trajectory whose origin is not the station's parent body.
        let (tx_trajectory, rx_trajectory) = crosslink_trajectories(&self.link)?;
        let tx_origin = &tx_trajectory.frame().origin;
        let rx_origin = &rx_trajectory.frame().origin;
        if !same_frame_origin(tx_origin, rx_origin) {
            return Err(LeibnizError::validation(format!(
                "crosslink request tx and rx trajectory frame origins ('{tx_origin}', \
                 '{rx_origin}') must be the same center: the inter-satellite geometry \
                 differences the two ends' raw states, which is meaningless across different \
                 frame origins"
            )));
        }
        // (h) Time span, step, containment in BOTH trajectories, units.
        let (start, end) = self.time_span;
        if !start.is_finite() || !end.is_finite() || start >= end {
            return Err(LeibnizError::validation(format!(
                "crosslink request time_span ({start}, {end}) must have finite endpoints with \
                 start strictly less than end"
            )));
        }
        if !self.sample_step_s.is_finite() || self.sample_step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "crosslink request sample_step_s must be finite and > 0, got {}",
                self.sample_step_s
            )));
        }
        for (trajectory, end_name) in [(tx_trajectory, "tx"), (rx_trajectory, "rx")] {
            let (lower_bound, upper_bound) = StateProvider::time_bounds(trajectory);
            if start < lower_bound - TRAJECTORY_CONTAINMENT_TOL_S
                || end > upper_bound + TRAJECTORY_CONTAINMENT_TOL_S
            {
                return Err(LeibnizError::validation(format!(
                    "crosslink request time_span ({start}, {end}) must be contained in the \
                     {end_name} trajectory time bounds ({lower_bound}, {upper_bound}): \
                     out-of-range epochs would be silently clamped"
                )));
            }
            if trajectory.units() != UnitSystem::DimensionalKm {
                return Err(LeibnizError::validation(format!(
                    "crosslink request {end_name} trajectory units must be dimensional km, got \
                     {:?}: the inter-satellite range feeds the FSPL term in km",
                    trajectory.units()
                )));
            }
        }

        // (i) Sample-count cap (batch idiom: per-row output cost; the
        //     single-home cap of `comms/link/service.rs`).
        let n = sample_count(start, end, self.sample_step_s);
        if n > MAX_LINK_BUDGET_SAMPLES as f64 {
            return Err(LeibnizError::validation(format!(
                "crosslink request sample count {n} exceeds the supported limit \
                 {MAX_LINK_BUDGET_SAMPLES}"
            )));
        }

        Ok(Validated::new(self))
    }
}

/// One evaluated sample instant of the crosslink series: relative
/// geometry, Doppler, modem columns, margin, and the occlusion flag.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrosslinkSamplePoint {
    /// Sample time, absolute `et` seconds (TDB past J2000).
    pub t_et_s: f64,
    /// Inter-spacecraft range, km.
    pub range_km: f64,
    /// Range rate, km/s (FROZEN sign: positive = opening).
    pub range_rate_km_s: f64,
    /// First-order Doppler shift `f_rx - f_tx`, Hz (FROZEN sign:
    /// `f_rx = f_tx * (1 - range_rate/c)`).
    pub doppler_hz: f64,
    /// Doppler rate `d(f_rx - f_tx)/dt`, Hz/s (the exact time derivative
    /// of the shift under the FROZEN sign convention).
    pub doppler_rate_hz_s: f64,
    /// MODCOD table id selected at this instant; `None` means the modem
    /// layer is absent (`link.modem = None`).
    pub selected_modcod: Option<&'static str>,
    /// Achieved information rate `rate * (1 - FER)`, bit/s; `None` means
    /// the modem layer is absent (`link.modem = None`).
    pub achieved_info_rate_bps: Option<f64>,
    /// Link margin, dB (FROZEN sign: `margin_db = achieved - required`).
    pub margin_db: f64,
    /// Whether an occluder blocks the line of sight at this instant (the
    /// occlusion switching function is above 0 at this sample). Occluded
    /// rows carry physically meaningless margins, mirroring the
    /// `above_min_elevation` self-describing-row convention.
    pub occluded: bool,
}

/// The crosslink contact search result: Brent-refined access windows plus
/// the full per-sample series (samples in strictly increasing time order).
#[derive(Debug, Clone)]
pub struct CrosslinkContactResult {
    /// RF-feasible crosslink windows (line-of-sight AND link closure,
    /// AND semantics through the access engine).
    pub windows: Vec<AccessPass>,
    /// The full evaluated per-sample series.
    pub series: Vec<CrosslinkSamplePoint>,
}

/// Application service computing RF-feasible crosslink contact windows
/// and the per-sample series for one space-to-space [`LinkSpec`].
pub struct CrosslinkContactService;

impl CrosslinkContactService {
    /// Validate the request, then run the access engine (line-of-sight
    /// AND link-closure constraints, AND semantics) and evaluate the
    /// per-sample series on the deterministic grid.
    ///
    /// FROZEN choices: observer = the TRANSMIT end (so `tca_range_km` is
    /// the inter-satellite slant range); `max_elevation_rad` stays `None`
    /// (no elevation for an ISL) and `observer_id`/`target_id` stay
    /// `None`. Provider, frame, and constraint errors propagate loudly.
    pub fn compute(
        request: CrosslinkContactRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<CrosslinkContactResult> {
        run_observed("comms.crosslink", || {
            let request = request.validate()?.into_inner();

            let (tx_trajectory, rx_trajectory) = crosslink_trajectories(&request.link)?;

            // Catalog resolution is a runtime dependency: validate against
            // the registry snapshot supplied by this evaluation, never a
            // process-global registry. The transmit provider's exact output
            // frame is the canonical access/series coordinate system.
            let occlusion = OcclusionConstraint::new_in(
                &request.occluders,
                StateProvider::frame(tx_trajectory),
                request.skimming_altitude_km,
                &ctx,
            )?;

            // Resolve ends once (same FROZEN resolution as validation)
            // and build the budget once for the whole span (mirroring
            // `ContactService::compute`).
            let (transmitter, tx_antenna, receiver, rx_antenna) = request.link.resolve()?;
            let budget = LinkBudget::from_ends(
                transmitter,
                tx_antenna,
                receiver,
                rx_antenna,
                request.link.bit_rate_bps,
                request.link.required_ebn0_db,
            )?;

            // Constraint stack in FROZEN order (AND semantics): occlusion
            // first, the RF link-closure gate second. The gate's
            // FreeSpaceOnly default is already correct — LinkSpec::validate
            // enforced the v1 crosslink rule.
            let link_gate =
                LinkClosureConstraint::new(budget.clone(), request.closure_threshold_db)?;
            let constraints: [&dyn AccessConstraint; 2] = [&occlusion, &link_gate];

            // Windows: observer = the TRANSMIT end (FROZEN choice), so
            // tca_range_km is the inter-satellite slant range.
            let windows = compute_access(
                tx_trajectory,
                rx_trajectory,
                &constraints,
                request.time_span,
                request.sample_step_s,
                &request.access_config,
                &ctx,
            )?;

            // C4 modem layer: resolve the ladder/policy ONCE for the whole
            // series when present; its ACM state evolves over ALL samples
            // including occluded ones (documented C4 v1 simplification on
            // `ModemSeriesState` — the single home in link/service.rs).
            let mut modem_state = match &request.link.modem {
                Some(config) => Some(ModemSeriesState::new(config)?),
                None => None,
            };

            // Series over the SAME deterministic grid as the C1 link
            // service (single-home grid-snap logic; n >= 1 and n <=
            // MAX_LINK_BUDGET_SAMPLES by validation).
            let (start, end) = request.time_span;
            let n = sample_count(start, end, request.sample_step_s) as usize;
            let mut series = Vec::with_capacity(n);
            for i in 0..n {
                let t_et_s = start + (i as f64) * request.sample_step_s;
                // Provider and constraint errors propagate loudly.
                let state_tx = StateProvider::state_at(tx_trajectory, t_et_s, &ctx)?;
                let state_rx = StateProvider::state_at(rx_trajectory, t_et_s, &ctx)?;
                let r_tx = [state_tx[0], state_tx[1], state_tx[2]];
                let r_rx = [state_rx[0], state_rx[1], state_rx[2]];
                let r_rel = sub3(r_rx, r_tx);
                let v_rel = sub3(
                    [state_rx[3], state_rx[4], state_rx[5]],
                    [state_tx[3], state_tx[4], state_tx[5]],
                );
                let range_km = norm3(r_rel);
                // Range-rate is defined only after the executable link sample
                // validates a strictly positive finite range below.
                let range_rate_km_s = if range_km <= DEGENERATE_RANGE_KM {
                    0.0
                } else {
                    dot3(r_rel, v_rel) / range_km
                };
                // IdealPointing (zero off-boresight at both ends — the C9
                // seam), free space (the FROZEN v1 crosslink rule).
                let link_sample = LinkSample::ideal_free_space(range_km).map_err(|error| {
                    LeibnizError::runtime(format!(
                        "crosslink sample validation failed at epoch {t_et_s}: {error}"
                    ))
                })?;
                let breakdown = budget.evaluate(&link_sample).map_err(|error| {
                    LeibnizError::runtime(format!(
                        "crosslink budget evaluation failed at epoch {t_et_s}: {error}"
                    ))
                })?;
                // C4 Doppler columns through the shared single-home
                // helpers: first-order shift from the projected range rate
                // and the exact analytic rate from the relative-
                // acceleration projection under the documented v1 two-body
                // point-mass model at BOTH ends.
                let doppler_hz = doppler_shift_hz(budget.frequency_hz(), range_rate_km_s);
                let a_rel = sub3(
                    two_body_acceleration_km_s2(r_rx, request.central_mu_km3_s2),
                    two_body_acceleration_km_s2(r_tx, request.central_mu_km3_s2),
                );
                let doppler_rate_hz_s = doppler_rate_hz_s(
                    budget.frequency_hz(),
                    range_acceleration_km_s2(r_rel, v_rel, a_rel),
                );
                // Occlusion flag from the SAME constraint instance as the
                // windows (g above 0 = blocked).
                let occluded = occlusion.g(t_et_s, &state_tx, &state_rx, &ctx)? > 0.0;
                // C4 modem columns: the modem layer only READS the
                // evaluated C/N0, so every pre-modem column and the
                // windows stay bit-identical with the modem present or
                // absent.
                let (selected_modcod, achieved_info_rate_bps) = match modem_state.as_mut() {
                    Some(modem) => {
                        let (id, achieved_bps) = modem.step(breakdown.cn0_dbhz)?;
                        (Some(id), Some(achieved_bps))
                    }
                    None => (None, None),
                };
                series.push(CrosslinkSamplePoint {
                    t_et_s,
                    range_km,
                    range_rate_km_s,
                    doppler_hz,
                    doppler_rate_hz_s,
                    selected_modcod,
                    achieved_info_rate_bps,
                    margin_db: breakdown.margin_db,
                    occluded,
                });
            }

            Ok(CrosslinkContactResult { windows, series })
        })
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::PI;

    use super::*;
    use crate::{
        analysis::coverage::station::GroundStationSpec,
        comms::{
            link::{budget::fspl_db, pattern::GainPattern, units::db},
            modem::{
                ModemConfig,
                acm::AcmConfig,
                ber::{ber_for_modcod, frame_error_rate},
                modcod::ModCodRegistry,
            },
            network::terminal::GroundTerminalSpec,
        },
        dynamics::{dynamics::context::StateLayout, trajectory::TrajectoryMetadata},
        environment::{
            bodies::{BodyRegistry, global_body_registry},
            frames::{Frame, FrameAxes, InertialAxes},
            rf::RfPropagationConfig,
            spice::SpiceBackend,
        },
        math::numerics::math::scale3,
        mission::comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
        },
    };

    // -----------------------------------------------------------------
    // Per-module SpiceBackend stubs (contacts.rs test idiom)
    // -----------------------------------------------------------------

    fn identity6() -> [[f64; 6]; 6] {
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        m
    }

    /// SPICE stub whose body-fixed rotation is the identity, so the
    /// occlusion geometry has a closed-form oracle in J2000.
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

    /// SPICE stub whose every frame query panics: proves the crosslink
    /// path never touches topocentric or body-fixed machinery when no
    /// occluders are configured.
    struct NullSpice;
    impl SpiceBackend for NullSpice {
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
            unimplemented!()
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            unimplemented!()
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            unimplemented!()
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    /// SPICE stub whose frame queries fail (loud-failure test).
    struct FailSpice;
    impl SpiceBackend for FailSpice {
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
            Err(LeibnizError::runtime("spice frame data unavailable"))
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            unimplemented!()
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Err(LeibnizError::runtime("spice rotation unavailable"))
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    // -----------------------------------------------------------------
    // Fixtures: RF chain plus the coplanar circular kinematic pair
    // -----------------------------------------------------------------

    const SC_FREQUENCY_HZ: f64 = 8.425e9;
    const SC_POWER_W: f64 = 20.0;
    const SC_LINE_LOSS_DB: f64 = 1.5;
    const SC_PEAK_GAIN_DBI: f64 = 40.0;
    const BIT_RATE_BPS: f64 = 2.0e6;
    const REQUIRED_EBN0_DB: f64 = 4.4;

    /// Frozen circular-pair geometry: both satellites at `R_ORBIT_KM`,
    /// angular rates `N_A`/`N_B` rad/s, initial separation `DELTA0` rad,
    /// so the separation angle is `s(t) = DELTA0 + (N_B - N_A) * t`.
    const R_ORBIT_KM: f64 = 7000.0;
    const N_A_RAD_S: f64 = 1.0e-3;
    const N_B_RAD_S: f64 = 2.0e-3;
    const DELTA0_RAD: f64 = 0.4;
    const SEPARATION_RATE_RAD_S: f64 = N_B_RAD_S - N_A_RAD_S;
    const SPAN_END_S: f64 = 6000.0;
    const STEP_S: f64 = 30.0;

    fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad,
        }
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

    fn earth_frame() -> Frame {
        Frame {
            origin: FrameOrigin::CentralBody("earth".into()),
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        }
    }

    fn metadata(n_knots: usize) -> TrajectoryMetadata {
        TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: n_knots,
            rejected_steps: 0,
        }
    }

    /// Coplanar circular KINEMATIC trajectory: position
    /// `R*[cos(theta), sin(theta), 0]`, velocity
    /// `R*n*[-sin(theta), cos(theta), 0]` with `theta = delta0 + n*t`,
    /// knots every `knot_dt_s` over `[0, t_end_s]` (the contacts.rs
    /// knotted-trajectory idiom generalized to a variable knot cadence).
    ///
    /// `with_derivatives` supplies the exact kinematic state derivatives
    /// `[v, a]` (`a = -n^2 * r`) so Hermite interpolation reproduces the
    /// circle to O((n*dt)^4) between knots — the analytic blockage-epoch
    /// test needs this: linear interpolation of 1 s knots dips the chord
    /// ~2e-3 km mid-knot, shifting the limb crossings by ~1.4e-3 s, past
    /// the 1e-3 s acceptance.
    fn circular_trajectory(
        n_rad_s: f64,
        delta0_rad: f64,
        t_end_s: f64,
        knot_dt_s: f64,
        with_derivatives: bool,
    ) -> Trajectory {
        let n_knots = (t_end_s / knot_dt_s).round() as usize;
        let times: Vec<f64> = (0..=n_knots).map(|i| knot_dt_s * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        let mut derivatives = Vec::with_capacity(times.len() * 6);
        for &t in &times {
            let theta = delta0_rad + n_rad_s * t;
            let (s, c) = theta.sin_cos();
            let v = R_ORBIT_KM * n_rad_s;
            states.extend_from_slice(&[R_ORBIT_KM * c, R_ORBIT_KM * s, 0.0, -v * s, v * c, 0.0]);
            // Exact kinematic state derivative [v, a] with the circular
            // centripetal acceleration a = -n^2 * r.
            let a = R_ORBIT_KM * n_rad_s * n_rad_s;
            derivatives.extend_from_slice(&[-v * s, v * c, 0.0, -a * c, -a * s, 0.0]);
        }
        Trajectory::new(
            times.clone(),
            states,
            6,
            earth_frame(),
            UnitSystem::DimensionalKm,
            metadata(times.len()),
            with_derivatives.then_some(derivatives),
        )
        .expect("fixture trajectory should build")
    }

    /// The circular pair: satellite A (transmit end) at rate `N_A`, phase
    /// 0; satellite B (receive end) at rate `N_B`, phase `DELTA0`.
    fn circular_pair(
        t_end_s: f64,
        knot_dt_s: f64,
        with_derivatives: bool,
    ) -> (Trajectory, Trajectory) {
        (
            circular_trajectory(N_A_RAD_S, 0.0, t_end_s, knot_dt_s, with_derivatives),
            circular_trajectory(N_B_RAD_S, DELTA0_RAD, t_end_s, knot_dt_s, with_derivatives),
        )
    }

    fn crosslink_spec(tx_trajectory: Trajectory, rx_trajectory: Trajectory) -> LinkSpec {
        LinkSpec {
            tx: LinkEnd::SpacecraftAntenna {
                trajectory: tx_trajectory,
                comms: spacecraft_subsystem(),
            },
            transmitter: "sc-tx".to_string(),
            rx: LinkEnd::SpacecraftAntenna {
                trajectory: rx_trajectory,
                comms: spacecraft_subsystem(),
            },
            receiver: "sc-rx".to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: REQUIRED_EBN0_DB,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            modem: None,
        }
    }

    fn earth_occluders() -> Vec<BodyRegistryKey> {
        vec![BodyRegistryKey::new("earth").expect("earth id should build")]
    }

    fn circular_request(
        (tx_trajectory, rx_trajectory): (Trajectory, Trajectory),
        occluders: Vec<BodyRegistryKey>,
        closure_threshold_db: f64,
        time_span: (f64, f64),
    ) -> CrosslinkContactRequest {
        CrosslinkContactRequest {
            link: crosslink_spec(tx_trajectory, rx_trajectory),
            occluders,
            skimming_altitude_km: 0.0,
            closure_threshold_db,
            time_span,
            sample_step_s: STEP_S,
            central_mu_km3_s2: 0.0,
            access_config: AccessConfig::default(),
        }
    }

    /// C4 modem fixture: the 4-rung DVB-S2 ladder under
    /// threshold-hysteresis ACM (the `comms/contacts.rs` fixture).
    const MODEM_SYMBOL_RATE_HZ: f64 = 5.0e6;
    fn modem_config() -> ModemConfig {
        ModemConfig {
            symbol_rate_hz: MODEM_SYMBOL_RATE_HZ,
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

    /// `M0 = margin_db + fspl_db` of any evaluated breakdown (constant in
    /// range under IdealPointing free space): margin >= T iff
    /// range <= r_star with `fspl_db(r_star, f) = M0 - T`.
    fn m0_of(budget: &LinkBudget) -> f64 {
        let sample = LinkSample::ideal_free_space(1000.0).expect("valid probe sample");
        let probe = budget.evaluate(&sample).expect("valid probe evaluation");
        probe.margin_db + probe.fspl_db
    }

    fn compute_with_identity_spice(
        request: CrosslinkContactRequest,
    ) -> LeibnizResult<CrosslinkContactResult> {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        CrosslinkContactService::compute(request, ctx)
    }

    fn expect_rejection(request: CrosslinkContactRequest, needle: &str) {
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
            assert_eq!(
                a.tca_epoch_et().map(f64::to_bits),
                b.tca_epoch_et().map(f64::to_bits),
                "window {i} tca epoch"
            );
            assert_eq!(
                a.tca_range_km().map(f64::to_bits),
                b.tca_range_km().map(f64::to_bits),
                "window {i} tca range"
            );
        }
    }

    /// All six numeric series columns plus the modem/occlusion columns
    /// for bit-identical replay assertions.
    fn sample_bits(
        sample: &CrosslinkSamplePoint,
    ) -> ([u64; 6], Option<u64>, Option<&'static str>, bool) {
        (
            [
                sample.t_et_s,
                sample.range_km,
                sample.range_rate_km_s,
                sample.doppler_hz,
                sample.doppler_rate_hz_s,
                sample.margin_db,
            ]
            .map(f64::to_bits),
            sample.achieved_info_rate_bps.map(f64::to_bits),
            sample.selected_modcod,
            sample.occluded,
        )
    }

    // -----------------------------------------------------------------
    // Tests
    // -----------------------------------------------------------------

    /// MILESTONE KEY TEST: with a hugely negative closure threshold the
    /// link gate can never be the composite max, so the ISL windows equal
    /// a direct `compute_access` run with one identically-configured
    /// `OcclusionConstraint` BIT-FOR-BIT (the C2 equivalence trick).
    /// Non-vacuous: at least one window AND at least one blocked gap
    /// inside the span.
    #[test]
    fn isl_windows_equal_access_windows_when_rf_unconstrained() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let request = circular_request(
            circular_pair(SPAN_END_S, 1.0, true),
            earth_occluders(),
            -1.0e6,
            (0.0, SPAN_END_S),
        );

        // Direct access-engine oracle: same trajectories, one
        // identically-configured occlusion constraint, same span/step/
        // config, same ctx.
        let oracle_occlusion = OcclusionConstraint::new(
            &request.occluders,
            Frame::body_j2000("earth"),
            request.skimming_altitude_km,
        )
        .expect("oracle occlusion should build");
        let oracle_constraints: [&dyn AccessConstraint; 1] = [&oracle_occlusion];
        let (tx_trajectory, rx_trajectory) =
            crosslink_trajectories(&request.link).expect("crosslink ends");
        let oracle_windows = compute_access(
            tx_trajectory,
            rx_trajectory,
            &oracle_constraints,
            request.time_span,
            request.sample_step_s,
            &request.access_config,
            &ctx,
        )
        .expect("oracle access should compute");

        let result =
            CrosslinkContactService::compute(request, ctx).expect("crosslink compute should run");

        assert!(!result.windows.is_empty(), "no ISL window found");
        assert_windows_bit_identical(&result.windows, &oracle_windows);

        // Non-vacuous: the pair must be both visible and earth-blocked
        // inside the span (a blocked gap exists).
        assert!(
            result.series.iter().any(|sample| sample.occluded),
            "no blocked sample: the equivalence would be vacuous"
        );
        assert!(
            result.series.iter().any(|sample| !sample.occluded),
            "no clear sample: the equivalence would be vacuous"
        );
        let total_window_s: f64 = result.windows.iter().map(|w| w.duration_s()).sum();
        assert!(
            total_window_s < SPAN_END_S - STEP_S,
            "windows cover the whole span ({total_window_s} s): no blocked gap"
        );
    }

    /// MILESTONE KEY TEST: Earth-limb blockage epochs against the closed
    /// form. The chord between two satellites at radius R separated by
    /// central angle `s` passes within `R*|cos(s/2)|` of the center, so
    /// with `s_crit = 2*acos(Re/R)` the line of sight is blocked exactly
    /// for `s` in the open interval `(s_crit, 2*pi - s_crit)`. With
    /// `s(t) = DELTA0 + 1e-3*t` the expected windows are `[0, t1]` and
    /// `[t2, 6000]` with `t1 = (s_crit - DELTA0)/1e-3` and
    /// `t2 = (2*pi - s_crit - DELTA0)/1e-3`, each Brent-refined edge
    /// within 1e-3 s of the closed form (brent_tol_s 1e-6).
    #[test]
    fn earth_limb_blockage_epochs_analytic() {
        let earth_radius_km = global_body_registry()
            .get("earth")
            .expect("earth should be registered")
            .radius_km;
        let s_crit = 2.0 * (earth_radius_km / R_ORBIT_KM).acos();
        let t1 = (s_crit - DELTA0_RAD) / SEPARATION_RATE_RAD_S;
        let t2 = (2.0 * PI - s_crit - DELTA0_RAD) / SEPARATION_RATE_RAD_S;
        assert!(0.0 < t1 && t1 < t2 && t2 < SPAN_END_S, "fixture geometry");

        let mut request = circular_request(
            circular_pair(SPAN_END_S, 1.0, true),
            earth_occluders(),
            -1.0e6,
            (0.0, SPAN_END_S),
        );
        request.access_config = AccessConfig {
            brent_tol_s: 1.0e-6,
            ..AccessConfig::default()
        };
        let result = compute_with_identity_spice(request).expect("compute should succeed");

        assert_eq!(
            result.windows.len(),
            2,
            "expected exactly the [0, t1] and [t2, 6000] windows, got {:?}",
            result.windows
        );
        let edges = [
            (result.windows[0].start_epoch_et(), 0.0, "window 0 start"),
            (result.windows[0].end_epoch_et(), t1, "window 0 end"),
            (result.windows[1].start_epoch_et(), t2, "window 1 start"),
            (result.windows[1].end_epoch_et(), SPAN_END_S, "window 1 end"),
        ];
        for (got, expected, what) in edges {
            assert!(
                (got - expected).abs() <= 1.0e-3,
                "{what}: {got} vs closed form {expected} (delta {})",
                got - expected
            );
        }

        // The occluded flag is true exactly at sample epochs strictly
        // inside (t1, t2).
        assert!(!result.series.is_empty());
        for sample in &result.series {
            let expected_occluded = sample.t_et_s > t1 && sample.t_et_s < t2;
            assert_eq!(
                sample.occluded, expected_occluded,
                "sample at {} s: occluded {} vs expected {expected_occluded}",
                sample.t_et_s, sample.occluded
            );
        }
        assert!(result.series.iter().any(|s| s.occluded));
        assert!(result.series.iter().any(|s| !s.occluded));
    }

    /// Series closed forms at knot epochs (knots on the 60 s sample grid,
    /// so interpolation is exact; mu = 0, force-free): with the
    /// separation `s(t) = DELTA0 + 1e-3*t` staying below pi across the
    /// span, `range = 2*R*sin(s/2)`, `range_rate = R*k*cos(s/2)` with
    /// `k = 1e-3` and the FROZEN sign (positive = opening while `s` grows
    /// toward pi), Doppler the raw first-order formula, and the Doppler
    /// rate the FORCE-FREE oracle
    /// `-(f*1000/c) * (|v_rel|^2 - rho_dot^2)/rho` from the closed-form
    /// relative vectors: at mu = 0 the service models ZERO acceleration
    /// at both ends — the kinematic centripetal acceleration of the
    /// circular fixture is deliberately absent from the v1 model.
    #[test]
    fn series_closed_forms_at_knot_epochs() {
        const T_END_S: f64 = 1800.0;
        let mut request = circular_request(
            circular_pair(T_END_S, 60.0, false),
            Vec::new(),
            0.0,
            (0.0, T_END_S),
        );
        request.sample_step_s = 60.0;
        let budget = request.link.budget().expect("budget should build");
        let frequency_hz = budget.frequency_hz();

        // Empty occluders: the whole run needs no SPICE at all.
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let result =
            CrosslinkContactService::compute(request, ctx).expect("compute should succeed");
        assert_eq!(result.series.len(), 31);

        for (i, sample) in result.series.iter().enumerate() {
            let t = 60.0 * i as f64;
            assert_eq!(sample.t_et_s.to_bits(), t.to_bits(), "sample {i} time");
            let s = DELTA0_RAD + SEPARATION_RATE_RAD_S * t;
            assert!(s < PI, "fixture keeps the separation below pi");

            // Range: 2*R*sin(s/2), 1e-9 relative.
            let expected_range_km = 2.0 * R_ORBIT_KM * (s / 2.0).sin();
            let rel = ((sample.range_km - expected_range_km) / expected_range_km).abs();
            assert!(
                rel <= 1e-9,
                "sample {i} range {} vs closed form {expected_range_km}, relative {rel}",
                sample.range_km
            );

            // Range rate: R*k*cos(s/2), 1e-9 relative, FROZEN sign
            // (opening positive while s grows toward pi).
            let expected_range_rate = R_ORBIT_KM * SEPARATION_RATE_RAD_S * (s / 2.0).cos();
            assert!(
                expected_range_rate > 0.0 && sample.range_rate_km_s > 0.0,
                "sample {i} sign"
            );
            let rel = ((sample.range_rate_km_s - expected_range_rate) / expected_range_rate).abs();
            assert!(
                rel <= 1e-9,
                "sample {i} range rate {} vs closed form {expected_range_rate}, relative {rel}",
                sample.range_rate_km_s
            );

            // Doppler: raw-f64 first-order formula, 1e-9 relative.
            let expected_doppler_hz =
                -(frequency_hz * expected_range_rate * 1000.0 / 299_792_458.0);
            let rel = ((sample.doppler_hz - expected_doppler_hz) / expected_doppler_hz).abs();
            assert!(
                rel <= 1e-9,
                "sample {i} doppler {} vs raw {expected_doppler_hz}, relative {rel}",
                sample.doppler_hz
            );

            // Doppler rate: FORCE-FREE oracle from the closed-form
            // relative vectors (a_rel = 0 at mu = 0).
            let (sin_a, cos_a) = (N_A_RAD_S * t).sin_cos();
            let theta_b = DELTA0_RAD + N_B_RAD_S * t;
            let (sin_b, cos_b) = theta_b.sin_cos();
            let r_rel = [
                R_ORBIT_KM * (cos_b - cos_a),
                R_ORBIT_KM * (sin_b - sin_a),
                0.0,
            ];
            let v_rel = [
                R_ORBIT_KM * (N_A_RAD_S * sin_a - N_B_RAD_S * sin_b),
                R_ORBIT_KM * (N_B_RAD_S * cos_b - N_A_RAD_S * cos_a),
                0.0,
            ];
            let rho = norm3(r_rel);
            let rho_dot = dot3(r_rel, v_rel) / rho;
            let rho_ddot = (dot3(v_rel, v_rel) - rho_dot * rho_dot) / rho;
            let expected_rate_hz_s = -(frequency_hz * 1000.0 / 299_792_458.0) * rho_ddot;
            let rel = ((sample.doppler_rate_hz_s - expected_rate_hz_s) / expected_rate_hz_s).abs();
            assert!(
                rel <= 1e-9,
                "sample {i} doppler rate {} vs force-free oracle {expected_rate_hz_s}, \
                 relative {rel}",
                sample.doppler_rate_hz_s
            );

            // Margin: bit-equal to the direct budget evaluation at the
            // sample's own range (IdealPointing free space).
            let link_sample =
                LinkSample::ideal_free_space(sample.range_km).expect("valid free-space sample");
            let expected_margin_db = budget
                .evaluate(&link_sample)
                .expect("valid budget evaluation")
                .margin_db;
            assert_eq!(
                sample.margin_db.to_bits(),
                expected_margin_db.to_bits(),
                "sample {i} margin"
            );

            // Empty occluders: never blocked.
            assert!(!sample.occluded, "sample {i} occluded flag");
        }
    }

    /// The documented v1 two-body point-mass Doppler-rate model at
    /// NONZERO mu (the single home shared with the C4 ground series in
    /// `comms/link/service.rs`): at knot epochs the series
    /// `doppler_rate_hz_s` matches the closed-form oracle with
    /// `a_rel = -mu * (r_rx/|r_rx|^3 - r_tx/|r_tx|^3)` — both ends on
    /// the same circle of radius R, so `a_rel = -(mu/R^3) * r_rel` —
    /// pinning the crosslink series to the exact point-mass expression.
    #[test]
    fn series_doppler_rate_two_body_mu_oracle() {
        const T_END_S: f64 = 1800.0;
        const MU_KM3_S2: f64 = 398_600.441_8;
        let mut request = circular_request(
            circular_pair(T_END_S, 60.0, false),
            Vec::new(),
            0.0,
            (0.0, T_END_S),
        );
        request.sample_step_s = 60.0;
        request.central_mu_km3_s2 = MU_KM3_S2;
        let budget = request.link.budget().expect("budget should build");
        let frequency_hz = budget.frequency_hz();

        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let result =
            CrosslinkContactService::compute(request, ctx).expect("compute should succeed");
        assert_eq!(result.series.len(), 31);

        for (i, sample) in result.series.iter().enumerate() {
            let t = 60.0 * i as f64;
            // Closed-form relative vectors of the circular pair.
            let (sin_a, cos_a) = (N_A_RAD_S * t).sin_cos();
            let theta_b = DELTA0_RAD + N_B_RAD_S * t;
            let (sin_b, cos_b) = theta_b.sin_cos();
            let r_rel = [
                R_ORBIT_KM * (cos_b - cos_a),
                R_ORBIT_KM * (sin_b - sin_a),
                0.0,
            ];
            let v_rel = [
                R_ORBIT_KM * (N_A_RAD_S * sin_a - N_B_RAD_S * sin_b),
                R_ORBIT_KM * (N_B_RAD_S * cos_b - N_A_RAD_S * cos_a),
                0.0,
            ];
            // Two-body point mass at BOTH ends, |r| = R at both:
            // a_rel = -(mu/R^3) * r_rel.
            let k = -MU_KM3_S2 / (R_ORBIT_KM * R_ORBIT_KM * R_ORBIT_KM);
            let a_rel = scale3(r_rel, k);
            let rho = norm3(r_rel);
            let rho_dot = dot3(r_rel, v_rel) / rho;
            let rho_ddot = (dot3(v_rel, v_rel) + dot3(r_rel, a_rel) - rho_dot * rho_dot) / rho;
            let expected_rate_hz_s = -(frequency_hz * 1000.0 / 299_792_458.0) * rho_ddot;
            let rel = ((sample.doppler_rate_hz_s - expected_rate_hz_s) / expected_rate_hz_s).abs();
            assert!(
                rel <= 1e-9,
                "sample {i} doppler rate {} vs two-body oracle {expected_rate_hz_s}, \
                 relative {rel}",
                sample.doppler_rate_hz_s
            );
        }
    }

    /// No-SPICE end-agnostic proof: with empty occluders and the
    /// `NullSpice` stub (every frame query panics) the crosslink path
    /// computes end to end — it never touches topocentric or body-fixed
    /// machinery. The occluded flag is false at every sample and the
    /// windows bit-equal a pure link-gate `compute_access` run.
    #[test]
    fn no_spice_end_to_end_with_pure_link_gate_windows() {
        let request = circular_request(
            circular_pair(SPAN_END_S, 60.0, false),
            Vec::new(),
            0.0,
            (0.0, SPAN_END_S),
        );
        // Tune the threshold so the link gate binds inside the span:
        // closure iff range <= 5000 km (the geometry sweeps ~2782 km up
        // through 14000 km and back down to ~817 km).
        let budget = request.link.budget().expect("budget should build");
        let threshold_db = m0_of(&budget)
            - fspl_db(5000.0, budget.frequency_hz()).expect("valid closure path loss");
        let mut request = request;
        request.closure_threshold_db = threshold_db;

        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        // Pure link-gate oracle on the identical inputs.
        let link_gate = LinkClosureConstraint::new(budget, threshold_db)
            .expect("oracle link gate should build");
        let oracle_constraints: [&dyn AccessConstraint; 1] = [&link_gate];
        let (tx_trajectory, rx_trajectory) =
            crosslink_trajectories(&request.link).expect("crosslink ends");
        let oracle_windows = compute_access(
            tx_trajectory,
            rx_trajectory,
            &oracle_constraints,
            request.time_span,
            request.sample_step_s,
            &request.access_config,
            &ctx,
        )
        .expect("oracle access should compute");

        let result = CrosslinkContactService::compute(request, ctx)
            .expect("no-spice crosslink compute should succeed");

        assert_windows_bit_identical(&result.windows, &oracle_windows);
        assert!(!result.windows.is_empty(), "the link gate should open");
        let total_window_s: f64 = result.windows.iter().map(|w| w.duration_s()).sum();
        assert!(
            total_window_s < SPAN_END_S - STEP_S,
            "the link gate should also close somewhere inside the span"
        );
        for (i, sample) in result.series.iter().enumerate() {
            assert!(!sample.occluded, "sample {i}: empty occluders never block");
        }
    }

    /// Modem columns: the modem-None and modem-Some runs have
    /// bit-identical windows and pre-modem columns (the modem layer only
    /// READS the evaluated C/N0), and `achieved_info_rate_bps` bit-equals
    /// the public recompute via `ber_for_modcod` + `frame_error_rate` at
    /// the selected rung. The ACM state evolves over ALL samples
    /// including occluded ones (the documented C4 v1 simplification).
    #[test]
    fn modem_columns_recompute_and_pre_modem_bit_identical() {
        let request_none = circular_request(
            circular_pair(SPAN_END_S, 60.0, false),
            earth_occluders(),
            0.0,
            (0.0, SPAN_END_S),
        );
        let mut request_modem = request_none.clone();
        request_modem.link.modem = Some(modem_config());
        let budget = request_none.link.budget().expect("budget should build");

        let plain = compute_with_identity_spice(request_none).expect("modem-None run");
        let with_modem = compute_with_identity_spice(request_modem).expect("modem-Some run");

        assert_windows_bit_identical(&with_modem.windows, &plain.windows);
        assert_eq!(plain.series.len(), with_modem.series.len());
        assert!(!plain.series.is_empty());
        assert!(
            plain.series.iter().any(|s| s.occluded),
            "non-vacuous: the modem must step over occluded samples too"
        );

        for (i, (a, b)) in plain
            .series
            .iter()
            .zip(with_modem.series.iter())
            .enumerate()
        {
            // Pre-modem columns bit-identical; the occlusion flag agrees.
            assert_eq!(
                sample_bits(a).0,
                sample_bits(b).0,
                "sample {i} pre-modem columns"
            );
            assert_eq!(a.occluded, b.occluded, "sample {i} occluded flag");
            assert!(a.selected_modcod.is_none() && a.achieved_info_rate_bps.is_none());

            // Public recompute of the achieved rate at the selected rung.
            let id = b.selected_modcod.expect("modem column should be populated");
            let modcod = ModCodRegistry::find(id).expect("selected id should resolve");
            let link_sample =
                LinkSample::ideal_free_space(b.range_km).expect("valid free-space sample");
            let cn0_dbhz = budget
                .evaluate(&link_sample)
                .expect("valid budget evaluation")
                .cn0_dbhz;
            let ebn0_db = cn0_dbhz - db(MODEM_SYMBOL_RATE_HZ * modcod.spectral_efficiency_bits_hz);
            let fer = frame_error_rate(ber_for_modcod(modcod, ebn0_db), modcod.frame_bits);
            let expected_bps =
                MODEM_SYMBOL_RATE_HZ * modcod.spectral_efficiency_bits_hz * (1.0 - fer);
            let got_bps = b
                .achieved_info_rate_bps
                .expect("modem column should be populated");
            assert_eq!(
                got_bps.to_bits(),
                expected_bps.to_bits(),
                "sample {i} achieved rate {got_bps} vs recompute {expected_bps}"
            );
        }
    }

    #[test]
    fn validation_rejections() {
        let base = || {
            circular_request(
                circular_pair(SPAN_END_S, 60.0, false),
                earth_occluders(),
                0.0,
                (0.0, SPAN_END_S),
            )
        };

        // A non-crosslink link names the actual direction.
        let mut request = base();
        request.link.rx = LinkEnd::GroundTerminal {
            terminal: GroundTerminalSpec::new(
                GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 5.0, "earth", 6378.137)
                    .expect("test ground station should be valid"),
            )
            .with_antennas(vec![
                AntennaSpec::new(
                    "dish",
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    gaussian(60.0, 0.01),
                    Polarization::Rhcp,
                )
                .expect("antenna should build"),
            ])
            .expect("antennas should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "sc-rx",
                    "dish",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
                    0.0,
                )
                .expect("receiver should build"),
            ])
            .expect("receivers should validate"),
        };
        expect_rejection(request, "downlink");

        // NaN closure threshold names the field.
        let mut request = base();
        request.closure_threshold_db = f64::NAN;
        expect_rejection(request, "closure_threshold_db");

        // Zero Brent tolerance names the access_config field.
        let mut request = base();
        request.access_config.brent_tol_s = 0.0;
        expect_rejection(request, "brent_tol_s");

        // Catalog membership is not a structural request property; the
        // service resolves it against the evaluation context.
        let mut request = base();
        request.occluders = vec![BodyRegistryKey::new("xplanet").expect("id should build")];
        request
            .clone()
            .validate()
            .expect("a canonical body identity is structurally valid");
        let error = compute_with_identity_spice(request)
            .expect_err("a body absent from the caller context must be rejected");
        assert!(error.to_string().contains("xplanet"));

        // Negative skimming altitude names the field.
        let mut request = base();
        request.skimming_altitude_km = -1.0;
        expect_rejection(request, "skimming_altitude_km");

        // NaN mu names the field.
        let mut request = base();
        request.central_mu_km3_s2 = f64::NAN;
        expect_rejection(request, "central_mu_km3_s2");

        // Span past the upper trajectory bound (both trajectories).
        let mut request = base();
        request.time_span = (0.0, SPAN_END_S + 100.0);
        expect_rejection(request, "trajectory time bounds");

        // Span before the lower bound is rejected too, naming the tx end
        // (checked first).
        let mut request = base();
        request.time_span = (-100.0, SPAN_END_S);
        expect_rejection(request, "tx trajectory time bounds");

        // A shorter RECEIVE trajectory is checked as well (the span must
        // be contained in BOTH ends).
        let mut request = base();
        request.link.rx = LinkEnd::SpacecraftAntenna {
            trajectory: circular_trajectory(N_B_RAD_S, DELTA0_RAD, 3000.0, 60.0, false),
            comms: spacecraft_subsystem(),
        };
        expect_rejection(request, "rx trajectory time bounds");

        // Zero sample step names the field.
        let mut request = base();
        request.sample_step_s = 0.0;
        expect_rejection(request, "sample_step_s");

        // Sample-count cap (batch idiom).
        let mut request = base();
        request.sample_step_s = 1.0e-3;
        expect_rejection(request, "exceeds the supported limit");

        // A recentring helper for the frame-origin cases.
        let recentered = |n_rad_s: f64, delta0_rad: f64, origin: &str| {
            let earth_trajectory =
                circular_trajectory(n_rad_s, delta0_rad, SPAN_END_S, 60.0, false);
            Trajectory::new(
                earth_trajectory.times().to_vec(),
                earth_trajectory.states_flat().to_vec(),
                6,
                Frame {
                    origin: FrameOrigin::CentralBody(
                        BodyRegistryKey::new(origin).expect("fixture origin must be valid"),
                    ),
                    axes: FrameAxes::Inertial(InertialAxes::J2000),
                },
                UnitSystem::DimensionalKm,
                metadata(earth_trajectory.times().len()),
                None,
            )
            .expect("recentered fixture trajectory should build")
        };

        // MIXED frame origins are rejected UNCONDITIONALLY — even with
        // EMPTY occluders: the series/constraints difference raw states,
        // which would silently omit the body-to-body offset (e.g. a
        // cislunar relay-to-user leg).
        let mut request = base();
        request.occluders = Vec::new();
        request.link.tx = LinkEnd::SpacecraftAntenna {
            trajectory: recentered(N_A_RAD_S, 0.0, "moon"),
            comms: spacecraft_subsystem(),
        };
        expect_rejection(request, "frame origins");

        // Same non-Earth origin with non-empty occluders is valid: the
        // occlusion source frame is derived from the transmit provider rather
        // than defaulting to Earth.
        let mut request = base();
        request.link.tx = LinkEnd::SpacecraftAntenna {
            trajectory: recentered(N_A_RAD_S, 0.0, "mars"),
            comms: spacecraft_subsystem(),
        };
        request.link.rx = LinkEnd::SpacecraftAntenna {
            trajectory: recentered(N_B_RAD_S, DELTA0_RAD, "mars"),
            comms: spacecraft_subsystem(),
        };
        request
            .validate()
            .expect("same Mars origin with explicit occluders should validate");

        // The same-origin Mars pair with EMPTY occluders also validates.
        let mut request = base();
        request.occluders = Vec::new();
        request.link.tx = LinkEnd::SpacecraftAntenna {
            trajectory: recentered(N_A_RAD_S, 0.0, "mars"),
            comms: spacecraft_subsystem(),
        };
        request.link.rx = LinkEnd::SpacecraftAntenna {
            trajectory: recentered(N_B_RAD_S, DELTA0_RAD, "mars"),
            comms: spacecraft_subsystem(),
        };
        request
            .validate()
            .expect("same non-earth origin with empty occluders should validate");

        // Case-insensitive origin comparison: 'Earth' vs 'earth' is the
        // SAME center and validates.
        let mut request = base();
        request.occluders = Vec::new();
        request.link.tx = LinkEnd::SpacecraftAntenna {
            trajectory: recentered(N_A_RAD_S, 0.0, "Earth"),
            comms: spacecraft_subsystem(),
        };
        request
            .validate()
            .expect("case-insensitive matching origins should validate");
    }

    /// A frame failure in the occlusion constraint is distinct from a valid
    /// run with no access windows.
    #[test]
    fn spice_failure_is_an_error_not_no_access() {
        let request = circular_request(
            circular_pair(SPAN_END_S, 60.0, false),
            earth_occluders(),
            -1.0e6,
            (0.0, SPAN_END_S),
        );
        let spice = FailSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let error = CrosslinkContactService::compute(request, ctx).unwrap_err();
        assert!(error.to_string().contains("spice frame data unavailable"));
    }

    /// MILESTONE KEY TEST (determinism invariant): two identical computes
    /// are bit-identical across every f64 column, the selected_modcod
    /// sequence, the occluded sequence, and the window epochs.
    #[test]
    fn two_identical_computes_bit_identical() {
        let request = || {
            let mut request = circular_request(
                circular_pair(SPAN_END_S, 1.0, true),
                earth_occluders(),
                0.0,
                (0.0, SPAN_END_S),
            );
            request.link.modem = Some(modem_config());
            request
        };
        let first = compute_with_identity_spice(request()).expect("first run should succeed");
        let second = compute_with_identity_spice(request()).expect("second run should succeed");

        assert_eq!(first.series.len(), second.series.len());
        assert!(!first.series.is_empty());
        for (i, (a, b)) in first.series.iter().zip(second.series.iter()).enumerate() {
            assert_eq!(sample_bits(a), sample_bits(b), "series sample {i} differs");
        }
        assert!(!first.windows.is_empty());
        assert_windows_bit_identical(&first.windows, &second.windows);
    }
}
