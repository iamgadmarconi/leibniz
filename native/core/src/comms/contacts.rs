//! `ContactService` (C2, plan APPLICATION layer): RF-feasible contact
//! windows (elevation AND link closure AND optional extra constraints
//! through the unchanged access engine) plus a per-sample contact series
//! over a propagated pass.
//!
//! FROZEN conventions: time is TDB `et` seconds past J2000;
//! `margin_db = achieved - required`; the closure switching function is
//! `g = closure_threshold_db - margin_db` with `g < 0` = access; Doppler
//! `f_rx = f_tx * (1 - range_rate/c)` with positive range rate = opening,
//! the rate its exact time derivative; azimuth from North toward East in
//! `[0, 2*pi)`. Series columns per sample: `t_et_s` (absolute `et` s),
//! `azimuth_rad` (rad), `elevation_rad` (rad), `range_km` (km),
//! `range_rate_km_s` (km/s, positive = opening), `doppler_hz` (Hz,
//! first-order shift `f_rx - f_tx`), `doppler_rate_hz_s` (Hz/s, the exact
//! analytic time derivative of the shift through the shared
//! `sample_range_acceleration` helper), `selected_modcod` /
//! `achieved_info_rate_bps` (the C4 modem columns, `None` when
//! `request.link.modem` is `None`; the modem layer only READS the
//! evaluated C/N0, so every pre-C4 column and the windows stay
//! bit-identical), `margin_db` (dB), `atmospheric_db` (dB, the per-sample
//! elevation and frequency dependent loss from the `environment/rf`
//! model selected by the request — exactly 0.0 under `FreeSpaceOnly`,
//! preserving C2 bit-identically), `above_min_elevation` (station-mask
//! visibility flag, mirroring the C1 link series: below-mask samples —
//! including through-the-planet geometry — carry physically meaningless
//! margins), `off_boresight_rad` (rad) / `pointing_loss_db` (dB) — the
//! C9 pointing columns: the attitude seam is now LIVE. When
//! `request.attitude` carries an `AttitudeSource`, the spacecraft-antenna
//! off-boresight angle (attitude-rotated body boresight against the
//! station line of sight, `comms/link/pointing.rs` single home) enters
//! the frozen C1 chain on the direction-resolved pointed end (downlink =
//! transmit, uplink = receive) in BOTH the link-closure gate and the
//! series, and both columns fill in; when `request.attitude` is `None`
//! both columns stay `None`, the `LinkSample` angles stay the literal
//! 0.0, and every pre-C9 column and the windows stay bit-identical.
//! Fully deterministic (no RNG): bit-identical replay is a
//! test invariant. The grid-snap, direction-resolution, range-
//! acceleration, and modem-column logic is reused from
//! `comms/link/service.rs` (single home), never duplicated here.

use std::sync::Arc;

use crate::{
    analysis::{
        access::{
            AccessConfig, AccessConstraint, AccessPass, ConstraintWork, ElevationConstraint,
            StateProvider, compute_access,
        },
        adcs::AttitudeSource,
    },
    comms::{
        constraints::LinkClosureConstraint,
        input_budget::CommsInputBudget,
        link::{
            budget::{LinkBudget, LinkDirection, LinkSample},
            pointing::{AttitudePointing, PointedEnd, off_boresight_rad, pointing_loss_db},
            service::{
                LinkBudgetRequest, ModemSeriesState, resolve_link_ends, sample_count,
                sample_range_acceleration,
            },
        },
        modem::doppler::{doppler_rate_hz_s, doppler_shift_hz},
    },
    environment::{
        frames::{FrameAxes, TopocentricFrame, orientation::j2000_to_axes_rotation},
        rf::build_rf_propagation,
    },
    math::numerics::math::sub3,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::{Validatable, Validated},
    },
};

/// Validated-input request for one RF-feasible contact search: a link
/// (trajectory, terminal, RF chains, direction, rate, requirement) plus
/// the closure threshold and access-engine tuning.
#[derive(Debug, Clone)]
pub struct ContactRequest {
    /// The unidirectional link evaluated over the pass (carries the
    /// trajectory, ground terminal, spacecraft RF chain, direction, named
    /// ends, rate, requirement, time span, and sample step).
    pub link: LinkBudgetRequest,
    /// Closure threshold, dB: the link closes iff
    /// `margin_db >= closure_threshold_db` (FROZEN margin sign).
    pub closure_threshold_db: f64,
    /// Root-finder / TCA tuning forwarded to the access engine.
    pub access_config: AccessConfig,
    /// Optional attitude-driven spacecraft-antenna pointing (C9): `None`
    /// means ideal pointing (zero off-boresight at both ends — the exact
    /// pre-C9 behavior). `Some` samples the body-to-inertial attitude per
    /// instant and drives the spacecraft antenna on the
    /// direction-resolved pointed end (downlink = transmit, uplink =
    /// receive) in both the link-closure gate and the series; its
    /// `time_bounds` must contain `link.time_span`.
    pub attitude: Option<Arc<dyn AttitudeSource>>,
}

/// One evaluated sample instant of the contact series: topocentric
/// geometry, first-order Doppler, and the link margin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactSamplePoint {
    /// Sample time, absolute `et` seconds (TDB past J2000).
    pub t_et_s: f64,
    /// Azimuth from North toward East, rad, in `[0, 2*pi)`.
    pub azimuth_rad: f64,
    /// Elevation above the station's local horizon, rad.
    pub elevation_rad: f64,
    /// Slant range, km.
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
    /// layer is absent (`request.link.modem = None`).
    pub selected_modcod: Option<&'static str>,
    /// Achieved information rate `rate * (1 - FER)`, bit/s; `None` means
    /// the modem layer is absent (`request.link.modem = None`).
    pub achieved_info_rate_bps: Option<f64>,
    /// Link margin, dB (FROZEN sign: `margin_db = achieved - required`).
    pub margin_db: f64,
    /// Atmospheric loss applied at this instant, dB (elevation and
    /// frequency dependent per sample; exactly 0.0 under `FreeSpaceOnly`).
    pub atmospheric_db: f64,
    /// Spacecraft-antenna off-boresight angle at this instant, rad (C9);
    /// `None` means ideal pointing (the pre-C9 behavior).
    pub off_boresight_rad: Option<f64>,
    /// Pointing loss applied at this instant, dB (C9); `None` means ideal
    /// pointing (the pre-C9 behavior).
    pub pointing_loss_db: Option<f64>,
    /// Whether the sample sits at or above the station's minimum elevation
    /// mask (C1 self-describing-row invariant: below the mask the
    /// free-space chain still reports large positive margins for
    /// physically meaningless — e.g. through-the-planet — geometry, so
    /// consumers must gate margin statistics on this flag).
    pub above_min_elevation: bool,
}

/// The contact search result: Brent-refined access windows plus the full
/// per-sample series (samples in strictly increasing time order).
#[derive(Debug, Clone)]
pub struct ContactResult {
    /// RF-feasible contact windows (elevation AND link closure AND every
    /// extra constraint, AND semantics through the access engine).
    pub windows: Vec<AccessPass>,
    /// Per-sample geometry/Doppler/margin series over the request span.
    pub series: Vec<ContactSamplePoint>,
}

impl Validatable for ContactRequest {
    /// Validate the request: the embedded [`LinkBudgetRequest`] carries
    /// the full C1 checks (direction-resolved RF chains, numeric chain
    /// bounds, finite positive step, span containment in the trajectory
    /// bounds, station-parent-body frame origin, dimensional-km units,
    /// sample cap); this adds the closure threshold and access-engine
    /// tuning checks.
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        let Self {
            link,
            closure_threshold_db,
            access_config,
            attitude,
        } = self;

        // (a) The heavy lifting: full C1 link-request validation.
        let link = link.validate()?.into_inner();

        // (b) Closure threshold must be finite (the FROZEN switching
        //     function g = closure_threshold_db - margin_db must stay
        //     meaningful for Brent).
        if !closure_threshold_db.is_finite() {
            return Err(LeibnizError::validation(format!(
                "contact request closure_threshold_db must be finite, got {closure_threshold_db}"
            )));
        }

        // (c) Access-engine tuning: tolerances finite and strictly
        //     positive, iteration budgets at least 1.
        for (value, field) in [
            (access_config.brent_tol_s, "brent_tol_s"),
            (access_config.tca_tol_s, "tca_tol_s"),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "contact request access_config.{field} must be finite and > 0, got {value}"
                )));
            }
        }
        for (value, field) in [
            (access_config.brent_max_iter, "brent_max_iter"),
            (access_config.tca_max_iter, "tca_max_iter"),
        ] {
            if value < 1 {
                return Err(LeibnizError::validation(format!(
                    "contact request access_config.{field} must be at least 1, got {value}"
                )));
            }
        }

        // (d) C9 attitude containment: the source's time bounds must
        //     contain the evaluated span EXACTLY (no slack). The
        //     `AttitudeSource` trait contract requires implementations to
        //     fail explicitly for epochs outside `time_bounds` and never
        //     clamp, so any slack here would admit spans whose edge
        //     samples a strictly conforming source must reject — the
        //     series and window gate would then both error mid-run, all AFTER
        //     validation succeeded. Exact containment keeps every epoch
        //     the engine can query inside the bounds.
        if let Some(source) = &attitude {
            let (span_start, span_end) = link.time_span;
            let (att_start, att_end) = source.time_bounds();
            if span_start < att_start || span_end > att_end {
                return Err(LeibnizError::validation(format!(
                    "contact request attitude source time bounds ({att_start}, {att_end}) must \
                     contain the link time_span ({span_start}, {span_end}): out-of-bounds epochs \
                     would fail the per-sample attitude query"
                )));
            }
        }

        Ok(Validated::new(Self {
            link,
            closure_threshold_db,
            access_config,
            attitude,
        }))
    }
}

/// Application service computing RF-feasible contact windows and the
/// per-sample contact series over a propagated pass.
pub struct ContactService;

impl ContactService {
    /// Validate the request, then run the access engine with the
    /// elevation + link-closure constraints (AND semantics) plus
    /// `extra_constraints` (in caller order), and evaluate the per-sample
    /// series on the SAME deterministic grid as the C1 link service.
    ///
    /// Observer = spacecraft trajectory, target = ground station (so the
    /// [`ElevationConstraint`] observer-is-the-spacecraft semantics hold
    /// and `tca_range_km` is the slant range). Windows are enriched with
    /// `max_elevation_rad` (max series elevation inside each window, or
    /// `None` when no sample falls inside — `compute_access` never sets
    /// it) and `target_id` (the station id); `observer_id` stays `None`
    /// (the trajectory endpoint has no id).
    ///
    /// Provider, frame, attitude, and constraint errors propagate loudly.
    pub fn compute(
        request: ContactRequest,
        extra_constraints: &[&dyn AccessConstraint],
        ctx: Context<'_>,
    ) -> LeibnizResult<ContactResult> {
        let extra_constraint_work = ConstraintWork::sum(extra_constraints.iter().copied())?;
        CommsInputBudget.validate_contact_extra_constraints(
            extra_constraints.len(),
            extra_constraint_work.leaf_evaluations(),
        )?;
        run_observed("comms.contacts", || {
            let request = request.validate()?.into_inner();

            // Resolve ends once (same FROZEN direction logic as
            // validation) and build the budget once for the whole pass.
            let (transmitter, tx_antenna, receiver, rx_antenna) = resolve_link_ends(&request.link)?;
            let budget = LinkBudget::from_ends(
                transmitter,
                tx_antenna,
                receiver,
                rx_antenna,
                request.link.bit_rate_bps,
                request.link.required_ebn0_db,
            )?;

            // Constraint stack (AND semantics): elevation first, the RF
            // link-closure gate second, then the caller's extras in order.
            // The gate carries the request's RF propagation model so the
            // Brent-refined window edges agree with the series margins
            // (`FreeSpaceOnly` keeps the C2 gate bit-identically).
            let station = request.link.terminal.station();
            let elevation =
                ElevationConstraint::new(station, StateProvider::frame(&request.link.trajectory))?;
            let mut link_gate =
                LinkClosureConstraint::new(budget.clone(), request.closure_threshold_db)?
                    .with_rf_propagation(request.link.rf_propagation)?;
            // C9 attitude wiring: derive the pointed end and its body
            // boresight from the ALREADY-resolved ends (FROZEN direction
            // convention: downlink = spacecraft transmits, uplink =
            // spacecraft receives; `resolve_link_ends` above already
            // rejected crosslinks, so that arm is unreachable). The same
            // pointing drives the window gate AND the series columns.
            let attitude_pointing: Option<(Arc<dyn AttitudeSource>, [f64; 3], PointedEnd)> =
                match &request.attitude {
                    Some(source) => {
                        let (boresight_b, end) = match request.link.direction {
                            LinkDirection::Downlink => {
                                (tx_antenna.boresight_b(), PointedEnd::Transmit)
                            }
                            LinkDirection::Uplink => {
                                (rx_antenna.boresight_b(), PointedEnd::Receive)
                            }
                            LinkDirection::Crosslink => unreachable!(
                                "resolve_link_ends rejects the crosslink direction before this \
                                 point"
                            ),
                        };
                        link_gate = link_gate.with_attitude_pointing(AttitudePointing::new(
                            Arc::clone(source),
                            boresight_b,
                            end,
                        )?);
                        Some((Arc::clone(source), boresight_b, end))
                    }
                    None => None,
                };
            let mut constraints: Vec<&dyn AccessConstraint> =
                Vec::with_capacity(2 + extra_constraints.len());
            constraints.push(&elevation);
            constraints.push(&link_gate);
            constraints.extend_from_slice(extra_constraints);

            // Windows: observer = spacecraft, target = station (the
            // GroundStationSpec StateProvider impl includes body
            // rotation in its J2000 state).
            let mut windows = compute_access(
                &request.link.trajectory,
                station,
                &constraints,
                request.link.time_span,
                request.link.sample_step_s,
                &request.access_config,
                &ctx,
            )?;

            // Series over the SAME deterministic grid as C1 (single-home
            // grid-snap logic; n >= 1 and n <= MAX_LINK_BUDGET_SAMPLES by
            // validation). Station topocentric frame and body-fixed axes
            // are hoisted; only the per-epoch rotation varies inside the
            // loop.
            let topo = TopocentricFrame::from_geodetic_spherical(
                station.lat_rad(),
                station.lon_rad(),
                station.alt_km(),
                station.body_radius_km(),
            );
            let body_axes = FrameAxes::BodyFixed(station.body_name().clone());
            let min_elevation_rad = station.min_elevation_rad();
            // Build the series RF propagation model once (same config as
            // the link gate; the factory re-validates as its own
            // single-source contract).
            let rf_model = build_rf_propagation(&request.link.rf_propagation)?;
            let station_ecef_km = topo.ecef_km();
            // C4 modem layer: resolve the ladder/policy ONCE for the whole
            // series when present; its ACM state evolves over ALL samples
            // including below-mask ones (documented v1 simplification on
            // `ModemSeriesState` — the single home in link/service.rs).
            let mut modem_state = match &request.link.modem {
                Some(config) => Some(ModemSeriesState::new(config)?),
                None => None,
            };
            let (start, end) = request.link.time_span;
            let n = sample_count(start, end, request.link.sample_step_s) as usize;
            let mut series = Vec::with_capacity(n);
            for i in 0..n {
                let t_et_s = start + (i as f64) * request.link.sample_step_s;
                // Provider and frame errors propagate loudly.
                let state = StateProvider::state_at(&request.link.trajectory, t_et_s, &ctx)?;
                let xf = j2000_to_axes_rotation(&body_axes, t_et_s, &ctx, None)?;
                // apply() rotates position AND velocity (rotation_rate),
                // so the ECEF velocity includes the Earth-rotation
                // transport term the range-rate/Doppler need.
                let ecef6 = xf.apply(&state);
                let aer = topo.azelrange_with_rates(
                    [ecef6[0], ecef6[1], ecef6[2]],
                    [ecef6[3], ecef6[4], ecef6[5]],
                );
                // The atmospheric term is supplied per sample by the
                // `environment/rf` model selected by `rf_propagation`
                // (elevation and frequency dependent; exactly 0.0 under
                // `FreeSpaceOnly`, preserving C2 bit-identically).
                // Below-mask samples get the floor-clamped attenuation on
                // physically meaningless rows, already flagged by
                // `above_min_elevation`.
                let atmospheric_db =
                    rf_model.attenuation_db(budget.frequency_hz(), aer.elevation_rad)?;
                // C9 pointing: with an attitude source, the
                // attitude-rotated body boresight against the station
                // line of sight yields the off-boresight angle on the
                // pointed end (the other end stays the literal 0.0);
                // without one, both angles stay the literal 0.0 and the
                // columns stay `None` — the pre-C9 series bit-identically.
                let (tx_off_boresight_rad, rx_off_boresight_rad, off_boresight, pointing_loss) =
                    match &attitude_pointing {
                        Some((source, boresight_b, end)) => {
                            // Errors propagate loudly (the documented
                            // series convention); the validation
                            // containment guard makes them unreachable in
                            // practice.
                            let q_bi = source.attitude_at(t_et_s)?;
                            // Station J2000 position: the body-fixed rest
                            // state through the inverse transform of this
                            // sample's `xf` — exactly the
                            // `sample_range_acceleration` pattern (single
                            // home in link/service.rs).
                            let inv = xf.inverse();
                            let st6 = inv.apply(&[
                                station_ecef_km[0],
                                station_ecef_km[1],
                                station_ecef_km[2],
                                0.0,
                                0.0,
                                0.0,
                            ]);
                            let los_i =
                                sub3([st6[0], st6[1], st6[2]], [state[0], state[1], state[2]]);
                            let theta = off_boresight_rad(q_bi, *boresight_b, los_i).map_err(
                                |error| {
                                    LeibnizError::runtime(format!(
                                        "contact pointing evaluation failed at epoch {t_et_s}: {error}"
                                    ))
                                },
                            )?;
                            let pointed_pattern = match end {
                                PointedEnd::Transmit => tx_antenna.pattern(),
                                PointedEnd::Receive => rx_antenna.pattern(),
                            };
                            let loss_db = pointing_loss_db(
                                pointed_pattern,
                                theta,
                                budget.frequency_hz(),
                            )
                            .map_err(|error| {
                                LeibnizError::runtime(format!(
                                    "contact pointing-loss evaluation failed at epoch {t_et_s}: {error}"
                                ))
                            })?;
                            let (tx_rad, rx_rad) = match end {
                                PointedEnd::Transmit => (theta, 0.0),
                                PointedEnd::Receive => (0.0, theta),
                            };
                            (tx_rad, rx_rad, Some(theta), Some(loss_db))
                        }
                        None => (0.0, 0.0, None, None),
                    };
                let link_sample = LinkSample::new(
                    aer.range_km,
                    tx_off_boresight_rad,
                    rx_off_boresight_rad,
                    atmospheric_db,
                )
                .map_err(|error| {
                    LeibnizError::runtime(format!(
                        "contact link sample validation failed at epoch {t_et_s}: {error}"
                    ))
                })?;
                let breakdown = budget.evaluate(&link_sample).map_err(|error| {
                    LeibnizError::runtime(format!(
                        "contact link budget evaluation failed at epoch {t_et_s}: {error}"
                    ))
                })?;
                let margin_db = breakdown.margin_db;
                // C4 Doppler columns: first-order shift from the projected
                // range rate plus the exact analytic rate through the
                // shared single-home helper (rho and rho_dot are
                // frame-invariant scalars, so the topocentric aer values
                // and the helper's inertial relative vectors agree — a
                // test asserts it).
                let doppler_hz = doppler_shift_hz(budget.frequency_hz(), aer.range_rate_km_s);
                let doppler_rate_hz_s = doppler_rate_hz_s(
                    budget.frequency_hz(),
                    sample_range_acceleration(
                        &xf,
                        &state,
                        station_ecef_km,
                        request.link.central_mu_km3_s2,
                    ),
                );
                // C4 modem columns: the modem layer only READS
                // breakdown.cn0_dbhz, so the pre-C4 columns and the link
                // gate are untouched. The achieved rate is physically
                // meaningful only where the link closes (the C6 throughput
                // integral gates on closure; frozen convention
                // rate * (1 - FER)).
                let (selected_modcod, achieved_info_rate_bps) = match modem_state.as_mut() {
                    Some(modem) => {
                        let (id, achieved_bps) = modem.step(breakdown.cn0_dbhz)?;
                        (Some(id), Some(achieved_bps))
                    }
                    None => (None, None),
                };
                series.push(ContactSamplePoint {
                    t_et_s,
                    azimuth_rad: aer.azimuth_rad,
                    elevation_rad: aer.elevation_rad,
                    range_km: aer.range_km,
                    range_rate_km_s: aer.range_rate_km_s,
                    doppler_hz,
                    doppler_rate_hz_s,
                    selected_modcod,
                    achieved_info_rate_bps,
                    margin_db,
                    atmospheric_db,
                    // C9 pointing columns: `None` = ideal pointing (the
                    // pre-C9 behavior); `Some` when the request carries an
                    // attitude source.
                    off_boresight_rad: off_boresight,
                    pointing_loss_db: pointing_loss,
                    // Same mask rule as the C1 link series (single home for
                    // the convention: link/service.rs).
                    above_min_elevation: aer.elevation_rad >= min_elevation_rad,
                });
            }

            // Enrich windows: compute_access never sets max_elevation_rad
            // (documented gotcha), so populate it from the series samples
            // inside each window (None when no sample falls inside).
            for window in &mut windows {
                let max_elevation_rad = series
                    .iter()
                    .filter(|sample| {
                        sample.t_et_s >= window.start_epoch_et()
                            && sample.t_et_s <= window.end_epoch_et()
                    })
                    .map(|sample| sample.elevation_rad)
                    .reduce(f64::max);
                window.set_max_elevation_rad(max_elevation_rad)?;
                window.set_labels(None, Some(station.id().to_owned()));
            }

            Ok(ContactResult { windows, series })
        })
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::{
        analysis::coverage::station::GroundStationSpec,
        comms::{
            link::{
                budget::{LinkDirection, fspl_db},
                pattern::GainPattern,
            },
            modem::{ModemConfig, acm::AcmConfig},
            network::terminal::GroundTerminalSpec,
        },
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::{
            bodies::{BodyRegistry, BodyRegistryKey},
            frames::{Frame, FrameOrigin, InertialAxes},
            rf::{RainPolarization, RfPropagationConfig},
            spice::SpiceBackend,
        },
        math::numerics::math::{dot3, norm3, sub3},
        mission::comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
        },
    };

    // -----------------------------------------------------------------
    // Per-module SpiceBackend stubs (link/service.rs test idiom)
    // -----------------------------------------------------------------

    fn identity6() -> [[f64; 6]; 6] {
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        m
    }

    /// SPICE stub whose body-fixed rotation is the identity, so ECEF
    /// equals J2000, the rotation rate is zero, and the topocentric
    /// geometry has a closed-form oracle.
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

    /// SPICE stub for a body-fixed frame rotating uniformly about +Z at
    /// `omega_rad_s`: `sxform`(body-fixed to J2000) is `[[R, 0], [Rdot, R]]`
    /// with `R = Rz(omega * et)` (a body-fixed +X unit vector points along
    /// J2000 `[cos, sin, 0]`), so the inverse transform's rate block feeds
    /// the Earth-rotation transport term into ECEF velocities. `pxform`
    /// returns the rotation-only block (what the rate-dropping batch fast
    /// path would see).
    struct RotatingSpice {
        omega_rad_s: f64,
    }
    impl SpiceBackend for RotatingSpice {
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
        fn pxform(&self, _: &str, _: &str, et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            let (s, c) = (self.omega_rad_s * et).sin_cos();
            Ok([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        }
        fn sxform(&self, _: &str, _: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            let (s, c) = (self.omega_rad_s * et).sin_cos();
            let w = self.omega_rad_s;
            Ok([
                [c, -s, 0.0, 0.0, 0.0, 0.0],
                [s, c, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [-w * s, -w * c, 0.0, c, -s, 0.0],
                [w * c, -w * s, 0.0, s, c, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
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
    // Fixtures: C1 chain (Gaussian antennas, station at lat 0, lon 0)
    // plus the analytic straight-line flyby
    // -----------------------------------------------------------------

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

    /// Flyby geometry constants: `y(t) = FLYBY_Y0 + FLYBY_VY * t` km with
    /// the spacecraft x pinned 1000 km above the station under the
    /// identity rotation.
    const FLYBY_Y0_KM: f64 = -3000.0;
    const FLYBY_VY_KM_S: f64 = 5.0;
    const FLYBY_ALT_KM: f64 = 1000.0;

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

    fn ground_terminal() -> GroundTerminalSpec {
        ground_terminal_with_mask(5.0)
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

    /// Earth-centered J2000 trajectory with a knot every 60 s of
    /// `[t_start, t_end]` holding the given per-knot state closure
    /// (linear resampling reproduces a linear path, so interpolation is
    /// analytically exact).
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

    /// Spacecraft pinned at [7378.137, 0, 0] km (1000 km above the
    /// sub-station point under the identity rotation) with the stored
    /// velocity [0, 0, 7.5] km/s.
    fn overhead_trajectory() -> Trajectory {
        knotted_trajectory(600.0, |_| [7378.137, 0.0, 0.0, 0.0, 0.0, 7.5])
    }

    /// Straight-line flyby over [0, 1200] s: position
    /// `[7378.137, y0 + vy*t, 0]`, velocity `[0, vy, 0]`. Relative to the
    /// station ECEF [6378.137, 0, 0] (ENU: east [0,1,0], north [0,0,1],
    /// up [1,0,0]) the closed forms are `el = asin(1000/range)`,
    /// `range = sqrt(1000^2 + y^2)`, `range_rate = y*vy/range`.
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

    /// Flyby downlink with a 30 deg station mask: the elevation-only
    /// window is `|y| <= 1000/tan(30 deg)`, i.e. approximately
    /// [253.59, 946.41] s.
    fn flyby_link_request(required_ebn0_db: f64) -> LinkBudgetRequest {
        LinkBudgetRequest {
            trajectory: flyby_trajectory(),
            terminal: ground_terminal_with_mask(30.0),
            spacecraft_comms: spacecraft_subsystem(),
            direction: LinkDirection::Downlink,
            transmitter: "sc-tx".to_string(),
            receiver: "gs-rx".to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db,
            time_span: (0.0, 1200.0),
            sample_step_s: 60.0,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            central_mu_km3_s2: 0.0,
            modem: None,
        }
    }

    /// Rebuild the request's budget exactly the way the service does
    /// (single-home resolver + from_ends), for in-test oracles.
    fn budget_of(link: &LinkBudgetRequest) -> LinkBudget {
        let (transmitter, tx_antenna, receiver, rx_antenna) =
            resolve_link_ends(link).expect("fixture ends should resolve");
        LinkBudget::from_ends(
            transmitter,
            tx_antenna,
            receiver,
            rx_antenna,
            link.bit_rate_bps,
            link.required_ebn0_db,
        )
        .expect("fixture budget should build")
    }

    /// `M0 = margin_db + fspl_db` of any evaluated breakdown (constant in
    /// range under IdealPointing): margin >= T iff range <= r_star with
    /// `fspl_db(r_star, f) = M0 - T`.
    fn m0_of(budget: &LinkBudget) -> f64 {
        let sample = LinkSample::ideal_free_space(1000.0).expect("valid probe sample");
        let probe = budget.evaluate(&sample).expect("valid probe evaluation");
        probe.margin_db + probe.fspl_db
    }

    /// Required Eb/N0 tuned so `margin(1500 km) = 0`: at closure
    /// threshold 0 dB the link closes iff range <= 1500 km, making the
    /// link constraint binding inside the 30 deg elevation window (whose
    /// edge range is 2000 km).
    fn tuned_required_ebn0_db() -> f64 {
        let base = flyby_link_request(REQUIRED_EBN0_DB);
        let budget = budget_of(&base);
        REQUIRED_EBN0_DB
            + (m0_of(&budget)
                - fspl_db(1500.0, budget.frequency_hz()).expect("valid closure path loss"))
    }

    fn flyby_contact_request(closure_threshold_db: f64) -> ContactRequest {
        ContactRequest {
            link: flyby_link_request(tuned_required_ebn0_db()),
            closure_threshold_db,
            access_config: AccessConfig::default(),
            attitude: None,
        }
    }

    /// The fixed C3 `ItuAnalytic` test configuration (water vapor 7.5
    /// g/m^3, rain 25.0 mm/h at 0.01 percent exceedance, 4.0 km rain
    /// height, circular polarization).
    fn itu_config() -> RfPropagationConfig {
        RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3: 7.5,
            rain_rate_mm_h: 25.0,
            rain_exceedance_percent: 0.01,
            rain_height_km: 4.0,
            rain_polarization: RainPolarization::Circular,
        }
    }

    /// Flyby contact request with the tuned binding threshold fixture and
    /// the `ItuAnalytic` model applied to both the gate and the series.
    fn itu_flyby_contact_request(closure_threshold_db: f64) -> ContactRequest {
        let mut request = flyby_contact_request(closure_threshold_db);
        request.link.rf_propagation = itu_config();
        request
    }

    /// C4 modem fixture: the 4-rung DVB-S2 ladder of the plan under
    /// threshold-hysteresis ACM starting at the most robust rung
    /// (mirrors the `comms/link/service.rs` test fixture). The
    /// (3.0, -1.0) hold band clears the ladder's largest adjacent-rung
    /// margin delta (~3.875 dB), the no-chatter build requirement.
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

    fn overhead_contact_request() -> ContactRequest {
        ContactRequest {
            link: LinkBudgetRequest {
                trajectory: overhead_trajectory(),
                terminal: ground_terminal(),
                spacecraft_comms: spacecraft_subsystem(),
                direction: LinkDirection::Downlink,
                transmitter: "sc-tx".to_string(),
                receiver: "gs-rx".to_string(),
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: REQUIRED_EBN0_DB,
                time_span: (0.0, 600.0),
                sample_step_s: 60.0,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                central_mu_km3_s2: 0.0,
                modem: None,
            },
            closure_threshold_db: 0.0,
            access_config: AccessConfig::default(),
            attitude: None,
        }
    }

    fn compute_with_identity_spice(request: ContactRequest) -> LeibnizResult<ContactResult> {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        ContactService::compute(request, &[], ctx)
    }

    /// Elevation-only baseline on the identical observer/target/span/
    /// step/config (the milestone comparison oracle).
    fn elevation_only_windows(
        request: &ContactRequest,
        config: &AccessConfig,
        ctx: &Context<'_>,
    ) -> Vec<AccessPass> {
        let elevation = ElevationConstraint::new(
            request.link.terminal.station(),
            StateProvider::frame(&request.link.trajectory),
        )
        .expect("test elevation constraint should be valid");
        let constraints: [&dyn AccessConstraint; 1] = [&elevation];
        compute_access(
            &request.link.trajectory,
            request.link.terminal.station(),
            &constraints,
            request.link.time_span,
            request.link.sample_step_s,
            config,
            ctx,
        )
        .expect("elevation-only access should compute")
    }

    fn expect_rejection(request: ContactRequest, needle: &str) {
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

    /// MILESTONE KEY TEST: with a hugely negative closure threshold the
    /// link gate is never binding, so the contact windows equal the
    /// elevation-only windows BIT-FOR-BIT (the composite AND g is
    /// max(g_elev, hugely-negative) = g_elev, so Brent takes the
    /// identical path).
    #[test]
    fn equivalence_when_margin_huge() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);

        let request = flyby_contact_request(-1.0e6);
        let expected = elevation_only_windows(&request, &request.access_config, &ctx);

        let result =
            ContactService::compute(request, &[], ctx).expect("contact compute should succeed");

        assert_eq!(result.windows.len(), expected.len());
        assert!(!result.windows.is_empty());
        for (i, (got, oracle)) in result.windows.iter().zip(expected.iter()).enumerate() {
            assert_eq!(
                got.start_epoch_et().to_bits(),
                oracle.start_epoch_et().to_bits(),
                "window {i} start: {} vs {}",
                got.start_epoch_et(),
                oracle.start_epoch_et()
            );
            assert_eq!(
                got.end_epoch_et().to_bits(),
                oracle.end_epoch_et().to_bits(),
                "window {i} end: {} vs {}",
                got.end_epoch_et(),
                oracle.end_epoch_et()
            );
            assert_eq!(
                got.duration_s().to_bits(),
                oracle.duration_s().to_bits(),
                "window {i} duration"
            );
            assert_eq!(
                got.tca_epoch_et().map(f64::to_bits),
                oracle.tca_epoch_et().map(f64::to_bits),
                "window {i} tca epoch"
            );
        }
    }

    /// MILESTONE KEY TEST (property sweep): the link gate can only ever
    /// SHRINK the elevation-only windows — containment, non-increasing
    /// total duration in the threshold, and a window count that never
    /// exceeds the elevation-only count.
    #[test]
    fn link_constraint_only_shrinks() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();

        let config = AccessConfig {
            brent_tol_s: 1e-9,
            // Sub-sample window recovery now proves its minimum at the
            // boundary-refinement tolerance. A 120-second bracket needs more
            // than the default 50 golden-section iterations to reach 1 ns.
            tca_max_iter: 64,
            ..AccessConfig::default()
        };

        let base = flyby_contact_request(0.0);
        let elevation_only = {
            let ctx = Context::new(&spice, &bodies);
            elevation_only_windows(&base, &config, &ctx)
        };
        let elevation_total_s: f64 = elevation_only.iter().map(|w| w.duration_s()).sum();
        assert!(elevation_total_s > 0.0);

        let mut previous_total_s = f64::INFINITY;
        let mut saw_strict_shrink = false;
        let mut saw_empty = false;
        for threshold_db in [-1.0e6, -50.0, -10.0, 0.0, 5.0, 10.0] {
            let mut request = flyby_contact_request(threshold_db);
            request.access_config = config.clone();
            let ctx = Context::new(&spice, &bodies);
            let result =
                ContactService::compute(request, &[], ctx).expect("contact compute should succeed");

            assert!(
                result.windows.len() <= elevation_only.len(),
                "threshold {threshold_db} dB: {} contact windows exceed the {} elevation-only \
                 windows",
                result.windows.len(),
                elevation_only.len()
            );

            for window in &result.windows {
                assert!(
                    elevation_only.iter().any(|e| {
                        window.start_epoch_et() >= e.start_epoch_et() - 1e-6
                            && window.end_epoch_et() <= e.end_epoch_et() + 1e-6
                    }),
                    "threshold {threshold_db} dB: window [{}, {}] is not contained in any \
                     elevation-only window",
                    window.start_epoch_et(),
                    window.end_epoch_et()
                );
            }

            let total_s: f64 = result.windows.iter().map(|w| w.duration_s()).sum();
            assert!(
                total_s <= previous_total_s + 1e-9,
                "threshold {threshold_db} dB: total duration {total_s} s grew past \
                 {previous_total_s} s"
            );
            if !result.windows.is_empty() && total_s < elevation_total_s - 1.0 {
                saw_strict_shrink = true;
            }
            if result.windows.is_empty() {
                saw_empty = true;
            }
            previous_total_s = total_s;
        }
        // The sweep must be non-vacuous with the tuned fixture: the link
        // gate strictly binds at threshold 0 (r_star = 1500 km inside the
        // 2000 km elevation-window edge range) and fully closes the pass
        // at 5/10 dB (r_star below the 1000 km closest approach).
        assert!(saw_strict_shrink, "no threshold strictly shrank a window");
        assert!(saw_empty, "no threshold emptied the pass");
    }

    /// In-crate milestone crossing oracle: with T chosen so the closure
    /// range is exactly 1500 km, the Brent-refined window edges must land
    /// on the closed-form epochs `t = (3000 -+ sqrt(r_star^2 - 1e6))/5`.
    #[test]
    fn margin_crossing_epochs_analytic() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);

        let link = flyby_link_request(tuned_required_ebn0_db());
        let budget = budget_of(&link);
        // T = M0 - fspl_db(1500, f): margin >= T iff range <= 1500 km.
        let threshold_db = m0_of(&budget)
            - fspl_db(1500.0, budget.frequency_hz()).expect("valid closure path loss");

        let request = ContactRequest {
            link,
            closure_threshold_db: threshold_db,
            access_config: AccessConfig {
                brent_tol_s: 1e-8,
                ..AccessConfig::default()
            },
            attitude: None,
        };
        let result =
            ContactService::compute(request, &[], ctx).expect("contact compute should succeed");
        assert_eq!(result.windows.len(), 1);
        let window = &result.windows[0];

        // y at the crossing: sqrt(r_star^2 - 1000^2); epochs from
        // y(t) = -3000 + 5 t.
        let half_chord_km = (1500.0_f64 * 1500.0 - 1.0e6).sqrt();
        let expected_start_s = (3000.0 - half_chord_km) / 5.0;
        let expected_end_s = (3000.0 + half_chord_km) / 5.0;
        assert!(
            (window.start_epoch_et() - expected_start_s).abs() <= 1e-6,
            "window start {} vs closed form {expected_start_s}",
            window.start_epoch_et()
        );
        assert!(
            (window.end_epoch_et() - expected_end_s).abs() <= 1e-6,
            "window end {} vs closed form {expected_end_s}",
            window.end_epoch_et()
        );
    }

    /// Pinned overhead spacecraft: zenith geometry with the stored
    /// velocity [0, 0, 7.5] km/s tangential to the line of sight, so the
    /// range rate and Doppler are exactly zero.
    #[test]
    fn series_oracle_pinned() {
        let request = overhead_contact_request();
        let budget = budget_of(&request.link);
        let result = compute_with_identity_spice(request).expect("compute should succeed");
        assert_eq!(result.series.len(), 11);

        for (i, sample) in result.series.iter().enumerate() {
            let t = 60.0 * i as f64;
            assert_eq!(sample.t_et_s.to_bits(), t.to_bits(), "sample {i} time");
            // Zenith degenerate convention: azimuth exactly 0.0.
            assert_eq!(sample.azimuth_rad, 0.0, "sample {i} azimuth");
            assert!(
                (sample.elevation_rad - FRAC_PI_2).abs() <= 1e-12,
                "sample {i} elevation {}",
                sample.elevation_rad
            );
            assert!(
                (sample.range_km - 1000.0).abs() <= 1e-9,
                "sample {i} range {}",
                sample.range_km
            );
            // Purely tangential velocity: range rate exactly 0.0, hence
            // Doppler exactly +0.0 (bit-exact, not -0.0).
            assert_eq!(sample.range_rate_km_s, 0.0, "sample {i} range rate");
            assert_eq!(
                sample.doppler_hz.to_bits(),
                0.0_f64.to_bits(),
                "sample {i} doppler"
            );
            // Zenith geometry clears the 5 deg mask at every sample.
            assert!(sample.above_min_elevation, "sample {i} mask flag");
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
        }
    }

    /// Flyby closed forms at the knot times: range rate `y*vy/range`,
    /// Doppler the raw first-order formula with the FROZEN sign (positive
    /// while approaching, negative while receding), and the mask flag
    /// mirroring the C1 rule (`elevation >= min_elevation`, here 30 deg).
    #[test]
    fn series_oracle_moving() {
        let request = flyby_contact_request(0.0);
        let mask_rad = 30.0_f64.to_radians();
        let frequency_hz = budget_of(&request.link).frequency_hz();
        let result = compute_with_identity_spice(request).expect("compute should succeed");
        assert_eq!(result.series.len(), 21);

        let mut saw_below_mask = false;
        let mut saw_above_mask = false;
        for (i, sample) in result.series.iter().enumerate() {
            let t = 60.0 * i as f64;
            assert_eq!(sample.t_et_s.to_bits(), t.to_bits(), "sample {i} time");
            let y_km = FLYBY_Y0_KM + FLYBY_VY_KM_S * t;
            let range_km = (FLYBY_ALT_KM * FLYBY_ALT_KM + y_km * y_km).sqrt();
            let expected_range_rate = y_km * FLYBY_VY_KM_S / range_km;

            // Mask flag: closed-form elevation asin(1000/range) against the
            // 30 deg station mask (C1 self-describing-row invariant — the
            // below-mask shoulders still carry positive free-space margins).
            let expected_above = (FLYBY_ALT_KM / range_km).asin() >= mask_rad;
            assert_eq!(
                sample.above_min_elevation, expected_above,
                "sample {i} mask flag (elevation {} rad vs mask {mask_rad} rad)",
                sample.elevation_rad
            );
            if expected_above {
                saw_above_mask = true;
            } else {
                saw_below_mask = true;
            }
            assert!(
                (sample.range_rate_km_s - expected_range_rate).abs() <= 1e-9,
                "sample {i} range rate {} vs closed form {expected_range_rate}",
                sample.range_rate_km_s
            );

            // Raw-f64 recompute of the first-order Doppler formula.
            let expected_doppler_hz =
                -(frequency_hz * sample.range_rate_km_s * 1000.0 / 299_792_458.0);
            if expected_doppler_hz == 0.0 {
                assert_eq!(sample.doppler_hz, 0.0, "sample {i} doppler at zero rate");
            } else {
                let rel = ((sample.doppler_hz - expected_doppler_hz) / expected_doppler_hz).abs();
                assert!(
                    rel <= 1e-12,
                    "sample {i} doppler {} vs raw {expected_doppler_hz}, relative error {rel}",
                    sample.doppler_hz
                );
            }

            // FROZEN sign: positive while approaching (y < 0), negative
            // while receding (y > 0).
            if y_km < 0.0 {
                assert!(sample.doppler_hz > 0.0, "sample {i}: approaching");
            } else if y_km > 0.0 {
                assert!(sample.doppler_hz < 0.0, "sample {i}: receding");
            }
        }
        assert!(
            saw_below_mask && saw_above_mask,
            "the flyby must exercise both sides of the mask flag"
        );
    }

    /// REGRESSION PIN (sxform transport term): under a uniformly rotating
    /// body-fixed frame an inertially PINNED spacecraft (zero J2000
    /// velocity) still has a nonzero ECEF velocity — entirely the
    /// Earth-rotation transport term `Rdot^T r_J` from the sxform rate
    /// block — so the range rate and Doppler have rotation-only closed
    /// forms. A change that drops the rate block (e.g. swapping to the
    /// pxform batch fast path) or transposes it incorrectly zeroes or
    /// corrupts every range rate here, while all identity-rotation tests
    /// stay green.
    ///
    /// Geometry: spacecraft fixed at `[R0, 0, 0]` km in J2000; station at
    /// (lat 0, lon 0), ECEF `[Re, 0, 0]`. With `theta = omega * t`:
    /// `range = sqrt(R0^2 + Re^2 - 2 R0 Re cos(theta))` and
    /// `range_rate = R0 Re omega sin(theta) / range` (opening for
    /// `theta` in `(0, pi)`), hence Doppler
    /// `-(f * range_rate * 1000 / c)`.
    #[test]
    fn series_transport_term_under_rotation() {
        const OMEGA_RAD_S: f64 = 1.0e-4;
        const R0_KM: f64 = 7378.137;
        const RE_KM: f64 = 6378.137;

        let request = ContactRequest {
            link: LinkBudgetRequest {
                trajectory: knotted_trajectory(600.0, |_| [R0_KM, 0.0, 0.0, 0.0, 0.0, 0.0]),
                terminal: ground_terminal(),
                spacecraft_comms: spacecraft_subsystem(),
                direction: LinkDirection::Downlink,
                transmitter: "sc-tx".to_string(),
                receiver: "gs-rx".to_string(),
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: REQUIRED_EBN0_DB,
                time_span: (0.0, 600.0),
                sample_step_s: 60.0,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                central_mu_km3_s2: 0.0,
                modem: None,
            },
            closure_threshold_db: 0.0,
            access_config: AccessConfig::default(),
            attitude: None,
        };
        let frequency_hz = budget_of(&request.link).frequency_hz();

        let spice = RotatingSpice {
            omega_rad_s: OMEGA_RAD_S,
        };
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let result =
            ContactService::compute(request, &[], ctx).expect("rotating compute should succeed");
        assert_eq!(result.series.len(), 11);

        let mut max_abs_range_rate = 0.0_f64;
        for (i, sample) in result.series.iter().enumerate() {
            let theta = OMEGA_RAD_S * sample.t_et_s;
            let expected_range_km =
                (R0_KM * R0_KM + RE_KM * RE_KM - 2.0 * R0_KM * RE_KM * theta.cos()).sqrt();
            let expected_range_rate = R0_KM * RE_KM * OMEGA_RAD_S * theta.sin() / expected_range_km;
            assert!(
                (sample.range_km - expected_range_km).abs() <= 1e-6,
                "sample {i} range {} km vs closed form {expected_range_km} km",
                sample.range_km
            );
            assert!(
                (sample.range_rate_km_s - expected_range_rate).abs() <= 1e-9,
                "sample {i} range rate {} km/s vs closed form {expected_range_rate} km/s \
                 (the sxform transport term must survive)",
                sample.range_rate_km_s
            );
            let expected_doppler_hz =
                -(frequency_hz * expected_range_rate * 1000.0 / 299_792_458.0);
            assert!(
                (sample.doppler_hz - expected_doppler_hz).abs()
                    <= 1e-9 * expected_doppler_hz.abs().max(1.0),
                "sample {i} doppler {} Hz vs closed form {expected_doppler_hz} Hz",
                sample.doppler_hz
            );
            max_abs_range_rate = max_abs_range_rate.max(sample.range_rate_km_s.abs());
        }
        // Non-vacuous: the spacecraft's J2000 velocity is zero, so EVERY
        // bit of this range rate is the transport term. A rate-dropping
        // mutation would leave the whole series at exactly 0.
        assert!(
            max_abs_range_rate > 0.1,
            "the rotating fixture must produce a substantial transport-term range rate, \
             got at most {max_abs_range_rate} km/s"
        );
    }

    /// Windows come back enriched: max_elevation_rad is the max series
    /// elevation inside the window, target_id is the station id, and
    /// observer_id stays None.
    #[test]
    fn windows_enriched() {
        let result = compute_with_identity_spice(flyby_contact_request(-1.0e6))
            .expect("compute should succeed");
        assert!(!result.windows.is_empty());

        for window in &result.windows {
            let expected_max = result
                .series
                .iter()
                .filter(|s| {
                    s.t_et_s >= window.start_epoch_et() && s.t_et_s <= window.end_epoch_et()
                })
                .map(|s| s.elevation_rad)
                .reduce(f64::max)
                .expect("series samples should fall inside the window");
            let got = window
                .max_elevation_rad()
                .expect("max_elevation_rad should be populated");
            assert_eq!(got.to_bits(), expected_max.to_bits());
            assert_eq!(window.target_id().as_deref(), Some("gs"));
            assert!(window.observer_id().is_none());
        }

        // Sanity anchor: the flyby peaks at zenith (t = 600 s, y = 0).
        let peak = result.windows[0]
            .max_elevation_rad()
            .expect("max_elevation_rad should be populated");
        assert!((peak - FRAC_PI_2).abs() <= 1e-12, "peak elevation {peak}");
    }

    #[test]
    fn validation_rejections() {
        // NaN closure threshold names the field.
        let mut request = flyby_contact_request(0.0);
        request.closure_threshold_db = f64::NAN;
        expect_rejection(request, "closure_threshold_db");

        // Zero (and non-finite) Brent tolerance names the field.
        let mut request = flyby_contact_request(0.0);
        request.access_config.brent_tol_s = 0.0;
        expect_rejection(request, "brent_tol_s");

        // Zero Brent iteration budget names the field.
        let mut request = flyby_contact_request(0.0);
        request.access_config.brent_max_iter = 0;
        expect_rejection(request, "brent_max_iter");

        // TCA tuning is checked the same way.
        let mut request = flyby_contact_request(0.0);
        request.access_config.tca_tol_s = f64::NAN;
        expect_rejection(request, "tca_tol_s");

        let mut request = flyby_contact_request(0.0);
        request.access_config.tca_max_iter = 0;
        expect_rejection(request, "tca_max_iter");

        // An inverted time span bubbles the C1 message.
        let mut request = flyby_contact_request(0.0);
        request.link.time_span = (1200.0, 0.0);
        expect_rejection(request, "time_span");

        // A wrong-end transmitter bubbles the C1 not-found message.
        let mut request = flyby_contact_request(0.0);
        request.link.transmitter = "gs-tx".to_string();
        expect_rejection(
            request,
            "transmitter 'gs-tx' not found in spacecraft comms subsystem",
        );
    }

    /// Bit-pattern snapshot of one series sample: the nine numeric
    /// columns, the C4 achieved rate, the C4 selected MODCOD id, and the
    /// two C9 pointing columns (off-boresight, pointing loss) as
    /// optional bits.
    type SampleBits = (
        [u64; 9],
        Option<u64>,
        Option<&'static str>,
        [Option<u64>; 2],
    );

    /// All nine numeric series columns plus the C4 modem columns
    /// (achieved rate as bits, selected id verbatim) and the C9 pointing
    /// columns (off-boresight and pointing loss as optional bits) for
    /// bit-identical replay assertions.
    fn sample_bits(sample: &ContactSamplePoint) -> SampleBits {
        (
            [
                sample.t_et_s,
                sample.azimuth_rad,
                sample.elevation_rad,
                sample.range_km,
                sample.range_rate_km_s,
                sample.doppler_hz,
                sample.doppler_rate_hz_s,
                sample.margin_db,
                sample.atmospheric_db,
            ]
            .map(f64::to_bits),
            sample.achieved_info_rate_bps.map(f64::to_bits),
            sample.selected_modcod,
            [
                sample.off_boresight_rad.map(f64::to_bits),
                sample.pointing_loss_db.map(f64::to_bits),
            ],
        )
    }

    /// MILESTONE KEY TEST (determinism invariant): two identical runs are
    /// bit-identical in every f64 field of every series sample and every
    /// window epoch.
    #[test]
    fn two_identical_runs_bit_identical() {
        let first = compute_with_identity_spice(flyby_contact_request(0.0))
            .expect("first run should succeed");
        let second = compute_with_identity_spice(flyby_contact_request(0.0))
            .expect("second run should succeed");

        assert_eq!(first.series.len(), second.series.len());
        assert!(!first.series.is_empty());
        for (i, (a, b)) in first.series.iter().zip(second.series.iter()).enumerate() {
            assert_eq!(sample_bits(a), sample_bits(b), "series sample {i} differs");
            assert_eq!(
                a.above_min_elevation, b.above_min_elevation,
                "series sample {i} mask flag differs"
            );
        }

        assert_eq!(first.windows.len(), second.windows.len());
        assert!(!first.windows.is_empty());
        for (i, (a, b)) in first.windows.iter().zip(second.windows.iter()).enumerate() {
            assert_eq!(
                a.start_epoch_et().to_bits(),
                b.start_epoch_et().to_bits(),
                "window {i} start"
            );
            assert_eq!(
                a.end_epoch_et().to_bits(),
                b.end_epoch_et().to_bits(),
                "window {i} end"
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
            assert_eq!(
                a.max_elevation_rad().map(f64::to_bits),
                b.max_elevation_rad().map(f64::to_bits),
                "window {i} max elevation"
            );
        }
    }

    /// Services fail loudly: a SPICE failure propagates as Err, never as
    /// silent zeros or infinities.
    #[test]
    fn spice_failure_propagates_error() {
        let spice = FailSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        ContactService::compute(flyby_contact_request(0.0), &[], ctx)
            .expect_err("a failing SPICE backend must propagate an error");
    }

    /// MILESTONE KEY TEST (C3 property test): atmospheric attenuation can
    /// only ever SHRINK the free-space contact windows. On the flyby
    /// fixture with the tuned binding threshold, for every threshold in
    /// the sweep: each `ItuAnalytic` window is contained in some
    /// `FreeSpaceOnly` window (1e-6 s slack) and the total atmosphere
    /// duration never exceeds the total free-space duration (1e-9 s
    /// slack). Non-vacuous: at least one threshold shows a strict shrink
    /// greater than 0.5 s AND at least one threshold yields identical
    /// window counts.
    #[test]
    fn atmosphere_contacts_subset_of_free_space() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();

        let mut saw_strict_shrink = false;
        let mut saw_identical_counts = false;
        for threshold_db in [-1.0e6, -10.0, 0.0, 3.0] {
            let free = {
                let ctx = Context::new(&spice, &bodies);
                ContactService::compute(flyby_contact_request(threshold_db), &[], ctx)
                    .expect("free-space contact compute should succeed")
            };
            let atmo = {
                let ctx = Context::new(&spice, &bodies);
                ContactService::compute(itu_flyby_contact_request(threshold_db), &[], ctx)
                    .expect("atmosphere contact compute should succeed")
            };

            for window in &atmo.windows {
                assert!(
                    free.windows.iter().any(|f| {
                        window.start_epoch_et() >= f.start_epoch_et() - 1e-6
                            && window.end_epoch_et() <= f.end_epoch_et() + 1e-6
                    }),
                    "threshold {threshold_db} dB: atmosphere window [{}, {}] is not \
                     contained in any free-space window",
                    window.start_epoch_et(),
                    window.end_epoch_et()
                );
            }

            let free_total_s: f64 = free.windows.iter().map(|w| w.duration_s()).sum();
            let atmo_total_s: f64 = atmo.windows.iter().map(|w| w.duration_s()).sum();
            assert!(
                atmo_total_s <= free_total_s + 1e-9,
                "threshold {threshold_db} dB: atmosphere total {atmo_total_s} s exceeds \
                 free-space total {free_total_s} s"
            );
            if free_total_s - atmo_total_s > 0.5 {
                saw_strict_shrink = true;
            }
            if free.windows.len() == atmo.windows.len() {
                saw_identical_counts = true;
            }
        }
        assert!(
            saw_strict_shrink,
            "no threshold strictly shrank the windows by more than 0.5 s"
        );
        assert!(
            saw_identical_counts,
            "no threshold yielded identical window counts"
        );
    }

    /// Constraint/series agreement through the two elevation derivations
    /// (the constraint's J2000 radial-up form vs the series' topocentric
    /// ENU form): the series `atmospheric_db` bit-equals the in-test
    /// factory recompute at (budget frequency, sample elevation), the
    /// series `margin_db` bit-equals the in-test `budget.evaluate` with
    /// that sample, and every series sample strictly inside an atmosphere
    /// window has `margin_db >= closure_threshold_db - 1e-9`.
    #[test]
    fn series_column_and_window_consistency() {
        let request = itu_flyby_contact_request(-10.0);
        let threshold_db = request.closure_threshold_db;
        let budget = budget_of(&request.link);
        let rf_model = build_rf_propagation(&itu_config()).expect("itu model should build");
        let result = compute_with_identity_spice(request).expect("compute should succeed");
        assert!(!result.windows.is_empty());
        assert_eq!(result.series.len(), 21);

        let mut samples_strictly_inside = 0usize;
        for (i, sample) in result.series.iter().enumerate() {
            let expected_atmospheric_db = rf_model
                .attenuation_db(budget.frequency_hz(), sample.elevation_rad)
                .expect("valid atmospheric evaluation");
            assert_eq!(
                sample.atmospheric_db.to_bits(),
                expected_atmospheric_db.to_bits(),
                "sample {i}: series atmospheric {} dB vs factory recompute {} dB",
                sample.atmospheric_db,
                expected_atmospheric_db
            );

            let link_sample = LinkSample::new(sample.range_km, 0.0, 0.0, expected_atmospheric_db)
                .expect("valid atmospheric sample");
            let expected_margin_db = budget
                .evaluate(&link_sample)
                .expect("valid budget evaluation")
                .margin_db;
            assert_eq!(
                sample.margin_db.to_bits(),
                expected_margin_db.to_bits(),
                "sample {i}: series margin {} dB vs in-test chain {} dB",
                sample.margin_db,
                expected_margin_db
            );

            let strictly_inside = result
                .windows
                .iter()
                .any(|w| sample.t_et_s > w.start_epoch_et() && sample.t_et_s < w.end_epoch_et());
            if strictly_inside {
                samples_strictly_inside += 1;
                assert!(
                    sample.margin_db >= threshold_db - 1e-9,
                    "sample {i} at {} s sits strictly inside a window but its margin \
                     {} dB is below the {threshold_db} dB threshold",
                    sample.t_et_s,
                    sample.margin_db
                );
            }
        }
        assert!(
            samples_strictly_inside > 0,
            "the fixture must place at least one series sample strictly inside a window"
        );
    }

    /// MILESTONE KEY TEST (determinism invariant with atmosphere): two
    /// identical `ItuAnalytic` runs produce to_bits-identical series (all
    /// 8 f64 columns) and windows.
    #[test]
    fn bit_identical_replay_with_atmosphere() {
        let first = compute_with_identity_spice(itu_flyby_contact_request(0.0))
            .expect("first run should succeed");
        let second = compute_with_identity_spice(itu_flyby_contact_request(0.0))
            .expect("second run should succeed");

        assert_eq!(first.series.len(), second.series.len());
        assert!(!first.series.is_empty());
        for (i, (a, b)) in first.series.iter().zip(second.series.iter()).enumerate() {
            assert_eq!(sample_bits(a), sample_bits(b), "series sample {i} differs");
            assert_eq!(
                a.above_min_elevation, b.above_min_elevation,
                "series sample {i} mask flag differs"
            );
        }

        assert_eq!(first.windows.len(), second.windows.len());
        for (i, (a, b)) in first.windows.iter().zip(second.windows.iter()).enumerate() {
            assert_eq!(
                a.start_epoch_et().to_bits(),
                b.start_epoch_et().to_bits(),
                "window {i} start"
            );
            assert_eq!(
                a.end_epoch_et().to_bits(),
                b.end_epoch_et().to_bits(),
                "window {i} end"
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
            assert_eq!(
                a.max_elevation_rad().map(f64::to_bits),
                b.max_elevation_rad().map(f64::to_bits),
                "window {i} max elevation"
            );
        }
    }

    // -----------------------------------------------------------------
    // C4: Doppler-rate column and modem layer
    // -----------------------------------------------------------------

    /// Force-free flyby Doppler rate (central_mu 0.0, the fixture
    /// default): at every knot sample the new column equals
    /// `-(f * km_to_m(vy^2 h^2 / rho^3) / c)` within 1e-9 relative.
    #[test]
    fn force_free_doppler_rate_closed_form() {
        let request = flyby_contact_request(0.0);
        assert_eq!(request.link.central_mu_km3_s2, 0.0, "force-free fixture");
        let frequency_hz = budget_of(&request.link).frequency_hz();
        let result = compute_with_identity_spice(request).expect("compute should succeed");
        assert_eq!(result.series.len(), 21);

        for (i, sample) in result.series.iter().enumerate() {
            let y_km = FLYBY_Y0_KM + FLYBY_VY_KM_S * sample.t_et_s;
            let rho_km = (FLYBY_ALT_KM * FLYBY_ALT_KM + y_km * y_km).sqrt();
            let rho_ddot = FLYBY_VY_KM_S * FLYBY_VY_KM_S * FLYBY_ALT_KM * FLYBY_ALT_KM
                / (rho_km * rho_km * rho_km);
            let expected_rate_hz_s = -(frequency_hz * rho_ddot * 1000.0 / 299_792_458.0);
            let rel = ((sample.doppler_rate_hz_s - expected_rate_hz_s) / expected_rate_hz_s).abs();
            assert!(
                rel <= 1e-9,
                "sample {i} doppler rate {} vs closed form {expected_rate_hz_s}, relative \
                 error {rel}",
                sample.doppler_rate_hz_s
            );
        }
    }

    /// Frame-invariance guard: rho and rho_dot are frame-invariant
    /// scalars, so the topocentric (ENU) `range_rate_km_s` column must
    /// agree with a range rate recomputed in-test from the SHARED
    /// helper's inertial relative vectors (station body-fixed rest state
    /// through the inverse transform, including the rotation transport
    /// term) — exercised under the rotating frame where the two
    /// derivations differ maximally.
    #[test]
    fn range_rate_frame_invariance_under_rotation() {
        const OMEGA_RAD_S: f64 = 1.0e-4;
        const R0_KM: f64 = 7378.137;
        const RE_KM: f64 = 6378.137;

        let request = ContactRequest {
            link: LinkBudgetRequest {
                trajectory: knotted_trajectory(600.0, |_| [R0_KM, 0.0, 0.0, 0.0, 0.0, 0.0]),
                terminal: ground_terminal(),
                spacecraft_comms: spacecraft_subsystem(),
                direction: LinkDirection::Downlink,
                transmitter: "sc-tx".to_string(),
                receiver: "gs-rx".to_string(),
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: REQUIRED_EBN0_DB,
                time_span: (0.0, 600.0),
                sample_step_s: 60.0,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                central_mu_km3_s2: 0.0,
                modem: None,
            },
            closure_threshold_db: 0.0,
            access_config: AccessConfig::default(),
            attitude: None,
        };

        let spice = RotatingSpice {
            omega_rad_s: OMEGA_RAD_S,
        };
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let result = ContactService::compute(request, &[], Context::new(&spice, &bodies))
            .expect("rotating compute should succeed");
        assert_eq!(result.series.len(), 11);

        let body_axes = FrameAxes::BodyFixed(BodyRegistryKey::from_static("earth"));
        let station_ecef_km = [RE_KM, 0.0, 0.0];
        let sc_state = [R0_KM, 0.0, 0.0, 0.0, 0.0, 0.0];
        let mut max_abs_range_rate = 0.0_f64;
        for (i, sample) in result.series.iter().enumerate() {
            // In-test recompute from the helper's inertial relative
            // vectors: the station J2000 state through the inverse
            // transform (velocity = the transport term).
            let xf = j2000_to_axes_rotation(&body_axes, sample.t_et_s, &ctx, None)
                .expect("rotation should compute");
            let st6 = xf.inverse().apply(&[
                station_ecef_km[0],
                station_ecef_km[1],
                station_ecef_km[2],
                0.0,
                0.0,
                0.0,
            ]);
            let r_rel = sub3(
                [sc_state[0], sc_state[1], sc_state[2]],
                [st6[0], st6[1], st6[2]],
            );
            let v_rel = sub3(
                [sc_state[3], sc_state[4], sc_state[5]],
                [st6[3], st6[4], st6[5]],
            );
            let rho_dot_inertial = dot3(r_rel, v_rel) / norm3(r_rel);

            assert!(
                (sample.range_rate_km_s - rho_dot_inertial).abs() <= 1e-9,
                "sample {i}: topocentric range rate {} vs inertial recompute \
                 {rho_dot_inertial} (frame-invariant scalar)",
                sample.range_rate_km_s
            );
            max_abs_range_rate = max_abs_range_rate.max(sample.range_rate_km_s.abs());
        }
        // Non-vacuous: the rotating fixture produces a substantial
        // transport-term range rate.
        assert!(
            max_abs_range_rate > 0.1,
            "vacuous fixture: at most {max_abs_range_rate} km/s"
        );
    }

    /// Modem-enabled contact run: the windows are bit-identical to the
    /// modem-None run (the link gate and compute_access path are
    /// untouched — the modem layer only reads the evaluated C/N0), the
    /// modem columns are populated, and two modem-enabled runs replay all
    /// new columns bit-identically.
    #[test]
    fn modem_enabled_windows_bit_identical_and_replay() {
        let request_none = flyby_contact_request(0.0);
        let mut request_modem = flyby_contact_request(0.0);
        request_modem.link.modem = Some(modem_config());

        let plain = compute_with_identity_spice(request_none).expect("modem-None run");
        let first = compute_with_identity_spice(request_modem.clone()).expect("first modem run");
        let second = compute_with_identity_spice(request_modem).expect("second modem run");

        // Windows: bit-identical to the modem-None run.
        assert_eq!(plain.windows.len(), first.windows.len());
        assert!(!plain.windows.is_empty());
        for (i, (a, b)) in plain.windows.iter().zip(first.windows.iter()).enumerate() {
            assert_eq!(
                a.start_epoch_et().to_bits(),
                b.start_epoch_et().to_bits(),
                "window {i} start"
            );
            assert_eq!(
                a.end_epoch_et().to_bits(),
                b.end_epoch_et().to_bits(),
                "window {i} end"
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
            assert_eq!(
                a.max_elevation_rad().map(f64::to_bits),
                b.max_elevation_rad().map(f64::to_bits),
                "window {i} max elevation"
            );
        }

        // Legacy series columns: bit-identical to the modem-None run
        // (the first 9 numeric columns); the modem columns fill in.
        assert_eq!(plain.series.len(), first.series.len());
        for (i, (a, b)) in plain.series.iter().zip(first.series.iter()).enumerate() {
            assert_eq!(
                sample_bits(a).0,
                sample_bits(b).0,
                "sample {i} numeric columns"
            );
            assert!(a.selected_modcod.is_none() && a.achieved_info_rate_bps.is_none());
            assert!(
                b.selected_modcod.is_some() && b.achieved_info_rate_bps.is_some(),
                "sample {i}: modem columns must be populated"
            );
        }

        // Bit-identical replay of ALL columns including the modem pair.
        assert_eq!(first.series.len(), second.series.len());
        for (i, (a, b)) in first.series.iter().zip(second.series.iter()).enumerate() {
            assert_eq!(sample_bits(a), sample_bits(b), "sample {i} replay");
        }
    }

    // -----------------------------------------------------------------
    // C9: attitude-driven pointing
    // -----------------------------------------------------------------

    /// Fixed-attitude mock with explicit bounds: this module codes
    /// against the frozen `AttitudeSource` trait only.
    #[derive(Debug)]
    struct FixedAttitudeSource {
        q_bi: crate::math::numerics::quaternion::Quat,
        bounds: (f64, f64),
    }

    impl AttitudeSource for FixedAttitudeSource {
        fn attitude_at(
            &self,
            epoch_et_s: f64,
        ) -> LeibnizResult<crate::math::numerics::quaternion::Quat> {
            let (lo, hi) = self.bounds;
            if !(lo..=hi).contains(&epoch_et_s) {
                return Err(LeibnizError::validation(format!(
                    "FixedAttitudeSource: epoch {epoch_et_s} outside bounds ({lo}, {hi})"
                )));
            }
            Ok(self.q_bi)
        }

        fn time_bounds(&self) -> (f64, f64) {
            self.bounds
        }
    }

    /// Identity-attitude source covering the given bounds.
    fn identity_attitude_source(bounds: (f64, f64)) -> Arc<dyn AttitudeSource> {
        Arc::new(FixedAttitudeSource {
            q_bi: crate::math::numerics::quaternion::QUAT_IDENTITY,
            bounds,
        })
    }

    /// C9 regression pin: an attitude-None run is the pre-attitude series
    /// BIT-IDENTICALLY — both new columns `None` on every sample, the
    /// margins bit-equal to the ideal (zero off-boresight) chain
    /// recompute, and two identical runs replay every column and window
    /// epoch bit-exactly.
    #[test]
    fn attitude_none_series_bit_identical() {
        let request = flyby_contact_request(0.0);
        assert!(request.attitude.is_none(), "the fixture is pre-attitude");
        let budget = budget_of(&request.link);

        let first = compute_with_identity_spice(flyby_contact_request(0.0))
            .expect("first attitude-None run should succeed");
        let second = compute_with_identity_spice(flyby_contact_request(0.0))
            .expect("second attitude-None run should succeed");

        assert_eq!(first.series.len(), 21);
        for (i, sample) in first.series.iter().enumerate() {
            // Both new fields stay None (ideal pointing).
            assert_eq!(sample.off_boresight_rad, None, "sample {i} off-boresight");
            assert_eq!(sample.pointing_loss_db, None, "sample {i} pointing loss");
            // Margins unchanged: bit-equal to the ideal chain (literal
            // 0.0 off-boresight angles), the pre-C9 evaluation.
            let link_sample =
                LinkSample::ideal_free_space(sample.range_km).expect("valid free-space sample");
            let expected_margin_db = budget
                .evaluate(&link_sample)
                .expect("valid budget evaluation")
                .margin_db;
            assert_eq!(
                sample.margin_db.to_bits(),
                expected_margin_db.to_bits(),
                "sample {i} margin vs pre-attitude ideal chain"
            );
        }

        // Bit-identical replay of the full column set and window epochs.
        assert_eq!(first.series.len(), second.series.len());
        for (i, (a, b)) in first.series.iter().zip(second.series.iter()).enumerate() {
            assert_eq!(sample_bits(a), sample_bits(b), "sample {i} replay");
        }
        assert_eq!(first.windows.len(), second.windows.len());
        assert!(!first.windows.is_empty());
        for (i, (a, b)) in first.windows.iter().zip(second.windows.iter()).enumerate() {
            assert_eq!(
                a.start_epoch_et().to_bits(),
                b.start_epoch_et().to_bits(),
                "window {i} start"
            );
            assert_eq!(
                a.end_epoch_et().to_bits(),
                b.end_epoch_et().to_bits(),
                "window {i} end"
            );
        }
    }

    /// C9 series columns populated: with an identity-attitude source the
    /// spacecraft body boresight [0, 0, 1] stays +z in J2000 while the
    /// flyby line of sight lies in the x-y plane, so every sample's
    /// off-boresight angle is exactly pi/2 — and every column matches an
    /// in-test recompute of theta (through the pub `off_boresight_rad`),
    /// the pattern rolloff, and the chain margin within 1e-12 (bit-exact
    /// where the code path is identical).
    #[test]
    fn attitude_series_columns_populated() {
        let mut request = flyby_contact_request(0.0);
        let source = identity_attitude_source((0.0, 1200.0));
        request.attitude = Some(Arc::clone(&source));
        let budget = budget_of(&request.link);
        let tx_pattern = gaussian(SC_PEAK_GAIN_DBI, 0.02);

        let result = compute_with_identity_spice(request).expect("attitude run should succeed");
        assert_eq!(result.series.len(), 21);

        for (i, sample) in result.series.iter().enumerate() {
            let theta = sample
                .off_boresight_rad
                .expect("attitude runs populate off_boresight_rad");
            let loss_db = sample
                .pointing_loss_db
                .expect("attitude runs populate pointing_loss_db");

            // In-test recompute of theta: identity rotation, so ECEF ==
            // J2000 and the station rest state IS its J2000 position.
            let t = sample.t_et_s;
            let sc_pos = [7378.137, FLYBY_Y0_KM + FLYBY_VY_KM_S * t, 0.0];
            let los_i = sub3([6378.137, 0.0, 0.0], sc_pos);
            let expected_theta = off_boresight_rad(
                crate::math::numerics::quaternion::QUAT_IDENTITY,
                [0.0, 0.0, 1.0],
                los_i,
            )
            .expect("valid pointing geometry");
            assert!(
                (theta - expected_theta).abs() <= 1e-12,
                "sample {i}: theta {theta} vs recompute {expected_theta}"
            );
            // Closed form: boresight +z against an in-plane los is pi/2.
            assert!(
                (theta - FRAC_PI_2).abs() <= 1e-12,
                "sample {i}: theta {theta} vs pi/2"
            );

            // Pointing loss = the transmit-pattern rolloff at theta
            // (downlink pointed end = Transmit).
            let expected_loss_db = pointing_loss_db(&tx_pattern, theta, budget.frequency_hz())
                .expect("valid pointing loss");
            assert!(
                (loss_db - expected_loss_db).abs() <= 1e-12,
                "sample {i}: pointing loss {loss_db} vs rolloff {expected_loss_db}"
            );

            // Margin: bit-equal to the chain with theta on the transmit
            // slot (identical code path).
            let link_sample =
                LinkSample::new(sample.range_km, theta, 0.0, 0.0).expect("valid pointed sample");
            let expected_margin_db = budget
                .evaluate(&link_sample)
                .expect("valid budget evaluation")
                .margin_db;
            assert_eq!(
                sample.margin_db.to_bits(),
                expected_margin_db.to_bits(),
                "sample {i} margin vs in-test chain with theta"
            );
        }
    }

    /// C9 UPLINK attitude arm (service level): on an uplink the pointed
    /// end is the SPACECRAFT RECEIVE antenna — its body boresight drives
    /// the off-boresight angle and the loss lands on the receive
    /// `LinkSample` slot with the receive pattern. The spacecraft antenna
    /// boresight (`[1, 0, 0]`) and pattern (Gaussian hpbw 0.02) are chosen
    /// DIFFERENT from the ground antenna's (`[0, 0, 1]`, hpbw 0.01), so a
    /// flipped arm — ground boresight, or `PointedEnd::Transmit` routing
    /// onto the ground pattern — fails the per-sample theta and margin
    /// oracles while every downlink test stays green.
    #[test]
    fn attitude_uplink_points_spacecraft_receive_antenna() {
        // Spacecraft subsystem whose receive antenna boresight is +x
        // (differs from the ground dish's +z).
        let sc_boresight_b = [1.0, 0.0, 0.0];
        let rx_pattern = gaussian(SC_PEAK_GAIN_DBI, 0.02);
        let spacecraft = CommsSubsystem::new()
            .with_antennas(vec![
                AntennaSpec::new(
                    "hga-x",
                    [0.0, 0.0, 1.0],
                    sc_boresight_b,
                    [0.0, 1.0, 0.0],
                    rx_pattern.clone(),
                    Polarization::Rhcp,
                )
                .expect("spacecraft antenna should build"),
            ])
            .expect("antennas should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "sc-rx",
                    "hga-x",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                    0.5,
                )
                .expect("spacecraft receiver should build"),
            ])
            .expect("receivers should validate");

        let request = ContactRequest {
            link: LinkBudgetRequest {
                trajectory: flyby_trajectory(),
                terminal: ground_terminal_with_mask(30.0),
                spacecraft_comms: spacecraft,
                direction: LinkDirection::Uplink,
                transmitter: "gs-tx".to_string(),
                receiver: "sc-rx".to_string(),
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: REQUIRED_EBN0_DB,
                time_span: (0.0, 1200.0),
                sample_step_s: 60.0,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                central_mu_km3_s2: 0.0,
                modem: None,
            },
            closure_threshold_db: 0.0,
            access_config: AccessConfig::default(),
            attitude: Some(identity_attitude_source((0.0, 1200.0))),
        };
        let budget = budget_of(&request.link);
        // Uplink: the carrier is the GROUND transmitter's.
        assert_eq!(budget.frequency_hz(), GROUND_FREQUENCY_HZ);

        let result =
            compute_with_identity_spice(request).expect("uplink attitude run should succeed");
        assert_eq!(result.series.len(), 21);

        let mut saw_distinct_theta = false;
        let mut previous_theta: Option<f64> = None;
        for (i, sample) in result.series.iter().enumerate() {
            let theta = sample
                .off_boresight_rad
                .expect("uplink attitude runs populate off_boresight_rad");
            let loss_db = sample
                .pointing_loss_db
                .expect("uplink attitude runs populate pointing_loss_db");

            // Theta oracle: identity attitude keeps the SPACECRAFT
            // receive boresight +x in J2000; the line of sight runs
            // spacecraft -> station. Using the ground boresight (+z,
            // perpendicular to the in-plane los at every sample) would
            // give the constant pi/2 instead.
            let t = sample.t_et_s;
            let sc_pos = [7378.137, FLYBY_Y0_KM + FLYBY_VY_KM_S * t, 0.0];
            let los_i = sub3([6378.137, 0.0, 0.0], sc_pos);
            let expected_theta = off_boresight_rad(
                crate::math::numerics::quaternion::QUAT_IDENTITY,
                sc_boresight_b,
                los_i,
            )
            .expect("valid pointing geometry");
            assert!(
                (theta - expected_theta).abs() <= 1e-12,
                "sample {i}: theta {theta} vs spacecraft-boresight recompute {expected_theta}"
            );

            // Loss oracle: the RECEIVE pattern's rolloff at theta.
            let expected_loss_db = pointing_loss_db(&rx_pattern, theta, budget.frequency_hz())
                .expect("valid pointing loss");
            assert!(
                (loss_db - expected_loss_db).abs() <= 1e-12,
                "sample {i}: pointing loss {loss_db} vs rx rolloff {expected_loss_db}"
            );

            // Margin oracle: theta lands on the RECEIVE slot (transmit
            // stays the literal 0.0) — bit-exact identical code path.
            let link_sample =
                LinkSample::new(sample.range_km, 0.0, theta, 0.0).expect("valid pointed sample");
            let expected_margin_db = budget
                .evaluate(&link_sample)
                .expect("valid budget evaluation")
                .margin_db;
            assert_eq!(
                sample.margin_db.to_bits(),
                expected_margin_db.to_bits(),
                "sample {i} margin vs in-test chain with theta on the receive slot"
            );

            // Non-vacuity for the boresight mutation: the +x-boresight
            // theta varies over the flyby (the +z ground boresight would
            // pin it at pi/2 for every sample).
            if let Some(previous) = previous_theta
                && (theta - previous).abs() > 1e-3
            {
                saw_distinct_theta = true;
            }
            previous_theta = Some(theta);
        }
        assert!(
            saw_distinct_theta,
            "the uplink fixture must sweep the off-boresight angle across samples"
        );
    }

    /// C9 validation: an attitude source whose bounds do not cover the
    /// request span is rejected at the request boundary, naming BOTH
    /// spans.
    #[test]
    fn attitude_request_rejects_uncovered_span() {
        let mut request = flyby_contact_request(0.0);
        request.attitude = Some(identity_attitude_source((0.0, 500.0)));
        let err = request
            .validate()
            .map(|_| ())
            .expect_err("an uncovered span must be rejected");
        let msg = err.to_string();
        for needle in ["attitude source time bounds", "(0, 500)", "(0, 1200)"] {
            assert!(
                msg.contains(needle),
                "message '{msg}' should contain '{needle}'"
            );
        }
    }

    /// C9 validation is EXACTLY as strict as the `AttitudeSource` trait
    /// contract (fail outside `time_bounds`, never clamp): a span poking
    /// even a sub-microsecond sliver past the bounds is rejected — any
    /// containment slack here would admit spans whose edge samples a
    /// strictly conforming source must reject at run time, after
    /// validation succeeded. Bounds exactly equal to the span still
    /// validate.
    #[test]
    fn attitude_request_containment_is_exact() {
        // Bounds ending 5e-7 s short of the span end: inside the old 1e-6
        // slack, but a conforming source with these exact bounds errors on
        // the final series sample. Must be rejected at validation.
        let mut request = flyby_contact_request(0.0);
        request.attitude = Some(identity_attitude_source((0.0, 1200.0 - 5e-7)));
        expect_rejection(request, "attitude source time bounds");

        // Bounds starting 5e-7 s after the span start: same rejection on
        // the leading edge.
        let mut request = flyby_contact_request(0.0);
        request.attitude = Some(identity_attitude_source((5e-7, 1200.0)));
        expect_rejection(request, "attitude source time bounds");

        // Bounds exactly equal to the span validate (the common case: an
        // attitude channel built over the same grid as the trajectory).
        let mut request = flyby_contact_request(0.0);
        request.attitude = Some(identity_attitude_source((0.0, 1200.0)));
        request
            .validate()
            .expect("bounds exactly equal to the span must validate");
    }
}
