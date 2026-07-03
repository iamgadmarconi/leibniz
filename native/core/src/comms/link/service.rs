//! `LinkAnalysisService` (C1, plan APPLICATION layer): evaluate one
//! unidirectional link at every sample instant of a propagated pass,
//! mirroring the `AccessService` / `AocsSimulationService`
//! validated-request idiom.
//!
//! Frozen conventions: time is TDB `et` seconds past J2000 (absolute `et`
//! in this service; `Trajectory` sample times are relative to
//! `metadata().epoch_et` and the `StateProvider` impl handles the
//! offset); range km; `margin_db = achieved - required`; azimuth from
//! North toward East in `[0, 2*pi)` (inherited from `TopocentricFrame`);
//! samples keep the IdealPointing angles (both off-boresight 0.0, the C9
//! seam) while the atmospheric term is supplied per sample by the
//! `environment/rf` model selected by `rf_propagation` (C3):
//! `FreeSpaceOnly` returns exactly 0.0 and reproduces the C1 chain
//! bit-identically. Fully deterministic (no RNG): bit-identical replay is
//! a test invariant.

use crate::{
    analysis::access::StateProvider,
    comms::{
        link::budget::{LinkBudget, LinkBudgetBreakdown, LinkDirection, LinkSample},
        network::terminal::GroundTerminalSpec,
    },
    dynamics::{dynamics::context::UnitSystem, trajectory::Trajectory},
    environment::{
        frames::{FrameAxes, FrameOrigin, TopocentricFrame, orientation::j2000_to_axes_rotation},
        rf::{RfPropagationConfig, build_rf_propagation},
    },
    math::numerics::math::mul_mat3_vec3,
    mission::comms::{AntennaSpec, CommsSubsystem, ReceiverSpec, TransmitterSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::{Validatable, Validated},
    },
};

/// Maximum number of link-budget samples in one request.
///
/// Every sample produces a full per-term breakdown row on the output
/// surface, so the cap is per-row-cost calibrated (compare
/// `MAX_BATCH_COVERAGE_SIZE` in `analysis/coverage/batch.rs`).
pub const MAX_LINK_BUDGET_SAMPLES: usize = 1_000_000;

/// Slack allowed when checking `time_span` containment against the
/// trajectory time bounds, seconds.
///
/// Absorbs f64 rounding in epoch offsets without admitting genuinely
/// out-of-range spans (the documented gotcha: `Trajectory` clamps
/// out-of-range epochs silently, so clamped garbage rows must be made
/// impossible at validation time).
const TRAJECTORY_CONTAINMENT_TOL_S: f64 = 1e-6;

/// Validated-input request for one unidirectional link evaluated over a
/// propagated pass.
///
/// `transmitter` / `receiver` are names resolved against the
/// direction-appropriate end: downlink resolves the transmitter in
/// `spacecraft_comms` and the receiver in `terminal`; uplink the reverse.
/// `time_span` is absolute `et` seconds and must be contained in the
/// trajectory bounds.
#[derive(Debug, Clone)]
pub struct LinkBudgetRequest {
    /// Propagated spacecraft trajectory (J2000 axes, km and km/s).
    pub trajectory: Trajectory,
    /// Ground terminal (station geometry plus RF chain).
    pub terminal: GroundTerminalSpec,
    /// Spacecraft RF chain.
    pub spacecraft_comms: CommsSubsystem,
    /// Link direction (selects which end transmits).
    pub direction: LinkDirection,
    /// Transmitter name, resolved on the transmitting end.
    pub transmitter: String,
    /// Receiver name, resolved on the receiving end.
    pub receiver: String,
    /// Information bit rate, bit/s.
    pub bit_rate_bps: f64,
    /// Required Eb/N0, dB.
    pub required_ebn0_db: f64,
    /// Absolute `(start_et_s, end_et_s)` evaluation span.
    pub time_span: (f64, f64),
    /// Sample step, seconds (strictly positive).
    pub sample_step_s: f64,
    /// RF propagation model configuration; `FreeSpaceOnly` reproduces the
    /// C1 free-space chain bit-identically (C3 seam). `ItuAnalytic` has
    /// stated carrier frequency-validity windows ([1, 57] GHz gaseous;
    /// [1, 40] GHz for an active rain term): validation rejects requests
    /// whose resolved transmitter carrier falls outside them.
    pub rf_propagation: RfPropagationConfig,
}

/// The end searched for spacecraft-side elements in error messages.
const SPACECRAFT_END: &str = "spacecraft comms subsystem";

/// The end searched for ground-side elements in error messages.
const GROUND_END: &str = "ground terminal";

/// Direction phrase for error messages ("a downlink" / "an uplink").
fn direction_phrase(direction: LinkDirection) -> &'static str {
    match direction {
        LinkDirection::Uplink => "an uplink",
        LinkDirection::Downlink => "a downlink",
    }
}

/// Validation error: a named transmitter/receiver is absent from the
/// direction-appropriate end.
fn missing_element_error(what: &str, name: &str, end: &str, phrase: &str) -> LeibnizError {
    LeibnizError::validation(format!("{what} '{name}' not found in {end} for {phrase}"))
}

/// Validation error: a resolved element references an antenna absent from
/// its own end (defensive: C0 chain validation should make this
/// unreachable, but the service re-resolves rather than trusting it).
fn missing_antenna_error(
    owner: &str,
    owner_name: &str,
    antenna_name: &str,
    end: &str,
    phrase: &str,
) -> LeibnizError {
    LeibnizError::validation(format!(
        "{owner} '{owner_name}' references antenna '{antenna_name}' not found in {end} for \
         {phrase}"
    ))
}

/// Resolve the transmit and receive chains per the FROZEN direction
/// convention: downlink = space to ground (spacecraft transmits), uplink
/// = ground to space (terminal transmits). Antennas are re-resolved
/// defensively from the SAME end as their owning element.
/// `comms/contacts.rs` reuses this resolver (single home for the
/// direction-resolution logic).
pub(crate) fn resolve_link_ends(
    request: &LinkBudgetRequest,
) -> LeibnizResult<(&TransmitterSpec, &AntennaSpec, &ReceiverSpec, &AntennaSpec)> {
    let phrase = direction_phrase(request.direction);
    match request.direction {
        LinkDirection::Downlink => {
            let transmitter = request
                .spacecraft_comms
                .transmitter(&request.transmitter)
                .ok_or_else(|| {
                    missing_element_error(
                        "transmitter",
                        &request.transmitter,
                        SPACECRAFT_END,
                        phrase,
                    )
                })?;
            let tx_antenna = request
                .spacecraft_comms
                .antenna(transmitter.antenna())
                .ok_or_else(|| {
                    missing_antenna_error(
                        "transmitter",
                        transmitter.name(),
                        transmitter.antenna(),
                        SPACECRAFT_END,
                        phrase,
                    )
                })?;
            let receiver = request
                .terminal
                .receiver(&request.receiver)
                .ok_or_else(|| {
                    missing_element_error("receiver", &request.receiver, GROUND_END, phrase)
                })?;
            let rx_antenna = request
                .terminal
                .antenna(receiver.antenna())
                .ok_or_else(|| {
                    missing_antenna_error(
                        "receiver",
                        receiver.name(),
                        receiver.antenna(),
                        GROUND_END,
                        phrase,
                    )
                })?;
            Ok((transmitter, tx_antenna, receiver, rx_antenna))
        }
        LinkDirection::Uplink => {
            let transmitter = request
                .terminal
                .transmitter(&request.transmitter)
                .ok_or_else(|| {
                    missing_element_error("transmitter", &request.transmitter, GROUND_END, phrase)
                })?;
            let tx_antenna = request
                .terminal
                .antenna(transmitter.antenna())
                .ok_or_else(|| {
                    missing_antenna_error(
                        "transmitter",
                        transmitter.name(),
                        transmitter.antenna(),
                        GROUND_END,
                        phrase,
                    )
                })?;
            let receiver = request
                .spacecraft_comms
                .receiver(&request.receiver)
                .ok_or_else(|| {
                    missing_element_error("receiver", &request.receiver, SPACECRAFT_END, phrase)
                })?;
            let rx_antenna = request
                .spacecraft_comms
                .antenna(receiver.antenna())
                .ok_or_else(|| {
                    missing_antenna_error(
                        "receiver",
                        receiver.name(),
                        receiver.antenna(),
                        SPACECRAFT_END,
                        phrase,
                    )
                })?;
            Ok((transmitter, tx_antenna, receiver, rx_antenna))
        }
    }
}

/// Relative tolerance for snapping the span/step ratio to an integer
/// count.
///
/// Span/step pairs that are exact multiples in decimal but not in binary
/// (e.g. `0.7 / 0.1 = 6.999999999999999`) must still include the
/// documented on-grid end sample; the at-most-one-ulp overshoot of the
/// last sample time past `end` is absorbed by the existing
/// [`TRAJECTORY_CONTAINMENT_TOL_S`] slack.
const SAMPLE_GRID_SNAP_REL_TOL: f64 = 1e-9;

/// Number of samples on the deterministic grid, computed in f64 so that
/// pathological span/step pairs cannot overflow `usize`.
///
/// `n = floor((end - start) / step) + 1`, with the ratio snapped to the
/// nearest integer when within [`SAMPLE_GRID_SNAP_REL_TOL`] (relative):
/// the end instant itself is included exactly when it lies on the grid.
/// `comms/contacts.rs` reuses this counter (single home for the
/// grid-snap logic).
pub(crate) fn sample_count(start: f64, end: f64, step: f64) -> f64 {
    let ratio = (end - start) / step;
    let nearest = ratio.round();
    let snapped = if (ratio - nearest).abs() <= SAMPLE_GRID_SNAP_REL_TOL * nearest.abs().max(1.0) {
        nearest
    } else {
        ratio.floor()
    };
    snapped + 1.0
}

impl Validatable for LinkBudgetRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        // 1. Both end specs validate themselves (station geometry plus the
        //    full RF chains).
        self.terminal.validate()?;
        self.spacecraft_comms.validate()?;

        // 2-3. Direction-based end resolution, with defensive antenna
        //      re-resolution from the SAME end.
        let (transmitter, tx_antenna, receiver, rx_antenna) = resolve_link_ends(&self)?;

        // 4. LinkBudget::from_ends is the single source of numeric truth
        //    for frequency/power/rate bounds; the built budget is only
        //    used for the carrier check below and then discarded
        //    (compute rebuilds it after into_inner()).
        let budget = LinkBudget::from_ends(
            transmitter,
            tx_antenna,
            receiver,
            rx_antenna,
            self.bit_rate_bps,
            self.required_ebn0_db,
        )?;

        // 4.5. RF propagation config: bad configs are rejected at the
        //      request boundary with the core `environment/rf` message
        //      (single validation source; the factory re-validates).
        //      The carrier is known here too, so an `ItuAnalytic` model
        //      whose frequency-validity windows exclude the resolved
        //      transmitter carrier is rejected loudly instead of letting
        //      eval silently flat-clamp it (e.g. a 94 GHz carrier
        //      evaluated at the 57 GHz oxygen shoulder).
        self.rf_propagation.validate()?;
        self.rf_propagation
            .validate_carrier_frequency_hz(budget.frequency_hz())?;

        // 5. Time span and step.
        let (start, end) = self.time_span;
        if !start.is_finite() || !end.is_finite() || start >= end {
            return Err(LeibnizError::validation(format!(
                "link budget time_span ({start}, {end}) must have finite endpoints with start \
                 strictly less than end"
            )));
        }
        if !self.sample_step_s.is_finite() || self.sample_step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "link budget sample_step_s must be finite and > 0, got {}",
                self.sample_step_s
            )));
        }

        // 6. Containment guard (documented gotcha: Trajectory clamps
        //    out-of-range epochs silently, so clamped garbage rows must be
        //    impossible). StateProvider::time_bounds handles the epoch_et
        //    offset.
        let (lower_bound, upper_bound) = StateProvider::time_bounds(&self.trajectory);
        if start < lower_bound - TRAJECTORY_CONTAINMENT_TOL_S
            || end > upper_bound + TRAJECTORY_CONTAINMENT_TOL_S
        {
            return Err(LeibnizError::validation(format!(
                "link budget time_span ({start}, {end}) must be contained in the trajectory time \
                 bounds ({lower_bound}, {upper_bound}): out-of-range epochs would be silently \
                 clamped"
            )));
        }

        // 7. Geometry guard: the compute loop rotates the trajectory's
        //    J2000 state with the STATION body's body-fixed rotation and
        //    differences it against the station ECEF.
        //    `StateProvider::state_at` normalizes axes only, never the
        //    frame origin, so this is meaningful only when the trajectory
        //    origin IS the station's parent body and the data is
        //    dimensional km; anything else would produce silently wrong
        //    (plausible-looking) azimuth/elevation/range rows.
        let station_body = &self.terminal.station().body_name;
        let origin = &self.trajectory.frame().origin;
        let origin_is_station_body = match origin {
            FrameOrigin::CentralBody(name) => name.eq_ignore_ascii_case(station_body),
            FrameOrigin::Sun => station_body.eq_ignore_ascii_case("sun"),
            _ => false,
        };
        if !origin_is_station_body {
            return Err(LeibnizError::validation(format!(
                "link budget trajectory frame origin '{origin}' must be the ground station's \
                 parent body '{station_body}': topocentric geometry differences the spacecraft \
                 state against the station's body-fixed position"
            )));
        }
        if self.trajectory.units() != UnitSystem::DimensionalKm {
            return Err(LeibnizError::validation(format!(
                "link budget trajectory units must be dimensional km, got {:?}: slant range \
                 feeds the FSPL term in km",
                self.trajectory.units()
            )));
        }

        // 8. Sample-count cap (batch idiom: per-row output cost).
        let n = sample_count(start, end, self.sample_step_s);
        if n > MAX_LINK_BUDGET_SAMPLES as f64 {
            return Err(LeibnizError::validation(format!(
                "link budget request sample count {n} exceeds the supported limit \
                 {MAX_LINK_BUDGET_SAMPLES}"
            )));
        }

        Ok(Validated::new(self))
    }
}

/// One evaluated sample instant: topocentric geometry plus the full
/// per-term chain breakdown.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkBudgetSamplePoint {
    /// Sample time, absolute `et` seconds.
    pub t_et_s: f64,
    /// Azimuth from North toward East, rad, in `[0, 2*pi)`.
    pub azimuth_rad: f64,
    /// Elevation above the station's local horizon, rad.
    pub elevation_rad: f64,
    /// Slant range, km.
    pub range_km: f64,
    /// Whether `elevation_rad` is at or above the station's minimum
    /// elevation mask (`min_elevation_rad`) — the station's validity
    /// floor. Below it (including below-horizon, through-the-planet
    /// geometry) the free-space chain is still reported per row, but the
    /// sample can never count as closed.
    pub above_min_elevation: bool,
    /// Full per-term chain breakdown at this instant.
    pub breakdown: LinkBudgetBreakdown,
}

/// The evaluated time series (samples in strictly increasing time order).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LinkBudgetSeries {
    /// Evaluated sample points.
    pub samples: Vec<LinkBudgetSamplePoint>,
}

impl LinkBudgetSeries {
    /// Number of samples.
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    /// Whether the series has no samples.
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    /// Number of samples at or above the station's elevation mask.
    pub fn visible_sample_count(&self) -> usize {
        self.samples
            .iter()
            .filter(|s| s.above_min_elevation)
            .count()
    }

    /// Number of samples where the link closes at the default threshold:
    /// `margin_db >= 0.0` (frozen margin convention) AND the spacecraft is
    /// at or above the station's elevation mask (a below-mask sample —
    /// including through-the-planet geometry — can never close).
    pub fn closed_sample_count(&self) -> usize {
        self.samples
            .iter()
            .filter(|s| s.above_min_elevation && s.breakdown.margin_db >= 0.0)
            .count()
    }
}

/// Application service evaluating a static link budget over a pass.
pub struct LinkAnalysisService;

impl LinkAnalysisService {
    /// Validate the request, then evaluate the link at every instant of
    /// the deterministic sample grid. Errors propagate loudly (the
    /// fail-safe plus-infinity convention is for constraints only).
    pub fn compute(
        request: LinkBudgetRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<LinkBudgetSeries> {
        run_observed("comms.link_budget", || {
            let request = request.validate()?.into_inner();

            // Resolve ends again (same direction logic as validation) and
            // build the budget once for the whole pass.
            let (transmitter, tx_antenna, receiver, rx_antenna) = resolve_link_ends(&request)?;
            let budget = LinkBudget::from_ends(
                transmitter,
                tx_antenna,
                receiver,
                rx_antenna,
                request.bit_rate_bps,
                request.required_ebn0_db,
            )?;

            // Build the RF propagation model once for the whole pass
            // (already validated at the request boundary; the factory
            // re-validates as its own single-source contract).
            let rf_model = build_rf_propagation(&request.rf_propagation)?;

            // Precompute the station topocentric frame and body-fixed axes
            // once; only the per-epoch rotation varies inside the loop.
            let station = request.terminal.station();
            let topo = TopocentricFrame::from_geodetic_spherical(
                station.lat_rad,
                station.lon_rad,
                station.alt_km,
                station.body_radius_km,
            );
            let min_elevation_rad = station.min_elevation_rad;
            let body_axes = FrameAxes::BodyFixed(station.body_name.clone());

            // Deterministic sample grid: t_i = start + i * step for
            // i in 0..n with n from `sample_count` (guaranteed >= 1 and
            // <= MAX_LINK_BUDGET_SAMPLES by validation). The end instant
            // itself is included exactly when it lies on the grid.
            let (start, end) = request.time_span;
            let n = sample_count(start, end, request.sample_step_s) as usize;

            // Plain sequential per-sample loop (fine for C1; batching the
            // body-fixed rotations via pxform_batch is a later
            // optimization).
            let mut samples = Vec::with_capacity(n);
            for i in 0..n {
                let t_et_s = start + (i as f64) * request.sample_step_s;
                let state = StateProvider::state_at(&request.trajectory, t_et_s, &ctx)?;
                let xf = j2000_to_axes_rotation(&body_axes, t_et_s, &ctx, None)?;
                let sc_ecef = mul_mat3_vec3(xf.rotation, [state[0], state[1], state[2]]);
                let aer = topo.azelrange(sc_ecef);
                // IdealPointing angles remain 0.0 (the C9 seam); the
                // atmospheric term is now supplied per sample by
                // `environment/rf` (elevation and frequency dependent; the
                // `FreeSpaceOnly` model returns exactly 0.0, preserving C1
                // bit-identically). Below-mask samples get the
                // floor-clamped attenuation on physically meaningless rows,
                // already flagged by `above_min_elevation`.
                let breakdown = budget.evaluate(&LinkSample {
                    range_km: aer.range_km,
                    tx_off_boresight_rad: 0.0,
                    rx_off_boresight_rad: 0.0,
                    atmospheric_db: rf_model
                        .attenuation_db(budget.frequency_hz(), aer.elevation_rad),
                });
                samples.push(LinkBudgetSamplePoint {
                    t_et_s,
                    azimuth_rad: aer.azimuth_rad,
                    elevation_rad: aer.elevation_rad,
                    range_km: aer.range_km,
                    above_min_elevation: aer.elevation_rad >= min_elevation_rad,
                    breakdown,
                });
            }

            Ok(LinkBudgetSeries { samples })
        })
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::{
        analysis::coverage::station::GroundStationSpec,
        comms::link::{
            budget::fspl_db,
            pattern::GainPattern,
            units::{BOLTZMANN_DBW_PER_K_HZ, db},
        },
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::TrajectoryMetadata,
        },
        environment::{
            bodies::BodyRegistry,
            frames::{Frame, FrameOrigin, InertialAxes},
            rf::RainPolarization,
            spice::SpiceBackend,
        },
        mission::comms::{Polarization, ReceiverNoise},
    };

    // -----------------------------------------------------------------
    // Per-module SpiceBackend stubs (provider.rs test idiom)
    // -----------------------------------------------------------------

    fn identity6() -> [[f64; 6]; 6] {
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        m
    }

    /// SPICE stub whose body-fixed rotation is the identity, so ECEF
    /// equals J2000 and topocentric geometry has a closed-form oracle.
    struct IdentitySpice;
    impl SpiceBackend for IdentitySpice {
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

    /// SPICE stub whose frame queries fail (loud-failure test).
    struct FailSpice;
    impl SpiceBackend for FailSpice {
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
    // Fixture: station at (0, 0), spacecraft fixed 1000 km overhead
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

    fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad,
        }
    }

    fn ground_terminal() -> GroundTerminalSpec {
        let station = GroundStationSpec::new("gs", 0.0, 0.0);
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

    /// Spacecraft pinned at `position` km over [0, 600] s in the given
    /// frame origin and unit system (J2000 axes).
    ///
    /// A knot is placed at every 60 s of the span so every grid sample of
    /// the tests below hits a knot time exactly: linear resampling
    /// BETWEEN duplicate knots (`v_lo*(1-f) + v_hi*f`) is not bit-exact
    /// for every interior fraction `f`, and the geometry oracle asserts
    /// the range (hence FSPL) bit-exactly. Knot queries reproduce the
    /// stored state bit-for-bit.
    fn pinned_trajectory(position: [f64; 3], origin: FrameOrigin, units: UnitSystem) -> Trajectory {
        let times: Vec<f64> = (0..=10).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for _ in 0..times.len() {
            states.extend_from_slice(&[position[0], position[1], position[2], 0.0, 0.0, 7.5]);
        }
        let frame = Frame {
            origin,
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        };
        let meta = TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: times.len(),
            rejected_steps: 0,
        };
        Trajectory::new(times, states, 6, frame, units, meta, None)
            .expect("fixture trajectory should build")
    }

    /// Spacecraft pinned at [7378.137, 0, 0] km earth-centered J2000
    /// (1000 km above the sub-station point under the identity rotation).
    fn overhead_trajectory() -> Trajectory {
        pinned_trajectory(
            [7378.137, 0.0, 0.0],
            FrameOrigin::CentralBody("earth".into()),
            UnitSystem::DimensionalKm,
        )
    }

    /// Straight-line pass over [0, 600] s: position
    /// `[7378.137, -1500 + 5*t, 0]` km earth-centered J2000 with a knot
    /// every 60 s (every grid sample of the tests hits a knot exactly).
    /// Under the identity rotation the station-relative geometry has
    /// closed forms: `range = sqrt(1000^2 + y^2)` and
    /// `elevation = asin(1000/range)`, so every sample is above the
    /// horizon and the elevation sweeps from about 33.7 deg (the ends) up
    /// to 90 deg (t = 300 s).
    fn passing_trajectory() -> Trajectory {
        let times: Vec<f64> = (0..=10).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for &t in &times {
            states.extend_from_slice(&[7378.137, -1500.0 + 5.0 * t, 0.0, 0.0, 5.0, 0.0]);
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

    /// Rebuild the request's budget exactly the way the service does
    /// (single-home resolver + from_ends), for in-test oracles.
    fn budget_of(request: &LinkBudgetRequest) -> LinkBudget {
        let (transmitter, tx_antenna, receiver, rx_antenna) =
            resolve_link_ends(request).expect("fixture ends should resolve");
        LinkBudget::from_ends(
            transmitter,
            tx_antenna,
            receiver,
            rx_antenna,
            request.bit_rate_bps,
            request.required_ebn0_db,
        )
        .expect("fixture budget should build")
    }

    fn downlink_request() -> LinkBudgetRequest {
        LinkBudgetRequest {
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
        }
    }

    fn uplink_request() -> LinkBudgetRequest {
        LinkBudgetRequest {
            direction: LinkDirection::Uplink,
            transmitter: "gs-tx".to_string(),
            receiver: "sc-rx".to_string(),
            ..downlink_request()
        }
    }

    fn compute_with_identity_spice(request: LinkBudgetRequest) -> LeibnizResult<LinkBudgetSeries> {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        LinkAnalysisService::compute(request, ctx)
    }

    fn expect_rejection(request: LinkBudgetRequest, needle: &str) {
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

    /// MILESTONE KEY TEST: geometry and chain match a hand oracle.
    ///
    /// Identity rotation makes ECEF equal J2000: the spacecraft sits
    /// exactly 1000 km above the (0, 0) station at every instant, so
    /// elevation = pi/2, azimuth = 0.0 (zenith degenerate convention),
    /// range = 1000 km bit-exactly, and the margin equals a chain
    /// recomputed from raw dB arithmetic.
    #[test]
    fn geometry_matches_hand_oracle() {
        let series =
            compute_with_identity_spice(downlink_request()).expect("compute should succeed");
        assert_eq!(series.len(), 11);
        assert!(!series.is_empty());
        assert_eq!(series.closed_sample_count(), 11);

        // Hand-recomputed chain (raw arithmetic with the db helpers).
        let expected_fspl_db = fspl_db(1000.0, SC_FREQUENCY_HZ);
        let eirp_dbw = db(SC_POWER_W) - SC_LINE_LOSS_DB + SC_PEAK_GAIN_DBI;
        let g_over_t_db_k = GROUND_PEAK_GAIN_DBI - 0.0 - db(GROUND_TEMP_K);
        let cn0_dbhz =
            eirp_dbw - expected_fspl_db - 0.0 - 0.0 + g_over_t_db_k - BOLTZMANN_DBW_PER_K_HZ;
        let ebn0_db = cn0_dbhz - db(BIT_RATE_BPS);
        let expected_margin_db = ebn0_db - REQUIRED_EBN0_DB;

        for (i, sample) in series.samples.iter().enumerate() {
            let t = 60.0 * i as f64;
            assert_eq!(sample.t_et_s.to_bits(), t.to_bits(), "sample {i} time");
            assert!(
                (sample.elevation_rad - FRAC_PI_2).abs() <= 1e-12,
                "sample {i} elevation {}",
                sample.elevation_rad
            );
            // Zenith degenerate convention: azimuth exactly 0.0.
            assert_eq!(sample.azimuth_rad, 0.0, "sample {i} azimuth");
            assert!(
                (sample.range_km - 1000.0).abs() <= 1e-9,
                "sample {i} range {}",
                sample.range_km
            );
            assert_eq!(
                sample.breakdown.fspl_db.to_bits(),
                expected_fspl_db.to_bits(),
                "sample {i} fspl"
            );
            assert!(
                (sample.breakdown.margin_db - expected_margin_db).abs() <= 1e-12,
                "sample {i} margin {} vs hand {expected_margin_db}",
                sample.breakdown.margin_db
            );
        }
    }

    /// Uplink transmits from the GROUND chain, downlink from the
    /// SPACECRAFT chain: EIRP and frequency follow the selected
    /// transmitter.
    #[test]
    fn direction_selects_ends() {
        let uplink =
            compute_with_identity_spice(uplink_request()).expect("uplink compute should succeed");
        let up = &uplink.samples[0].breakdown;
        let expected_uplink_eirp_dbw = db(GROUND_POWER_W) - 0.0 + GROUND_PEAK_GAIN_DBI;
        assert!(
            (up.eirp_dbw - expected_uplink_eirp_dbw).abs() <= 1e-12,
            "uplink eirp {} vs {expected_uplink_eirp_dbw}",
            up.eirp_dbw
        );
        assert_eq!(up.frequency_hz, GROUND_FREQUENCY_HZ);

        let downlink = compute_with_identity_spice(downlink_request())
            .expect("downlink compute should succeed");
        let down = &downlink.samples[0].breakdown;
        let expected_downlink_eirp_dbw = db(SC_POWER_W) - SC_LINE_LOSS_DB + SC_PEAK_GAIN_DBI;
        assert!(
            (down.eirp_dbw - expected_downlink_eirp_dbw).abs() <= 1e-12,
            "downlink eirp {} vs {expected_downlink_eirp_dbw}",
            down.eirp_dbw
        );
        assert_eq!(down.frequency_hz, SC_FREQUENCY_HZ);
    }

    #[test]
    fn request_validation_rejections() {
        // Downlink naming a transmitter that only exists on the ground end.
        let mut request = downlink_request();
        request.transmitter = "gs-tx".to_string();
        expect_rejection(
            request,
            "transmitter 'gs-tx' not found in spacecraft comms subsystem for a downlink",
        );

        // Unknown receiver name.
        let mut request = downlink_request();
        request.receiver = "nope".to_string();
        expect_rejection(
            request,
            "receiver 'nope' not found in ground terminal for a downlink",
        );

        // NaN bit rate (rejected by LinkBudget::from_ends, the single
        // source of numeric truth).
        let mut request = downlink_request();
        request.bit_rate_bps = f64::NAN;
        expect_rejection(request, "bit_rate_bps");

        // Zero sample step.
        let mut request = downlink_request();
        request.sample_step_s = 0.0;
        expect_rejection(request, "sample_step_s");

        // Inverted time span.
        let mut request = downlink_request();
        request.time_span = (600.0, 0.0);
        expect_rejection(request, "time_span");

        // Span extending 10 s beyond the trajectory bounds (containment
        // guard against silent clamping).
        let mut request = downlink_request();
        request.time_span = (0.0, 610.0);
        expect_rejection(request, "trajectory time bounds");

        // Span/step pair overflowing the sample cap (batch idiom).
        let mut request = downlink_request();
        request.sample_step_s = 1.0e-4;
        expect_rejection(request, "exceeds the supported limit");
    }

    /// A trajectory whose frame origin is not the station's parent body
    /// must be rejected: the compute loop would otherwise treat (e.g.)
    /// moon-centered positions as Earth-centered ECEF and emit
    /// plausible-looking garbage rows for every sample.
    #[test]
    fn rejects_trajectory_origin_not_station_body() {
        let mut request = downlink_request();
        request.trajectory = pinned_trajectory(
            [7378.137, 0.0, 0.0],
            FrameOrigin::CentralBody("moon".into()),
            UnitSystem::DimensionalKm,
        );
        expect_rejection(request, "must be the ground station's parent body 'earth'");

        // Opaque origins carry no body identity and are equally invalid.
        let mut request = downlink_request();
        request.trajectory = pinned_trajectory(
            [7378.137, 0.0, 0.0],
            FrameOrigin::Opaque("CANONICAL".into()),
            UnitSystem::DimensionalKm,
        );
        expect_rejection(request, "must be the ground station's parent body");

        // Case-insensitive body-name match is accepted.
        let mut request = downlink_request();
        request.trajectory = pinned_trajectory(
            [7378.137, 0.0, 0.0],
            FrameOrigin::CentralBody("Earth".into()),
            UnitSystem::DimensionalKm,
        );
        compute_with_identity_spice(request).expect("matching origin should compute");
    }

    /// Non-dimensional trajectory units must be rejected: slant range
    /// feeds FSPL in km.
    #[test]
    fn rejects_non_km_trajectory_units() {
        for units in [UnitSystem::Nondimensional, UnitSystem::Unknown] {
            let mut request = downlink_request();
            request.trajectory = pinned_trajectory(
                [7378.137, 0.0, 0.0],
                FrameOrigin::CentralBody("earth".into()),
                units,
            );
            expect_rejection(request, "must be dimensional km");
        }
    }

    #[test]
    fn sample_grid_edges() {
        // Step larger than the span: exactly 1 sample, at start.
        let mut request = downlink_request();
        request.sample_step_s = 1000.0;
        let series = compute_with_identity_spice(request).expect("compute should succeed");
        assert_eq!(series.len(), 1);
        assert_eq!(series.samples[0].t_et_s.to_bits(), 0.0_f64.to_bits());

        // Span an exact multiple of the step: the end instant is included.
        let mut request = downlink_request();
        request.sample_step_s = 300.0;
        let series = compute_with_identity_spice(request).expect("compute should succeed");
        assert_eq!(series.len(), 3);
        let times: Vec<f64> = series.samples.iter().map(|s| s.t_et_s).collect();
        assert_eq!(times, vec![0.0, 300.0, 600.0]);

        // Decimal-exact multiple that is inexact in binary (0.7 / 0.1
        // lands just below 7 in f64): the requested end sample must still
        // be emitted.
        let mut request = downlink_request();
        request.time_span = (0.0, 0.7);
        request.sample_step_s = 0.1;
        let series = compute_with_identity_spice(request).expect("compute should succeed");
        assert_eq!(series.len(), 8);
        let last = series.samples.last().expect("series is non-empty").t_et_s;
        assert!((last - 0.7).abs() <= 1e-12, "last sample time {last}");

        // A genuinely fractional ratio still floors: no end sample.
        let mut request = downlink_request();
        request.sample_step_s = 400.0;
        let series = compute_with_identity_spice(request).expect("compute should succeed");
        assert_eq!(series.len(), 2);
        let times: Vec<f64> = series.samples.iter().map(|s| s.t_et_s).collect();
        assert_eq!(times, vec![0.0, 400.0]);
    }

    /// A sample below the station's elevation mask must never count as
    /// closed, even when the free-space margin is hugely positive
    /// (through-the-planet geometry has no physical link).
    #[test]
    fn below_mask_samples_are_never_closed() {
        // 90 deg east of the station under the identity rotation: below
        // the local horizon, but the free-space chain still shows a large
        // positive margin at ~9752 km.
        let mut request = downlink_request();
        request.trajectory = pinned_trajectory(
            [0.0, 7378.137, 0.0],
            FrameOrigin::CentralBody("earth".into()),
            UnitSystem::DimensionalKm,
        );
        let series = compute_with_identity_spice(request).expect("compute should succeed");
        assert_eq!(series.len(), 11);
        for sample in &series.samples {
            assert!(sample.elevation_rad < 0.0, "below the horizon");
            assert!(
                sample.breakdown.margin_db > 0.0,
                "free-space margin stays positive at {} km",
                sample.range_km
            );
            assert!(!sample.above_min_elevation);
        }
        assert_eq!(series.visible_sample_count(), 0);
        assert_eq!(series.closed_sample_count(), 0);

        // Above the horizon but below the 5 deg default mask (exactly
        // 2 deg elevation by ENU construction): still not closed.
        let elevation = 2.0_f64.to_radians();
        let station_ecef = [6378.137, 0.0, 0.0];
        let rho = 1000.0;
        let low = [
            station_ecef[0] + rho * elevation.sin(),
            rho * elevation.cos(),
            0.0,
        ];
        let mut request = downlink_request();
        request.trajectory = pinned_trajectory(
            low,
            FrameOrigin::CentralBody("earth".into()),
            UnitSystem::DimensionalKm,
        );
        let series = compute_with_identity_spice(request).expect("compute should succeed");
        for sample in &series.samples {
            assert!(
                sample.elevation_rad > 0.0 && sample.elevation_rad < 5.0_f64.to_radians(),
                "elevation {} should sit between horizon and mask",
                sample.elevation_rad
            );
            assert!(sample.breakdown.margin_db > 0.0);
            assert!(!sample.above_min_elevation);
        }
        assert_eq!(series.closed_sample_count(), 0);
    }

    /// Services fail loudly: a SPICE failure propagates as Err, never as
    /// silent zeros or infinities.
    #[test]
    fn spice_failure_propagates_error() {
        let spice = FailSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        LinkAnalysisService::compute(downlink_request(), ctx)
            .expect_err("a failing SPICE backend must propagate an error");
    }

    fn sample_bits(sample: &LinkBudgetSamplePoint) -> Vec<u64> {
        let b = &sample.breakdown;
        [
            sample.t_et_s,
            sample.azimuth_rad,
            sample.elevation_rad,
            sample.range_km,
            b.frequency_hz,
            b.bit_rate_bps,
            b.range_km,
            b.tx_off_boresight_rad,
            b.rx_off_boresight_rad,
            b.tx_power_dbw,
            b.tx_line_loss_db,
            b.tx_gain_dbi,
            b.eirp_dbw,
            b.fspl_db,
            b.atmospheric_db,
            b.polarization_db,
            b.rx_gain_dbi,
            b.rx_line_loss_db,
            b.g_over_t_db_k,
            b.cn0_dbhz,
            b.ebn0_db,
            b.required_ebn0_db,
            b.margin_db,
        ]
        .iter()
        .map(|v| v.to_bits())
        .collect()
    }

    /// MILESTONE KEY TEST (determinism invariant): two identical runs are
    /// bit-identical in every f64 field of every sample.
    #[test]
    fn two_identical_runs_bit_identical() {
        let first =
            compute_with_identity_spice(downlink_request()).expect("first run should succeed");
        let second =
            compute_with_identity_spice(downlink_request()).expect("second run should succeed");
        assert_eq!(first.len(), second.len());
        assert!(!first.is_empty());
        for (i, (a, b)) in first.samples.iter().zip(second.samples.iter()).enumerate() {
            assert_eq!(sample_bits(a), sample_bits(b), "sample {i} differs");
        }
    }

    /// MILESTONE KEY TEST (C3 FreeSpaceOnly regression, tolerance 0):
    /// a series computed with `rf_propagation = FreeSpaceOnly` has every
    /// `breakdown.atmospheric_db` bit-equal to 0.0 and every `margin_db`
    /// bit-equal to the in-test C1 recompute
    /// `budget.evaluate(LinkSample::ideal_free_space(range)).margin_db` —
    /// the C1 chain is reproduced BIT-IDENTICALLY.
    #[test]
    fn free_space_only_bit_identical_to_c1() {
        let mut request = downlink_request();
        request.trajectory = passing_trajectory();
        let budget = budget_of(&request);
        let series = compute_with_identity_spice(request).expect("compute should succeed");
        assert_eq!(series.len(), 11);

        for (i, sample) in series.samples.iter().enumerate() {
            assert_eq!(
                sample.breakdown.atmospheric_db.to_bits(),
                0.0_f64.to_bits(),
                "sample {i} atmospheric term must be exactly +0.0"
            );
            let expected_margin_db = budget
                .evaluate(&LinkSample::ideal_free_space(sample.range_km))
                .margin_db;
            assert_eq!(
                sample.breakdown.margin_db.to_bits(),
                expected_margin_db.to_bits(),
                "sample {i} margin {} vs C1 recompute {expected_margin_db}",
                sample.breakdown.margin_db
            );
        }
    }

    /// Two identical requests differing ONLY in `rf_propagation`
    /// (FreeSpaceOnly vs the fixed ItuAnalytic fixture): per sample the
    /// margin drop equals the reported atmospheric term (1e-12 absolute),
    /// the reported term bit-equals a direct call of the public factory
    /// model at (budget frequency, sample elevation), attenuation is
    /// strictly positive at every above-horizon sample, and the
    /// lowest-elevation sample sees strictly more loss than the highest
    /// (elevation dependence non-vacuous).
    #[test]
    fn itu_margin_drop_equals_attenuation() {
        let mut free_request = downlink_request();
        free_request.trajectory = passing_trajectory();
        let mut itu_request = free_request.clone();
        itu_request.rf_propagation = itu_config();

        let budget = budget_of(&itu_request);
        let model = build_rf_propagation(&itu_config()).expect("itu model should build");

        let free = compute_with_identity_spice(free_request).expect("free-space run");
        let itu = compute_with_identity_spice(itu_request).expect("itu run");
        assert_eq!(free.len(), itu.len());
        assert!(!itu.is_empty());

        let mut lowest: Option<&LinkBudgetSamplePoint> = None;
        let mut highest: Option<&LinkBudgetSamplePoint> = None;
        for (i, (f, a)) in free.samples.iter().zip(itu.samples.iter()).enumerate() {
            // Identical geometry columns (the model only enters the chain).
            assert_eq!(f.elevation_rad.to_bits(), a.elevation_rad.to_bits());
            assert_eq!(f.range_km.to_bits(), a.range_km.to_bits());

            // Margin drop = atmospheric term, 1e-12 absolute.
            let drop_db = f.breakdown.margin_db - a.breakdown.margin_db;
            assert!(
                (drop_db - a.breakdown.atmospheric_db).abs() <= 1e-12,
                "sample {i}: margin drop {drop_db} dB vs atmospheric {} dB",
                a.breakdown.atmospheric_db
            );

            // The reported term bit-equals the public factory model.
            let expected_db = model.attenuation_db(budget.frequency_hz(), a.elevation_rad);
            assert_eq!(
                a.breakdown.atmospheric_db.to_bits(),
                expected_db.to_bits(),
                "sample {i}: reported {} dB vs factory model {expected_db} dB",
                a.breakdown.atmospheric_db
            );

            // Every fixture sample is above the horizon: attenuation must
            // be strictly positive there.
            assert!(a.elevation_rad > 0.0, "sample {i} must be above-horizon");
            assert!(
                a.breakdown.atmospheric_db > 0.0,
                "sample {i}: above-horizon attenuation must be strictly positive"
            );

            if lowest.is_none_or(|s| a.elevation_rad < s.elevation_rad) {
                lowest = Some(a);
            }
            if highest.is_none_or(|s| a.elevation_rad > s.elevation_rad) {
                highest = Some(a);
            }
        }

        // Elevation dependence non-vacuous: strictly more loss at the
        // lowest-elevation sample than at the highest.
        let lowest = lowest.expect("series is non-empty");
        let highest = highest.expect("series is non-empty");
        assert!(lowest.elevation_rad < highest.elevation_rad);
        assert!(
            lowest.breakdown.atmospheric_db > highest.breakdown.atmospheric_db,
            "attenuation at {} rad ({} dB) must exceed attenuation at {} rad ({} dB)",
            lowest.elevation_rad,
            lowest.breakdown.atmospheric_db,
            highest.elevation_rad,
            highest.breakdown.atmospheric_db
        );
    }

    /// A request carrying an out-of-window ItuAnalytic field is rejected
    /// at the request boundary with the core message naming the field
    /// (validation step 4.5).
    #[test]
    fn validate_rejects_bad_rf_config() {
        let mut request = downlink_request();
        request.rf_propagation = RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3: -1.0,
            rain_rate_mm_h: 25.0,
            rain_exceedance_percent: 0.01,
            rain_height_km: 4.0,
            rain_polarization: RainPolarization::Circular,
        };
        expect_rejection(request, "water_vapor_density_g_m3");
    }

    /// Downlink request whose spacecraft transmitter carrier is
    /// `frequency_hz` and whose RF propagation is `rf_propagation`
    /// (single-transmitter chain, otherwise the fixture values).
    fn request_with_carrier(
        frequency_hz: f64,
        rf_propagation: RfPropagationConfig,
    ) -> LinkBudgetRequest {
        let mut request = downlink_request();
        request.spacecraft_comms = CommsSubsystem::new()
            .with_antennas(spacecraft_subsystem().antennas().to_vec())
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("sc-tx", frequency_hz, SC_POWER_W, SC_LINE_LOSS_DB, "hga")
                    .expect("transmitter should build"),
            ])
            .expect("transmitters should validate");
        request.rf_propagation = rf_propagation;
        request
    }

    /// A request selecting an `ItuAnalytic` model whose validity windows
    /// exclude the resolved transmitter carrier is rejected loudly at
    /// the request boundary (validation step 4.5) instead of letting
    /// eval silently flat-clamp the carrier: 94 GHz (W-band) violates
    /// the gaseous [1, 57] GHz window, and 45 GHz (Q/V-band) violates
    /// the rain [1, 40] GHz window only while rain is active. The same
    /// carriers pass with `FreeSpaceOnly` (no atmospheric fit).
    #[test]
    fn validate_rejects_out_of_window_itu_carrier() {
        let itu_rain = itu_config();
        let itu_no_rain = RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3: 7.5,
            rain_rate_mm_h: 0.0,
            rain_exceedance_percent: 0.01,
            rain_height_km: 4.0,
            rain_polarization: RainPolarization::Circular,
        };

        // W-band carrier: outside the gaseous window with or without rain.
        expect_rejection(
            request_with_carrier(94.0e9, itu_rain),
            "gaseous model validity window [1, 57] GHz",
        );
        expect_rejection(
            request_with_carrier(94.0e9, itu_no_rain),
            "gaseous model validity window [1, 57] GHz",
        );

        // Q/V-band carrier: inside the gaseous window, outside the rain
        // window — rejected only while the rain term is active.
        expect_rejection(
            request_with_carrier(45.0e9, itu_rain),
            "rain model validity window [1, 40] GHz",
        );
        request_with_carrier(45.0e9, itu_no_rain)
            .validate()
            .expect("gaseous-only 45 GHz carrier should validate");

        // FreeSpaceOnly imposes no window: the 94 GHz request computes.
        let series = compute_with_identity_spice(request_with_carrier(
            94.0e9,
            RfPropagationConfig::FreeSpaceOnly,
        ))
        .expect("free-space 94 GHz carrier should compute");
        assert_eq!(series.len(), 11);

        // The fixture X-band carrier stays valid with the full ItuAnalytic
        // model (regression guard for the new check).
        request_with_carrier(SC_FREQUENCY_HZ, itu_config())
            .validate()
            .expect("X-band carrier should stay valid");
    }
}
