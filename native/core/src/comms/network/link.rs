//! End-agnostic link model (C5, plan DOMAIN layer): [`LinkEnd`] wraps
//! either a trajectory-backed spacecraft RF chain or a ground terminal,
//! and [`LinkSpec`] describes ONE unidirectional link between two ends
//! (duplex = two specs).
//!
//! FROZEN conventions restated: link direction — uplink = ground to
//! space, downlink = space to ground, crosslink = space to space; every
//! `LinkSpec` is unidirectional; `margin_db = achieved - required` and
//! the access switching function is `g = closure_threshold_db -
//! margin_db` with `g < 0` = access; Doppler `f_rx = f_tx * (1 -
//! range_rate/c)` with positive range rate = opening; time is TDB `et`
//! seconds past J2000; all dB arithmetic via the single-home helpers in
//! `comms/link/units.rs`; antenna frame is `{position_b, boresight_b,
//! reference_b}` body-frame unit vectors. Fully deterministic (no RNG):
//! bit-identical replay is a test invariant.

use crate::{
    comms::{
        link::{
            budget::{LinkBudget, LinkDirection},
            service::{
                LinkBudgetRequest, direction_phrase, missing_antenna_error, missing_element_error,
            },
        },
        modem::ModemConfig,
        network::terminal::GroundTerminalSpec,
    },
    dynamics::trajectory::Trajectory,
    environment::rf::RfPropagationConfig,
    mission::comms::{AntennaSpec, CommsSubsystem, ReceiverSpec, TransmitterSpec},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// The transmit end in error messages.
const TX_END: &str = "transmit end";

/// The receive end in error messages.
const RX_END: &str = "receive end";

/// One end of a unidirectional link: either a spacecraft (propagated
/// trajectory plus RF chain) or a ground terminal (station geometry plus
/// RF chain).
#[derive(Debug, Clone)]
pub enum LinkEnd {
    /// Spacecraft end: a propagated trajectory (J2000 axes, km and km/s)
    /// carrying the RF chain that transmits or receives at this end.
    SpacecraftAntenna {
        /// Propagated spacecraft trajectory (J2000 axes, km and km/s).
        trajectory: Trajectory,
        /// Spacecraft RF chain (antennas, transmitters, receivers,
        /// transponders).
        comms: CommsSubsystem,
    },
    /// Ground end: station geometry plus RF chain.
    GroundTerminal {
        /// Ground terminal (station geometry plus RF chain).
        terminal: GroundTerminalSpec,
    },
}

impl LinkEnd {
    /// Whether this end is a spacecraft (trajectory-backed) end.
    pub fn is_spacecraft(&self) -> bool {
        matches!(self, LinkEnd::SpacecraftAntenna { .. })
    }

    fn hardware(&self) -> LinkHardwareEnd<'_> {
        match self {
            LinkEnd::SpacecraftAntenna { comms, .. } => LinkHardwareEnd::Spacecraft(comms),
            LinkEnd::GroundTerminal { terminal } => LinkHardwareEnd::Ground(terminal),
        }
    }
}

/// Trajectory-free RF hardware at one end of a link.
///
/// This borrowed domain view lets structural lowering validate endpoint,
/// element, antenna, and carrier rules before any trajectory provider runs.
/// Executable [`LinkSpec`] validation delegates to the same view.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LinkHardwareEnd<'a> {
    /// Spacecraft RF chain without its runtime trajectory.
    Spacecraft(&'a CommsSubsystem),
    /// Ground-terminal geometry and RF chain.
    Ground(&'a GroundTerminalSpec),
}

impl<'a> LinkHardwareEnd<'a> {
    /// Validate this end's own hardware specification.
    fn validate(self) -> LeibnizResult<()> {
        match self {
            Self::Spacecraft(comms) => comms.validate(),
            Self::Ground(terminal) => terminal.validate(),
        }
    }

    /// Resolve a named transmitter in this end's RF chain.
    fn transmitter(self, name: &str) -> Option<&'a TransmitterSpec> {
        match self {
            Self::Spacecraft(comms) => comms.transmitter(name),
            Self::Ground(terminal) => terminal.transmitter(name),
        }
    }

    /// Resolve a named receiver in this end's RF chain.
    fn receiver(self, name: &str) -> Option<&'a ReceiverSpec> {
        match self {
            Self::Spacecraft(comms) => comms.receiver(name),
            Self::Ground(terminal) => terminal.receiver(name),
        }
    }

    /// Resolve a named antenna in this end's RF chain.
    fn antenna(self, name: &str) -> Option<&'a AntennaSpec> {
        match self {
            Self::Spacecraft(comms) => comms.antenna(name),
            Self::Ground(terminal) => terminal.antenna(name),
        }
    }
}

/// Trajectory-free, borrowed definition of one unidirectional link.
///
/// It is the single domain validation surface for both structural lowering
/// and executable [`LinkSpec`] requests. Runtime-only trajectory data is
/// intentionally absent.
#[derive(Debug, Clone)]
pub struct LinkHardwareSpec<'a> {
    /// Transmitting hardware end.
    pub tx: LinkHardwareEnd<'a>,
    /// Transmitter name resolved on `tx`.
    pub transmitter: &'a str,
    /// Receiving hardware end.
    pub rx: LinkHardwareEnd<'a>,
    /// Receiver name resolved on `rx`.
    pub receiver: &'a str,
    /// Information bit rate, bit/s.
    pub bit_rate_bps: f64,
    /// Required Eb/N0, dB.
    pub required_ebn0_db: f64,
    /// RF propagation model configuration.
    pub rf_propagation: RfPropagationConfig,
    /// Optional modem layer.
    pub modem: Option<&'a ModemConfig>,
}

impl<'a> LinkHardwareSpec<'a> {
    /// Direction implied by the two hardware ends.
    pub fn direction(&self) -> LeibnizResult<LinkDirection> {
        match (self.tx, self.rx) {
            (LinkHardwareEnd::Ground(_), LinkHardwareEnd::Spacecraft(_)) => {
                Ok(LinkDirection::Uplink)
            }
            (LinkHardwareEnd::Spacecraft(_), LinkHardwareEnd::Ground(_)) => {
                Ok(LinkDirection::Downlink)
            }
            (LinkHardwareEnd::Spacecraft(_), LinkHardwareEnd::Spacecraft(_)) => {
                Ok(LinkDirection::Crosslink)
            }
            (LinkHardwareEnd::Ground(_), LinkHardwareEnd::Ground(_)) => {
                Err(LeibnizError::validation(
                    "link spec has a ground terminal at both the transmit end and the receive \
                     end: ground-to-ground links are not supported",
                ))
            }
        }
    }

    /// Validate both RF ends, element resolution, link-budget numbers,
    /// propagation compatibility, and the optional modem.
    pub fn validate(&self) -> LeibnizResult<()> {
        self.tx.validate()?;
        self.rx.validate()?;
        let direction = self.direction()?;
        let budget = self.budget()?;
        self.rf_propagation.validate()?;
        self.rf_propagation
            .validate_carrier_frequency_hz(budget.frequency_hz())?;
        if direction == LinkDirection::Crosslink {
            match &self.rf_propagation {
                RfPropagationConfig::FreeSpaceOnly => {}
                RfPropagationConfig::ItuAnalytic { .. } => {
                    return Err(LeibnizError::validation(
                        "crosslink link spec rf_propagation must be FreeSpaceOnly: atmospheric \
                         models require a ground-anchored end to derive a station-local \
                         elevation (no local-up direction exists between two space ends)",
                    ));
                }
            }
        }
        if let Some(modem) = self.modem {
            modem.validate()?;
        }
        Ok(())
    }

    /// Resolve the transmitting and receiving RF chains.
    pub fn resolve(
        &self,
    ) -> LeibnizResult<(
        &'a TransmitterSpec,
        &'a AntennaSpec,
        &'a ReceiverSpec,
        &'a AntennaSpec,
    )> {
        let phrase = direction_phrase(self.direction()?);
        let transmitter = self.tx.transmitter(self.transmitter).ok_or_else(|| {
            missing_element_error("transmitter", self.transmitter, TX_END, phrase)
        })?;
        let tx_antenna = self.tx.antenna(transmitter.antenna()).ok_or_else(|| {
            missing_antenna_error(
                "transmitter",
                transmitter.name(),
                transmitter.antenna(),
                TX_END,
                phrase,
            )
        })?;
        let receiver = self
            .rx
            .receiver(self.receiver)
            .ok_or_else(|| missing_element_error("receiver", self.receiver, RX_END, phrase))?;
        let rx_antenna = self.rx.antenna(receiver.antenna()).ok_or_else(|| {
            missing_antenna_error(
                "receiver",
                receiver.name(),
                receiver.antenna(),
                RX_END,
                phrase,
            )
        })?;
        Ok((transmitter, tx_antenna, receiver, rx_antenna))
    }

    /// Build the direction-agnostic static link budget.
    pub fn budget(&self) -> LeibnizResult<LinkBudget> {
        let (transmitter, tx_antenna, receiver, rx_antenna) = self.resolve()?;
        LinkBudget::from_ends(
            transmitter,
            tx_antenna,
            receiver,
            rx_antenna,
            self.bit_rate_bps,
            self.required_ebn0_db,
        )
    }
}

/// One unidirectional link between two [`LinkEnd`]s (FROZEN: duplex = two
/// specs), with named transmitter/receiver elements resolved on the
/// transmitting/receiving end respectively. The concrete antenna at each
/// end is identified through the resolved element's antenna name-ref
/// (single source, no redundant field).
#[derive(Debug, Clone)]
pub struct LinkSpec {
    /// Transmitting end.
    pub tx: LinkEnd,
    /// Transmitter name, resolved on the transmitting end.
    pub transmitter: String,
    /// Receiving end.
    pub rx: LinkEnd,
    /// Receiver name, resolved on the receiving end.
    pub receiver: String,
    /// Information bit rate, bit/s.
    pub bit_rate_bps: f64,
    /// Required Eb/N0, dB.
    pub required_ebn0_db: f64,
    /// RF propagation model configuration (`FreeSpaceOnly` reproduces the
    /// free-space chain bit-identically; the C3 seam).
    pub rf_propagation: RfPropagationConfig,
    /// Optional C4 modem layer (MODCOD ladder + ACM policy); `None`
    /// leaves the modem columns absent on every sample.
    pub modem: Option<ModemConfig>,
}

impl LinkSpec {
    /// Borrow the deterministic hardware-only portion of this executable
    /// link. The returned view contains no trajectory state.
    pub fn hardware(&self) -> LinkHardwareSpec<'_> {
        LinkHardwareSpec {
            tx: self.tx.hardware(),
            transmitter: &self.transmitter,
            rx: self.rx.hardware(),
            receiver: &self.receiver,
            bit_rate_bps: self.bit_rate_bps,
            required_ebn0_db: self.required_ebn0_db,
            rf_propagation: self.rf_propagation,
            modem: self.modem.as_ref(),
        }
    }

    /// Direction implied by the two ends (FROZEN): ground-to-space =
    /// `Uplink`, space-to-ground = `Downlink`, space-to-space =
    /// `Crosslink`; ground-to-ground is a validation error.
    pub fn direction(&self) -> LeibnizResult<LinkDirection> {
        self.hardware().direction()
    }

    /// Validate the spec: both ends valid, named elements resolvable on
    /// the direction-appropriate end, numeric parameters finite and
    /// positive where required.
    ///
    /// FROZEN v1 rule: a crosslink (space to space) MUST use
    /// [`RfPropagationConfig::FreeSpaceOnly`] — atmospheric models require
    /// a ground-anchored end to derive a station-local elevation (the
    /// `TARGET_UP_DEGENERATE_KM` rationale in
    /// `comms/constraints/link_closure.rs`).
    pub fn validate(&self) -> LeibnizResult<()> {
        self.hardware().validate()
    }

    /// Resolve the transmit and receive chains from the two ends:
    /// `(transmitter, tx_antenna, receiver, rx_antenna)`, with each
    /// antenna resolved from the SAME end as its owning element — the
    /// end-agnostic generalization of the C1 `resolve_link_ends` in
    /// `comms/link/service.rs`.
    pub fn resolve(
        &self,
    ) -> LeibnizResult<(&TransmitterSpec, &AntennaSpec, &ReceiverSpec, &AntennaSpec)> {
        self.hardware().resolve()
    }

    /// Build the direction-agnostic static [`LinkBudget`] from the
    /// resolved ends (FROZEN chain order, dB single home
    /// `comms/link/units.rs`).
    pub fn budget(&self) -> LeibnizResult<LinkBudget> {
        self.hardware().budget()
    }

    /// Lower this spec to a ground-anchored [`LinkBudgetRequest`]
    /// (uplink/downlink only; the crosslink direction is rejected —
    /// crosslinks use `comms::crosslink::CrosslinkContactRequest`).
    /// `time_span` is absolute `(start_et_s, end_et_s)` TDB seconds and
    /// must be contained in the trajectory bounds.
    pub fn to_link_budget_request(
        &self,
        time_span: (f64, f64),
        sample_step_s: f64,
        central_mu_km3_s2: f64,
    ) -> LeibnizResult<LinkBudgetRequest> {
        let direction = self.direction()?;
        let (space_end, ground_end) = match direction {
            LinkDirection::Downlink => (&self.tx, &self.rx),
            LinkDirection::Uplink => (&self.rx, &self.tx),
            LinkDirection::Crosslink => {
                return Err(LeibnizError::validation(
                    "crosslink links have no ground terminal; use CrosslinkContactRequest for \
                     space-to-space contact computation",
                ));
            }
        };
        // Unreachable by construction of direction(); errors defensively
        // rather than panicking (service convention: fail loudly).
        let LinkEnd::SpacecraftAntenna { trajectory, comms } = space_end else {
            return Err(LeibnizError::runtime(
                "link spec direction/end mismatch: expected a spacecraft end",
            ));
        };
        let LinkEnd::GroundTerminal { terminal } = ground_end else {
            return Err(LeibnizError::runtime(
                "link spec direction/end mismatch: expected a ground terminal end",
            ));
        };
        Ok(LinkBudgetRequest {
            trajectory: trajectory.clone(),
            terminal: terminal.clone(),
            spacecraft_comms: comms.clone(),
            direction,
            transmitter: self.transmitter.clone(),
            receiver: self.receiver.clone(),
            bit_rate_bps: self.bit_rate_bps,
            required_ebn0_db: self.required_ebn0_db,
            time_span,
            sample_step_s,
            rf_propagation: self.rf_propagation,
            central_mu_km3_s2,
            modem: self.modem.clone(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::{access::StateProvider, coverage::station::GroundStationSpec},
        comms::{
            link::{pattern::GainPattern, service::resolve_link_ends},
            modem::acm::AcmConfig,
        },
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::TrajectoryMetadata,
        },
        environment::{
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
            rf::RainPolarization,
        },
        mission::comms::{Polarization, ReceiverNoise},
        runtime::validation::Validatable,
    };

    // -----------------------------------------------------------------
    // Fixtures: the C1/C2 chain (Gaussian antennas, station at (0, 0))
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
        let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 5.0, "earth", 6378.137)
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

    /// Earth-centered J2000 trajectory with a knot every 60 s of
    /// `[0, t_end]` holding the given per-knot state closure (the
    /// `comms/contacts.rs` fixture idiom).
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

    /// Spacecraft pinned at [7378.137, 0, 0] km earth-centered J2000.
    fn overhead_trajectory() -> Trajectory {
        knotted_trajectory(600.0, |_| [7378.137, 0.0, 0.0, 0.0, 0.0, 7.5])
    }

    fn spacecraft_end() -> LinkEnd {
        LinkEnd::SpacecraftAntenna {
            trajectory: overhead_trajectory(),
            comms: spacecraft_subsystem(),
        }
    }

    fn ground_end() -> LinkEnd {
        LinkEnd::GroundTerminal {
            terminal: ground_terminal(),
        }
    }

    fn spec(tx: LinkEnd, transmitter: &str, rx: LinkEnd, receiver: &str) -> LinkSpec {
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

    fn downlink_spec() -> LinkSpec {
        spec(spacecraft_end(), "sc-tx", ground_end(), "gs-rx")
    }

    fn uplink_spec() -> LinkSpec {
        spec(ground_end(), "gs-tx", spacecraft_end(), "sc-rx")
    }

    fn crosslink_spec() -> LinkSpec {
        spec(spacecraft_end(), "sc-tx", spacecraft_end(), "sc-rx")
    }

    /// The C1 request equivalent to the downlink/uplink specs above.
    fn link_budget_request(
        direction: LinkDirection,
        transmitter: &str,
        receiver: &str,
    ) -> LinkBudgetRequest {
        LinkBudgetRequest {
            trajectory: overhead_trajectory(),
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction,
            transmitter: transmitter.to_string(),
            receiver: receiver.to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: REQUIRED_EBN0_DB,
            time_span: (0.0, 600.0),
            sample_step_s: 60.0,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            central_mu_km3_s2: 0.0,
            modem: None,
        }
    }

    /// The fixed C3 `ItuAnalytic` test configuration.
    fn itu_config() -> RfPropagationConfig {
        RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3: 7.5,
            rain_rate_mm_h: 25.0,
            rain_exceedance_percent: 0.01,
            rain_height_km: 4.0,
            rain_polarization: RainPolarization::Circular,
        }
    }

    /// C4 modem fixture: the 4-rung DVB-S2 ladder under
    /// threshold-hysteresis ACM (the `comms/contacts.rs` fixture).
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

    fn expect_rejection(result: LeibnizResult<()>, needle: &str) {
        let err = result.expect_err("expected a validation rejection");
        let msg = err.to_string();
        assert!(
            msg.contains(needle),
            "message '{msg}' should contain '{needle}'"
        );
    }

    // -----------------------------------------------------------------
    // Tests
    // -----------------------------------------------------------------

    /// FROZEN direction derivation for all four end-kind combinations:
    /// ground-to-space = uplink, space-to-ground = downlink,
    /// space-to-space = crosslink, ground-to-ground rejected.
    #[test]
    fn direction_all_end_combinations() {
        assert_eq!(
            downlink_spec().direction().expect("downlink should derive"),
            LinkDirection::Downlink
        );
        assert_eq!(
            uplink_spec().direction().expect("uplink should derive"),
            LinkDirection::Uplink
        );
        assert_eq!(
            crosslink_spec()
                .direction()
                .expect("crosslink should derive"),
            LinkDirection::Crosslink
        );
        assert!(downlink_spec().tx.is_spacecraft());
        assert!(!downlink_spec().rx.is_spacecraft());

        let err = spec(ground_end(), "gs-tx", ground_end(), "gs-rx")
            .direction()
            .expect_err("ground-to-ground must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("ground-to-ground links are not supported"),
            "message '{msg}'"
        );
        assert!(
            msg.contains("transmit end") && msg.contains("receive end"),
            "message '{msg}' should name both ends"
        );
    }

    /// The end-agnostic resolver returns the SAME named elements as the
    /// C1 `resolve_link_ends` on the equivalent `LinkBudgetRequest`, in
    /// both ground-ended directions.
    #[test]
    fn resolve_matches_c1_resolver_both_directions() {
        let cases = [
            (
                downlink_spec(),
                link_budget_request(LinkDirection::Downlink, "sc-tx", "gs-rx"),
            ),
            (
                uplink_spec(),
                link_budget_request(LinkDirection::Uplink, "gs-tx", "sc-rx"),
            ),
        ];
        for (link_spec, request) in cases {
            let (tx, tx_antenna, rx, rx_antenna) =
                link_spec.resolve().expect("spec ends should resolve");
            let (c1_tx, c1_tx_antenna, c1_rx, c1_rx_antenna) =
                resolve_link_ends(&request).expect("C1 ends should resolve");
            assert_eq!(tx.name(), c1_tx.name());
            assert_eq!(tx_antenna.name(), c1_tx_antenna.name());
            assert_eq!(rx.name(), c1_rx.name());
            assert_eq!(rx_antenna.name(), c1_rx_antenna.name());
            // The numeric truth follows: identical budgets.
            let budget = link_spec.budget().expect("spec budget should build");
            let c1_budget = LinkBudget::from_ends(
                c1_tx,
                c1_tx_antenna,
                c1_rx,
                c1_rx_antenna,
                request.bit_rate_bps,
                request.required_ebn0_db,
            )
            .expect("C1 budget should build");
            assert_eq!(budget, c1_budget);
        }
    }

    /// All three supported directions validate on the happy path
    /// (crosslink under the FROZEN FreeSpaceOnly v1 rule; a ground-ended
    /// link may carry `ItuAnalytic`).
    #[test]
    fn validate_happy_paths() {
        downlink_spec()
            .validate()
            .expect("downlink should validate");
        uplink_spec().validate().expect("uplink should validate");
        crosslink_spec()
            .validate()
            .expect("free-space crosslink should validate");

        let mut itu_downlink = downlink_spec();
        itu_downlink.rf_propagation = itu_config();
        itu_downlink
            .validate()
            .expect("ground-anchored itu downlink should validate");

        let mut with_modem = downlink_spec();
        with_modem.modem = Some(modem_config());
        with_modem
            .validate()
            .expect("modem-carrying downlink should validate");
    }

    #[test]
    fn validate_rejections() {
        // Unknown transmitter names the transmit end.
        let mut bad = downlink_spec();
        bad.transmitter = "nope".to_string();
        expect_rejection(
            bad.validate(),
            "transmitter 'nope' not found in transmit end for a downlink",
        );

        // Unknown receiver names the receive end.
        let mut bad = downlink_spec();
        bad.receiver = "nope".to_string();
        expect_rejection(
            bad.validate(),
            "receiver 'nope' not found in receive end for a downlink",
        );

        // Crosslink direction is checked too: the crosslink phrase flows
        // through the same resolver messages.
        let mut bad = crosslink_spec();
        bad.transmitter = "gs-tx".to_string();
        expect_rejection(
            bad.validate(),
            "transmitter 'gs-tx' not found in transmit end for a crosslink",
        );

        // FROZEN v1 rule: crosslink + ItuAnalytic names rf_propagation.
        let mut bad = crosslink_spec();
        bad.rf_propagation = itu_config();
        expect_rejection(bad.validate(), "rf_propagation");

        // Zero bit rate bubbles the LinkBudget message.
        let mut bad = downlink_spec();
        bad.bit_rate_bps = 0.0;
        expect_rejection(bad.validate(), "bit_rate_bps");

        // A bad modem ladder bubbles the ModemConfig message.
        let mut bad = downlink_spec();
        bad.modem = Some(ModemConfig {
            symbol_rate_hz: 5.0e6,
            modcod_ids: vec!["not-a-modcod".to_string()],
            acm: AcmConfig::ThresholdHysteresis {
                up_threshold_db: 3.0,
                down_threshold_db: -1.0,
                initial_modcod_id: None,
            },
        });
        expect_rejection(bad.validate(), "modcod_ids");
    }

    /// The C5 bridge copies every field into the C1 request shape for
    /// both ground-ended directions (the spacecraft/ground ends land on
    /// the direction-appropriate request fields) and rejects crosslinks.
    #[test]
    fn to_link_budget_request_copies_fields_and_rejects_crosslink() {
        let time_span = (0.0, 600.0);
        let sample_step_s = 60.0;
        let central_mu_km3_s2 = 398600.4418;

        for (link_spec, direction, transmitter, receiver) in [
            (downlink_spec(), LinkDirection::Downlink, "sc-tx", "gs-rx"),
            (uplink_spec(), LinkDirection::Uplink, "gs-tx", "sc-rx"),
        ] {
            let mut link_spec = link_spec;
            link_spec.modem = Some(modem_config());
            let request = link_spec
                .to_link_budget_request(time_span, sample_step_s, central_mu_km3_s2)
                .expect("ground-ended bridge should build");
            assert_eq!(request.direction, direction);
            assert_eq!(request.transmitter, transmitter);
            assert_eq!(request.receiver, receiver);
            assert_eq!(request.bit_rate_bps.to_bits(), BIT_RATE_BPS.to_bits());
            assert_eq!(
                request.required_ebn0_db.to_bits(),
                REQUIRED_EBN0_DB.to_bits()
            );
            assert_eq!(request.time_span, time_span);
            assert_eq!(request.sample_step_s.to_bits(), sample_step_s.to_bits());
            assert_eq!(
                request.central_mu_km3_s2.to_bits(),
                central_mu_km3_s2.to_bits()
            );
            assert_eq!(request.rf_propagation, RfPropagationConfig::FreeSpaceOnly);
            assert_eq!(request.modem, Some(modem_config()));
            // The spacecraft trajectory/chain and ground terminal came out
            // of the direction-appropriate ends.
            assert_eq!(
                StateProvider::time_bounds(&request.trajectory),
                StateProvider::time_bounds(&overhead_trajectory())
            );
            assert_eq!(request.terminal.station().id(), "gs");
            assert!(request.spacecraft_comms.transmitter("sc-tx").is_some());
            assert!(request.spacecraft_comms.receiver("sc-rx").is_some());
            // The bridge output passes the full C1 request validation.
            request
                .validate()
                .expect("bridged request should validate")
                .into_inner();
        }

        let err = crosslink_spec()
            .to_link_budget_request(time_span, sample_step_s, central_mu_km3_s2)
            .expect_err("crosslink bridge must be rejected");
        assert!(
            err.to_string()
                .contains("crosslink links have no ground terminal"),
            "message '{err}'"
        );
    }

    /// Guards the scaffolded C5 arm: the C1 resolver rejects a
    /// `LinkBudgetRequest` carrying the crosslink direction (crosslinks
    /// are LinkSpec territory).
    #[test]
    fn resolve_link_ends_rejects_crosslink_direction() {
        let request = link_budget_request(LinkDirection::Crosslink, "sc-tx", "gs-rx");
        let err = resolve_link_ends(&request)
            .map(|_| ())
            .expect_err("the crosslink direction must be rejected");
        assert!(
            err.to_string()
                .contains("does not support the crosslink direction"),
            "message '{err}'"
        );
    }
}
