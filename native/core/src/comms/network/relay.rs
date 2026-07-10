//! Bent-pipe relay path (C5, plan DOMAIN layer): an ordered chain of
//! unidirectional [`LinkSpec`] legs joined by named transparent
//! transponders on the intermediate spacecraft.
//!
//! FROZEN conventions restated: every leg is unidirectional (uplink =
//! ground to space, downlink = space to ground, crosslink = space to
//! space; duplex = two specs); end-to-end C/N0 composes per-leg C/N0 in
//! the LINEAR domain via the single-home
//! `comms::link::units::combined_cn0_dbhz`; `margin_db = achieved -
//! required`; time is TDB `et` seconds past J2000; all dB arithmetic via
//! the single-home helpers in `comms/link/units.rs`. Fully deterministic
//! (no RNG): bit-identical replay is a test invariant.

use crate::{
    comms::{
        input_budget::CommsInputBudget,
        network::link::{LinkHardwareEnd, LinkHardwareSpec, LinkSpec},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Relative tolerance of the junction carrier-translation consistency
/// rule: with `f_prev`/`f_next` the resolved transmit carriers of the
/// legs joined at a junction, the path is consistent iff
/// `|f_next - (f_prev + translation_frequency_hz)| <=
/// TRANSLATION_REL_TOL * |f_next|`.
const TRANSLATION_REL_TOL: f64 = 1e-9;

/// Trajectory-free definition of a bent-pipe relay path.
///
/// The definition owns only borrowed RF-hardware views and names, so config
/// lowering can validate every deterministic link, junction, transponder,
/// wiring, and carrier rule before executing a trajectory provider. The
/// executable [`RelayPath`] delegates to this same domain abstraction.
#[derive(Debug, Clone)]
pub struct RelayPathDefinition<'a> {
    legs: Vec<LinkHardwareSpec<'a>>,
    transponders: Vec<&'a str>,
}

impl<'a> RelayPathDefinition<'a> {
    /// Build and validate a trajectory-free relay definition.
    pub fn new(legs: Vec<LinkHardwareSpec<'a>>, transponders: Vec<&'a str>) -> LeibnizResult<Self> {
        CommsInputBudget.validate_relay_path_shape(legs.len(), transponders.len())?;
        let definition = Self { legs, transponders };
        definition.validate()?;
        Ok(definition)
    }

    /// Validate all deterministic relay-path rules.
    pub fn validate(&self) -> LeibnizResult<()> {
        CommsInputBudget.validate_relay_path_shape(self.legs.len(), self.transponders.len())?;
        if self.legs.len() < 2 {
            return Err(LeibnizError::validation(format!(
                "relay path must have at least 2 legs, got {}",
                self.legs.len()
            )));
        }

        if self.transponders.len() != self.legs.len() - 1 {
            return Err(LeibnizError::validation(format!(
                "relay path with {} legs must name exactly {} junction transponders (one per \
                 relay node), got {}",
                self.legs.len(),
                self.legs.len() - 1,
                self.transponders.len()
            )));
        }

        for (i, leg) in self.legs.iter().enumerate() {
            leg.validate().map_err(|error| {
                LeibnizError::validation(format!("relay path leg {i}: {error}"))
            })?;
        }

        let first = &self.legs[0];
        for (i, leg) in self.legs.iter().enumerate().skip(1) {
            if leg.bit_rate_bps.to_bits() != first.bit_rate_bps.to_bits() {
                return Err(LeibnizError::validation(format!(
                    "relay path leg {i} bit_rate_bps {} must bit-equal leg 0's {} (FROZEN v1: \
                     one end-to-end information rate; per-leg rate overrides are deferred)",
                    leg.bit_rate_bps, first.bit_rate_bps
                )));
            }
            if leg.required_ebn0_db.to_bits() != first.required_ebn0_db.to_bits() {
                return Err(LeibnizError::validation(format!(
                    "relay path leg {i} required_ebn0_db {} must bit-equal leg 0's {} (FROZEN \
                     v1: one end-to-end Eb/N0 requirement; per-leg requirement overrides are \
                     deferred)",
                    leg.required_ebn0_db, first.required_ebn0_db
                )));
            }
        }

        for (junction, (pair, transponder_name)) in
            self.legs.windows(2).zip(&self.transponders).enumerate()
        {
            let leg_in = &pair[0];
            let leg_out = &pair[1];

            let LinkHardwareEnd::Spacecraft(junction_comms) = leg_in.rx else {
                return Err(LeibnizError::validation(format!(
                    "relay path junction {junction}: leg {junction}'s receive end must be a \
                     spacecraft antenna (the relay node), got a ground terminal"
                )));
            };
            let LinkHardwareEnd::Spacecraft(out_comms) = leg_out.tx else {
                return Err(LeibnizError::validation(format!(
                    "relay path junction {junction}: leg {}'s transmit end must be a spacecraft \
                     antenna (the relay node), got a ground terminal",
                    junction + 1
                )));
            };
            if junction_comms != out_comms {
                return Err(LeibnizError::validation(format!(
                    "relay path junction {junction}: leg {junction}'s receive end and leg {}'s \
                     transmit end must carry equal CommsSubsystem values (the same relay node)",
                    junction + 1
                )));
            }

            let Some(transponder) = junction_comms.transponder(transponder_name) else {
                return Err(LeibnizError::validation(format!(
                    "relay path junction {junction}: transponder '{transponder_name}' not found \
                     in the junction spacecraft comms subsystem"
                )));
            };

            let (in_transmitter, _, _, in_rx_antenna) = leg_in.resolve()?;
            let (out_transmitter, out_tx_antenna, _, _) = leg_out.resolve()?;
            if transponder.receive_antenna() != in_rx_antenna.name() {
                return Err(LeibnizError::validation(format!(
                    "relay path junction {junction}: transponder '{transponder_name}' \
                     receive_antenna '{}' must equal leg {junction}'s resolved receive antenna \
                     '{}'",
                    transponder.receive_antenna(),
                    in_rx_antenna.name()
                )));
            }
            if transponder.transmit_antenna() != out_tx_antenna.name() {
                return Err(LeibnizError::validation(format!(
                    "relay path junction {junction}: transponder '{transponder_name}' \
                     transmit_antenna '{}' must equal leg {}'s resolved transmit antenna '{}'",
                    transponder.transmit_antenna(),
                    junction + 1,
                    out_tx_antenna.name()
                )));
            }

            let f_prev = in_transmitter.frequency_hz();
            let f_next = out_transmitter.frequency_hz();
            let expected = f_prev + transponder.translation_frequency_hz();
            if (f_next - expected).abs() > TRANSLATION_REL_TOL * f_next.abs() {
                return Err(LeibnizError::validation(format!(
                    "relay path junction {junction}: carrier translation is inconsistent: leg {} \
                     transmit frequency expected {expected} Hz (leg {junction} carrier {f_prev} \
                     Hz + transponder '{transponder_name}' translation {} Hz), got {f_next} Hz",
                    junction + 1,
                    transponder.translation_frequency_hz()
                )));
            }
        }

        Ok(())
    }

    /// Link definitions in signal order.
    pub fn legs(&self) -> &[LinkHardwareSpec<'a>] {
        &self.legs
    }

    /// Junction transponder names in signal order.
    pub fn transponders(&self) -> &[&'a str] {
        &self.transponders
    }
}

/// An ordered bent-pipe relay path: `legs[i]` feeds `legs[i + 1]` through
/// `transponders[i]`, a named [`TransponderSpec`] resolved on the shared
/// intermediate spacecraft end (so `transponders.len() == legs.len() - 1`).
///
/// [`TransponderSpec`]: crate::mission::comms::TransponderSpec
#[derive(Debug, Clone)]
pub struct RelayPath {
    legs: Vec<LinkSpec>,
    transponders: Vec<String>,
}

impl RelayPath {
    /// Build a validated relay path (legs in signal order, one named
    /// transponder per intermediate spacecraft).
    pub fn new(legs: Vec<LinkSpec>, transponders: Vec<String>) -> LeibnizResult<Self> {
        CommsInputBudget.validate_relay_path_shape(legs.len(), transponders.len())?;
        let path = Self { legs, transponders };
        path.validate()?;
        Ok(path)
    }

    /// Validate the path: every leg valid, ends chained consistently,
    /// every transponder name resolvable on its intermediate spacecraft
    /// with the leg antennas matching its receive/transmit sides.
    ///
    /// Rules, in check order:
    /// 1. at least 2 legs (a relay has at least one junction);
    /// 2. exactly one junction transponder per relay node
    ///    (`transponders.len() == legs.len() - 1`);
    /// 3. every leg passes [`LinkSpec::validate`] (which also excludes
    ///    ground-to-ground legs and enforces the FROZEN v1 `FreeSpaceOnly`
    ///    rule on crosslink legs);
    /// 4. at junction `i`, leg `i`'s receive end AND leg `i + 1`'s
    ///    transmit end are both
    ///    [`LinkEnd::SpacecraftAntenna`](crate::comms::network::LinkEnd::SpacecraftAntenna)
    ///    carrying
    ///    EQUAL `CommsSubsystem` values (derived `PartialEq` — the same
    ///    relay node; `Trajectory` identity carries no equality and is NOT
    ///    checkable, so callers must hand the same relay ephemeris to both
    ///    ends);
    /// 5. `transponders[i]` resolves via `CommsSubsystem::transponder` in
    ///    that junction subsystem;
    /// 6. wiring: the transponder's `receive_antenna` equals the antenna
    ///    name of leg `i`'s RESOLVED receiver and its `transmit_antenna`
    ///    equals the antenna name of leg `i + 1`'s RESOLVED transmitter
    ///    (via [`LinkSpec::resolve`]);
    /// 7. carrier translation consistency within [`TRANSLATION_REL_TOL`]
    ///    (relative to the outgoing carrier);
    /// 8. FROZEN v1 end-to-end properties: every leg's `bit_rate_bps` and
    ///    `required_ebn0_db` are bit-equal across the path (one end-to-end
    ///    information rate and requirement; per-leg overrides are
    ///    deferred).
    pub fn validate(&self) -> LeibnizResult<()> {
        CommsInputBudget.validate_relay_path_shape(self.legs.len(), self.transponders.len())?;
        let legs = self.legs.iter().map(LinkSpec::hardware).collect();
        let transponders = self.transponders.iter().map(String::as_str).collect();
        RelayPathDefinition::new(legs, transponders).map(drop)
    }
    /// The legs, in signal order (transmit origin first).
    pub fn legs(&self) -> &[LinkSpec] {
        &self.legs
    }

    /// The transponder names, one per intermediate spacecraft, in signal
    /// order (`transponders[i]` joins `legs[i]` to `legs[i + 1]`).
    pub fn transponders(&self) -> &[String] {
        &self.transponders
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::coverage::station::GroundStationSpec,
        comms::{
            link::pattern::GainPattern,
            network::{link::LinkEnd, terminal::GroundTerminalSpec},
        },
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::{
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
            rf::RfPropagationConfig,
        },
        mission::comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec,
            TransmitterSpec, TransponderSpec,
        },
    };

    // -----------------------------------------------------------------
    // Fixtures: ground terminal at (0, 0) plus a two-antenna relay
    // spacecraft whose transponder wires the uplink receive antenna to
    // the downlink transmit antenna with translation = f_down - f_up.
    // -----------------------------------------------------------------

    const F_UP_HZ: f64 = 7.15e9;
    const F_DOWN_HZ: f64 = 8.425e9;
    const TRANSLATION_HZ: f64 = F_DOWN_HZ - F_UP_HZ;
    const BIT_RATE_BPS: f64 = 2.0e6;
    const REQUIRED_EBN0_DB: f64 = 4.4;

    fn gaussian() -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi: 40.0,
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

    fn ground_terminal() -> GroundTerminalSpec {
        let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 5.0, "earth", 6378.137)
            .expect("test ground station should be valid");
        GroundTerminalSpec::new(station)
            .with_antennas(vec![antenna("dish")])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("gs-tx", F_UP_HZ, 100.0, 0.0, "dish")
                    .expect("ground transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "gs-rx",
                    "dish",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
                    0.0,
                )
                .expect("ground receiver should build"),
            ])
            .expect("receivers should validate")
    }

    fn xpond(translation_hz: f64) -> TransponderSpec {
        TransponderSpec::new("xpond", "up-ant", "down-ant", translation_hz, 100.0)
            .expect("transponder should build")
    }

    /// Relay node: receives the uplink on `up-ant` (`relay-rx`),
    /// retransmits the downlink on `down-ant` (`relay-tx` at `F_DOWN_HZ`),
    /// with the given junction transponders.
    fn relay_subsystem_with(transponders: Vec<TransponderSpec>) -> CommsSubsystem {
        CommsSubsystem::new()
            .with_antennas(vec![antenna("up-ant"), antenna("down-ant")])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("relay-tx", F_DOWN_HZ, 20.0, 1.5, "down-ant")
                    .expect("relay transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "relay-rx",
                    "up-ant",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                    0.5,
                )
                .expect("relay receiver should build"),
            ])
            .expect("receivers should validate")
            .with_transponders(transponders)
            .expect("transponders should validate")
    }

    fn relay_subsystem() -> CommsSubsystem {
        relay_subsystem_with(vec![xpond(TRANSLATION_HZ)])
    }

    /// Earth-centered J2000 trajectory pinned at [7378.137, 0, 0] km
    /// (the `comms/contacts.rs` fixture idiom).
    fn overhead_trajectory() -> Trajectory {
        let times: Vec<f64> = (0..=10).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for _ in &times {
            states.extend_from_slice(&[7378.137, 0.0, 0.0, 0.0, 0.0, 7.5]);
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

    fn spacecraft_end(comms: CommsSubsystem) -> LinkEnd {
        LinkEnd::SpacecraftAntenna {
            trajectory: overhead_trajectory(),
            comms,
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

    fn uplink(relay: CommsSubsystem) -> LinkSpec {
        spec(ground_end(), "gs-tx", spacecraft_end(relay), "relay-rx")
    }

    fn downlink(relay: CommsSubsystem) -> LinkSpec {
        spec(spacecraft_end(relay), "relay-tx", ground_end(), "gs-rx")
    }

    /// The happy-path bent pipe: ground to relay to ground.
    fn bent_pipe_legs() -> Vec<LinkSpec> {
        vec![uplink(relay_subsystem()), downlink(relay_subsystem())]
    }

    fn xpond_names() -> Vec<String> {
        vec!["xpond".to_string()]
    }

    fn hardware_legs<'a>(
        ground: &'a GroundTerminalSpec,
        relay: &'a CommsSubsystem,
    ) -> Vec<LinkHardwareSpec<'a>> {
        vec![
            LinkHardwareSpec {
                tx: LinkHardwareEnd::Ground(ground),
                transmitter: "gs-tx",
                rx: LinkHardwareEnd::Spacecraft(relay),
                receiver: "relay-rx",
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: REQUIRED_EBN0_DB,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                modem: None,
            },
            LinkHardwareSpec {
                tx: LinkHardwareEnd::Spacecraft(relay),
                transmitter: "relay-tx",
                rx: LinkHardwareEnd::Ground(ground),
                receiver: "gs-rx",
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: REQUIRED_EBN0_DB,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                modem: None,
            },
        ]
    }

    fn expect_path_rejection_all(legs: Vec<LinkSpec>, transponders: Vec<String>, needles: &[&str]) {
        let err = RelayPath::new(legs, transponders)
            .map(|_| ())
            .expect_err("expected a validation rejection");
        let msg = err.to_string();
        for needle in needles {
            assert!(
                msg.contains(needle),
                "message '{msg}' should contain '{needle}'"
            );
        }
    }

    fn expect_path_rejection(legs: Vec<LinkSpec>, transponders: Vec<String>, needle: &str) {
        expect_path_rejection_all(legs, transponders, &[needle]);
    }

    // -----------------------------------------------------------------
    // Tests: one per validation rule, by message substring
    // -----------------------------------------------------------------

    #[test]
    fn trajectory_free_definition_validates_without_runtime_state() {
        let ground = ground_terminal();
        let relay = relay_subsystem();

        RelayPathDefinition::new(hardware_legs(&ground, &relay), vec!["xpond"])
            .expect("hardware-only relay definition should validate");
    }

    #[test]
    fn trajectory_free_definition_and_executable_path_share_rejections() {
        let ground = ground_terminal();
        let relay = relay_subsystem();
        let mut hardware = hardware_legs(&ground, &relay);
        hardware[0].receiver = "missing-receiver";
        let definition_error = RelayPathDefinition::new(hardware, vec!["xpond"])
            .expect_err("hardware-only definition must reject a missing receiver")
            .to_string();

        let mut executable = bent_pipe_legs();
        executable[0].receiver = "missing-receiver".to_string();
        let path_error = RelayPath::new(executable, xpond_names())
            .expect_err("executable path must reject the same missing receiver")
            .to_string();

        assert_eq!(definition_error, path_error);
    }

    /// Happy path: the two-leg ground-to-relay-to-ground bent pipe builds
    /// and the getters echo the construction inputs in signal order.
    #[test]
    fn happy_path_two_leg_bent_pipe_with_getters() {
        let path =
            RelayPath::new(bent_pipe_legs(), xpond_names()).expect("bent-pipe path should build");
        assert_eq!(path.legs().len(), 2);
        assert_eq!(path.legs()[0].transmitter, "gs-tx");
        assert_eq!(path.legs()[1].transmitter, "relay-tx");
        assert_eq!(path.transponders(), ["xpond".to_string()]);
        // The stored path revalidates cleanly.
        path.validate().expect("path should revalidate");
    }

    /// Rule 1: a single leg is not a relay.
    #[test]
    fn rejects_single_leg() {
        expect_path_rejection(
            vec![uplink(relay_subsystem())],
            Vec::new(),
            "at least 2 legs",
        );
    }

    /// Rule 2: one junction transponder per relay node (both too few and
    /// too many).
    #[test]
    fn rejects_transponder_count_mismatch() {
        expect_path_rejection(bent_pipe_legs(), Vec::new(), "one per relay node");
        expect_path_rejection(
            bent_pipe_legs(),
            vec!["xpond".to_string(), "xpond".to_string()],
            "one per relay node",
        );
    }

    /// Rule 3: every leg validates on its own, with the message naming the
    /// offending leg index (here: an unknown transmitter on leg 0).
    #[test]
    fn rejects_invalid_leg_naming_its_index() {
        let mut bad = uplink(relay_subsystem());
        bad.transmitter = "nope".to_string();
        expect_path_rejection_all(
            vec![bad, downlink(relay_subsystem())],
            xpond_names(),
            &["relay path leg 0", "transmitter 'nope' not found"],
        );
    }

    /// Rule 3 also excludes ground-to-ground legs (the LinkSpec direction
    /// rejection bubbles with the leg index).
    #[test]
    fn rejects_ground_to_ground_leg() {
        let ground_to_ground = spec(ground_end(), "gs-tx", ground_end(), "gs-rx");
        expect_path_rejection_all(
            vec![uplink(relay_subsystem()), ground_to_ground],
            xpond_names(),
            &[
                "relay path leg 1",
                "link spec has a ground terminal at both",
            ],
        );
    }

    /// Rule 4: a ground junction (downlink then uplink: relay to GROUND to
    /// relay) is rejected — leg 0's receive end is not a spacecraft
    /// antenna.
    #[test]
    fn rejects_ground_junction() {
        expect_path_rejection(
            vec![downlink(relay_subsystem()), uplink(relay_subsystem())],
            xpond_names(),
            "leg 0's receive end must be a spacecraft antenna",
        );
    }

    /// Rule 4: the two junction ends must carry EQUAL CommsSubsystem
    /// values (the same relay node).
    #[test]
    fn rejects_differing_junction_subsystems() {
        // The downlink's relay carries a different transmit power.
        let other_relay = CommsSubsystem::new()
            .with_antennas(vec![antenna("up-ant"), antenna("down-ant")])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("relay-tx", F_DOWN_HZ, 10.0, 1.5, "down-ant")
                    .expect("relay transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "relay-rx",
                    "up-ant",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                    0.5,
                )
                .expect("relay receiver should build"),
            ])
            .expect("receivers should validate")
            .with_transponders(vec![xpond(TRANSLATION_HZ)])
            .expect("transponders should validate");
        expect_path_rejection(
            vec![uplink(relay_subsystem()), downlink(other_relay)],
            xpond_names(),
            "the same relay node",
        );
    }

    /// Rule 5: the named transponder must resolve in the junction
    /// subsystem.
    #[test]
    fn rejects_unknown_transponder_name() {
        expect_path_rejection(
            bent_pipe_legs(),
            vec!["nope".to_string()],
            "transponder 'nope' not found",
        );
    }

    /// Rule 6: the transponder's receive_antenna must equal the incoming
    /// leg's resolved receive antenna.
    #[test]
    fn rejects_receive_antenna_mismatch() {
        // Wired down-ant to down-ant: the subsystem itself is valid (both
        // antennas resolve) but leg 0's receiver sits on up-ant.
        let miswired = relay_subsystem_with(vec![
            TransponderSpec::new("xpond", "down-ant", "down-ant", TRANSLATION_HZ, 100.0)
                .expect("transponder should build"),
        ]);
        expect_path_rejection(
            vec![uplink(miswired.clone()), downlink(miswired)],
            xpond_names(),
            "receive_antenna 'down-ant' must equal leg 0's resolved receive antenna 'up-ant'",
        );
    }

    /// Rule 6: the transponder's transmit_antenna must equal the outgoing
    /// leg's resolved transmit antenna.
    #[test]
    fn rejects_transmit_antenna_mismatch() {
        let miswired = relay_subsystem_with(vec![
            TransponderSpec::new("xpond", "up-ant", "up-ant", TRANSLATION_HZ, 100.0)
                .expect("transponder should build"),
        ]);
        expect_path_rejection(
            vec![uplink(miswired.clone()), downlink(miswired)],
            xpond_names(),
            "transmit_antenna 'up-ant' must equal leg 1's resolved transmit antenna 'down-ant'",
        );
    }

    /// Rule 7: a carrier translation off by 100 Hz at X-band violates the
    /// relative tolerance (1e-9 of 8.425 GHz is ~8.4 Hz) and the message
    /// shows expected vs got Hz; off by 1 Hz (< rel 1e-9) is accepted.
    #[test]
    fn carrier_translation_tolerance() {
        // Off by 100 Hz: rejected, naming expected and got.
        let off_100 = relay_subsystem_with(vec![xpond(TRANSLATION_HZ + 100.0)]);
        let err = RelayPath::new(
            vec![uplink(off_100.clone()), downlink(off_100)],
            xpond_names(),
        )
        .map(|_| ())
        .expect_err("a 100 Hz translation error at X-band must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("carrier translation is inconsistent"),
            "message '{msg}'"
        );
        assert!(
            msg.contains("expected") && msg.contains("got"),
            "message '{msg}' should show expected vs got Hz"
        );

        // Off by 1 Hz: within TRANSLATION_REL_TOL * |f_next|, accepted.
        let off_1 = relay_subsystem_with(vec![xpond(TRANSLATION_HZ + 1.0)]);
        RelayPath::new(vec![uplink(off_1.clone()), downlink(off_1)], xpond_names())
            .expect("a sub-tolerance translation error must be accepted");
    }

    /// Rule 8: every leg's bit_rate_bps must be bit-equal across the path.
    #[test]
    fn rejects_unequal_bit_rate() {
        let mut slow_downlink = downlink(relay_subsystem());
        slow_downlink.bit_rate_bps = 2.0 * BIT_RATE_BPS;
        expect_path_rejection(
            vec![uplink(relay_subsystem()), slow_downlink],
            xpond_names(),
            "bit_rate_bps",
        );
    }

    /// Rule 8: every leg's required_ebn0_db must be bit-equal across the
    /// path.
    #[test]
    fn rejects_unequal_required_ebn0() {
        let mut harder_downlink = downlink(relay_subsystem());
        harder_downlink.required_ebn0_db = REQUIRED_EBN0_DB + 1.0;
        expect_path_rejection(
            vec![uplink(relay_subsystem()), harder_downlink],
            xpond_names(),
            "required_ebn0_db",
        );
    }
}
