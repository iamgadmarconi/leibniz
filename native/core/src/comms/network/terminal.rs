//! Ground terminal: a ground station plus its RF chain.
//!
//! Frozen conventions: link direction uplink = ground to space, downlink =
//! space to ground; every link spec is unidirectional (duplex = two specs).
//! RF hardware spec shapes live in `mission/comms.rs` (single home).

use crate::{
    analysis::coverage::station::GroundStationSpec,
    mission::comms::{AntennaSpec, ReceiverSpec, TransmitterSpec, validate_rf_chain},
    runtime::{errors::LeibnizResult, validation::Validatable},
};

/// A ground station site composed with its RF hardware chains.
///
/// Composes the existing station geometry (id, lat/lon/alt, elevation
/// mask) with the ground RF chain (antennas, transmitters, receivers);
/// the C1 link budget reads Tx/Rx ends from here. An empty RF chain is
/// valid (geometry-only terminal).
#[derive(Debug, Clone, PartialEq)]
pub struct GroundTerminalSpec {
    station: GroundStationSpec,
    antennas: Vec<AntennaSpec>,
    transmitters: Vec<TransmitterSpec>,
    receivers: Vec<ReceiverSpec>,
}

impl GroundTerminalSpec {
    /// Terminal with an empty RF chain (geometry-only terminal is valid).
    pub fn new(station: GroundStationSpec) -> Self {
        Self {
            station,
            antennas: Vec::new(),
            transmitters: Vec::new(),
            receivers: Vec::new(),
        }
    }

    /// Replace the antenna list, re-validating the whole terminal.
    pub fn with_antennas(mut self, antennas: Vec<AntennaSpec>) -> LeibnizResult<Self> {
        self.antennas = antennas;
        self.validate()?;
        Ok(self)
    }

    /// Replace the transmitter list, re-validating the whole terminal.
    pub fn with_transmitters(mut self, transmitters: Vec<TransmitterSpec>) -> LeibnizResult<Self> {
        self.transmitters = transmitters;
        self.validate()?;
        Ok(self)
    }

    /// Replace the receiver list, re-validating the whole terminal.
    pub fn with_receivers(mut self, receivers: Vec<ReceiverSpec>) -> LeibnizResult<Self> {
        self.receivers = receivers;
        self.validate()?;
        Ok(self)
    }

    /// Validate station geometry, then the RF chain (elements, name
    /// uniqueness, antenna cross-references).
    pub fn validate(&self) -> LeibnizResult<()> {
        self.station.clone().validate().map(drop)?;
        validate_rf_chain(&self.antennas, &self.transmitters, &self.receivers)
    }

    /// Station geometry (id, lat/lon/alt, elevation mask, body).
    pub fn station(&self) -> &GroundStationSpec {
        &self.station
    }

    /// All ground antennas.
    pub fn antennas(&self) -> &[AntennaSpec] {
        &self.antennas
    }

    /// All ground transmitters.
    pub fn transmitters(&self) -> &[TransmitterSpec] {
        &self.transmitters
    }

    /// All ground receivers.
    pub fn receivers(&self) -> &[ReceiverSpec] {
        &self.receivers
    }

    /// Look up a ground antenna by name.
    pub fn antenna(&self, name: &str) -> Option<&AntennaSpec> {
        self.antennas.iter().find(|a| a.name() == name)
    }

    /// Look up a ground transmitter by name.
    pub fn transmitter(&self, name: &str) -> Option<&TransmitterSpec> {
        self.transmitters.iter().find(|t| t.name() == name)
    }

    /// Look up a ground receiver by name.
    pub fn receiver(&self, name: &str) -> Option<&ReceiverSpec> {
        self.receivers.iter().find(|r| r.name() == name)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        comms::link::pattern::GainPattern,
        mission::comms::{Polarization, ReceiverNoise},
    };

    fn station() -> GroundStationSpec {
        GroundStationSpec::new("DSS-14", 35.4260, -116.8899)
            .with_altitude(1.002)
            .with_min_elevation_deg(6.0)
    }

    fn dish() -> AntennaSpec {
        AntennaSpec::new(
            "dss14-70m",
            [0.0, 0.0, 20.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            GainPattern::Gaussian {
                peak_gain_dbi: 20.0,
                half_power_beamwidth_rad: 0.05,
            },
            Polarization::Rhcp,
        )
        .expect("ground antenna should build")
    }

    fn uplink_tx(name: &str, antenna: &str) -> TransmitterSpec {
        TransmitterSpec::new(name, 7.15e9, 2.0e4, 0.4, antenna)
            .expect("ground transmitter should build")
    }

    fn downlink_rx(name: &str, antenna: &str) -> ReceiverSpec {
        ReceiverSpec::new(
            name,
            antenna,
            ReceiverNoise::GOverT {
                g_over_t_db_k: 61.3,
            },
            0.2,
        )
        .expect("ground receiver should build")
    }

    #[test]
    fn terminal_composes_station_and_chain() {
        let terminal = GroundTerminalSpec::new(station())
            .with_antennas(vec![dish()])
            .expect("antennas should validate")
            .with_transmitters(vec![uplink_tx("x-up", "dss14-70m")])
            .expect("transmitters should validate")
            .with_receivers(vec![downlink_rx("x-down", "dss14-70m")])
            .expect("receivers should validate");
        assert_eq!(terminal.station().id, "DSS-14");
        assert!(terminal.antenna("dss14-70m").is_some());
        assert!(terminal.transmitter("x-up").is_some());
        assert!(terminal.receiver("x-down").is_some());
        assert!(terminal.antenna("missing").is_none());
    }

    #[test]
    fn terminal_rejects_bad_chain() {
        // Receiver referencing an absent antenna.
        assert!(
            GroundTerminalSpec::new(station())
                .with_antennas(vec![dish()])
                .expect("antennas should validate")
                .with_receivers(vec![downlink_rx("x-down", "absent")])
                .is_err()
        );

        // Duplicate antenna names.
        assert!(
            GroundTerminalSpec::new(station())
                .with_antennas(vec![dish(), dish()])
                .is_err()
        );
    }

    #[test]
    fn terminal_geometry_only_ok() {
        let terminal = GroundTerminalSpec::new(station());
        assert!(terminal.validate().is_ok());
    }
}
