//! Ground terminal: a ground station plus its RF chain.
//!
//! Frozen conventions: link direction uplink = ground to space, downlink =
//! space to ground; every link spec is unidirectional (duplex = two specs).
//! RF hardware spec shapes live in `mission/comms.rs` (single home).

use crate::{
    analysis::coverage::station::GroundStationSpec,
    mission::comms::{AntennaSpec, ReceiverSpec, TransmitterSpec, validate_rf_chain},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::Validatable,
    },
};

/// Maximum supported C8 scheduling `antenna_count` per ground terminal
/// (single home; [`GroundTerminalSpec`] and the scheduler's
/// `StationCapacity` both enforce it). The scheduler allocates one
/// occupancy list per antenna and scans all of them per opportunity, so
/// the user-controlled cardinality needs an explicit resource cap (the
/// `MAX_CONTACT_BATCH_SIZE` convention); 128 independently steerable
/// antennas is generous for any real ground site.
pub const MAX_ANTENNA_COUNT: usize = 128;

/// A ground station site composed with its RF hardware chains.
///
/// Composes the existing station geometry (id, lat/lon/alt, elevation
/// mask) with the ground RF chain (antennas, transmitters, receivers);
/// the C1 link budget reads Tx/Rx ends from here. An empty RF chain is
/// valid (geometry-only terminal).
///
/// C8 scheduling capacity: `antenna_count` is the number of
/// simultaneous independent contacts the site supports (default 1);
/// `setup_s` / `teardown_s` are the per-contact reconfiguration gaps
/// the scheduler blocks around every assigned contact (defaults 0.0).
/// NONE of the three affects the C1-C7 link chain (regression-locked:
/// link budgets, contact searches, and the data-flow simulation never
/// read them — only the C8 scheduler does).
#[derive(Debug, Clone, PartialEq)]
pub struct GroundTerminalSpec {
    station: GroundStationSpec,
    antennas: Vec<AntennaSpec>,
    transmitters: Vec<TransmitterSpec>,
    receivers: Vec<ReceiverSpec>,
    /// C8 scheduling capacity: the number of simultaneous independent
    /// contacts the site supports (independently steerable antennas).
    /// Never read by the C1-C7 link chain (regression-locked).
    antenna_count: usize,
    /// C8 scheduling capacity: the pre-contact reconfiguration gap the
    /// scheduler blocks BEFORE every assigned contact, seconds. Never
    /// read by the C1-C7 link chain (regression-locked).
    setup_s: f64,
    /// C8 scheduling capacity: the post-contact reconfiguration gap the
    /// scheduler blocks AFTER every assigned contact, seconds. Never
    /// read by the C1-C7 link chain (regression-locked).
    teardown_s: f64,
}

impl GroundTerminalSpec {
    /// Terminal with an empty RF chain (geometry-only terminal is valid).
    ///
    /// The C8 scheduling-capacity fields default to `antenna_count = 1`,
    /// `setup_s = 0.0`, `teardown_s = 0.0` (a single-antenna station with
    /// no setup/teardown gaps — the documented C8 defaults, preserving
    /// pre-C8 behavior).
    pub fn new(station: GroundStationSpec) -> Self {
        Self {
            station,
            antennas: Vec::new(),
            transmitters: Vec::new(),
            receivers: Vec::new(),
            antenna_count: 1,
            setup_s: 0.0,
            teardown_s: 0.0,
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

    /// Set the C8 simultaneous-contact capacity (number of independently
    /// steerable antennas), re-validating the whole terminal.
    pub fn with_antenna_count(mut self, antenna_count: usize) -> LeibnizResult<Self> {
        self.antenna_count = antenna_count;
        self.validate()?;
        Ok(self)
    }

    /// Set the C8 setup/teardown busy gaps (seconds), re-validating the
    /// whole terminal.
    pub fn with_setup_teardown_s(mut self, setup_s: f64, teardown_s: f64) -> LeibnizResult<Self> {
        self.setup_s = setup_s;
        self.teardown_s = teardown_s;
        self.validate()?;
        Ok(self)
    }

    /// Validate station geometry, then the RF chain (elements, name
    /// uniqueness, antenna cross-references), then the C8 scheduling
    /// capacity (`antenna_count` at least 1 and at most
    /// [`MAX_ANTENNA_COUNT`]; `setup_s` / `teardown_s` each finite and
    /// non-negative).
    pub fn validate(&self) -> LeibnizResult<()> {
        self.station.clone().validate().map(drop)?;
        validate_rf_chain(&self.antennas, &self.transmitters, &self.receivers)?;
        if self.antenna_count < 1 {
            return Err(LeibnizError::validation(format!(
                "ground terminal antenna_count must be at least 1, got {}",
                self.antenna_count
            )));
        }
        if self.antenna_count > MAX_ANTENNA_COUNT {
            return Err(LeibnizError::validation(format!(
                "ground terminal antenna_count must be at most {MAX_ANTENNA_COUNT}, got {}",
                self.antenna_count
            )));
        }
        for (name, value) in [("setup_s", self.setup_s), ("teardown_s", self.teardown_s)] {
            if !value.is_finite() || value < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "ground terminal {name} must be finite and >= 0, got {value}"
                )));
            }
        }
        Ok(())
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

    /// C8 simultaneous-contact capacity (number of independently
    /// steerable antennas); defaults to 1.
    pub fn antenna_count(&self) -> usize {
        self.antenna_count
    }

    /// C8 pre-contact setup gap, seconds; defaults to 0.0.
    pub fn setup_s(&self) -> f64 {
        self.setup_s
    }

    /// C8 post-contact teardown gap, seconds; defaults to 0.0.
    pub fn teardown_s(&self) -> f64 {
        self.teardown_s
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
        GroundStationSpec::new("DSS-14", 35.4260, -116.8899, 1.002, 6.0, "earth", 6378.137)
            .expect("test ground station should be valid")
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
        assert_eq!(terminal.station().id(), "DSS-14");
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

    /// C8 capacity defaults: `new()` gives `antenna_count = 1`,
    /// `setup_s = 0.0`, `teardown_s = 0.0` and validates — the C0
    /// geometry-only terminal is unchanged.
    #[test]
    fn capacity_defaults() {
        let terminal = GroundTerminalSpec::new(station());
        assert_eq!(terminal.antenna_count(), 1);
        assert_eq!(terminal.setup_s(), 0.0);
        assert_eq!(terminal.teardown_s(), 0.0);
        assert!(terminal.validate().is_ok());
    }

    /// C8 capacity builders echo through the getters and keep the
    /// terminal valid alongside a full RF chain.
    #[test]
    fn capacity_builders_roundtrip() {
        let terminal = GroundTerminalSpec::new(station())
            .with_antennas(vec![dish()])
            .expect("antennas should validate")
            .with_transmitters(vec![uplink_tx("x-up", "dss14-70m")])
            .expect("transmitters should validate")
            .with_receivers(vec![downlink_rx("x-down", "dss14-70m")])
            .expect("receivers should validate")
            .with_antenna_count(3)
            .expect("antenna_count should validate")
            .with_setup_teardown_s(120.0, 60.0)
            .expect("setup/teardown should validate");
        assert_eq!(terminal.antenna_count(), 3);
        assert_eq!(terminal.setup_s(), 120.0);
        assert_eq!(terminal.teardown_s(), 60.0);
        assert!(terminal.validate().is_ok());
        // The RF chain survives the capacity builders untouched.
        assert!(terminal.antenna("dss14-70m").is_some());
        assert!(terminal.transmitter("x-up").is_some());
        assert!(terminal.receiver("x-down").is_some());
    }

    /// Every C8 capacity-validation rule rejects with a message naming
    /// the offending field, value, and bound.
    #[test]
    fn capacity_rejections() {
        fn expect_contains(err: &str, needles: &[&str]) {
            for needle in needles {
                assert!(
                    err.contains(needle),
                    "error '{err}' should contain '{needle}'"
                );
            }
        }

        // antenna_count 0.
        let err = GroundTerminalSpec::new(station())
            .with_antenna_count(0)
            .expect_err("antenna_count 0 must be rejected")
            .to_string();
        expect_contains(&err, &["antenna_count", "at least 1", "got 0"]);

        // antenna_count above the resource cap (an unbounded
        // user-controlled cardinality would drive the scheduler's
        // per-antenna occupancy allocation and scans).
        let err = GroundTerminalSpec::new(station())
            .with_antenna_count(MAX_ANTENNA_COUNT + 1)
            .expect_err("antenna_count above the cap must be rejected")
            .to_string();
        expect_contains(
            &err,
            &["antenna_count", "at most", &MAX_ANTENNA_COUNT.to_string()],
        );
        // The cap itself is accepted (boundary).
        let terminal = GroundTerminalSpec::new(station())
            .with_antenna_count(MAX_ANTENNA_COUNT)
            .expect("antenna_count at the cap must validate");
        assert_eq!(terminal.antenna_count(), MAX_ANTENNA_COUNT);

        // setup_s / teardown_s: negative, NaN, and infinite each
        // rejected naming the field.
        for bad in [-1.0, f64::NAN, f64::INFINITY] {
            let err = GroundTerminalSpec::new(station())
                .with_setup_teardown_s(bad, 0.0)
                .expect_err("bad setup_s must be rejected")
                .to_string();
            expect_contains(&err, &["setup_s", "finite and >= 0"]);

            let err = GroundTerminalSpec::new(station())
                .with_setup_teardown_s(0.0, bad)
                .expect_err("bad teardown_s must be rejected")
                .to_string();
            expect_contains(&err, &["teardown_s", "finite and >= 0"]);
        }
    }
}
