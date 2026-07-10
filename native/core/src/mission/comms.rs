//! Single home for spacecraft RF hardware specs (frozen convention).
//!
//! Pure validated configuration data — no dynamics, no serde/PyO3.
//! Frozen conventions: antenna frame is `{position_b, boresight_b,
//! reference_b}` body-frame unit vectors (`reference_b` anchors
//! polarization); frequencies Hz, power W, losses dB (dB math single
//! home `comms/link/units.rs`); time is TDB `et` seconds.
//!
//! Style follows `mission::attitude`: private fields, `new(...) ->
//! LeibnizResult<Self>` constructors that call `validate()`, one getter
//! per field, consuming `with_*` builders that re-validate.

use crate::{
    comms::{input_budget::CommsInputBudget, link::pattern::GainPattern},
    math::numerics::math::{dot3, is_finite_vec3},
    mission::attitude::validate_name,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_non_negative_finite, require_positive_finite, require_unit_vec3},
    },
};

/// Maximum allowed |boresight_b . reference_b| for the antenna frame.
const ANTENNA_FRAME_ORTHOGONALITY_TOLERANCE: f64 = 1.0e-6;

/// Antenna polarization sense.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Polarization {
    /// Right-hand circular polarization.
    Rhcp,
    /// Left-hand circular polarization.
    Lhcp,
    /// Linear polarization (plane anchored by `reference_b`).
    Linear,
}

/// Body-mounted antenna: geometry (antenna frame), gain pattern,
/// polarization.
///
/// Frozen antenna-frame convention: `boresight_b` is the pattern axis and
/// `reference_b` anchors the polarization plane; both are body-frame unit
/// vectors and must be mutually orthogonal. `position_b` is the antenna
/// phase-center position in the body frame, in meters (finite, no
/// unit-vector requirement).
#[derive(Debug, Clone, PartialEq)]
pub struct AntennaSpec {
    name: String,
    position_b: [f64; 3],
    boresight_b: [f64; 3],
    reference_b: [f64; 3],
    pattern: GainPattern,
    polarization: Polarization,
}

impl AntennaSpec {
    /// Build a validated antenna spec.
    pub fn new(
        name: impl Into<String>,
        position_b: [f64; 3],
        boresight_b: [f64; 3],
        reference_b: [f64; 3],
        pattern: GainPattern,
        polarization: Polarization,
    ) -> LeibnizResult<Self> {
        let boresight_b = require_unit_vec3(boresight_b, "antenna boresight_b")?;
        let reference_b = require_unit_vec3(reference_b, "antenna reference_b")?;
        let spec = Self {
            name: name.into(),
            position_b,
            boresight_b,
            reference_b,
            pattern,
            polarization,
        };
        spec.validate_with_axes(boresight_b, reference_b)?;
        Ok(spec)
    }

    /// Validate name, antenna-frame geometry, and gain pattern.
    pub fn validate(&self) -> LeibnizResult<()> {
        let boresight_b = require_unit_vec3(self.boresight_b, "antenna boresight_b")?;
        let reference_b = require_unit_vec3(self.reference_b, "antenna reference_b")?;
        self.validate_with_axes(boresight_b, reference_b)
    }

    fn validate_with_axes(
        &self,
        boresight_b: [f64; 3],
        reference_b: [f64; 3],
    ) -> LeibnizResult<()> {
        validate_name(&self.name, "antenna")?;
        if !is_finite_vec3(self.position_b) {
            return Err(LeibnizError::validation(
                "antenna position_b components must be finite",
            ));
        }
        if dot3(boresight_b, reference_b).abs() > ANTENNA_FRAME_ORTHOGONALITY_TOLERANCE {
            return Err(LeibnizError::validation(
                "antenna reference_b must be orthogonal to boresight_b",
            ));
        }
        self.pattern.validate()?;
        Ok(())
    }

    /// Antenna name (unique within a subsystem/terminal).
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Phase-center position in the body frame, meters.
    pub fn position_b(&self) -> [f64; 3] {
        self.position_b
    }

    /// Pattern axis, body-frame unit vector.
    pub fn boresight_b(&self) -> [f64; 3] {
        self.boresight_b
    }

    /// Polarization-plane anchor, body-frame unit vector orthogonal to
    /// the boresight.
    pub fn reference_b(&self) -> [f64; 3] {
        self.reference_b
    }

    /// Antenna gain pattern.
    pub fn pattern(&self) -> &GainPattern {
        &self.pattern
    }

    /// Polarization sense.
    pub fn polarization(&self) -> Polarization {
        self.polarization
    }
}

/// RF transmitter chain feeding a named antenna.
#[derive(Debug, Clone, PartialEq)]
pub struct TransmitterSpec {
    name: String,
    frequency_hz: f64,
    rf_power_w: f64,
    line_loss_db: f64,
    antenna: String,
}

impl TransmitterSpec {
    /// Build a validated transmitter spec.
    pub fn new(
        name: impl Into<String>,
        frequency_hz: f64,
        rf_power_w: f64,
        line_loss_db: f64,
        antenna: impl Into<String>,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            name: name.into(),
            frequency_hz,
            rf_power_w,
            line_loss_db,
            antenna: antenna.into(),
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate name, antenna reference, and RF parameters.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "transmitter")?;
        validate_name(&self.antenna, "transmitter antenna reference")?;
        require_positive_finite(self.frequency_hz, "transmitter frequency_hz")?;
        require_positive_finite(self.rf_power_w, "transmitter rf_power_w")?;
        require_non_negative_finite(self.line_loss_db, "transmitter line_loss_db")?;
        Ok(())
    }

    /// Transmitter name (unique within a subsystem/terminal).
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Carrier frequency, Hz.
    pub fn frequency_hz(&self) -> f64 {
        self.frequency_hz
    }

    /// RF output power at the amplifier, W.
    pub fn rf_power_w(&self) -> f64 {
        self.rf_power_w
    }

    /// Line loss between amplifier and antenna, dB (non-negative).
    pub fn line_loss_db(&self) -> f64 {
        self.line_loss_db
    }

    /// Name of the antenna this transmitter feeds.
    pub fn antenna(&self) -> &str {
        &self.antenna
    }
}

/// Receiver noise characterization: either an explicit system noise
/// temperature (K) or a composite G/T figure (dB/K).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ReceiverNoise {
    /// Explicit system noise temperature, kelvin (finite, > 0).
    SystemNoiseTemperature {
        /// System noise temperature, K.
        temp_k: f64,
    },
    /// Composite receive figure of merit G/T, dB/K (finite, any sign).
    GOverT {
        /// Figure of merit, dB/K.
        g_over_t_db_k: f64,
    },
}

impl ReceiverNoise {
    /// Validate the noise characterization parameters.
    pub fn validate(&self) -> LeibnizResult<()> {
        match *self {
            Self::SystemNoiseTemperature { temp_k } => {
                require_positive_finite(temp_k, "receiver noise temp_k")
            }
            Self::GOverT { g_over_t_db_k } => {
                if !g_over_t_db_k.is_finite() {
                    return Err(LeibnizError::validation(
                        "receiver noise g_over_t_db_k must be finite",
                    ));
                }
                Ok(())
            }
        }
    }
}

/// RF receiver chain fed by a named antenna.
#[derive(Debug, Clone, PartialEq)]
pub struct ReceiverSpec {
    name: String,
    antenna: String,
    noise: ReceiverNoise,
    line_loss_db: f64,
}

impl ReceiverSpec {
    /// Build a validated receiver spec.
    pub fn new(
        name: impl Into<String>,
        antenna: impl Into<String>,
        noise: ReceiverNoise,
        line_loss_db: f64,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            name: name.into(),
            antenna: antenna.into(),
            noise,
            line_loss_db,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate name, antenna reference, noise model, and line loss.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "receiver")?;
        validate_name(&self.antenna, "receiver antenna reference")?;
        self.noise.validate()?;
        require_non_negative_finite(self.line_loss_db, "receiver line_loss_db")?;
        Ok(())
    }

    /// Receiver name (unique within a subsystem/terminal).
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Name of the antenna feeding this receiver.
    pub fn antenna(&self) -> &str {
        &self.antenna
    }

    /// Noise characterization (temperature or G/T).
    pub fn noise(&self) -> ReceiverNoise {
        self.noise
    }

    /// Line loss between antenna and receiver, dB (non-negative).
    pub fn line_loss_db(&self) -> f64 {
        self.line_loss_db
    }
}

/// Transparent (bent-pipe) transponder: receives on one named antenna,
/// translates the carrier, amplifies, and retransmits on another named
/// antenna — no demodulation (C5 relay convention: end-to-end C/N0
/// composes per-leg C/N0 in the linear domain via the single-home
/// `comms::link::units::combined_cn0_dbhz`).
///
/// `receive_antenna` and `transmit_antenna` are name-references into the
/// owning subsystem's antenna list; `transmit_antenna` MAY equal
/// `receive_antenna` (a single-dish transponder is allowed).
///
/// `translation_frequency_hz` is the SIGNED local-oscillator shift:
/// output carrier = input carrier + `translation_frequency_hz` (negative
/// = downconvert; zero allowed). `gain_db` is the fixed transparent RF
/// gain, dB (finite, any sign; dB math single home
/// `comms/link/units.rs`). v1 stores `gain_db` as the model identity —
/// it does NOT enter the C5 budget chain, because per-leg budgets stay
/// independent and the reciprocal per-leg C/N0 combination
/// (`combined_cn0_dbhz`) IS the transparent-with-fixed-gain model.
#[derive(Debug, Clone, PartialEq)]
pub struct TransponderSpec {
    name: String,
    receive_antenna: String,
    transmit_antenna: String,
    translation_frequency_hz: f64,
    gain_db: f64,
}

impl TransponderSpec {
    /// Build a validated transponder spec.
    pub fn new(
        name: impl Into<String>,
        receive_antenna: impl Into<String>,
        transmit_antenna: impl Into<String>,
        translation_frequency_hz: f64,
        gain_db: f64,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            name: name.into(),
            receive_antenna: receive_antenna.into(),
            transmit_antenna: transmit_antenna.into(),
            translation_frequency_hz,
            gain_db,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate name, antenna references, and RF parameters.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "transponder")?;
        validate_name(
            &self.receive_antenna,
            "transponder receive_antenna reference",
        )?;
        validate_name(
            &self.transmit_antenna,
            "transponder transmit_antenna reference",
        )?;
        if !self.translation_frequency_hz.is_finite() {
            return Err(LeibnizError::validation(format!(
                "transponder translation_frequency_hz must be finite, got {}",
                self.translation_frequency_hz
            )));
        }
        if !self.gain_db.is_finite() {
            return Err(LeibnizError::validation(format!(
                "transponder gain_db must be finite, got {}",
                self.gain_db
            )));
        }
        Ok(())
    }

    /// Transponder name (unique within a subsystem).
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Name of the antenna this transponder receives on.
    pub fn receive_antenna(&self) -> &str {
        &self.receive_antenna
    }

    /// Name of the antenna this transponder retransmits on.
    pub fn transmit_antenna(&self) -> &str {
        &self.transmit_antenna
    }

    /// Output-minus-input carrier translation, Hz (signed).
    pub fn translation_frequency_hz(&self) -> f64 {
        self.translation_frequency_hz
    }

    /// Transponder RF gain, dB.
    pub fn gain_db(&self) -> f64 {
        self.gain_db
    }
}

/// Onboard data recorder (C6): capacity and initial fill in bits.
///
/// Bits are carried as `f64` — exact for integer counts up to 2^53; the
/// C6 telemetry and conservation contract is `f64` throughout, so no
/// integer bit type appears anywhere in the data-flow layer.
///
/// Documented v1 deferral: the recorder is NOT attached to
/// [`CommsSubsystem`] — it rides the simulation request directly.
/// Attaching it to the spacecraft aggregate is future work; do not add a
/// `with_recorder` builder in v1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RecorderSpec {
    capacity_bits: f64,
    initial_fill_bits: f64,
}

impl RecorderSpec {
    /// Build a validated recorder spec.
    pub fn new(capacity_bits: f64, initial_fill_bits: f64) -> LeibnizResult<Self> {
        let spec = Self {
            capacity_bits,
            initial_fill_bits,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the capacity and initial-fill bounds.
    ///
    /// `capacity_bits` must be finite and strictly positive;
    /// `initial_fill_bits` must be finite, at least `0.0`, and at most
    /// `capacity_bits` (equality allowed: a full recorder is valid).
    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.capacity_bits.is_finite() || self.capacity_bits <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "recorder capacity_bits must be finite and > 0, got {}",
                self.capacity_bits
            )));
        }
        if !self.initial_fill_bits.is_finite() || self.initial_fill_bits < 0.0 {
            return Err(LeibnizError::validation(format!(
                "recorder initial_fill_bits must be finite and >= 0, got {}",
                self.initial_fill_bits
            )));
        }
        if self.initial_fill_bits > self.capacity_bits {
            return Err(LeibnizError::validation(format!(
                "recorder initial_fill_bits must be <= capacity_bits ({}), got {}",
                self.capacity_bits, self.initial_fill_bits
            )));
        }
        Ok(())
    }

    /// Recorder capacity, bits.
    pub fn capacity_bits(&self) -> f64 {
        self.capacity_bits
    }

    /// Initial recorder fill, bits.
    pub fn initial_fill_bits(&self) -> f64 {
        self.initial_fill_bits
    }
}

/// Cross-validate an RF chain: every element valid, names unique within
/// each list, and every transmitter/receiver antenna reference resolvable.
///
/// Shared between [`CommsSubsystem`] and the ground-terminal composition
/// in `comms/network/terminal.rs` (single home for the rules).
pub(crate) fn validate_rf_chain(
    antennas: &[AntennaSpec],
    transmitters: &[TransmitterSpec],
    receivers: &[ReceiverSpec],
) -> LeibnizResult<()> {
    validate_rf_chain_budget(antennas, transmitters, receivers, &[])?;
    for antenna in antennas {
        antenna.validate()?;
    }
    for transmitter in transmitters {
        transmitter.validate()?;
    }
    for receiver in receivers {
        receiver.validate()?;
    }
    validate_unique_names(antennas.iter().map(AntennaSpec::name), "antenna")?;
    validate_unique_names(
        transmitters.iter().map(TransmitterSpec::name),
        "transmitter",
    )?;
    validate_unique_names(receivers.iter().map(ReceiverSpec::name), "receiver")?;
    for transmitter in transmitters {
        validate_antenna_reference(
            antennas,
            transmitter.antenna(),
            "transmitter",
            transmitter.name(),
        )?;
    }
    for receiver in receivers {
        validate_antenna_reference(antennas, receiver.antenna(), "receiver", receiver.name())?;
    }
    Ok(())
}

fn validate_rf_chain_budget(
    antennas: &[AntennaSpec],
    transmitters: &[TransmitterSpec],
    receivers: &[ReceiverSpec],
    transponders: &[TransponderSpec],
) -> LeibnizResult<()> {
    CommsInputBudget.validate_rf_chain_shape(
        antennas.len(),
        transmitters.len(),
        receivers.len(),
        transponders.len(),
        antennas
            .iter()
            .map(|antenna| antenna.pattern().retained_point_count()),
    )
}

/// Cross-validate the transponder list against a subsystem's antennas:
/// every transponder valid, names unique, and BOTH antenna references of
/// every transponder resolvable.
///
/// Deliberately separate from [`validate_rf_chain`]: that helper is shared
/// with `GroundTerminalSpec` (ground terminals have no transponders), so
/// this one is called only from [`CommsSubsystem::validate`].
fn validate_transponders(
    antennas: &[AntennaSpec],
    transponders: &[TransponderSpec],
) -> LeibnizResult<()> {
    for transponder in transponders {
        transponder.validate()?;
    }
    validate_unique_names(
        transponders.iter().map(TransponderSpec::name),
        "transponder",
    )?;
    for transponder in transponders {
        validate_antenna_reference(
            antennas,
            transponder.receive_antenna(),
            "transponder",
            transponder.name(),
        )?;
        validate_antenna_reference(
            antennas,
            transponder.transmit_antenna(),
            "transponder",
            transponder.name(),
        )?;
    }
    Ok(())
}

fn validate_unique_names<'a>(
    names: impl Iterator<Item = &'a str>,
    what: &str,
) -> LeibnizResult<()> {
    let mut seen: Vec<&str> = Vec::new();
    for name in names {
        if seen.contains(&name) {
            return Err(LeibnizError::validation(format!(
                "duplicate {what} name '{name}'"
            )));
        }
        seen.push(name);
    }
    Ok(())
}

fn validate_antenna_reference(
    antennas: &[AntennaSpec],
    antenna_name: &str,
    what: &str,
    element_name: &str,
) -> LeibnizResult<()> {
    if !antennas.iter().any(|a| a.name() == antenna_name) {
        return Err(LeibnizError::validation(format!(
            "{what} '{element_name}' references unknown antenna '{antenna_name}'"
        )));
    }
    Ok(())
}

/// Spacecraft communications subsystem: antennas plus transmit/receive
/// chains and transparent (bent-pipe) transponders that reference the
/// antennas by name.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CommsSubsystem {
    antennas: Vec<AntennaSpec>,
    transmitters: Vec<TransmitterSpec>,
    receivers: Vec<ReceiverSpec>,
    transponders: Vec<TransponderSpec>,
}

impl CommsSubsystem {
    /// Empty subsystem (valid; populate via the `with_*` builders).
    pub fn new() -> Self {
        Self::default()
    }

    /// Replace the antenna list, re-validating the whole chain.
    pub fn with_antennas(mut self, antennas: Vec<AntennaSpec>) -> LeibnizResult<Self> {
        self.antennas = antennas;
        self.validate()?;
        Ok(self)
    }

    /// Replace the transmitter list, re-validating the whole chain.
    pub fn with_transmitters(mut self, transmitters: Vec<TransmitterSpec>) -> LeibnizResult<Self> {
        self.transmitters = transmitters;
        self.validate()?;
        Ok(self)
    }

    /// Replace the receiver list, re-validating the whole chain.
    pub fn with_receivers(mut self, receivers: Vec<ReceiverSpec>) -> LeibnizResult<Self> {
        self.receivers = receivers;
        self.validate()?;
        Ok(self)
    }

    /// Replace the transponder list, re-validating the whole chain.
    pub fn with_transponders(mut self, transponders: Vec<TransponderSpec>) -> LeibnizResult<Self> {
        self.transponders = transponders;
        self.validate()?;
        Ok(self)
    }

    /// Validate the full RF chain (elements, name uniqueness, antenna
    /// cross-references) plus the transponder list (element validity,
    /// name uniqueness, and resolution of both antenna references).
    /// Called by `Spacecraft::validate`.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_rf_chain_budget(
            &self.antennas,
            &self.transmitters,
            &self.receivers,
            &self.transponders,
        )?;
        validate_rf_chain(&self.antennas, &self.transmitters, &self.receivers)?;
        validate_transponders(&self.antennas, &self.transponders)
    }

    /// All antennas.
    pub fn antennas(&self) -> &[AntennaSpec] {
        &self.antennas
    }

    /// All transmitters.
    pub fn transmitters(&self) -> &[TransmitterSpec] {
        &self.transmitters
    }

    /// All receivers.
    pub fn receivers(&self) -> &[ReceiverSpec] {
        &self.receivers
    }

    /// All transponders.
    pub fn transponders(&self) -> &[TransponderSpec] {
        &self.transponders
    }

    /// Look up an antenna by name.
    pub fn antenna(&self, name: &str) -> Option<&AntennaSpec> {
        self.antennas.iter().find(|a| a.name() == name)
    }

    /// Look up a transmitter by name.
    pub fn transmitter(&self, name: &str) -> Option<&TransmitterSpec> {
        self.transmitters.iter().find(|t| t.name() == name)
    }

    /// Look up a receiver by name.
    pub fn receiver(&self, name: &str) -> Option<&ReceiverSpec> {
        self.receivers.iter().find(|r| r.name() == name)
    }

    /// Look up a transponder by name.
    pub fn transponder(&self, name: &str) -> Option<&TransponderSpec> {
        self.transponders.iter().find(|t| t.name() == name)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::spacecraft::{PhysicalProperties, Spacecraft};

    fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad,
        }
    }

    fn hga() -> AntennaSpec {
        AntennaSpec::new(
            "hga",
            [0.1, 0.0, 1.2],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            gaussian(42.0, 0.02),
            Polarization::Rhcp,
        )
        .expect("hga antenna should build")
    }

    fn tx(name: &str, antenna: &str) -> TransmitterSpec {
        TransmitterSpec::new(name, 8.4e9, 25.0, 1.5, antenna).expect("transmitter should build")
    }

    fn rx(name: &str, antenna: &str) -> ReceiverSpec {
        ReceiverSpec::new(
            name,
            antenna,
            ReceiverNoise::SystemNoiseTemperature { temp_k: 150.0 },
            0.5,
        )
        .expect("receiver should build")
    }

    #[test]
    fn antenna_happy_path() {
        let antenna = hga();
        assert_eq!(antenna.name(), "hga");
        assert_eq!(antenna.position_b(), [0.1, 0.0, 1.2]);
        assert_eq!(antenna.boresight_b(), [0.0, 0.0, 1.0]);
        assert_eq!(antenna.reference_b(), [1.0, 0.0, 0.0]);
        assert_eq!(antenna.pattern(), &gaussian(42.0, 0.02));
        assert_eq!(antenna.polarization(), Polarization::Rhcp);
    }

    #[test]
    fn antenna_stores_canonical_unit_axes() {
        let boresight_input = [1.0 + 5.0e-10, 0.0, 0.0];
        let reference_input = [0.0, 1.0 - 5.0e-10, 0.0];
        let antenna = AntennaSpec::new(
            "canonical",
            [0.0, 0.0, 0.0],
            boresight_input,
            reference_input,
            gaussian(20.0, 0.05),
            Polarization::Linear,
        )
        .expect("near-unit orthogonal axes should canonicalize");

        assert_eq!(antenna.boresight_b(), [1.0, 0.0, 0.0]);
        assert_eq!(antenna.reference_b(), [0.0, 1.0, 0.0]);
        assert_ne!(antenna.boresight_b(), boresight_input);
        assert_ne!(antenna.reference_b(), reference_input);
    }

    #[test]
    fn antenna_rejections() {
        let pattern = gaussian(20.0, 0.05);
        // Empty name.
        assert!(
            AntennaSpec::new(
                "",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                pattern.clone(),
                Polarization::Rhcp,
            )
            .is_err()
        );
        // NaN position component.
        assert!(
            AntennaSpec::new(
                "a",
                [f64::NAN, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                pattern.clone(),
                Polarization::Rhcp,
            )
            .is_err()
        );
        // Non-unit boresight.
        assert!(
            AntennaSpec::new(
                "a",
                [0.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
                pattern.clone(),
                Polarization::Rhcp,
            )
            .is_err()
        );
        // Reference equal to boresight: orthogonality violation (dot = 1).
        assert!(
            AntennaSpec::new(
                "a",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                pattern.clone(),
                Polarization::Rhcp,
            )
            .is_err()
        );
        // Unit reference orthogonal to the boresight passes (10 deg in the
        // x-y plane against a z boresight).
        let ten_deg = 10.0_f64.to_radians();
        assert!(
            AntennaSpec::new(
                "a",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [ten_deg.cos(), ten_deg.sin(), 0.0],
                pattern.clone(),
                Polarization::Linear,
            )
            .is_ok()
        );
        // Non-unit reference fails the unit-vector check.
        assert!(
            AntennaSpec::new(
                "a",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 0.999],
                pattern,
                Polarization::Rhcp,
            )
            .is_err()
        );
    }

    #[test]
    fn transmitter_and_receiver_validation() {
        // Zero frequency.
        assert!(TransmitterSpec::new("tx", 0.0, 10.0, 1.0, "hga").is_err());
        // Negative power.
        assert!(TransmitterSpec::new("tx", 8.4e9, -1.0, 1.0, "hga").is_err());
        // Negative line loss.
        assert!(TransmitterSpec::new("tx", 8.4e9, 10.0, -0.1, "hga").is_err());
        // Empty antenna reference.
        assert!(TransmitterSpec::new("tx", 8.4e9, 10.0, 1.0, "").is_err());
        // Receiver noise: zero temperature rejected, positive accepted.
        assert!(
            ReceiverSpec::new(
                "rx",
                "hga",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 0.0 },
                0.5,
            )
            .is_err()
        );
        assert!(
            ReceiverSpec::new(
                "rx",
                "hga",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 150.0 },
                0.5,
            )
            .is_ok()
        );
        // G/T: finite value of any sign accepted, NaN rejected.
        assert!(
            ReceiverSpec::new(
                "rx",
                "hga",
                ReceiverNoise::GOverT {
                    g_over_t_db_k: 34.5
                },
                0.5,
            )
            .is_ok()
        );
        assert!(
            ReceiverSpec::new(
                "rx",
                "hga",
                ReceiverNoise::GOverT {
                    g_over_t_db_k: f64::NAN,
                },
                0.5,
            )
            .is_err()
        );
    }

    #[test]
    fn subsystem_cross_validation() {
        let subsystem = CommsSubsystem::new()
            .with_antennas(vec![hga()])
            .expect("antennas should validate")
            .with_transmitters(vec![tx("tx-x", "hga")])
            .expect("transmitters should validate")
            .with_receivers(vec![rx("rx-x", "hga")])
            .expect("receivers should validate");
        assert!(subsystem.antenna("hga").is_some());
        assert!(subsystem.transmitter("tx-x").is_some());
        assert!(subsystem.receiver("rx-x").is_some());
        assert!(subsystem.antenna("missing").is_none());

        // Transmitter referencing a missing antenna.
        assert!(
            CommsSubsystem::new()
                .with_antennas(vec![hga()])
                .expect("antennas should validate")
                .with_transmitters(vec![tx("tx-x", "missing")])
                .is_err()
        );

        // Duplicate antenna names.
        assert!(
            CommsSubsystem::new()
                .with_antennas(vec![hga(), hga()])
                .is_err()
        );

        // Duplicate transmitter names.
        assert!(
            CommsSubsystem::new()
                .with_antennas(vec![hga()])
                .expect("antennas should validate")
                .with_transmitters(vec![tx("tx-x", "hga"), tx("tx-x", "hga")])
                .is_err()
        );

        // Empty subsystem validates Ok.
        assert!(CommsSubsystem::new().validate().is_ok());
    }

    fn lga() -> AntennaSpec {
        AntennaSpec::new(
            "lga",
            [0.0, 0.0, -0.4],
            [0.0, 0.0, -1.0],
            [1.0, 0.0, 0.0],
            GainPattern::Isotropic,
            Polarization::Lhcp,
        )
        .expect("lga antenna should build")
    }

    fn xpond(name: &str, receive_antenna: &str, transmit_antenna: &str) -> TransponderSpec {
        TransponderSpec::new(name, receive_antenna, transmit_antenna, -2.3e9, 100.0)
            .expect("transponder should build")
    }

    fn assert_rejects_containing(result: LeibnizResult<TransponderSpec>, needle: &str) {
        let err = result.expect_err("expected validation rejection");
        let msg = err.to_string();
        assert!(
            msg.contains(needle),
            "error '{msg}' should contain '{needle}'"
        );
    }

    #[test]
    fn transponder_happy_path() {
        let transponder = TransponderSpec::new("xpndr-ka", "hga", "lga", -2.3e9, 105.5)
            .expect("transponder should build");
        assert_eq!(transponder.name(), "xpndr-ka");
        assert_eq!(transponder.receive_antenna(), "hga");
        assert_eq!(transponder.transmit_antenna(), "lga");
        assert_eq!(transponder.translation_frequency_hz(), -2.3e9);
        assert_eq!(transponder.gain_db(), 105.5);
    }

    #[test]
    fn transponder_rejections_name_the_field() {
        // Empty name.
        assert_rejects_containing(
            TransponderSpec::new("", "hga", "lga", 0.0, 100.0),
            "transponder name",
        );
        // Empty receive antenna reference.
        assert_rejects_containing(
            TransponderSpec::new("x", "", "lga", 0.0, 100.0),
            "transponder receive_antenna",
        );
        // Empty transmit antenna reference.
        assert_rejects_containing(
            TransponderSpec::new("x", "hga", "", 0.0, 100.0),
            "transponder transmit_antenna",
        );
        // NaN and infinite translation frequency.
        assert_rejects_containing(
            TransponderSpec::new("x", "hga", "lga", f64::NAN, 100.0),
            "translation_frequency_hz",
        );
        assert_rejects_containing(
            TransponderSpec::new("x", "hga", "lga", f64::INFINITY, 100.0),
            "translation_frequency_hz",
        );
        // NaN gain.
        assert_rejects_containing(
            TransponderSpec::new("x", "hga", "lga", 0.0, f64::NAN),
            "gain_db",
        );
    }

    #[test]
    fn transponder_accepts_signed_translation_and_single_dish() {
        // Negative translation (downconvert) accepted.
        assert!(TransponderSpec::new("x", "hga", "lga", -1.5e9, 90.0).is_ok());
        // Zero translation accepted.
        assert!(TransponderSpec::new("x", "hga", "lga", 0.0, 90.0).is_ok());
        // Same receive and transmit antenna (single-dish) accepted.
        let single_dish =
            TransponderSpec::new("x", "hga", "hga", 2.0e9, 90.0).expect("single-dish transponder");
        assert_eq!(
            single_dish.receive_antenna(),
            single_dish.transmit_antenna()
        );
    }

    #[test]
    fn subsystem_transponder_cross_validation() {
        // Happy path: transponder references resolve, lookup works.
        let subsystem = CommsSubsystem::new()
            .with_antennas(vec![hga(), lga()])
            .expect("antennas should validate")
            .with_transponders(vec![xpond("xpndr", "hga", "lga")])
            .expect("transponders should validate");
        assert_eq!(subsystem.transponders().len(), 1);
        assert!(subsystem.transponder("xpndr").is_some());
        assert!(subsystem.transponder("missing").is_none());

        // Duplicate transponder names rejected, naming 'transponder'.
        let err = CommsSubsystem::new()
            .with_antennas(vec![hga()])
            .expect("antennas should validate")
            .with_transponders(vec![xpond("x", "hga", "hga"), xpond("x", "hga", "hga")])
            .expect_err("duplicate transponder names should be rejected")
            .to_string();
        assert!(
            err.contains("duplicate transponder name 'x'"),
            "error '{err}' should name the duplicate transponder"
        );

        // Unknown receive antenna rejected, naming transponder and antenna.
        let err = CommsSubsystem::new()
            .with_antennas(vec![hga()])
            .expect("antennas should validate")
            .with_transponders(vec![xpond("x", "missing-rx", "hga")])
            .expect_err("unknown receive antenna should be rejected")
            .to_string();
        assert!(
            err.contains("transponder 'x'") && err.contains("missing-rx"),
            "error '{err}' should name the transponder and the missing antenna"
        );

        // Unknown transmit antenna rejected, naming transponder and antenna.
        let err = CommsSubsystem::new()
            .with_antennas(vec![hga()])
            .expect("antennas should validate")
            .with_transponders(vec![xpond("x", "hga", "missing-tx")])
            .expect_err("unknown transmit antenna should be rejected")
            .to_string();
        assert!(
            err.contains("transponder 'x'") && err.contains("missing-tx"),
            "error '{err}' should name the transponder and the missing antenna"
        );
    }

    #[test]
    fn subsystem_vector_and_aggregate_budgets_precede_quadratic_name_scans() {
        let at_limit = CommsSubsystem {
            antennas: vec![hga(); crate::comms::MAX_RF_COMPONENTS_PER_KIND],
            ..CommsSubsystem::default()
        };
        let error = at_limit
            .validate()
            .expect_err("duplicate names at the count limit should reach semantic validation");
        assert!(error.to_string().contains("duplicate antenna"));

        let above_limit = CommsSubsystem {
            antennas: vec![hga(); crate::comms::MAX_RF_COMPONENTS_PER_KIND + 1],
            ..CommsSubsystem::default()
        };
        let error = above_limit
            .validate()
            .expect_err("antenna limit + 1 must fail before duplicate scanning");
        assert!(error.to_string().contains("RF antenna count"));

        let aggregate_above_limit = CommsSubsystem {
            antennas: vec![hga(); 65],
            transmitters: vec![tx("tx", "hga"); 64],
            receivers: vec![rx("rx", "hga"); 64],
            transponders: vec![xpond("xp", "hga", "hga"); 64],
        };
        let error = aggregate_above_limit
            .validate()
            .expect_err("aggregate component limit + 1 must fail before duplicate scanning");
        assert!(error.to_string().contains("RF total component count"));
    }

    #[test]
    fn spacecraft_with_transponder_bearing_comms_validates() {
        // Cascade regression: Spacecraft::with_comms revalidates the whole
        // aggregate including the transponder list.
        let physical = PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties");
        let subsystem = CommsSubsystem::new()
            .with_antennas(vec![hga(), lga()])
            .expect("antennas should validate")
            .with_transmitters(vec![tx("tx-x", "hga")])
            .expect("transmitters should validate")
            .with_receivers(vec![rx("rx-x", "lga")])
            .expect("receivers should validate")
            .with_transponders(vec![xpond("xpndr", "hga", "lga")])
            .expect("transponders should validate");
        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should build")
            .with_comms(subsystem)
            .expect("transponder-bearing comms should attach");
        let comms = spacecraft.comms().expect("comms should be present");
        assert_eq!(comms.transponders().len(), 1);
        assert_eq!(comms.transponders()[0].name(), "xpndr");
    }

    #[test]
    fn chains_without_transponders_still_validate() {
        // Bit-compatibility with C0-C4 construction: the transponder list
        // defaults empty and pre-C5 chains keep validating.
        let subsystem = CommsSubsystem::new()
            .with_antennas(vec![hga()])
            .expect("antennas should validate")
            .with_transmitters(vec![tx("tx-x", "hga")])
            .expect("transmitters should validate")
            .with_receivers(vec![rx("rx-x", "hga")])
            .expect("receivers should validate");
        assert!(subsystem.transponders().is_empty());
        assert!(subsystem.validate().is_ok());
        assert!(CommsSubsystem::new().validate().is_ok());
    }

    #[test]
    fn spacecraft_with_comms_roundtrip() {
        let physical = PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties");
        let subsystem = CommsSubsystem::new()
            .with_antennas(vec![hga()])
            .expect("antennas should validate")
            .with_transmitters(vec![tx("tx-x", "hga")])
            .expect("transmitters should validate");

        let plain = Spacecraft::new(physical.clone()).expect("spacecraft should build");
        assert!(plain.comms().is_none());

        let with_comms = Spacecraft::new(physical)
            .expect("spacecraft should build")
            .with_comms(subsystem)
            .expect("comms should attach");
        let comms = with_comms.comms().expect("comms should be present");
        assert_eq!(comms.antennas().len(), 1);
        assert_eq!(comms.antennas()[0].name(), "hga");
    }

    // ----- C6: RecorderSpec -------------------------------------------------

    #[test]
    fn recorder_spec_happy_path_and_getters() {
        // Getters echo construction.
        let recorder = RecorderSpec::new(1_048_576.0, 4096.0).expect("recorder should build");
        assert_eq!(recorder.capacity_bits(), 1_048_576.0);
        assert_eq!(recorder.initial_fill_bits(), 4096.0);

        // Empty recorder valid.
        let empty = RecorderSpec::new(100.0, 0.0).expect("empty recorder should build");
        assert_eq!(empty.initial_fill_bits(), 0.0);

        // Full recorder (initial fill == capacity) valid: equality allowed.
        let full = RecorderSpec::new(100.0, 100.0).expect("full recorder should build");
        assert_eq!(full.initial_fill_bits(), full.capacity_bits());

        // Copy semantics usable: pass by value twice.
        fn takes_by_value(spec: RecorderSpec) -> f64 {
            spec.capacity_bits()
        }
        let copied = recorder;
        assert_eq!(takes_by_value(copied), takes_by_value(recorder));
    }

    #[test]
    fn recorder_spec_rejections_name_the_field() {
        fn expect_rejects(capacity_bits: f64, initial_fill_bits: f64, needles: &[&str]) {
            let err = RecorderSpec::new(capacity_bits, initial_fill_bits)
                .expect_err("recorder spec should be rejected")
                .to_string();
            for needle in needles {
                assert!(
                    err.contains(needle),
                    "error '{err}' should contain '{needle}'"
                );
            }
        }

        // Zero / negative / NaN / infinite capacity.
        expect_rejects(0.0, 0.0, &["capacity_bits", "> 0"]);
        expect_rejects(-1.0, 0.0, &["capacity_bits", "> 0"]);
        expect_rejects(f64::NAN, 0.0, &["capacity_bits", "finite"]);
        expect_rejects(f64::INFINITY, 0.0, &["capacity_bits", "finite"]);

        // Negative / NaN initial fill.
        expect_rejects(100.0, -0.5, &["initial_fill_bits", ">= 0"]);
        expect_rejects(100.0, f64::NAN, &["initial_fill_bits", "finite"]);

        // Initial fill above capacity names the field and the bound.
        expect_rejects(
            100.0,
            100.5,
            &["initial_fill_bits", "<= capacity_bits", "100"],
        );
    }
}
