//! Mirror DTOs for the comms domain: the `comms-link-budget` and
//! `comms-contacts` operations.
//!
//! Both operations are scenario-backed: they reuse the shared
//! [`AnalysisPropagationDto`] (propagate-then-analyze pattern) to produce
//! the pass trajectory. `comms-link-budget` evaluates a static RF link
//! budget against one ground terminal; `comms-contacts` searches for
//! RF-feasible contact windows across one or more terminals through the
//! access engine. Both carry an optional `rf_propagation` block (C3)
//! selecting the atmospheric RF propagation model; absent means free
//! space only (the C1/C2 behavior).
//!
//! As with every DTO in this crate, these do only string-enum parsing; all
//! structural validation is delegated to the core validated constructors.
//! FROZEN deg-in convention: angles are degrees at the DTO boundary and
//! radians in core (lowering converts).

use serde::Deserialize;

use crate::dto::analysis::{AccessConfigDto, AccessConstraintDto, AnalysisPropagationDto};

/// Top-level mirror DTO for the `comms-link-budget` operation.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CommsLinkBudgetDto {
    /// Trajectory-producing propagation inputs.
    pub propagation: AnalysisPropagationDto,
    /// Ground terminal (station geometry plus RF chain).
    pub ground_terminal: GroundTerminalDto,
    /// Spacecraft RF chain.
    pub spacecraft_comms: CommsSubsystemDto,
    /// Link selection (direction, ends, rate, requirement).
    pub link: LinkSelectionDto,
    /// Atmospheric RF propagation model (C3); absent means free space
    /// only (the C1/C2 behavior).
    #[serde(default)]
    pub rf_propagation: Option<RfPropagationDto>,
    /// Optional C4 modem layer (MODCOD ladder plus ACM policy); absent
    /// leaves the `selected_modcod` / `achieved_info_rate_bps` row
    /// columns null on every sample (the C1-C3 behavior).
    #[serde(default)]
    pub modem: Option<ModemDto>,
    /// Two-body `mu` (km^3/s^2) for the analytic Doppler-rate spacecraft
    /// acceleration (C4). FROZEN precedence: an explicit value here wins;
    /// absent means resolve from the scenario central body's registry
    /// `mu_km3_s2`, else `0.0` (force-free — the `doppler_rate_hz_s`
    /// column then carries only the station-rotation term).
    #[serde(default)]
    pub central_mu_km3_s2: Option<f64>,
    /// Optional `[start_et_s, end_et_s]` window (absolute et; defaults to
    /// the propagated trajectory span).
    #[serde(default)]
    pub time_span_et_s: Option<[f64; 2]>,
    /// Sample step (seconds).
    pub sample_step_s: f64,
}

/// Mirror of [`native_core::comms::ModemConfig`] (C4): the modem layer
/// attached to a link/contact request.
///
/// `modcods` is the MODCOD ladder ordered MOST-ROBUST FIRST (strictly
/// increasing spectral efficiency AND required C/N0 at fixed symbol
/// rate along the ladder, the frozen C4 convention); ids come from the
/// embedded core `ModCodRegistry` table (e.g. `"dvbs2-qpsk-1/2"`,
/// `"ccsds-ldpc-1/2-qpsk"`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ModemDto {
    /// Channel symbol rate, Hz (symbols per second).
    pub symbol_rate_hz: f64,
    /// MODCOD ladder ids from the embedded `ModCodRegistry` table,
    /// ordered most-robust first.
    pub modcods: Vec<String>,
    /// ACM switching policy over the ladder.
    pub acm: AcmDto,
}

/// Mirror of `native_core::comms::AcmConfig` (C4): the ACM switching
/// policy (FROZEN: `margin_db = achieved - required`; threshold
/// hysteresis uses STRICT inequalities, one rung per decision tick, and
/// requires `up_threshold_db` strictly greater than `down_threshold_db`
/// with a hold band at least the ladder's largest adjacent-rung
/// required-C/N0 delta — the no-chatter guarantee, core validation).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum AcmDto {
    /// Always transmit the named MODCOD (no switching).
    FixedModCod {
        /// Ladder id of the fixed MODCOD.
        modcod: String,
    },
    /// Threshold-with-hysteresis ladder switching on the link margin.
    ThresholdHysteresis {
        /// Margin strictly above which the policy steps one rung up, dB.
        up_threshold_db: f64,
        /// Margin strictly below which the policy steps one rung down,
        /// dB.
        down_threshold_db: f64,
        /// Ladder id of the starting MODCOD; absent selects the most
        /// robust rung (ladder index 0).
        #[serde(default)]
        initial_modcod: Option<String>,
    },
}

/// Mirror of [`native_core::comms::TrackingLimits`] (C4): receiver
/// Doppler tracking-loop limits; each absent bound is disabled, but at
/// least one must be present (core validation).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct TrackingLimitsDto {
    /// Maximum trackable absolute Doppler shift, Hz.
    #[serde(default)]
    pub max_abs_doppler_hz: Option<f64>,
    /// Maximum trackable absolute Doppler rate, Hz/s.
    #[serde(default)]
    pub max_abs_doppler_rate_hz_s: Option<f64>,
}

/// Mirror of [`native_core::comms::GroundTerminalSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct GroundTerminalDto {
    /// Station geometry (id, lat/lon/alt, elevation mask, body).
    pub station: GroundStationDto,
    /// Ground antennas (empty allowed by core).
    #[serde(default)]
    pub antennas: Vec<AntennaDto>,
    /// Ground transmitters.
    #[serde(default)]
    pub transmitters: Vec<TransmitterDto>,
    /// Ground receivers.
    #[serde(default)]
    pub receivers: Vec<ReceiverDto>,
}

/// Mirror of `GroundStationSpec` (same field set as the elevation
/// constraint DTO in `dto/analysis.rs`; degrees in).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct GroundStationDto {
    #[serde(default = "default_station_id")]
    pub id: String,
    pub lat_deg: f64,
    pub lon_deg: f64,
    #[serde(default)]
    pub alt_km: f64,
    #[serde(default = "default_min_elevation_deg")]
    pub min_elevation_deg: f64,
    /// Parent body key (defaults to `"earth"`).
    #[serde(default = "default_station_body")]
    pub body: String,
    /// Parent-body equatorial radius (km); defaults to Earth's mean radius.
    #[serde(default = "default_earth_radius_km")]
    pub body_radius_km: f64,
}

fn default_station_id() -> String {
    "station".to_string()
}

fn default_min_elevation_deg() -> f64 {
    5.0
}

fn default_station_body() -> String {
    "earth".to_string()
}

fn default_earth_radius_km() -> f64 {
    6378.137
}

/// Mirror of [`native_core::mission::comms::CommsSubsystem`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CommsSubsystemDto {
    /// Spacecraft antennas.
    #[serde(default)]
    pub antennas: Vec<AntennaDto>,
    /// Spacecraft transmitters.
    #[serde(default)]
    pub transmitters: Vec<TransmitterDto>,
    /// Spacecraft receivers.
    #[serde(default)]
    pub receivers: Vec<ReceiverDto>,
}

/// Mirror of [`native_core::mission::comms::AntennaSpec`] (frozen antenna
/// frame: `{position_b, boresight_b, reference_b}` body-frame vectors).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AntennaDto {
    pub name: String,
    /// Phase-center position in the body frame, meters.
    #[serde(default)]
    pub position_b: [f64; 3],
    /// Pattern axis, body-frame unit vector.
    pub boresight_b: [f64; 3],
    /// Polarization-plane anchor, body-frame unit vector orthogonal to
    /// the boresight.
    pub reference_b: [f64; 3],
    pub pattern: GainPatternDto,
    pub polarization: PolarizationDto,
}

/// Mirror of [`native_core::comms::GainPattern`] (degrees in; lowering
/// converts to radians).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum GainPatternDto {
    /// Unit gain (0 dBi) in all directions.
    Isotropic,
    /// Gaussian main lobe: -3 dB at half the half-power beamwidth.
    Gaussian {
        peak_gain_dbi: f64,
        half_power_beamwidth_deg: f64,
    },
    /// Parabolic reflector from diameter and aperture efficiency.
    Parabolic {
        diameter_m: f64,
        aperture_efficiency: f64,
    },
    /// Tabulated `(off_boresight_deg, gain_dbi)` sample points.
    Tabulated { points: Vec<(f64, f64)> },
}

/// Mirror of [`native_core::mission::comms::Polarization`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum PolarizationDto {
    Rhcp,
    Lhcp,
    Linear,
}

/// Mirror of [`native_core::mission::comms::TransmitterSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct TransmitterDto {
    pub name: String,
    pub frequency_hz: f64,
    pub rf_power_w: f64,
    #[serde(default)]
    pub line_loss_db: f64,
    /// Name of the antenna this transmitter feeds.
    pub antenna: String,
}

/// Mirror of [`native_core::mission::comms::ReceiverNoise`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ReceiverNoiseDto {
    /// Explicit system noise temperature, kelvin.
    SystemNoiseTemperature { temp_k: f64 },
    /// Composite receive figure of merit G/T, dB/K.
    #[serde(rename = "g_over_t")]
    GOverT { g_over_t_db_k: f64 },
}

/// Mirror of [`native_core::mission::comms::ReceiverSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ReceiverDto {
    pub name: String,
    /// Name of the antenna feeding this receiver.
    pub antenna: String,
    pub noise: ReceiverNoiseDto,
    #[serde(default)]
    pub line_loss_db: f64,
}

/// Link selection: direction, named ends, rate, and requirement.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct LinkSelectionDto {
    pub direction: LinkDirectionDto,
    /// Transmitter name on the direction-appropriate end (downlink:
    /// spacecraft; uplink: ground).
    pub transmitter: String,
    /// Receiver name on the direction-appropriate end (downlink: ground;
    /// uplink: spacecraft).
    pub receiver: String,
    pub bit_rate_bps: f64,
    pub required_ebn0_db: f64,
}

/// Mirror of [`native_core::comms::LinkDirection`] (FROZEN: uplink =
/// ground to space, downlink = space to ground).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum LinkDirectionDto {
    Uplink,
    Downlink,
}

/// Mirror of `native_core::environment::rf::RainPolarization`: the
/// rain-attenuation coefficient family (defaults to circular).
#[derive(Debug, Clone, Default, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum RainPolarizationDto {
    Horizontal,
    Vertical,
    #[default]
    Circular,
}

/// Mirror of `native_core::environment::rf::RfPropagationConfig` (C3):
/// atmospheric RF propagation over the link chain.
///
/// `free_space_only` reproduces the C1/C2 free-space behavior
/// bit-identically (atmospheric loss exactly 0.0 dB). The `itu_analytic`
/// parameters are validated by core (windows: water vapor 0 to 50 g/m^3,
/// rain rate 0 to 500 mm/h, exceedance 0.001 to 5 percent — of which
/// values above 1 percent are a documented extrapolation of the P.618
/// closed form — rain height 0 to 20 km). `itu_analytic` also has stated
/// carrier frequency-validity windows: the link's transmitter frequency
/// must lie within 1 to 57 GHz (the P.676 gaseous fit) and, when
/// `rain_rate_mm_h` is positive, within 1 to 40 GHz (the P.838 rain
/// coefficient table); out-of-window carriers are rejected at
/// validation instead of being silently clamped.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum RfPropagationDto {
    /// No atmosphere: attenuation exactly 0.0 dB for every input.
    FreeSpaceOnly,
    /// Analytic gaseous (dry air plus water vapor) plus rain composition.
    ItuAnalytic {
        /// Surface water vapor density, g/m^3 (defaults to 7.5, the ITU
        /// reference atmosphere).
        #[serde(default = "default_water_vapor_density_g_m3")]
        water_vapor_density_g_m3: f64,
        /// Point rain rate, mm/h (defaults to 0.0 = no rain).
        #[serde(default)]
        rain_rate_mm_h: f64,
        /// Exceedance probability of the rain attenuation, percent of an
        /// average year (defaults to 0.01).
        #[serde(default = "default_rain_exceedance_percent")]
        rain_exceedance_percent: f64,
        /// Effective rain height, km (defaults to 4.0).
        #[serde(default = "default_rain_height_km")]
        rain_height_km: f64,
        /// Rain-attenuation coefficient family (defaults to circular).
        #[serde(default)]
        rain_polarization: RainPolarizationDto,
    },
}

fn default_water_vapor_density_g_m3() -> f64 {
    7.5
}

fn default_rain_exceedance_percent() -> f64 {
    0.01
}

fn default_rain_height_km() -> f64 {
    4.0
}

/// Top-level mirror DTO for the `comms-contacts` operation (C2):
/// RF-feasible contact windows (elevation AND link closure AND optional
/// extra constraints through the access engine) plus a per-sample
/// az/el/range/range-rate/Doppler/margin series over a propagated pass.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CommsContactsDto {
    /// Trajectory-producing propagation inputs.
    pub propagation: AnalysisPropagationDto,
    /// Ground terminals (station geometry plus RF chain); one contact
    /// search per terminal.
    pub ground_terminals: Vec<GroundTerminalDto>,
    /// Spacecraft RF chain.
    pub spacecraft_comms: CommsSubsystemDto,
    /// Link selection (direction, ends, rate, requirement).
    pub link: LinkSelectionDto,
    /// Atmospheric RF propagation model (C3); absent means free space
    /// only (the C1/C2 behavior).
    #[serde(default)]
    pub rf_propagation: Option<RfPropagationDto>,
    /// Optional C4 modem layer (MODCOD ladder plus ACM policy); absent
    /// leaves the `selected_modcod` / `achieved_info_rate_bps` row
    /// columns null on every sample (the C1-C3 behavior).
    #[serde(default)]
    pub modem: Option<ModemDto>,
    /// Two-body `mu` (km^3/s^2) for the analytic Doppler-rate spacecraft
    /// acceleration (C4). FROZEN precedence: an explicit value here wins;
    /// absent means resolve from the scenario central body's registry
    /// `mu_km3_s2`, else `0.0` (force-free — the `doppler_rate_hz_s`
    /// column then carries only the station-rotation term).
    #[serde(default)]
    pub central_mu_km3_s2: Option<f64>,
    /// Optional C4 receiver tracking limits: when present, ONE
    /// `doppler_trackable` access constraint per terminal is ANDed into
    /// that terminal's contact search (after the shared
    /// `extra_constraints`).
    #[serde(default)]
    pub tracking_limits: Option<TrackingLimitsDto>,
    /// Closure threshold, dB: the link closes iff
    /// `margin_db >= closure_threshold_db` (FROZEN margin sign;
    /// defaults to 0.0).
    #[serde(default)]
    pub closure_threshold_db: f64,
    /// Extra access constraints ANDed with elevation and link closure.
    #[serde(default)]
    pub extra_constraints: Vec<AccessConstraintDto>,
    /// Optional `[start_et_s, end_et_s]` window (absolute et; defaults to
    /// the propagated trajectory span).
    #[serde(default)]
    pub time_span_et_s: Option<[f64; 2]>,
    /// Sample step (seconds).
    pub sample_step_s: f64,
    /// Optional root-finder / TCA tuning for the access engine.
    #[serde(default)]
    pub config: Option<AccessConfigDto>,
}
