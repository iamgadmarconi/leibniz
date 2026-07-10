//! Mirror DTOs for the comms analysis domain: the `comms-link-budget`,
//! `comms-contacts`, and `comms-schedule` operations.
//!
//! These operations are scenario-backed: they reuse the shared
//! [`AnalysisPropagationDto`] (propagate-then-analyze pattern) to
//! produce pass trajectories. `comms-link-budget` evaluates a static RF
//! link budget against one ground terminal; `comms-contacts` searches for
//! RF-feasible contact windows across one or more terminals or a relay
//! path; `comms-schedule` computes pairwise direct spacecraft-to-ground
//! opportunities for a constellation and schedules them greedily against
//! per-station antenna capacity with setup/teardown gaps.
//!
//! As with every DTO in this crate, these do only string-enum parsing; all
//! structural validation is delegated to the core validated constructors.
//! FROZEN deg-in convention: angles are degrees at the DTO boundary and
//! radians in core (lowering converts).

use serde::{Deserialize, Deserializer};

use crate::dto::{
    analysis::{AccessConfigDto, AccessConstraintDto, AnalysisPropagationDto},
    deserialize_bounded_vec,
};

fn deserialize_schedule_spacecraft<'de, D>(
    deserializer: D,
) -> Result<Vec<ScheduleSpacecraftDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<_, _, { native_core::comms::MAX_CONTACT_BATCH_SIZE }>(deserializer)
}

fn deserialize_contact_terminals<'de, D>(
    deserializer: D,
) -> Result<Vec<GroundTerminalDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<_, _, { native_core::comms::MAX_CONTACT_BATCH_SIZE }>(deserializer)
}

#[cfg(feature = "schema")]
fn schema_schedule_spacecraft(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        ScheduleSpacecraftDto,
        { native_core::comms::MAX_CONTACT_BATCH_SIZE },
    >(generator)
}

#[cfg(feature = "schema")]
fn schema_contact_terminals(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        GroundTerminalDto,
        { native_core::comms::MAX_CONTACT_BATCH_SIZE },
    >(generator)
}

macro_rules! bounded_vec_helpers {
    ($deserialize:ident, $schema:ident, $item:ty, $maximum:expr) => {
        fn $deserialize<'de, D>(deserializer: D) -> Result<Vec<$item>, D::Error>
        where
            D: Deserializer<'de>,
        {
            deserialize_bounded_vec::<_, _, { $maximum }>(deserializer)
        }

        #[cfg(feature = "schema")]
        fn $schema(generator: &mut schemars::r#gen::SchemaGenerator) -> schemars::schema::Schema {
            crate::dto::bounded_vec_schema::<$item, { $maximum }>(generator)
        }
    };
}

bounded_vec_helpers!(
    deserialize_modcods,
    schema_modcods,
    String,
    native_core::comms::MAX_MODEM_MODCODS
);
bounded_vec_helpers!(
    deserialize_antennas,
    schema_antennas,
    AntennaDto,
    native_core::comms::MAX_RF_COMPONENTS_PER_KIND
);
bounded_vec_helpers!(
    deserialize_transmitters,
    schema_transmitters,
    TransmitterDto,
    native_core::comms::MAX_RF_COMPONENTS_PER_KIND
);
bounded_vec_helpers!(
    deserialize_receivers,
    schema_receivers,
    ReceiverDto,
    native_core::comms::MAX_RF_COMPONENTS_PER_KIND
);
bounded_vec_helpers!(
    deserialize_transponders,
    schema_transponders,
    TransponderDto,
    native_core::comms::MAX_RF_COMPONENTS_PER_KIND
);
bounded_vec_helpers!(
    deserialize_gain_points,
    schema_gain_points,
    (f64, f64),
    native_core::comms::MAX_GAIN_PATTERN_POINTS
);
bounded_vec_helpers!(
    deserialize_attitude_times,
    schema_attitude_times,
    f64,
    native_core::analysis::adcs::MAX_ATTITUDE_SOURCE_SAMPLES
);
bounded_vec_helpers!(
    deserialize_attitude_quaternions,
    schema_attitude_quaternions,
    [f64; 4],
    native_core::analysis::adcs::MAX_ATTITUDE_SOURCE_SAMPLES
);
bounded_vec_helpers!(
    deserialize_extra_constraints,
    schema_extra_constraints,
    AccessConstraintDto,
    native_core::comms::MAX_CONTACT_EXTRA_CONSTRAINTS
);
bounded_vec_helpers!(
    deserialize_relay_legs,
    schema_relay_legs,
    RelayLegDto,
    native_core::comms::MAX_RELAY_LEGS
);
bounded_vec_helpers!(
    deserialize_relay_transponders,
    schema_relay_transponders,
    String,
    native_core::comms::MAX_RELAY_TRANSPONDERS
);
bounded_vec_helpers!(
    deserialize_relay_occluders,
    schema_relay_occluders,
    String,
    native_core::analysis::budget::MAX_OCCLUSION_BODIES
);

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
    #[serde(deserialize_with = "deserialize_modcods")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_modcods"))]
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
    #[serde(default, deserialize_with = "deserialize_antennas")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_antennas"))]
    pub antennas: Vec<AntennaDto>,
    /// Ground transmitters.
    #[serde(default, deserialize_with = "deserialize_transmitters")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_transmitters"))]
    pub transmitters: Vec<TransmitterDto>,
    /// Ground receivers.
    #[serde(default, deserialize_with = "deserialize_receivers")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_receivers"))]
    pub receivers: Vec<ReceiverDto>,
    /// C8 scheduling capacity: number of independently steerable antennas
    /// (simultaneous-contact capacity); defaults to 1; core validation
    /// bounds it to 1..=128 (`MAX_ANTENNA_COUNT`, the scheduler resource
    /// cap).
    #[serde(default = "default_antenna_count")]
    pub antenna_count: usize,
    /// C8 scheduling capacity: pre-contact setup gap, seconds; defaults
    /// to 0.0.
    #[serde(default)]
    pub setup_s: f64,
    /// C8 scheduling capacity: post-contact teardown gap, seconds;
    /// defaults to 0.0.
    #[serde(default)]
    pub teardown_s: f64,
}

fn default_antenna_count() -> usize {
    1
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
    #[serde(default, deserialize_with = "deserialize_antennas")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_antennas"))]
    pub antennas: Vec<AntennaDto>,
    /// Spacecraft transmitters.
    #[serde(default, deserialize_with = "deserialize_transmitters")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_transmitters"))]
    pub transmitters: Vec<TransmitterDto>,
    /// Spacecraft receivers.
    #[serde(default, deserialize_with = "deserialize_receivers")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_receivers"))]
    pub receivers: Vec<ReceiverDto>,
    /// Transparent bent-pipe transponders (C5); the relay junction
    /// transponder names of `RelayDto` resolve against this list.
    #[serde(default, deserialize_with = "deserialize_transponders")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_transponders"))]
    pub transponders: Vec<TransponderDto>,
}

/// Mirror of [`native_core::mission::comms::TransponderSpec`] (C5): a
/// transparent (bent-pipe) transponder — receives on one named antenna,
/// translates the carrier, amplifies, and retransmits on another named
/// antenna (no demodulation).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct TransponderDto {
    pub name: String,
    /// Name of the antenna this transponder receives on.
    pub receive_antenna: String,
    /// Name of the antenna this transponder retransmits on (a single-dish
    /// transponder may name the receive antenna).
    pub transmit_antenna: String,
    /// SIGNED local-oscillator shift, Hz: output carrier = input carrier
    /// + translation (negative = downconvert; zero allowed, the default).
    #[serde(default)]
    pub translation_frequency_hz: f64,
    /// Fixed transparent RF gain, dB (finite, any sign; v1 stores it as
    /// the model identity — it does not enter the C5 budget chain, per
    /// the reciprocal per-leg C/N0 combination convention).
    #[serde(default)]
    pub gain_db: f64,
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
    Tabulated {
        #[serde(deserialize_with = "deserialize_gain_points")]
        #[cfg_attr(feature = "schema", schemars(schema_with = "schema_gain_points"))]
        points: Vec<(f64, f64)>,
    },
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

/// Optional post-hoc attitude telemetry (C9): the `AdcsTelemetryView`-shaped
/// attitude channel (`times_s` plus `q_true_bi`) driving attitude-dependent
/// spacecraft-antenna pointing.
///
/// v1 input is this INLINE sample array. Documented deferrals: a separate
/// telemetry FILE reference and an inline ADCS component spec are NOT accepted
/// in comms analysis; callers should run the unified simulation first and pass
/// the resulting sampled attitude telemetry.
///
/// Quaternions and times pass through UNCHANGED (the deg-in/rad-in-core
/// convention does not apply here); all structural validation (channel
/// lengths, monotonic times, unit quaternions, finite epoch) is delegated
/// to the core `TelemetryAttitudeSource::from_samples` constructor.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AttitudeTelemetryDto {
    /// Sample times, seconds, strictly increasing; relative to
    /// `epoch_et_s`.
    #[serde(deserialize_with = "deserialize_attitude_times")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_attitude_times"))]
    pub times_s: Vec<f64>,
    /// Body-to-inertial quaternion per sample, scalar-first Hamilton
    /// `[qw, qx, qy, qz]`, unit within 1e-9, parallel to `times_s`.
    #[serde(deserialize_with = "deserialize_attitude_quaternions")]
    #[cfg_attr(
        feature = "schema",
        schemars(schema_with = "schema_attitude_quaternions")
    )]
    pub q_true_bi: Vec<[f64; 4]>,
    /// Absolute TDB `et` offset (seconds past J2000) added to every
    /// `times_s` entry; defaults to 0.0, meaning `times_s` are already
    /// absolute `et`.
    #[serde(default)]
    pub epoch_et_s: f64,
}

/// Top-level mirror DTO for the `comms-contacts` operation (C2):
/// RF-feasible contact windows (elevation AND link closure AND optional
/// extra constraints through the access engine) plus a per-sample
/// az/el/range/range-rate/Doppler/margin series over a propagated pass.
///
/// C5 adds a second, mutually exclusive mode: exactly one of `link`
/// (station mode — the C2 behavior, byte-identical) or `relay` (relay
/// mode — bent-pipe relay contact windows over a [`RelayDto`] path) must
/// be present. In relay mode the main `propagation` block IS the relay
/// spacecraft, `spacecraft_comms` is the relay's RF chain (including its
/// junction transponders), and `ground_terminals` supplies the stations
/// the `Ground` leg ends resolve against by station id. `rf_propagation`
/// applies to GROUND legs only — crosslink legs are frozen
/// `FreeSpaceOnly` (v1). The relay end-to-end windows are the
/// INTERSECTION of the per-leg closed windows (v1), so the end-to-end
/// `margin_db` column of the `path_sample` rows is the authoritative
/// closure signal (the composed margin can sit below the threshold
/// inside an intersected window). `modem`, `tracking_limits`, and
/// `extra_constraints` are rejected in relay mode (v1).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CommsContactsDto {
    /// Trajectory-producing propagation inputs. In relay mode this block
    /// IS the relay spacecraft.
    pub propagation: AnalysisPropagationDto,
    /// Ground terminals (station geometry plus RF chain); one contact
    /// search per terminal (station mode), or the resolution set for the
    /// `Ground` relay leg ends (relay mode).
    #[serde(deserialize_with = "deserialize_contact_terminals")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_contact_terminals"))]
    pub ground_terminals: Vec<GroundTerminalDto>,
    /// Spacecraft RF chain (the relay spacecraft's chain in relay mode).
    pub spacecraft_comms: CommsSubsystemDto,
    /// Link selection (direction, ends, rate, requirement) — station
    /// mode. Exactly one of `link` / `relay` must be present (C5).
    #[serde(default)]
    pub link: Option<LinkSelectionDto>,
    /// Bent-pipe relay path (C5) — relay mode. Exactly one of `link` /
    /// `relay` must be present.
    #[serde(default)]
    pub relay: Option<RelayDto>,
    /// Atmospheric RF propagation model (C3); absent means free space
    /// only (the C1/C2 behavior). In relay mode it applies to GROUND legs
    /// only — crosslink legs are frozen `FreeSpaceOnly` (v1).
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
    #[serde(default, deserialize_with = "deserialize_extra_constraints")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_extra_constraints"))]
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
    /// Optional C9 attitude telemetry: attitude-driven pointing of the
    /// SPACECRAFT antenna — downlink rotates the transmit boresight,
    /// uplink the receive boresight; the ground antenna always tracks
    /// ideally. Absent means ideal pointing — the exact C1-C8 behavior,
    /// regression-locked. Station mode only: relay mode rejects the
    /// block in v1 (the relay ground legs are frozen ideal-pointing).
    #[serde(default)]
    pub attitude: Option<AttitudeTelemetryDto>,
}

/// Bent-pipe relay path block (C5, relay mode of `comms-contacts`): an
/// ordered chain of unidirectional legs joined by named transparent
/// transponders on the junction spacecraft.
///
/// The main `propagation` block of the operation IS the relay
/// spacecraft; `user_propagation`/`user_comms` describe the optional
/// second (`user`) spacecraft, required iff any leg end references
/// `user`. The operation's `rf_propagation` applies to ground legs only
/// (crosslink legs are frozen `FreeSpaceOnly`, v1). The end-to-end relay
/// windows are the intersection of the per-leg closed windows (v1), so
/// the end-to-end margin column is the authoritative closure signal.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RelayDto {
    /// Legs in signal order (transmit origin first); at least 2.
    #[serde(deserialize_with = "deserialize_relay_legs")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_relay_legs"))]
    pub legs: Vec<RelayLegDto>,
    /// Junction transponder names, one per junction
    /// (`legs.len() - 1` of them), resolved in the relay spacecraft's
    /// comms subsystem (`spacecraft_comms.transponders`).
    #[serde(deserialize_with = "deserialize_relay_transponders")]
    #[cfg_attr(
        feature = "schema",
        schemars(schema_with = "schema_relay_transponders")
    )]
    pub transponders: Vec<String>,
    /// End-to-end information bit rate, bit/s (FROZEN v1: the single
    /// end-to-end rate — copied into every leg).
    pub bit_rate_bps: f64,
    /// End-to-end required Eb/N0, dB (FROZEN v1: the single end-to-end
    /// requirement — copied into every leg).
    pub required_ebn0_db: f64,
    /// Occluder body keys for the crosslink legs (e.g. `["earth"]` or
    /// `["earth", "moon"]`); empty (the default) means the crosslink
    /// geometry is never blocked.
    #[serde(default, deserialize_with = "deserialize_relay_occluders")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_relay_occluders"))]
    pub occluders: Vec<String>,
    /// Grazing altitude added to each occluder radius, km (line-of-sight
    /// skimming margin; defaults to 0.0).
    #[serde(default)]
    pub skimming_altitude_km: f64,
    /// Propagation inputs of the second (`user`) spacecraft; required iff
    /// any leg end references `user`.
    #[serde(default)]
    pub user_propagation: Option<AnalysisPropagationDto>,
    /// RF chain of the second (`user`) spacecraft; required iff any leg
    /// end references `user`.
    #[serde(default)]
    pub user_comms: Option<CommsSubsystemDto>,
}

/// One unidirectional relay leg (C5): the transmit/receive ends plus the
/// named transmitter/receiver elements resolved on those ends.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RelayLegDto {
    /// Transmitting end.
    pub tx: RelayEndDto,
    /// Receiving end.
    pub rx: RelayEndDto,
    /// Transmitter name, resolved on the transmitting end.
    pub transmitter: String,
    /// Receiver name, resolved on the receiving end.
    pub receiver: String,
}

/// One end of a relay leg (C5): a ground terminal (resolved against
/// `ground_terminals` by station id), the relay spacecraft (the main
/// `propagation` block with `spacecraft_comms`), or the user spacecraft
/// (`user_propagation` with `user_comms`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum RelayEndDto {
    /// Ground terminal end, matched against `ground_terminals` by station
    /// id.
    Ground {
        /// Station id of the lowered ground terminal at this end.
        station_id: String,
    },
    /// The relay spacecraft (the main `propagation` block IS the relay;
    /// its RF chain is `spacecraft_comms`).
    Relay,
    /// The user spacecraft (`user_propagation` with `user_comms`).
    User,
}

/// Top-level mirror DTO for the `comms-schedule` operation (C8):
/// pairwise RF contact opportunities for a constellation over ground
/// terminals, scheduled greedily against per-station antenna capacity
/// with setup/teardown gaps.
///
/// The shared `link` selection applies to every spacecraft-terminal
/// pair (the named transmitter/receiver must resolve on EVERY pair);
/// each terminal's `antenna_count` / `setup_s` / `teardown_s` fields
/// carry its scheduling capacity. `trim_min_contact_s` enables trimming
/// with that floor (seconds); absent disables trimming.
///
/// Deliberate v1 omissions (documented deferrals, kept to the
/// `comms-contacts` surface): NO `extra_constraints`, NO
/// `tracking_limits`, NO relay sources — a schedule is built from
/// direct spacecraft-to-ground opportunities only — and NO C9
/// `attitude` block (schedule opportunities stay ideal-pointing in v1;
/// attitude-driven pointing lives on the `comms-contacts` surface).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CommsScheduleDto {
    /// Constellation spacecraft (id, priority, propagation, RF chain).
    #[serde(deserialize_with = "deserialize_schedule_spacecraft")]
    #[cfg_attr(
        feature = "schema",
        schemars(schema_with = "schema_schedule_spacecraft")
    )]
    pub spacecraft: Vec<ScheduleSpacecraftDto>,
    /// Ground terminals (station geometry, RF chain, and C8 scheduling
    /// capacity); one contact search per spacecraft-terminal pair.
    #[serde(deserialize_with = "deserialize_contact_terminals")]
    #[cfg_attr(feature = "schema", schemars(schema_with = "schema_contact_terminals"))]
    pub ground_terminals: Vec<GroundTerminalDto>,
    /// Link selection (direction, ends, rate, requirement), shared by
    /// every spacecraft-terminal pair.
    pub link: LinkSelectionDto,
    /// Atmospheric RF propagation model (C3); absent means free space
    /// only.
    #[serde(default)]
    pub rf_propagation: Option<RfPropagationDto>,
    /// Optional C4 modem layer (MODCOD ladder plus ACM policy).
    #[serde(default)]
    pub modem: Option<ModemDto>,
    /// Two-body `mu` (km^3/s^2) for the analytic Doppler-rate spacecraft
    /// acceleration (C4). FROZEN precedence: an explicit value here wins;
    /// absent means resolve from the scenario central body's registry
    /// `mu_km3_s2`, else `0.0`.
    #[serde(default)]
    pub central_mu_km3_s2: Option<f64>,
    /// Closure threshold, dB: the link closes iff
    /// `margin_db >= closure_threshold_db` (FROZEN margin sign;
    /// defaults to 0.0).
    #[serde(default)]
    pub closure_threshold_db: f64,
    /// Optional `[start_et_s, end_et_s]` window (absolute et; defaults to
    /// the intersection of the propagated trajectory spans).
    #[serde(default)]
    pub time_span_et_s: Option<[f64; 2]>,
    /// Contact-search sample step (seconds).
    pub sample_step_s: f64,
    /// Optional root-finder / TCA tuning for the access engine.
    #[serde(default)]
    pub config: Option<AccessConfigDto>,
    /// Optional trimming floor, seconds: blocked opportunities may be
    /// trimmed to the free capacity, but never below this floor; absent
    /// disables trimming (blocked opportunities are rejected whole).
    #[serde(default)]
    pub trim_min_contact_s: Option<f64>,
}

/// One constellation spacecraft of the `comms-schedule` operation (C8):
/// its id, scheduling priority (higher schedules first), pass-producing
/// propagation inputs, and RF chain.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ScheduleSpacecraftDto {
    /// Spacecraft id (unique within the request).
    pub id: String,
    /// Scheduling priority; higher schedules first (defaults to 0.0).
    #[serde(default)]
    pub priority: f64,
    /// Trajectory-producing propagation inputs. Each spacecraft carries
    /// its OWN propagation block (the `RelayDto` `user_propagation`
    /// precedent); the scenario should be shared content-wise across the
    /// constellation — the run validates central-body consistency and
    /// rejects mixed central bodies.
    pub propagation: AnalysisPropagationDto,
    /// Spacecraft RF chain.
    pub comms: CommsSubsystemDto,
}

#[cfg(test)]
mod tests {
    use serde::{Deserialize, de::DeserializeOwned};
    use serde_json::{Value, json};

    use super::*;

    macro_rules! bounded_wrapper {
        ($name:ident, $deserialize:literal, $item:ty) => {
            #[derive(Debug, Deserialize)]
            struct $name {
                #[serde(rename = "values")]
                #[serde(deserialize_with = $deserialize)]
                _values: Vec<$item>,
            }
        };
    }

    bounded_wrapper!(ModcodValues, "deserialize_modcods", String);
    bounded_wrapper!(AntennaValues, "deserialize_antennas", AntennaDto);
    bounded_wrapper!(GainPointValues, "deserialize_gain_points", (f64, f64));
    bounded_wrapper!(AttitudeTimeValues, "deserialize_attitude_times", f64);
    bounded_wrapper!(
        ExtraConstraintValues,
        "deserialize_extra_constraints",
        AccessConstraintDto
    );
    bounded_wrapper!(RelayLegValues, "deserialize_relay_legs", RelayLegDto);
    bounded_wrapper!(
        RelayTransponderValues,
        "deserialize_relay_transponders",
        String
    );
    bounded_wrapper!(RelayOccluderValues, "deserialize_relay_occluders", String);

    fn assert_rejects_limit_plus_one<T: DeserializeOwned + core::fmt::Debug>(maximum: usize) {
        let error = serde_json::from_value::<T>(json!({
            "values": vec![Value::Null; maximum + 1]
        }))
        .expect_err("bounded comms vector must reject limit + 1 at deserialization");
        assert!(
            error
                .to_string()
                .contains(crate::dto::RETAINED_DATA_LIMIT_ERROR),
            "{error}"
        );
    }

    #[test]
    fn nested_comms_vectors_reject_limit_plus_one_during_deserialization() {
        assert_rejects_limit_plus_one::<ModcodValues>(native_core::comms::MAX_MODEM_MODCODS);
        assert_rejects_limit_plus_one::<AntennaValues>(
            native_core::comms::MAX_RF_COMPONENTS_PER_KIND,
        );
        assert_rejects_limit_plus_one::<GainPointValues>(
            native_core::comms::MAX_GAIN_PATTERN_POINTS,
        );
        assert_rejects_limit_plus_one::<AttitudeTimeValues>(
            native_core::analysis::adcs::MAX_ATTITUDE_SOURCE_SAMPLES,
        );
        assert_rejects_limit_plus_one::<ExtraConstraintValues>(
            native_core::comms::MAX_CONTACT_EXTRA_CONSTRAINTS,
        );
        assert_rejects_limit_plus_one::<RelayLegValues>(native_core::comms::MAX_RELAY_LEGS);
        assert_rejects_limit_plus_one::<RelayTransponderValues>(
            native_core::comms::MAX_RELAY_TRANSPONDERS,
        );
        assert_rejects_limit_plus_one::<RelayOccluderValues>(
            native_core::analysis::budget::MAX_OCCLUSION_BODIES,
        );
    }

    #[test]
    fn nested_extra_constraint_occluders_are_bounded_during_deserialization() {
        let error = serde_json::from_value::<ExtraConstraintValues>(json!({
            "values": [{
                "type": "occlusion",
                "bodies": vec![
                    "earth";
                    native_core::analysis::budget::MAX_OCCLUSION_BODIES + 1
                ]
            }]
        }))
        .expect_err("nested occluder limit + 1 must fail at deserialization");
        assert!(
            error
                .to_string()
                .contains(crate::dto::RETAINED_DATA_LIMIT_ERROR),
            "{error}"
        );
    }
}
