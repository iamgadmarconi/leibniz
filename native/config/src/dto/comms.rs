//! Mirror DTOs for the comms domain: the `comms-link-budget`,
//! `comms-contacts`, `simulate-comms`, `comms-schedule`, and
//! `simulate-comms-network` operations.
//!
//! The first four operations are scenario-backed: they reuse the shared
//! [`AnalysisPropagationDto`] (propagate-then-analyze pattern) to produce
//! the pass trajectory. `comms-link-budget` evaluates a static RF link
//! budget against one ground terminal; `comms-contacts` searches for
//! RF-feasible contact windows across one or more terminals through the
//! access engine; `simulate-comms` (C6) marches the onboard recorder
//! fill/drain over the RF-feasible contacts of ONE ground downlink;
//! `comms-schedule` (C8) computes pairwise contact opportunities for a
//! constellation and schedules them greedily against per-station antenna
//! capacity with setup/teardown gaps. All carry an optional
//! `rf_propagation` block (C3) selecting the atmospheric RF propagation
//! model; absent means free space only (the C1/C2 behavior).
//! `comms-contacts` (station mode) and `simulate-comms` additionally
//! carry an optional `attitude` block (C9): inline sampled attitude
//! telemetry driving spacecraft-antenna pointing; absent means ideal
//! pointing (the exact C1-C8 behavior). `comms-schedule` carries NO
//! attitude block (documented v1 deferral).
//!
//! `simulate-comms-network` (N4) mirrors the N-node store-and-forward
//! `CommsNetworkSimulationRequest`: nodes (id, kind, per-destination
//! integer-bit buffers, optional C7 power block reusing [`PowerDto`]),
//! directed edges (endpoints plus exactly one embedded ground-contact or
//! crosslink engine spec reusing the C2/C5 fragments, optional C8
//! schedule intervals, the N4 `duplex` flag, and a contention
//! `priority`), traffic demands (the C6 [`DataGenerationDto`] fragment),
//! a routing `policy`, and an optional (Tx node x Rx antenna)
//! `contention` block. The ONE shared sim grid (`time_span_et_s`,
//! `sample_step_s`) lives at the top level and is copied into every
//! embedded engine request, satisfying the FROZEN shared-grid rule by
//! construction. It carries NO C9 `attitude` block (documented v1
//! deferral, the `comms-schedule` precedent).
//!
//! As with every DTO in this crate, these do only string-enum parsing; all
//! structural validation is delegated to the core validated constructors.
//! FROZEN deg-in convention: angles are degrees at the DTO boundary and
//! radians in core (lowering converts).

use serde::{Deserialize, Serialize};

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
    #[serde(default)]
    pub antennas: Vec<AntennaDto>,
    /// Spacecraft transmitters.
    #[serde(default)]
    pub transmitters: Vec<TransmitterDto>,
    /// Spacecraft receivers.
    #[serde(default)]
    pub receivers: Vec<ReceiverDto>,
    /// Transparent bent-pipe transponders (C5); the relay junction
    /// transponder names of `RelayDto` resolve against this list.
    #[serde(default)]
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

/// Optional post-hoc attitude telemetry (C9): the `AdcsTelemetryView`-shaped
/// attitude channel (`times_s` plus `q_true_bi`) driving attitude-dependent
/// spacecraft-antenna pointing.
///
/// v1 input is this INLINE sample array. Documented deferrals: a separate
/// telemetry FILE reference and an inline simulate-adcs-style spec are NOT
/// accepted in v1 — no adcs operation surface exists at ADCS milestone M4;
/// revisit when the ADCS branch lands its simulate surface.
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
    pub times_s: Vec<f64>,
    /// Body-to-inertial quaternion per sample, scalar-first Hamilton
    /// `[qw, qx, qy, qz]`, unit within 1e-9, parallel to `times_s`.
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
    pub legs: Vec<RelayLegDto>,
    /// Junction transponder names, one per junction
    /// (`legs.len() - 1` of them), resolved in the relay spacecraft's
    /// comms subsystem (`spacecraft_comms.transponders`).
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
    #[serde(default)]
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

/// Top-level mirror DTO for the `simulate-comms` operation (C6): onboard
/// data generation, recorder fill/drain, and downlinked volume over the
/// RF-feasible contacts of a propagated pass.
///
/// v1 scope (FROZEN): a SINGLE ground DOWNLINK feeding the onboard
/// recorder — uplink-driven and relay-fed simulations are documented
/// deferrals. The optional C9 `attitude` block drives spacecraft-antenna
/// pointing; absent means ideal pointing (the exact C1-C8 behavior,
/// regression-locked). The optional C7 `power` block gates the transmit
/// side; absent means ungated, the exact C6 behavior (regression-locked).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SimulateCommsDto {
    /// Trajectory-producing propagation inputs.
    pub propagation: AnalysisPropagationDto,
    /// Ground terminal (station geometry plus RF chain) draining the
    /// recorder.
    pub ground_terminal: GroundTerminalDto,
    /// Spacecraft RF chain.
    pub spacecraft_comms: CommsSubsystemDto,
    /// Link selection (direction, ends, rate, requirement). v1 accepts
    /// ONLY direction `downlink`: simulate-comms models the onboard
    /// recorder drained by a space-to-ground link.
    pub link: LinkSelectionDto,
    /// Atmospheric RF propagation model (C3); absent means free space
    /// only (the C1/C2 behavior).
    #[serde(default)]
    pub rf_propagation: Option<RfPropagationDto>,
    /// Optional C4 modem layer (MODCOD ladder plus ACM policy); absent
    /// drains at the requested `link.bit_rate_bps` whenever the link
    /// closes.
    #[serde(default)]
    pub modem: Option<ModemDto>,
    /// Two-body `mu` (km^3/s^2) for the analytic Doppler-rate spacecraft
    /// acceleration (C4). FROZEN precedence: an explicit value here wins;
    /// absent means resolve from the scenario central body's registry
    /// `mu_km3_s2`, else `0.0` (force-free — the Doppler rate then
    /// carries only the station-rotation term).
    #[serde(default)]
    pub central_mu_km3_s2: Option<f64>,
    /// Closure threshold, dB: the link closes iff
    /// `margin_db >= closure_threshold_db` (FROZEN margin sign;
    /// defaults to 0.0).
    #[serde(default)]
    pub closure_threshold_db: f64,
    /// Onboard data-generation profile (times relative to the simulation
    /// start).
    pub generation: DataGenerationDto,
    /// Onboard recorder capacity / initial fill.
    pub recorder: RecorderDto,
    /// Optional C7 power block; absent means ungated (C6 behavior,
    /// regression-locked).
    #[serde(default)]
    pub power: Option<PowerDto>,
    /// Optional `[start_et_s, end_et_s]` window (absolute et; defaults to
    /// the propagated trajectory span).
    #[serde(default)]
    pub time_span_et_s: Option<[f64; 2]>,
    /// Contact-search sample step (seconds).
    pub sample_step_s: f64,
    /// Optional data-flow march step (seconds); absent selects the
    /// contact-search `sample_step_s`.
    #[serde(default)]
    pub sim_step_s: Option<f64>,
    /// Framing/protocol overhead as a single efficiency factor in
    /// `(0.0, 1.0]` (the FROZEN throughput convention — no protocol
    /// stack in v1): the scheduled drain rate is
    /// `rate * (1 - FER) * overhead_efficiency`. Defaults to `1.0` (no
    /// overhead). The Eb/N0 chain is NOT affected: the factor scales
    /// the drained volume, never the RF-side bit rate.
    #[serde(default = "default_overhead_efficiency")]
    pub overhead_efficiency: f64,
    /// Optional C8 schedule intervals, absolute `et` seconds
    /// `[start, end]` pairs — typically the `start_et_s` / `end_et_s`
    /// epochs of the `scheduled_contact` rows emitted by the
    /// `comms-schedule` operation: when present the recorder drains only
    /// over scheduled INTERSECT link-closed intervals (the frozen
    /// throughput convention). Absent means ungated by schedule — the
    /// exact C6/C7 behavior (regression-locked).
    #[serde(default)]
    pub schedule: Option<Vec<[f64; 2]>>,
    /// Optional root-finder / TCA tuning for the access engine.
    #[serde(default)]
    pub config: Option<AccessConfigDto>,
    /// Optional C9 attitude telemetry: attitude-driven pointing of the
    /// SPACECRAFT antenna — downlink rotates the transmit boresight,
    /// uplink the receive boresight (v1 accepts only downlink here); the
    /// ground antenna always tracks ideally. Absent means ideal pointing
    /// — the exact C1-C8 behavior, regression-locked.
    #[serde(default)]
    pub attitude: Option<AttitudeTelemetryDto>,
}

fn default_overhead_efficiency() -> f64 {
    1.0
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
/// attitude-driven pointing lives on the `comms-contacts` and
/// `simulate-comms` surfaces).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CommsScheduleDto {
    /// Constellation spacecraft (id, priority, propagation, RF chain).
    pub spacecraft: Vec<ScheduleSpacecraftDto>,
    /// Ground terminals (station geometry, RF chain, and C8 scheduling
    /// capacity); one contact search per spacecraft-terminal pair.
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

/// Mirror of `native_core::comms::DataGenerationProfile` (C6): the
/// deterministic onboard data-generation profile. Rates are bit/s;
/// profile times are seconds RELATIVE to the simulation start (the
/// frozen core convention), never absolute `et`.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum DataGenerationDto {
    /// Constant generation rate for the whole run.
    ConstantRate {
        /// Generation rate, bit/s.
        rate_bps: f64,
    },
    /// Periodic on/off duty cycle anchored at the simulation start:
    /// `rate_bps` during the on fraction of each period, zero otherwise.
    DutyCycled {
        /// On-phase generation rate, bit/s.
        rate_bps: f64,
        /// Cycle period, seconds.
        period_s: f64,
        /// Fraction of each period spent generating.
        duty_fraction: f64,
    },
    /// Piecewise-constant rate timeline (zero-order hold over the knots;
    /// zero rate strictly before the first knot).
    PiecewiseTimeline {
        /// Rate step points, strictly increasing in time.
        steps: Vec<PiecewiseRateStepDto>,
    },
}

/// One knot of a piecewise-constant generation timeline (C6).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PiecewiseRateStepDto {
    /// Knot time, seconds since SIMULATION START (relative, the frozen
    /// core convention) — NOT absolute `et`.
    pub t_s: f64,
    /// Generation rate held from this knot on, bit/s.
    pub rate_bps: f64,
}

/// Mirror of `native_core::mission::comms::RecorderSpec` (C6): the
/// onboard data recorder. Bits are `f64` (exact for integer counts up to
/// 2^53, the frozen C6 convention).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RecorderDto {
    /// Recorder capacity, bits.
    pub capacity_bits: f64,
    /// Initial recorder fill, bits (defaults to 0.0 = empty; at most
    /// `capacity_bits`).
    #[serde(default)]
    pub initial_fill_bits: f64,
}

/// Mirror of `native_core::mission::power::SolarArrayPointing` (C7): the
/// solar-array pointing model.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum SolarArrayPointingDto {
    /// Ideal sun tracking: the array normal always points at the sun.
    SunTracking,
    /// Array normal fixed in the LVLH frame.
    BodyFixedLvlh {
        /// Array normal, LVLH-frame unit vector.
        normal_lvlh: [f64; 3],
    },
}

/// Mirror of `native_core::mission::power::SolarArraySpec` (C7): the
/// solar array.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SolarArrayDto {
    /// Collecting area, m^2.
    pub area_m2: f64,
    /// Cell efficiency, dimensionless fraction.
    pub cell_efficiency: f64,
    /// Pointing model.
    pub pointing: SolarArrayPointingDto,
}

/// Mirror of `native_core::mission::power::BatterySpec` (C7): the
/// battery.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BatteryDto {
    /// Battery capacity, Wh.
    pub capacity_wh: f64,
    /// Depth-of-discharge limit, dimensionless fraction of capacity.
    pub depth_of_discharge_limit: f64,
    /// Charge efficiency, dimensionless fraction.
    pub charge_efficiency: f64,
    /// Discharge efficiency, dimensionless fraction.
    pub discharge_efficiency: f64,
}

/// One named transmit load (C7): the extra electrical load drawn while
/// the named transmitter is on.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct TransmitLoadDto {
    /// Name of the transmitter drawing this load.
    pub transmitter: String,
    /// Transmit load while the transmitter is on, W.
    pub transmit_load_w: f64,
}

/// Mirror of `native_core::mission::power::LoadSpec` (C7): the
/// electrical loads.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct LoadsDto {
    /// Constant base (housekeeping) load, W.
    pub base_load_w: f64,
    /// Named per-transmitter transmit loads (defaults to empty).
    #[serde(default)]
    pub transmit_loads: Vec<TransmitLoadDto>,
}

/// Mirror of `native_core::mission::power::PowerSubsystem` (C7): the
/// optional power block of `simulate-comms` (and, per spacecraft node,
/// of `simulate-comms-network` — the N4 transmit gate reuses the C7
/// shapes verbatim).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PowerDto {
    /// Solar array (area, efficiency, pointing).
    pub solar_array: SolarArrayDto,
    /// Battery (capacity Wh, DoD limit, efficiencies).
    pub battery: BatteryDto,
    /// Electrical loads (base plus named transmit loads).
    pub loads: LoadsDto,
}

// ── simulate-comms-network (N4) ──────────────────────────────────────────────

/// Top-level mirror DTO for the `simulate-comms-network` operation (N4):
/// the multi-node, multi-link store-and-forward network simulation
/// (`native_core::comms::network::CommsNetworkSimulationRequest`).
///
/// FROZEN conventions restated: INTEGER-BIT accounting (buffers and
/// per-step transfers are whole bits; the conservation identity holds
/// EXACTLY); buffers are PER-DESTINATION per node (ground stations are
/// effectively infinite source/sink, spacecraft carry finite recorders);
/// uplink = ground to space, downlink = space to ground, crosslink =
/// space to space; `margin_db = achieved - required` with closure iff
/// `margin_db >= closure_threshold_db`; times are absolute TDB `et`
/// seconds; fully deterministic (bit-identical replay is a test
/// invariant). The ONE shared sim grid (`time_span_et_s`,
/// `sample_step_s`) is declared HERE and copied into every embedded
/// engine request — per-edge grids cannot diverge by construction.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CommsNetworkDto {
    /// Network nodes (distinct ids; kinds drive the FROZEN
    /// direction-vs-kind edge checks).
    pub nodes: Vec<NetworkNodeDto>,
    /// Directed edges, each embedding exactly one contact engine spec.
    pub edges: Vec<NetworkEdgeDto>,
    /// Traffic demands (at least one).
    pub demands: Vec<NetworkDemandDto>,
    /// Routing policy the march runs (`greedy` | `min_cost_max_flow` |
    /// `contact_graph_routing`).
    pub policy: RoutingPolicyDto,
    /// Optional (Tx node x Rx antenna) contention block; absent means
    /// no antenna contention (the N3 behavior).
    #[serde(default)]
    pub contention: Option<NetworkContentionDto>,
    /// Shared absolute `[start_et_s, end_et_s]` evaluation span, TDB
    /// seconds, copied into EVERY embedded engine request (the FROZEN
    /// one-shared-sim-grid rule).
    pub time_span_et_s: [f64; 2],
    /// Shared contact-search sample step, seconds, copied into every
    /// embedded engine request.
    pub sample_step_s: f64,
    /// Optional data-flow march step (seconds); absent selects the
    /// contact-search `sample_step_s` grid.
    #[serde(default)]
    pub sim_step_s: Option<f64>,
    /// Framing/protocol overhead as a single efficiency factor in
    /// `(0.0, 1.0]` applied to every edge's rate series (the FROZEN
    /// throughput convention). Defaults to `1.0` (no overhead).
    #[serde(default = "default_overhead_efficiency")]
    pub overhead_efficiency: f64,
}

/// Mirror of `native_core::comms::network::NodeKind`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum NetworkNodeKindDto {
    /// Spacecraft node: finite onboard recorder buffers; the only kind
    /// that may carry a `power` block (ground Tx is UNGATED by the
    /// FROZEN convention).
    Spacecraft,
    /// Ground-station node: effectively infinite source/sink buffers.
    GroundStation,
}

/// One per-destination buffer of a network node (N4): mirror of
/// `native_core::comms::network::BufferSpec` keyed by final-destination
/// node id. Bits are WHOLE integer counts (`u64`) — the FROZEN
/// integer-bit accounting convention.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct NetworkBufferDto {
    /// FINAL destination this buffer stores bits for.
    pub destination: String,
    /// Buffer capacity, whole bits; absent means effectively INFINITE
    /// (the FROZEN ground source/sink convention).
    #[serde(default)]
    pub capacity_bits: Option<u64>,
    /// Initial fill, whole bits (defaults to 0; at most the finite
    /// capacity).
    #[serde(default)]
    pub initial_fill_bits: u64,
}

/// One node of the network request (N4).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct NetworkNodeDto {
    /// Caller-chosen node id (non-empty, unique within the request).
    pub id: String,
    /// Node kind.
    pub kind: NetworkNodeKindDto,
    /// Per-destination buffers (unique destination keys).
    #[serde(default)]
    pub buffers: Vec<NetworkBufferDto>,
    /// Optional C7 power block gating this node's TRANSMIT edges
    /// (Spacecraft nodes only — ground Tx is ungated by the FROZEN
    /// convention). Every Tx edge of a powered node must resolve a
    /// `loads.transmit_loads` entry by the edge's Tx-side transmitter
    /// name. Absent means ungated.
    #[serde(default)]
    pub power: Option<PowerDto>,
}

/// Duplex scheme of one directed edge (N4): mirror of
/// `native_core::comms::network::Duplex`. Derives `Serialize` too: the
/// per-edge response echo (`duplex_to_json` in `operations/comms.rs`)
/// serializes THROUGH this DTO, so the request schema and the echo
/// share exactly one serde shape.
#[derive(Debug, Clone, Copy, Default, Deserialize, Serialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum DuplexDto {
    /// Frequency-division duplex: both directions get the FULL step
    /// time independently (the default — the N3 behavior).
    #[default]
    Fdd,
    /// Half-duplex (TDD): the FROZEN N4 reading — `share` is THE
    /// DECLARING EDGE'S OWN transmit-time fraction of the shared step
    /// when BOTH directions are closed (exactly one closed direction
    /// gets the full step). The reverse edge must also declare
    /// `half_duplex`, and the two shares must sum to at most `1.0`
    /// (slack below 1.0 models guard time).
    HalfDuplex {
        /// This edge's own transmit-time share in `[0.0, 1.0]`.
        share: f64,
    },
}

/// Ground-link contact engine spec of one network edge (N4): the C2
/// `comms-contacts` station-mode fragment. The `link.direction`
/// (`uplink` or `downlink`) is READ as the edge direction and checked
/// against the endpoint node kinds at topology build.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct NetworkGroundContactDto {
    /// Trajectory-producing propagation inputs of the SPACECRAFT side
    /// (the edge's spacecraft endpoint).
    pub propagation: AnalysisPropagationDto,
    /// Ground terminal (station geometry plus RF chain) of the ground
    /// endpoint.
    pub ground_terminal: GroundTerminalDto,
    /// Spacecraft RF chain.
    pub spacecraft_comms: CommsSubsystemDto,
    /// Link selection (direction, ends, rate, requirement); the
    /// direction is READ as the edge direction.
    pub link: LinkSelectionDto,
    /// Atmospheric RF propagation model (C3); absent means free space
    /// only.
    #[serde(default)]
    pub rf_propagation: Option<RfPropagationDto>,
    /// Optional C4 modem layer (MODCOD ladder plus ACM policy).
    #[serde(default)]
    pub modem: Option<ModemDto>,
    /// Two-body `mu` (km^3/s^2) for the analytic Doppler-rate term
    /// (FROZEN C4 precedence: explicit wins; absent resolves the
    /// scenario central body's registry `mu`, else `0.0`).
    #[serde(default)]
    pub central_mu_km3_s2: Option<f64>,
    /// Closure threshold, dB: the link closes iff
    /// `margin_db >= closure_threshold_db` (defaults to 0.0).
    #[serde(default)]
    pub closure_threshold_db: f64,
    /// Optional root-finder / TCA tuning for the access engine.
    #[serde(default)]
    pub config: Option<AccessConfigDto>,
}

/// Crosslink (ISL) contact engine spec of one network edge (N4): the C5
/// crosslink fragment — two trajectory-backed spacecraft ends with
/// Earth-limb (occluder) geometry. The edge direction is hard-set to
/// `crosslink`; the edge's `from` endpoint is the TX side and `to` the
/// RX side.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct NetworkCrosslinkContactDto {
    /// Trajectory-producing propagation inputs of the TRANSMITTING
    /// spacecraft (the edge's `from` endpoint).
    pub tx_propagation: AnalysisPropagationDto,
    /// RF chain of the transmitting spacecraft.
    pub tx_comms: CommsSubsystemDto,
    /// Transmitter name, resolved in `tx_comms`.
    pub transmitter: String,
    /// Trajectory-producing propagation inputs of the RECEIVING
    /// spacecraft (the edge's `to` endpoint).
    pub rx_propagation: AnalysisPropagationDto,
    /// RF chain of the receiving spacecraft.
    pub rx_comms: CommsSubsystemDto,
    /// Receiver name, resolved in `rx_comms`.
    pub receiver: String,
    /// Information bit rate, bit/s.
    pub bit_rate_bps: f64,
    /// Required Eb/N0, dB (`margin_db = achieved - required`).
    pub required_ebn0_db: f64,
    /// Atmospheric RF propagation model (C3); absent means free space
    /// only (crosslinks are typically exo-atmospheric).
    #[serde(default)]
    pub rf_propagation: Option<RfPropagationDto>,
    /// Optional C4 modem layer (MODCOD ladder plus ACM policy).
    #[serde(default)]
    pub modem: Option<ModemDto>,
    /// Occluder body keys (e.g. `["earth"]`); empty (the default) means
    /// the line of sight is never blocked.
    #[serde(default)]
    pub occluders: Vec<String>,
    /// Grazing altitude added to each occluder radius, km (defaults to
    /// 0.0).
    #[serde(default)]
    pub skimming_altitude_km: f64,
    /// Two-body `mu` (km^3/s^2) for the analytic Doppler-rate term at
    /// BOTH ends (FROZEN C4 precedence: explicit wins; absent resolves
    /// the TX scenario central body's registry `mu`, else `0.0`).
    #[serde(default)]
    pub central_mu_km3_s2: Option<f64>,
    /// Closure threshold, dB (defaults to 0.0).
    #[serde(default)]
    pub closure_threshold_db: f64,
    /// Optional root-finder / TCA tuning for the access engine.
    #[serde(default)]
    pub config: Option<AccessConfigDto>,
}

/// One directed edge of the network request (N4): endpoint node ids
/// plus EXACTLY ONE embedded contact engine spec (`ground` or
/// `crosslink` — the C5 `link`/`relay` mode-exclusivity precedent).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct NetworkEdgeDto {
    /// Transmitting node id (must name a registered node).
    pub from: String,
    /// Receiving node id (must name a registered node).
    pub to: String,
    /// Ground-link engine spec (exactly one of `ground` / `crosslink`
    /// must be present).
    #[serde(default)]
    pub ground: Option<NetworkGroundContactDto>,
    /// Crosslink engine spec (exactly one of `ground` / `crosslink`
    /// must be present).
    #[serde(default)]
    pub crosslink: Option<NetworkCrosslinkContactDto>,
    /// Optional C8 schedule intervals, absolute `et` seconds
    /// `[start, end]` pairs: the edge drains only over scheduled
    /// INTERSECT link-closed intervals. Absent means ungated by
    /// schedule.
    #[serde(default)]
    pub schedule: Option<Vec<[f64; 2]>>,
    /// Duplex scheme (defaults to `fdd` — the N3 behavior).
    #[serde(default)]
    pub duplex: DuplexDto,
    /// Contention processing priority (higher schedules first);
    /// IGNORED without a request-level `contention` block. Defaults to
    /// 0.0.
    #[serde(default)]
    pub priority: f64,
}

/// One traffic demand of the network request (N4): origin, FINAL
/// destination, and the C6 generation profile (times relative to the
/// simulation start).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct NetworkDemandDto {
    /// Node generating the bits (must register a buffer for the
    /// destination).
    pub origin: String,
    /// FINAL destination node (must register its own self-store).
    pub destination: String,
    /// Generation profile at the origin.
    pub generation: DataGenerationDto,
}

/// Routing policy of the network march (N4): mirror of
/// `native_core::comms::network::RoutingPolicyKind`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum RoutingPolicyDto {
    /// Greedy monotone-progress per-node forwarding.
    Greedy,
    /// Per-destination min-cost/max-flow over the time-expanded graph.
    MinCostMaxFlow,
    /// Contact Graph Routing over the scheduled contact plan.
    ContactGraphRouting,
}

/// One receiving node's antenna capacity in the N4 contention block:
/// mirror of `native_core::comms::network::NetworkReceiverRequest`.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct NetworkReceiverDto {
    /// Receiving node id (must name a registered node; at most one
    /// entry per node).
    pub node: String,
    /// Number of independently steerable antennas
    /// (simultaneous-contact capacity); defaults to 1; core validation
    /// bounds it to 1..=128 (`MAX_ANTENNA_COUNT`).
    #[serde(default = "default_antenna_count")]
    pub antenna_count: usize,
    /// Pre-contact setup gap, seconds (finite, >= 0; defaults to 0.0).
    #[serde(default)]
    pub setup_s: f64,
    /// Post-contact teardown gap, seconds (finite, >= 0; defaults to
    /// 0.0).
    #[serde(default)]
    pub teardown_s: f64,
}

/// Optional (Tx node x Rx antenna) contention block (N4): when present,
/// the per-(edge, RF-feasible window) opportunities run through the
/// generalized greedy Tx-to-Rx scheduler and each edge's gate windows
/// are intersected with its scheduled intervals (an edge-level manual
/// `schedule` additionally intersects — both gates compose; report
/// windows stay RAW).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct NetworkContentionDto {
    /// Receiving nodes under antenna contention.
    pub receivers: Vec<NetworkReceiverDto>,
    /// Optional trimming floor, seconds (finite, > 0): blocked
    /// opportunities may be shortened to the free capacity, but never
    /// below this floor. Absent disables trimming.
    #[serde(default)]
    pub min_contact_s: Option<f64>,
}
