//! The comms operations: `comms-link-budget`, `comms-contacts`,
//! `simulate-comms`, `comms-schedule`, and `simulate-comms-network`.
//!
//! Recipe (mirrors `operations/analysis.rs`): deserialize the envelope
//! spec into the mirror DTO, lower the shared `propagation` block and run
//! it for the pass trajectory, lower the ground terminal / spacecraft RF
//! chain through the core validated constructors, build the core
//! [`LinkBudgetRequest`] (per terminal, wrapped in a [`ContactRequest`],
//! for `comms-contacts`), call [`LinkAnalysisService`] /
//! [`ContactService`], then shape the result into row-streaming
//! [`OperationOutput`].
//!
//! FROZEN deg-in convention: angles are degrees at the DTO boundary and
//! radians in core (the lowering here converts). Link direction is frozen:
//! uplink = ground to space, downlink = space to ground; the link's
//! transmitter/receiver names resolve on the direction-appropriate ends.
//! Margin sign is frozen: `margin_db = achieved - required`, and the link
//! closes iff `margin_db >= closure_threshold_db`.
//!
//! Both operations accept an optional `rf_propagation` block (C3)
//! selecting the atmospheric RF propagation model; absent means free
//! space only (the C1/C2 behavior, bit-identically). The numeric windows
//! are validated by core ([`RfPropagationConfig::validate`]), and the
//! resolved transmitter carrier is cross-checked against the model's
//! stated frequency-validity windows
//! ([`RfPropagationConfig::validate_carrier_frequency_hz`]: 1 to 57 GHz
//! for the `itu_analytic` gaseous fit; 1 to 40 GHz when its rain term is
//! active); `validate` runs both checks structurally, without any
//! `Context`.
//!
//! C5 grows `comms-contacts` a second, mutually exclusive RELAY mode
//! (`relay` block instead of `link`): the main `propagation` block IS the
//! relay spacecraft, one core [`LinkSpec`] is built per leg (the shared
//! end-to-end rate/requirement pair copied into every leg — FROZEN v1;
//! `rf_propagation` on ground legs only, crosslink legs frozen
//! `FreeSpaceOnly`; modem `None`), assembled into a [`RelayPath`] and
//! dispatched to [`RelayContactService`]. The relay end-to-end windows
//! are the per-leg window intersection gated on the COMPOSED
//! transparent-transponder margin (frozen closure rule: the link closes
//! iff `margin_db >= closure_threshold_db`), so every instant inside a
//! `path_contact` row closes end to end and agrees with the margin
//! column of the `path_sample` rows. `modem`, `tracking_limits`, and
//! `extra_constraints` are rejected in relay mode (v1). The station-mode
//! output shape is UNCHANGED (byte-identical).
//!
//! C6 adds `simulate-comms` v1: ONE ground DOWNLINK (uplink-driven and
//! relay-fed simulations are documented deferrals; non-downlink
//! directions are rejected up front) feeding the onboard recorder, with
//! ideal pointing. The contact search lowers exactly like station-mode
//! `comms-contacts` (one terminal), then the request is handed to
//! [`CommsSimulationService`] for the deterministic data-flow march;
//! rows stream one `pass` row per contact window (with the per-pass
//! downlinked volume from `analysis::comms::per_pass_volume`) followed
//! by one `step` row per telemetry sample.
//!
//! C7 adds the optional `power` block to `simulate-comms`: a
//! [`PowerSubsystem`] (solar array, battery, loads) gating the transmit
//! side of the data-flow march. Absent means ungated — the exact C6
//! behavior, regression-locked by the byte-unchanged canonical example.
//! When the run carried a power block, `step` rows gain the four power
//! columns (`battery_wh`, `solar_input_w`, `load_w`, `transmit_gated`;
//! present together iff the telemetry power group is non-empty), and
//! the top-level summary always carries `transmit_gate_event_count`
//! plus the `transmit_gate_events` array.
//!
//! C8 adds `comms-schedule`: each constellation spacecraft carries its
//! own propagation block (the scenarios must share ONE central body) and
//! contends for the ground terminals' scheduling capacity
//! (`antenna_count` simultaneous contacts with `setup_s` / `teardown_s`
//! busy gaps). One C2/C4 contact search per spacecraft-terminal pair
//! runs through [`ContactBatchService`] in the FROZEN row-major item
//! order (spacecraft outer, terminals inner, both in input order; any
//! failed item fails the whole operation with the first error — partial
//! schedules are never emitted), the flattened opportunities feed the
//! deterministic [`GreedyPriorityScheduler`] (optional trimming with the
//! `trim_min_contact_s` floor), and the rows stream every
//! `scheduled_contact` then every `rejected_opportunity` in schedule
//! order. C8 also grows `simulate-comms` an optional `schedule` block —
//! absolute `[start, end]` `et` pairs (typically the `scheduled_contact`
//! row epochs) gating the recorder drain to scheduled INTERSECT
//! link-closed intervals; absent means ungated (the exact C6/C7
//! behavior, regression-locked).
//!
//! C9 wires the optional `attitude` block into `comms-contacts` (station
//! mode) and `simulate-comms`: the inline attitude telemetry lowers ONCE
//! onto a shared [`TelemetryAttitudeSource`] (core is the single
//! validation source; quaternions and `et` seconds pass through
//! unchanged) and drives the SPACECRAFT antenna on the
//! direction-resolved pointed end (downlink = transmit boresight, uplink
//! = receive boresight; the ground antenna always tracks ideally).
//! `comms-contacts` runs the contact search TWICE per terminal — once
//! with `attitude: None` (the GEOMETRIC ideal-pointing baseline) and
//! once attitude-driven (the ACHIEVED result) — and pairs the window
//! lists through [`achieved_vs_geometric`] with the access config
//! `brent_tol_s` as the edge tolerance: contact and sample rows ALWAYS
//! carry the achieved run, sample rows gain the `off_boresight_rad` /
//! `pointing_loss_db` explicit-null columns (the C4 fixed-column-set
//! precedent), and attitude-enabled runs add per-station
//! `geometric_contact` and `lost_interval` rows plus the per-station
//! efficiency summary. `simulate-comms` places the lowered source into
//! its [`ContactRequest`] with NO geometric double-run (the recorder
//! march consumes achieved windows/rates by construction); both
//! top-level jsons carry `attitude_enabled`. Relay mode REJECTS the
//! attitude block and `comms-schedule` carries none (documented v1
//! deferrals). Absent attitude means ideal pointing — the exact C1-C8
//! behavior, regression-locked.
//!
//! N4 adds `simulate-comms-network`: the multi-node store-and-forward
//! network simulation over the frozen
//! [`CommsNetworkSimulationService`] domain seam. The DTO
//! ([`CommsNetworkDto`]) mirrors the domain request — nodes with
//! per-destination INTEGER-BIT buffers and optional C7 `power` blocks
//! (spacecraft only; ground Tx is ungated by the FROZEN convention),
//! directed edges each embedding exactly one C2 ground-contact or C5
//! crosslink engine spec (the `ground`/`crosslink` mode-exclusivity, the
//! C5 `link`/`relay` precedent) plus the N4 `duplex` flag and contention
//! `priority`, C6 generation-profile demands, the routing `policy`, and
//! the optional (Tx node x Rx antenna) `contention` block. The ONE
//! shared sim grid (`time_span_et_s` + `sample_step_s`) is declared at
//! the top level and copied into every embedded engine request, so the
//! FROZEN shared-grid rule holds by construction. The output is ONE
//! structured JSON object (no ndjson rows): the network response is
//! inherently nested — per-edge series, per-(node, destination) buffer
//! fills, per-destination latency — so the single-json shape (the
//! `cr3bp`/`transfers` precedent) avoids duplicating the response
//! vectors into rows. Integer-bit totals serialize as exact JSON
//! integers (`u64`); the `latency_bit_steps_sum` accumulator is `u128`
//! and serializes as a DECIMAL STRING (exactness over convenience). No
//! C9 `attitude` block (documented v1 deferral, the `comms-schedule`
//! precedent).
//!
//! The operations resolve real body rotations (station geometry), so they
//! require a full SPICE backend; the analytic `NullSpice` backend is
//! rejected up front with an actionable message.

use std::sync::Arc;

use native_core::{
    analysis::{
        access::{AccessConstraint, AccessWindow, OcclusionConstraint},
        adcs::{AttitudeSource, TelemetryAttitudeSource},
        comms::{AchievedContactReport, PairStatus, achieved_vs_geometric, per_pass_volume},
        coverage::GroundStationSpec,
    },
    comms::{
        AcmConfig, CommsSimulationRequest, CommsSimulationResponse, CommsSimulationService,
        ContactBatchItem, ContactBatchItemResult, ContactBatchService, ContactRequest,
        ContactResult, ContactSamplePoint, ContactScheduler, ContactService, ContactSource,
        CrosslinkContactRequest, CrosslinkSamplePoint, DataGenerationProfile,
        DopplerTrackableConstraint, GainPattern, GreedyPriorityScheduler, GroundTerminalSpec,
        LinkAnalysisService, LinkBudgetRequest, LinkDirection, LinkEnd, LinkSpec,
        MAX_ANTENNA_COUNT, MAX_CONTACT_BATCH_SIZE, ModemConfig, RejectedOpportunity,
        RelayContactRequest, RelayContactResult, RelayContactService, RelayEndToEndSample,
        RelayLegContact, RelayPath, Schedule, ScheduleMetrics, ScheduledContact, StationCapacity,
        TrackingLimits,
        link::{LinkBudgetSamplePoint, LinkBudgetSeries},
        network::{
            BufferCapacity, BufferSpec, CommsNetworkSimulationRequest,
            CommsNetworkSimulationResponse, CommsNetworkSimulationService, Duplex,
            NetworkContentionRequest, NetworkDemandRequest, NetworkEdgeContactRequest,
            NetworkEdgeRequest, NetworkNodeRequest, NetworkReceiverRequest, NodeKind,
            RoutingPolicyKind, graph::validate_duplex_pairs,
        },
    },
    dynamics::{propagation::PropagationService, trajectory::Trajectory},
    environment::{
        bodies::global_body_registry,
        rf::{RainPolarization, RfPropagationConfig},
    },
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, RecorderSpec,
            TransmitterSpec, TransponderSpec,
        },
        power::{BatterySpec, LoadSpec, PowerSubsystem, SolarArrayPointing, SolarArraySpec},
        scenario::{BodyId, ScenarioSpec},
    },
    runtime::{
        context::Context,
        validation::{Validatable, Validated},
    },
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::{
        analysis::{AccessConfigDto, AnalysisPropagationDto},
        comms::{
            AcmDto, AntennaDto, AttitudeTelemetryDto, CommsContactsDto, CommsLinkBudgetDto,
            CommsNetworkDto, CommsScheduleDto, CommsSubsystemDto, DataGenerationDto, DuplexDto,
            GainPatternDto, GroundTerminalDto, LinkDirectionDto, LinkSelectionDto, ModemDto,
            NetworkBufferDto, NetworkCrosslinkContactDto, NetworkEdgeDto, NetworkGroundContactDto,
            NetworkNodeKindDto, PolarizationDto, PowerDto, RainPolarizationDto, ReceiverDto,
            ReceiverNoiseDto, RecorderDto, RelayDto, RelayEndDto, RelayLegDto, RfPropagationDto,
            RoutingPolicyDto, ScheduleSpacecraftDto, SimulateCommsDto, SolarArrayPointingDto,
            TrackingLimitsDto, TransmitterDto, TransponderDto,
        },
    },
    error::CliError,
    operations::analysis::{
        GroundedEndpoint, absolute_trajectory_span, access_config_into_core,
        check_grounded_endpoint_grazing, constraint_into_core, propagate_trajectory,
    },
    registry::{Backend, OperationOutput},
    translate::analysis_propagation_into_core,
};

// ── Backend guard ────────────────────────────────────────────────────────────

/// Reject the analytic backend for comms operations, which resolve real
/// body rotations for station geometry.
fn require_full_backend(operation: &str, backend: Backend) -> Result<(), CliError> {
    if backend.is_full() {
        return Ok(());
    }
    Err(CliError::config(format!(
        "operation '{operation}' resolves body rotations for station geometry and requires a \
         real SPICE backend; the analytic backend cannot supply this. Pass --cspice \
         <cspice-dll> together with --kernels-dir (or set LEIBNIZ_KERNELS / LEIBNIZ_DATA)"
    ))
    .at("/spec"))
}

// ── RF chain lowering ────────────────────────────────────────────────────────

/// Lower a gain pattern, converting DTO degrees to core radians (FROZEN
/// deg-in convention), and surface the core pattern validation eagerly.
fn gain_pattern_into_core(dto: GainPatternDto, path: &str) -> Result<GainPattern, CliError> {
    let pattern = match dto {
        GainPatternDto::Isotropic => GainPattern::Isotropic,
        GainPatternDto::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_deg,
        } => GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad: half_power_beamwidth_deg.to_radians(),
        },
        GainPatternDto::Parabolic {
            diameter_m,
            aperture_efficiency,
        } => GainPattern::Parabolic {
            diameter_m,
            aperture_efficiency,
        },
        GainPatternDto::Tabulated { points } => GainPattern::Tabulated {
            points: points
                .into_iter()
                .map(|(off_boresight_deg, gain_dbi)| (off_boresight_deg.to_radians(), gain_dbi))
                .collect(),
        },
    };
    pattern.validate().map_err(|e| CliError::from(e).at(path))?;
    Ok(pattern)
}

/// Lower a polarization sense (infallible string-enum mapping).
fn polarization_into_core(dto: PolarizationDto) -> Polarization {
    match dto {
        PolarizationDto::Rhcp => Polarization::Rhcp,
        PolarizationDto::Lhcp => Polarization::Lhcp,
        PolarizationDto::Linear => Polarization::Linear,
    }
}

/// Lower an antenna through the core validated constructor.
fn antenna_into_core(dto: AntennaDto, path: &str) -> Result<AntennaSpec, CliError> {
    let pattern = gain_pattern_into_core(dto.pattern, &format!("{path}/pattern"))?;
    let polarization = polarization_into_core(dto.polarization);
    AntennaSpec::new(
        dto.name,
        dto.position_b,
        dto.boresight_b,
        dto.reference_b,
        pattern,
        polarization,
    )
    .map_err(|e| CliError::from(e).at(path))
}

/// Lower a transmitter through the core validated constructor.
fn transmitter_into_core(dto: TransmitterDto, path: &str) -> Result<TransmitterSpec, CliError> {
    TransmitterSpec::new(
        dto.name,
        dto.frequency_hz,
        dto.rf_power_w,
        dto.line_loss_db,
        dto.antenna,
    )
    .map_err(|e| CliError::from(e).at(path))
}

/// Lower a receiver noise characterization (infallible enum mapping; the
/// parameters are validated by `ReceiverSpec::new`).
fn receiver_noise_into_core(dto: ReceiverNoiseDto) -> ReceiverNoise {
    match dto {
        ReceiverNoiseDto::SystemNoiseTemperature { temp_k } => {
            ReceiverNoise::SystemNoiseTemperature { temp_k }
        }
        ReceiverNoiseDto::GOverT { g_over_t_db_k } => ReceiverNoise::GOverT { g_over_t_db_k },
    }
}

/// Lower a receiver through the core validated constructor.
fn receiver_into_core(dto: ReceiverDto, path: &str) -> Result<ReceiverSpec, CliError> {
    let noise = receiver_noise_into_core(dto.noise);
    ReceiverSpec::new(dto.name, dto.antenna, noise, dto.line_loss_db)
        .map_err(|e| CliError::from(e).at(path))
}

/// Lower an antenna list, threading per-element JSON-pointer paths.
fn antennas_into_core(
    dtos: Vec<AntennaDto>,
    base_path: &str,
) -> Result<Vec<AntennaSpec>, CliError> {
    dtos.into_iter()
        .enumerate()
        .map(|(i, dto)| antenna_into_core(dto, &format!("{base_path}/antennas/{i}")))
        .collect()
}

/// Lower a transmitter list, threading per-element JSON-pointer paths.
fn transmitters_into_core(
    dtos: Vec<TransmitterDto>,
    base_path: &str,
) -> Result<Vec<TransmitterSpec>, CliError> {
    dtos.into_iter()
        .enumerate()
        .map(|(i, dto)| transmitter_into_core(dto, &format!("{base_path}/transmitters/{i}")))
        .collect()
}

/// Lower a receiver list, threading per-element JSON-pointer paths.
fn receivers_into_core(
    dtos: Vec<ReceiverDto>,
    base_path: &str,
) -> Result<Vec<ReceiverSpec>, CliError> {
    dtos.into_iter()
        .enumerate()
        .map(|(i, dto)| receiver_into_core(dto, &format!("{base_path}/receivers/{i}")))
        .collect()
}

/// Lower a transponder through the core validated constructor (C5).
fn transponder_into_core(dto: TransponderDto, path: &str) -> Result<TransponderSpec, CliError> {
    TransponderSpec::new(
        dto.name,
        dto.receive_antenna,
        dto.transmit_antenna,
        dto.translation_frequency_hz,
        dto.gain_db,
    )
    .map_err(|e| CliError::from(e).at(path))
}

/// Lower a transponder list, threading per-element JSON-pointer paths.
fn transponders_into_core(
    dtos: Vec<TransponderDto>,
    base_path: &str,
) -> Result<Vec<TransponderSpec>, CliError> {
    dtos.into_iter()
        .enumerate()
        .map(|(i, dto)| transponder_into_core(dto, &format!("{base_path}/transponders/{i}")))
        .collect()
}

/// Lower a ground terminal: station geometry (degrees in, per the frozen
/// convention) plus the ground RF chain through the re-validating
/// builders, plus the C8 scheduling-capacity fields (`antenna_count` via
/// `with_antenna_count`, `setup_s` / `teardown_s` via
/// `with_setup_teardown_s`; the DTO defaults `1` / `0.0` / `0.0`
/// preserve the pre-C8 behavior, and core validation bubbles for bad
/// values).
fn ground_terminal_into_core(
    dto: GroundTerminalDto,
    path: &str,
) -> Result<GroundTerminalSpec, CliError> {
    let station = GroundStationSpec::new(dto.station.id, dto.station.lat_deg, dto.station.lon_deg)
        .with_altitude(dto.station.alt_km)
        .with_min_elevation_deg(dto.station.min_elevation_deg)
        .with_body(dto.station.body, dto.station.body_radius_km);
    let antennas = antennas_into_core(dto.antennas, path)?;
    let transmitters = transmitters_into_core(dto.transmitters, path)?;
    let receivers = receivers_into_core(dto.receivers, path)?;
    // Every `with_*` builder re-validates the whole terminal (station
    // geometry included), so even an empty RF chain validates the station.
    GroundTerminalSpec::new(station)
        .with_antennas(antennas)
        .and_then(|t| t.with_transmitters(transmitters))
        .and_then(|t| t.with_receivers(receivers))
        .and_then(|t| t.with_antenna_count(dto.antenna_count))
        .and_then(|t| t.with_setup_teardown_s(dto.setup_s, dto.teardown_s))
        .map_err(|e| CliError::from(e).at(path))
}

/// Lower the spacecraft RF chain through the re-validating builders
/// (C5: including the transponder list — empty for pre-C5 specs, so
/// station-mode lowering is unchanged).
fn comms_subsystem_into_core(
    dto: CommsSubsystemDto,
    path: &str,
) -> Result<CommsSubsystem, CliError> {
    let antennas = antennas_into_core(dto.antennas, path)?;
    let transmitters = transmitters_into_core(dto.transmitters, path)?;
    let receivers = receivers_into_core(dto.receivers, path)?;
    let transponders = transponders_into_core(dto.transponders, path)?;
    CommsSubsystem::new()
        .with_antennas(antennas)
        .and_then(|s| s.with_transmitters(transmitters))
        .and_then(|s| s.with_receivers(receivers))
        .and_then(|s| s.with_transponders(transponders))
        .map_err(|e| CliError::from(e).at(path))
}

/// Lower a link direction (infallible string-enum mapping; FROZEN: uplink =
/// ground to space, downlink = space to ground).
fn direction_into_core(dto: &LinkDirectionDto) -> LinkDirection {
    match dto {
        LinkDirectionDto::Uplink => LinkDirection::Uplink,
        LinkDirectionDto::Downlink => LinkDirection::Downlink,
    }
}

/// Lower a rain polarization selector (infallible string-enum mapping).
fn rain_polarization_into_core(dto: RainPolarizationDto) -> RainPolarization {
    match dto {
        RainPolarizationDto::Horizontal => RainPolarization::Horizontal,
        RainPolarizationDto::Vertical => RainPolarization::Vertical,
        RainPolarizationDto::Circular => RainPolarization::Circular,
    }
}

/// Lower the optional RF propagation block (C3). An absent block and an
/// explicit `free_space_only` both give
/// [`RfPropagationConfig::FreeSpaceOnly`] (the C1/C2 free-space behavior,
/// bit-identically); `itu_analytic` maps its fields one-to-one.
///
/// Infallible by design: the numeric validation windows are core's job
/// (reached through `LinkBudgetRequest::validate` at run time and through
/// [`validate_rf_propagation`] at validate time), not duplicated here.
fn rf_propagation_into_core(dto: Option<RfPropagationDto>) -> RfPropagationConfig {
    match dto {
        None | Some(RfPropagationDto::FreeSpaceOnly) => RfPropagationConfig::FreeSpaceOnly,
        Some(RfPropagationDto::ItuAnalytic {
            water_vapor_density_g_m3,
            rain_rate_mm_h,
            rain_exceedance_percent,
            rain_height_km,
            rain_polarization,
        }) => RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3,
            rain_rate_mm_h,
            rain_exceedance_percent,
            rain_height_km,
            rain_polarization: rain_polarization_into_core(rain_polarization),
        },
    }
}

/// Structurally check the optional RF propagation block by lowering it and
/// running the core numeric-window validation
/// (`RfPropagationConfig::validate`) — cheap and `Context`-free, so
/// `validate` rejects bad configs up front. Returns the lowered config so
/// the caller can cross-check it against the resolved transmitter carrier
/// ([`validate_rf_carrier`]).
fn validate_rf_propagation(dto: Option<RfPropagationDto>) -> Result<RfPropagationConfig, CliError> {
    let config = rf_propagation_into_core(dto);
    config
        .validate()
        .map_err(|e| CliError::from(e).at("/spec/rf_propagation"))?;
    Ok(config)
}

/// Cross-check the lowered RF propagation config against a resolved
/// transmitter carrier frequency (core single source:
/// [`RfPropagationConfig::validate_carrier_frequency_hz`]), so `validate`
/// rejects e.g. a 94 GHz carrier under `itu_analytic` up front instead of
/// letting the run silently evaluate a flat-clamped model.
fn validate_rf_carrier(config: &RfPropagationConfig, carrier_hz: f64) -> Result<(), CliError> {
    config
        .validate_carrier_frequency_hz(carrier_hz)
        .map_err(|e| CliError::from(e).at("/spec/rf_propagation"))
}

/// Cross-check every DIRECTION-RESOLVED transmitting carrier against
/// the lowered RF propagation model's frequency-validity windows — the
/// ONE validate-time rule body shared by `comms-link-budget`,
/// `comms-contacts`, `comms-schedule`, and the network ground edges:
/// downlink resolves `transmitter` in each spacecraft chain, uplink in
/// each terminal (an unresolved name is NOT an error here — the
/// link-end resolution rules own that rejection). Carrier-window
/// errors re-anchor at `rf_path`; the defensive crosslink arm
/// (unreachable from JSON — `LinkDirectionDto` has only
/// uplink/downlink) says `{operation} link.direction must be 'uplink'
/// or 'downlink'` anchored at `direction_path` (labels and paths kept
/// byte-identical to the four pre-extraction copies).
#[expect(
    clippy::too_many_arguments,
    reason = "one parameter per per-surface anchor (operation label, direction pointer, RF pointer); the four frozen call shapes pin every argument"
)]
fn validate_direction_carrier(
    rf_config: &RfPropagationConfig,
    direction: LinkDirection,
    transmitter: &str,
    spacecraft: &[&CommsSubsystem],
    terminals: &[GroundTerminalSpec],
    operation: &str,
    direction_path: &str,
    rf_path: &str,
) -> Result<(), CliError> {
    match direction {
        LinkDirection::Downlink => {
            for comms in spacecraft {
                if let Some(tx) = comms.transmitter(transmitter) {
                    validate_rf_carrier(rf_config, tx.frequency_hz()).map_err(|e| e.at(rf_path))?;
                }
            }
        }
        LinkDirection::Uplink => {
            for terminal in terminals {
                if let Some(tx) = terminal.transmitter(transmitter) {
                    validate_rf_carrier(rf_config, tx.frequency_hz()).map_err(|e| e.at(rf_path))?;
                }
            }
        }
        LinkDirection::Crosslink => {
            return Err(CliError::validation(format!(
                "{operation} link.direction must be 'uplink' or 'downlink'"
            ))
            .at(direction_path));
        }
    }
    Ok(())
}

// ── Modem / Doppler lowering (C4) ────────────────────────────────────────────

/// Lower the modem block one-to-one onto the core [`ModemConfig`] /
/// [`AcmConfig`] and run the CORE `ModemConfig::validate` as the single
/// numeric source (symbol rate, ladder resolution against the embedded
/// `ModCodRegistry`, ladder order, ACM thresholds, policy dry run);
/// errors anchor at `path` (`/spec/modem` on the single-link
/// operations, the per-edge `/spec/edges/<k>/ground/modem` /
/// `/spec/edges/<k>/crosslink/modem` on the network surface).
fn modem_into_core(dto: ModemDto, path: &str) -> Result<ModemConfig, CliError> {
    let acm = match dto.acm {
        AcmDto::FixedModCod { modcod } => AcmConfig::FixedModCod { modcod_id: modcod },
        AcmDto::ThresholdHysteresis {
            up_threshold_db,
            down_threshold_db,
            initial_modcod,
        } => AcmConfig::ThresholdHysteresis {
            up_threshold_db,
            down_threshold_db,
            initial_modcod_id: initial_modcod,
        },
    };
    let config = ModemConfig {
        symbol_rate_hz: dto.symbol_rate_hz,
        modcod_ids: dto.modcods,
        acm,
    };
    config.validate().map_err(|e| CliError::from(e).at(path))?;
    Ok(config)
}

/// Lower the tracking-limits block onto the core modem
/// [`TrackingLimits`] and run its core `validate` (each present bound
/// finite and strictly positive, at least one present); errors anchor at
/// `/spec/tracking_limits`.
fn tracking_limits_into_core(dto: TrackingLimitsDto) -> Result<TrackingLimits, CliError> {
    let limits = TrackingLimits {
        max_abs_doppler_hz: dto.max_abs_doppler_hz,
        max_abs_doppler_rate_hz_s: dto.max_abs_doppler_rate_hz_s,
    };
    limits
        .validate()
        .map_err(|e| CliError::from(e).at("/spec/tracking_limits"))?;
    Ok(limits)
}

/// Lower the optional C9 attitude-telemetry block onto a shared
/// [`AttitudeSource`] (an [`Arc`], because station mode hands one clone
/// per terminal to the achieved contact search). Core is the SINGLE
/// validation source: channel lengths, strictly increasing times, unit
/// quaternions (within 1e-9), and the finite epoch all reject inside
/// [`TelemetryAttitudeSource::from_samples`] with field-naming messages;
/// errors anchor at `path` (`/spec/attitude` on both operations).
fn attitude_into_core(
    dto: AttitudeTelemetryDto,
    path: &str,
) -> Result<Arc<dyn AttitudeSource>, CliError> {
    let source = TelemetryAttitudeSource::from_samples(dto.times_s, dto.q_true_bi, dto.epoch_et_s)
        .map_err(|e| CliError::from(e).at(path))?;
    Ok(Arc::new(source))
}

/// Reject the C9 attitude block in relay mode (FROZEN v1 scope: the
/// relay ground legs are ideal-pointing). Both `run` and `validate` call
/// this BEFORE dispatching to the relay path.
fn validate_relay_attitude_rejection(dto: &CommsContactsDto) -> Result<(), CliError> {
    if dto.relay.is_some() && dto.attitude.is_some() {
        return Err(CliError::validation(
            "comms-contacts relay mode does not support attitude in v1; the relay ground legs \
             are frozen ideal-pointing",
        )
        .at("/spec/attitude"));
    }
    Ok(())
}

/// Check an explicit `central_mu_km3_s2` DTO value: it must be finite and
/// at least 0.0 (`0.0` = force-free); errors anchor at
/// `/spec/central_mu_km3_s2`.
fn validate_explicit_central_mu(mu_km3_s2: f64) -> Result<(), CliError> {
    if !mu_km3_s2.is_finite() || mu_km3_s2 < 0.0 {
        return Err(CliError::validation(format!(
            "central_mu_km3_s2 must be finite and >= 0 (0.0 = force-free), got {mu_km3_s2}"
        ))
        .at("/spec/central_mu_km3_s2"));
    }
    Ok(())
}

/// Resolve the two-body `mu` (km^3/s^2) for the analytic Doppler-rate
/// spacecraft acceleration. FROZEN precedence: (1) an explicit DTO value
/// (validated finite and at least 0.0); else (2) the scenario central
/// body looked up in the core `global_body_registry()`, taking its
/// `mu_km3_s2`; else (3) `0.0` — force-free, so the `doppler_rate_hz_s`
/// column carries only the station-rotation term.
fn resolve_central_mu(
    explicit_mu_km3_s2: Option<f64>,
    central_body: Option<&str>,
) -> Result<f64, CliError> {
    if let Some(mu_km3_s2) = explicit_mu_km3_s2 {
        validate_explicit_central_mu(mu_km3_s2)?;
        return Ok(mu_km3_s2);
    }
    Ok(central_body
        .and_then(|name| global_body_registry().get(name))
        .map_or(0.0, |body| body.mu_km3_s2))
}

// ── Link-selection structural checks ─────────────────────────────────────────

/// Enforce direction-based name resolution against the lowered specs:
/// downlink resolves the transmitter in the spacecraft subsystem and the
/// receiver in the ground terminal; uplink the reverse.
fn validate_link_ends(
    link: &LinkSelectionDto,
    direction: LinkDirection,
    terminal: &GroundTerminalSpec,
    spacecraft_comms: &CommsSubsystem,
) -> Result<(), CliError> {
    let (tx_resolved, rx_resolved, tx_end, rx_end) = match direction {
        LinkDirection::Downlink => (
            spacecraft_comms.transmitter(&link.transmitter).is_some(),
            terminal.receiver(&link.receiver).is_some(),
            "spacecraft_comms",
            "ground_terminal",
        ),
        LinkDirection::Uplink => (
            terminal.transmitter(&link.transmitter).is_some(),
            spacecraft_comms.receiver(&link.receiver).is_some(),
            "ground_terminal",
            "spacecraft_comms",
        ),
        // Defensive: LinkDirectionDto has only uplink/downlink, so this
        // arm is unreachable from JSON (crosslinks use the C5 relay
        // surface, not the single-terminal link operations).
        LinkDirection::Crosslink => {
            return Err(CliError::validation(
                "comms-contacts link.direction must be 'uplink' or 'downlink'",
            )
            .at("/spec/link/direction"));
        }
    };
    if !tx_resolved {
        return Err(CliError::validation(format!(
            "link transmitter '{}' does not resolve in {tx_end} (the transmitting end for \
             direction '{}')",
            link.transmitter,
            direction.as_str()
        ))
        .at("/spec/link/transmitter"));
    }
    if !rx_resolved {
        return Err(CliError::validation(format!(
            "link receiver '{}' does not resolve in {rx_end} (the receiving end for \
             direction '{}')",
            link.receiver,
            direction.as_str()
        ))
        .at("/spec/link/receiver"));
    }
    Ok(())
}

/// Enforce direction-based name resolution for the multi-terminal contact
/// search: the spacecraft-side element resolves once against
/// `spacecraft_comms`, while the ground-side element must resolve in EVERY
/// terminal (per-index error paths naming the element, the terminal's
/// station id, and the direction).
///
/// This deliberately does not reuse [`validate_link_ends`], which assumes
/// a single terminal and `/spec/ground_terminal`-anchored paths.
fn validate_contact_link_ends(
    link: &LinkSelectionDto,
    direction: LinkDirection,
    terminals: &[GroundTerminalSpec],
    spacecraft_comms: &CommsSubsystem,
) -> Result<(), CliError> {
    // Spacecraft end, checked once.
    let spacecraft_end_resolved = match direction {
        LinkDirection::Downlink => spacecraft_comms.transmitter(&link.transmitter).is_some(),
        LinkDirection::Uplink => spacecraft_comms.receiver(&link.receiver).is_some(),
        // Defensive: unreachable from JSON (LinkDirectionDto has only
        // uplink/downlink).
        LinkDirection::Crosslink => {
            return Err(CliError::validation(
                "comms-contacts link.direction must be 'uplink' or 'downlink'",
            )
            .at("/spec/link/direction"));
        }
    };
    if !spacecraft_end_resolved {
        let (what, name, end, path) = match direction {
            LinkDirection::Downlink => (
                "transmitter",
                &link.transmitter,
                "transmitting",
                "/spec/link/transmitter",
            ),
            LinkDirection::Uplink => (
                "receiver",
                &link.receiver,
                "receiving",
                "/spec/link/receiver",
            ),
            // Defensive: unreachable from JSON (LinkDirectionDto has only
            // uplink/downlink).
            LinkDirection::Crosslink => {
                return Err(CliError::validation(
                    "comms-contacts link.direction must be 'uplink' or 'downlink'",
                )
                .at("/spec/link/direction"));
            }
        };
        return Err(CliError::validation(format!(
            "link {what} '{name}' does not resolve in spacecraft_comms (the {end} end for \
             direction '{}')",
            direction.as_str()
        ))
        .at(path));
    }
    // Ground end, checked in every terminal.
    for (i, terminal) in terminals.iter().enumerate() {
        let (what, name, end, resolved) = match direction {
            LinkDirection::Downlink => (
                "receiver",
                &link.receiver,
                "receiving",
                terminal.receiver(&link.receiver).is_some(),
            ),
            LinkDirection::Uplink => (
                "transmitter",
                &link.transmitter,
                "transmitting",
                terminal.transmitter(&link.transmitter).is_some(),
            ),
            // Defensive: unreachable from JSON (LinkDirectionDto has only
            // uplink/downlink).
            LinkDirection::Crosslink => {
                return Err(CliError::validation(
                    "comms-contacts link.direction must be 'uplink' or 'downlink'",
                )
                .at("/spec/link/direction"));
            }
        };
        if !resolved {
            return Err(CliError::validation(format!(
                "link {what} '{name}' does not resolve in ground terminal '{}' (the {end} end \
                 for direction '{}')",
                terminal.station().id,
                direction.as_str()
            ))
            .at(&format!("/spec/ground_terminals/{i}")));
        }
    }
    Ok(())
}

/// Check a link's numeric rate parameters (finite, direction-agnostic
/// bounds) — the ONE rule body shared by the `link` selections and the
/// network crosslink edges: messages name `{label} bit_rate_bps` /
/// `{label} required_ebn0_db` and anchor at `{base}/bit_rate_bps` /
/// `{base}/required_ebn0_db`.
fn validate_link_rate_numbers(
    label: &str,
    bit_rate_bps: f64,
    required_ebn0_db: f64,
    base: &str,
) -> Result<(), CliError> {
    if !bit_rate_bps.is_finite() || bit_rate_bps <= 0.0 {
        return Err(CliError::validation(format!(
            "{label} bit_rate_bps must be finite and strictly positive, got {bit_rate_bps}"
        ))
        .at(&format!("{base}/bit_rate_bps")));
    }
    if !required_ebn0_db.is_finite() {
        return Err(CliError::validation(format!(
            "{label} required_ebn0_db must be finite, got {required_ebn0_db}"
        ))
        .at(&format!("{base}/required_ebn0_db")));
    }
    Ok(())
}

/// Check the link's numeric parameters (finite, direction-agnostic bounds).
fn validate_link_numbers(link: &LinkSelectionDto) -> Result<(), CliError> {
    validate_link_rate_numbers(
        "link",
        link.bit_rate_bps,
        link.required_ebn0_db,
        "/spec/link",
    )
}

/// Check the sampling parameters: strictly positive finite step and, when
/// present, a finite absolute time span with `start < end`.
fn validate_sampling(sample_step_s: f64, time_span_et_s: Option<[f64; 2]>) -> Result<(), CliError> {
    if !sample_step_s.is_finite() || sample_step_s <= 0.0 {
        return Err(CliError::validation(format!(
            "sample_step_s must be finite and strictly positive, got {sample_step_s}"
        ))
        .at("/spec/sample_step_s"));
    }
    if let Some([start, end]) = time_span_et_s
        && (!start.is_finite() || !end.is_finite() || start >= end)
    {
        return Err(CliError::validation(format!(
            "time_span_et_s must be finite with start < end, got [{start}, {end}]"
        ))
        .at("/spec/time_span_et_s"));
    }
    Ok(())
}

/// Check the closure threshold is finite (FROZEN margin rule: the link
/// closes iff `margin_db >= closure_threshold_db`).
fn validate_closure_threshold(closure_threshold_db: f64) -> Result<(), CliError> {
    if !closure_threshold_db.is_finite() {
        return Err(CliError::validation(format!(
            "closure_threshold_db must be finite, got {closure_threshold_db}"
        ))
        .at("/spec/closure_threshold_db"));
    }
    Ok(())
}

/// Reject duplicate station ids across the lowered ground terminals: every
/// contact and sample row is attributed solely by `station_id` (as is the
/// per-station summary in `build_comms_contacts_output`), so two terminals
/// sharing an id — e.g. both left at the `"station"` default — would make
/// the streamed rows for two physical sites silently indistinguishable.
fn validate_unique_station_ids(terminals: &[GroundTerminalSpec]) -> Result<(), CliError> {
    let mut seen = std::collections::HashSet::new();
    for terminal in terminals {
        let id = &terminal.station().id;
        if !seen.insert(id.clone()) {
            return Err(CliError::validation(format!(
                "duplicate ground terminal station id '{id}': contact/sample rows and the \
                 per-station summary are attributed by station id, so every terminal needs a \
                 unique one (set station.id explicitly)"
            ))
            .at("/spec/ground_terminals"));
        }
    }
    Ok(())
}

/// Describe the lowered ground terminals as grazing-guard endpoints and
/// reject `occlusion` / `line_of_sight` extra constraints whose blocking
/// sphere reaches a station on the same body (a zero-altitude station
/// against its own parent-body occluder sits exactly ON the sphere, which
/// silently empties or noise-fragments every contact window).
fn check_terminal_grazing(
    terminals: &[GroundTerminalSpec],
    extra_constraints: &[crate::dto::analysis::AccessConstraintDto],
) -> Result<(), CliError> {
    let grounded: Vec<GroundedEndpoint> = terminals
        .iter()
        .enumerate()
        .filter_map(|(i, terminal)| {
            let station = terminal.station();
            let id = BodyId::new(station.body_name.clone()).ok()?;
            Some(GroundedEndpoint {
                body_key: id.as_str().to_string(),
                radius_from_center_km: station.body_radius_km + station.alt_km,
                label: format!(
                    "/spec/ground_terminals/{i} (station '{}' on '{}' at alt_km {})",
                    station.id,
                    id.as_str(),
                    station.alt_km
                ),
            })
        })
        .collect();
    for (i, constraint) in extra_constraints.iter().enumerate() {
        check_grounded_endpoint_grazing(
            constraint,
            &grounded,
            &format!("/spec/extra_constraints/{i}"),
        )?;
    }
    Ok(())
}

// ── Relay mode (C5) ──────────────────────────────────────────────────────────

/// Mode exclusivity (C5): exactly one of `link` (station mode) / `relay`
/// (relay mode) must be present. Both present anchors at `/spec/link`;
/// neither anchors at `/spec`.
fn validate_mode_exclusivity(dto: &CommsContactsDto) -> Result<(), CliError> {
    match (&dto.link, &dto.relay) {
        (Some(_), Some(_)) => Err(CliError::validation(
            "provide exactly one of link or relay: both are present",
        )
        .at("/spec/link")),
        (None, None) => Err(CliError::validation(
            "provide exactly one of link or relay: neither is present",
        )
        .at("/spec")),
        _ => Ok(()),
    }
}

/// Reject the station-mode-only blocks in relay mode (v1): `modem`,
/// `tracking_limits`, and non-empty `extra_constraints`.
fn validate_relay_v1_rejections(dto: &CommsContactsDto) -> Result<(), CliError> {
    if dto.modem.is_some() {
        return Err(
            CliError::validation("modem is not supported in relay mode (v1)").at("/spec/modem"),
        );
    }
    if dto.tracking_limits.is_some() {
        return Err(
            CliError::validation("tracking_limits is not supported in relay mode (v1)")
                .at("/spec/tracking_limits"),
        );
    }
    if !dto.extra_constraints.is_empty() {
        return Err(
            CliError::validation("extra_constraints are not supported in relay mode (v1)")
                .at("/spec/extra_constraints"),
        );
    }
    Ok(())
}

/// Structural pre-checks on the relay block: at least 2 legs and exactly
/// one junction transponder per junction (the core `RelayPath`
/// re-validates both at run time).
fn validate_relay_structure(relay: &RelayDto) -> Result<(), CliError> {
    if relay.legs.len() < 2 {
        return Err(CliError::validation(format!(
            "relay mode requires at least 2 legs (a relay has at least one junction), got {}",
            relay.legs.len()
        ))
        .at("/spec/relay/legs"));
    }
    if relay.transponders.len() != relay.legs.len() - 1 {
        return Err(CliError::validation(format!(
            "relay mode with {} legs must name exactly {} junction transponders (one per \
             junction), got {}",
            relay.legs.len(),
            relay.legs.len() - 1,
            relay.transponders.len()
        ))
        .at("/spec/relay/transponders"));
    }
    Ok(())
}

/// End-kind label of a relay end (for junction sanity messages).
fn relay_end_kind(end: &RelayEndDto) -> &'static str {
    match end {
        RelayEndDto::Ground { .. } => "ground",
        RelayEndDto::Relay => "relay",
        RelayEndDto::User => "user",
    }
}

/// Compact end descriptor of a relay end for the leg rows:
/// `ground:<station-id>`, `relay`, or `user`.
fn relay_end_descriptor(end: &RelayEndDto) -> String {
    match end {
        RelayEndDto::Ground { station_id } => format!("ground:{station_id}"),
        RelayEndDto::Relay => "relay".to_string(),
        RelayEndDto::User => "user".to_string(),
    }
}

/// Structural end-kind sanity (validate-time mirror of the core
/// `RelayPath` junction rules, which need built `LinkSpec`s): no
/// ground-to-ground leg, and at junction `i` leg `i`'s receive end and
/// leg `i + 1`'s transmit end must be the SAME non-ground end kind (the
/// junction spacecraft).
fn validate_relay_junctions(relay: &RelayDto) -> Result<(), CliError> {
    for (i, leg) in relay.legs.iter().enumerate() {
        if matches!(leg.tx, RelayEndDto::Ground { .. })
            && matches!(leg.rx, RelayEndDto::Ground { .. })
        {
            return Err(CliError::validation(format!(
                "relay leg {i} has a ground end at both the transmit and receive ends: \
                 ground-to-ground legs are not supported"
            ))
            .at(&format!("/spec/relay/legs/{i}")));
        }
    }
    for (junction, pair) in relay.legs.windows(2).enumerate() {
        let rx_kind = relay_end_kind(&pair[0].rx);
        let tx_kind = relay_end_kind(&pair[1].tx);
        if rx_kind == "ground" {
            return Err(CliError::validation(format!(
                "relay junction {junction}: leg {junction}'s receive end must be a spacecraft \
                 end (relay or user), got ground"
            ))
            .at(&format!("/spec/relay/legs/{junction}/rx")));
        }
        if rx_kind != tx_kind {
            return Err(CliError::validation(format!(
                "relay junction {junction}: leg {junction}'s receive end kind '{rx_kind}' and \
                 leg {}'s transmit end kind '{tx_kind}' must be the same non-ground end kind \
                 (the junction spacecraft)",
                junction + 1
            ))
            .at(&format!("/spec/relay/legs/{}/tx", junction + 1)));
        }
    }
    Ok(())
}

/// Every `Ground` leg end's `station_id` must match a lowered ground
/// terminal (errors anchored at the offending end).
fn resolve_relay_ground_ends(
    relay: &RelayDto,
    terminals: &[GroundTerminalSpec],
) -> Result<(), CliError> {
    for (i, leg) in relay.legs.iter().enumerate() {
        for (end, side) in [(&leg.tx, "tx"), (&leg.rx, "rx")] {
            if let RelayEndDto::Ground { station_id } = end
                && !terminals.iter().any(|t| &t.station().id == station_id)
            {
                return Err(CliError::validation(format!(
                    "relay leg {i} {side} ground end station_id '{station_id}' does not match \
                     any ground terminal"
                ))
                .at(&format!("/spec/relay/legs/{i}/{side}")));
            }
        }
    }
    Ok(())
}

/// Whether any leg end references the `user` spacecraft.
fn relay_has_user_end(relay: &RelayDto) -> bool {
    relay
        .legs
        .iter()
        .any(|leg| matches!(leg.tx, RelayEndDto::User) || matches!(leg.rx, RelayEndDto::User))
}

/// Whether any leg end references the relay spacecraft.
fn relay_has_relay_end(relay: &RelayDto) -> bool {
    relay
        .legs
        .iter()
        .any(|leg| matches!(leg.tx, RelayEndDto::Relay) || matches!(leg.rx, RelayEndDto::Relay))
}

/// A `user` leg end requires BOTH `user_propagation` and `user_comms`.
fn validate_relay_user_blocks(relay: &RelayDto) -> Result<(), CliError> {
    if !relay_has_user_end(relay) {
        return Ok(());
    }
    if relay.user_propagation.is_none() {
        return Err(CliError::validation(
            "a relay leg references the user end, so user_propagation is required",
        )
        .at("/spec/relay/user_propagation"));
    }
    if relay.user_comms.is_none() {
        return Err(CliError::validation(
            "a relay leg references the user end, so user_comms is required",
        )
        .at("/spec/relay/user_comms"));
    }
    Ok(())
}

/// Lower the relay occluder body keys and resolve them against the
/// global body registry, so an unknown body is a loud rejection on BOTH
/// the run and validate paths — even for relay paths with no crosslink
/// leg, which never forward occluders to a per-leg sub-request.
/// Delegates to the parameterized [`occluders_into_core`] with the
/// relay anchor (`/spec/relay/occluders`, per-index sub-paths).
fn relay_occluders_into_core(occluders: &[String]) -> Result<Vec<BodyId>, CliError> {
    occluders_into_core(occluders, "/spec/relay/occluders")
}

/// Lower the user `propagation` block and run it (the second spacecraft
/// of a relay path). Delegates to the parameterized
/// [`propagate_network_trajectory`] with lowering errors anchored at
/// `/spec/relay/user_propagation`.
fn propagate_user_trajectory(
    dto: AnalysisPropagationDto,
    ctx: Context<'_>,
) -> Result<(Trajectory, Validated<ScenarioSpec>), CliError> {
    propagate_network_trajectory(dto, "/spec/relay/user_propagation", ctx)
}

/// Lower one relay leg end onto a core [`LinkEnd`]: `Ground` clones the
/// matched terminal, `Relay` the relay trajectory/chain, `User` the user
/// pair. The ground/user resolutions were checked up front
/// ([`resolve_relay_ground_ends`] / [`validate_relay_user_blocks`]);
/// failures here are defensive.
fn relay_end_into_core(
    end: &RelayEndDto,
    leg_index: usize,
    side: &str,
    terminals: &[GroundTerminalSpec],
    relay_trajectory: &Trajectory,
    relay_comms: &CommsSubsystem,
    user: Option<&(Trajectory, CommsSubsystem)>,
) -> Result<LinkEnd, CliError> {
    match end {
        RelayEndDto::Ground { station_id } => {
            let terminal = terminals
                .iter()
                .find(|t| &t.station().id == station_id)
                .ok_or_else(|| {
                    CliError::validation(format!(
                        "relay leg {leg_index} {side} ground end station_id '{station_id}' does \
                         not match any ground terminal"
                    ))
                    .at(&format!("/spec/relay/legs/{leg_index}/{side}"))
                })?;
            Ok(LinkEnd::GroundTerminal {
                terminal: terminal.clone(),
            })
        }
        RelayEndDto::Relay => Ok(LinkEnd::SpacecraftAntenna {
            trajectory: relay_trajectory.clone(),
            comms: relay_comms.clone(),
        }),
        RelayEndDto::User => {
            let (trajectory, comms) = user.ok_or_else(|| {
                CliError::validation(
                    "a relay leg references the user end, so user_propagation and user_comms \
                     are required",
                )
                .at("/spec/relay/user_propagation")
            })?;
            Ok(LinkEnd::SpacecraftAntenna {
                trajectory: trajectory.clone(),
                comms: comms.clone(),
            })
        }
    }
}

/// Deserialize-free relay-mode runner (C5): called by
/// [`run_comms_contacts`] once mode exclusivity has selected relay mode.
///
/// Order: v1 rejections and structural pre-checks first (all
/// `ErrorKind::Validation` with json-pointer paths), then the chain/
/// terminal lowering, then the relay (main) propagation — the main
/// `propagation` block IS the relay spacecraft — plus the user
/// propagation when any leg references `user`; one core [`LinkSpec`] per
/// leg (`rf_propagation` on ground legs only, crosslink legs frozen
/// `FreeSpaceOnly`, `modem` `None`), assembled into a [`RelayPath`] and
/// dispatched to [`RelayContactService`].
fn run_comms_contacts_relay(
    mut dto: CommsContactsDto,
    ctx: Context<'_>,
) -> Result<OperationOutput, CliError> {
    let relay = dto
        .relay
        .take()
        .ok_or_else(|| CliError::validation("relay block is required in relay mode").at("/spec"))?;

    // (1) v1 rejections and structural pre-checks FIRST — including the
    //     end-kind junction sanity: run must reject everything validate
    //     rejects (a mis-joined path whose junction subsystems happen to
    //     be JSON-identical would otherwise pass the core RelayPath
    //     equality proxy and compute physically meaningless windows).
    validate_relay_v1_rejections(&dto)?;
    validate_relay_structure(&relay)?;
    validate_relay_junctions(&relay)?;

    // (2) Lower the terminals and the relay spacecraft chain.
    let terminals: Vec<GroundTerminalSpec> = dto
        .ground_terminals
        .into_iter()
        .enumerate()
        .map(|(i, t)| ground_terminal_into_core(t, &format!("/spec/ground_terminals/{i}")))
        .collect::<Result<_, _>>()?;
    validate_unique_station_ids(&terminals)?;
    let spacecraft_comms =
        comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;

    // (3) Structural relay resolutions: ground ends, user blocks,
    //     occluders; shared numeric checks.
    resolve_relay_ground_ends(&relay, &terminals)?;
    validate_relay_user_blocks(&relay)?;
    let occluders = relay_occluders_into_core(&relay.occluders)?;
    let rf_propagation = rf_propagation_into_core(dto.rf_propagation);
    validate_closure_threshold(dto.closure_threshold_db)?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;

    // (4) Propagate the relay spacecraft (the main propagation block IS
    //     the relay) and resolve the central mu with the FROZEN
    //     precedence (explicit DTO value, else the RELAY scenario central
    //     body's registry mu, else 0.0).
    let (relay_trajectory, scenario) = propagate_trajectory(dto.propagation, ctx)?;
    let central: Option<String> = scenario
        .central_body()
        .map(|body| body.as_str().to_string());
    drop(scenario);
    let central_mu_km3_s2 = resolve_central_mu(dto.central_mu_km3_s2, central.as_deref())?;

    // (5) The user spacecraft, when any leg references it.
    let user: Option<(Trajectory, CommsSubsystem)> = if relay_has_user_end(&relay) {
        // Presence of both blocks was checked by
        // `validate_relay_user_blocks`; the unwraps here are defensive.
        let user_propagation = relay.user_propagation.clone().ok_or_else(|| {
            CliError::validation("user_propagation is required").at("/spec/relay/user_propagation")
        })?;
        let (user_trajectory, user_scenario) = propagate_user_trajectory(user_propagation, ctx)?;
        drop(user_scenario);
        let user_comms_dto = relay.user_comms.clone().ok_or_else(|| {
            CliError::validation("user_comms is required").at("/spec/relay/user_comms")
        })?;
        let user_comms = comms_subsystem_into_core(user_comms_dto, "/spec/relay/user_comms")?;
        Some((user_trajectory, user_comms))
    } else {
        None
    };

    // (6) Time span: an explicit window wins; otherwise the intersection
    //     of the absolute spans of every DISTINCT trajectory used by the
    //     legs (max of starts, min of ends).
    let time_span = match dto.time_span_et_s {
        Some([start, end]) => (start, end),
        None => {
            let mut span: Option<(f64, f64)> = None;
            let mut fold = |candidate: (f64, f64)| {
                span = Some(match span {
                    None => candidate,
                    Some((start, end)) => (start.max(candidate.0), end.min(candidate.1)),
                });
            };
            if relay_has_relay_end(&relay) {
                fold(absolute_trajectory_span(&relay_trajectory)?);
            }
            if let Some((user_trajectory, _)) = &user {
                fold(absolute_trajectory_span(user_trajectory)?);
            }
            let Some((start, end)) = span else {
                // Unreachable past the junction rules (every junction end
                // is a spacecraft), but never panic in transport code.
                return Err(CliError::validation(
                    "relay legs reference no spacecraft end; cannot derive a time span",
                )
                .at("/spec/relay/legs"));
            };
            if start >= end {
                return Err(CliError::validation(format!(
                    "derived relay time span [{start}, {end}] is empty: the leg trajectories do \
                     not overlap; set time_span_et_s explicitly"
                ))
                .at("/spec/time_span_et_s"));
            }
            (start, end)
        }
    };

    // (7) One core LinkSpec per leg. FROZEN v1 rules: the shared
    //     end-to-end bit_rate_bps / required_ebn0_db pair is copied into
    //     every leg; `rf_propagation` applies to ground-ended legs only
    //     (crosslink legs are FreeSpaceOnly); modem stays None.
    let mut leg_specs: Vec<LinkSpec> = Vec::with_capacity(relay.legs.len());
    for (i, leg) in relay.legs.iter().enumerate() {
        let tx = relay_end_into_core(
            &leg.tx,
            i,
            "tx",
            &terminals,
            &relay_trajectory,
            &spacecraft_comms,
            user.as_ref(),
        )?;
        let rx = relay_end_into_core(
            &leg.rx,
            i,
            "rx",
            &terminals,
            &relay_trajectory,
            &spacecraft_comms,
            user.as_ref(),
        )?;
        let ground_ended = matches!(leg.tx, RelayEndDto::Ground { .. })
            || matches!(leg.rx, RelayEndDto::Ground { .. });
        leg_specs.push(LinkSpec {
            tx,
            transmitter: leg.transmitter.clone(),
            rx,
            receiver: leg.receiver.clone(),
            bit_rate_bps: relay.bit_rate_bps,
            required_ebn0_db: relay.required_ebn0_db,
            rf_propagation: if ground_ended {
                rf_propagation
            } else {
                RfPropagationConfig::FreeSpaceOnly
            },
            modem: None,
        });
    }

    // (8) Assemble, validate (the core RelayPath junction/transponder/
    //     translation rules), and run.
    let path = RelayPath::new(leg_specs, relay.transponders.clone())
        .map_err(|e| CliError::from(e).at("/spec/relay"))?;
    let request = RelayContactRequest {
        path,
        occluders,
        skimming_altitude_km: relay.skimming_altitude_km,
        closure_threshold_db: dto.closure_threshold_db,
        time_span,
        sample_step_s: dto.sample_step_s,
        central_mu_km3_s2,
        access_config: access_config_into_core(dto.config.clone()),
    };
    let result = RelayContactService::compute(request, ctx).map_err(CliError::from)?;
    build_relay_contacts_output(&relay.legs, &result)
}

/// Cheap structural validate-time mirror of [`run_comms_contacts_relay`]
/// (no `Context`, no propagation): mode-internal v1 rejections,
/// leg/transponder counts, end-kind junction sanity (no ground-to-ground
/// leg; junction ends the same non-ground kind — `run` performs the SAME
/// check in its step (1)), station-id resolution against the lowered
/// terminals, user-block presence, occluder `BodyId` lowering plus
/// registry resolution, the shared numeric checks, and the structural
/// constructor lowering of both propagation blocks and both RF chains.
///
/// It CANNOT build a [`LinkSpec`] or [`RelayPath`] — those carry
/// propagated trajectories — so transmitter/receiver resolution on the
/// leg ends, transponder wiring, carrier translation consistency, and
/// the carrier/RF-window cross-check are core checks reached only at run
/// time (`run` repeats every check here implicitly).
fn validate_comms_contacts_relay(mut dto: CommsContactsDto) -> Result<(), CliError> {
    let relay = dto
        .relay
        .take()
        .ok_or_else(|| CliError::validation("relay block is required in relay mode").at("/spec"))?;
    validate_relay_v1_rejections(&dto)?;
    validate_relay_structure(&relay)?;
    validate_relay_junctions(&relay)?;
    let terminals: Vec<GroundTerminalSpec> = dto
        .ground_terminals
        .into_iter()
        .enumerate()
        .map(|(i, t)| ground_terminal_into_core(t, &format!("/spec/ground_terminals/{i}")))
        .collect::<Result<_, _>>()?;
    validate_unique_station_ids(&terminals)?;
    comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
    resolve_relay_ground_ends(&relay, &terminals)?;
    validate_relay_user_blocks(&relay)?;
    relay_occluders_into_core(&relay.occluders)?;
    validate_closure_threshold(dto.closure_threshold_db)?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    // The RF numeric windows are Context-free; the carrier cross-check
    // needs resolved leg ends and stays a run-time core check.
    validate_rf_propagation(dto.rf_propagation)?;
    if let Some(mu_km3_s2) = dto.central_mu_km3_s2 {
        validate_explicit_central_mu(mu_km3_s2)?;
    }
    if let Some(user_comms) = relay.user_comms {
        comms_subsystem_into_core(user_comms, "/spec/relay/user_comms")?;
    }
    if let Some(user_propagation) = relay.user_propagation {
        analysis_propagation_into_core(user_propagation, "/spec/relay/user_propagation")?;
    }
    // Lower the scenario / options / spacecraft / state constructors of
    // the relay (main) propagation block.
    analysis_propagation_into_core(dto.propagation, "/spec/propagation")?;
    Ok(())
}

// ── Output shaping ───────────────────────────────────────────────────────────

/// Flat per-sample mirror of [`LinkBudgetSamplePoint`]: topocentric geometry,
/// the C4 Doppler/modem columns, plus the full dB chain. One ndjson row per
/// evaluated instant.
///
/// The two modem columns serialize as EXPLICIT nulls when the modem block
/// is absent (no `skip_serializing_if`): rows stay self-describing with a
/// fixed column set — a deliberate contrast with the `max_elevation_rad`
/// contact-window field, which omits its key when absent.
#[derive(Debug, Serialize)]
pub struct LinkBudgetRowDto {
    /// Sample time, absolute TDB seconds past J2000.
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
    /// Doppler rate `d(f_rx - f_tx)/dt`, Hz/s (the exact analytic time
    /// derivative of the shift).
    pub doppler_rate_hz_s: f64,
    /// MODCOD table id selected at this instant; null when the modem
    /// block is absent.
    pub selected_modcod: Option<String>,
    /// Achieved information rate `rate * (1 - FER)`, bit/s; null when the
    /// modem block is absent.
    pub achieved_info_rate_bps: Option<f64>,
    /// Whether the sample sits at or above the station's minimum
    /// elevation mask (below it the link can never count as closed).
    pub above_min_elevation: bool,
    /// Transmit power, dBW.
    pub tx_power_dbw: f64,
    /// Transmit line loss, dB.
    pub tx_line_loss_db: f64,
    /// Transmit antenna gain at the sample angle, dBi.
    pub tx_gain_dbi: f64,
    /// Effective isotropic radiated power, dBW.
    pub eirp_dbw: f64,
    /// Free-space path loss, dB.
    pub fspl_db: f64,
    /// Atmospheric loss, dB.
    pub atmospheric_db: f64,
    /// Polarization mismatch loss, dB.
    pub polarization_db: f64,
    /// Receive antenna gain at the sample angle, dBi.
    pub rx_gain_dbi: f64,
    /// Receive line loss, dB.
    pub rx_line_loss_db: f64,
    /// Receive figure of merit G/T, dB/K.
    pub g_over_t_db_k: f64,
    /// Carrier-to-noise-density ratio, dB-Hz.
    pub cn0_dbhz: f64,
    /// Achieved Eb/N0, dB.
    pub ebn0_db: f64,
    /// Required Eb/N0, dB (echoed input).
    pub required_ebn0_db: f64,
    /// `margin_db = achieved - required` (FROZEN sign).
    pub margin_db: f64,
}

fn link_budget_row(sample: &LinkBudgetSamplePoint) -> LinkBudgetRowDto {
    let b = &sample.breakdown;
    LinkBudgetRowDto {
        t_et_s: sample.t_et_s,
        azimuth_rad: sample.azimuth_rad,
        elevation_rad: sample.elevation_rad,
        range_km: sample.range_km,
        range_rate_km_s: sample.range_rate_km_s,
        doppler_hz: sample.doppler_hz,
        doppler_rate_hz_s: sample.doppler_rate_hz_s,
        selected_modcod: sample.selected_modcod.map(str::to_string),
        achieved_info_rate_bps: sample.achieved_info_rate_bps,
        above_min_elevation: sample.above_min_elevation,
        tx_power_dbw: b.tx_power_dbw,
        tx_line_loss_db: b.tx_line_loss_db,
        tx_gain_dbi: b.tx_gain_dbi,
        eirp_dbw: b.eirp_dbw,
        fspl_db: b.fspl_db,
        atmospheric_db: b.atmospheric_db,
        polarization_db: b.polarization_db,
        rx_gain_dbi: b.rx_gain_dbi,
        rx_line_loss_db: b.rx_line_loss_db,
        g_over_t_db_k: b.g_over_t_db_k,
        cn0_dbhz: b.cn0_dbhz,
        ebn0_db: b.ebn0_db,
        required_ebn0_db: b.required_ebn0_db,
        margin_db: b.margin_db,
    }
}

/// Build the `comms-link-budget` output. Each evaluated sample becomes an
/// ndjson row; the top-level json carries only counts and the margin summary
/// (no duplicated row vector), mirroring `build_access_output`.
///
/// The margin summary covers only samples at or above the station's
/// elevation mask (below-mask geometry — including through-the-planet
/// lines of sight — is physically meaningless for the free-space chain);
/// when the pass never rises above the mask both margin fields are null.
fn build_link_budget_output(
    direction: LinkDirection,
    modem_enabled: bool,
    series: &LinkBudgetSeries,
) -> Result<OperationOutput, CliError> {
    let rows: Vec<Value> = series
        .samples
        .iter()
        .map(|s| serde_json::to_value(link_budget_row(s)).map_err(CliError::from))
        .collect::<Result<_, _>>()?;
    let visible_sample_count = series.visible_sample_count();
    // Single home for the above-mask margin fold: the core
    // `LinkBudgetSeries::margin_summary_db` (None = no visible sample).
    let (min_margin_db, max_margin_db) = match series.margin_summary_db() {
        Some((lo, hi)) => (json!(lo), json!(hi)),
        None => (Value::Null, Value::Null),
    };
    let json = json!({
        "ok": true,
        "operation": "comms-link-budget",
        "direction": direction.as_str(),
        "modem_enabled": modem_enabled,
        "sample_count": series.len(),
        "visible_sample_count": visible_sample_count,
        "closed_sample_count": series.closed_sample_count(),
        "min_margin_db": min_margin_db,
        "max_margin_db": max_margin_db,
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// One RF-feasible contact window (`kind = "contact"`), tagged with the
/// terminal's station id. Mirror of the access engine's [`AccessWindow`];
/// one ndjson row per Brent-refined window.
#[derive(Debug, Serialize)]
pub struct ContactRowDto {
    /// Row discriminator, always `"contact"`.
    pub kind: String,
    /// Station id of the terminal this contact belongs to.
    pub station_id: String,
    /// Window start epoch (TDB seconds past J2000).
    pub start_epoch_et_s: f64,
    /// Window end epoch (TDB seconds past J2000).
    pub end_epoch_et_s: f64,
    /// Window duration (seconds).
    pub duration_s: f64,
    /// Epoch of closest approach within the window (TDB seconds past J2000).
    pub tca_epoch_et_s: f64,
    /// Slant range at closest approach (km).
    pub tca_range_km: f64,
    /// Maximum observed elevation over the window (radians), when populated.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_elevation_rad: Option<f64>,
}

/// One evaluated contact instant (`kind = "sample"`), tagged with the
/// terminal's station id. Mirror of [`ContactSamplePoint`]: topocentric
/// geometry, the C4 Doppler/modem columns, the C9 pointing columns, and
/// the link margin.
///
/// The two modem columns serialize as EXPLICIT nulls when the modem block
/// is absent (no `skip_serializing_if`): rows stay self-describing with a
/// fixed column set — a deliberate contrast with the `max_elevation_rad`
/// contact-window field, which omits its key when absent. The two C9
/// pointing columns (`off_boresight_rad`, `pointing_loss_db`) follow the
/// same explicit-null precedent when the attitude block is absent.
#[derive(Debug, Serialize)]
pub struct ContactSampleRowDto {
    /// Row discriminator, always `"sample"`.
    pub kind: String,
    /// Station id of the terminal this sample belongs to.
    pub station_id: String,
    /// Sample time, absolute TDB seconds past J2000.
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
    /// Doppler rate `d(f_rx - f_tx)/dt`, Hz/s (the exact analytic time
    /// derivative of the shift).
    pub doppler_rate_hz_s: f64,
    /// MODCOD table id selected at this instant; null when the modem
    /// block is absent.
    pub selected_modcod: Option<String>,
    /// Achieved information rate `rate * (1 - FER)`, bit/s; null when the
    /// modem block is absent.
    pub achieved_info_rate_bps: Option<f64>,
    /// `margin_db = achieved - required` (FROZEN sign).
    pub margin_db: f64,
    /// Atmospheric loss, dB (elevation and frequency dependent; 0.0 under
    /// `free_space_only`).
    pub atmospheric_db: f64,
    /// Spacecraft-antenna off-boresight angle, rad (C9); null when the
    /// run carried no attitude block (ideal pointing — the pre-C9
    /// behavior).
    pub off_boresight_rad: Option<f64>,
    /// Pointing loss applied at this instant, dB (C9); null when the run
    /// carried no attitude block.
    pub pointing_loss_db: Option<f64>,
    /// Whether the sample sits at or above the station's minimum
    /// elevation mask (below it the free-space margin is physically
    /// meaningless — e.g. through-the-planet geometry — and the link can
    /// never count as closed), mirroring the C1 link-budget rows.
    pub above_min_elevation: bool,
}

fn contact_row(station_id: &str, w: &AccessWindow) -> ContactRowDto {
    ContactRowDto {
        kind: "contact".to_string(),
        station_id: station_id.to_string(),
        start_epoch_et_s: w.start_epoch_et,
        end_epoch_et_s: w.end_epoch_et,
        duration_s: w.duration_s,
        tca_epoch_et_s: w.tca_epoch_et,
        tca_range_km: w.tca_range_km,
        max_elevation_rad: w.max_elevation_rad,
    }
}

fn contact_sample_row(station_id: &str, s: &ContactSamplePoint) -> ContactSampleRowDto {
    ContactSampleRowDto {
        kind: "sample".to_string(),
        station_id: station_id.to_string(),
        t_et_s: s.t_et_s,
        azimuth_rad: s.azimuth_rad,
        elevation_rad: s.elevation_rad,
        range_km: s.range_km,
        range_rate_km_s: s.range_rate_km_s,
        doppler_hz: s.doppler_hz,
        doppler_rate_hz_s: s.doppler_rate_hz_s,
        selected_modcod: s.selected_modcod.map(str::to_string),
        achieved_info_rate_bps: s.achieved_info_rate_bps,
        margin_db: s.margin_db,
        atmospheric_db: s.atmospheric_db,
        off_boresight_rad: s.off_boresight_rad,
        pointing_loss_db: s.pointing_loss_db,
        above_min_elevation: s.above_min_elevation,
    }
}

/// One ideal-pointing contact window of an attitude-enabled run
/// (`kind = "geometric_contact"`): the exact [`ContactRowDto`] field set
/// with the `kind` discriminator swapped. Only emitted when the run
/// carried an attitude block.
fn geometric_contact_row(station_id: &str, w: &AccessWindow) -> ContactRowDto {
    ContactRowDto {
        kind: "geometric_contact".to_string(),
        ..contact_row(station_id, w)
    }
}

/// One interval of geometric contact lost to pointing
/// (`kind = "lost_interval"`), from the achieved-vs-geometric report's
/// set difference (strictly positive length only, time order). Only
/// emitted when the run carried an attitude block.
#[derive(Debug, Serialize)]
pub struct LostIntervalRowDto {
    /// Row discriminator, always `"lost_interval"`.
    pub kind: String,
    /// Station id of the terminal this lost interval belongs to.
    pub station_id: String,
    /// Interval start epoch (TDB seconds past J2000).
    pub start_epoch_et_s: f64,
    /// Interval end epoch (TDB seconds past J2000).
    pub end_epoch_et_s: f64,
    /// Interval duration (seconds).
    pub duration_s: f64,
}

/// The C9 attitude-comparison block of one station: the ideal-pointing
/// GEOMETRIC windows (the `attitude: None` baseline run) plus the
/// [`achieved_vs_geometric`] report pairing the attitude-driven windows
/// against them.
struct StationAttitudeReport {
    /// Ideal-pointing contact windows, in window order.
    geometric_windows: Vec<AccessWindow>,
    /// Report over `geometric_windows` vs the achieved windows.
    report: AchievedContactReport,
}

/// Per-station input to [`build_comms_contacts_output`]: the station id,
/// the contact result whose windows and samples the rows ALWAYS carry
/// (the ACHIEVED attitude-driven result when the run carried an attitude
/// block; the plain single-run result otherwise), and the optional C9
/// attitude-comparison block (present iff attitude was enabled).
struct StationContactData {
    station_id: String,
    result: ContactResult,
    attitude: Option<StationAttitudeReport>,
}

/// Build the `comms-contacts` output from the per-terminal results (input
/// order preserved). Row order: for each terminal, all contact rows
/// (window order), then — attitude-enabled runs only — all
/// `geometric_contact` rows (window order) and all `lost_interval` rows
/// (time order), then all sample rows (time order); the `kind` field
/// discriminates. Contact and sample rows ALWAYS carry the achieved
/// (attitude-driven) result. The top-level json carries only counts, the
/// `attitude_enabled` flag, and the per-station summary (no duplicated
/// row vectors), mirroring `build_access_output`; the top-level
/// `contact_count` / `sample_count` stay achieved-only. When attitude is
/// enabled, each per-station summary gains `geometric_contact_count`,
/// `geometric_total_duration_s`, `achieved_total_duration_s`,
/// `efficiency`, and the `degraded_count` / `lost_count` pair-status
/// counts from the report.
fn build_comms_contacts_output(
    direction: LinkDirection,
    modem_enabled: bool,
    tracking_limits_enabled: bool,
    attitude_enabled: bool,
    station_results: &[StationContactData],
) -> Result<OperationOutput, CliError> {
    let mut rows: Vec<Value> = Vec::new();
    let mut stations: Vec<Value> = Vec::with_capacity(station_results.len());
    let mut contact_count = 0usize;
    let mut sample_count = 0usize;
    for station in station_results {
        let station_id = &station.station_id;
        let result = &station.result;
        for window in &result.windows {
            rows.push(
                serde_json::to_value(contact_row(station_id, window)).map_err(CliError::from)?,
            );
        }
        if let Some(attitude) = &station.attitude {
            for window in &attitude.geometric_windows {
                rows.push(
                    serde_json::to_value(geometric_contact_row(station_id, window))
                        .map_err(CliError::from)?,
                );
            }
            for &(start_et_s, end_et_s) in &attitude.report.lost_intervals {
                rows.push(
                    serde_json::to_value(LostIntervalRowDto {
                        kind: "lost_interval".to_string(),
                        station_id: station_id.clone(),
                        start_epoch_et_s: start_et_s,
                        end_epoch_et_s: end_et_s,
                        duration_s: end_et_s - start_et_s,
                    })
                    .map_err(CliError::from)?,
                );
            }
        }
        for sample in &result.series {
            rows.push(
                serde_json::to_value(contact_sample_row(station_id, sample))
                    .map_err(CliError::from)?,
            );
        }
        contact_count += result.windows.len();
        sample_count += result.series.len();
        let total_contact_duration_s: f64 = result.windows.iter().map(|w| w.duration_s).sum();
        let mut summary = json!({
            "station_id": station_id,
            "contact_count": result.windows.len(),
            "total_contact_duration_s": total_contact_duration_s,
        });
        if let Some(attitude) = &station.attitude {
            let report = &attitude.report;
            let degraded_count = report
                .pairs
                .iter()
                .filter(|p| p.status == PairStatus::Degraded)
                .count();
            let lost_count = report
                .pairs
                .iter()
                .filter(|p| p.status == PairStatus::Lost)
                .count();
            let entries = summary
                .as_object_mut()
                .expect("the station summary literal is an object");
            entries.insert(
                "geometric_contact_count".to_string(),
                json!(attitude.geometric_windows.len()),
            );
            entries.insert(
                "geometric_total_duration_s".to_string(),
                json!(report.geometric_total_s),
            );
            entries.insert(
                "achieved_total_duration_s".to_string(),
                json!(report.achieved_total_s),
            );
            entries.insert("efficiency".to_string(), json!(report.efficiency));
            entries.insert("degraded_count".to_string(), json!(degraded_count));
            entries.insert("lost_count".to_string(), json!(lost_count));
        }
        stations.push(summary);
    }
    let json = json!({
        "ok": true,
        "operation": "comms-contacts",
        "direction": direction.as_str(),
        "modem_enabled": modem_enabled,
        "tracking_limits_enabled": tracking_limits_enabled,
        "attitude_enabled": attitude_enabled,
        "station_count": station_results.len(),
        "contact_count": contact_count,
        "sample_count": sample_count,
        "stations": stations,
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// One per-leg contact window of a relay run (`kind = "leg_contact"`),
/// tagged with the leg index and the compact end descriptors
/// (`ground:<station-id>`, `relay`, `user`). Ground-leg windows carry the
/// C2 max-elevation enrichment; crosslink windows never populate it, and
/// the absent value omits the key (mirroring `ContactRowDto`).
#[derive(Debug, Serialize)]
pub struct RelayLegContactRowDto {
    /// Row discriminator, always `"leg_contact"`.
    pub kind: String,
    /// Index of the leg in signal order.
    pub leg_index: usize,
    /// Compact transmit-end descriptor.
    pub tx: String,
    /// Compact receive-end descriptor.
    pub rx: String,
    /// Window start epoch (TDB seconds past J2000).
    pub start_epoch_et_s: f64,
    /// Window end epoch (TDB seconds past J2000).
    pub end_epoch_et_s: f64,
    /// Window duration (seconds).
    pub duration_s: f64,
    /// Epoch of closest approach within the window (TDB seconds past
    /// J2000).
    pub tca_epoch_et_s: f64,
    /// Slant range at closest approach (km).
    pub tca_range_km: f64,
    /// Maximum observed elevation over the window (radians), when
    /// populated (ground legs only).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_elevation_rad: Option<f64>,
}

/// One evaluated per-leg sample of a relay run (`kind = "leg_sample"`).
///
/// Fixed self-describing column set (the C4 explicit-null precedent):
/// the ground-leg columns (`azimuth_rad`, `elevation_rad`,
/// `above_min_elevation`, `atmospheric_db`) serialize as EXPLICIT nulls
/// on crosslink legs, and the crosslink column (`occluded`) as an
/// EXPLICIT null on ground legs — every `leg_sample` row carries the
/// same keys regardless of leg kind. Modem columns are deliberately
/// absent: relay legs carry no modem (frozen v1).
#[derive(Debug, Serialize)]
pub struct RelayLegSampleRowDto {
    /// Row discriminator, always `"leg_sample"`.
    pub kind: String,
    /// Index of the leg in signal order.
    pub leg_index: usize,
    /// Sample time, absolute TDB seconds past J2000.
    pub t_et_s: f64,
    /// Azimuth from North toward East, rad, in `[0, 2*pi)`; null on
    /// crosslink legs.
    pub azimuth_rad: Option<f64>,
    /// Elevation above the station's local horizon, rad; null on
    /// crosslink legs.
    pub elevation_rad: Option<f64>,
    /// Whether the sample sits at or above the station's minimum
    /// elevation mask; null on crosslink legs.
    pub above_min_elevation: Option<bool>,
    /// Atmospheric loss, dB; null on crosslink legs (frozen
    /// `FreeSpaceOnly`).
    pub atmospheric_db: Option<f64>,
    /// Whether an occluder blocks the line of sight; null on ground legs.
    pub occluded: Option<bool>,
    /// Slant range, km.
    pub range_km: f64,
    /// Range rate, km/s (FROZEN sign: positive = opening).
    pub range_rate_km_s: f64,
    /// First-order Doppler shift `f_rx - f_tx`, Hz.
    pub doppler_hz: f64,
    /// Doppler rate `d(f_rx - f_tx)/dt`, Hz/s.
    pub doppler_rate_hz_s: f64,
    /// Per-leg `margin_db = achieved - required` (FROZEN sign).
    pub margin_db: f64,
}

/// One end-to-end relay window (`kind = "path_contact"`): the per-leg
/// window intersection gated on the composed end-to-end margin (the
/// frozen closure rule applied end to end — every instant inside the
/// window closes). NO tca fields — the tca of an intersected interval
/// is meaningless (the interval inherits stale a-side values in core,
/// which are deliberately not surfaced).
#[derive(Debug, Serialize)]
pub struct RelayPathContactRowDto {
    /// Row discriminator, always `"path_contact"`.
    pub kind: String,
    /// Window start epoch (TDB seconds past J2000).
    pub start_epoch_et_s: f64,
    /// Window end epoch (TDB seconds past J2000).
    pub end_epoch_et_s: f64,
    /// Window duration (seconds).
    pub duration_s: f64,
}

/// One end-to-end relay sample (`kind = "path_sample"`): the
/// transparent-transponder composed chain values. The `margin_db` /
/// `closed` columns and the `path_contact` windows gate on the SAME
/// composed margin (frozen closure rule), so samples inside a window
/// are closed.
#[derive(Debug, Serialize)]
pub struct RelayPathSampleRowDto {
    /// Row discriminator, always `"path_sample"`.
    pub kind: String,
    /// Sample time, absolute TDB seconds past J2000.
    pub t_et_s: f64,
    /// End-to-end C/N0, dB-Hz (single-home `combined_cn0_dbhz`
    /// composition).
    pub cn0_dbhz: f64,
    /// End-to-end Eb/N0, dB.
    pub ebn0_db: f64,
    /// End-to-end `margin_db = achieved - required` (FROZEN sign).
    pub margin_db: f64,
    /// Whether the end-to-end link closes
    /// (`margin_db >= closure_threshold_db`).
    pub closed: bool,
    /// Whether EVERY leg is geometrically feasible at this instant
    /// (above-mask ground legs AND unoccluded crosslink legs); composed
    /// chain values on infeasible rows are physically meaningless.
    pub all_legs_feasible: bool,
}

fn relay_leg_contact_row(
    leg_index: usize,
    tx: &str,
    rx: &str,
    w: &AccessWindow,
) -> RelayLegContactRowDto {
    RelayLegContactRowDto {
        kind: "leg_contact".to_string(),
        leg_index,
        tx: tx.to_string(),
        rx: rx.to_string(),
        start_epoch_et_s: w.start_epoch_et,
        end_epoch_et_s: w.end_epoch_et,
        duration_s: w.duration_s,
        tca_epoch_et_s: w.tca_epoch_et,
        tca_range_km: w.tca_range_km,
        max_elevation_rad: w.max_elevation_rad,
    }
}

fn relay_ground_leg_sample_row(leg_index: usize, s: &ContactSamplePoint) -> RelayLegSampleRowDto {
    RelayLegSampleRowDto {
        kind: "leg_sample".to_string(),
        leg_index,
        t_et_s: s.t_et_s,
        azimuth_rad: Some(s.azimuth_rad),
        elevation_rad: Some(s.elevation_rad),
        above_min_elevation: Some(s.above_min_elevation),
        atmospheric_db: Some(s.atmospheric_db),
        occluded: None,
        range_km: s.range_km,
        range_rate_km_s: s.range_rate_km_s,
        doppler_hz: s.doppler_hz,
        doppler_rate_hz_s: s.doppler_rate_hz_s,
        margin_db: s.margin_db,
    }
}

fn relay_crosslink_leg_sample_row(
    leg_index: usize,
    s: &CrosslinkSamplePoint,
) -> RelayLegSampleRowDto {
    RelayLegSampleRowDto {
        kind: "leg_sample".to_string(),
        leg_index,
        t_et_s: s.t_et_s,
        azimuth_rad: None,
        elevation_rad: None,
        above_min_elevation: None,
        atmospheric_db: None,
        occluded: Some(s.occluded),
        range_km: s.range_km,
        range_rate_km_s: s.range_rate_km_s,
        doppler_hz: s.doppler_hz,
        doppler_rate_hz_s: s.doppler_rate_hz_s,
        margin_db: s.margin_db,
    }
}

fn relay_path_contact_row(w: &AccessWindow) -> RelayPathContactRowDto {
    RelayPathContactRowDto {
        kind: "path_contact".to_string(),
        start_epoch_et_s: w.start_epoch_et,
        end_epoch_et_s: w.end_epoch_et,
        duration_s: w.duration_s,
    }
}

fn relay_path_sample_row(s: &RelayEndToEndSample) -> RelayPathSampleRowDto {
    RelayPathSampleRowDto {
        kind: "path_sample".to_string(),
        t_et_s: s.t_et_s,
        cn0_dbhz: s.cn0_dbhz,
        ebn0_db: s.ebn0_db,
        margin_db: s.margin_db,
        closed: s.closed,
        all_legs_feasible: s.all_legs_feasible,
    }
}

/// Leg direction label from the DTO ends (ground-to-ground is rejected
/// before lowering, so the remaining combinations are total).
fn relay_leg_direction(leg: &RelayLegDto) -> &'static str {
    let tx_ground = matches!(leg.tx, RelayEndDto::Ground { .. });
    let rx_ground = matches!(leg.rx, RelayEndDto::Ground { .. });
    match (tx_ground, rx_ground) {
        (true, false) => LinkDirection::Uplink.as_str(),
        (false, true) => LinkDirection::Downlink.as_str(),
        (false, false) => LinkDirection::Crosslink.as_str(),
        // Unreachable: ground-to-ground legs are rejected before any
        // output is shaped; never panic in transport code.
        (true, true) => "invalid",
    }
}

/// Build the relay-mode `comms-contacts` output. Row order: for each leg
/// in path order, all `leg_contact` rows (window order) then all
/// `leg_sample` rows (time order); then all `path_contact` rows; then
/// all `path_sample` rows. The top-level json carries only counts plus
/// the per-leg summary (no duplicated row vectors); `sample_count` is
/// the shared deterministic per-series grid length (every leg and the
/// end-to-end series share it).
fn build_relay_contacts_output(
    leg_dtos: &[RelayLegDto],
    result: &RelayContactResult,
) -> Result<OperationOutput, CliError> {
    let mut rows: Vec<Value> = Vec::new();
    let mut legs_summary: Vec<Value> = Vec::with_capacity(result.legs.len());
    for (leg_index, (leg_dto, leg)) in leg_dtos.iter().zip(&result.legs).enumerate() {
        let tx = relay_end_descriptor(&leg_dto.tx);
        let rx = relay_end_descriptor(&leg_dto.rx);
        let (kind, windows) = match leg {
            RelayLegContact::Ground(ground) => {
                for window in &ground.windows {
                    rows.push(
                        serde_json::to_value(relay_leg_contact_row(leg_index, &tx, &rx, window))
                            .map_err(CliError::from)?,
                    );
                }
                for sample in &ground.series {
                    rows.push(
                        serde_json::to_value(relay_ground_leg_sample_row(leg_index, sample))
                            .map_err(CliError::from)?,
                    );
                }
                ("ground", &ground.windows)
            }
            RelayLegContact::Crosslink(crosslink) => {
                for window in &crosslink.windows {
                    rows.push(
                        serde_json::to_value(relay_leg_contact_row(leg_index, &tx, &rx, window))
                            .map_err(CliError::from)?,
                    );
                }
                for sample in &crosslink.series {
                    rows.push(
                        serde_json::to_value(relay_crosslink_leg_sample_row(leg_index, sample))
                            .map_err(CliError::from)?,
                    );
                }
                ("crosslink", &crosslink.windows)
            }
        };
        let total_contact_duration_s: f64 = windows.iter().map(|w| w.duration_s).sum();
        legs_summary.push(json!({
            "leg_index": leg_index,
            "kind": kind,
            "direction": relay_leg_direction(leg_dto),
            "contact_count": windows.len(),
            "total_contact_duration_s": total_contact_duration_s,
        }));
    }
    for window in &result.end_to_end_windows {
        rows.push(serde_json::to_value(relay_path_contact_row(window)).map_err(CliError::from)?);
    }
    for sample in &result.series {
        rows.push(serde_json::to_value(relay_path_sample_row(sample)).map_err(CliError::from)?);
    }
    let path_total_contact_duration_s: f64 =
        result.end_to_end_windows.iter().map(|w| w.duration_s).sum();
    let json = json!({
        "ok": true,
        "operation": "comms-contacts",
        "mode": "relay",
        "leg_count": result.legs.len(),
        "legs": legs_summary,
        "path_contact_count": result.end_to_end_windows.len(),
        "path_total_contact_duration_s": path_total_contact_duration_s,
        "sample_count": result.series.len(),
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

// ── Run ──────────────────────────────────────────────────────────────────────

/// Deserialize, lower, run, and shape the `comms-link-budget` operation.
///
/// C4: the optional `modem` block lowers through the core
/// `ModemConfig::validate` and the Doppler-rate spacecraft acceleration
/// uses the two-body `mu` resolved with the FROZEN precedence — (1) the
/// explicit `central_mu_km3_s2` DTO value (must be finite and at least
/// 0.0, error at `/spec/central_mu_km3_s2`); else (2) the scenario
/// central body looked up in the core `global_body_registry()`, taking
/// its `mu_km3_s2`; else (3) `0.0` (force-free fallback — the
/// `doppler_rate_hz_s` column then carries only the station-rotation
/// term).
pub fn run_comms_link_budget(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    require_full_backend("comms-link-budget", backend)?;
    let dto: CommsLinkBudgetDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;

    let terminal = ground_terminal_into_core(dto.ground_terminal, "/spec/ground_terminal")?;
    let spacecraft_comms =
        comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
    let LinkSelectionDto {
        direction,
        transmitter,
        receiver,
        bit_rate_bps,
        required_ebn0_db,
    } = dto.link;
    let direction = direction_into_core(&direction);
    let rf_propagation = rf_propagation_into_core(dto.rf_propagation);
    let modem = dto
        .modem
        .map(|modem| modem_into_core(modem, "/spec/modem"))
        .transpose()?;
    let modem_enabled = modem.is_some();

    // The link budget needs the trajectory and — for the C4 central-mu
    // resolution — the scenario's central body name.
    let (trajectory, scenario) = propagate_trajectory(dto.propagation, ctx)?;
    let central: Option<String> = scenario
        .central_body()
        .map(|body| body.as_str().to_string());
    drop(scenario);
    let central_mu_km3_s2 = resolve_central_mu(dto.central_mu_km3_s2, central.as_deref())?;
    let time_span = match dto.time_span_et_s {
        Some([start, end]) => (start, end),
        None => absolute_trajectory_span(&trajectory)?,
    };

    let request = LinkBudgetRequest {
        trajectory,
        terminal,
        spacecraft_comms,
        direction,
        transmitter,
        receiver,
        bit_rate_bps,
        required_ebn0_db,
        time_span,
        sample_step_s: dto.sample_step_s,
        rf_propagation,
        central_mu_km3_s2,
        modem,
    };

    let series = LinkAnalysisService::compute(request, ctx).map_err(CliError::from)?;
    build_link_budget_output(direction, modem_enabled, &series)
}

/// Deserialize, lower, run, and shape the `comms-contacts` operation: one
/// contact search per ground terminal (input order preserved), sharing the
/// propagated trajectory, link selection, closure threshold, and the
/// lowered extra constraints.
///
/// C4: the optional `modem` block lowers through the core
/// `ModemConfig::validate`, and the Doppler-rate spacecraft acceleration
/// uses the two-body `mu` resolved with the FROZEN precedence — (1) the
/// explicit `central_mu_km3_s2` DTO value (must be finite and at least
/// 0.0, error at `/spec/central_mu_km3_s2`); else (2) the scenario
/// central body looked up in the core `global_body_registry()`, taking
/// its `mu_km3_s2`; else (3) `0.0` (force-free fallback — the
/// `doppler_rate_hz_s` column then carries only the station-rotation
/// term). When `tracking_limits` is present, ONE
/// [`DopplerTrackableConstraint`] per terminal — at that terminal's
/// resolved transmitting carrier (downlink: the spacecraft transmitter,
/// the same for every terminal; uplink: that terminal's own transmitter),
/// with the resolved `mu` and the terminal station's parent body — is
/// appended AFTER the shared lowered extra constraints for that
/// terminal's compute call.
///
/// C9: relay mode rejects the `attitude` block up front (frozen v1). In
/// station mode the block lowers ONCE onto a shared
/// [`TelemetryAttitudeSource`]; when present, EACH terminal runs
/// [`ContactService::compute`] TWICE — once with `attitude: None` (the
/// GEOMETRIC ideal-pointing baseline) and once with a clone of the
/// shared source (the ACHIEVED result the rows carry) — and the window
/// lists pair through [`achieved_vs_geometric`] with the access config
/// `brent_tol_s` as the edge tolerance.
pub fn run_comms_contacts(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    require_full_backend("comms-contacts", backend)?;
    let dto: CommsContactsDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    // C5 mode selection FIRST: exactly one of `link` (station mode) /
    // `relay` (relay mode) must be present. C9: relay mode rejects the
    // attitude block (frozen v1) BEFORE dispatching to the relay path.
    validate_mode_exclusivity(&dto)?;
    validate_relay_attitude_rejection(&dto)?;
    if dto.relay.is_some() {
        return run_comms_contacts_relay(dto, ctx);
    }
    // Station mode from here on: `link` is present (mode exclusivity);
    // the guard is defensive, never a panic.
    let Some(link) = dto.link.clone() else {
        return Err(CliError::validation("provide exactly one of link or relay").at("/spec"));
    };
    if dto.ground_terminals.is_empty() {
        return Err(
            CliError::validation("comms-contacts requires at least one ground terminal")
                .at("/spec/ground_terminals"),
        );
    }

    let spacecraft_comms =
        comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
    let terminals: Vec<GroundTerminalSpec> = dto
        .ground_terminals
        .into_iter()
        .enumerate()
        .map(|(i, t)| ground_terminal_into_core(t, &format!("/spec/ground_terminals/{i}")))
        .collect::<Result<_, _>>()?;
    validate_unique_station_ids(&terminals)?;
    check_terminal_grazing(&terminals, &dto.extra_constraints)?;

    let direction = direction_into_core(&link.direction);
    let rf_propagation = rf_propagation_into_core(dto.rf_propagation);
    validate_link_numbers(&link)?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    validate_closure_threshold(dto.closure_threshold_db)?;
    validate_contact_link_ends(&link, direction, &terminals, &spacecraft_comms)?;
    let modem = dto
        .modem
        .map(|modem| modem_into_core(modem, "/spec/modem"))
        .transpose()?;
    let modem_enabled = modem.is_some();
    // `TrackingLimits` is `Copy`: the one lowered block is reused by every
    // per-terminal constraint below.
    let tracking_limits = dto
        .tracking_limits
        .map(tracking_limits_into_core)
        .transpose()?;
    let tracking_limits_enabled = tracking_limits.is_some();
    // C9: lower the attitude block ONCE onto a shared source; each
    // terminal's achieved run clones the `Arc`.
    let attitude: Option<Arc<dyn AttitudeSource>> = dto
        .attitude
        .map(|a| attitude_into_core(a, "/spec/attitude"))
        .transpose()?;
    let attitude_enabled = attitude.is_some();
    // One lowered access config shared by every per-terminal request; its
    // `brent_tol_s` doubles as the achieved-vs-geometric edge tolerance
    // (window edges are Brent-refined to exactly that tolerance).
    let access_config = access_config_into_core(dto.config.clone());
    let edge_tol_s = access_config.brent_tol_s;

    let (trajectory, scenario) = propagate_trajectory(dto.propagation, ctx)?;
    // Extract the central-body name before dropping the scenario: the
    // extra-constraint lowering needs it for default source frames, and
    // the C4 central-mu resolution needs it for the registry fallback.
    let central: Option<String> = scenario
        .central_body()
        .map(|body| body.as_str().to_string());
    drop(scenario);
    let central_mu_km3_s2 = resolve_central_mu(dto.central_mu_km3_s2, central.as_deref())?;
    let time_span = match dto.time_span_et_s {
        Some([start, end]) => (start, end),
        None => absolute_trajectory_span(&trajectory)?,
    };

    // Lower the extra constraints once, shared by every terminal. The owned
    // boxes must outlive the per-terminal compute loop: `ContactService`
    // borrows a slice of references, so the owned vector and the reference
    // vector are kept as two separate live bindings.
    let owned_constraints: Vec<Box<dyn AccessConstraint>> = dto
        .extra_constraints
        .into_iter()
        .enumerate()
        .map(|(i, c)| {
            constraint_into_core(
                c,
                central.as_deref(),
                &format!("/spec/extra_constraints/{i}"),
            )
        })
        .collect::<Result<_, _>>()?;
    let constraint_refs: Vec<&dyn AccessConstraint> =
        owned_constraints.iter().map(|c| c.as_ref()).collect();

    let mut station_results: Vec<StationContactData> = Vec::with_capacity(terminals.len());
    for terminal in terminals {
        let station_id = terminal.station().id.clone();
        // C4 tracking-limits gate: ONE per-terminal constraint at that
        // terminal's resolved transmitting carrier (downlink: the
        // spacecraft transmitter, same for all terminals; uplink: that
        // terminal's own transmitter — already resolved by
        // `validate_contact_link_ends`), with the resolved central mu and
        // the terminal station's parent body. The owned constraint must
        // stay alive across the compute call (the owned-then-refs
        // lifetime dance, per terminal).
        let doppler_constraint: Option<DopplerTrackableConstraint> = match tracking_limits {
            Some(limits) => {
                let carrier = match direction {
                    LinkDirection::Downlink => spacecraft_comms.transmitter(&link.transmitter),
                    LinkDirection::Uplink => terminal.transmitter(&link.transmitter),
                    // Defensive: unreachable from JSON (LinkDirectionDto
                    // has only uplink/downlink).
                    LinkDirection::Crosslink => {
                        return Err(CliError::validation(
                            "comms-contacts link.direction must be 'uplink' or 'downlink'",
                        )
                        .at("/spec/link/direction"));
                    }
                };
                let frequency_hz = carrier.map(|tx| tx.frequency_hz()).ok_or_else(|| {
                    CliError::validation(format!(
                        "link transmitter '{}' does not resolve on the transmitting end for \
                             station '{station_id}' (unreachable: checked by link-end validation)",
                        link.transmitter
                    ))
                    .at("/spec/link/transmitter")
                })?;
                Some(
                    DopplerTrackableConstraint::new(frequency_hz, limits)
                        .map_err(|e| CliError::from(e).at("/spec/tracking_limits"))?
                        .with_central_mu(central_mu_km3_s2)
                        .map_err(|e| CliError::from(e).at("/spec/central_mu_km3_s2"))?
                        .with_station_body(terminal.station().body_name.clone()),
                )
            }
            None => None,
        };
        let mut per_terminal_refs: Vec<&dyn AccessConstraint> = constraint_refs.clone();
        if let Some(constraint) = &doppler_constraint {
            per_terminal_refs.push(constraint);
        }
        let request = ContactRequest {
            link: LinkBudgetRequest {
                trajectory: trajectory.clone(),
                terminal,
                spacecraft_comms: spacecraft_comms.clone(),
                direction,
                transmitter: link.transmitter.clone(),
                receiver: link.receiver.clone(),
                bit_rate_bps: link.bit_rate_bps,
                required_ebn0_db: link.required_ebn0_db,
                time_span,
                sample_step_s: dto.sample_step_s,
                // `RfPropagationConfig` is `Copy`: the one lowered config is
                // shared by every per-terminal request.
                rf_propagation,
                central_mu_km3_s2,
                modem: modem.clone(),
            },
            closure_threshold_db: dto.closure_threshold_db,
            access_config: access_config.clone(),
            // The GEOMETRIC ideal-pointing baseline; the C9 achieved run
            // below overrides this with a clone of the shared source.
            attitude: None,
        };
        match &attitude {
            // No attitude block: the single ideal-pointing run (the exact
            // C1-C8 behavior, regression-locked).
            None => {
                let result = ContactService::compute(request, &per_terminal_refs, ctx)
                    .map_err(CliError::from)?;
                station_results.push(StationContactData {
                    station_id,
                    result,
                    attitude: None,
                });
            }
            // C9: TWO runs per terminal — the ideal-pointing GEOMETRIC
            // baseline, then the attitude-driven ACHIEVED result the rows
            // carry — paired through the achieved-vs-geometric report.
            Some(source) => {
                let geometric = ContactService::compute(request.clone(), &per_terminal_refs, ctx)
                    .map_err(CliError::from)?;
                let mut achieved_request = request;
                achieved_request.attitude = Some(Arc::clone(source));
                let achieved = ContactService::compute(achieved_request, &per_terminal_refs, ctx)
                    .map_err(CliError::from)?;
                let report =
                    achieved_vs_geometric(&geometric.windows, &achieved.windows, edge_tol_s);
                station_results.push(StationContactData {
                    station_id,
                    result: achieved,
                    attitude: Some(StationAttitudeReport {
                        geometric_windows: geometric.windows,
                        report,
                    }),
                });
            }
        }
    }
    build_comms_contacts_output(
        direction,
        modem_enabled,
        tracking_limits_enabled,
        attitude_enabled,
        &station_results,
    )
}

// ── simulate-comms (C6) ──────────────────────────────────────────────────────

/// Lower the data-generation profile onto the core
/// [`DataGenerationProfile`] (wildcard-free match — a new DTO variant
/// fails to compile until it gets an arm here) and run the CORE profile
/// validation as the single numeric source; errors anchor at `path`.
fn generation_into_core(
    dto: DataGenerationDto,
    path: &str,
) -> Result<DataGenerationProfile, CliError> {
    let profile = match dto {
        DataGenerationDto::ConstantRate { rate_bps } => {
            DataGenerationProfile::ConstantRate { rate_bps }
        }
        DataGenerationDto::DutyCycled {
            rate_bps,
            period_s,
            duty_fraction,
        } => DataGenerationProfile::DutyCycled {
            rate_bps,
            period_s,
            duty_fraction,
        },
        DataGenerationDto::PiecewiseTimeline { steps } => {
            DataGenerationProfile::PiecewiseTimeline {
                steps: steps
                    .into_iter()
                    .map(|step| (step.t_s, step.rate_bps))
                    .collect(),
            }
        }
    };
    profile.validate().map_err(|e| CliError::from(e).at(path))?;
    Ok(profile)
}

/// Lower the recorder block through the core validated constructor
/// (capacity finite and strictly positive; initial fill within
/// `[0, capacity_bits]`); errors anchor at `path`.
fn recorder_into_core(dto: RecorderDto, path: &str) -> Result<RecorderSpec, CliError> {
    RecorderSpec::new(dto.capacity_bits, dto.initial_fill_bits)
        .map_err(|e| CliError::from(e).at(path))
}

/// Lower the optional C7 power block through the core validated
/// constructors (the Validated-lowering idiom: the DTO only shapes, core
/// validates). The pointing enum lowers via a wildcard-free match; the
/// component errors anchor at `{path}/solar_array`, `{path}/battery`, and
/// `{path}/loads`; the subsystem aggregate anchors at `path`.
fn power_into_core(dto: PowerDto, path: &str) -> Result<PowerSubsystem, CliError> {
    let pointing = match dto.solar_array.pointing {
        SolarArrayPointingDto::SunTracking => SolarArrayPointing::SunTracking,
        SolarArrayPointingDto::BodyFixedLvlh { normal_lvlh } => {
            SolarArrayPointing::BodyFixedLvlh { normal_lvlh }
        }
    };
    let solar_array = SolarArraySpec::new(
        dto.solar_array.area_m2,
        dto.solar_array.cell_efficiency,
        pointing,
    )
    .map_err(|e| CliError::from(e).at(&format!("{path}/solar_array")))?;
    let battery = BatterySpec::new(
        dto.battery.capacity_wh,
        dto.battery.depth_of_discharge_limit,
        dto.battery.charge_efficiency,
        dto.battery.discharge_efficiency,
    )
    .map_err(|e| CliError::from(e).at(&format!("{path}/battery")))?;
    let loads = LoadSpec::new(
        dto.loads.base_load_w,
        dto.loads
            .transmit_loads
            .into_iter()
            .map(|load| (load.transmitter, load.transmit_load_w))
            .collect(),
    )
    .map_err(|e| CliError::from(e).at(&format!("{path}/loads")))?;
    PowerSubsystem::new(solar_array, battery, loads).map_err(|e| CliError::from(e).at(path))
}

/// Reject non-downlink link directions for `simulate-comms` (FROZEN v1
/// scope: the onboard recorder is drained by a space-to-ground link;
/// uplink-driven simulations are a documented deferral).
fn validate_simulate_comms_direction(direction: &LinkDirectionDto) -> Result<(), CliError> {
    match direction {
        LinkDirectionDto::Downlink => Ok(()),
        LinkDirectionDto::Uplink => Err(CliError::validation(
            "simulate-comms v1 models the onboard recorder drained by a downlink; \
             link.direction must be 'downlink'",
        )
        .at("/spec/link/direction")),
    }
}

/// Check the optional data-flow march step: when present it must be
/// finite and strictly positive (`None` selects the contact-search
/// `sample_step_s`).
fn validate_sim_step(sim_step_s: Option<f64>) -> Result<(), CliError> {
    if let Some(sim_step_s) = sim_step_s
        && (!sim_step_s.is_finite() || sim_step_s <= 0.0)
    {
        return Err(CliError::validation(format!(
            "sim_step_s must be finite and strictly positive, got {sim_step_s}"
        ))
        .at("/spec/sim_step_s"));
    }
    Ok(())
}

/// Check absolute-`et` `[start, end]` schedule pairs — the ONE
/// Context-free structural mirror of the core schedule rule, shared by
/// the top-level `simulate-comms` block and the per-edge network
/// blocks: each pair must be finite with `start` strictly before
/// `end`; errors anchor at `{base}/{index}` (the offending pair).
fn validate_schedule_intervals_at(intervals: &[[f64; 2]], base: &str) -> Result<(), CliError> {
    for (i, [start, end]) in intervals.iter().enumerate() {
        if !start.is_finite() || !end.is_finite() || start >= end {
            return Err(CliError::validation(format!(
                "schedule interval must be finite with start < end, got [{start}, {end}]"
            ))
            .at(&format!("{base}/{i}")));
        }
    }
    Ok(())
}

/// Check the optional C8 `simulate-comms` schedule intervals
/// ([`validate_schedule_intervals_at`] anchored at `/spec/schedule`).
/// `None` means ungated by schedule (the exact C6/C7 behavior).
fn validate_schedule_intervals(schedule: Option<&[[f64; 2]]>) -> Result<(), CliError> {
    match schedule {
        Some(intervals) => validate_schedule_intervals_at(intervals, "/spec/schedule"),
        None => Ok(()),
    }
}

/// Check the framing/protocol overhead efficiency factor (FROZEN
/// throughput convention): finite, strictly positive, and at most 1.0
/// (defaults to 1.0 = no overhead).
fn validate_overhead_efficiency(overhead_efficiency: f64) -> Result<(), CliError> {
    if !overhead_efficiency.is_finite() || overhead_efficiency <= 0.0 || overhead_efficiency > 1.0 {
        return Err(CliError::validation(format!(
            "overhead_efficiency must be finite, > 0, and <= 1, got {overhead_efficiency}"
        ))
        .at("/spec/overhead_efficiency"));
    }
    Ok(())
}

/// One RF-feasible contact pass of a `simulate-comms` run
/// (`kind = "pass"`), in window order, enriched with the downlinked
/// volume attributed to the window
/// ([`per_pass_volume`], piecewise-linear on the cumulative channel).
/// `max_elevation_rad` omits its key when absent (the C2 contact-window
/// precedent).
#[derive(Debug, Serialize)]
pub struct SimulateCommsPassRowDto {
    /// Row discriminator, always `"pass"`.
    pub kind: String,
    /// Index of the pass in window order.
    pub index: usize,
    /// Window start epoch (TDB seconds past J2000).
    pub start_epoch_et: f64,
    /// Window end epoch (TDB seconds past J2000).
    pub end_epoch_et: f64,
    /// Window duration (seconds).
    pub duration_s: f64,
    /// Maximum observed elevation over the window (radians), when
    /// populated.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_elevation_rad: Option<f64>,
    /// Volume downlinked inside the window, bits.
    pub downlinked_bits: f64,
}

/// One data-flow march sample of a `simulate-comms` run
/// (`kind = "step"`), in time order after every `pass` row.
///
/// FIXED self-describing column set (the C4 explicit-column precedent)
/// plus ONE documented optional group: the four C7 power columns
/// (`battery_wh`, `solar_input_w`, `load_w`, `transmit_gated`) are
/// present TOGETHER iff the run carried a power block (the telemetry
/// power group is non-empty) and absent together otherwise (each key
/// omitted entirely — the C2 max-elevation precedent). No other
/// optional columns exist in the telemetry contract.
#[derive(Debug, Serialize)]
pub struct SimulateCommsStepRowDto {
    /// Row discriminator, always `"step"`.
    pub kind: String,
    /// Sample time, absolute TDB seconds past J2000.
    pub t_et_s: f64,
    /// Recorder fill, bits (within `[0, capacity_bits]`).
    pub recorder_fill_bits: f64,
    /// Generation rate, bit/s.
    pub generation_rate_bps: f64,
    /// Downlink (drain) rate, bit/s.
    pub downlink_rate_bps: f64,
    /// Link margin, dB (FROZEN sign: `margin_db = achieved - required`).
    pub margin_db: f64,
    /// Whether this sample lies inside an RF-feasible contact window,
    /// grid-quantized (window membership: elevation mask AND link
    /// closure AND any extra constraints, with the Brent-refined window
    /// edges quantized to the march grid). NOT the bare pointwise
    /// `margin_db >= closure_threshold_db` test: a sample below the
    /// elevation mask can carry a large margin with `link_closed`
    /// false, and a sample just inside a window can carry a ZOH margin
    /// below the threshold with `link_closed` true. The recorder drains
    /// exactly where this flag is true.
    pub link_closed: bool,
    /// Running total of generated volume, bits.
    pub cumulative_generated_bits: f64,
    /// Running total of downlinked volume, bits.
    pub cumulative_downlinked_bits: f64,
    /// Running total of dropped (overflow) volume, bits.
    pub cumulative_dropped_bits: f64,
    /// C7 power group: battery energy, Wh (present iff the run carried
    /// a power block).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub battery_wh: Option<f64>,
    /// C7 power group: solar input, W (present iff the run carried a
    /// power block).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub solar_input_w: Option<f64>,
    /// C7 power group: total electrical load, W (present iff the run
    /// carried a power block).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub load_w: Option<f64>,
    /// C7 power group: whether the transmit gate BLOCKED the drain at
    /// this sample (present iff the run carried a power block).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub transmit_gated: Option<bool>,
}

/// Build the `simulate-comms` output. Row order: one `pass` row per
/// contact window IN ORDER (with the per-pass downlinked volume from
/// [`per_pass_volume`]), then one `step` row per telemetry sample; step
/// rows carry the four C7 power columns iff the telemetry power group is
/// non-empty. The top-level json carries counts, the C9
/// `attitude_enabled` flag, and the scalar summary ONLY (no duplicated
/// row vectors — the frozen convention, mirroring `build_access_output`);
/// the C7 `transmit_gate_event_count` key is always present, and
/// `transmit_gate_events` is the (possibly empty) event array — gate
/// events are few and are summary data, not rows, so the
/// no-duplicated-row-vector convention is respected.
fn build_simulate_comms_output(
    response: &CommsSimulationResponse,
    attitude_enabled: bool,
) -> Result<OperationOutput, CliError> {
    let volumes =
        per_pass_volume(&response.telemetry, &response.windows).map_err(CliError::from)?;
    let telemetry = &response.telemetry;
    let mut rows: Vec<Value> = Vec::with_capacity(response.windows.len() + telemetry.len());
    for (index, (window, volume)) in response.windows.iter().zip(&volumes).enumerate() {
        rows.push(
            serde_json::to_value(SimulateCommsPassRowDto {
                kind: "pass".to_string(),
                index,
                start_epoch_et: window.start_epoch_et,
                end_epoch_et: window.end_epoch_et,
                duration_s: window.duration_s,
                max_elevation_rad: window.max_elevation_rad,
                downlinked_bits: volume.downlinked_bits,
            })
            .map_err(CliError::from)?,
        );
    }
    // The C7 power group is present together or absent together (the
    // telemetry empty-Vec-means-absent convention).
    let has_power = !telemetry.battery_wh.is_empty();
    for i in 0..telemetry.len() {
        rows.push(
            serde_json::to_value(SimulateCommsStepRowDto {
                kind: "step".to_string(),
                t_et_s: telemetry.times_s[i],
                recorder_fill_bits: telemetry.recorder_fill_bits[i],
                generation_rate_bps: telemetry.generation_rate_bps[i],
                downlink_rate_bps: telemetry.downlink_rate_bps[i],
                margin_db: telemetry.margin_db[i],
                link_closed: telemetry.link_closed[i],
                cumulative_generated_bits: telemetry.cumulative_generated_bits[i],
                cumulative_downlinked_bits: telemetry.cumulative_downlinked_bits[i],
                cumulative_dropped_bits: telemetry.cumulative_dropped_bits[i],
                battery_wh: has_power.then(|| telemetry.battery_wh[i]),
                solar_input_w: has_power.then(|| telemetry.solar_input_w[i]),
                load_w: has_power.then(|| telemetry.load_w[i]),
                transmit_gated: has_power.then(|| telemetry.transmit_gated[i]),
            })
            .map_err(CliError::from)?,
        );
    }
    let transmit_gate_events: Vec<Value> = telemetry
        .transmit_gate_events
        .iter()
        .map(|event| {
            json!({
                "start_et_s": event.start_et_s,
                "end_et_s": event.end_et_s,
            })
        })
        .collect();
    let summary = &response.summary;
    let json = json!({
        "ok": true,
        "operation": "simulate-comms",
        "attitude_enabled": attitude_enabled,
        "pass_count": summary.pass_count,
        "sample_count": summary.sample_count,
        "total_generated_bits": summary.total_generated_bits,
        "total_downlinked_bits": summary.total_downlinked_bits,
        "total_dropped_bits": summary.total_dropped_bits,
        "peak_fill_bits": summary.peak_fill_bits,
        "final_fill_bits": summary.final_fill_bits,
        "transmit_gate_event_count": transmit_gate_events.len(),
        "transmit_gate_events": transmit_gate_events,
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// Deserialize, lower, run, and shape the `simulate-comms` operation
/// (C6): one ground DOWNLINK draining the onboard recorder over its
/// RF-feasible contacts (the optional C7 `power` block gates the
/// transmit side — absent means ungated, the exact C6 behavior; the
/// optional C9 `attitude` block drives spacecraft-antenna pointing —
/// absent means ideal pointing, the exact C1-C8 behavior).
///
/// The contact search lowers exactly like `run_comms_link_budget` (one
/// terminal; the FROZEN C4 central-mu precedence; the trajectory span as
/// the default time window), wraps the [`LinkBudgetRequest`] in a
/// [`ContactRequest`] (carrying the lowered C9 attitude source when
/// present), and hands [`ContactSource::Ground`] plus the lowered
/// generation profile / recorder spec to [`CommsSimulationService`] for
/// the deterministic data-flow march. There is NO geometric double-run
/// on this surface: the recorder march consumes the achieved
/// windows/rates by construction; the achieved-vs-geometric comparison
/// lives on the `comms-contacts` report.
pub fn run_simulate_comms(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    require_full_backend("simulate-comms", backend)?;
    let dto: SimulateCommsDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    // FROZEN v1 scope gate FIRST, before any lowering: downlink only.
    validate_simulate_comms_direction(&dto.link.direction)?;
    // C8 schedule gate: the structural interval check runs on the run
    // path too (run must reject everything validate rejects).
    validate_schedule_intervals(dto.schedule.as_deref())?;

    let terminal = ground_terminal_into_core(dto.ground_terminal, "/spec/ground_terminal")?;
    let spacecraft_comms =
        comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
    let LinkSelectionDto {
        direction,
        transmitter,
        receiver,
        bit_rate_bps,
        required_ebn0_db,
    } = dto.link;
    let direction = direction_into_core(&direction);
    let rf_propagation = rf_propagation_into_core(dto.rf_propagation);
    let modem = dto
        .modem
        .map(|modem| modem_into_core(modem, "/spec/modem"))
        .transpose()?;
    // C9: lower the optional attitude block onto the shared source the
    // ContactRequest below carries.
    let attitude: Option<Arc<dyn AttitudeSource>> = dto
        .attitude
        .map(|a| attitude_into_core(a, "/spec/attitude"))
        .transpose()?;
    let attitude_enabled = attitude.is_some();

    // The contact search needs the trajectory and — for the C4 central-mu
    // resolution — the scenario's central body name.
    let (trajectory, scenario) = propagate_trajectory(dto.propagation, ctx)?;
    let central: Option<String> = scenario
        .central_body()
        .map(|body| body.as_str().to_string());
    drop(scenario);
    let central_mu_km3_s2 = resolve_central_mu(dto.central_mu_km3_s2, central.as_deref())?;
    let time_span = match dto.time_span_et_s {
        Some([start, end]) => (start, end),
        None => absolute_trajectory_span(&trajectory)?,
    };

    let link = LinkBudgetRequest {
        trajectory,
        terminal,
        spacecraft_comms,
        direction,
        transmitter,
        receiver,
        bit_rate_bps,
        required_ebn0_db,
        time_span,
        sample_step_s: dto.sample_step_s,
        rf_propagation,
        central_mu_km3_s2,
        modem,
    };
    let contact_request = ContactRequest {
        link,
        closure_threshold_db: dto.closure_threshold_db,
        access_config: access_config_into_core(dto.config),
        attitude,
    };
    let generation = generation_into_core(dto.generation, "/spec/generation")?;
    let recorder = recorder_into_core(dto.recorder, "/spec/recorder")?;
    let request = CommsSimulationRequest {
        source: ContactSource::Ground(contact_request),
        generation,
        recorder,
        sim_step_s: dto.sim_step_s,
        overhead_efficiency: dto.overhead_efficiency,
        power: dto
            .power
            .map(|power| power_into_core(power, "/spec/power"))
            .transpose()?,
        // C8 schedule gate: the absolute-`et` `[start, end]` pairs lower
        // onto core tuples; `None` means ungated by schedule (the exact
        // C6/C7 behavior, regression-locked).
        schedule: dto.schedule.map(|intervals| {
            intervals
                .into_iter()
                .map(|[start, end]| (start, end))
                .collect()
        }),
    };

    let response = CommsSimulationService::simulate(request, ctx).map_err(CliError::from)?;
    build_simulate_comms_output(&response, attitude_enabled)
}

/// Cheap structural validate-time mirror of [`run_simulate_comms`] (no
/// `Context`, no propagation): the FROZEN downlink-only scope gate, the
/// shared numeric checks (including the C8 schedule-interval pairs), the
/// optional-block lowerings (including the C9 attitude block through the
/// core-validating [`attitude_into_core`]), the structural constructor
/// lowering of both RF chains, single-terminal link-end resolution
/// (reusing [`validate_contact_link_ends`] with a one-element slice), the
/// generation/recorder lowerings, the optional C7 power block (its
/// structural lowering plus the Context-free mirror of the core
/// service's transmitter-key rule), and the propagation block last.
/// `run` repeats these checks implicitly through the core request
/// validation.
fn validate_simulate_comms(spec: Value) -> Result<(), CliError> {
    let dto: SimulateCommsDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    validate_simulate_comms_direction(&dto.link.direction)?;
    validate_link_numbers(&dto.link)?;
    validate_closure_threshold(dto.closure_threshold_db)?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    validate_sim_step(dto.sim_step_s)?;
    validate_overhead_efficiency(dto.overhead_efficiency)?;
    validate_schedule_intervals(dto.schedule.as_deref())?;
    validate_rf_propagation(dto.rf_propagation)?;
    if let Some(modem) = dto.modem {
        modem_into_core(modem, "/spec/modem")?;
    }
    // C9: the structural attitude lowering (cheap, no Context; core is
    // the single validation source).
    if let Some(attitude) = dto.attitude {
        attitude_into_core(attitude, "/spec/attitude")?;
    }
    if let Some(mu_km3_s2) = dto.central_mu_km3_s2 {
        validate_explicit_central_mu(mu_km3_s2)?;
    }
    let terminal = ground_terminal_into_core(dto.ground_terminal, "/spec/ground_terminal")?;
    let spacecraft_comms =
        comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
    let direction = direction_into_core(&dto.link.direction);
    validate_contact_link_ends(
        &dto.link,
        direction,
        std::slice::from_ref(&terminal),
        &spacecraft_comms,
    )?;
    generation_into_core(dto.generation, "/spec/generation")?;
    recorder_into_core(dto.recorder, "/spec/recorder")?;
    // Optional C7 power block: the structural lowering, plus the
    // Context-free mirror of the core service's transmitter-key rule —
    // the gated link transmitter must carry a named transmit load.
    if let Some(power) = dto.power {
        let power = power_into_core(power, "/spec/power")?;
        let transmitter = &dto.link.transmitter;
        if power.loads().transmit_load_w(transmitter).is_none() {
            return Err(CliError::validation(format!(
                "power.loads.transmit_loads must name the link transmitter '{transmitter}' \
                 (the transmit gate needs its load)"
            ))
            .at("/spec/power/loads"));
        }
    }
    // Lower the scenario / options / spacecraft / state constructors.
    analysis_propagation_into_core(dto.propagation, "/spec/propagation")?;
    Ok(())
}

// ── Dispatch entry point ──────────────────────────────────────────────────────

/// Route a comms operation by name.
pub fn run(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    match operation {
        "comms-link-budget" => run_comms_link_budget(spec, ctx, backend),
        "comms-contacts" => run_comms_contacts(spec, ctx, backend),
        "simulate-comms" => run_simulate_comms(spec, ctx, backend),
        "comms-schedule" => run_comms_schedule(spec, ctx, backend),
        "simulate-comms-network" => run_simulate_comms_network(spec, ctx, backend),
        other => Err(CliError::unsupported(format!(
            "operation '{other}' is not a comms operation"
        ))),
    }
}

// ── comms-schedule (C8) ──────────────────────────────────────────────────────

/// Check the C8 spacecraft list: at least one entry, unique non-empty
/// ids (scheduled-contact rows and the per-spacecraft volumes are
/// attributed by spacecraft id), and finite priorities; per-entry error
/// paths.
fn validate_schedule_spacecraft_entries(
    spacecraft: &[ScheduleSpacecraftDto],
) -> Result<(), CliError> {
    if spacecraft.is_empty() {
        return Err(
            CliError::validation("comms-schedule requires at least one spacecraft")
                .at("/spec/spacecraft"),
        );
    }
    let mut seen = std::collections::HashSet::new();
    for (i, sc) in spacecraft.iter().enumerate() {
        if sc.id.trim().is_empty() {
            return Err(CliError::validation(
                "spacecraft id must be non-empty (scheduled-contact rows are attributed by \
                 spacecraft id)",
            )
            .at(&format!("/spec/spacecraft/{i}/id")));
        }
        if !seen.insert(sc.id.clone()) {
            return Err(CliError::validation(format!(
                "duplicate spacecraft id '{}': scheduled-contact rows and the per-spacecraft \
                 volume summary are attributed by spacecraft id, so every spacecraft needs a \
                 unique one",
                sc.id
            ))
            .at(&format!("/spec/spacecraft/{i}/id")));
        }
        if !sc.priority.is_finite() {
            return Err(CliError::validation(format!(
                "spacecraft priority must be finite, got {}",
                sc.priority
            ))
            .at(&format!("/spec/spacecraft/{i}/priority")));
        }
    }
    Ok(())
}

/// Check an optional minimum-contact floor (the ONE rule body shared
/// by the C8 `trim_min_contact_s` and the N4 contention
/// `min_contact_s`): when present it must be finite and strictly
/// positive; the message names `{label}` and anchors at `path`.
fn validate_contact_floor(label: &str, floor: Option<f64>, path: &str) -> Result<(), CliError> {
    if let Some(floor) = floor
        && (!floor.is_finite() || floor <= 0.0)
    {
        return Err(CliError::validation(format!(
            "{label} must be finite and strictly positive, got {floor}"
        ))
        .at(path));
    }
    Ok(())
}

/// Check the optional C8 trimming floor: when present it must be finite
/// and strictly positive (`None` disables trimming — blocked
/// opportunities are rejected whole).
fn validate_trim_floor(trim_min_contact_s: Option<f64>) -> Result<(), CliError> {
    validate_contact_floor(
        "trim_min_contact_s",
        trim_min_contact_s,
        "/spec/trim_min_contact_s",
    )
}

/// Enforce the shared link selection on EVERY spacecraft-terminal pair
/// (C8): per spacecraft, [`validate_contact_link_ends`] checks the
/// spacecraft-side element against that spacecraft's RF chain and the
/// ground-side element against every terminal. A spacecraft-end failure
/// (anchored under `/spec/link` by the shared helper) is re-anchored at
/// the offending spacecraft's comms block, naming the spacecraft id;
/// per-terminal failures keep their `/spec/ground_terminals/i` paths.
fn validate_schedule_link_ends(
    link: &LinkSelectionDto,
    direction: LinkDirection,
    terminals: &[GroundTerminalSpec],
    spacecraft: &[LoweredScheduleSpacecraft],
) -> Result<(), CliError> {
    for (i, sc) in spacecraft.iter().enumerate() {
        validate_contact_link_ends(link, direction, terminals, &sc.comms).map_err(|e| {
            if e.path
                .as_deref()
                .is_some_and(|p| p.starts_with("/spec/link"))
            {
                let message = format!("spacecraft '{}': {}", sc.id, e.message);
                CliError::new(e.kind, message).at(&format!("/spec/spacecraft/{i}/comms"))
            } else {
                e
            }
        })?;
    }
    Ok(())
}

/// One structurally lowered constellation spacecraft: its id, scheduling
/// priority, still-raw propagation DTO (propagated only on the run
/// path), and lowered RF chain.
struct LoweredScheduleSpacecraft {
    id: String,
    priority: f64,
    propagation: AnalysisPropagationDto,
    comms: CommsSubsystem,
}

/// The structurally lowered `comms-schedule` inputs: everything the
/// Context-free chain shared by `validate` and `run` produces (no
/// propagation, no contact batch, no scheduling).
struct LoweredCommsSchedule {
    spacecraft: Vec<LoweredScheduleSpacecraft>,
    terminals: Vec<GroundTerminalSpec>,
    link: LinkSelectionDto,
    direction: LinkDirection,
    rf_propagation: RfPropagationConfig,
    modem: Option<ModemConfig>,
    central_mu_km3_s2: Option<f64>,
    closure_threshold_db: f64,
    time_span_et_s: Option<[f64; 2]>,
    sample_step_s: f64,
    config: Option<AccessConfigDto>,
    trim_min_contact_s: Option<f64>,
}

/// The shared Context-free structural chain of `comms-schedule` (both
/// the `validate` surface and the front of `run`): spacecraft-list
/// checks, the structural contact-batch cap (spacecraft count times
/// terminal count is exactly the batch item count, so the core
/// `MAX_CONTACT_BATCH_SIZE` is mirrored here — `validate` and `run`
/// both reject an oversized product BEFORE any propagation), terminal
/// lowering (including the C8 capacity fields) with unique station ids,
/// the shared numeric checks, the trimming floor, per-spacecraft
/// RF-chain lowering, per-pair link-end resolution, and the modem/RF
/// lowering with the carrier cross-check exactly as `validate` does for
/// `comms-contacts`.
fn lower_comms_schedule(dto: CommsScheduleDto) -> Result<LoweredCommsSchedule, CliError> {
    validate_schedule_spacecraft_entries(&dto.spacecraft)?;
    if dto.ground_terminals.is_empty() {
        return Err(
            CliError::validation("comms-schedule requires at least one ground terminal")
                .at("/spec/ground_terminals"),
        );
    }
    // Structural mirror of the core contact-batch cap: the batch item
    // count is exactly spacecraft x terminals, computable here without
    // any Context, so an oversized request fails loudly at validate
    // time (and on the run path BEFORE the expensive constellation
    // propagation) with an anchored path.
    let batch_item_count = dto
        .spacecraft
        .len()
        .saturating_mul(dto.ground_terminals.len());
    if batch_item_count > MAX_CONTACT_BATCH_SIZE {
        return Err(CliError::validation(format!(
            "comms-schedule contact batch size ({} spacecraft x {} ground terminals = \
             {batch_item_count} contact searches) exceeds the supported limit of \
             {MAX_CONTACT_BATCH_SIZE}",
            dto.spacecraft.len(),
            dto.ground_terminals.len()
        ))
        .at("/spec/spacecraft"));
    }
    let terminals: Vec<GroundTerminalSpec> = dto
        .ground_terminals
        .into_iter()
        .enumerate()
        .map(|(i, t)| ground_terminal_into_core(t, &format!("/spec/ground_terminals/{i}")))
        .collect::<Result<_, _>>()?;
    validate_unique_station_ids(&terminals)?;
    validate_link_numbers(&dto.link)?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    validate_closure_threshold(dto.closure_threshold_db)?;
    validate_trim_floor(dto.trim_min_contact_s)?;
    let spacecraft: Vec<LoweredScheduleSpacecraft> = dto
        .spacecraft
        .into_iter()
        .enumerate()
        .map(|(i, sc)| {
            let comms =
                comms_subsystem_into_core(sc.comms, &format!("/spec/spacecraft/{i}/comms"))?;
            Ok(LoweredScheduleSpacecraft {
                id: sc.id,
                priority: sc.priority,
                propagation: sc.propagation,
                comms,
            })
        })
        .collect::<Result<_, CliError>>()?;
    let direction = direction_into_core(&dto.link.direction);
    validate_schedule_link_ends(&dto.link, direction, &terminals, &spacecraft)?;
    // Modem / RF lowering with the carrier cross-check, exactly as
    // `validate_comms_contacts` does — every resolved transmitting
    // carrier is checked against the RF model's frequency-validity
    // windows (downlink: each spacecraft's transmitter; uplink: each
    // terminal's own transmitter).
    let rf_propagation = validate_rf_propagation(dto.rf_propagation)?;
    let spacecraft_chains: Vec<&CommsSubsystem> = spacecraft.iter().map(|sc| &sc.comms).collect();
    validate_direction_carrier(
        &rf_propagation,
        direction,
        &dto.link.transmitter,
        &spacecraft_chains,
        &terminals,
        "comms-schedule",
        "/spec/link/direction",
        "/spec/rf_propagation",
    )?;
    if let Some(mu_km3_s2) = dto.central_mu_km3_s2 {
        validate_explicit_central_mu(mu_km3_s2)?;
    }
    let modem = dto
        .modem
        .map(|modem| modem_into_core(modem, "/spec/modem"))
        .transpose()?;
    Ok(LoweredCommsSchedule {
        spacecraft,
        terminals,
        link: dto.link,
        direction,
        rf_propagation,
        modem,
        central_mu_km3_s2: dto.central_mu_km3_s2,
        closure_threshold_db: dto.closure_threshold_db,
        time_span_et_s: dto.time_span_et_s,
        sample_step_s: dto.sample_step_s,
        config: dto.config,
        trim_min_contact_s: dto.trim_min_contact_s,
    })
}

/// One propagated constellation spacecraft on the `run` path.
struct PropagatedScheduleSpacecraft {
    id: String,
    priority: f64,
    comms: CommsSubsystem,
    trajectory: Trajectory,
}

/// One scheduled contact of a `comms-schedule` run
/// (`kind = "scheduled_contact"`), in schedule order before every
/// `rejected_opportunity` row. Mirror of the core [`ScheduledContact`].
#[derive(Debug, Serialize)]
pub struct ScheduledContactRowDto {
    /// Row discriminator, always `"scheduled_contact"`.
    pub kind: String,
    /// Spacecraft id of the placed opportunity.
    pub spacecraft_id: String,
    /// Ground station id of the placed opportunity.
    pub station_id: String,
    /// Zero-based antenna index at the station (deterministic first-free
    /// assignment).
    pub antenna_index: usize,
    /// Scheduled contact start, absolute `et` seconds (possibly trimmed).
    pub start_et_s: f64,
    /// Scheduled contact end, absolute `et` seconds (possibly trimmed).
    pub end_et_s: f64,
    /// Scheduled contact duration, seconds (`end_et_s - start_et_s`).
    pub duration_s: f64,
    /// Antenna busy start, `start_et_s - setup_s`.
    pub busy_start_et_s: f64,
    /// Antenna busy end, `end_et_s + teardown_s`.
    pub busy_end_et_s: f64,
    /// Whether the contact was trimmed from its opportunity window.
    pub trimmed: bool,
    /// Scheduling priority of the placed opportunity.
    pub priority: f64,
    /// Mean achievable information rate over the opportunity, bit/s.
    pub mean_rate_bps: f64,
    /// Peak achievable information rate over the opportunity, bit/s.
    pub peak_rate_bps: f64,
    /// Scheduled volume, bits (`mean_rate_bps * (end - start)`).
    pub scheduled_volume_bits: f64,
}

/// One rejected opportunity of a `comms-schedule` run
/// (`kind = "rejected_opportunity"`), in schedule order after every
/// `scheduled_contact` row. Mirror of the core [`RejectedOpportunity`].
#[derive(Debug, Serialize)]
pub struct RejectedOpportunityRowDto {
    /// Row discriminator, always `"rejected_opportunity"`.
    pub kind: String,
    /// Spacecraft id of the rejected opportunity.
    pub spacecraft_id: String,
    /// Ground station id of the rejected opportunity.
    pub station_id: String,
    /// Opportunity window start, absolute `et` seconds.
    pub start_et_s: f64,
    /// Opportunity window end, absolute `et` seconds.
    pub end_et_s: f64,
    /// Opportunity window duration, seconds.
    pub duration_s: f64,
    /// Scheduling priority of the rejected opportunity.
    pub priority: f64,
    /// Mean achievable information rate over the window, bit/s.
    pub mean_rate_bps: f64,
    /// Peak achievable information rate over the window, bit/s.
    pub peak_rate_bps: f64,
    /// Stable snake_case rejection reason (the core
    /// `RejectionReason::as_str` value): `"no_free_antenna"`,
    /// `"spacecraft_busy"`, or `"trim_below_floor"`.
    pub reason: String,
}

fn scheduled_contact_row(contact: &ScheduledContact) -> ScheduledContactRowDto {
    ScheduledContactRowDto {
        kind: "scheduled_contact".to_string(),
        spacecraft_id: contact.spacecraft_id.clone(),
        station_id: contact.station_id.clone(),
        antenna_index: contact.antenna_index,
        start_et_s: contact.start_et_s,
        end_et_s: contact.end_et_s,
        duration_s: contact.end_et_s - contact.start_et_s,
        busy_start_et_s: contact.busy_start_et_s,
        busy_end_et_s: contact.busy_end_et_s,
        trimmed: contact.trimmed,
        priority: contact.priority,
        mean_rate_bps: contact.mean_rate_bps,
        peak_rate_bps: contact.peak_rate_bps,
        scheduled_volume_bits: contact.scheduled_volume_bits,
    }
}

fn rejected_opportunity_row(rejected: &RejectedOpportunity) -> RejectedOpportunityRowDto {
    let opportunity = &rejected.opportunity;
    RejectedOpportunityRowDto {
        kind: "rejected_opportunity".to_string(),
        spacecraft_id: opportunity.spacecraft_id.clone(),
        station_id: opportunity.station_id.clone(),
        start_et_s: opportunity.start_et_s,
        end_et_s: opportunity.end_et_s,
        duration_s: opportunity.duration_s(),
        priority: opportunity.priority,
        mean_rate_bps: opportunity.mean_rate_bps,
        peak_rate_bps: opportunity.peak_rate_bps,
        reason: rejected.reason.as_str().to_string(),
    }
}

/// Build the `comms-schedule` output. Row order: every
/// `scheduled_contact` row in schedule order, then every
/// `rejected_opportunity` row in schedule order; the `kind` field
/// discriminates. The top-level json carries counts, the scalar metrics,
/// the metrics horizon, and the per-station / per-spacecraft summary
/// arrays ONLY (no duplicated row vectors — the frozen convention,
/// mirroring `build_access_output`).
fn build_comms_schedule_output(
    spacecraft_count: usize,
    station_count: usize,
    schedule: &Schedule,
    metrics: &ScheduleMetrics,
    time_span: (f64, f64),
) -> Result<OperationOutput, CliError> {
    let mut rows: Vec<Value> =
        Vec::with_capacity(schedule.contacts.len() + schedule.rejected.len());
    for contact in &schedule.contacts {
        rows.push(serde_json::to_value(scheduled_contact_row(contact)).map_err(CliError::from)?);
    }
    for rejected in &schedule.rejected {
        rows.push(
            serde_json::to_value(rejected_opportunity_row(rejected)).map_err(CliError::from)?,
        );
    }
    let total_scheduled_volume_bits: f64 = schedule
        .contacts
        .iter()
        .map(|c| c.scheduled_volume_bits)
        .sum();
    let station_utilization: Vec<Value> = metrics
        .station_utilization
        .iter()
        .map(|s| {
            json!({
                "station_id": s.station_id,
                "scheduled_contacts": s.scheduled_contacts,
                "busy_s": s.busy_s,
                "utilization": s.utilization,
            })
        })
        .collect();
    let spacecraft_volume: Vec<Value> = metrics
        .spacecraft_volume
        .iter()
        .map(|s| {
            json!({
                "spacecraft_id": s.spacecraft_id,
                "scheduled_contacts": s.scheduled_contacts,
                "scheduled_volume_bits": s.scheduled_volume_bits,
            })
        })
        .collect();
    let json = json!({
        "ok": true,
        "operation": "comms-schedule",
        "spacecraft_count": spacecraft_count,
        "station_count": station_count,
        "opportunity_count": schedule.contacts.len() + schedule.rejected.len(),
        "scheduled_count": metrics.scheduled_count,
        "rejected_count": metrics.rejected_count,
        "conflict_count": metrics.conflict_count,
        "satisfied_fraction": metrics.satisfied_fraction,
        "total_scheduled_volume_bits": total_scheduled_volume_bits,
        "time_span_et_s": [time_span.0, time_span.1],
        "station_utilization": station_utilization,
        "spacecraft_volume": spacecraft_volume,
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// Deserialize, lower, run, and shape the `comms-schedule` operation
/// (C8): one C2/C4 contact search per spacecraft-terminal pair through
/// the rayon [`ContactBatchService`], then the deterministic
/// [`GreedyPriorityScheduler`] against per-terminal capacity, then
/// [`ScheduleMetrics`] over the shared time span.
///
/// FROZEN rules: batch items in row-major order — spacecraft OUTER
/// (input order), terminals INNER (input order); ANY failed batch item
/// fails the whole operation with the FIRST error in input order
/// (partial schedules from failed engines are never emitted); every
/// spacecraft scenario must share ONE central body (the C4 central-mu
/// precedence then resolves once from the shared body); the default
/// time span is the INTERSECTION of the per-spacecraft absolute
/// trajectory spans.
fn run_comms_schedule(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    require_full_backend("comms-schedule", backend)?;
    let dto: CommsScheduleDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    let lowered = lower_comms_schedule(dto)?;

    // Propagate each spacecraft in input order; every scenario must
    // share ONE central body (the pairwise contact grid shares a single
    // resolved Doppler-rate mu).
    let describe = |central: &Option<String>| {
        central.clone().map_or_else(
            || "no central body".to_string(),
            |b| format!("central body '{b}'"),
        )
    };
    let mut propagated: Vec<PropagatedScheduleSpacecraft> =
        Vec::with_capacity(lowered.spacecraft.len());
    let mut shared_central: Option<(String, Option<String>)> = None;
    for sc in lowered.spacecraft {
        let (trajectory, scenario) = propagate_trajectory(sc.propagation, ctx)?;
        let central: Option<String> = scenario
            .central_body()
            .map(|body| body.as_str().to_string());
        drop(scenario);
        match &shared_central {
            None => shared_central = Some((sc.id.clone(), central)),
            Some((first_id, first_central)) => {
                if &central != first_central {
                    return Err(CliError::validation(format!(
                        "comms-schedule requires every spacecraft scenario to share one central \
                         body: spacecraft '{first_id}' has {}, but spacecraft '{}' has {}",
                        describe(first_central),
                        sc.id,
                        describe(&central)
                    ))
                    .at("/spec/spacecraft"));
                }
            }
        }
        propagated.push(PropagatedScheduleSpacecraft {
            id: sc.id,
            priority: sc.priority,
            comms: sc.comms,
            trajectory,
        });
    }
    // Defensive: the structural chain rejected an empty spacecraft list.
    let Some((_, central)) = shared_central else {
        return Err(
            CliError::validation("comms-schedule requires at least one spacecraft")
                .at("/spec/spacecraft"),
        );
    };
    let central_mu_km3_s2 = resolve_central_mu(lowered.central_mu_km3_s2, central.as_deref())?;

    // Time span: an explicit window wins; otherwise the INTERSECTION of
    // the per-spacecraft absolute trajectory spans (max of starts, min
    // of ends).
    let time_span = match lowered.time_span_et_s {
        Some([start, end]) => (start, end),
        None => {
            let mut span: Option<(f64, f64)> = None;
            for sc in &propagated {
                let candidate = absolute_trajectory_span(&sc.trajectory)?;
                span = Some(match span {
                    None => candidate,
                    Some((start, end)) => (start.max(candidate.0), end.min(candidate.1)),
                });
            }
            // Defensive: the structural chain rejected an empty list.
            let Some((start, end)) = span else {
                return Err(CliError::validation(
                    "comms-schedule requires at least one spacecraft",
                )
                .at("/spec/spacecraft"));
            };
            if start >= end {
                return Err(CliError::validation(format!(
                    "derived schedule time span [{start}, {end}] is empty: the spacecraft \
                     trajectory spans do not intersect; set time_span_et_s explicitly"
                ))
                .at("/spec/time_span_et_s"));
            }
            (start, end)
        }
    };

    // Batch items in the FROZEN row-major order: spacecraft OUTER (input
    // order), terminals INNER (input order); each item wraps one C2/C4
    // contact request exactly as `run_comms_contacts` builds per
    // terminal.
    let mut items: Vec<ContactBatchItem> =
        Vec::with_capacity(propagated.len() * lowered.terminals.len());
    for sc in &propagated {
        for terminal in &lowered.terminals {
            items.push(ContactBatchItem {
                spacecraft_id: sc.id.clone(),
                priority: sc.priority,
                request: ContactRequest {
                    link: LinkBudgetRequest {
                        trajectory: sc.trajectory.clone(),
                        terminal: terminal.clone(),
                        spacecraft_comms: sc.comms.clone(),
                        direction: lowered.direction,
                        transmitter: lowered.link.transmitter.clone(),
                        receiver: lowered.link.receiver.clone(),
                        bit_rate_bps: lowered.link.bit_rate_bps,
                        required_ebn0_db: lowered.link.required_ebn0_db,
                        time_span,
                        sample_step_s: lowered.sample_step_s,
                        // `RfPropagationConfig` is `Copy`: the one lowered
                        // config is shared by every pair.
                        rf_propagation: lowered.rf_propagation,
                        central_mu_km3_s2,
                        modem: lowered.modem.clone(),
                    },
                    closure_threshold_db: lowered.closure_threshold_db,
                    access_config: access_config_into_core(lowered.config.clone()),
                    // C9 documented deferral: comms-schedule carries no
                    // attitude block (opportunities stay ideal-pointing
                    // in v1).
                    attitude: None,
                },
            });
        }
    }

    // Run the batch; FROZEN: any failed item fails the whole operation
    // with the FIRST error in input order (partial schedules from failed
    // engines are not emitted). Opportunities flatten in item order.
    let response = ContactBatchService::run(items, ctx).map_err(CliError::from)?;
    let mut opportunities = Vec::new();
    for result in response.results {
        match result {
            ContactBatchItemResult::Ok(item) => opportunities.extend(item.opportunities),
            ContactBatchItemResult::Err(e) => return Err(CliError::from(e)),
        }
    }

    // Deterministic greedy scheduling against per-terminal capacity
    // (input order), then the metrics over the shared horizon.
    let scheduler = match lowered.trim_min_contact_s {
        Some(floor) => GreedyPriorityScheduler::with_trimming(floor)
            .map_err(|e| CliError::from(e).at("/spec/trim_min_contact_s"))?,
        None => GreedyPriorityScheduler::new(),
    };
    let capacities: Vec<StationCapacity> = lowered
        .terminals
        .iter()
        .map(StationCapacity::from_terminal)
        .collect();
    let schedule = scheduler
        .schedule(&opportunities, &capacities)
        .map_err(CliError::from)?;
    let metrics =
        ScheduleMetrics::compute(&schedule, &capacities, time_span).map_err(CliError::from)?;

    build_comms_schedule_output(
        propagated.len(),
        lowered.terminals.len(),
        &schedule,
        &metrics,
        time_span,
    )
}

/// Cheap structural validate-time mirror of [`run_comms_schedule`] (no
/// `Context`, no propagation, no batch, no scheduling): the full
/// [`lower_comms_schedule`] chain, then the structural constructor
/// lowering of every spacecraft's propagation block. `run` repeats these
/// checks implicitly through the shared chain and the core request
/// validation.
fn validate_comms_schedule(spec: Value) -> Result<(), CliError> {
    let dto: CommsScheduleDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    let lowered = lower_comms_schedule(dto)?;
    for (i, sc) in lowered.spacecraft.into_iter().enumerate() {
        analysis_propagation_into_core(
            sc.propagation,
            &format!("/spec/spacecraft/{i}/propagation"),
        )?;
    }
    Ok(())
}

// ── simulate-comms-network (N4) ──────────────────────────────────────────────

/// Lower the routing-policy string enum (wildcard-free match — a new DTO
/// variant fails to compile until it gets an arm here).
fn routing_policy_into_core(dto: RoutingPolicyDto) -> RoutingPolicyKind {
    match dto {
        RoutingPolicyDto::Greedy => RoutingPolicyKind::Greedy,
        RoutingPolicyDto::MinCostMaxFlow => RoutingPolicyKind::MinCostMaxFlow,
        RoutingPolicyDto::ContactGraphRouting => RoutingPolicyKind::ContactGraphRouting,
    }
}

/// Stable snake_case id of a routing policy (echoed in the output
/// json). Deliberately NOT routed through a serde `Serialize` derive:
/// the id doubles as a plain `&'static str` seam
/// ([`build_simulate_comms_network_output`]), where the derived
/// round-trip would allocate a `String` and add a fallible branch for
/// byte-identical output; the strings are pinned to the DTO's
/// `rename_all = "snake_case"` names by the `network_output_*` tests.
fn routing_policy_id(dto: RoutingPolicyDto) -> &'static str {
    match dto {
        RoutingPolicyDto::Greedy => "greedy",
        RoutingPolicyDto::MinCostMaxFlow => "min_cost_max_flow",
        RoutingPolicyDto::ContactGraphRouting => "contact_graph_routing",
    }
}

/// Lower the duplex flag (the DTO `share` key maps onto the domain
/// `downlink_share` — the FROZEN N4 reading: THE DECLARING EDGE'S OWN
/// transmit-time fraction of the shared step when both directions are
/// closed).
fn duplex_into_core(dto: DuplexDto) -> Duplex {
    match dto {
        DuplexDto::Fdd => Duplex::Fdd,
        DuplexDto::HalfDuplex { share } => Duplex::HalfDuplex {
            downlink_share: share,
        },
    }
}

/// Serialize a domain duplex flag back into the DTO JSON shape (the
/// per-edge response echo) THROUGH the derived [`DuplexDto`]
/// serializer, so the request schema and the echo share exactly one
/// serde shape (byte-identical to the old hand-rolled `json!` bodies —
/// pinned by `network_output_shaping_exact` and the N4 golden).
fn duplex_to_json(duplex: Duplex) -> Result<Value, CliError> {
    let dto = match duplex {
        Duplex::Fdd => DuplexDto::Fdd,
        Duplex::HalfDuplex { downlink_share } => DuplexDto::HalfDuplex {
            share: downlink_share,
        },
    };
    serde_json::to_value(dto).map_err(CliError::from)
}

/// Lower the node-kind string enum.
fn network_node_kind_into_core(dto: NetworkNodeKindDto) -> NodeKind {
    match dto {
        NetworkNodeKindDto::Spacecraft => NodeKind::Spacecraft,
        NetworkNodeKindDto::GroundStation => NodeKind::GroundStation,
    }
}

/// Lower one per-destination buffer through the core validated
/// constructor (`capacity_bits` absent means [`BufferCapacity::Infinite`]
/// — the FROZEN ground source/sink convention); errors anchor at `path`.
fn network_buffer_into_core(dto: &NetworkBufferDto, path: &str) -> Result<BufferSpec, CliError> {
    let capacity = match dto.capacity_bits {
        Some(bits) => BufferCapacity::FiniteBits(bits),
        None => BufferCapacity::Infinite,
    };
    BufferSpec::new(capacity, dto.initial_fill_bits).map_err(|e| CliError::from(e).at(path))
}

/// Lower occluder body keys onto core [`BodyId`]s and resolve them
/// against the registry (the [`relay_occluders_into_core`] recipe with a
/// caller-supplied path base).
fn occluders_into_core(occluders: &[String], base_path: &str) -> Result<Vec<BodyId>, CliError> {
    let ids: Vec<BodyId> = occluders
        .iter()
        .enumerate()
        .map(|(i, name)| {
            BodyId::new(name.clone()).map_err(|e| CliError::from(e).at(&format!("{base_path}/{i}")))
        })
        .collect::<Result<_, _>>()?;
    OcclusionConstraint::new(&ids).map_err(|e| CliError::from(e).at(base_path))?;
    Ok(ids)
}

/// Lower and run one edge-embedded propagation block, with lowering
/// errors anchored at the caller's per-edge path (the
/// [`propagate_user_trajectory`] recipe).
fn propagate_network_trajectory(
    dto: AnalysisPropagationDto,
    path: &str,
    ctx: Context<'_>,
) -> Result<(Trajectory, Validated<ScenarioSpec>), CliError> {
    let (request, scenario) = analysis_propagation_into_core(dto, path)?;
    let response = PropagationService::propagate(request, ctx).map_err(CliError::from)?;
    Ok((response.trajectory, Arc::unwrap_or_clone(scenario)))
}

/// The Tx-side transmitter name of one network edge (the name the N4
/// power transmit-load rule resolves): a ground edge names
/// `link.transmitter` (for a downlink that IS the spacecraft
/// transmitter; an uplink's ground Tx end is never powered — power on
/// ground nodes is rejected up front), a crosslink edge names its
/// `from`-side `transmitter`. `None` only for a structurally invalid
/// edge (neither engine spec), which the exclusivity rule rejects first.
fn network_edge_tx_transmitter(edge: &NetworkEdgeDto) -> Option<&str> {
    if let Some(ground) = &edge.ground {
        return Some(&ground.link.transmitter);
    }
    if let Some(crosslink) = &edge.crosslink {
        return Some(&crosslink.transmitter);
    }
    None
}

/// Stable snake_case id of a network node kind (rejection messages).
fn node_kind_id(kind: NetworkNodeKindDto) -> &'static str {
    match kind {
        NetworkNodeKindDto::Spacecraft => "spacecraft",
        NetworkNodeKindDto::GroundStation => "ground_station",
    }
}

/// Context-free mirror of the FROZEN core direction-vs-kind topology
/// rule (`graph::NetworkTopology::new`): uplink = ground to space,
/// downlink = space to ground, crosslink = space to space — so
/// `validate` rejects the same inconsistent edges `run` rejects at
/// topology build. `from`/`to` pair each endpoint id with its declared
/// node kind; rejections anchor at `base` (the edge).
fn validate_edge_direction_kinds(
    direction: LinkDirection,
    from: (&str, NetworkNodeKindDto),
    to: (&str, NetworkNodeKindDto),
    base: &str,
) -> Result<(), CliError> {
    let (expected_from, expected_to, rule) = match direction {
        LinkDirection::Uplink => (
            NetworkNodeKindDto::GroundStation,
            NetworkNodeKindDto::Spacecraft,
            "uplink = ground to space",
        ),
        LinkDirection::Downlink => (
            NetworkNodeKindDto::Spacecraft,
            NetworkNodeKindDto::GroundStation,
            "downlink = space to ground",
        ),
        LinkDirection::Crosslink => (
            NetworkNodeKindDto::Spacecraft,
            NetworkNodeKindDto::Spacecraft,
            "crosslink = space to space",
        ),
    };
    if from.1 != expected_from || to.1 != expected_to {
        return Err(CliError::validation(format!(
            "edge direction '{}' requires {} -> {} endpoints ({rule}), got {} ('{}') -> \
             {} ('{}')",
            direction.as_str(),
            node_kind_id(expected_from),
            node_kind_id(expected_to),
            node_kind_id(from.1),
            from.0,
            node_kind_id(to.1),
            to.0
        ))
        .at(base));
    }
    Ok(())
}

/// Anchor a core duplex-pairing rejection at the DECLARING edge the
/// message names (the FROZEN `validate_duplex_pairs` convention: every
/// rejection names `edges[<index>]`, declaring edge first), falling
/// back to the whole `/spec/edges` array when no index is present
/// (defensive — the parallel slices are built by the caller, so the
/// length rule can never fire).
fn duplex_rejection_at_edge(err: CliError) -> CliError {
    let index = err
        .message
        .split_once("edges[")
        .and_then(|(_, rest)| rest.split_once(']'))
        .and_then(|(digits, _)| digits.parse::<usize>().ok());
    match index {
        Some(e) => {
            let path = format!("/spec/edges/{e}/duplex");
            err.at(&path)
        }
        None => err.at("/spec/edges"),
    }
}

/// Core-lowered artifacts [`validate_network_structure`] hands the run
/// path so each block is lowered through the core validators exactly
/// ONCE per request: per-node power subsystems (parallel to
/// `spec.nodes`) and per-demand generation profiles (parallel to
/// `spec.demands`).
struct LoweredNetworkStructure {
    node_power: Vec<Option<PowerSubsystem>>,
    generations: Vec<DataGenerationProfile>,
}

/// Structural (Context-free) validation of the network DTO, shared by
/// the run and validate arms so `run` rejects everything `validate`
/// rejects (and vice versa for these classes). Every rejection carries
/// a JSON-pointer path; the core request/topology validation re-checks
/// the domain rules at run time (defense in depth, single validation
/// source for the numeric rules). Returns the once-lowered power and
/// generation artifacts for the run path ([`LoweredNetworkStructure`]).
///
/// Rules, in check order:
/// - (a) at least two nodes with valid unique ids; buffer destination
///   keys unique per node; buffer specs lower through the core
///   constructor;
/// - (b) power blocks on SPACECRAFT nodes only (ground Tx is UNGATED by
///   the FROZEN convention) and structurally lowerable (ONCE — the
///   lowered subsystem is reused by rule (e) and the run path);
/// - (c) at least one edge; per edge: endpoints name registered nodes,
///   no self-loops (the core topology rule), EXACTLY one of `ground` /
///   `crosslink` (the C5 mode-exclusivity precedent), direction
///   consistent with the endpoint node kinds
///   ([`validate_edge_direction_kinds`]), schedule intervals
///   well-formed, finite priority, closure threshold finite, link
///   numbers finite (ground), crosslink numbers finite with non-empty
///   chain names and registry-resolvable occluders, explicit central mu
///   valid;
/// - (d) duplex: the FROZEN N4 per-flag and reverse-pair rules,
///   delegated to the PURE transport-shared core home
///   (`network::graph::validate_duplex_pairs`) over the declared
///   `(from, to)` id pairs — never re-implemented here;
/// - (e) the power transmit-load rule: every Tx edge of a powered node
///   resolves a `loads.transmit_loads` entry by its Tx-side transmitter
///   name;
/// - (f) at least one demand; per demand: endpoints registered,
///   origin != destination, the origin registers a buffer keyed by the
///   destination and the destination registers its own self-store (the
///   core `validate_demands` mirror), generation profile lowers through
///   the core validator (ONCE — reused by the run path);
/// - (g) contention: receivers name registered nodes (at most one entry
///   per node), `antenna_count` in 1..=[`MAX_ANTENNA_COUNT`],
///   setup/teardown finite and non-negative, `min_contact_s` finite and
///   strictly positive when present;
/// - (h) the shared grid numbers: `sample_step_s` and `time_span_et_s`
///   (the shared C2 rule), `sim_step_s`, and `overhead_efficiency`.
fn validate_network_structure(dto: &CommsNetworkDto) -> Result<LoweredNetworkStructure, CliError> {
    // (a) Nodes: at least two (a network moves bits BETWEEN nodes),
    //     non-empty unique ids, unique buffer keys, core-lowered specs.
    if dto.nodes.len() < 2 {
        return Err(CliError::validation(format!(
            "simulate-comms-network requires at least two nodes, got {}",
            dto.nodes.len()
        ))
        .at("/spec/nodes"));
    }
    let mut node_kinds: std::collections::HashMap<&str, NetworkNodeKindDto> =
        std::collections::HashMap::new();
    let mut node_power: Vec<Option<PowerSubsystem>> = Vec::with_capacity(dto.nodes.len());
    for (i, node) in dto.nodes.iter().enumerate() {
        if node.id.trim().is_empty() {
            return Err(CliError::validation(
                "network node id must be non-empty (edges, buffers, demands, and reports \
                 are keyed by node id)",
            )
            .at(&format!("/spec/nodes/{i}/id")));
        }
        if node_kinds.insert(node.id.as_str(), node.kind).is_some() {
            return Err(CliError::validation(format!(
                "duplicate node id '{}': buffers and reports are keyed by node id, so \
                 every node needs a unique one",
                node.id
            ))
            .at(&format!("/spec/nodes/{i}/id")));
        }
        let mut destinations: std::collections::HashSet<&str> = std::collections::HashSet::new();
        for (j, buffer) in node.buffers.iter().enumerate() {
            if buffer.destination.trim().is_empty() {
                return Err(CliError::validation(
                    "buffer destination must be non-empty (per-destination buffers are \
                     keyed by final-destination node id)",
                )
                .at(&format!("/spec/nodes/{i}/buffers/{j}/destination")));
            }
            if !destinations.insert(buffer.destination.as_str()) {
                return Err(CliError::validation(format!(
                    "duplicate buffer destination '{}' on node '{}': per-destination \
                     buffers are keyed uniquely (merging them silently would hide a \
                     capacity error)",
                    buffer.destination, node.id
                ))
                .at(&format!("/spec/nodes/{i}/buffers/{j}/destination")));
            }
            network_buffer_into_core(buffer, &format!("/spec/nodes/{i}/buffers/{j}"))?;
        }
        // (b) Power on spacecraft only (the FROZEN ground-Tx-ungated
        //     convention), lowered through the core validators ONCE —
        //     the transmit-load rule (e) and the run path reuse the
        //     result. The transmit-load rule runs after the edges are
        //     checked.
        if node.power.is_some() && node.kind != NetworkNodeKindDto::Spacecraft {
            return Err(CliError::validation(format!(
                "node '{}' is not a spacecraft: the power block gates SPACECRAFT \
                 transmit edges only (ground Tx is ungated by the frozen convention)",
                node.id
            ))
            .at(&format!("/spec/nodes/{i}/power")));
        }
        node_power.push(
            node.power
                .as_ref()
                .map(|power| power_into_core(power.clone(), &format!("/spec/nodes/{i}/power")))
                .transpose()?,
        );
    }

    // (c) Edges: at least one; per-edge structural rules.
    if dto.edges.is_empty() {
        return Err(CliError::validation(
            "simulate-comms-network requires at least one edge (an edgeless network \
             moves nothing)",
        )
        .at("/spec/edges"));
    }
    for (i, edge) in dto.edges.iter().enumerate() {
        let base = format!("/spec/edges/{i}");
        let resolve_kind = |field: &str, value: &str| -> Result<NetworkNodeKindDto, CliError> {
            node_kinds.get(value).copied().ok_or_else(|| {
                CliError::validation(format!(
                    "edge {field} '{value}' does not name a registered node"
                ))
                .at(&format!("{base}/{field}"))
            })
        };
        let from_kind = resolve_kind("from", &edge.from)?;
        let to_kind = resolve_kind("to", &edge.to)?;
        // The core topology self-loop rule, mirrored Context-free (a
        // network edge moves bits between two DISTINCT nodes; a
        // half-duplex self-loop would even pair with itself under the
        // reverse-pair rule).
        if edge.from == edge.to {
            return Err(CliError::validation(format!(
                "edge from and to are both '{}': self-loops are not allowed (the core \
                 topology rule — an edge moves bits between two distinct nodes)",
                edge.from
            ))
            .at(&base));
        }
        match (&edge.ground, &edge.crosslink) {
            (Some(_), Some(_)) => {
                return Err(CliError::validation(
                    "provide exactly one of ground or crosslink per edge (both present)",
                )
                .at(&base));
            }
            (None, None) => {
                return Err(CliError::validation(
                    "provide exactly one of ground or crosslink per edge (neither present)",
                )
                .at(&base));
            }
            (Some(ground), None) => {
                // FROZEN direction-vs-kind consistency (the core
                // topology rule): the ground edge's direction is READ
                // from its embedded link selection.
                validate_edge_direction_kinds(
                    direction_into_core(&ground.link.direction),
                    (&edge.from, from_kind),
                    (&edge.to, to_kind),
                    &base,
                )?;
                validate_link_numbers(&ground.link)
                    .map_err(|e| e.at(&format!("{base}/ground/link")))?;
                validate_closure_threshold(ground.closure_threshold_db)
                    .map_err(|e| e.at(&format!("{base}/ground/closure_threshold_db")))?;
                if let Some(mu_km3_s2) = ground.central_mu_km3_s2 {
                    validate_explicit_central_mu(mu_km3_s2)
                        .map_err(|e| e.at(&format!("{base}/ground/central_mu_km3_s2")))?;
                }
            }
            (None, Some(crosslink)) => {
                // FROZEN direction-vs-kind consistency: a crosslink
                // edge is inherently space to space.
                validate_edge_direction_kinds(
                    LinkDirection::Crosslink,
                    (&edge.from, from_kind),
                    (&edge.to, to_kind),
                    &base,
                )?;
                validate_link_rate_numbers(
                    "crosslink",
                    crosslink.bit_rate_bps,
                    crosslink.required_ebn0_db,
                    &format!("{base}/crosslink"),
                )?;
                for (field, value) in [
                    ("transmitter", &crosslink.transmitter),
                    ("receiver", &crosslink.receiver),
                ] {
                    if value.trim().is_empty() {
                        return Err(CliError::validation(format!(
                            "crosslink {field} name must be non-empty"
                        ))
                        .at(&format!("{base}/crosslink/{field}")));
                    }
                }
                if !crosslink.skimming_altitude_km.is_finite()
                    || crosslink.skimming_altitude_km < 0.0
                {
                    return Err(CliError::validation(format!(
                        "crosslink skimming_altitude_km must be finite and non-negative, \
                         got {}",
                        crosslink.skimming_altitude_km
                    ))
                    .at(&format!("{base}/crosslink/skimming_altitude_km")));
                }
                occluders_into_core(&crosslink.occluders, &format!("{base}/crosslink/occluders"))?;
                validate_closure_threshold(crosslink.closure_threshold_db)
                    .map_err(|e| e.at(&format!("{base}/crosslink/closure_threshold_db")))?;
                if let Some(mu_km3_s2) = crosslink.central_mu_km3_s2 {
                    validate_explicit_central_mu(mu_km3_s2)
                        .map_err(|e| e.at(&format!("{base}/crosslink/central_mu_km3_s2")))?;
                }
            }
        }
        if let Some(intervals) = &edge.schedule {
            validate_schedule_intervals_at(intervals, &format!("{base}/schedule"))?;
        }
        if !edge.priority.is_finite() {
            return Err(CliError::validation(format!(
                "edge priority must be finite, got {}",
                edge.priority
            ))
            .at(&format!("{base}/priority")));
        }
    }

    // (d) Duplex flags plus the FROZEN N4 reverse-pair rule — delegated
    //     to the PURE transport-shared core home
    //     (`network::graph::validate_duplex_pairs`) over the declared
    //     `(from, to)` id pairs, NEVER re-implemented here: a drifted
    //     config mirror once paired a half-duplex self-loop with itself
    //     (the self-loop rule in (c) plus the shared core body close
    //     that class for good). The core message names the offending
    //     `edges[index]`; the pointer re-anchors at that edge's duplex
    //     block.
    let endpoints: Vec<(&str, &str)> = dto
        .edges
        .iter()
        .map(|edge| (edge.from.as_str(), edge.to.as_str()))
        .collect();
    let duplexes: Vec<Duplex> = dto
        .edges
        .iter()
        .map(|edge| duplex_into_core(edge.duplex))
        .collect();
    validate_duplex_pairs(&endpoints, &duplexes)
        .map_err(|err| duplex_rejection_at_edge(CliError::from(err)))?;

    // (e) The power transmit-load rule (the Context-free mirror of the
    //     P4 service rule): every Tx edge of a powered node resolves a
    //     named transmit load by its Tx-side transmitter name (the
    //     subsystem was lowered ONCE in rule (b)).
    for ((i, node), power) in dto.nodes.iter().enumerate().zip(&node_power) {
        let Some(power) = power else { continue };
        for (e, edge) in dto.edges.iter().enumerate() {
            if edge.from != node.id {
                continue;
            }
            let Some(transmitter) = network_edge_tx_transmitter(edge) else {
                continue; // unreachable past rule (c); never panic here
            };
            if power.loads().transmit_load_w(transmitter).is_none() {
                return Err(CliError::validation(format!(
                    "power.loads.transmit_loads on node '{}' must name the transmitter \
                     '{transmitter}' of its Tx edge {e} ('{}' -> '{}'): the transmit \
                     gate needs its load",
                    node.id, edge.from, edge.to
                ))
                .at(&format!("/spec/nodes/{i}/power/loads")));
            }
        }
    }

    // (f) Demands: at least one; registered distinct endpoints; the
    //     FROZEN core `validate_demands` buffer rules mirrored
    //     Context-free (run rejects both at topology build); the core
    //     generation validator as the single numeric source (lowered
    //     ONCE — the run path reuses the profiles).
    if dto.demands.is_empty() {
        return Err(CliError::validation(
            "simulate-comms-network requires at least one demand (the march moves \
             traffic, not bare geometry)",
        )
        .at("/spec/demands"));
    }
    let mut generations: Vec<DataGenerationProfile> = Vec::with_capacity(dto.demands.len());
    for (i, demand) in dto.demands.iter().enumerate() {
        for (field, value) in [
            ("origin", &demand.origin),
            ("destination", &demand.destination),
        ] {
            if !node_kinds.contains_key(value.as_str()) {
                return Err(CliError::validation(format!(
                    "demand {field} '{value}' does not name a registered node"
                ))
                .at(&format!("/spec/demands/{i}/{field}")));
            }
        }
        if demand.origin == demand.destination {
            return Err(CliError::validation(format!(
                "demand origin and destination must differ, got '{}' for both",
                demand.origin
            ))
            .at(&format!("/spec/demands/{i}")));
        }
        // Both endpoints registered above, so the finds are always
        // `Some`; the `if let` guards keep transport code panic-free.
        if let Some(node) = dto.nodes.iter().find(|node| node.id == demand.origin)
            && !node
                .buffers
                .iter()
                .any(|buffer| buffer.destination == demand.destination)
        {
            return Err(CliError::validation(format!(
                "demand origin '{}' registers no buffer for destination '{}' — \
                 per-destination buffers are declared up front",
                demand.origin, demand.destination
            ))
            .at(&format!("/spec/demands/{i}/origin")));
        }
        if let Some(node) = dto.nodes.iter().find(|node| node.id == demand.destination)
            && !node
                .buffers
                .iter()
                .any(|buffer| buffer.destination == demand.destination)
        {
            return Err(CliError::validation(format!(
                "demand destination '{}' registers no self-store buffer — the delivery \
                 target must exist",
                demand.destination
            ))
            .at(&format!("/spec/demands/{i}/destination")));
        }
        generations.push(generation_into_core(
            demand.generation.clone(),
            &format!("/spec/demands/{i}/generation"),
        )?);
    }

    // (g) Contention: registered receivers, one entry per node, the
    //     antenna/gap/floor bounds (the C8 StationCapacity rules).
    if let Some(contention) = &dto.contention {
        if contention.receivers.is_empty() {
            return Err(CliError::validation(
                "contention.receivers must be non-empty (an empty contention block \
                 would silently schedule nothing)",
            )
            .at("/spec/contention/receivers"));
        }
        let mut receiver_nodes: std::collections::HashSet<&str> = std::collections::HashSet::new();
        for (i, receiver) in contention.receivers.iter().enumerate() {
            if !node_kinds.contains_key(receiver.node.as_str()) {
                return Err(CliError::validation(format!(
                    "contention receiver node '{}' does not name a registered node",
                    receiver.node
                ))
                .at(&format!("/spec/contention/receivers/{i}/node")));
            }
            if !receiver_nodes.insert(receiver.node.as_str()) {
                return Err(CliError::validation(format!(
                    "duplicate contention receiver node '{}': antenna capacity is keyed \
                     by receiving node (at most one entry per node)",
                    receiver.node
                ))
                .at(&format!("/spec/contention/receivers/{i}/node")));
            }
            if receiver.antenna_count == 0 || receiver.antenna_count > MAX_ANTENNA_COUNT {
                return Err(CliError::validation(format!(
                    "contention receiver antenna_count must be within \
                     1..={MAX_ANTENNA_COUNT}, got {}",
                    receiver.antenna_count
                ))
                .at(&format!("/spec/contention/receivers/{i}/antenna_count")));
            }
            for (field, value) in [
                ("setup_s", receiver.setup_s),
                ("teardown_s", receiver.teardown_s),
            ] {
                if !value.is_finite() || value < 0.0 {
                    return Err(CliError::validation(format!(
                        "contention receiver {field} must be finite and non-negative, \
                         got {value}"
                    ))
                    .at(&format!("/spec/contention/receivers/{i}/{field}")));
                }
            }
        }
        validate_contact_floor(
            "contention min_contact_s",
            contention.min_contact_s,
            "/spec/contention/min_contact_s",
        )?;
    }

    // (h) The shared grid numbers (the C2/C6 checks over the top-level
    //     span the operation copies into every embedded request).
    validate_sampling(dto.sample_step_s, Some(dto.time_span_et_s))?;
    validate_sim_step(dto.sim_step_s)?;
    validate_overhead_efficiency(dto.overhead_efficiency)?;
    Ok(LoweredNetworkStructure {
        node_power,
        generations,
    })
}

/// Lower one ground-edge engine spec onto a core [`ContactRequest`] over
/// the shared grid, propagating the spacecraft-side trajectory (the
/// [`run_simulate_comms`] contact lowering with per-edge error paths; NO
/// attitude block on the network surface — documented v1 deferral).
fn network_ground_contact_into_core(
    dto: NetworkGroundContactDto,
    time_span: (f64, f64),
    sample_step_s: f64,
    base: &str,
    ctx: Context<'_>,
) -> Result<ContactRequest, CliError> {
    let terminal =
        ground_terminal_into_core(dto.ground_terminal, &format!("{base}/ground_terminal"))?;
    let spacecraft_comms =
        comms_subsystem_into_core(dto.spacecraft_comms, &format!("{base}/spacecraft_comms"))?;
    let direction = direction_into_core(&dto.link.direction);
    let rf_propagation = rf_propagation_into_core(dto.rf_propagation);
    let modem = dto
        .modem
        .map(|modem| modem_into_core(modem, &format!("{base}/modem")))
        .transpose()?;
    let (trajectory, scenario) =
        propagate_network_trajectory(dto.propagation, &format!("{base}/propagation"), ctx)?;
    let central: Option<String> = scenario
        .central_body()
        .map(|body| body.as_str().to_string());
    drop(scenario);
    let central_mu_km3_s2 = resolve_central_mu(dto.central_mu_km3_s2, central.as_deref())?;
    Ok(ContactRequest {
        link: LinkBudgetRequest {
            trajectory,
            terminal,
            spacecraft_comms,
            direction,
            transmitter: dto.link.transmitter,
            receiver: dto.link.receiver,
            bit_rate_bps: dto.link.bit_rate_bps,
            required_ebn0_db: dto.link.required_ebn0_db,
            time_span,
            sample_step_s,
            rf_propagation,
            central_mu_km3_s2,
            modem,
        },
        closure_threshold_db: dto.closure_threshold_db,
        access_config: access_config_into_core(dto.config),
        attitude: None,
    })
}

/// Lower one crosslink-edge engine spec onto a core
/// [`CrosslinkContactRequest`] over the shared grid, propagating BOTH
/// spacecraft trajectories (the C5 [`LinkEnd::SpacecraftAntenna`]
/// lowering; the edge's `from` endpoint is the TX side). The FROZEN C4
/// central-mu precedence resolves against the TX scenario's central body
/// (core validation requires matching frame origins at both ends).
fn network_crosslink_contact_into_core(
    dto: NetworkCrosslinkContactDto,
    time_span: (f64, f64),
    sample_step_s: f64,
    base: &str,
    ctx: Context<'_>,
) -> Result<CrosslinkContactRequest, CliError> {
    let tx_comms = comms_subsystem_into_core(dto.tx_comms, &format!("{base}/tx_comms"))?;
    let rx_comms = comms_subsystem_into_core(dto.rx_comms, &format!("{base}/rx_comms"))?;
    let occluders = occluders_into_core(&dto.occluders, &format!("{base}/occluders"))?;
    let rf_propagation = rf_propagation_into_core(dto.rf_propagation);
    let modem = dto
        .modem
        .map(|modem| modem_into_core(modem, &format!("{base}/modem")))
        .transpose()?;
    let (tx_trajectory, tx_scenario) =
        propagate_network_trajectory(dto.tx_propagation, &format!("{base}/tx_propagation"), ctx)?;
    let central: Option<String> = tx_scenario
        .central_body()
        .map(|body| body.as_str().to_string());
    drop(tx_scenario);
    let central_mu_km3_s2 = resolve_central_mu(dto.central_mu_km3_s2, central.as_deref())?;
    let (rx_trajectory, rx_scenario) =
        propagate_network_trajectory(dto.rx_propagation, &format!("{base}/rx_propagation"), ctx)?;
    drop(rx_scenario);
    Ok(CrosslinkContactRequest {
        link: LinkSpec {
            tx: LinkEnd::SpacecraftAntenna {
                trajectory: tx_trajectory,
                comms: tx_comms,
            },
            transmitter: dto.transmitter,
            rx: LinkEnd::SpacecraftAntenna {
                trajectory: rx_trajectory,
                comms: rx_comms,
            },
            receiver: dto.receiver,
            bit_rate_bps: dto.bit_rate_bps,
            required_ebn0_db: dto.required_ebn0_db,
            rf_propagation,
            modem,
        },
        occluders,
        skimming_altitude_km: dto.skimming_altitude_km,
        closure_threshold_db: dto.closure_threshold_db,
        time_span,
        sample_step_s,
        central_mu_km3_s2,
        access_config: access_config_into_core(dto.config),
    })
}

/// One RAW contact window of a network edge report (`windows` entries;
/// report windows stay RAW — schedule/contention gates surface only
/// through the `closed` column).
#[derive(Debug, Serialize)]
pub struct NetworkWindowDto {
    /// Window start epoch (TDB seconds past J2000).
    pub start_et_s: f64,
    /// Window end epoch (TDB seconds past J2000).
    pub end_et_s: f64,
    /// Window duration (seconds).
    pub duration_s: f64,
}

/// One per-edge report of a `simulate-comms-network` response: identity,
/// duplex echo, RAW windows, the lowered capacity/gate columns, and the
/// marched integer-bit transfer series.
#[derive(Debug, Serialize)]
pub struct NetworkEdgeReportDto {
    /// Transmitting node id.
    pub from: String,
    /// Receiving node id.
    pub to: String,
    /// Edge direction (`uplink` | `downlink` | `crosslink`, READ from
    /// the embedded engine request).
    pub direction: String,
    /// Duplex echo of the request edge (the DTO JSON shape).
    pub duplex: Value,
    /// Number of RAW contact windows.
    pub pass_count: usize,
    /// RAW contact windows.
    pub windows: Vec<NetworkWindowDto>,
    /// Per-sample throughput-convention rate, bit/s.
    pub rate_bps: Vec<f64>,
    /// Per-sample drain-eligibility gate.
    pub closed: Vec<bool>,
    /// WHOLE bits the edge moved during each step (the single-rounding-
    /// point integer-bit series; the final sample is always 0).
    pub transferred_bits_step: Vec<u64>,
    /// Exact sum of `transferred_bits_step`, whole bits.
    pub total_transferred_bits: u64,
}

/// One per-(node, destination) buffer fill series (whole bits,
/// state-at-sample).
#[derive(Debug, Serialize)]
pub struct NetworkBufferSeriesDto {
    /// Node holding the buffer.
    pub node: String,
    /// FINAL destination keying the buffer.
    pub destination: String,
    /// Fill at each sim sample, whole bits.
    pub fill_bits: Vec<u64>,
}

/// Per-destination delivery-latency totals (`latency_bit_steps_sum` is
/// an EXACT `u128` accumulator and serializes as a DECIMAL STRING —
/// exactness over convenience; every other bit total is a JSON `u64`).
#[derive(Debug, Serialize)]
pub struct NetworkLatencyDto {
    /// FINAL destination these totals cover.
    pub destination: String,
    /// Total bits delivered to the destination's self-store.
    pub delivered_bits: u64,
    /// Minimum latency over delivered cohorts, steps (`null` when
    /// nothing was delivered).
    pub min_latency_steps: Option<u64>,
    /// Maximum latency over delivered cohorts, steps (`null` when
    /// nothing was delivered).
    pub max_latency_steps: Option<u64>,
    /// Exact sum of `bits * latency_steps` over delivered cohorts, as a
    /// decimal string (`u128` — never rounded through a float).
    pub latency_bit_steps_sum: String,
    /// Mean latency, seconds (`null` when nothing was delivered).
    pub mean_latency_s: Option<f64>,
}

/// One per-powered-node power report (the N4 transmit-gate telemetry).
#[derive(Debug, Serialize)]
pub struct NetworkPowerReportDto {
    /// The powered node id.
    pub node: String,
    /// Battery energy at each sim sample, Wh (starts FULL — the frozen
    /// C7 convention).
    pub battery_wh: Vec<f64>,
    /// Actual total load drawn during each step, W.
    pub total_load_w: Vec<f64>,
    /// Per-step transmit-suppression flag.
    pub transmit_suppressed: Vec<bool>,
    /// Minimum battery energy over the series, Wh.
    pub min_battery_wh: f64,
    /// Number of transmit-suppressed steps.
    pub transmit_suppressed_steps: usize,
}

/// One scheduled Tx-to-Rx contact of the N4 contention report.
#[derive(Debug, Serialize)]
pub struct NetworkScheduledContactDto {
    /// Transmitting node id.
    pub tx_id: String,
    /// Receiving node id.
    pub rx_id: String,
    /// Zero-based antenna index at the receiving node.
    pub antenna_index: usize,
    /// Scheduled contact start, absolute `et` seconds.
    pub start_et_s: f64,
    /// Scheduled contact end, absolute `et` seconds.
    pub end_et_s: f64,
    /// Antenna busy start (`start - setup_s`).
    pub busy_start_et_s: f64,
    /// Antenna busy end (`end + teardown_s`).
    pub busy_end_et_s: f64,
    /// Whether the contact was trimmed from its opportunity window.
    pub trimmed: bool,
    /// Mean achievable information rate over the opportunity, bit/s.
    pub mean_rate_bps: f64,
    /// Peak achievable information rate over the opportunity, bit/s.
    pub peak_rate_bps: f64,
    /// Scheduling priority of the placed opportunity.
    pub priority: f64,
    /// Scheduled volume, bits (`mean_rate_bps * (end - start)`).
    pub scheduled_volume_bits: f64,
}

/// One rejected Tx-to-Rx opportunity of the N4 contention report.
#[derive(Debug, Serialize)]
pub struct NetworkRejectedOpportunityDto {
    /// Transmitting node id.
    pub tx_id: String,
    /// Receiving node id.
    pub rx_id: String,
    /// Opportunity start, absolute `et` seconds.
    pub start_et_s: f64,
    /// Opportunity end, absolute `et` seconds.
    pub end_et_s: f64,
    /// Mean achievable information rate, bit/s.
    pub mean_rate_bps: f64,
    /// Peak achievable information rate, bit/s.
    pub peak_rate_bps: f64,
    /// Scheduling priority.
    pub priority: f64,
    /// Stable snake_case rejection reason (`no_free_antenna` |
    /// `tx_node_busy` | `trim_below_floor`).
    pub reason: String,
}

/// Build the `simulate-comms-network` output: ONE structured JSON object
/// (no ndjson rows — the response is inherently nested, and duplicating
/// its vectors into rows would violate the no-duplication convention;
/// the `cr3bp`/`transfers` single-json precedent). Integer-bit totals
/// are exact JSON integers; `latency_bit_steps_sum` is a decimal string
/// (`u128`); float channels round-trip bitwise through serde_json's
/// shortest-roundtrip formatting (the python/CLI parity oracle).
fn build_simulate_comms_network_output(
    response: &CommsNetworkSimulationResponse,
    policy: &'static str,
) -> Result<OperationOutput, CliError> {
    let mut edges = Vec::with_capacity(response.edges.len());
    for report in &response.edges {
        // Exact integer sum (u128 accumulator, loud on the impossible
        // u64 overflow — never a silent wrap or saturation).
        let total: u128 = report
            .transferred_bits_step
            .iter()
            .map(|&bits| u128::from(bits))
            .sum();
        let total_transferred_bits = u64::try_from(total).map_err(|_| {
            CliError::runtime(format!(
                "edge '{}' -> '{}' total transferred bits {total} overflows u64; the \
                 integer-bit accounting contract was violated",
                report.from, report.to
            ))
        })?;
        edges.push(NetworkEdgeReportDto {
            from: report.from.to_string(),
            to: report.to.to_string(),
            direction: report.direction.as_str().to_string(),
            duplex: duplex_to_json(report.duplex)?,
            pass_count: report.pass_count,
            windows: report
                .windows
                .iter()
                .map(|w| NetworkWindowDto {
                    start_et_s: w.start_epoch_et,
                    end_et_s: w.end_epoch_et,
                    duration_s: w.duration_s,
                })
                .collect(),
            rate_bps: report.rate_bps.clone(),
            closed: report.closed.clone(),
            transferred_bits_step: report.transferred_bits_step.clone(),
            total_transferred_bits,
        });
    }

    let buffers: Vec<NetworkBufferSeriesDto> = response
        .buffer_series
        .iter()
        .map(|series| NetworkBufferSeriesDto {
            node: series.node.to_string(),
            destination: series.destination.to_string(),
            fill_bits: series.fill_bits.clone(),
        })
        .collect();

    let latency: Vec<NetworkLatencyDto> = response
        .latency
        .iter()
        .map(|row| NetworkLatencyDto {
            destination: row.destination.to_string(),
            delivered_bits: row.delivered_bits,
            min_latency_steps: row.min_latency_steps,
            max_latency_steps: row.max_latency_steps,
            latency_bit_steps_sum: row.latency_bit_steps_sum.to_string(),
            mean_latency_s: row.mean_latency_s,
        })
        .collect();

    let power: Vec<NetworkPowerReportDto> = response
        .power
        .iter()
        .map(|report| NetworkPowerReportDto {
            node: report.node.to_string(),
            battery_wh: report.battery_wh.clone(),
            total_load_w: report.total_load_w.clone(),
            transmit_suppressed: report.transmit_suppressed.clone(),
            min_battery_wh: report.min_battery_wh,
            transmit_suppressed_steps: report.transmit_suppressed_steps,
        })
        .collect();

    let schedule: Option<Value> = match &response.schedule {
        None => None,
        Some(report) => {
            let contacts: Vec<NetworkScheduledContactDto> = report
                .contacts
                .iter()
                .map(|c| NetworkScheduledContactDto {
                    tx_id: c.tx_id.clone(),
                    rx_id: c.rx_id.clone(),
                    antenna_index: c.antenna_index,
                    start_et_s: c.start_et_s,
                    end_et_s: c.end_et_s,
                    busy_start_et_s: c.busy_start_et_s,
                    busy_end_et_s: c.busy_end_et_s,
                    trimmed: c.trimmed,
                    mean_rate_bps: c.mean_rate_bps,
                    peak_rate_bps: c.peak_rate_bps,
                    priority: c.priority,
                    scheduled_volume_bits: c.scheduled_volume_bits,
                })
                .collect();
            let rejected: Vec<NetworkRejectedOpportunityDto> = report
                .rejected
                .iter()
                .map(|r| NetworkRejectedOpportunityDto {
                    tx_id: r.opportunity.tx_id.clone(),
                    rx_id: r.opportunity.rx_id.clone(),
                    start_et_s: r.opportunity.start_et_s,
                    end_et_s: r.opportunity.end_et_s,
                    mean_rate_bps: r.opportunity.mean_rate_bps,
                    peak_rate_bps: r.opportunity.peak_rate_bps,
                    priority: r.opportunity.priority,
                    reason: r.reason.as_str().to_string(),
                })
                .collect();
            Some(json!({
                "strategy_id": report.strategy_id,
                "contacts": serde_json::to_value(contacts).map_err(CliError::from)?,
                "rejected": serde_json::to_value(rejected).map_err(CliError::from)?,
            }))
        }
    };

    let summary = &response.summary;
    let dropped_by_destination: Vec<Value> = summary
        .dropped_bits_by_destination
        .iter()
        .map(|(destination, bits)| {
            json!({ "destination": destination.to_string(), "dropped_bits": bits })
        })
        .collect();

    let json = json!({
        "ok": true,
        "operation": "simulate-comms-network",
        "policy": policy,
        "sample_count": summary.sample_count,
        "times_et_s": response.times_s,
        "edges": serde_json::to_value(edges).map_err(CliError::from)?,
        "buffers": serde_json::to_value(buffers).map_err(CliError::from)?,
        "latency": serde_json::to_value(latency).map_err(CliError::from)?,
        "power": serde_json::to_value(power).map_err(CliError::from)?,
        "schedule": schedule,
        "summary": {
            "generated_bits": summary.generated_bits,
            "delivered_bits": summary.delivered_bits,
            "dropped_bits": summary.dropped_bits,
            "in_transit_end_bits": summary.in_transit_end_bits,
            "dropped_bits_by_destination": dropped_by_destination,
            "sample_count": summary.sample_count,
        },
    });
    Ok(OperationOutput::single(json))
}

/// Deserialize, lower, run, and shape the `simulate-comms-network`
/// operation (N4): the multi-node store-and-forward network march over
/// the [`CommsNetworkSimulationService`] domain seam.
///
/// Order: the shared structural checks FIRST (run must reject everything
/// validate rejects), then per-edge engine lowering — each embedded
/// propagation block runs [`PropagationService`] and the shared
/// `time_span_et_s` / `sample_step_s` pair is copied into every engine
/// request (the FROZEN one-shared-sim-grid rule holds by construction) —
/// then node/demand/contention lowering, the core request validation
/// (the single domain validation source: direction-vs-kind, duplex
/// reverse pairs, power resolution, grid caps), and ONE deterministic
/// service run.
pub fn run_simulate_comms_network(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    require_full_backend("simulate-comms-network", backend)?;
    let dto: CommsNetworkDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    let lowered = validate_network_structure(&dto)?;

    let policy = routing_policy_into_core(dto.policy);
    let policy_id = routing_policy_id(dto.policy);
    let time_span = (dto.time_span_et_s[0], dto.time_span_et_s[1]);

    // Nodes: buffers through the core constructor; the optional C7
    // power blocks were lowered ONCE by the shared structural pass
    // (spacecraft-only checked there too) and are reused here.
    let mut nodes = Vec::with_capacity(dto.nodes.len());
    for ((i, node), power) in dto.nodes.into_iter().enumerate().zip(lowered.node_power) {
        let mut buffers = Vec::with_capacity(node.buffers.len());
        for (j, buffer) in node.buffers.iter().enumerate() {
            let spec = network_buffer_into_core(buffer, &format!("/spec/nodes/{i}/buffers/{j}"))?;
            buffers.push((buffer.destination.clone(), spec));
        }
        nodes.push(NetworkNodeRequest {
            id: node.id,
            kind: network_node_kind_into_core(node.kind),
            buffers,
            power,
        });
    }

    // Edges: exactly one engine spec each (checked above); the embedded
    // propagations run here, per-edge error paths throughout.
    let mut edges = Vec::with_capacity(dto.edges.len());
    for (i, edge) in dto.edges.into_iter().enumerate() {
        let base = format!("/spec/edges/{i}");
        let contact = match (edge.ground, edge.crosslink) {
            (Some(ground), None) => {
                NetworkEdgeContactRequest::Ground(network_ground_contact_into_core(
                    ground,
                    time_span,
                    dto.sample_step_s,
                    &format!("{base}/ground"),
                    ctx,
                )?)
            }
            (None, Some(crosslink)) => {
                NetworkEdgeContactRequest::Crosslink(network_crosslink_contact_into_core(
                    crosslink,
                    time_span,
                    dto.sample_step_s,
                    &format!("{base}/crosslink"),
                    ctx,
                )?)
            }
            // Defensive: the exclusivity rule fired in
            // `validate_network_structure`; never panic in transport
            // code.
            _ => {
                return Err(CliError::validation(
                    "provide exactly one of ground or crosslink per edge",
                )
                .at(&base));
            }
        };
        edges.push(NetworkEdgeRequest {
            from: edge.from,
            to: edge.to,
            contact,
            schedule: edge.schedule.map(|intervals| {
                intervals
                    .into_iter()
                    .map(|[start, end]| (start, end))
                    .collect()
            }),
            duplex: duplex_into_core(edge.duplex),
            priority: edge.priority,
        });
    }

    // Demands (generation profiles lowered ONCE through the core
    // validator — the single numeric source — by the shared structural
    // pass, reused here).
    let mut demands = Vec::with_capacity(dto.demands.len());
    for (demand, generation) in dto.demands.into_iter().zip(lowered.generations) {
        demands.push(NetworkDemandRequest {
            origin: demand.origin,
            destination: demand.destination,
            generation,
        });
    }

    // Contention block (structural bounds checked above; the domain
    // re-validates through `RxAntennaCapacity`).
    let contention = dto.contention.map(|contention| NetworkContentionRequest {
        receivers: contention
            .receivers
            .into_iter()
            .map(|receiver| NetworkReceiverRequest {
                node: receiver.node,
                antenna_count: receiver.antenna_count,
                setup_s: receiver.setup_s,
                teardown_s: receiver.teardown_s,
            })
            .collect(),
        min_contact_s: contention.min_contact_s,
    });

    // The core request validation (the single domain validation source),
    // then ONE deterministic service run.
    let request = CommsNetworkSimulationRequest {
        nodes,
        edges,
        demands,
        policy,
        sim_step_s: dto.sim_step_s,
        overhead_efficiency: dto.overhead_efficiency,
        contention,
    };
    let validated = request
        .validate()
        .map_err(|e| CliError::from(e).at("/spec"))?;
    let response =
        CommsNetworkSimulationService::simulate(validated, ctx).map_err(CliError::from)?;
    build_simulate_comms_network_output(&response, policy_id)
}

/// Cheap structural validate-time mirror of
/// [`run_simulate_comms_network`] (no `Context`, no propagation): the
/// shared structural checks, then per edge the RF-chain constructor
/// lowerings, direction-resolved link-end resolution (ground edges — the
/// [`validate_contact_link_ends`] single-terminal reuse, errors
/// re-anchored at the edge), crosslink transmitter/receiver resolution,
/// the RF-propagation window checks with the resolved-carrier
/// cross-check, modem lowerings, and the structural propagation-block
/// lowerings. `run` repeats these checks implicitly through the core
/// request validation.
fn validate_simulate_comms_network(spec: Value) -> Result<(), CliError> {
    let dto: CommsNetworkDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    validate_network_structure(&dto)?;

    for (i, edge) in dto.edges.into_iter().enumerate() {
        let base = format!("/spec/edges/{i}");
        match (edge.ground, edge.crosslink) {
            (Some(ground), None) => {
                let terminal = ground_terminal_into_core(
                    ground.ground_terminal,
                    &format!("{base}/ground/ground_terminal"),
                )?;
                let spacecraft_comms = comms_subsystem_into_core(
                    ground.spacecraft_comms,
                    &format!("{base}/ground/spacecraft_comms"),
                )?;
                let direction = direction_into_core(&ground.link.direction);
                validate_contact_link_ends(
                    &ground.link,
                    direction,
                    std::slice::from_ref(&terminal),
                    &spacecraft_comms,
                )
                .map_err(|e| e.at(&format!("{base}/ground/link")))?;
                let rf_config = validate_rf_propagation(ground.rf_propagation)
                    .map_err(|e| e.at(&format!("{base}/ground/rf_propagation")))?;
                // The transmitting end resolved above: cross-check the
                // carrier against the RF model's validity windows.
                validate_direction_carrier(
                    &rf_config,
                    direction,
                    &ground.link.transmitter,
                    &[&spacecraft_comms],
                    std::slice::from_ref(&terminal),
                    "ground edge",
                    &format!("{base}/ground/link/direction"),
                    &format!("{base}/ground/rf_propagation"),
                )?;
                if let Some(modem) = ground.modem {
                    modem_into_core(modem, &format!("{base}/ground/modem"))?;
                }
                analysis_propagation_into_core(
                    ground.propagation,
                    &format!("{base}/ground/propagation"),
                )?;
            }
            (None, Some(crosslink)) => {
                let tx_comms = comms_subsystem_into_core(
                    crosslink.tx_comms,
                    &format!("{base}/crosslink/tx_comms"),
                )?;
                let rx_comms = comms_subsystem_into_core(
                    crosslink.rx_comms,
                    &format!("{base}/crosslink/rx_comms"),
                )?;
                if tx_comms.transmitter(&crosslink.transmitter).is_none() {
                    return Err(CliError::validation(format!(
                        "crosslink transmitter '{}' does not resolve in tx_comms (the \
                         transmitting end)",
                        crosslink.transmitter
                    ))
                    .at(&format!("{base}/crosslink/transmitter")));
                }
                if rx_comms.receiver(&crosslink.receiver).is_none() {
                    return Err(CliError::validation(format!(
                        "crosslink receiver '{}' does not resolve in rx_comms (the \
                         receiving end)",
                        crosslink.receiver
                    ))
                    .at(&format!("{base}/crosslink/receiver")));
                }
                let rf_config = validate_rf_propagation(crosslink.rf_propagation)
                    .map_err(|e| e.at(&format!("{base}/crosslink/rf_propagation")))?;
                if let Some(transmitter) = tx_comms.transmitter(&crosslink.transmitter) {
                    validate_rf_carrier(&rf_config, transmitter.frequency_hz())
                        .map_err(|e| e.at(&format!("{base}/crosslink/rf_propagation")))?;
                }
                if let Some(modem) = crosslink.modem {
                    modem_into_core(modem, &format!("{base}/crosslink/modem"))?;
                }
                analysis_propagation_into_core(
                    crosslink.tx_propagation,
                    &format!("{base}/crosslink/tx_propagation"),
                )?;
                analysis_propagation_into_core(
                    crosslink.rx_propagation,
                    &format!("{base}/crosslink/rx_propagation"),
                )?;
            }
            // Defensive: the exclusivity rule fired in
            // `validate_network_structure`.
            _ => {
                return Err(CliError::validation(
                    "provide exactly one of ground or crosslink per edge",
                )
                .at(&base));
            }
        }
    }
    Ok(())
}

/// Canonical `simulate-comms-network` example (N4): the 3-node line
/// `sc-a -ISL-> sc-b -downlink-> gs` (the ground NODE id is `gs`; its
/// embedded STATION id is `gs-eq`) with every N4 feature
/// exercised — a half-duplex ISL pair (shares 0.6/0.4, guard slack 0.0),
/// a C7 power block on the relay `sc-b` (its two Tx-edge transmitters
/// carry named transmit loads), and a contention block putting both the
/// ground station and the ISL receiver `sc-b` under single-antenna
/// contention with a 60 s trimming floor. The downlink carries the
/// HIGHEST priority (3.0) so it wins `sc-b`'s exclusive transmit chain
/// over the full-span reverse ISL, which is TRIMMED back to the free
/// Tx time (`trimmed: true` in the schedule report — the min_contact_s
/// floor path exercised for real). `sc-a` flies the shared circular
/// LEO 30 degrees of phase
/// ahead of `sc-b` (the line of sight clears the Earth limb by about
/// 72 km, so the `earth` occluder is exercised without blocking), and
/// `sc-a`'s constant-rate telemetry must store-and-forward through
/// `sc-b` to reach the ground.
fn simulate_comms_network_example() -> Value {
    // The shared spacecraft RF chain: an X-band downlink transmitter
    // plus a K-band ISL transmit/receive pair.
    let spacecraft_comms = json!({
        "antennas": [
            {
                "name": "hga",
                "boresight_b": [0.0, 0.0, 1.0],
                "reference_b": [1.0, 0.0, 0.0],
                "pattern": {
                    "type": "gaussian",
                    "peak_gain_dbi": 27.0,
                    "half_power_beamwidth_deg": 4.0
                },
                "polarization": "rhcp"
            },
            {
                "name": "isl-ant",
                "boresight_b": [0.0, 1.0, 0.0],
                "reference_b": [1.0, 0.0, 0.0],
                "pattern": {
                    "type": "gaussian",
                    "peak_gain_dbi": 30.0,
                    "half_power_beamwidth_deg": 3.0
                },
                "polarization": "rhcp"
            }
        ],
        "transmitters": [
            {
                "name": "x-tx",
                "frequency_hz": 8.425e9,
                "rf_power_w": 20.0,
                "line_loss_db": 1.5,
                "antenna": "hga"
            },
            {
                "name": "isl-tx",
                "frequency_hz": 23.0e9,
                "rf_power_w": 5.0,
                "line_loss_db": 1.0,
                "antenna": "isl-ant"
            }
        ],
        "receivers": [{
            "name": "isl-rx",
            "antenna": "isl-ant",
            "noise": { "type": "system_noise_temperature", "temp_k": 500.0 },
            "line_loss_db": 0.5
        }]
    });
    // Equatorial station placed under the shared equatorial LEO's
    // mid-span overhead pass (the example orbit never rises over a
    // mid-latitude site): one ~394 s RF window near et 2500-2890 s.
    let ground_terminal = json!({
        "station": {
            "id": "gs-eq",
            "lat_deg": 0.0,
            "lon_deg": -112.8,
            "alt_km": 0.0,
            "min_elevation_deg": 6.0
        },
        "antennas": [{
            "name": "dish-34m",
            "boresight_b": [0.0, 0.0, 1.0],
            "reference_b": [1.0, 0.0, 0.0],
            "pattern": {
                "type": "parabolic",
                "diameter_m": 34.0,
                "aperture_efficiency": 0.7
            },
            "polarization": "rhcp"
        }],
        "receivers": [{
            "name": "x-down",
            "antenna": "dish-34m",
            "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
            "line_loss_db": 0.2
        }]
    });
    // sc-a: the shared circular LEO, 30 degrees of phase ahead
    // (position rotated by 30 deg in the orbit plane, velocity
    // tangential — same speed 7.72585 km/s).
    let mut propagation_a = crate::operations::analysis::leo_propagation_block();
    propagation_a["initial_state"]["layout"]["position_km"] =
        json!([5783.317646472482, 3339.0, 0.0]);
    propagation_a["initial_state"]["layout"]["velocity_kms"] =
        json!([-3.862925, 6.690782365828006, 0.0]);
    let crosslink_a_to_b = json!({
        "tx_propagation": propagation_a,
        "tx_comms": spacecraft_comms,
        "transmitter": "isl-tx",
        "rx_propagation": crate::operations::analysis::leo_propagation_block(),
        "rx_comms": spacecraft_comms,
        "receiver": "isl-rx",
        "bit_rate_bps": 2.0e6,
        "required_ebn0_db": 4.4,
        "occluders": ["earth"],
        "closure_threshold_db": 0.0
    });
    let mut crosslink_b_to_a = crosslink_a_to_b.clone();
    crosslink_b_to_a["tx_propagation"] = crate::operations::analysis::leo_propagation_block();
    crosslink_b_to_a["rx_propagation"] = crosslink_a_to_b["tx_propagation"].clone();
    json!({
        "schema_version": "1",
        "operation": "simulate-comms-network",
        "spec": {
            "nodes": [
                {
                    "id": "sc-a",
                    "kind": "spacecraft",
                    "buffers": [
                        { "destination": "gs", "capacity_bits": 8_589_934_592u64 }
                    ]
                },
                {
                    "id": "sc-b",
                    "kind": "spacecraft",
                    "buffers": [
                        { "destination": "gs", "capacity_bits": 8_589_934_592u64 }
                    ],
                    "power": {
                        "solar_array": {
                            "area_m2": 4.0,
                            "cell_efficiency": 0.3,
                            "pointing": { "type": "sun_tracking" }
                        },
                        "battery": {
                            "capacity_wh": 200.0,
                            "depth_of_discharge_limit": 0.6,
                            "charge_efficiency": 0.95,
                            "discharge_efficiency": 0.95
                        },
                        "loads": {
                            "base_load_w": 20.0,
                            "transmit_loads": [
                                { "transmitter": "x-tx", "transmit_load_w": 60.0 },
                                { "transmitter": "isl-tx", "transmit_load_w": 40.0 }
                            ]
                        }
                    }
                },
                {
                    "id": "gs",
                    "kind": "ground_station",
                    "buffers": [
                        { "destination": "gs" }
                    ]
                }
            ],
            "edges": [
                {
                    "from": "sc-a",
                    "to": "sc-b",
                    "crosslink": crosslink_a_to_b,
                    "duplex": { "type": "half_duplex", "share": 0.6 },
                    "priority": 2.0
                },
                {
                    "from": "sc-b",
                    "to": "sc-a",
                    "crosslink": crosslink_b_to_a,
                    "duplex": { "type": "half_duplex", "share": 0.4 },
                    "priority": 1.5
                },
                {
                    "from": "sc-b",
                    "to": "gs",
                    "ground": {
                        "propagation": crate::operations::analysis::leo_propagation_block(),
                        "ground_terminal": ground_terminal,
                        "spacecraft_comms": spacecraft_comms,
                        "link": {
                            "direction": "downlink",
                            "transmitter": "x-tx",
                            "receiver": "x-down",
                            "bit_rate_bps": 1.0e6,
                            "required_ebn0_db": 4.4
                        },
                        "closure_threshold_db": 0.0
                    },
                    "duplex": { "type": "fdd" },
                    "priority": 3.0
                }
            ],
            "demands": [{
                "origin": "sc-a",
                "destination": "gs",
                "generation": { "type": "constant_rate", "rate_bps": 2.0e5 }
            }],
            "policy": "greedy",
            "contention": {
                "receivers": [
                    { "node": "gs", "antenna_count": 1, "setup_s": 60.0, "teardown_s": 60.0 },
                    { "node": "sc-b", "antenna_count": 1 },
                    { "node": "sc-a", "antenna_count": 1 }
                ],
                "min_contact_s": 60.0
            },
            "time_span_et_s": [0.0, 5400.0],
            "sample_step_s": 60.0,
            "overhead_efficiency": 0.96
        }
    })
}

// ── Validation ────────────────────────────────────────────────────────────────

/// Validate a comms spec by running the cheap part of the lowering chain
/// (deserialization + structural constructors + direction-based link-end
/// resolution) *without* propagating or resolving the environment. `run`
/// repeats these checks implicitly through the core request validation.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    match operation {
        "comms-link-budget" => {
            let dto: CommsLinkBudgetDto =
                serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
            let terminal = ground_terminal_into_core(dto.ground_terminal, "/spec/ground_terminal")?;
            let spacecraft_comms =
                comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
            let direction = direction_into_core(&dto.link.direction);
            validate_link_ends(&dto.link, direction, &terminal, &spacecraft_comms)?;
            validate_link_numbers(&dto.link)?;
            validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
            let rf_config = validate_rf_propagation(dto.rf_propagation)?;
            // The transmitter resolved above (validate_link_ends), so the
            // carrier is known here: cross-check it against the RF model's
            // frequency-validity windows. (The defensive-arm label stays
            // the pre-extraction "comms-contacts" byte-for-byte.)
            validate_direction_carrier(
                &rf_config,
                direction,
                &dto.link.transmitter,
                &[&spacecraft_comms],
                std::slice::from_ref(&terminal),
                "comms-contacts",
                "/spec/link/direction",
                "/spec/rf_propagation",
            )?;
            // C4 blocks (Context-free): the explicit central mu when
            // present (the registry fallback needs no check — resolution
            // happens at run time) and the lowered modem block.
            if let Some(mu_km3_s2) = dto.central_mu_km3_s2 {
                validate_explicit_central_mu(mu_km3_s2)?;
            }
            if let Some(modem) = dto.modem {
                modem_into_core(modem, "/spec/modem")?;
            }
            // Lower the scenario / options / spacecraft / state constructors.
            analysis_propagation_into_core(dto.propagation, "/spec/propagation")?;
            Ok(())
        }
        "comms-contacts" => {
            let dto: CommsContactsDto =
                serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
            // C5 mode selection FIRST: exactly one of `link` (station
            // mode) / `relay` (relay mode) must be present. C9: relay
            // mode rejects the attitude block (frozen v1) BEFORE
            // dispatching to the relay path.
            validate_mode_exclusivity(&dto)?;
            validate_relay_attitude_rejection(&dto)?;
            if dto.relay.is_some() {
                return validate_comms_contacts_relay(dto);
            }
            // Station mode from here on: `link` is present (mode
            // exclusivity); the guard is defensive, never a panic.
            let Some(link) = dto.link.clone() else {
                return Err(
                    CliError::validation("provide exactly one of link or relay").at("/spec")
                );
            };
            if dto.ground_terminals.is_empty() {
                return Err(CliError::validation(
                    "comms-contacts requires at least one ground terminal",
                )
                .at("/spec/ground_terminals"));
            }
            let spacecraft_comms =
                comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
            let terminals: Vec<GroundTerminalSpec> = dto
                .ground_terminals
                .into_iter()
                .enumerate()
                .map(|(i, t)| ground_terminal_into_core(t, &format!("/spec/ground_terminals/{i}")))
                .collect::<Result<_, _>>()?;
            validate_unique_station_ids(&terminals)?;
            check_terminal_grazing(&terminals, &dto.extra_constraints)?;
            let direction = direction_into_core(&link.direction);
            validate_contact_link_ends(&link, direction, &terminals, &spacecraft_comms)?;
            validate_link_numbers(&link)?;
            validate_closure_threshold(dto.closure_threshold_db)?;
            validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
            let rf_config = validate_rf_propagation(dto.rf_propagation)?;
            // The transmitting end resolved above (validate_contact_link_
            // ends): cross-check every resolved carrier against the RF
            // model's frequency-validity windows (uplink terminals may
            // carry different transmitter frequencies).
            validate_direction_carrier(
                &rf_config,
                direction,
                &link.transmitter,
                &[&spacecraft_comms],
                &terminals,
                "comms-contacts",
                "/spec/link/direction",
                "/spec/rf_propagation",
            )?;
            // C4 blocks (Context-free): the explicit central mu when
            // present (the registry fallback needs no check — resolution
            // happens at run time), the lowered modem block, and the
            // lowered tracking limits.
            if let Some(mu_km3_s2) = dto.central_mu_km3_s2 {
                validate_explicit_central_mu(mu_km3_s2)?;
            }
            if let Some(modem) = dto.modem {
                modem_into_core(modem, "/spec/modem")?;
            }
            if let Some(limits) = dto.tracking_limits {
                tracking_limits_into_core(limits)?;
            }
            // C9: the structural attitude lowering (cheap, no Context;
            // core is the single validation source).
            if let Some(attitude) = dto.attitude {
                attitude_into_core(attitude, "/spec/attitude")?;
            }
            // Cheaply lower every extra constraint so unknown-registry-body
            // and empty-occluder-list errors surface at validate time; the
            // central-body *name* comes straight from the raw DTO (no
            // Context needed).
            let central: Option<String> = dto.propagation.scenario.central_body.clone();
            for (i, constraint) in dto.extra_constraints.into_iter().enumerate() {
                constraint_into_core(
                    constraint,
                    central.as_deref(),
                    &format!("/spec/extra_constraints/{i}"),
                )?;
            }
            // Lower the scenario / options / spacecraft / state constructors.
            analysis_propagation_into_core(dto.propagation, "/spec/propagation")?;
            Ok(())
        }
        "simulate-comms" => validate_simulate_comms(spec),
        "comms-schedule" => validate_comms_schedule(spec),
        "simulate-comms-network" => validate_simulate_comms_network(spec),
        other => Err(CliError::unsupported(format!(
            "operation '{other}' is not a comms operation"
        ))),
    }
}

// ── Examples ──────────────────────────────────────────────────────────────────

/// Canonical example envelopes for the comms operations.
pub fn example(operation: &str) -> Option<Value> {
    match operation {
        "comms-link-budget" => Some(comms_link_budget_example()),
        "comms-contacts" => Some(comms_contacts_example()),
        "simulate-comms" => Some(simulate_comms_example()),
        "comms-schedule" => Some(comms_schedule_example()),
        "simulate-comms-network" => Some(simulate_comms_network_example()),
        _ => None,
    }
}

/// Canonical `comms-contacts` example: the C1 X-band LEO downlink searched
/// for RF-feasible contact windows over one DSS-14-like terminal. The 3 dB
/// closure threshold illustrates scheduling conservatism (contacts count
/// only where the margin clears 3 dB), and the explicit Earth-occlusion
/// extra constraint exercises the C2 constraint-DTO gap closure
/// end-to-end. The explicit `free_space_only` RF propagation block (C3)
/// spells out the default zero-atmosphere chain, and the C4
/// `tracking_limits` block gates each terminal's contact search on a
/// 250 kHz receiver Doppler tracking bound. The C9 `attitude` block is a
/// minimal two-sample inline telemetry channel (identity attitude,
/// `epoch_et_s` 0.0) exercising the attitude-driven pointing path
/// through the validate chain (and the `roundtrip_examples` auto-test).
/// Its `times_s` MUST cover the full propagation `t_eval_s` span
/// (0..5400 s): with no explicit `time_span_et_s` the run defaults the
/// link span to the trajectory span, and `ContactRequest::validate`
/// rejects any span not contained in the attitude time bounds (a test
/// pins this containment so the shipped example never fails at run
/// time).
fn comms_contacts_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "comms-contacts",
        "spec": {
            "propagation": crate::operations::analysis::leo_propagation_block(),
            "ground_terminals": [{
                "station": {
                    "id": "dss-14",
                    "lat_deg": 35.426,
                    "lon_deg": -116.89,
                    "alt_km": 1.002,
                    "min_elevation_deg": 6.0
                },
                "antennas": [{
                    "name": "dish-34m",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "parabolic",
                        "diameter_m": 34.0,
                        "aperture_efficiency": 0.7
                    },
                    "polarization": "rhcp"
                }],
                "receivers": [{
                    "name": "x-down",
                    "antenna": "dish-34m",
                    "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
                    "line_loss_db": 0.2
                }]
            }],
            "spacecraft_comms": {
                "antennas": [{
                    "name": "hga",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "gaussian",
                        "peak_gain_dbi": 27.0,
                        "half_power_beamwidth_deg": 4.0
                    },
                    "polarization": "rhcp"
                }],
                "transmitters": [{
                    "name": "x-tx",
                    "frequency_hz": 8.425e9,
                    "rf_power_w": 20.0,
                    "line_loss_db": 1.5,
                    "antenna": "hga"
                }]
            },
            "link": {
                "direction": "downlink",
                "transmitter": "x-tx",
                "receiver": "x-down",
                "bit_rate_bps": 1.0e6,
                "required_ebn0_db": 4.4
            },
            "rf_propagation": { "type": "free_space_only" },
            "tracking_limits": { "max_abs_doppler_hz": 250000.0 },
            "closure_threshold_db": 3.0,
            "extra_constraints": [{ "type": "occlusion", "bodies": ["earth"] }],
            "attitude": {
                "times_s": [0.0, 5400.0],
                "q_true_bi": [[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
                "epoch_et_s": 0.0
            },
            "sample_step_s": 60.0
        }
    })
}

/// Canonical `comms-link-budget` example: an X-band LEO downlink to a
/// DSS-14-like 34 m ground terminal, with the C3 `itu_analytic`
/// atmospheric RF propagation model (ITU reference water vapor plus a
/// light 5 mm/h rain) in the chain, and the C4 modem block — a 2 Msym/s
/// channel over the 4-rung DVB-S2 ladder (most-robust first) under
/// threshold-hysteresis ACM (up 3.0 dB, down 1.0 dB).
fn comms_link_budget_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "comms-link-budget",
        "spec": {
            "propagation": crate::operations::analysis::leo_propagation_block(),
            "ground_terminal": {
                "station": {
                    "id": "dss-14",
                    "lat_deg": 35.426,
                    "lon_deg": -116.89,
                    "alt_km": 1.002,
                    "min_elevation_deg": 6.0
                },
                "antennas": [{
                    "name": "dish-34m",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "parabolic",
                        "diameter_m": 34.0,
                        "aperture_efficiency": 0.7
                    },
                    "polarization": "rhcp"
                }],
                "receivers": [{
                    "name": "x-down",
                    "antenna": "dish-34m",
                    "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
                    "line_loss_db": 0.2
                }]
            },
            "spacecraft_comms": {
                "antennas": [{
                    "name": "hga",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "gaussian",
                        "peak_gain_dbi": 27.0,
                        "half_power_beamwidth_deg": 4.0
                    },
                    "polarization": "rhcp"
                }],
                "transmitters": [{
                    "name": "x-tx",
                    "frequency_hz": 8.425e9,
                    "rf_power_w": 20.0,
                    "line_loss_db": 1.5,
                    "antenna": "hga"
                }]
            },
            "link": {
                "direction": "downlink",
                "transmitter": "x-tx",
                "receiver": "x-down",
                "bit_rate_bps": 1.0e6,
                "required_ebn0_db": 4.4
            },
            "rf_propagation": {
                "type": "itu_analytic",
                "water_vapor_density_g_m3": 7.5,
                "rain_rate_mm_h": 5.0,
                "rain_exceedance_percent": 0.01,
                "rain_height_km": 4.0,
                "rain_polarization": "circular"
            },
            "modem": {
                "symbol_rate_hz": 2.0e6,
                "modcods": [
                    "dvbs2-qpsk-1/2",
                    "dvbs2-qpsk-3/4",
                    "dvbs2-8psk-3/4",
                    "dvbs2-16apsk-3/4"
                ],
                "acm": {
                    "type": "threshold_hysteresis",
                    "up_threshold_db": 3.0,
                    "down_threshold_db": -1.0
                }
            },
            "sample_step_s": 60.0
        }
    })
}

/// Canonical `simulate-comms` example (C6): the C2 X-band LEO downlink to
/// a DSS-14-like 34 m terminal, draining an 8 Gbit onboard recorder that
/// fills at a constant 2 Mbit/s, with the 3 dB closure threshold
/// illustrating scheduling conservatism (the recorder drains only where
/// the margin clears 3 dB).
fn simulate_comms_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "simulate-comms",
        "spec": {
            "propagation": crate::operations::analysis::leo_propagation_block(),
            "ground_terminal": {
                "station": {
                    "id": "dss-14",
                    "lat_deg": 35.426,
                    "lon_deg": -116.89,
                    "alt_km": 1.002,
                    "min_elevation_deg": 6.0
                },
                "antennas": [{
                    "name": "dish-34m",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "parabolic",
                        "diameter_m": 34.0,
                        "aperture_efficiency": 0.7
                    },
                    "polarization": "rhcp"
                }],
                "receivers": [{
                    "name": "x-down",
                    "antenna": "dish-34m",
                    "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
                    "line_loss_db": 0.2
                }]
            },
            "spacecraft_comms": {
                "antennas": [{
                    "name": "hga",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "gaussian",
                        "peak_gain_dbi": 27.0,
                        "half_power_beamwidth_deg": 4.0
                    },
                    "polarization": "rhcp"
                }],
                "transmitters": [{
                    "name": "x-tx",
                    "frequency_hz": 8.425e9,
                    "rf_power_w": 20.0,
                    "line_loss_db": 1.5,
                    "antenna": "hga"
                }]
            },
            "link": {
                "direction": "downlink",
                "transmitter": "x-tx",
                "receiver": "x-down",
                "bit_rate_bps": 1.0e6,
                "required_ebn0_db": 4.4
            },
            "generation": { "type": "constant_rate", "rate_bps": 2.0e6 },
            "recorder": { "capacity_bits": 8.0e9, "initial_fill_bits": 0.0 },
            "closure_threshold_db": 3.0,
            "sample_step_s": 60.0,
            "overhead_efficiency": 0.96
        }
    })
}

/// Canonical `comms-schedule` example (C8): a two-spacecraft
/// constellation contending for one DSS-14-like terminal with a single
/// antenna, 120 s / 60 s setup/teardown gaps, and a 120 s trimming
/// floor; sat-a (priority 2.0) wins contested opportunities over sat-b
/// (priority 1.0) under the deterministic greedy priority scheduler.
/// The two spacecraft share the scenario content (the required shared
/// central body) and differ only in initial state — sat-b flies the
/// same circular LEO a quarter orbit ahead.
fn comms_schedule_example() -> Value {
    let spacecraft_comms = json!({
        "antennas": [{
            "name": "hga",
            "boresight_b": [0.0, 0.0, 1.0],
            "reference_b": [1.0, 0.0, 0.0],
            "pattern": {
                "type": "gaussian",
                "peak_gain_dbi": 27.0,
                "half_power_beamwidth_deg": 4.0
            },
            "polarization": "rhcp"
        }],
        "transmitters": [{
            "name": "x-tx",
            "frequency_hz": 8.425e9,
            "rf_power_w": 20.0,
            "line_loss_db": 1.5,
            "antenna": "hga"
        }]
    });
    // sat-b: identical scenario/options blocks, phase-shifted initial
    // state (same circular orbit, a quarter orbit ahead).
    let mut propagation_b = crate::operations::analysis::leo_propagation_block();
    propagation_b["initial_state"]["layout"]["position_km"] = json!([0.0, 6678.0, 0.0]);
    propagation_b["initial_state"]["layout"]["velocity_kms"] = json!([-7.72585, 0.0, 0.0]);
    json!({
        "schema_version": "1",
        "operation": "comms-schedule",
        "spec": {
            "spacecraft": [
                {
                    "id": "sat-a",
                    "priority": 2.0,
                    "propagation": crate::operations::analysis::leo_propagation_block(),
                    "comms": spacecraft_comms
                },
                {
                    "id": "sat-b",
                    "priority": 1.0,
                    "propagation": propagation_b,
                    "comms": spacecraft_comms
                }
            ],
            "ground_terminals": [{
                "station": {
                    "id": "dss-14",
                    "lat_deg": 35.426,
                    "lon_deg": -116.89,
                    "alt_km": 1.002,
                    "min_elevation_deg": 6.0
                },
                "antennas": [{
                    "name": "dish-34m",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "parabolic",
                        "diameter_m": 34.0,
                        "aperture_efficiency": 0.7
                    },
                    "polarization": "rhcp"
                }],
                "receivers": [{
                    "name": "x-down",
                    "antenna": "dish-34m",
                    "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
                    "line_loss_db": 0.2
                }],
                "antenna_count": 1,
                "setup_s": 120.0,
                "teardown_s": 60.0
            }],
            "link": {
                "direction": "downlink",
                "transmitter": "x-tx",
                "receiver": "x-down",
                "bit_rate_bps": 1.0e6,
                "required_ebn0_db": 4.4
            },
            "closure_threshold_db": 3.0,
            "sample_step_s": 60.0,
            "trim_min_contact_s": 120.0
        }
    })
}

#[cfg(test)]
mod tests {
    use native_core::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::errors::LeibnizResult,
    };

    use super::*;
    use crate::error::ErrorKind;

    /// Analytic backend: identity frames, zero ephemeris. Only used to
    /// exercise the dispatch wildcard (never a real link evaluation).
    struct NullSpice;

    impl SpiceBackend for NullSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn example_spec() -> Value {
        comms_link_budget_example()["spec"].clone()
    }

    #[test]
    fn comms_link_budget_example_validates() {
        validate("comms-link-budget", example_spec())
            .expect("canonical example spec should validate");
    }

    #[test]
    fn validate_rejects_wrong_end_transmitter() {
        // Under direction downlink the transmitter must resolve in the
        // spacecraft subsystem; 'x-up' does not exist there.
        let mut spec = example_spec();
        spec["link"]["transmitter"] = json!("x-up");
        let err = validate("comms-link-budget", spec)
            .expect_err("downlink transmitter must resolve in spacecraft_comms");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/link/transmitter"));
        assert!(
            err.message.contains("x-up"),
            "message must name the element, got: {}",
            err.message
        );
        assert!(
            err.message.contains("downlink"),
            "message must name the direction, got: {}",
            err.message
        );
    }

    #[test]
    fn validate_rejects_bad_numbers() {
        let mut spec = example_spec();
        spec["link"]["bit_rate_bps"] = json!(0.0);
        let err = validate("comms-link-budget", spec).expect_err("zero bit rate must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/link/bit_rate_bps"));

        let mut spec = example_spec();
        spec["sample_step_s"] = json!(0.0);
        let err =
            validate("comms-link-budget", spec).expect_err("zero sample step must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/sample_step_s"));

        let mut spec = example_spec();
        spec["time_span_et_s"] = json!([100.0, 100.0]);
        let err = validate("comms-link-budget", spec)
            .expect_err("start == end time span must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/time_span_et_s"));

        // Degenerate station body radius: zero/negative values would put
        // the site at the body center / antipode with silently wrong
        // geometry, so the core station validation must surface here.
        for bad in [0.0, -6378.137] {
            let mut spec = example_spec();
            spec["ground_terminal"]["station"]["body_radius_km"] = json!(bad);
            let err = validate("comms-link-budget", spec)
                .expect_err("degenerate body radius must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/ground_terminal"));
            assert!(
                err.message.contains("body_radius_km"),
                "message should name body_radius_km, got: {}",
                err.message
            );
        }
    }

    #[test]
    fn validate_rejects_bad_pattern_and_chain() {
        // Degenerate Gaussian beamwidth inside the spacecraft chain: the
        // core GainPattern::validate surfaces through the lowering.
        let mut spec = example_spec();
        spec["spacecraft_comms"]["antennas"][0]["pattern"] = json!({
            "type": "gaussian",
            "peak_gain_dbi": 27.0,
            "half_power_beamwidth_deg": 0.0
        });
        let err = validate("comms-link-budget", spec).expect_err("zero beamwidth must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        let path = err.path.as_deref().expect("error should carry a path");
        assert!(
            path.starts_with("/spec/spacecraft_comms"),
            "unexpected path {path}"
        );

        // A ground receiver referencing an absent antenna: the shared
        // validate_rf_chain rules surface through the terminal builders.
        let mut spec = example_spec();
        spec["ground_terminal"]["receivers"][0]["antenna"] = json!("absent");
        let err = validate("comms-link-budget", spec)
            .expect_err("unknown antenna reference must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        let path = err.path.as_deref().expect("error should carry a path");
        assert!(
            path.starts_with("/spec/ground_terminal"),
            "unexpected path {path}"
        );
    }

    #[test]
    fn lowering_converts_degrees_to_radians() {
        let gaussian = gain_pattern_into_core(
            GainPatternDto::Gaussian {
                peak_gain_dbi: 27.0,
                half_power_beamwidth_deg: 4.0,
            },
            "/spec/spacecraft_comms/antennas/0/pattern",
        )
        .expect("gaussian pattern should lower");
        match gaussian {
            GainPattern::Gaussian {
                peak_gain_dbi,
                half_power_beamwidth_rad,
            } => {
                assert_eq!(peak_gain_dbi, 27.0);
                assert!((half_power_beamwidth_rad - 4.0_f64.to_radians()).abs() < 1e-15);
            }
            other => panic!("expected gaussian, got {other:?}"),
        }

        // 180 deg lowers to exactly PI, satisfying the core rule that a
        // tabulated pattern covers to at least PI rad.
        let tabulated = gain_pattern_into_core(
            GainPatternDto::Tabulated {
                points: vec![(0.0, 3.0), (180.0, -20.0)],
            },
            "/spec/spacecraft_comms/antennas/0/pattern",
        )
        .expect("tabulated pattern covering to 180 deg should lower");
        match tabulated {
            GainPattern::Tabulated { points } => {
                assert_eq!(points.len(), 2);
                assert_eq!(points[0], (0.0, 3.0));
                assert!((points[1].0 - std::f64::consts::PI).abs() < 1e-15);
                assert_eq!(points[1].1, -20.0);
            }
            other => panic!("expected tabulated, got {other:?}"),
        }
    }

    /// Build a sample point with a given elevation/mask flag and margin;
    /// the remaining chain terms are irrelevant to the summary logic.
    fn summary_sample(
        t_et_s: f64,
        elevation_rad: f64,
        above_min_elevation: bool,
        margin_db: f64,
    ) -> native_core::comms::link::LinkBudgetSamplePoint {
        native_core::comms::link::LinkBudgetSamplePoint {
            t_et_s,
            azimuth_rad: 0.0,
            elevation_rad,
            range_km: 1000.0,
            range_rate_km_s: 0.0,
            doppler_hz: 0.0,
            doppler_rate_hz_s: 0.0,
            selected_modcod: None,
            achieved_info_rate_bps: None,
            above_min_elevation,
            breakdown: native_core::comms::LinkBudgetBreakdown {
                frequency_hz: 8.425e9,
                bit_rate_bps: 1.0e6,
                range_km: 1000.0,
                tx_off_boresight_rad: 0.0,
                rx_off_boresight_rad: 0.0,
                tx_power_dbw: 13.0,
                tx_line_loss_db: 1.5,
                tx_gain_dbi: 27.0,
                eirp_dbw: 38.5,
                fspl_db: 170.9,
                atmospheric_db: 0.0,
                polarization_db: 0.0,
                rx_gain_dbi: 68.0,
                rx_line_loss_db: 0.2,
                g_over_t_db_k: 54.5,
                cn0_dbhz: 90.0,
                ebn0_db: margin_db + 4.4,
                required_ebn0_db: 4.4,
                margin_db,
            },
        }
    }

    /// The summary must gate on the elevation mask: below-mask samples
    /// (physically not visible, e.g. through-Earth geometry) never count
    /// as closed and never contribute to the margin extrema.
    #[test]
    fn link_budget_summary_gates_on_elevation_mask() {
        let series = LinkBudgetSeries {
            samples: vec![
                summary_sample(0.0, 1.0, true, 3.5),
                summary_sample(60.0, -0.5, false, 80.0),
            ],
        };
        let out = build_link_budget_output(LinkDirection::Downlink, false, &series)
            .expect("output should build");
        assert_eq!(out.json["modem_enabled"], json!(false));
        assert_eq!(out.json["sample_count"], json!(2));
        assert_eq!(out.json["visible_sample_count"], json!(1));
        assert_eq!(out.json["closed_sample_count"], json!(1));
        assert_eq!(out.json["min_margin_db"], json!(3.5));
        assert_eq!(out.json["max_margin_db"], json!(3.5));
        // Rows still carry every sample plus the mask flag so downstream
        // consumers can filter.
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[0]["above_min_elevation"], json!(true));
        assert_eq!(rows[1]["above_min_elevation"], json!(false));
        assert_eq!(rows[1]["margin_db"], json!(80.0));

        // A pass that never rises above the mask: zero closed samples and
        // null margin summary (no +/-infinity leakage).
        let none_visible = LinkBudgetSeries {
            samples: vec![summary_sample(0.0, -0.5, false, 80.0)],
        };
        let out = build_link_budget_output(LinkDirection::Downlink, false, &none_visible)
            .expect("output should build");
        assert_eq!(out.json["visible_sample_count"], json!(0));
        assert_eq!(out.json["closed_sample_count"], json!(0));
        assert!(out.json["min_margin_db"].is_null());
        assert!(out.json["max_margin_db"].is_null());
    }

    #[test]
    fn analytic_backend_is_rejected() {
        for operation in ["comms-link-budget", "comms-contacts", "simulate-comms"] {
            let err = require_full_backend(operation, Backend::AnalyticOnly)
                .expect_err("analytic backend must be rejected");
            assert_eq!(err.kind, ErrorKind::Config);
            assert_eq!(err.path.as_deref(), Some("/spec"));
            assert!(
                err.message.contains(operation),
                "message must name the operation, got: {}",
                err.message
            );
            require_full_backend(operation, Backend::Full).expect("full backend must be accepted");
        }
    }

    #[test]
    fn unknown_comms_operation_is_unsupported() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let err = run("comms-bogus", json!({}), ctx, Backend::Full)
            .expect_err("unknown operation must be unsupported");
        assert_eq!(err.kind, ErrorKind::Unsupported);

        let err =
            validate("comms-bogus", json!({})).expect_err("unknown operation must be unsupported");
        assert_eq!(err.kind, ErrorKind::Unsupported);

        assert!(example("comms-bogus").is_none());
    }

    // ── comms-contacts (C2) ──────────────────────────────────────────────────

    fn contacts_example_spec() -> Value {
        comms_contacts_example()["spec"].clone()
    }

    /// MILESTONE KEY TEST (C2): the canonical `comms-contacts` example —
    /// including the occlusion extra constraint (the C2 constraint-DTO gap
    /// closure) — passes the full validate chain.
    #[test]
    fn comms_contacts_example_validates() {
        validate("comms-contacts", contacts_example_spec())
            .expect("canonical comms-contacts example spec should validate");
    }

    /// Run-time containment guard the structural validate chain cannot see
    /// (C9): with no explicit `time_span_et_s` the run defaults the link
    /// span to the FULL trajectory span, and `ContactRequest::validate`
    /// rejects any span not contained in the attitude time bounds — so the
    /// shipped example's attitude channel must cover the whole propagation
    /// `t_eval_s` grid or every real run of the canonical example fails at
    /// run time (the `roundtrip_examples` auto-test never propagates the
    /// trajectory, so it cannot catch this).
    #[test]
    fn comms_contacts_example_attitude_covers_default_time_span() {
        let spec = contacts_example_spec();
        let dto: CommsContactsDto =
            serde_json::from_value(spec).expect("canonical example spec should deserialize");

        let attitude = dto
            .attitude
            .expect("the canonical example carries the C9 attitude block");
        let source =
            attitude_into_core(attitude, "/spec/attitude").expect("attitude block should lower");
        let (att_start, att_end) = source.time_bounds();

        // The effective span the run would evaluate: the explicit
        // time_span_et_s when present, otherwise the absolute trajectory
        // span — scenario epoch plus the t_eval_s grid ends (the exact
        // absolute_trajectory_span arithmetic for an epoch-anchored grid).
        let (span_start, span_end) = match dto.time_span_et_s {
            Some([start, end]) => (start, end),
            None => {
                let epoch_et_s = dto.propagation.scenario.epoch_et_s.unwrap_or(0.0);
                let options = &comms_contacts_example()["spec"]["propagation"]["options"];
                let t_eval = &options["t_eval_s"];
                (
                    epoch_et_s + t_eval["start"].as_f64().expect("t_eval start"),
                    epoch_et_s + t_eval["stop"].as_f64().expect("t_eval stop"),
                )
            }
        };

        assert!(
            span_start >= att_start && span_end <= att_end,
            "the example's attitude time bounds ({att_start}, {att_end}) must contain the \
             effective link time span ({span_start}, {span_end}): ContactRequest::validate \
             rejects the run otherwise"
        );
    }

    #[test]
    fn validate_rejects_empty_terminals() {
        let mut spec = contacts_example_spec();
        spec["ground_terminals"] = json!([]);
        let err =
            validate("comms-contacts", spec).expect_err("empty ground_terminals must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));
    }

    /// Per-terminal link-end resolution: with two terminals where only the
    /// second lacks the named receiver, the error is anchored at the second
    /// terminal's index and names the element, the terminal's station id,
    /// and the direction.
    #[test]
    fn validate_rejects_wrong_end_per_terminal() {
        let mut spec = contacts_example_spec();
        let mut second = spec["ground_terminals"][0].clone();
        second["station"]["id"] = json!("dss-43");
        second["receivers"][0]["name"] = json!("other-rx");
        spec["ground_terminals"]
            .as_array_mut()
            .expect("ground_terminals should be an array")
            .push(second);
        let err = validate("comms-contacts", spec)
            .expect_err("second terminal lacking the named receiver must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/1"));
        assert!(
            err.message.contains("x-down"),
            "message must name the receiver, got: {}",
            err.message
        );
        assert!(
            err.message.contains("dss-43"),
            "message must name the terminal's station id, got: {}",
            err.message
        );
        assert!(
            err.message.contains("downlink"),
            "message must name the direction, got: {}",
            err.message
        );
    }

    /// The closure threshold must be finite. JSON cannot encode a NaN
    /// literal (serde rejects it before any domain check can run), so the
    /// guard `validate` runs is exercised directly with Rust-side NaN /
    /// infinities.
    #[test]
    fn validate_rejects_bad_threshold() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err = validate_closure_threshold(bad)
                .expect_err("non-finite closure_threshold_db must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/closure_threshold_db"));
            assert!(
                err.message.contains("closure_threshold_db"),
                "message must name the field, got: {}",
                err.message
            );
        }
        validate_closure_threshold(3.0).expect("finite threshold must be accepted");
        validate_closure_threshold(0.0).expect("the serde default threshold must be accepted");
        validate_closure_threshold(-2.5).expect("negative finite thresholds are allowed");
    }

    #[test]
    fn validate_rejects_bad_extra_constraint() {
        // The trivially-true empty occluder list is core/bindings-only; the
        // JSON surface requires an explicit list.
        let mut spec = contacts_example_spec();
        spec["extra_constraints"] = json!([{ "type": "occlusion", "bodies": [] }]);
        let err =
            validate("comms-contacts", spec).expect_err("empty occluder list must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        let path = err.path.as_deref().expect("error should carry a path");
        assert!(
            path.starts_with("/spec/extra_constraints/0"),
            "unexpected path {path}"
        );

        // Unknown registry body fails with the name in the message.
        let mut spec = contacts_example_spec();
        spec["extra_constraints"] = json!([{ "type": "occlusion", "bodies": ["krypton"] }]);
        let err =
            validate("comms-contacts", spec).expect_err("unknown occluder body must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        let path = err.path.as_deref().expect("error should carry a path");
        assert!(
            path.starts_with("/spec/extra_constraints/0"),
            "unexpected path {path}"
        );
        assert!(
            err.message.contains("krypton"),
            "message must name the unknown body, got: {}",
            err.message
        );
    }

    /// Duplicate station ids make every row and the per-station summary
    /// ambiguous (rows are attributed solely by station_id), so validate
    /// must reject them — including the default-id-twice form, where both
    /// terminals silently share the `"station"` default.
    #[test]
    fn validate_rejects_duplicate_station_ids() {
        // An unchanged clone: identical RF chain (so link ends resolve) and
        // the identical station id.
        let mut spec = contacts_example_spec();
        let second = spec["ground_terminals"][0].clone();
        spec["ground_terminals"]
            .as_array_mut()
            .expect("ground_terminals should be an array")
            .push(second);
        let err =
            validate("comms-contacts", spec).expect_err("duplicate station ids must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));
        assert!(
            err.message.contains("dss-14"),
            "message must name the duplicated id, got: {}",
            err.message
        );

        // Two terminals both omitting the id collide on the "station"
        // default.
        let mut spec = contacts_example_spec();
        let mut first = spec["ground_terminals"][0].clone();
        first["station"]
            .as_object_mut()
            .expect("station should be an object")
            .remove("id");
        let mut second = first.clone();
        second["station"]["lat_deg"] = json!(-35.4);
        spec["ground_terminals"] = json!([first, second]);
        let err = validate("comms-contacts", spec)
            .expect_err("two default-id terminals must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));
        assert!(
            err.message.contains("station"),
            "message must name the duplicated default id, got: {}",
            err.message
        );

        // Distinct ids on otherwise identical terminals stay accepted.
        let mut spec = contacts_example_spec();
        let mut second = spec["ground_terminals"][0].clone();
        second["station"]["id"] = json!("dss-43");
        spec["ground_terminals"]
            .as_array_mut()
            .expect("ground_terminals should be an array")
            .push(second);
        validate("comms-contacts", spec).expect("distinct station ids must validate");
    }

    /// GRAZING GUARD (comms surface): a zero-altitude station paired with
    /// an occlusion of its own parent body sits exactly ON the blocking
    /// sphere; the search would silently return empty or noise-fragmented
    /// contact windows, so validate must reject the pairing. The canonical
    /// example only clears the knife edge because dss-14 sits at 1.002 km.
    #[test]
    fn validate_rejects_grazing_station_occluder() {
        let mut spec = contacts_example_spec();
        spec["ground_terminals"][0]["station"]["alt_km"] = json!(0.0);
        let err = validate("comms-contacts", spec)
            .expect_err("zero-altitude station + same-body occluder must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/extra_constraints/0"));
        assert!(
            err.message.contains("blocking"),
            "message must explain the blocking-sphere degeneracy, got: {}",
            err.message
        );
        assert!(
            err.message.contains("dss-14"),
            "message must name the grazing station, got: {}",
            err.message
        );

        // Control: without the same-body occluder the zero-altitude station
        // is fine.
        let mut spec = contacts_example_spec();
        spec["ground_terminals"][0]["station"]["alt_km"] = json!(0.0);
        spec["extra_constraints"] = json!([]);
        validate("comms-contacts", spec)
            .expect("a zero-altitude station without a same-body occluder must validate");
    }

    fn synthetic_window(start: f64, end: f64, max_elevation_rad: Option<f64>) -> AccessWindow {
        AccessWindow {
            start_epoch_et: start,
            end_epoch_et: end,
            duration_s: end - start,
            tca_epoch_et: 0.5 * (start + end),
            tca_range_km: 1234.5,
            max_elevation_rad,
            observer_id: None,
            target_id: None,
        }
    }

    fn synthetic_sample(t_et_s: f64, margin_db: f64) -> ContactSamplePoint {
        ContactSamplePoint {
            t_et_s,
            azimuth_rad: 1.25,
            elevation_rad: 0.5,
            range_km: 900.0,
            range_rate_km_s: -3.2,
            doppler_hz: 89_900.0,
            doppler_rate_hz_s: 0.0,
            selected_modcod: None,
            achieved_info_rate_bps: None,
            margin_db,
            // Deliberately nonzero so the row-shaping tests prove the C3
            // passthrough (0.0 would be indistinguishable from a dropped
            // field defaulting).
            atmospheric_db: 0.75,
            off_boresight_rad: None,
            pointing_loss_db: None,
            above_min_elevation: true,
        }
    }

    /// Wrap a synthetic result as attitude-free per-station builder input.
    fn station_data(station_id: &str, result: ContactResult) -> StationContactData {
        StationContactData {
            station_id: station_id.to_string(),
            result,
            attitude: None,
        }
    }

    /// Output shaping from synthetic per-terminal results: row order is
    /// per-terminal (contacts in window order, then samples in time order),
    /// rows carry `kind` discriminators and station-id tags, the top json
    /// carries totals plus the per-station summary, and an absent maximum
    /// elevation omits the key entirely.
    #[test]
    fn contacts_output_orders_and_counts_rows() {
        let station_results = vec![
            station_data(
                "dss-14",
                ContactResult {
                    windows: vec![
                        synthetic_window(100.0, 220.0, Some(0.9)),
                        synthetic_window(300.0, 360.0, None),
                    ],
                    series: vec![synthetic_sample(100.0, 3.5), synthetic_sample(160.0, 4.1)],
                },
            ),
            station_data(
                "dss-43",
                ContactResult {
                    windows: vec![synthetic_window(400.0, 700.0, None)],
                    // A below-mask sample: the free-space margin is still a
                    // finite number, so the row MUST carry the mask flag for
                    // consumers to discard it.
                    series: vec![ContactSamplePoint {
                        elevation_rad: -0.2,
                        above_min_elevation: false,
                        ..synthetic_sample(400.0, -1.0)
                    }],
                },
            ),
        ];
        let out = build_comms_contacts_output(
            LinkDirection::Downlink,
            false,
            false,
            false,
            &station_results,
        )
        .expect("output should build");

        assert_eq!(out.json["ok"], json!(true));
        assert_eq!(out.json["operation"], json!("comms-contacts"));
        assert_eq!(out.json["direction"], json!("downlink"));
        assert_eq!(out.json["modem_enabled"], json!(false));
        assert_eq!(out.json["tracking_limits_enabled"], json!(false));
        assert_eq!(out.json["station_count"], json!(2));
        assert_eq!(out.json["contact_count"], json!(3));
        assert_eq!(out.json["sample_count"], json!(3));

        let stations = out.json["stations"].as_array().expect("stations array");
        assert_eq!(stations.len(), 2);
        assert_eq!(stations[0]["station_id"], json!("dss-14"));
        assert_eq!(stations[0]["contact_count"], json!(2));
        // total_contact_duration_s sums the station's window durations.
        assert_eq!(stations[0]["total_contact_duration_s"], json!(180.0));
        assert_eq!(stations[1]["station_id"], json!("dss-43"));
        assert_eq!(stations[1]["contact_count"], json!(1));
        assert_eq!(stations[1]["total_contact_duration_s"], json!(300.0));

        // Row order: station A contacts, station A samples, station B
        // contacts, station B samples — discriminated by `kind`.
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 6);
        let kinds: Vec<&str> = rows
            .iter()
            .map(|r| r["kind"].as_str().expect("kind should be a string"))
            .collect();
        assert_eq!(
            kinds,
            [
                "contact", "contact", "sample", "sample", "contact", "sample"
            ]
        );
        let station_ids: Vec<&str> = rows
            .iter()
            .map(|r| r["station_id"].as_str().expect("station_id string"))
            .collect();
        assert_eq!(
            station_ids,
            ["dss-14", "dss-14", "dss-14", "dss-14", "dss-43", "dss-43"]
        );

        // Contact rows mirror the window fields; a populated max elevation
        // serializes, an absent one omits the key entirely.
        assert_eq!(rows[0]["start_epoch_et_s"], json!(100.0));
        assert_eq!(rows[0]["end_epoch_et_s"], json!(220.0));
        assert_eq!(rows[0]["duration_s"], json!(120.0));
        assert_eq!(rows[0]["tca_epoch_et_s"], json!(160.0));
        assert_eq!(rows[0]["tca_range_km"], json!(1234.5));
        assert_eq!(rows[0]["max_elevation_rad"], json!(0.9));
        assert!(
            rows[1].get("max_elevation_rad").is_none(),
            "absent max elevation must omit the key"
        );
        assert!(
            rows[4].get("max_elevation_rad").is_none(),
            "absent max elevation must omit the key"
        );

        // Sample rows carry the geometry / Doppler / margin series plus the
        // mask flag (C1 self-describing-row invariant: a below-mask sample
        // still streams a finite margin, so the flag is the only in-row way
        // to discard nonphysical through-planet geometry).
        assert_eq!(rows[2]["t_et_s"], json!(100.0));
        assert_eq!(rows[2]["azimuth_rad"], json!(1.25));
        assert_eq!(rows[2]["elevation_rad"], json!(0.5));
        assert_eq!(rows[2]["range_km"], json!(900.0));
        assert_eq!(rows[2]["range_rate_km_s"], json!(-3.2));
        assert_eq!(rows[2]["doppler_hz"], json!(89_900.0));
        assert_eq!(rows[2]["margin_db"], json!(3.5));
        assert_eq!(rows[2]["above_min_elevation"], json!(true));
        assert_eq!(rows[5]["margin_db"], json!(-1.0));
        assert_eq!(rows[5]["above_min_elevation"], json!(false));
    }

    // ── rf_propagation (C3) ──────────────────────────────────────────────────

    /// MILESTONE KEY TEST (C3): both canonical examples carry an
    /// `rf_propagation` block (`itu_analytic` on the link budget,
    /// `free_space_only` on contacts, so both surfaces are exercised) and
    /// pass the full validate chain (also auto-covered by
    /// `roundtrip_examples.rs`).
    #[test]
    fn examples_validate_with_rf_propagation() {
        let spec = example_spec();
        assert_eq!(spec["rf_propagation"]["type"], json!("itu_analytic"));
        validate("comms-link-budget", spec)
            .expect("canonical link-budget example with itu_analytic should validate");

        let spec = contacts_example_spec();
        assert_eq!(spec["rf_propagation"]["type"], json!("free_space_only"));
        validate("comms-contacts", spec)
            .expect("canonical contacts example with free_space_only should validate");
    }

    /// An `itu_analytic` block that only sets `rain_rate_mm_h` picks up the
    /// serde defaults for everything else: water 7.5 g/m^3, exceedance
    /// 0.01 percent, height 4.0 km, circular polarization.
    #[test]
    fn rf_propagation_defaults_apply() {
        let dto: RfPropagationDto = serde_json::from_value(json!({
            "type": "itu_analytic",
            "rain_rate_mm_h": 12.0
        }))
        .expect("partial itu_analytic block should deserialize with defaults");
        assert_eq!(
            rf_propagation_into_core(Some(dto)),
            RfPropagationConfig::ItuAnalytic {
                water_vapor_density_g_m3: 7.5,
                rain_rate_mm_h: 12.0,
                rain_exceedance_percent: 0.01,
                rain_height_km: 4.0,
                rain_polarization: RainPolarization::Circular,
            }
        );
    }

    /// An omitted `rf_propagation` key keeps the C1/C2 behavior: the spec
    /// still validates and the lowering yields exactly `FreeSpaceOnly`
    /// (as does an explicit `free_space_only` block).
    #[test]
    fn omitted_block_lowers_to_free_space() {
        let mut spec = example_spec();
        spec.as_object_mut()
            .expect("spec should be an object")
            .remove("rf_propagation");
        let dto: CommsLinkBudgetDto = serde_json::from_value(spec.clone())
            .expect("spec without rf_propagation should deserialize");
        assert!(dto.rf_propagation.is_none());
        assert_eq!(
            rf_propagation_into_core(dto.rf_propagation),
            RfPropagationConfig::FreeSpaceOnly
        );
        validate("comms-link-budget", spec).expect("spec without rf_propagation should validate");

        // Explicit free_space_only lowers identically to the omitted form.
        assert_eq!(
            rf_propagation_into_core(Some(RfPropagationDto::FreeSpaceOnly)),
            RfPropagationConfig::FreeSpaceOnly
        );
    }

    /// Out-of-window `itu_analytic` numbers are rejected at validate time
    /// with the core message (naming the field) anchored at
    /// `/spec/rf_propagation`.
    #[test]
    fn validate_rejects_bad_rf_config() {
        let cases = [
            ("water_vapor_density_g_m3", json!(-1.0)),
            ("rain_exceedance_percent", json!(0.0)),
        ];
        for (field, bad) in cases {
            let mut spec = example_spec();
            spec["rf_propagation"][field] = bad;
            let err = validate("comms-link-budget", spec)
                .expect_err("out-of-window rf_propagation numbers must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/rf_propagation"));
            assert!(
                err.message.contains(field),
                "message must name {field}, got: {}",
                err.message
            );
        }
    }

    /// A transmitter carrier outside the `itu_analytic` frequency-validity
    /// windows is rejected at validate time (the carrier is resolvable
    /// from the link ends without any `Context`), anchored at
    /// `/spec/rf_propagation`: 94 GHz violates the gaseous 1-57 GHz
    /// window; 45 GHz violates the rain 1-40 GHz window while the
    /// example's rain rate (5 mm/h) is active but passes once the rain
    /// term is disabled; `free_space_only` imposes no window at all.
    #[test]
    fn validate_rejects_out_of_window_carrier() {
        let carrier_cases = [
            (94.0e9, "gaseous model validity window"),
            (45.0e9, "rain model validity window"),
        ];
        for (carrier_hz, needle) in carrier_cases {
            let mut spec = example_spec();
            spec["spacecraft_comms"]["transmitters"][0]["frequency_hz"] = json!(carrier_hz);
            let err = validate("comms-link-budget", spec)
                .expect_err("out-of-window itu_analytic carrier must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/rf_propagation"));
            assert!(
                err.message.contains(needle),
                "message must contain '{needle}', got: {}",
                err.message
            );
        }

        // Rain disabled: 45 GHz sits inside the gaseous-only window.
        let mut spec = example_spec();
        spec["spacecraft_comms"]["transmitters"][0]["frequency_hz"] = json!(45.0e9);
        spec["rf_propagation"]["rain_rate_mm_h"] = json!(0.0);
        validate("comms-link-budget", spec).expect("gaseous-only 45 GHz carrier should validate");

        // free_space_only imposes no carrier window (94 GHz W-band ok).
        let mut spec = example_spec();
        spec["spacecraft_comms"]["transmitters"][0]["frequency_hz"] = json!(94.0e9);
        spec["rf_propagation"] = json!({ "type": "free_space_only" });
        validate("comms-link-budget", spec)
            .expect("free_space_only imposes no carrier validity window");

        // The contacts surface runs the same check per resolved carrier.
        let mut spec = contacts_example_spec();
        spec["spacecraft_comms"]["transmitters"][0]["frequency_hz"] = json!(94.0e9);
        spec["rf_propagation"] = json!({ "type": "itu_analytic" });
        let err = validate("comms-contacts", spec)
            .expect_err("out-of-window contacts carrier must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/rf_propagation"));
        assert!(
            err.message.contains("gaseous model validity window"),
            "message must name the gaseous window, got: {}",
            err.message
        );
    }

    /// `deny_unknown_fields` holds at the new enum: an `rf_propagation`
    /// block carrying an unknown key fails deserialization, both directly
    /// and through the full spec surface.
    #[test]
    fn unknown_field_rejected() {
        let err = serde_json::from_value::<RfPropagationDto>(json!({
            "type": "itu_analytic",
            "rain_rate_mm_h": 5.0,
            "bogus_knob": 1.0
        }))
        .expect_err("unknown itu_analytic field must be rejected");
        assert!(
            err.to_string().contains("bogus_knob"),
            "message must name the unknown field, got: {err}"
        );

        let mut spec = example_spec();
        spec["rf_propagation"]["bogus_knob"] = json!(1.0);
        let err = validate("comms-link-budget", spec)
            .expect_err("unknown rf_propagation field must fail deserialization");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec"));
    }

    /// The contact sample rows pass the per-instant atmospheric loss
    /// through: the fixture's deliberately nonzero 0.75 dB shows up
    /// verbatim in the streamed row JSON (no service run needed).
    #[test]
    fn contacts_row_carries_atmospheric_db() {
        let station_results = vec![station_data(
            "dss-14",
            ContactResult {
                windows: vec![synthetic_window(100.0, 220.0, Some(0.9))],
                series: vec![synthetic_sample(100.0, 3.5)],
            },
        )];
        let out = build_comms_contacts_output(
            LinkDirection::Downlink,
            false,
            false,
            false,
            &station_results,
        )
        .expect("output should build");
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[1]["kind"], json!("sample"));
        assert_eq!(rows[1]["atmospheric_db"], json!(0.75));
    }

    // ── modem / tracking limits / central mu (C4) ────────────────────────────

    /// MILESTONE KEY TEST (C4 transport): both extended canonical examples
    /// carry their C4 blocks — the 4-rung DVB-S2 modem ladder under
    /// threshold-hysteresis ACM on `comms-link-budget`, the 250 kHz
    /// tracking limit on `comms-contacts` — and pass the full `validate`
    /// chain (also auto-covered by `roundtrip_examples.rs`).
    #[test]
    fn examples_validate_with_modem_and_tracking() {
        let spec = example_spec();
        assert_eq!(spec["modem"]["symbol_rate_hz"], json!(2.0e6));
        assert_eq!(
            spec["modem"]["modcods"],
            json!([
                "dvbs2-qpsk-1/2",
                "dvbs2-qpsk-3/4",
                "dvbs2-8psk-3/4",
                "dvbs2-16apsk-3/4"
            ])
        );
        assert_eq!(spec["modem"]["acm"]["type"], json!("threshold_hysteresis"));
        assert_eq!(spec["modem"]["acm"]["up_threshold_db"], json!(3.0));
        // The 4.0 dB hold band clears the 4-rung ladder's largest
        // adjacent-rung margin delta (~3.875 dB): the frozen no-chatter
        // requirement enforced by core validation.
        assert_eq!(spec["modem"]["acm"]["down_threshold_db"], json!(-1.0));
        validate("comms-link-budget", spec)
            .expect("canonical link-budget example with the modem block should validate");

        let spec = contacts_example_spec();
        assert_eq!(
            spec["tracking_limits"]["max_abs_doppler_hz"],
            json!(250000.0)
        );
        validate("comms-contacts", spec)
            .expect("canonical contacts example with tracking_limits should validate");
    }

    /// A modem ladder naming an unknown MODCOD id is rejected at
    /// `/spec/modem` with the core message naming the id.
    #[test]
    fn validate_rejects_unknown_modcod_id() {
        let mut spec = example_spec();
        spec["modem"]["modcods"][1] = json!("no-such-modcod");
        let err =
            validate("comms-link-budget", spec).expect_err("unknown modcod id must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/modem"));
        assert!(
            err.message.contains("no-such-modcod"),
            "message must name the unknown id, got: {}",
            err.message
        );

        // The contacts surface runs the same lowering.
        let mut spec = contacts_example_spec();
        spec["modem"] = example_spec()["modem"].clone();
        spec["modem"]["modcods"][1] = json!("no-such-modcod");
        let err = validate("comms-contacts", spec).expect_err("unknown modcod id must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/modem"));
        assert!(
            err.message.contains("no-such-modcod"),
            "message must name the unknown id, got: {}",
            err.message
        );
    }

    /// `threshold_hysteresis` with `up_threshold_db` equal to
    /// `down_threshold_db` violates the frozen strict-inequality band and
    /// is rejected at `/spec/modem` naming both fields.
    #[test]
    fn validate_rejects_equal_acm_thresholds() {
        let mut spec = example_spec();
        spec["modem"]["acm"] = json!({
            "type": "threshold_hysteresis",
            "up_threshold_db": 2.0,
            "down_threshold_db": 2.0
        });
        let err =
            validate("comms-link-budget", spec).expect_err("equal ACM thresholds must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/modem"));
        assert!(
            err.message.contains("up_threshold_db") && err.message.contains("down_threshold_db"),
            "message must name both threshold fields, got: {}",
            err.message
        );
    }

    /// A `tracking_limits` block with no bound set gates nothing and is
    /// rejected at `/spec/tracking_limits` (the core message names both
    /// bound fields).
    #[test]
    fn validate_rejects_empty_tracking_limits() {
        let mut spec = contacts_example_spec();
        spec["tracking_limits"] = json!({});
        let err = validate("comms-contacts", spec)
            .expect_err("an empty tracking_limits block must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/tracking_limits"));
        assert!(
            err.message.contains("max_abs_doppler_hz")
                && err.message.contains("max_abs_doppler_rate_hz_s"),
            "message must name both bound fields, got: {}",
            err.message
        );
    }

    /// An explicit `central_mu_km3_s2` must be finite and at least 0.0:
    /// negative values are rejected through the JSON surface on BOTH
    /// operations, and NaN/infinities through the guard directly (JSON
    /// cannot encode non-finite literals), all anchored at
    /// `/spec/central_mu_km3_s2`.
    #[test]
    fn validate_rejects_bad_central_mu() {
        for (operation, mut spec) in [
            ("comms-link-budget", example_spec()),
            ("comms-contacts", contacts_example_spec()),
        ] {
            spec["central_mu_km3_s2"] = json!(-398600.4418);
            let err = validate(operation, spec).expect_err("negative central mu must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/central_mu_km3_s2"));
            assert!(
                err.message.contains("central_mu_km3_s2"),
                "message must name the field, got: {}",
                err.message
            );
        }
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err = validate_explicit_central_mu(bad)
                .expect_err("non-finite central mu must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/central_mu_km3_s2"));
        }
        // 0.0 (force-free) and positive finite values are accepted.
        validate_explicit_central_mu(0.0).expect("0.0 = force-free must be accepted");
        validate_explicit_central_mu(398600.4418).expect("finite positive mu must be accepted");
    }

    /// FROZEN central-mu precedence at the resolution helper: an explicit
    /// value wins over the registry body; an absent value resolves the
    /// scenario central body from `global_body_registry()`; no central
    /// body (or an unknown one) falls back to 0.0 (force-free).
    #[test]
    fn central_mu_resolution_precedence() {
        let earth_mu = global_body_registry()
            .get("earth")
            .expect("registry has earth")
            .mu_km3_s2;
        // (1) Explicit wins, even over a resolvable central body.
        assert_eq!(
            resolve_central_mu(Some(1.0), Some("earth")).expect("explicit mu resolves"),
            1.0
        );
        // (2) Registry fallback takes the central body's mu.
        assert_eq!(
            resolve_central_mu(None, Some("earth")).expect("registry mu resolves"),
            earth_mu
        );
        // (3) Force-free fallback: no central body or an unknown one.
        assert_eq!(
            resolve_central_mu(None, None).expect("no-body fallback resolves"),
            0.0
        );
        assert_eq!(
            resolve_central_mu(None, Some("no-such-body")).expect("unknown-body fallback"),
            0.0
        );
    }

    /// Omitted C4 blocks keep the C3 behavior: the specs still validate,
    /// `modem`/`central_mu_km3_s2`/`tracking_limits` all deserialize to
    /// `None`, and the lowered request values are the C3 neutrals
    /// (`modem = None`; mu resolution handles the absent value at run
    /// time).
    #[test]
    fn omitted_c4_blocks_validate_and_lower_to_none() {
        let mut spec = example_spec();
        let obj = spec.as_object_mut().expect("spec should be an object");
        obj.remove("modem");
        obj.remove("central_mu_km3_s2");
        let dto: CommsLinkBudgetDto = serde_json::from_value(spec.clone())
            .expect("spec without the C4 blocks should deserialize");
        assert!(dto.modem.is_none());
        assert!(dto.central_mu_km3_s2.is_none());
        assert!(
            dto.modem
                .map(|modem| modem_into_core(modem, "/spec/modem"))
                .transpose()
                .expect("lowers")
                .is_none()
        );
        validate("comms-link-budget", spec)
            .expect("spec without the C4 blocks should validate (C3-compatible)");

        let mut spec = contacts_example_spec();
        let obj = spec.as_object_mut().expect("spec should be an object");
        obj.remove("modem");
        obj.remove("central_mu_km3_s2");
        obj.remove("tracking_limits");
        let dto: CommsContactsDto = serde_json::from_value(spec.clone())
            .expect("contacts spec without the C4 blocks should deserialize");
        assert!(dto.modem.is_none());
        assert!(dto.central_mu_km3_s2.is_none());
        assert!(dto.tracking_limits.is_none());
        assert!(
            dto.tracking_limits
                .map(tracking_limits_into_core)
                .transpose()
                .expect("lowers")
                .is_none()
        );
        validate("comms-contacts", spec)
            .expect("contacts spec without the C4 blocks should validate (C3-compatible)");
    }

    /// Row shaping (C4): with the modem absent the two modem columns
    /// serialize as EXPLICIT nulls (keys present — the deliberate contrast
    /// with `max_elevation_rad`, which omits its key), and with the modem
    /// present the values round-trip verbatim, on BOTH row surfaces.
    #[test]
    fn rows_serialize_modem_columns_as_explicit_nulls_or_values() {
        // Contact sample rows: modem-None...
        let none_sample = synthetic_sample(100.0, 3.5);
        let row = serde_json::to_value(contact_sample_row("dss-14", &none_sample))
            .expect("row should serialize");
        let obj = row.as_object().expect("row should be an object");
        assert!(obj.contains_key("selected_modcod"), "key must be present");
        assert!(
            obj.contains_key("achieved_info_rate_bps"),
            "key must be present"
        );
        assert!(row["selected_modcod"].is_null(), "explicit null expected");
        assert!(
            row["achieved_info_rate_bps"].is_null(),
            "explicit null expected"
        );
        assert_eq!(row["doppler_rate_hz_s"], json!(0.0));

        // ...and modem-Some round-trips the values (plus the rate column).
        let some_sample = ContactSamplePoint {
            doppler_rate_hz_s: -42.5,
            selected_modcod: Some("dvbs2-8psk-3/4"),
            achieved_info_rate_bps: Some(4.456e6),
            ..synthetic_sample(160.0, 4.1)
        };
        let row = serde_json::to_value(contact_sample_row("dss-14", &some_sample))
            .expect("row should serialize");
        assert_eq!(row["selected_modcod"], json!("dvbs2-8psk-3/4"));
        assert_eq!(row["achieved_info_rate_bps"], json!(4.456e6));
        assert_eq!(row["doppler_rate_hz_s"], json!(-42.5));

        // Link-budget rows: same explicit-null convention.
        let none_sample = summary_sample(0.0, 1.0, true, 3.5);
        let row =
            serde_json::to_value(link_budget_row(&none_sample)).expect("row should serialize");
        let obj = row.as_object().expect("row should be an object");
        assert!(obj.contains_key("selected_modcod"), "key must be present");
        assert!(row["selected_modcod"].is_null(), "explicit null expected");
        assert!(
            row["achieved_info_rate_bps"].is_null(),
            "explicit null expected"
        );

        let mut some_sample = summary_sample(60.0, 1.0, true, 3.5);
        some_sample.range_rate_km_s = -3.2;
        some_sample.doppler_hz = 89_900.0;
        some_sample.doppler_rate_hz_s = -42.5;
        some_sample.selected_modcod = Some("dvbs2-qpsk-1/2");
        some_sample.achieved_info_rate_bps = Some(1.977e6);
        let row =
            serde_json::to_value(link_budget_row(&some_sample)).expect("row should serialize");
        assert_eq!(row["range_rate_km_s"], json!(-3.2));
        assert_eq!(row["doppler_hz"], json!(89_900.0));
        assert_eq!(row["doppler_rate_hz_s"], json!(-42.5));
        assert_eq!(row["selected_modcod"], json!("dvbs2-qpsk-1/2"));
        assert_eq!(row["achieved_info_rate_bps"], json!(1.977e6));
    }

    // ── relay mode (C5) ──────────────────────────────────────────────────────

    /// A complete relay-mode `comms-contacts` spec: a two-leg
    /// ground-to-relay-to-ground bent pipe over one dss-14-like terminal,
    /// the junction transponder wired `up-ant` to `down-ant` with a
    /// translation exactly consistent with the two carriers
    /// (8.425 GHz - 7.15 GHz = 1.275 GHz).
    fn relay_spec() -> Value {
        json!({
            "propagation": crate::operations::analysis::leo_propagation_block(),
            "ground_terminals": [{
                "station": {
                    "id": "dss-14",
                    "lat_deg": 35.426,
                    "lon_deg": -116.89,
                    "alt_km": 1.002,
                    "min_elevation_deg": 6.0
                },
                "antennas": [{
                    "name": "dish-34m",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "parabolic",
                        "diameter_m": 34.0,
                        "aperture_efficiency": 0.7
                    },
                    "polarization": "rhcp"
                }],
                "transmitters": [{
                    "name": "x-up",
                    "frequency_hz": 7.15e9,
                    "rf_power_w": 200.0,
                    "line_loss_db": 0.5,
                    "antenna": "dish-34m"
                }],
                "receivers": [{
                    "name": "x-down",
                    "antenna": "dish-34m",
                    "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
                    "line_loss_db": 0.2
                }]
            }],
            "spacecraft_comms": {
                "antennas": [
                    {
                        "name": "up-ant",
                        "boresight_b": [0.0, 0.0, -1.0],
                        "reference_b": [1.0, 0.0, 0.0],
                        "pattern": {
                            "type": "gaussian",
                            "peak_gain_dbi": 27.0,
                            "half_power_beamwidth_deg": 4.0
                        },
                        "polarization": "rhcp"
                    },
                    {
                        "name": "down-ant",
                        "boresight_b": [0.0, 0.0, 1.0],
                        "reference_b": [1.0, 0.0, 0.0],
                        "pattern": {
                            "type": "gaussian",
                            "peak_gain_dbi": 27.0,
                            "half_power_beamwidth_deg": 4.0
                        },
                        "polarization": "rhcp"
                    }
                ],
                "transmitters": [{
                    "name": "relay-tx",
                    "frequency_hz": 8.425e9,
                    "rf_power_w": 20.0,
                    "line_loss_db": 1.5,
                    "antenna": "down-ant"
                }],
                "receivers": [{
                    "name": "relay-rx",
                    "antenna": "up-ant",
                    "noise": { "type": "system_noise_temperature", "temp_k": 300.0 },
                    "line_loss_db": 0.5
                }],
                "transponders": [{
                    "name": "xpond",
                    "receive_antenna": "up-ant",
                    "transmit_antenna": "down-ant",
                    "translation_frequency_hz": 1.275e9,
                    "gain_db": 100.0
                }]
            },
            "relay": {
                "legs": [
                    {
                        "tx": { "type": "ground", "station_id": "dss-14" },
                        "rx": { "type": "relay" },
                        "transmitter": "x-up",
                        "receiver": "relay-rx"
                    },
                    {
                        "tx": { "type": "relay" },
                        "rx": { "type": "ground", "station_id": "dss-14" },
                        "transmitter": "relay-tx",
                        "receiver": "x-down"
                    }
                ],
                "transponders": ["xpond"],
                "bit_rate_bps": 1.0e6,
                "required_ebn0_db": 4.4,
                "occluders": ["earth"]
            },
            "rf_propagation": { "type": "free_space_only" },
            "closure_threshold_db": 0.0,
            "sample_step_s": 60.0
        })
    }

    fn expect_relay_rejection(spec: Value, path: &str, needle: &str) {
        let err = validate("comms-contacts", spec).expect_err("spec must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some(path));
        assert!(
            err.message.contains(needle),
            "message must contain '{needle}', got: {}",
            err.message
        );
    }

    /// MILESTONE KEY TEST (C5 transport): the complete relay-mode spec —
    /// two-leg ground-to-relay-to-ground bent pipe, junction transponder
    /// wired with a translation consistent with the two carriers — passes
    /// the full validate chain.
    #[test]
    fn relay_mode_spec_validates() {
        validate("comms-contacts", relay_spec()).expect("relay-mode spec should validate");
    }

    /// Mode exclusivity: both `link` and `relay` present anchors at
    /// `/spec/link`; neither anchors at `/spec`.
    #[test]
    fn validate_rejects_both_and_neither_mode() {
        let mut spec = relay_spec();
        spec["link"] = contacts_example_spec()["link"].clone();
        expect_relay_rejection(spec, "/spec/link", "exactly one of link or relay");

        let mut spec = contacts_example_spec();
        spec.as_object_mut()
            .expect("spec should be an object")
            .remove("link");
        expect_relay_rejection(spec, "/spec", "exactly one of link or relay");
    }

    /// v1 rejections: `modem`, `tracking_limits`, and non-empty
    /// `extra_constraints` are not supported in relay mode.
    #[test]
    fn validate_rejects_station_only_blocks_in_relay_mode() {
        let mut spec = relay_spec();
        spec["modem"] = example_spec()["modem"].clone();
        expect_relay_rejection(spec, "/spec/modem", "not supported in relay mode (v1)");

        let mut spec = relay_spec();
        spec["tracking_limits"] = json!({ "max_abs_doppler_hz": 250000.0 });
        expect_relay_rejection(
            spec,
            "/spec/tracking_limits",
            "not supported in relay mode (v1)",
        );

        let mut spec = relay_spec();
        spec["extra_constraints"] = json!([{ "type": "occlusion", "bodies": ["earth"] }]);
        expect_relay_rejection(
            spec,
            "/spec/extra_constraints",
            "not supported in relay mode (v1)",
        );
    }

    /// A `Ground` leg end whose station id matches no lowered terminal is
    /// rejected at the offending end, naming the id.
    #[test]
    fn validate_rejects_unknown_relay_station_id() {
        let mut spec = relay_spec();
        spec["relay"]["legs"][1]["rx"]["station_id"] = json!("dss-43");
        expect_relay_rejection(spec, "/spec/relay/legs/1/rx", "dss-43");
    }

    /// A `user` leg end without the user blocks is rejected at
    /// `/spec/relay/user_propagation` (checked before `user_comms`).
    #[test]
    fn validate_rejects_user_end_without_user_blocks() {
        let mut spec = relay_spec();
        spec["relay"]["legs"][1]["rx"] = json!({ "type": "user" });
        spec["relay"]["legs"][1]["receiver"] = json!("user-rx");
        expect_relay_rejection(spec, "/spec/relay/user_propagation", "user_propagation");
    }

    /// Transponder-count mismatch and a single leg are structural
    /// pre-check rejections (the leg-count check runs first).
    #[test]
    fn validate_rejects_relay_structure_errors() {
        let mut spec = relay_spec();
        spec["relay"]["transponders"] = json!([]);
        expect_relay_rejection(spec, "/spec/relay/transponders", "one per junction");

        let mut spec = relay_spec();
        let first_leg = spec["relay"]["legs"][0].clone();
        spec["relay"]["legs"] = json!([first_leg]);
        expect_relay_rejection(spec, "/spec/relay/legs", "at least 2 legs");
    }

    /// A ground-to-ground leg is rejected naming the leg index.
    #[test]
    fn validate_rejects_ground_to_ground_relay_leg() {
        let mut spec = relay_spec();
        spec["relay"]["legs"][1]["tx"] = json!({ "type": "ground", "station_id": "dss-14" });
        expect_relay_rejection(spec, "/spec/relay/legs/1", "ground-to-ground");
    }

    /// An occluder key that fails `BodyId::new` (empty string) is
    /// rejected at its index at validate time, and an occluder that
    /// lowers but resolves against NO registry body is rejected at the
    /// list path naming the body — even though the bent-pipe fixture has
    /// no crosslink leg (ground legs never forward occluders, so without
    /// the registry resolution here the misspelled body would be
    /// silently discarded).
    #[test]
    fn validate_rejects_bad_relay_occluder() {
        let mut spec = relay_spec();
        spec["relay"]["occluders"] = json!([""]);
        expect_relay_rejection(spec, "/spec/relay/occluders/0", "non-empty");

        let mut spec = relay_spec();
        spec["relay"]["occluders"] = json!(["mun"]);
        expect_relay_rejection(spec, "/spec/relay/occluders", "mun");
    }

    /// The end-kind junction rules are enforced by RUN exactly like
    /// validate (run must reject everything validate rejects): a
    /// mis-joined relay path — ground-to-relay then user-to-ground, so
    /// junction 0's receive end kind 'relay' differs from the next
    /// transmit end kind 'user' — errors at `/spec/relay/legs/1/tx`
    /// BEFORE any propagation or LinkSpec is built. Without the run-side
    /// junction check this spec would proceed to lowering (and, with
    /// JSON-identical user/relay chains, silently compute a junction
    /// spanning two different spacecraft).
    #[test]
    fn run_rejects_misjoined_relay_junction_like_validate() {
        let mut spec = relay_spec();
        spec["relay"]["legs"][1]["tx"] = json!({ "type": "user" });

        // Validate rejects it...
        let err = validate("comms-contacts", spec.clone()).expect_err("validate must reject");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/relay/legs/1/tx"));
        assert!(
            err.message.contains("junction"),
            "message must name the junction rule, got: {}",
            err.message
        );

        // ...and run rejects it with the SAME path and rule.
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let err = run("comms-contacts", spec, ctx, Backend::Full)
            .expect_err("run must reject the mis-joined junction too");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/relay/legs/1/tx"));
        assert!(
            err.message.contains("junction"),
            "message must name the junction rule, got: {}",
            err.message
        );
    }

    /// Station-mode regression: the canonical example is untouched by C5
    /// — it still validates, deserializes into the station mode (`link`
    /// present, `relay` absent, empty transponder list), and its
    /// row/summary shaping stays on the `contact`/`sample` kinds.
    #[test]
    fn station_mode_canonical_example_unchanged() {
        let spec = contacts_example_spec();
        assert!(
            spec.get("relay").is_none(),
            "the canonical example must stay a station-mode envelope"
        );
        let dto: CommsContactsDto =
            serde_json::from_value(spec.clone()).expect("example should deserialize");
        assert!(dto.link.is_some(), "station mode carries a link block");
        assert!(dto.relay.is_none(), "station mode carries no relay block");
        assert!(
            dto.spacecraft_comms.transponders.is_empty(),
            "pre-C5 specs lower with an empty transponder list"
        );
        validate("comms-contacts", spec).expect("canonical example should keep validating");
    }

    /// Relay leg-sample rows serialize the FIXED self-describing column
    /// set (the C4 explicit-null precedent): ground legs null `occluded`,
    /// crosslink legs null the four ground columns; no modem columns
    /// exist on relay rows (frozen v1: relay legs carry no modem).
    #[test]
    fn relay_leg_sample_rows_serialize_explicit_nulls_per_leg_kind() {
        // Ground leg: the crosslink column is the explicit null.
        let row = serde_json::to_value(relay_ground_leg_sample_row(
            0,
            &synthetic_sample(100.0, 3.5),
        ))
        .expect("ground leg row should serialize");
        let obj = row.as_object().expect("row should be an object");
        for key in [
            "azimuth_rad",
            "elevation_rad",
            "above_min_elevation",
            "atmospheric_db",
            "occluded",
        ] {
            assert!(obj.contains_key(key), "key '{key}' must be present");
        }
        assert_eq!(row["kind"], json!("leg_sample"));
        assert_eq!(row["leg_index"], json!(0));
        assert_eq!(row["azimuth_rad"], json!(1.25));
        assert_eq!(row["elevation_rad"], json!(0.5));
        assert_eq!(row["above_min_elevation"], json!(true));
        assert_eq!(row["atmospheric_db"], json!(0.75));
        assert!(row["occluded"].is_null(), "explicit null expected");
        assert_eq!(row["margin_db"], json!(3.5));
        assert!(
            obj.get("selected_modcod").is_none() && obj.get("achieved_info_rate_bps").is_none(),
            "relay leg rows carry no modem columns (frozen v1)"
        );

        // Crosslink leg: the four ground columns are the explicit nulls.
        let crosslink_sample = CrosslinkSamplePoint {
            t_et_s: 160.0,
            range_km: 4000.0,
            range_rate_km_s: 1.5,
            doppler_hz: -42_150.0,
            doppler_rate_hz_s: 0.25,
            selected_modcod: None,
            achieved_info_rate_bps: None,
            margin_db: 2.5,
            occluded: true,
        };
        let row = serde_json::to_value(relay_crosslink_leg_sample_row(1, &crosslink_sample))
            .expect("crosslink leg row should serialize");
        let obj = row.as_object().expect("row should be an object");
        for key in [
            "azimuth_rad",
            "elevation_rad",
            "above_min_elevation",
            "atmospheric_db",
        ] {
            assert!(obj.contains_key(key), "key '{key}' must be present");
            assert!(row[key].is_null(), "'{key}' must be an explicit null");
        }
        assert_eq!(row["leg_index"], json!(1));
        assert_eq!(row["occluded"], json!(true));
        assert_eq!(row["range_km"], json!(4000.0));
        assert_eq!(row["range_rate_km_s"], json!(1.5));
        assert_eq!(row["doppler_hz"], json!(-42_150.0));
        assert_eq!(row["doppler_rate_hz_s"], json!(0.25));
        assert_eq!(row["margin_db"], json!(2.5));
    }

    /// Relay output shaping from a synthetic result: row order is
    /// per-leg (`leg_contact` then `leg_sample`) in path order, then
    /// `path_contact`, then `path_sample`; end descriptors are compact
    /// (`ground:<id>`, `relay`, `user`); `path_contact` rows carry NO tca
    /// keys (an intersected interval has no meaningful tca); the top-level
    /// json carries the mode, the per-leg summary, and counts only.
    #[test]
    fn relay_output_orders_rows_and_shapes_summary() {
        let leg_dtos = vec![
            RelayLegDto {
                tx: RelayEndDto::Ground {
                    station_id: "dss-14".to_string(),
                },
                rx: RelayEndDto::Relay,
                transmitter: "x-up".to_string(),
                receiver: "relay-rx".to_string(),
            },
            RelayLegDto {
                tx: RelayEndDto::Relay,
                rx: RelayEndDto::User,
                transmitter: "relay-tx".to_string(),
                receiver: "user-rx".to_string(),
            },
        ];
        let crosslink_sample = CrosslinkSamplePoint {
            t_et_s: 100.0,
            range_km: 4000.0,
            range_rate_km_s: 1.5,
            doppler_hz: -42_150.0,
            doppler_rate_hz_s: 0.25,
            selected_modcod: None,
            achieved_info_rate_bps: None,
            margin_db: 2.5,
            occluded: false,
        };
        let result = RelayContactResult {
            legs: vec![
                RelayLegContact::Ground(ContactResult {
                    windows: vec![synthetic_window(100.0, 220.0, Some(0.9))],
                    series: vec![synthetic_sample(100.0, 3.5)],
                }),
                RelayLegContact::Crosslink(native_core::comms::CrosslinkContactResult {
                    windows: vec![synthetic_window(150.0, 260.0, None)],
                    series: vec![crosslink_sample],
                }),
            ],
            end_to_end_windows: vec![synthetic_window(150.0, 220.0, None)],
            series: vec![RelayEndToEndSample {
                t_et_s: 100.0,
                cn0_dbhz: 70.25,
                ebn0_db: 10.25,
                margin_db: 5.85,
                closed: true,
                all_legs_feasible: false,
            }],
        };
        let out =
            build_relay_contacts_output(&leg_dtos, &result).expect("relay output should build");

        // Top-level json: mode, per-leg summary, counts — no row vectors.
        assert_eq!(out.json["ok"], json!(true));
        assert_eq!(out.json["operation"], json!("comms-contacts"));
        assert_eq!(out.json["mode"], json!("relay"));
        assert_eq!(out.json["leg_count"], json!(2));
        assert_eq!(out.json["path_contact_count"], json!(1));
        assert_eq!(out.json["path_total_contact_duration_s"], json!(70.0));
        assert_eq!(out.json["sample_count"], json!(1));
        let legs = out.json["legs"].as_array().expect("legs array");
        assert_eq!(legs.len(), 2);
        assert_eq!(legs[0]["leg_index"], json!(0));
        assert_eq!(legs[0]["kind"], json!("ground"));
        assert_eq!(legs[0]["direction"], json!("uplink"));
        assert_eq!(legs[0]["contact_count"], json!(1));
        assert_eq!(legs[0]["total_contact_duration_s"], json!(120.0));
        assert_eq!(legs[1]["kind"], json!("crosslink"));
        assert_eq!(legs[1]["direction"], json!("crosslink"));
        assert_eq!(legs[1]["total_contact_duration_s"], json!(110.0));

        // Row order and kinds.
        let rows = out.rows.expect("rows should stream");
        let kinds: Vec<&str> = rows
            .iter()
            .map(|r| r["kind"].as_str().expect("kind should be a string"))
            .collect();
        assert_eq!(
            kinds,
            [
                "leg_contact",
                "leg_sample",
                "leg_contact",
                "leg_sample",
                "path_contact",
                "path_sample"
            ]
        );

        // Leg-contact rows carry the compact end descriptors and the
        // max-elevation omission convention.
        assert_eq!(rows[0]["leg_index"], json!(0));
        assert_eq!(rows[0]["tx"], json!("ground:dss-14"));
        assert_eq!(rows[0]["rx"], json!("relay"));
        assert_eq!(rows[0]["max_elevation_rad"], json!(0.9));
        assert_eq!(rows[2]["tx"], json!("relay"));
        assert_eq!(rows[2]["rx"], json!("user"));
        assert!(
            rows[2].get("max_elevation_rad").is_none(),
            "absent max elevation must omit the key"
        );

        // Path-contact rows: window fields only, NO tca keys.
        let path_contact = rows[4].as_object().expect("row should be an object");
        assert_eq!(path_contact["start_epoch_et_s"], json!(150.0));
        assert_eq!(path_contact["end_epoch_et_s"], json!(220.0));
        assert_eq!(path_contact["duration_s"], json!(70.0));
        assert!(
            path_contact.get("tca_epoch_et_s").is_none()
                && path_contact.get("tca_range_km").is_none(),
            "path_contact rows must not carry tca fields"
        );

        // Path-sample rows: the composed end-to-end chain columns.
        assert_eq!(rows[5]["t_et_s"], json!(100.0));
        assert_eq!(rows[5]["cn0_dbhz"], json!(70.25));
        assert_eq!(rows[5]["ebn0_db"], json!(10.25));
        assert_eq!(rows[5]["margin_db"], json!(5.85));
        assert_eq!(rows[5]["closed"], json!(true));
        assert_eq!(rows[5]["all_legs_feasible"], json!(false));
    }

    // ── simulate-comms (C6) ──────────────────────────────────────────────────

    use native_core::{
        analysis::comms::{CommsTelemetry, FlowDirection, TransmitGateEvent},
        comms::CommsSimulationSummary,
    };

    fn simulate_example_spec() -> Value {
        simulate_comms_example()["spec"].clone()
    }

    /// MILESTONE KEY TEST (C6 transport): the canonical `simulate-comms`
    /// example — constant-rate generation into an 8 Gbit recorder drained
    /// by the X-band downlink — passes the full validate chain (also
    /// auto-covered by `roundtrip_examples.rs` on both feature builds).
    #[test]
    fn simulate_comms_example_validates() {
        validate("simulate-comms", simulate_example_spec())
            .expect("canonical simulate-comms example spec should validate");
    }

    /// FROZEN v1 scope gate: direction `uplink` is rejected at
    /// `/spec/link/direction` with the downlink-only message, BEFORE any
    /// lowering.
    #[test]
    fn simulate_comms_rejects_uplink() {
        let mut spec = simulate_example_spec();
        spec["link"]["direction"] = json!("uplink");
        let err = validate("simulate-comms", spec).expect_err("uplink must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/link/direction"));
        assert!(
            err.message
                .contains("simulate-comms v1 models the onboard recorder drained by a downlink"),
            "message must state the downlink-only rule, got: {}",
            err.message
        );
    }

    /// Bad generation profiles fail at `/spec/generation` with the core
    /// profile message bubbled: a zero duty fraction and non-increasing
    /// piecewise knots.
    #[test]
    fn simulate_comms_rejects_bad_generation() {
        let mut spec = simulate_example_spec();
        spec["generation"] = json!({
            "type": "duty_cycled",
            "rate_bps": 1.0e6,
            "period_s": 100.0,
            "duty_fraction": 0.0
        });
        let err = validate("simulate-comms", spec).expect_err("zero duty must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/generation"));
        for needle in ["DutyCycled", "duty_fraction"] {
            assert!(
                err.message.contains(needle),
                "message must contain '{needle}', got: {}",
                err.message
            );
        }

        let mut spec = simulate_example_spec();
        spec["generation"] = json!({
            "type": "piecewise_timeline",
            "steps": [
                { "t_s": 10.0, "rate_bps": 1.0e6 },
                { "t_s": 10.0, "rate_bps": 2.0e6 }
            ]
        });
        let err =
            validate("simulate-comms", spec).expect_err("non-increasing knots must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/generation"));
        for needle in ["PiecewiseTimeline", "strictly", "t_s"] {
            assert!(
                err.message.contains(needle),
                "message must contain '{needle}', got: {}",
                err.message
            );
        }
    }

    /// Bad recorder blocks fail at `/spec/recorder` with the core message
    /// naming the violated bound: initial fill above capacity, and a zero
    /// capacity.
    #[test]
    fn simulate_comms_rejects_bad_recorder() {
        let mut spec = simulate_example_spec();
        spec["recorder"] = json!({ "capacity_bits": 100.0, "initial_fill_bits": 200.0 });
        let err = validate("simulate-comms", spec).expect_err("overfull recorder must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/recorder"));
        for needle in ["initial_fill_bits", "capacity_bits"] {
            assert!(
                err.message.contains(needle),
                "message must name the bound via '{needle}', got: {}",
                err.message
            );
        }

        let mut spec = simulate_example_spec();
        spec["recorder"] = json!({ "capacity_bits": 0.0 });
        let err =
            validate("simulate-comms", spec).expect_err("zero-capacity recorder must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/recorder"));
        assert!(
            err.message.contains("capacity_bits"),
            "message must name capacity_bits, got: {}",
            err.message
        );
    }

    /// Sampling and march-step guards: a zero `sample_step_s` rejects
    /// through the shared `validate_sampling` path; a zero `sim_step_s`
    /// rejects through the JSON surface and a NaN through the guard
    /// directly (JSON cannot encode non-finite literals), both anchored
    /// at `/spec/sim_step_s`.
    #[test]
    fn simulate_comms_rejects_bad_sampling_and_sim_step() {
        let mut spec = simulate_example_spec();
        spec["sample_step_s"] = json!(0.0);
        let err = validate("simulate-comms", spec).expect_err("zero sample step must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/sample_step_s"));

        let mut spec = simulate_example_spec();
        spec["sim_step_s"] = json!(0.0);
        let err = validate("simulate-comms", spec).expect_err("zero sim step must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/sim_step_s"));
        assert!(
            err.message.contains("sim_step_s"),
            "message must name sim_step_s, got: {}",
            err.message
        );

        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err =
                validate_sim_step(Some(bad)).expect_err("non-finite sim step must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/sim_step_s"));
        }
        validate_sim_step(None).expect("absent sim step selects the sample step");
        validate_sim_step(Some(10.0)).expect("positive finite sim step must be accepted");
    }

    /// The FROZEN throughput convention's overhead efficiency factor:
    /// out-of-range values reject at `/spec/overhead_efficiency` through
    /// the JSON surface and the guard directly (JSON cannot encode
    /// non-finite literals); an absent key defaults to 1.0 (no overhead)
    /// and validates.
    #[test]
    fn simulate_comms_rejects_bad_overhead_efficiency_and_defaults_to_one() {
        for bad in [0.0, -0.5, 1.5] {
            let mut spec = simulate_example_spec();
            spec["overhead_efficiency"] = json!(bad);
            let err = validate("simulate-comms", spec)
                .expect_err("out-of-range overhead efficiency must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/overhead_efficiency"));
            assert!(
                err.message.contains("overhead_efficiency"),
                "message must name overhead_efficiency, got: {}",
                err.message
            );
        }
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err = validate_overhead_efficiency(bad)
                .expect_err("non-finite overhead efficiency must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/overhead_efficiency"));
        }

        // Absent key: serde default 1.0, accepted.
        let mut spec = simulate_example_spec();
        let removed = spec
            .as_object_mut()
            .expect("spec should be an object")
            .remove("overhead_efficiency");
        assert!(
            removed.is_some(),
            "the canonical example must carry overhead_efficiency"
        );
        let dto: SimulateCommsDto =
            serde_json::from_value(spec.clone()).expect("spec without the key must deserialize");
        assert_eq!(
            dto.overhead_efficiency, 1.0,
            "absent overhead_efficiency must default to 1.0"
        );
        validate("simulate-comms", spec).expect("spec without the key must validate");
    }

    /// `deny_unknown_fields` holds on the new surface: a stray `relay`
    /// key (a plausible confusion with the C5 contacts surface) fails
    /// deserialization at `/spec`.
    #[test]
    fn simulate_comms_rejects_unknown_fields_and_wrong_types() {
        let mut spec = simulate_example_spec();
        spec["relay"] = json!({ "legs": [] });
        let err = validate("simulate-comms", spec)
            .expect_err("a stray relay key must fail deserialization");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(
            err.message.contains("relay"),
            "message must name the unknown field, got: {}",
            err.message
        );
    }

    /// Output shaping from a hand-built POWER-FREE response (5-sample
    /// telemetry, 1 window): row order is `pass` rows then `step` rows;
    /// pass rows carry the exact epochs and the `per_pass_volume`
    /// attribution; step rows carry the FIXED 10-key column set with
    /// `link_closed` as a JSON bool and the four C7 power keys ABSENT
    /// (serde skip — asserted on the serialized `Value`); the top-level
    /// json carries `ok`, counts, the five summary totals, a
    /// `transmit_gate_event_count` of 0 and an empty
    /// `transmit_gate_events` array ONLY (no duplicated row vectors).
    #[test]
    fn simulate_comms_row_shaping() {
        let telemetry = CommsTelemetry {
            times_s: vec![0.0, 1.0, 2.0, 3.0, 4.0],
            capacity_bits: 1024.0,
            direction: FlowDirection::Downlink,
            recorder_fill_bits: vec![0.0, 128.0, 256.0, 128.0, 0.0],
            generation_rate_bps: vec![128.0, 128.0, 0.0, 0.0, 0.0],
            downlink_rate_bps: vec![0.0, 0.0, 128.0, 128.0, 0.0],
            margin_db: vec![-2.0, 3.0, 5.0, 4.0, -1.0],
            link_closed: vec![false, false, true, true, false],
            cumulative_generated_bits: vec![0.0, 128.0, 256.0, 256.0, 256.0],
            cumulative_downlinked_bits: vec![0.0, 0.0, 0.0, 128.0, 256.0],
            cumulative_dropped_bits: vec![0.0; 5],
            battery_wh: Vec::new(),
            solar_input_w: Vec::new(),
            load_w: Vec::new(),
            transmit_gated: Vec::new(),
            transmit_gate_events: Vec::new(),
        };
        let windows = vec![synthetic_window(2.0, 4.0, Some(0.9))];
        let expected_volumes =
            per_pass_volume(&telemetry, &windows).expect("telemetry must validate");
        let response = CommsSimulationResponse {
            telemetry,
            windows,
            summary: CommsSimulationSummary {
                total_generated_bits: 256.0,
                total_downlinked_bits: 256.0,
                total_dropped_bits: 0.0,
                peak_fill_bits: 256.0,
                final_fill_bits: 0.0,
                pass_count: 1,
                sample_count: 5,
            },
        };
        let out = build_simulate_comms_output(&response, false).expect("output should build");

        // Top-level json: ok, counts, the C9 attitude flag, the five
        // summary totals, and the (always present) C7 gate-event summary
        // ONLY.
        assert_eq!(out.json["ok"], json!(true));
        assert_eq!(out.json["operation"], json!("simulate-comms"));
        assert_eq!(out.json["attitude_enabled"], json!(false));
        assert_eq!(out.json["pass_count"], json!(1));
        assert_eq!(out.json["sample_count"], json!(5));
        assert_eq!(out.json["total_generated_bits"], json!(256.0));
        assert_eq!(out.json["total_downlinked_bits"], json!(256.0));
        assert_eq!(out.json["total_dropped_bits"], json!(0.0));
        assert_eq!(out.json["peak_fill_bits"], json!(256.0));
        assert_eq!(out.json["final_fill_bits"], json!(0.0));
        // A power-free run carries a zero gate-event count and an empty
        // events array (the keys are ALWAYS present).
        assert_eq!(out.json["transmit_gate_event_count"], json!(0));
        assert_eq!(out.json["transmit_gate_events"], json!([]));
        let top = out.json.as_object().expect("json should be an object");
        assert_eq!(
            top.len(),
            12,
            "the top-level json must carry counts, the attitude flag, summary, \
             and the gate-event summary only, got keys: {:?}",
            top.keys().collect::<Vec<_>>()
        );
        assert!(
            !top.contains_key("rows"),
            "the top-level json must not duplicate the row vector"
        );

        // Row order: every pass row first (window order), then every step
        // row (time order).
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 6);
        let kinds: Vec<&str> = rows
            .iter()
            .map(|r| r["kind"].as_str().expect("kind should be a string"))
            .collect();
        assert_eq!(kinds, ["pass", "step", "step", "step", "step", "step"]);

        // The pass row: exact epochs, the C2 max-elevation enrichment, and
        // the per_pass_volume attribution (D(4) - D(2) = 256 exactly).
        assert_eq!(rows[0]["index"], json!(0));
        assert_eq!(rows[0]["start_epoch_et"], json!(2.0));
        assert_eq!(rows[0]["end_epoch_et"], json!(4.0));
        assert_eq!(rows[0]["duration_s"], json!(2.0));
        assert_eq!(rows[0]["max_elevation_rad"], json!(0.9));
        assert_eq!(rows[0]["downlinked_bits"], json!(256.0));
        assert_eq!(
            rows[0]["downlinked_bits"],
            json!(expected_volumes[0].downlinked_bits),
            "the pass row must carry exactly the per_pass_volume attribution"
        );
        // An absent maximum elevation omits the key entirely (the C2
        // contact-window precedent), asserted on a directly serialized row.
        let row = serde_json::to_value(SimulateCommsPassRowDto {
            kind: "pass".to_string(),
            index: 1,
            start_epoch_et: 5.0,
            end_epoch_et: 6.0,
            duration_s: 1.0,
            max_elevation_rad: None,
            downlinked_bits: 0.0,
        })
        .expect("pass row should serialize");
        assert!(
            row.get("max_elevation_rad").is_none(),
            "absent max elevation must omit the key"
        );

        // Step rows: the FIXED 10-key self-describing column set, with
        // link_closed a JSON bool, and the four C7 power keys ABSENT
        // (a power-free run omits the optional group entirely).
        const STEP_KEYS: [&str; 10] = [
            "kind",
            "t_et_s",
            "recorder_fill_bits",
            "generation_rate_bps",
            "downlink_rate_bps",
            "margin_db",
            "link_closed",
            "cumulative_generated_bits",
            "cumulative_downlinked_bits",
            "cumulative_dropped_bits",
        ];
        const POWER_KEYS: [&str; 4] = ["battery_wh", "solar_input_w", "load_w", "transmit_gated"];
        for row in &rows[1..] {
            let obj = row.as_object().expect("step row should be an object");
            assert_eq!(
                obj.len(),
                STEP_KEYS.len(),
                "step rows carry exactly the fixed column set, got keys: {:?}",
                obj.keys().collect::<Vec<_>>()
            );
            for key in STEP_KEYS {
                assert!(obj.contains_key(key), "step key '{key}' must be present");
            }
            for key in POWER_KEYS {
                assert!(
                    !obj.contains_key(key),
                    "power key '{key}' must be absent from power-free step rows"
                );
            }
            assert!(
                row["link_closed"].is_boolean(),
                "link_closed must serialize as a JSON bool"
            );
        }
        // Spot-check one closed and one open sample verbatim.
        assert_eq!(rows[3]["t_et_s"], json!(2.0));
        assert_eq!(rows[3]["recorder_fill_bits"], json!(256.0));
        assert_eq!(rows[3]["generation_rate_bps"], json!(0.0));
        assert_eq!(rows[3]["downlink_rate_bps"], json!(128.0));
        assert_eq!(rows[3]["margin_db"], json!(5.0));
        assert_eq!(rows[3]["link_closed"], json!(true));
        assert_eq!(rows[3]["cumulative_generated_bits"], json!(256.0));
        assert_eq!(rows[3]["cumulative_downlinked_bits"], json!(0.0));
        assert_eq!(rows[3]["cumulative_dropped_bits"], json!(0.0));
        assert_eq!(rows[1]["t_et_s"], json!(0.0));
        assert_eq!(rows[1]["margin_db"], json!(-2.0));
        assert_eq!(rows[1]["link_closed"], json!(false));
    }

    // ── simulate-comms power block (C7) ─────────────────────────────────────

    /// A well-formed C7 power block (sun-tracking pointing, naming the
    /// example's link transmitter `x-tx` in its transmit loads).
    fn power_block() -> Value {
        json!({
            "solar_array": {
                "area_m2": 4.0,
                "cell_efficiency": 0.3,
                "pointing": { "type": "sun_tracking" }
            },
            "battery": {
                "capacity_wh": 100.0,
                "depth_of_discharge_limit": 0.8,
                "charge_efficiency": 0.95,
                "discharge_efficiency": 0.9
            },
            "loads": {
                "base_load_w": 150.0,
                "transmit_loads": [
                    { "transmitter": "x-tx", "transmit_load_w": 80.0 }
                ]
            }
        })
    }

    /// MILESTONE KEY TEST (C7 transport): the canonical `simulate-comms`
    /// example is byte-locked to the C6 shape — it carries NO `power` key
    /// (absent means ungated) and still passes the full validate chain
    /// (also auto-covered by `roundtrip_examples.rs` on both feature
    /// builds).
    #[test]
    fn simulate_comms_example_locks_c6_shape_without_power() {
        let spec = simulate_example_spec();
        assert!(
            spec.as_object()
                .expect("spec should be an object")
                .get("power")
                .is_none(),
            "the canonical simulate-comms example must NOT carry a power key"
        );
        validate("simulate-comms", spec)
            .expect("the power-free canonical example spec should validate");
    }

    /// The example spec plus a well-formed power block passes validate
    /// under BOTH pointing variants (`sun_tracking` and
    /// `body_fixed_lvlh` with a unit normal).
    #[test]
    fn simulate_comms_accepts_well_formed_power_block() {
        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        validate("simulate-comms", spec).expect("a sun-tracking power block should validate");

        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        spec["power"]["solar_array"]["pointing"] = json!({
            "type": "body_fixed_lvlh",
            "normal_lvlh": [0.0, 0.0, 1.0]
        });
        validate("simulate-comms", spec).expect("a body-fixed-LVLH power block should validate");
    }

    /// Component-level power rejections anchor at the offending
    /// sub-block with the core message bubbled: cell efficiency above
    /// 1.0 and a non-unit LVLH normal at `/spec/power/solar_array`, a
    /// zero battery capacity at `/spec/power/battery`, a negative base
    /// load and duplicate transmit-load transmitter names at
    /// `/spec/power/loads`.
    #[test]
    fn simulate_comms_rejects_bad_power_blocks() {
        fn expect_power_rejection(spec: Value, path: &str, needles: &[&str]) {
            let err =
                validate("simulate-comms", spec).expect_err("bad power block must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some(path));
            for needle in needles {
                assert!(
                    err.message.contains(needle),
                    "message must contain '{needle}', got: {}",
                    err.message
                );
            }
        }

        // Cell efficiency above 1.0: the solar-array sub-path.
        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        spec["power"]["solar_array"]["cell_efficiency"] = json!(1.5);
        expect_power_rejection(
            spec,
            "/spec/power/solar_array",
            &["cell_efficiency", "<= 1"],
        );

        // Non-unit LVLH normal: the core unit-vector message, same
        // sub-path.
        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        spec["power"]["solar_array"]["pointing"] = json!({
            "type": "body_fixed_lvlh",
            "normal_lvlh": [0.0, 0.0, 2.0]
        });
        expect_power_rejection(
            spec,
            "/spec/power/solar_array",
            &["normal_lvlh", "unit vector"],
        );

        // Zero battery capacity: the battery sub-path.
        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        spec["power"]["battery"]["capacity_wh"] = json!(0.0);
        expect_power_rejection(spec, "/spec/power/battery", &["capacity_wh", "positive"]);

        // Negative base load: the loads sub-path.
        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        spec["power"]["loads"]["base_load_w"] = json!(-1.0);
        expect_power_rejection(spec, "/spec/power/loads", &["base_load_w", "non-negative"]);

        // Duplicate transmit-load transmitter names: the loads sub-path,
        // naming the duplicate.
        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        spec["power"]["loads"]["transmit_loads"] = json!([
            { "transmitter": "x-tx", "transmit_load_w": 80.0 },
            { "transmitter": "x-tx", "transmit_load_w": 45.0 }
        ]);
        expect_power_rejection(spec, "/spec/power/loads", &["duplicate", "x-tx"]);
    }

    /// The Context-free mirror of the core service's transmitter-key
    /// rule: a structurally valid power block whose transmit loads omit
    /// the link transmitter rejects at `/spec/power/loads` naming the
    /// transmitter.
    #[test]
    fn simulate_comms_rejects_power_block_missing_link_transmitter() {
        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        spec["power"]["loads"]["transmit_loads"] = json!([
            { "transmitter": "s-tx", "transmit_load_w": 30.0 }
        ]);
        let err = validate("simulate-comms", spec)
            .expect_err("a power block omitting the link transmitter must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/power/loads"));
        assert!(
            err.message.contains("x-tx"),
            "message must name the link transmitter, got: {}",
            err.message
        );

        // An empty transmit-load list omits the transmitter just the
        // same.
        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        spec["power"]["loads"]["transmit_loads"] = json!([]);
        let err = validate("simulate-comms", spec)
            .expect_err("an empty transmit-load list must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/power/loads"));
        assert!(
            err.message.contains("x-tx"),
            "message must name the link transmitter, got: {}",
            err.message
        );
    }

    /// `deny_unknown_fields` holds inside the power block: a stray key
    /// fails deserialization at `/spec` naming the unknown field.
    #[test]
    fn simulate_comms_rejects_unknown_field_inside_power() {
        let mut spec = simulate_example_spec();
        spec["power"] = power_block();
        spec["power"]["mppt_efficiency"] = json!(0.98);
        let err = validate("simulate-comms", spec)
            .expect_err("a stray key inside power must fail deserialization");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(
            err.message.contains("mppt_efficiency"),
            "message must name the unknown field, got: {}",
            err.message
        );
    }

    /// MILESTONE KEY TEST (C7 transport): output shaping from a
    /// hand-built POWERED response (5-sample telemetry with the full
    /// power group, 1 window, 1 gate event): every step row carries the
    /// four power keys with the exact channel values (14 keys total),
    /// the pass rows are unchanged (no power keys), and the top-level
    /// json carries `transmit_gate_event_count` plus the events array
    /// with the exact epochs.
    #[test]
    fn simulate_comms_row_shaping_with_power() {
        let battery_wh = [80.0, 76.0, 72.0, 70.0, 68.0];
        let solar_input_w = [0.0, 0.0, 120.0, 120.0, 120.0];
        let load_w = [150.0, 150.0, 230.0, 150.0, 150.0];
        let transmit_gated = [false, false, false, true, false];
        let telemetry = CommsTelemetry {
            times_s: vec![0.0, 1.0, 2.0, 3.0, 4.0],
            capacity_bits: 1024.0,
            direction: FlowDirection::Downlink,
            recorder_fill_bits: vec![0.0, 128.0, 256.0, 128.0, 128.0],
            generation_rate_bps: vec![128.0, 128.0, 0.0, 0.0, 0.0],
            downlink_rate_bps: vec![0.0, 0.0, 128.0, 0.0, 0.0],
            margin_db: vec![-2.0, 3.0, 5.0, 4.0, -1.0],
            link_closed: vec![false, false, true, true, false],
            cumulative_generated_bits: vec![0.0, 128.0, 256.0, 256.0, 256.0],
            cumulative_downlinked_bits: vec![0.0, 0.0, 0.0, 128.0, 128.0],
            cumulative_dropped_bits: vec![0.0; 5],
            battery_wh: battery_wh.to_vec(),
            solar_input_w: solar_input_w.to_vec(),
            load_w: load_w.to_vec(),
            transmit_gated: transmit_gated.to_vec(),
            transmit_gate_events: vec![TransmitGateEvent {
                start_et_s: 3.0,
                end_et_s: 4.0,
            }],
        };
        let windows = vec![synthetic_window(2.0, 4.0, Some(0.9))];
        let expected_volumes =
            per_pass_volume(&telemetry, &windows).expect("telemetry must validate");
        let response = CommsSimulationResponse {
            telemetry,
            windows,
            summary: CommsSimulationSummary {
                total_generated_bits: 256.0,
                total_downlinked_bits: 128.0,
                total_dropped_bits: 0.0,
                peak_fill_bits: 256.0,
                final_fill_bits: 128.0,
                pass_count: 1,
                sample_count: 5,
            },
        };
        let out = build_simulate_comms_output(&response, false).expect("output should build");

        // Top-level json: the gate-event summary joins the C6 keys.
        assert_eq!(out.json["transmit_gate_event_count"], json!(1));
        assert_eq!(
            out.json["transmit_gate_events"],
            json!([{ "start_et_s": 3.0, "end_et_s": 4.0 }])
        );
        let top = out.json.as_object().expect("json should be an object");
        assert_eq!(
            top.len(),
            12,
            "the top-level json must carry counts, the attitude flag, summary, \
             and the gate-event summary only, got keys: {:?}",
            top.keys().collect::<Vec<_>>()
        );

        // Row order: the pass row, then the step rows.
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 6);

        // The pass row is UNCHANGED by the power block: the C6 key set,
        // exact epochs, per_pass_volume attribution, and no power keys.
        let pass = rows[0].as_object().expect("pass row should be an object");
        assert_eq!(rows[0]["kind"], json!("pass"));
        assert_eq!(rows[0]["start_epoch_et"], json!(2.0));
        assert_eq!(rows[0]["end_epoch_et"], json!(4.0));
        assert_eq!(rows[0]["duration_s"], json!(2.0));
        assert_eq!(rows[0]["max_elevation_rad"], json!(0.9));
        assert_eq!(
            rows[0]["downlinked_bits"],
            json!(expected_volumes[0].downlinked_bits)
        );
        assert_eq!(
            pass.len(),
            7,
            "pass rows must keep the C6 key set, got keys: {:?}",
            pass.keys().collect::<Vec<_>>()
        );
        for key in ["battery_wh", "solar_input_w", "load_w", "transmit_gated"] {
            assert!(
                !pass.contains_key(key),
                "power key '{key}' must be absent from pass rows"
            );
        }

        // Step rows: the fixed 10-key set PLUS the four power columns,
        // present together, carrying the exact channel values.
        for (i, row) in rows[1..].iter().enumerate() {
            let obj = row.as_object().expect("step row should be an object");
            assert_eq!(
                obj.len(),
                14,
                "powered step rows carry the fixed set plus the power group, \
                 got keys: {:?}",
                obj.keys().collect::<Vec<_>>()
            );
            assert_eq!(row["battery_wh"], json!(battery_wh[i]), "battery_wh[{i}]");
            assert_eq!(
                row["solar_input_w"],
                json!(solar_input_w[i]),
                "solar_input_w[{i}]"
            );
            assert_eq!(row["load_w"], json!(load_w[i]), "load_w[{i}]");
            assert_eq!(
                row["transmit_gated"],
                json!(transmit_gated[i]),
                "transmit_gated[{i}]"
            );
            assert!(
                row["transmit_gated"].is_boolean(),
                "transmit_gated must serialize as a JSON bool"
            );
        }
        // Spot-check the gated sample verbatim: the gate blocked the
        // drain inside the window.
        assert_eq!(rows[4]["t_et_s"], json!(3.0));
        assert_eq!(rows[4]["link_closed"], json!(true));
        assert_eq!(rows[4]["downlink_rate_bps"], json!(0.0));
        assert_eq!(rows[4]["transmit_gated"], json!(true));
    }

    /// The `require_full_backend` idiom holds on the run path: dispatching
    /// `simulate-comms` on the analytic backend fails with
    /// `ErrorKind::Config` at `/spec` mentioning `--cspice`, before any
    /// deserialization or lowering.
    #[test]
    fn simulate_comms_run_requires_full_backend() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let err = run(
            "simulate-comms",
            simulate_example_spec(),
            ctx,
            Backend::AnalyticOnly,
        )
        .expect_err("the analytic backend must be rejected");
        assert_eq!(err.kind, ErrorKind::Config);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(
            err.message.contains("--cspice"),
            "message must mention --cspice, got: {}",
            err.message
        );
        assert!(
            err.message.contains("simulate-comms"),
            "message must name the operation, got: {}",
            err.message
        );
    }

    // ── comms-schedule (C8) ──────────────────────────────────────────────────

    use native_core::comms::{
        ContactOpportunity, RejectionReason, SpacecraftVolume, StationUtilization,
    };

    fn schedule_example_spec() -> Value {
        comms_schedule_example()["spec"].clone()
    }

    /// MILESTONE KEY TEST (C8 transport): the canonical `comms-schedule`
    /// example — two spacecraft with distinct priorities and initial
    /// states contending for one capacity-limited terminal, with the
    /// trimming floor set — passes the full Context-free validate chain
    /// (also auto-covered by `roundtrip_examples.rs` on both feature
    /// builds).
    #[test]
    fn comms_schedule_example_validates() {
        validate("comms-schedule", schedule_example_spec())
            .expect("canonical comms-schedule example spec should validate");
    }

    /// MILESTONE KEY TEST (C8 transport): the canonical `simulate-comms`
    /// example is byte-locked to the pre-C8 shape — it carries NO
    /// `schedule` key (absent means ungated by schedule, the exact C6/C7
    /// behavior) and still passes the full validate chain (the C7
    /// no-power-key precedent).
    #[test]
    fn simulate_comms_example_locks_no_schedule_key() {
        let spec = simulate_example_spec();
        assert!(
            spec.as_object()
                .expect("spec should be an object")
                .get("schedule")
                .is_none(),
            "the canonical simulate-comms example must NOT carry a schedule key"
        );
        validate("simulate-comms", spec)
            .expect("the schedule-free canonical example spec should validate");
    }

    /// Spacecraft-list rejections: empty list, duplicate ids, NaN
    /// priority (unreachable from JSON, so checked through the helper),
    /// and a stray key inside an entry (`deny_unknown_fields`).
    #[test]
    fn comms_schedule_rejects_bad_spacecraft_entries() {
        // Empty spacecraft list.
        let mut spec = schedule_example_spec();
        spec["spacecraft"] = json!([]);
        let err =
            validate("comms-schedule", spec).expect_err("empty spacecraft list must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft"));

        // Duplicate spacecraft ids anchor at the second occurrence.
        let mut spec = schedule_example_spec();
        spec["spacecraft"][1]["id"] = json!("sat-a");
        let err =
            validate("comms-schedule", spec).expect_err("duplicate spacecraft id must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/1/id"));
        assert!(
            err.message.contains("duplicate") && err.message.contains("sat-a"),
            "message must name the duplicate id, got: {}",
            err.message
        );

        // Empty id.
        let mut spec = schedule_example_spec();
        spec["spacecraft"][0]["id"] = json!("  ");
        let err =
            validate("comms-schedule", spec).expect_err("blank spacecraft id must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/0/id"));

        // NaN priority is unreachable from JSON (json! rejects NaN), so
        // the list checker is exercised directly on hand-built entries.
        let sat_a: ScheduleSpacecraftDto =
            serde_json::from_value(schedule_example_spec()["spacecraft"][0].clone())
                .expect("example entry should deserialize");
        let mut sat_b: ScheduleSpacecraftDto =
            serde_json::from_value(schedule_example_spec()["spacecraft"][1].clone())
                .expect("example entry should deserialize");
        sat_b.priority = f64::NAN;
        let err = validate_schedule_spacecraft_entries(&[sat_a, sat_b])
            .expect_err("NaN priority must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/1/priority"));
        assert!(
            err.message.contains("priority"),
            "message must name the field, got: {}",
            err.message
        );

        // `deny_unknown_fields` holds inside a spacecraft entry.
        let mut spec = schedule_example_spec();
        spec["spacecraft"][0]["thruster"] = json!("main");
        let err = validate("comms-schedule", spec)
            .expect_err("a stray key inside a spacecraft entry must fail deserialization");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(
            err.message.contains("thruster"),
            "message must name the unknown field, got: {}",
            err.message
        );
    }

    /// Terminal rejections: empty list, duplicate station ids, and bad
    /// C8 capacity fields (`antenna_count` 0, negative `setup_s`) with
    /// the core message bubbled at the terminal's index.
    #[test]
    fn comms_schedule_rejects_bad_terminals() {
        // Empty terminal list.
        let mut spec = schedule_example_spec();
        spec["ground_terminals"] = json!([]);
        let err =
            validate("comms-schedule", spec).expect_err("empty terminal list must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));

        // Duplicate station ids.
        let mut spec = schedule_example_spec();
        let terminal = spec["ground_terminals"][0].clone();
        spec["ground_terminals"] = json!([terminal.clone(), terminal]);
        let err =
            validate("comms-schedule", spec).expect_err("duplicate station ids must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));
        assert!(
            err.message.contains("dss-14"),
            "message must name the duplicate station id, got: {}",
            err.message
        );

        // `antenna_count` 0: the core capacity validation bubbles at the
        // terminal's index.
        let mut spec = schedule_example_spec();
        spec["ground_terminals"][0]["antenna_count"] = json!(0);
        let err = validate("comms-schedule", spec).expect_err("antenna_count 0 must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/0"));
        assert!(
            err.message.contains("antenna_count"),
            "the core message must name antenna_count, got: {}",
            err.message
        );

        // A huge `antenna_count` (raw usize from JSON): the core
        // MAX_ANTENNA_COUNT resource cap rejects it structurally at the
        // terminal's index — never a multi-terabyte scheduler occupancy
        // allocation (or an all-antenna scan hang) at run time.
        let mut spec = schedule_example_spec();
        spec["ground_terminals"][0]["antenna_count"] = json!(100_000_000_000_000_u64);
        let err =
            validate("comms-schedule", spec).expect_err("a huge antenna_count must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/0"));
        assert!(
            err.message.contains("antenna_count") && err.message.contains("at most"),
            "the core message must name antenna_count and the cap, got: {}",
            err.message
        );

        // Negative `setup_s`: same bubbling.
        let mut spec = schedule_example_spec();
        spec["ground_terminals"][0]["setup_s"] = json!(-5.0);
        let err = validate("comms-schedule", spec).expect_err("negative setup_s must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/0"));
        assert!(
            err.message.contains("setup_s"),
            "the core message must name setup_s, got: {}",
            err.message
        );
    }

    /// The optional trimming floor must be finite and strictly positive:
    /// 0.0 and negative values reject through the spec surface; NaN is
    /// unreachable from JSON and is checked through the helper.
    #[test]
    fn comms_schedule_rejects_bad_trim_floor() {
        for bad in [0.0, -120.0] {
            let mut spec = schedule_example_spec();
            spec["trim_min_contact_s"] = json!(bad);
            let err = validate("comms-schedule", spec)
                .expect_err("non-positive trim floor must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/trim_min_contact_s"));
            assert!(
                err.message.contains("trim_min_contact_s"),
                "message must name the field, got: {}",
                err.message
            );
        }
        let err = validate_trim_floor(Some(f64::NAN)).expect_err("NaN trim floor must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/trim_min_contact_s"));

        // `None` disables trimming and passes (the example carries the
        // floor; dropping it must still validate).
        let mut spec = schedule_example_spec();
        spec.as_object_mut()
            .expect("spec should be an object")
            .remove("trim_min_contact_s");
        validate("comms-schedule", spec).expect("a floor-free spec should validate");
    }

    /// The structural contact-batch cap mirror: spacecraft count times
    /// terminal count above `MAX_CONTACT_BATCH_SIZE` rejects in the
    /// shared Context-free chain (so `validate` catches at spec time
    /// what `run` would otherwise only hit AFTER propagating the whole
    /// constellation), with an anchored path and a message naming both
    /// counts and the limit; the product AT the limit still validates.
    #[test]
    fn comms_schedule_rejects_oversized_batch_structurally() {
        // Build n spacecraft / m terminals by cloning the canonical
        // entries with unique ids.
        let expand = |spec: &mut Value, n_spacecraft: usize, n_terminals: usize| {
            let sc_template = spec["spacecraft"][0].clone();
            let spacecraft: Vec<Value> = (0..n_spacecraft)
                .map(|i| {
                    let mut sc = sc_template.clone();
                    sc["id"] = json!(format!("sat-{i}"));
                    sc
                })
                .collect();
            spec["spacecraft"] = Value::Array(spacecraft);
            let terminal_template = spec["ground_terminals"][0].clone();
            let terminals: Vec<Value> = (0..n_terminals)
                .map(|i| {
                    let mut terminal = terminal_template.clone();
                    terminal["station"]["id"] = json!(format!("gs-{i}"));
                    terminal
                })
                .collect();
            spec["ground_terminals"] = Value::Array(terminals);
        };

        // 40 x 26 = 1040 > 1000: rejected structurally.
        let mut spec = schedule_example_spec();
        expand(&mut spec, 40, 26);
        let err = validate("comms-schedule", spec)
            .expect_err("an oversized spacecraft-terminal product must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft"));
        assert!(
            err.message.contains("40")
                && err.message.contains("26")
                && err.message.contains("1040")
                && err.message.contains("exceeds the supported limit")
                && err.message.contains("1000"),
            "message must name both counts, the product, and the limit, got: {}",
            err.message
        );

        // 40 x 25 = 1000 = the limit exactly: still valid (the cap is
        // exclusive above, mirroring the core batch guard).
        let mut spec = schedule_example_spec();
        expand(&mut spec, 40, 25);
        validate("comms-schedule", spec).expect("a product at the limit should validate");
    }

    /// Per-spacecraft link-end resolution: the shared link's transmitter
    /// resolves for sat-a but NOT for sat-b, so the error is re-anchored
    /// at sat-b's comms block (the path names the spacecraft index) and
    /// the message names the spacecraft id and the element.
    #[test]
    fn comms_schedule_rejects_unresolved_link_end_per_spacecraft() {
        let mut spec = schedule_example_spec();
        spec["spacecraft"][1]["comms"]["transmitters"][0]["name"] = json!("s-tx");
        let err = validate("comms-schedule", spec)
            .expect_err("a transmitter unresolved on one spacecraft must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/1/comms"));
        assert!(
            err.message.contains("sat-b") && err.message.contains("x-tx"),
            "message must name the spacecraft and the element, got: {}",
            err.message
        );

        // The ground end keeps its per-terminal path (the shared
        // validate_contact_link_ends behavior).
        let mut spec = schedule_example_spec();
        spec["link"]["receiver"] = json!("ka-down");
        let err = validate("comms-schedule", spec)
            .expect_err("a receiver unresolved on the terminal must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/0"));
        assert!(
            err.message.contains("ka-down") && err.message.contains("dss-14"),
            "message must name the element and the station, got: {}",
            err.message
        );
    }

    /// MILESTONE KEY TEST (C8 transport): output shaping from a
    /// hand-built schedule (2 placed contacts, 1 opportunity rejected
    /// below the trimming floor) and hand-built metrics — every row
    /// key/value exactly, contacts before rejected, and the top-level
    /// json carries counts/metrics/summary arrays with NO duplicated row
    /// vectors.
    #[test]
    fn schedule_row_shaping_exact() {
        let schedule = Schedule {
            contacts: vec![
                ScheduledContact {
                    spacecraft_id: "sat-a".to_string(),
                    station_id: "dss-14".to_string(),
                    antenna_index: 0,
                    start_et_s: 1000.0,
                    end_et_s: 1600.0,
                    busy_start_et_s: 880.0,
                    busy_end_et_s: 1660.0,
                    trimmed: false,
                    mean_rate_bps: 1.0e6,
                    peak_rate_bps: 1.5e6,
                    priority: 2.0,
                    scheduled_volume_bits: 6.0e8,
                },
                ScheduledContact {
                    spacecraft_id: "sat-b".to_string(),
                    station_id: "dss-14".to_string(),
                    antenna_index: 0,
                    start_et_s: 1780.0,
                    end_et_s: 2080.0,
                    busy_start_et_s: 1660.0,
                    busy_end_et_s: 2140.0,
                    trimmed: true,
                    mean_rate_bps: 8.0e5,
                    peak_rate_bps: 1.2e6,
                    priority: 1.0,
                    scheduled_volume_bits: 2.4e8,
                },
            ],
            rejected: vec![RejectedOpportunity {
                opportunity: ContactOpportunity {
                    spacecraft_id: "sat-b".to_string(),
                    station_id: "dss-14".to_string(),
                    start_et_s: 1500.0,
                    end_et_s: 1650.0,
                    mean_rate_bps: 5.0e5,
                    peak_rate_bps: 9.0e5,
                    priority: 1.0,
                },
                reason: RejectionReason::TrimBelowFloor,
            }],
        };
        let metrics = ScheduleMetrics {
            scheduled_count: 2,
            rejected_count: 1,
            satisfied_fraction: 2.0 / 3.0,
            conflict_count: 1,
            station_utilization: vec![StationUtilization {
                station_id: "dss-14".to_string(),
                scheduled_contacts: 2,
                busy_s: 1260.0,
                utilization: 0.35,
            }],
            spacecraft_volume: vec![
                SpacecraftVolume {
                    spacecraft_id: "sat-a".to_string(),
                    scheduled_contacts: 1,
                    scheduled_volume_bits: 6.0e8,
                },
                SpacecraftVolume {
                    spacecraft_id: "sat-b".to_string(),
                    scheduled_contacts: 1,
                    scheduled_volume_bits: 2.4e8,
                },
            ],
        };
        let out = build_comms_schedule_output(2, 1, &schedule, &metrics, (0.0, 3600.0))
            .expect("output should build");

        // Row order and exact shape: contacts (schedule order) before
        // rejected opportunities (schedule order); whole-object equality
        // pins every key and value.
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 3);
        assert_eq!(
            rows[0],
            json!({
                "kind": "scheduled_contact",
                "spacecraft_id": "sat-a",
                "station_id": "dss-14",
                "antenna_index": 0,
                "start_et_s": 1000.0,
                "end_et_s": 1600.0,
                "duration_s": 600.0,
                "busy_start_et_s": 880.0,
                "busy_end_et_s": 1660.0,
                "trimmed": false,
                "priority": 2.0,
                "mean_rate_bps": 1.0e6,
                "peak_rate_bps": 1.5e6,
                "scheduled_volume_bits": 6.0e8
            })
        );
        assert_eq!(
            rows[1],
            json!({
                "kind": "scheduled_contact",
                "spacecraft_id": "sat-b",
                "station_id": "dss-14",
                "antenna_index": 0,
                "start_et_s": 1780.0,
                "end_et_s": 2080.0,
                "duration_s": 300.0,
                "busy_start_et_s": 1660.0,
                "busy_end_et_s": 2140.0,
                "trimmed": true,
                "priority": 1.0,
                "mean_rate_bps": 8.0e5,
                "peak_rate_bps": 1.2e6,
                "scheduled_volume_bits": 2.4e8
            })
        );
        assert_eq!(
            rows[2],
            json!({
                "kind": "rejected_opportunity",
                "spacecraft_id": "sat-b",
                "station_id": "dss-14",
                "start_et_s": 1500.0,
                "end_et_s": 1650.0,
                "duration_s": 150.0,
                "priority": 1.0,
                "mean_rate_bps": 5.0e5,
                "peak_rate_bps": 9.0e5,
                "reason": "trim_below_floor"
            })
        );

        // Top-level json: counts, metrics, horizon, and summary arrays —
        // no duplicated row vectors (13 keys exactly).
        assert_eq!(out.json["ok"], json!(true));
        assert_eq!(out.json["operation"], json!("comms-schedule"));
        assert_eq!(out.json["spacecraft_count"], json!(2));
        assert_eq!(out.json["station_count"], json!(1));
        assert_eq!(out.json["opportunity_count"], json!(3));
        assert_eq!(out.json["scheduled_count"], json!(2));
        assert_eq!(out.json["rejected_count"], json!(1));
        assert_eq!(out.json["conflict_count"], json!(1));
        assert_eq!(out.json["satisfied_fraction"], json!(2.0 / 3.0));
        assert_eq!(out.json["total_scheduled_volume_bits"], json!(8.4e8));
        assert_eq!(out.json["time_span_et_s"], json!([0.0, 3600.0]));
        assert_eq!(
            out.json["station_utilization"],
            json!([{
                "station_id": "dss-14",
                "scheduled_contacts": 2,
                "busy_s": 1260.0,
                "utilization": 0.35
            }])
        );
        assert_eq!(
            out.json["spacecraft_volume"],
            json!([
                {
                    "spacecraft_id": "sat-a",
                    "scheduled_contacts": 1,
                    "scheduled_volume_bits": 6.0e8
                },
                {
                    "spacecraft_id": "sat-b",
                    "scheduled_contacts": 1,
                    "scheduled_volume_bits": 2.4e8
                }
            ])
        );
        let top = out.json.as_object().expect("json should be an object");
        assert_eq!(
            top.len(),
            13,
            "the top-level json must not duplicate the row vectors, got keys: {:?}",
            top.keys().collect::<Vec<_>>()
        );
    }

    /// The C8 capacity fields round-trip through the lowering: explicit
    /// values echo through the core getters, and the serde defaults
    /// lower to `1` / `0.0` / `0.0` — so the pre-C8 canonical examples
    /// (whose terminals carry no capacity keys) lower unchanged
    /// (regression).
    #[test]
    fn capacity_lowering_roundtrip() {
        let mut terminal = schedule_example_spec()["ground_terminals"][0].clone();
        terminal["antenna_count"] = json!(3);
        terminal["setup_s"] = json!(120.0);
        terminal["teardown_s"] = json!(60.0);
        let dto: GroundTerminalDto =
            serde_json::from_value(terminal).expect("terminal DTO should deserialize");
        let spec = ground_terminal_into_core(dto, "/spec/ground_terminals/0")
            .expect("terminal should lower");
        assert_eq!(spec.antenna_count(), 3);
        assert_eq!(spec.setup_s(), 120.0);
        assert_eq!(spec.teardown_s(), 60.0);

        // Defaults: the comms-link-budget and comms-contacts canonical
        // terminals carry no capacity keys and lower to the documented
        // pre-C8 values.
        for (terminal_value, path) in [
            (
                example_spec()["ground_terminal"].clone(),
                "/spec/ground_terminal",
            ),
            (
                contacts_example_spec()["ground_terminals"][0].clone(),
                "/spec/ground_terminals/0",
            ),
        ] {
            let dto: GroundTerminalDto = serde_json::from_value(terminal_value)
                .expect("pre-C8 terminal DTO should deserialize");
            let spec = ground_terminal_into_core(dto, path).expect("terminal should lower");
            assert_eq!(spec.antenna_count(), 1);
            assert_eq!(spec.setup_s(), 0.0);
            assert_eq!(spec.teardown_s(), 0.0);
        }
    }

    /// The `simulate-comms` C8 schedule block: a well-formed pair list
    /// passes the Context-free validate; inverted/degenerate pairs
    /// reject structurally at the offending index before any `Context`
    /// is needed; NaN pairs (unreachable from JSON) reject through the
    /// helper.
    #[test]
    fn simulate_comms_schedule_lowering() {
        let mut spec = simulate_example_spec();
        spec["schedule"] = json!([[0.0, 900.0], [1800.0, 2700.0]]);
        validate("simulate-comms", spec).expect("a well-formed schedule block should validate");

        // Inverted and degenerate pairs anchor at index 0.
        for bad in [json!([[200.0, 100.0]]), json!([[100.0, 100.0]])] {
            let mut spec = simulate_example_spec();
            spec["schedule"] = bad;
            let err =
                validate("simulate-comms", spec).expect_err("a bad schedule pair must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/schedule/0"));
        }

        // A later bad pair anchors at its own index.
        let mut spec = simulate_example_spec();
        spec["schedule"] = json!([[0.0, 900.0], [3000.0, 2700.0]]);
        let err =
            validate("simulate-comms", spec).expect_err("an inverted second pair must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/schedule/1"));

        // NaN pairs are unreachable from JSON; the helper rejects them.
        let err = validate_schedule_intervals(Some(&[[f64::NAN, 1.0]]))
            .expect_err("a NaN schedule pair must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/schedule/0"));
    }

    /// The `require_full_backend` idiom holds on the `comms-schedule`
    /// run path: the analytic backend is rejected with
    /// `ErrorKind::Config` at `/spec` before any deserialization or
    /// lowering.
    #[test]
    fn comms_schedule_run_requires_full_backend() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let err = run(
            "comms-schedule",
            schedule_example_spec(),
            ctx,
            Backend::AnalyticOnly,
        )
        .expect_err("the analytic backend must be rejected");
        assert_eq!(err.kind, ErrorKind::Config);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(
            err.message.contains("comms-schedule"),
            "message must name the operation, got: {}",
            err.message
        );
    }

    // ── attitude coupling (C9) ───────────────────────────────────────────────

    /// A well-formed minimal attitude block (two identity-quaternion
    /// samples, absolute times).
    fn attitude_block() -> Value {
        json!({
            "times_s": [0.0, 5400.0],
            "q_true_bi": [[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
            "epoch_et_s": 0.0
        })
    }

    /// An identity attitude quaternion for hand-built lowering cases.
    const Q_ID: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

    /// C9 rejection surface: serde rejects unknown fields inside the
    /// attitude block (`deny_unknown_fields`); the lowering — core as the
    /// SINGLE validation source — rejects a channel length mismatch,
    /// non-increasing times, a non-unit quaternion (norm 1.01), and a
    /// non-finite epoch, every error anchored at `/spec/attitude` with a
    /// message naming the offending field; relay mode plus attitude
    /// rejects at `/spec/attitude` with the frozen message on BOTH the
    /// validate and run paths, BEFORE dispatching to the relay path.
    #[test]
    fn attitude_dto_rejections() {
        // serde: an unknown field inside the attitude block fails the
        // deserialization of the whole spec (Parse at /spec, naming it).
        let mut spec = contacts_example_spec();
        spec["attitude"]["bogus"] = json!(1.0);
        let err = validate("comms-contacts", spec)
            .expect_err("an unknown attitude field must be rejected");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(
            err.message.contains("bogus"),
            "message must name the unknown field, got: {}",
            err.message
        );
        // The same rejection on the bare DTO (dto-level serde check).
        let mut block = attitude_block();
        block["bogus"] = json!(1.0);
        let err = serde_json::from_value::<AttitudeTelemetryDto>(block)
            .expect_err("deny_unknown_fields must hold on the attitude DTO");
        assert!(
            err.to_string().contains("bogus"),
            "serde message must name the unknown field, got: {err}"
        );

        // Lowering rejections: each error carries /spec/attitude and a
        // message naming the offending field (the core messages).
        let cases: Vec<(AttitudeTelemetryDto, &str)> = vec![
            // Channel length mismatch (2 times vs 1 quaternion).
            (
                AttitudeTelemetryDto {
                    times_s: vec![0.0, 1.0],
                    q_true_bi: vec![Q_ID],
                    epoch_et_s: 0.0,
                },
                "q_bi",
            ),
            // Non-increasing times.
            (
                AttitudeTelemetryDto {
                    times_s: vec![0.0, 0.0],
                    q_true_bi: vec![Q_ID; 2],
                    epoch_et_s: 0.0,
                },
                "times_s",
            ),
            // Non-unit quaternion (norm 1.01, well past the 1e-9
            // tolerance).
            (
                AttitudeTelemetryDto {
                    times_s: vec![0.0, 1.0],
                    q_true_bi: vec![Q_ID, [1.01, 0.0, 0.0, 0.0]],
                    epoch_et_s: 0.0,
                },
                "q_bi[1]",
            ),
            // Non-finite epoch (unreachable from JSON; the helper still
            // guards it).
            (
                AttitudeTelemetryDto {
                    times_s: vec![0.0, 1.0],
                    q_true_bi: vec![Q_ID; 2],
                    epoch_et_s: f64::NAN,
                },
                "epoch_et_s",
            ),
        ];
        for (dto, needle) in cases {
            let err = attitude_into_core(dto, "/spec/attitude")
                .expect_err("the bad attitude block must be rejected by the core lowering");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/attitude"));
            assert!(
                err.message.contains(needle),
                "message must name '{needle}', got: {}",
                err.message
            );
        }
        // The non-unit case names the offending norm value too.
        let err = attitude_into_core(
            AttitudeTelemetryDto {
                times_s: vec![0.0, 1.0],
                q_true_bi: vec![Q_ID, [1.01, 0.0, 0.0, 0.0]],
                epoch_et_s: 0.0,
            },
            "/spec/attitude",
        )
        .expect_err("a non-unit quaternion must be rejected");
        assert!(
            err.message.contains("1.01") && err.message.contains("unit quaternion"),
            "message must name the value and the unit rule, got: {}",
            err.message
        );

        // Relay mode plus attitude: the frozen v1 rejection, at
        // /spec/attitude, on the validate path...
        let mut spec = relay_spec();
        spec["attitude"] = attitude_block();
        let err = validate("comms-contacts", spec.clone())
            .expect_err("relay mode plus attitude must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/attitude"));
        assert!(
            err.message
                .contains("relay mode does not support attitude in v1")
                && err.message.contains("ideal-pointing"),
            "message must carry the frozen relay rejection, got: {}",
            err.message
        );
        // ...and on the run path, BEFORE dispatching to the relay path
        // (NullSpice: nothing beyond the structural gate may run).
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let err = run("comms-contacts", spec, ctx, Backend::Full)
            .expect_err("relay mode plus attitude must be rejected on the run path");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/attitude"));
    }

    /// C9 row shaping: with attitude absent every sample row serializes
    /// `off_boresight_rad` / `pointing_loss_db` as EXPLICIT nulls (the C4
    /// fixed-column-set precedent) and the top json carries
    /// `attitude_enabled: false` with NO geometric summary keys and no
    /// geometric/lost rows; with populated samples the values round-trip
    /// exactly.
    #[test]
    fn contacts_rows_carry_pointing_columns() {
        let station_results = vec![station_data(
            "dss-14",
            ContactResult {
                windows: vec![synthetic_window(100.0, 220.0, Some(0.9))],
                series: vec![synthetic_sample(100.0, 3.5), synthetic_sample(160.0, 4.1)],
            },
        )];
        let out = build_comms_contacts_output(
            LinkDirection::Downlink,
            false,
            false,
            false,
            &station_results,
        )
        .expect("output should build");

        assert_eq!(out.json["attitude_enabled"], json!(false));
        let station = out.json["stations"][0]
            .as_object()
            .expect("station summary should be an object");
        for key in [
            "geometric_contact_count",
            "geometric_total_duration_s",
            "achieved_total_duration_s",
            "efficiency",
            "degraded_count",
            "lost_count",
        ] {
            assert!(
                !station.contains_key(key),
                "attitude-absent summaries must not carry '{key}'"
            );
        }

        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 3);
        assert!(
            rows.iter().all(|r| {
                let kind = r["kind"].as_str().expect("kind should be a string");
                kind != "geometric_contact" && kind != "lost_interval"
            }),
            "attitude-absent runs must emit no geometric/lost rows"
        );
        for row in &rows[1..] {
            let obj = row.as_object().expect("sample row should be an object");
            assert_eq!(row["kind"], json!("sample"));
            for key in ["off_boresight_rad", "pointing_loss_db"] {
                assert!(obj.contains_key(key), "key '{key}' must be present");
                assert!(
                    matches!(obj.get(key), Some(Value::Null)),
                    "'{key}' must be an explicit JSON null"
                );
            }
        }

        // Populated pointing columns round-trip the values exactly.
        let populated = ContactSamplePoint {
            off_boresight_rad: Some(0.0125),
            pointing_loss_db: Some(1.75),
            ..synthetic_sample(160.0, 2.5)
        };
        let row = serde_json::to_value(contact_sample_row("dss-14", &populated))
            .expect("row should serialize");
        assert_eq!(row["off_boresight_rad"], json!(0.0125));
        assert_eq!(row["pointing_loss_db"], json!(1.75));
    }

    /// C9 report shaping: hand-built geometric/achieved window lists flow
    /// through the report-enabled output builder — `geometric_contact`
    /// and `lost_interval` rows appear in the documented per-terminal
    /// order (contact, geometric_contact, lost_interval, sample) with
    /// exact epochs, and the per-station summary matches an in-test
    /// `achieved_vs_geometric` recompute EXACTLY on the f64 fields;
    /// row-count arithmetic stays consistent.
    #[test]
    fn attitude_report_block_shape() {
        // geometric: [100, 200]      [300, 400]
        // achieved:     [120, 200]              (second window fully lost)
        let geometric = vec![
            synthetic_window(100.0, 200.0, Some(0.9)),
            synthetic_window(300.0, 400.0, None),
        ];
        let achieved = vec![synthetic_window(120.0, 200.0, Some(0.8))];
        let report = achieved_vs_geometric(&geometric, &achieved, 1e-3);
        let station_results = vec![StationContactData {
            station_id: "dss-14".to_string(),
            result: ContactResult {
                windows: achieved.clone(),
                series: vec![ContactSamplePoint {
                    off_boresight_rad: Some(0.02),
                    pointing_loss_db: Some(0.5),
                    ..synthetic_sample(150.0, 3.0)
                }],
            },
            attitude: Some(StationAttitudeReport {
                geometric_windows: geometric.clone(),
                report,
            }),
        }];
        let out = build_comms_contacts_output(
            LinkDirection::Downlink,
            false,
            false,
            true,
            &station_results,
        )
        .expect("output should build");

        assert_eq!(out.json["attitude_enabled"], json!(true));
        // Row-count arithmetic: 1 achieved contact + 2 geometric + 2 lost
        // intervals + 1 sample, in the documented per-terminal order.
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 6);
        let kinds: Vec<&str> = rows
            .iter()
            .map(|r| r["kind"].as_str().expect("kind should be a string"))
            .collect();
        assert_eq!(
            kinds,
            [
                "contact",
                "geometric_contact",
                "geometric_contact",
                "lost_interval",
                "lost_interval",
                "sample"
            ]
        );

        // The contact row carries the ACHIEVED window.
        assert_eq!(rows[0]["start_epoch_et_s"], json!(120.0));
        assert_eq!(rows[0]["end_epoch_et_s"], json!(200.0));
        // Geometric rows: the exact ContactRowDto field set with the
        // swapped kind, in window order, exact epochs.
        assert_eq!(rows[1]["station_id"], json!("dss-14"));
        assert_eq!(rows[1]["start_epoch_et_s"], json!(100.0));
        assert_eq!(rows[1]["end_epoch_et_s"], json!(200.0));
        assert_eq!(rows[1]["duration_s"], json!(100.0));
        assert_eq!(rows[1]["tca_epoch_et_s"], json!(150.0));
        assert_eq!(rows[1]["tca_range_km"], json!(1234.5));
        assert_eq!(rows[1]["max_elevation_rad"], json!(0.9));
        assert_eq!(rows[2]["start_epoch_et_s"], json!(300.0));
        assert_eq!(rows[2]["end_epoch_et_s"], json!(400.0));
        // Lost intervals: the exact set difference, in time order.
        assert_eq!(rows[3]["station_id"], json!("dss-14"));
        assert_eq!(rows[3]["start_epoch_et_s"], json!(100.0));
        assert_eq!(rows[3]["end_epoch_et_s"], json!(120.0));
        assert_eq!(rows[3]["duration_s"], json!(20.0));
        assert_eq!(rows[4]["start_epoch_et_s"], json!(300.0));
        assert_eq!(rows[4]["end_epoch_et_s"], json!(400.0));
        assert_eq!(rows[4]["duration_s"], json!(100.0));
        // Sample rows stream last and carry the populated pointing
        // columns.
        assert_eq!(rows[5]["off_boresight_rad"], json!(0.02));
        assert_eq!(rows[5]["pointing_loss_db"], json!(0.5));

        // The per-station summary matches the in-test recompute EXACTLY
        // (f64 equality on the report fields).
        let expected = achieved_vs_geometric(&geometric, &achieved, 1e-3);
        assert_eq!(expected.geometric_total_s, 200.0);
        assert_eq!(expected.achieved_total_s, 80.0);
        assert_eq!(expected.efficiency, 0.4);
        let station = &out.json["stations"][0];
        assert_eq!(station["station_id"], json!("dss-14"));
        assert_eq!(station["contact_count"], json!(1));
        assert_eq!(station["geometric_contact_count"], json!(2));
        assert_eq!(
            station["geometric_total_duration_s"],
            json!(expected.geometric_total_s)
        );
        assert_eq!(
            station["achieved_total_duration_s"],
            json!(expected.achieved_total_s)
        );
        assert_eq!(station["efficiency"], json!(expected.efficiency));
        assert_eq!(station["degraded_count"], json!(1));
        assert_eq!(station["lost_count"], json!(1));
        // Top-level counts stay achieved-only.
        assert_eq!(out.json["contact_count"], json!(1));
        assert_eq!(out.json["sample_count"], json!(1));
        assert_eq!(out.json["station_count"], json!(1));
    }

    /// MILESTONE KEY TEST (C9 transport): the canonical `comms-contacts`
    /// example now carries the minimal inline attitude block and passes
    /// the full validate chain (also auto-covered by
    /// `roundtrip_examples.rs` on both feature builds, schema_version
    /// "1"); the `simulate-comms` example deliberately stays
    /// attitude-free (the field is optional — absent means ideal
    /// pointing).
    #[test]
    fn contacts_example_validates() {
        let spec = contacts_example_spec();
        // The attitude channel must cover the FULL default link span (the
        // 0..5400 s propagation grid): see
        // `comms_contacts_example_attitude_covers_default_time_span`.
        assert_eq!(spec["attitude"]["times_s"], json!([0.0, 5400.0]));
        assert_eq!(
            spec["attitude"]["q_true_bi"],
            json!([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]])
        );
        assert_eq!(spec["attitude"]["epoch_et_s"], json!(0.0));
        validate("comms-contacts", spec)
            .expect("canonical comms-contacts example with the attitude block should validate");

        assert!(
            simulate_example_spec().get("attitude").is_none(),
            "the simulate-comms example stays attitude-free"
        );
    }

    /// C9: the `simulate-comms` output builder carries `attitude_enabled`
    /// reflecting the input flag (no geometric double-run exists on this
    /// surface — the recorder march consumes achieved windows/rates by
    /// construction).
    #[test]
    fn simulate_attitude_flag() {
        fn minimal_response() -> CommsSimulationResponse {
            CommsSimulationResponse {
                telemetry: CommsTelemetry {
                    times_s: vec![0.0, 1.0],
                    capacity_bits: 1024.0,
                    direction: FlowDirection::Downlink,
                    recorder_fill_bits: vec![0.0, 128.0],
                    generation_rate_bps: vec![128.0, 128.0],
                    downlink_rate_bps: vec![0.0, 0.0],
                    margin_db: vec![-2.0, -1.0],
                    link_closed: vec![false, false],
                    cumulative_generated_bits: vec![0.0, 128.0],
                    cumulative_downlinked_bits: vec![0.0, 0.0],
                    cumulative_dropped_bits: vec![0.0, 0.0],
                    battery_wh: Vec::new(),
                    solar_input_w: Vec::new(),
                    load_w: Vec::new(),
                    transmit_gated: Vec::new(),
                    transmit_gate_events: Vec::new(),
                },
                windows: Vec::new(),
                summary: CommsSimulationSummary {
                    total_generated_bits: 128.0,
                    total_downlinked_bits: 0.0,
                    total_dropped_bits: 0.0,
                    peak_fill_bits: 128.0,
                    final_fill_bits: 128.0,
                    pass_count: 0,
                    sample_count: 2,
                },
            }
        }
        let out =
            build_simulate_comms_output(&minimal_response(), true).expect("output should build");
        assert_eq!(out.json["attitude_enabled"], json!(true));
        let out =
            build_simulate_comms_output(&minimal_response(), false).expect("output should build");
        assert_eq!(out.json["attitude_enabled"], json!(false));
    }

    // ── simulate-comms-network (N4) ──────────────────────────────────

    use native_core::comms::{
        TxRxOpportunity, TxRxRejectedOpportunity, TxRxRejectionReason, TxRxScheduledContact,
        network::{
            CommsNetworkSimulationSummary, DeliveryLatency, NetworkEdgeReport,
            NetworkNodePowerReport, NetworkScheduleReport, NodeDestinationSeries, NodeId,
        },
    };

    fn network_example_spec() -> Value {
        simulate_comms_network_example()["spec"].clone()
    }

    fn expect_network_rejection(spec: Value, path_needle: &str, needles: &[&str]) {
        let err = validate("simulate-comms-network", spec)
            .expect_err("spec should be rejected by validate");
        assert_eq!(err.kind, ErrorKind::Validation, "kind for {needles:?}");
        let path = err.path.clone().unwrap_or_default();
        assert!(
            path.contains(path_needle),
            "path '{path}' should contain '{path_needle}' (message: {})",
            err.message
        );
        for needle in needles {
            assert!(
                err.message.contains(needle),
                "message '{}' should contain '{needle}'",
                err.message
            );
        }
    }

    /// MILESTONE KEY TEST (N4 transport): the canonical
    /// `simulate-comms-network` example passes the full validate chain
    /// (also auto-covered by `roundtrip_examples.rs`) and exercises
    /// EVERY N4 surface feature — the half-duplex ISL pair, the C7
    /// power block on the relay, and the contention block.
    #[test]
    fn simulate_comms_network_example_validates() {
        let spec = network_example_spec();
        assert_eq!(spec["edges"][0]["duplex"]["type"], json!("half_duplex"));
        assert_eq!(spec["edges"][1]["duplex"]["type"], json!("half_duplex"));
        assert!(
            spec["nodes"][1]["power"].is_object(),
            "the example powers the relay sc-b"
        );
        assert!(
            spec["contention"]["receivers"].is_array(),
            "the example carries a contention block"
        );
        validate("simulate-comms-network", spec)
            .expect("canonical simulate-comms-network example should validate");
    }

    #[test]
    fn network_rejects_edge_mode_exclusivity() {
        // Both engine specs on one edge.
        let mut spec = network_example_spec();
        spec["edges"][2]["crosslink"] = spec["edges"][0]["crosslink"].clone();
        expect_network_rejection(
            spec,
            "/spec/edges/2",
            &["exactly one of ground or crosslink"],
        );

        // Neither engine spec.
        let mut spec = network_example_spec();
        spec["edges"][2]
            .as_object_mut()
            .expect("edge is an object")
            .remove("ground");
        expect_network_rejection(
            spec,
            "/spec/edges/2",
            &["exactly one of ground or crosslink"],
        );
    }

    #[test]
    fn network_rejects_unknown_endpoints_and_duplicate_node_ids() {
        let mut spec = network_example_spec();
        spec["edges"][2]["to"] = json!("nowhere");
        expect_network_rejection(
            spec,
            "/spec/edges/2/to",
            &["'nowhere'", "does not name a registered node"],
        );

        let mut spec = network_example_spec();
        spec["nodes"][1]["id"] = json!("sc-a");
        expect_network_rejection(spec, "/spec/nodes/1/id", &["duplicate node id", "sc-a"]);

        let mut spec = network_example_spec();
        spec["demands"][0]["origin"] = json!("ghost");
        expect_network_rejection(
            spec,
            "/spec/demands/0/origin",
            &["'ghost'", "does not name a registered node"],
        );

        let mut spec = network_example_spec();
        spec["demands"][0]["origin"] = json!("gs");
        expect_network_rejection(
            spec,
            "/spec/demands/0",
            &["origin and destination must differ"],
        );
    }

    #[test]
    fn network_rejects_bad_buffers() {
        // Duplicate per-destination buffer key.
        let mut spec = network_example_spec();
        spec["nodes"][0]["buffers"]
            .as_array_mut()
            .expect("buffers is an array")
            .push(json!({ "destination": "gs", "capacity_bits": 1024 }));
        expect_network_rejection(
            spec,
            "/spec/nodes/0/buffers/1",
            &["duplicate buffer destination", "gs"],
        );

        // The core BufferSpec rule: initial fill above a finite capacity.
        let mut spec = network_example_spec();
        spec["nodes"][0]["buffers"][0] =
            json!({ "destination": "gs", "capacity_bits": 10, "initial_fill_bits": 20 });
        expect_network_rejection(spec, "/spec/nodes/0/buffers/0", &["initial_fill_bits"]);
    }

    /// MILESTONE KEY TEST (N4 transport, the FROZEN reverse-pair rule
    /// through the PURE core home `validate_duplex_pairs` — the config
    /// layer no longer re-implements the pairing algorithm): a
    /// half-duplex edge without a reverse edge, with a non-half-duplex
    /// reverse, or with shares summing above 1.0 is rejected with the
    /// core message, anchored at the DECLARING edge's duplex block.
    #[test]
    fn network_rejects_half_duplex_pairing() {
        // Missing reverse edge: drop the sc-b -> sc-a ISL.
        let mut spec = network_example_spec();
        spec["edges"].as_array_mut().expect("edges").remove(1);
        expect_network_rejection(
            spec,
            "/spec/edges/0/duplex",
            &["has no reverse edge", "HalfDuplex"],
        );

        // Reverse edge exists but declares fdd (the error names the
        // DECLARING edge 0 first, so the pointer anchors there).
        let mut spec = network_example_spec();
        spec["edges"][1]["duplex"] = json!({ "type": "fdd" });
        expect_network_rejection(
            spec,
            "/spec/edges/0/duplex",
            &["declares Fdd", "must declare HalfDuplex"],
        );

        // Shares sum above 1.0.
        let mut spec = network_example_spec();
        spec["edges"][1]["duplex"] = json!({ "type": "half_duplex", "share": 0.5 });
        expect_network_rejection(spec, "/spec/edges/0/duplex", &["at most 1.0", "0.6 + 0.5"]);

        // Share outside [0, 1] (the core per-flag `Duplex::validate`).
        let mut spec = network_example_spec();
        spec["edges"][0]["duplex"] = json!({ "type": "half_duplex", "share": 1.5 });
        expect_network_rejection(spec, "/spec/edges/0/duplex", &["within [0.0, 1.0]", "1.5"]);
    }

    /// REGRESSION (review finding): a HALF-DUPLEX SELF-LOOP once passed
    /// validate — the old config-local duplex mirror matched the
    /// self-loop edge against ITSELF as its reverse, so a share <= 0.5
    /// summed under 1.0. The structural self-loop rule (the core
    /// topology mirror) now rejects it — and every other self-loop —
    /// before the duplex rules run.
    #[test]
    fn network_rejects_self_loops_including_half_duplex() {
        // Plain crosslink self-loop.
        let mut spec = network_example_spec();
        spec["edges"][0]["to"] = json!("sc-a");
        expect_network_rejection(
            spec,
            "/spec/edges/0",
            &["self-loops are not allowed", "sc-a"],
        );

        // The regression case proper: half-duplex with share <= 0.5.
        let mut spec = network_example_spec();
        spec["edges"][0]["to"] = json!("sc-a");
        spec["edges"][0]["duplex"] = json!({ "type": "half_duplex", "share": 0.4 });
        expect_network_rejection(spec, "/spec/edges/0", &["self-loops are not allowed"]);
    }

    /// The FROZEN core direction-vs-kind topology rule, mirrored at
    /// validate time: a ground downlink edge must run spacecraft ->
    /// ground station, and a crosslink edge spacecraft -> spacecraft
    /// (`validate` rejects everything `run` rejects at topology build).
    #[test]
    fn network_rejects_direction_kind_mismatches() {
        // Ground downlink edge pointed at a spacecraft node.
        let mut spec = network_example_spec();
        spec["edges"][2]["to"] = json!("sc-a");
        expect_network_rejection(
            spec,
            "/spec/edges/2",
            &["downlink = space to ground", "'sc-a'"],
        );

        // Crosslink edge into the ground station.
        let mut spec = network_example_spec();
        spec["edges"][1]["to"] = json!("gs");
        expect_network_rejection(
            spec,
            "/spec/edges/1",
            &["crosslink = space to space", "'gs'"],
        );
    }

    /// The FROZEN core `validate_demands` buffer rules, mirrored at
    /// validate time: the demand origin must register a buffer keyed by
    /// the destination, and the destination must register its own
    /// self-store (`run` rejects both at topology build).
    #[test]
    fn network_rejects_demand_buffer_rules() {
        // Origin without a buffer keyed by the destination.
        let mut spec = network_example_spec();
        spec["nodes"][0]["buffers"] = json!([]);
        expect_network_rejection(
            spec,
            "/spec/demands/0/origin",
            &["registers no buffer for destination", "'sc-a'", "'gs'"],
        );

        // Destination without its self-store.
        let mut spec = network_example_spec();
        spec["nodes"][2]["buffers"] = json!([]);
        expect_network_rejection(
            spec,
            "/spec/demands/0/destination",
            &["registers no self-store buffer", "'gs'"],
        );
    }

    /// Per-edge modem rejections anchor at the OWNING edge's modem
    /// block (`/spec/edges/<k>/ground/modem` /
    /// `/spec/edges/<k>/crosslink/modem`), never at the single-link
    /// operations' `/spec/modem` (which does not exist on the network
    /// surface).
    #[test]
    fn network_modem_errors_anchor_at_the_edge() {
        let bad_modem = json!({
            "symbol_rate_hz": 1.0e6,
            "modcods": ["no-such-modcod"],
            "acm": { "type": "fixed_mod_cod", "modcod": "no-such-modcod" }
        });

        // Ground edge (edge 2 in the canonical example).
        let mut spec = network_example_spec();
        spec["edges"][2]["ground"]["modem"] = bad_modem.clone();
        expect_network_rejection(spec, "/spec/edges/2/ground/modem", &["no-such-modcod"]);

        // Crosslink edge (edge 0).
        let mut spec = network_example_spec();
        spec["edges"][0]["crosslink"]["modem"] = bad_modem;
        expect_network_rejection(spec, "/spec/edges/0/crosslink/modem", &["no-such-modcod"]);
    }

    /// MILESTONE KEY TEST (N4 transport, the FROZEN power conventions):
    /// a power block on a ground node is rejected (ground Tx is
    /// UNGATED), and a powered node whose Tx-edge transmitter lacks a
    /// named transmit load is rejected naming the transmitter and edge.
    #[test]
    fn network_rejects_power_rules() {
        // Power on the ground station.
        let mut spec = network_example_spec();
        spec["nodes"][2]["power"] = spec["nodes"][1]["power"].clone();
        expect_network_rejection(
            spec,
            "/spec/nodes/2/power",
            &["not a spacecraft", "ground Tx is ungated"],
        );

        // Drop the isl-tx transmit load: sc-b's Tx edge 1 (the reverse
        // ISL) no longer resolves a load.
        let mut spec = network_example_spec();
        spec["nodes"][1]["power"]["loads"]["transmit_loads"] =
            json!([{ "transmitter": "x-tx", "transmit_load_w": 60.0 }]);
        expect_network_rejection(
            spec,
            "/spec/nodes/1/power/loads",
            &["'isl-tx'", "transmit gate needs its load"],
        );
    }

    #[test]
    fn network_rejects_contention_rules() {
        let mut spec = network_example_spec();
        spec["contention"]["receivers"][0]["node"] = json!("ghost");
        expect_network_rejection(
            spec,
            "/spec/contention/receivers/0/node",
            &["'ghost'", "does not name a registered node"],
        );

        let mut spec = network_example_spec();
        spec["contention"]["receivers"][1]["node"] = json!("gs");
        expect_network_rejection(
            spec,
            "/spec/contention/receivers/1/node",
            &["duplicate contention receiver node", "gs"],
        );

        let mut spec = network_example_spec();
        spec["contention"]["receivers"][0]["antenna_count"] = json!(0);
        expect_network_rejection(
            spec,
            "/spec/contention/receivers/0/antenna_count",
            &["antenna_count"],
        );

        let mut spec = network_example_spec();
        spec["contention"]["receivers"][0]["setup_s"] = json!(-1.0);
        expect_network_rejection(
            spec,
            "/spec/contention/receivers/0/setup_s",
            &["setup_s", "non-negative"],
        );

        let mut spec = network_example_spec();
        spec["contention"]["min_contact_s"] = json!(0.0);
        expect_network_rejection(
            spec,
            "/spec/contention/min_contact_s",
            &["min_contact_s", "strictly positive"],
        );
    }

    #[test]
    fn network_rejects_bad_numbers() {
        // Edge schedule interval with start >= end.
        let mut spec = network_example_spec();
        spec["edges"][2]["schedule"] = json!([[300.0, 300.0]]);
        expect_network_rejection(spec, "/spec/edges/2/schedule/0", &["start < end"]);

        // Non-finite edge priority (JSON has no NaN; use a string to
        // hit serde, and a big-but-finite check via the share instead).
        let mut spec = network_example_spec();
        spec["edges"][0]["priority"] = json!(f64::MAX);
        spec["edges"][1]["priority"] = json!(f64::MAX);
        validate("simulate-comms-network", spec)
            .expect("finite priorities validate (only non-finite rejects)");

        // Bad overhead efficiency.
        let mut spec = network_example_spec();
        spec["overhead_efficiency"] = json!(1.5);
        expect_network_rejection(spec, "/spec/overhead_efficiency", &["overhead_efficiency"]);

        // Bad sim step.
        let mut spec = network_example_spec();
        spec["sim_step_s"] = json!(-30.0);
        expect_network_rejection(spec, "/spec/sim_step_s", &["sim_step_s"]);

        // Empty time span.
        let mut spec = network_example_spec();
        spec["time_span_et_s"] = json!([5400.0, 5400.0]);
        expect_network_rejection(spec, "/spec/time_span_et_s", &["start < end"]);

        // Non-positive crosslink bit rate.
        let mut spec = network_example_spec();
        spec["edges"][0]["crosslink"]["bit_rate_bps"] = json!(0.0);
        expect_network_rejection(
            spec,
            "/spec/edges/0/crosslink/bit_rate_bps",
            &["bit_rate_bps", "strictly positive"],
        );

        // Unknown crosslink occluder body.
        let mut spec = network_example_spec();
        spec["edges"][0]["crosslink"]["occluders"] = json!(["not-a-body"]);
        expect_network_rejection(spec, "/spec/edges/0/crosslink/occluders", &["not-a-body"]);
    }

    #[test]
    fn network_rejects_unresolved_chain_names() {
        // Ground edge: receiver name unknown at the ground terminal.
        let mut spec = network_example_spec();
        spec["edges"][2]["ground"]["link"]["receiver"] = json!("no-such-rx");
        expect_network_rejection(
            spec,
            "/spec/edges/2/ground/link",
            &["'no-such-rx'", "does not resolve"],
        );

        // Crosslink edge: transmitter unknown in tx_comms.
        let mut spec = network_example_spec();
        spec["edges"][0]["crosslink"]["transmitter"] = json!("no-such-tx");
        expect_network_rejection(
            spec,
            "/spec/edges/0/crosslink/transmitter",
            &["'no-such-tx'", "does not resolve in tx_comms"],
        );

        // Crosslink edge: receiver unknown in rx_comms.
        let mut spec = network_example_spec();
        spec["edges"][1]["crosslink"]["receiver"] = json!("no-such-rx");
        expect_network_rejection(
            spec,
            "/spec/edges/1/crosslink/receiver",
            &["'no-such-rx'", "does not resolve in rx_comms"],
        );
    }

    #[test]
    fn network_rejects_unknown_fields_and_wrong_types() {
        // Unknown top-level key (deny_unknown_fields).
        let mut spec = network_example_spec();
        spec["not_a_field"] = json!(1);
        let err = validate("simulate-comms-network", spec).expect_err("unknown key rejected");
        assert_eq!(err.path.as_deref(), Some("/spec"));

        // Unknown duplex tag.
        let mut spec = network_example_spec();
        spec["edges"][0]["duplex"] = json!({ "type": "simplex" });
        let err = validate("simulate-comms-network", spec).expect_err("unknown duplex rejected");
        assert_eq!(err.path.as_deref(), Some("/spec"));

        // Unknown policy string.
        let mut spec = network_example_spec();
        spec["policy"] = json!("fastest");
        let err = validate("simulate-comms-network", spec).expect_err("unknown policy rejected");
        assert_eq!(err.path.as_deref(), Some("/spec"));
    }

    #[test]
    fn simulate_comms_network_run_requires_full_backend() {
        let spice = NullSpice;
        let registry = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &registry);
        let err = run(
            "simulate-comms-network",
            network_example_spec(),
            ctx,
            Backend::AnalyticOnly,
        )
        .expect_err("the analytic backend must be rejected");
        assert!(
            err.message.contains("simulate-comms-network")
                && err.message.contains("real SPICE backend"),
            "unexpected message: {}",
            err.message
        );
    }

    /// MILESTONE KEY TEST (N4 transport output shaping, exact): a
    /// synthetic domain response serializes with integer-bit totals as
    /// EXACT JSON integers, the `u128` latency accumulator as a decimal
    /// string, the duplex echo in the DTO JSON shape, the power and
    /// schedule report blocks, and the frozen top-level keys.
    #[test]
    fn network_output_shaping_exact() {
        let node = |name: &str| NodeId::new(name).expect("node id");
        let window = AccessWindow {
            start_epoch_et: 100.0,
            end_epoch_et: 160.0,
            duration_s: 60.0,
            tca_epoch_et: 130.0,
            tca_range_km: 1000.0,
            max_elevation_rad: None,
            observer_id: None,
            target_id: None,
        };
        let response = CommsNetworkSimulationResponse {
            times_s: vec![0.0, 60.0, 120.0],
            edges: vec![NetworkEdgeReport {
                from: node("sc-a"),
                to: node("gs"),
                direction: LinkDirection::Downlink,
                windows: vec![window],
                rate_bps: vec![0.0, 1.0e6, 1.0e6],
                closed: vec![false, true, true],
                transferred_bits_step: vec![0, 60_000_000, 0],
                pass_count: 1,
                duplex: Duplex::HalfDuplex {
                    downlink_share: 0.75,
                },
            }],
            buffer_series: vec![NodeDestinationSeries {
                node: node("sc-a"),
                destination: node("gs"),
                fill_bits: vec![1024, 512, 0],
            }],
            latency: vec![DeliveryLatency {
                destination: node("gs"),
                delivered_bits: 60_000_000,
                min_latency_steps: Some(1),
                max_latency_steps: Some(2),
                // Above u64::MAX: the string channel must stay exact.
                latency_bit_steps_sum: (u64::MAX as u128) + 3,
                mean_latency_s: Some(90.0),
            }],
            power: vec![NetworkNodePowerReport {
                node: node("sc-a"),
                battery_wh: vec![200.0, 199.5, 199.25],
                total_load_w: vec![80.0, 20.0, 20.0],
                transmit_suppressed: vec![false, true, false],
                min_battery_wh: 199.25,
                transmit_suppressed_steps: 1,
            }],
            schedule: Some(NetworkScheduleReport {
                contacts: vec![TxRxScheduledContact {
                    tx_id: "sc-a".to_string(),
                    rx_id: "gs".to_string(),
                    antenna_index: 0,
                    start_et_s: 100.0,
                    end_et_s: 160.0,
                    busy_start_et_s: 40.0,
                    busy_end_et_s: 220.0,
                    trimmed: false,
                    mean_rate_bps: 1.0e6,
                    peak_rate_bps: 1.0e6,
                    priority: 2.0,
                    scheduled_volume_bits: 6.0e7,
                    source_index: 0,
                }],
                rejected: vec![TxRxRejectedOpportunity {
                    opportunity: TxRxOpportunity {
                        tx_id: "sc-b".to_string(),
                        rx_id: "gs".to_string(),
                        start_et_s: 110.0,
                        end_et_s: 150.0,
                        mean_rate_bps: 5.0e5,
                        peak_rate_bps: 6.0e5,
                        priority: 1.0,
                        source_index: 1,
                    },
                    reason: TxRxRejectionReason::NoFreeAntenna,
                }],
                strategy_id: "greedy-txrx-v1".to_string(),
            }),
            summary: CommsNetworkSimulationSummary {
                dropped_bits_by_destination: vec![(node("gs"), 7)],
                generated_bits: 60_001_031,
                delivered_bits: 60_000_000,
                dropped_bits: 7,
                in_transit_end_bits: 1024,
                sample_count: 3,
            },
        };
        let out =
            build_simulate_comms_network_output(&response, "greedy").expect("output should build");
        assert!(out.rows.is_none(), "single-json output (no ndjson rows)");
        let json = out.json;

        assert_eq!(json["ok"], json!(true));
        assert_eq!(json["operation"], json!("simulate-comms-network"));
        assert_eq!(json["policy"], json!("greedy"));
        assert_eq!(json["sample_count"], json!(3));
        assert_eq!(json["times_et_s"], json!([0.0, 60.0, 120.0]));

        // Edge report: identity, duplex echo, exact integer series.
        let edge = &json["edges"][0];
        assert_eq!(edge["from"], json!("sc-a"));
        assert_eq!(edge["to"], json!("gs"));
        assert_eq!(edge["direction"], json!("downlink"));
        assert_eq!(
            edge["duplex"],
            json!({ "type": "half_duplex", "share": 0.75 })
        );
        assert_eq!(edge["pass_count"], json!(1));
        assert_eq!(edge["windows"][0]["start_et_s"], json!(100.0));
        assert_eq!(edge["transferred_bits_step"], json!([0, 60_000_000, 0]));
        assert_eq!(edge["total_transferred_bits"], json!(60_000_000u64));

        // Buffer series: exact whole-bit fills.
        let buffer = &json["buffers"][0];
        assert_eq!(buffer["node"], json!("sc-a"));
        assert_eq!(buffer["destination"], json!("gs"));
        assert_eq!(buffer["fill_bits"], json!([1024, 512, 0]));

        // Latency: the u128 accumulator serializes as a decimal string.
        let latency = &json["latency"][0];
        assert_eq!(latency["delivered_bits"], json!(60_000_000u64));
        assert_eq!(
            latency["latency_bit_steps_sum"],
            json!("18446744073709551618")
        );
        assert_eq!(latency["mean_latency_s"], json!(90.0));

        // Power report.
        let power = &json["power"][0];
        assert_eq!(power["node"], json!("sc-a"));
        assert_eq!(power["transmit_suppressed"], json!([false, true, false]));
        assert_eq!(power["min_battery_wh"], json!(199.25));
        assert_eq!(power["transmit_suppressed_steps"], json!(1));

        // Schedule report: stable strategy id and snake_case reason.
        let schedule = &json["schedule"];
        assert_eq!(schedule["strategy_id"], json!("greedy-txrx-v1"));
        assert_eq!(schedule["contacts"][0]["antenna_index"], json!(0));
        assert_eq!(schedule["rejected"][0]["reason"], json!("no_free_antenna"));

        // Summary: EXACT integer conservation channels.
        let summary = &json["summary"];
        assert_eq!(summary["generated_bits"], json!(60_001_031u64));
        assert_eq!(summary["delivered_bits"], json!(60_000_000u64));
        assert_eq!(summary["dropped_bits"], json!(7u64));
        assert_eq!(summary["in_transit_end_bits"], json!(1024u64));
        assert_eq!(
            summary["dropped_bits_by_destination"][0],
            json!({ "destination": "gs", "dropped_bits": 7 })
        );
    }

    /// A response with no power/contention serializes `power` as an
    /// empty array and `schedule` as null (empty-means-absent stays
    /// distinguishable at the transport boundary).
    #[test]
    fn network_output_neutral_blocks() {
        let response = CommsNetworkSimulationResponse {
            times_s: vec![0.0],
            edges: Vec::new(),
            buffer_series: Vec::new(),
            latency: Vec::new(),
            power: Vec::new(),
            schedule: None,
            summary: CommsNetworkSimulationSummary {
                dropped_bits_by_destination: Vec::new(),
                generated_bits: 0,
                delivered_bits: 0,
                dropped_bits: 0,
                in_transit_end_bits: 0,
                sample_count: 1,
            },
        };
        let out = build_simulate_comms_network_output(&response, "contact_graph_routing")
            .expect("output should build");
        assert_eq!(out.json["policy"], json!("contact_graph_routing"));
        assert_eq!(out.json["power"], json!([]));
        assert!(out.json["schedule"].is_null());
    }
}
