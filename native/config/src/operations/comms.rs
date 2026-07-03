//! The comms operations: `comms-link-budget` and `comms-contacts`.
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
//! The operations resolve real body rotations (station geometry), so they
//! require a full SPICE backend; the analytic `NullSpice` backend is
//! rejected up front with an actionable message.

use native_core::{
    analysis::{
        access::{AccessConstraint, AccessWindow},
        coverage::GroundStationSpec,
    },
    comms::{
        AcmConfig, ContactRequest, ContactResult, ContactSamplePoint, ContactService,
        DopplerTrackableConstraint, GainPattern, GroundTerminalSpec, LinkAnalysisService,
        LinkBudgetRequest, LinkDirection, ModemConfig, TrackingLimits,
        link::{LinkBudgetSamplePoint, LinkBudgetSeries},
    },
    environment::{
        bodies::global_body_registry,
        rf::{RainPolarization, RfPropagationConfig},
    },
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
        },
        scenario::BodyId,
    },
    runtime::context::Context,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::comms::{
        AcmDto, AntennaDto, CommsContactsDto, CommsLinkBudgetDto, CommsSubsystemDto,
        GainPatternDto, GroundTerminalDto, LinkDirectionDto, LinkSelectionDto, ModemDto,
        PolarizationDto, RainPolarizationDto, ReceiverDto, ReceiverNoiseDto, RfPropagationDto,
        TrackingLimitsDto, TransmitterDto,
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

/// Lower a ground terminal: station geometry (degrees in, per the frozen
/// convention) plus the ground RF chain through the re-validating builders.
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
        .map_err(|e| CliError::from(e).at(path))
}

/// Lower the spacecraft RF chain through the re-validating builders.
fn comms_subsystem_into_core(
    dto: CommsSubsystemDto,
    path: &str,
) -> Result<CommsSubsystem, CliError> {
    let antennas = antennas_into_core(dto.antennas, path)?;
    let transmitters = transmitters_into_core(dto.transmitters, path)?;
    let receivers = receivers_into_core(dto.receivers, path)?;
    CommsSubsystem::new()
        .with_antennas(antennas)
        .and_then(|s| s.with_transmitters(transmitters))
        .and_then(|s| s.with_receivers(receivers))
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

// ── Modem / Doppler lowering (C4) ────────────────────────────────────────────

/// Lower the modem block one-to-one onto the core [`ModemConfig`] /
/// [`AcmConfig`] and run the CORE `ModemConfig::validate` as the single
/// numeric source (symbol rate, ladder resolution against the embedded
/// `ModCodRegistry`, ladder order, ACM thresholds, policy dry run);
/// errors anchor at `/spec/modem`.
fn modem_into_core(dto: ModemDto) -> Result<ModemConfig, CliError> {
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
    config
        .validate()
        .map_err(|e| CliError::from(e).at("/spec/modem"))?;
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
    };
    if !spacecraft_end_resolved {
        let (what, name, end, path) = match direction {
            LinkDirection::Downlink => (
                "transmitter",
                &link.transmitter,
                "transmitting",
                "/spec/link/transmitter",
            ),
            LinkDirection::Uplink => {
                ("receiver", &link.receiver, "receiving", "/spec/link/receiver")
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

/// Check the link's numeric parameters (finite, direction-agnostic bounds).
fn validate_link_numbers(link: &LinkSelectionDto) -> Result<(), CliError> {
    if !link.bit_rate_bps.is_finite() || link.bit_rate_bps <= 0.0 {
        return Err(CliError::validation(format!(
            "link bit_rate_bps must be finite and strictly positive, got {}",
            link.bit_rate_bps
        ))
        .at("/spec/link/bit_rate_bps"));
    }
    if !link.required_ebn0_db.is_finite() {
        return Err(CliError::validation(format!(
            "link required_ebn0_db must be finite, got {}",
            link.required_ebn0_db
        ))
        .at("/spec/link/required_ebn0_db"));
    }
    Ok(())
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
    let (min_margin_db, max_margin_db) = series
        .samples
        .iter()
        .filter(|s| s.above_min_elevation)
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), s| {
            (lo.min(s.breakdown.margin_db), hi.max(s.breakdown.margin_db))
        });
    // Guard the fold identities: with zero visible samples there is no
    // margin to summarize.
    let (min_margin_db, max_margin_db) = if visible_sample_count > 0 {
        (json!(min_margin_db), json!(max_margin_db))
    } else {
        (Value::Null, Value::Null)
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
/// geometry, the C4 Doppler/modem columns, and the link margin.
///
/// The two modem columns serialize as EXPLICIT nulls when the modem block
/// is absent (no `skip_serializing_if`): rows stay self-describing with a
/// fixed column set — a deliberate contrast with the `max_elevation_rad`
/// contact-window field, which omits its key when absent.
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
        above_min_elevation: s.above_min_elevation,
    }
}

/// Build the `comms-contacts` output from the per-terminal results (input
/// order preserved). Row order: for each terminal, all contact rows
/// (window order) then all sample rows (time order); the `kind` field
/// discriminates. The top-level json carries only counts and the
/// per-station summary (no duplicated row vectors), mirroring
/// `build_access_output`.
fn build_comms_contacts_output(
    direction: LinkDirection,
    modem_enabled: bool,
    tracking_limits_enabled: bool,
    station_results: &[(String, ContactResult)],
) -> Result<OperationOutput, CliError> {
    let mut rows: Vec<Value> = Vec::new();
    let mut stations: Vec<Value> = Vec::with_capacity(station_results.len());
    let mut contact_count = 0usize;
    let mut sample_count = 0usize;
    for (station_id, result) in station_results {
        for window in &result.windows {
            rows.push(
                serde_json::to_value(contact_row(station_id, window)).map_err(CliError::from)?,
            );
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
        stations.push(json!({
            "station_id": station_id,
            "contact_count": result.windows.len(),
            "total_contact_duration_s": total_contact_duration_s,
        }));
    }
    let json = json!({
        "ok": true,
        "operation": "comms-contacts",
        "direction": direction.as_str(),
        "modem_enabled": modem_enabled,
        "tracking_limits_enabled": tracking_limits_enabled,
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
    let modem = dto.modem.map(modem_into_core).transpose()?;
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
pub fn run_comms_contacts(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    require_full_backend("comms-contacts", backend)?;
    let dto: CommsContactsDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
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

    let direction = direction_into_core(&dto.link.direction);
    let rf_propagation = rf_propagation_into_core(dto.rf_propagation);
    validate_link_numbers(&dto.link)?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    validate_closure_threshold(dto.closure_threshold_db)?;
    validate_contact_link_ends(&dto.link, direction, &terminals, &spacecraft_comms)?;
    let modem = dto.modem.map(modem_into_core).transpose()?;
    let modem_enabled = modem.is_some();
    // `TrackingLimits` is `Copy`: the one lowered block is reused by every
    // per-terminal constraint below.
    let tracking_limits = dto.tracking_limits.map(tracking_limits_into_core).transpose()?;
    let tracking_limits_enabled = tracking_limits.is_some();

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
            constraint_into_core(c, central.as_deref(), &format!("/spec/extra_constraints/{i}"))
        })
        .collect::<Result<_, _>>()?;
    let constraint_refs: Vec<&dyn AccessConstraint> =
        owned_constraints.iter().map(|c| c.as_ref()).collect();

    let mut station_results: Vec<(String, ContactResult)> = Vec::with_capacity(terminals.len());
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
                    LinkDirection::Downlink => spacecraft_comms.transmitter(&dto.link.transmitter),
                    LinkDirection::Uplink => terminal.transmitter(&dto.link.transmitter),
                };
                let frequency_hz = carrier
                    .map(|tx| tx.frequency_hz())
                    .ok_or_else(|| {
                        CliError::validation(format!(
                            "link transmitter '{}' does not resolve on the transmitting end for \
                             station '{station_id}' (unreachable: checked by link-end validation)",
                            dto.link.transmitter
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
                transmitter: dto.link.transmitter.clone(),
                receiver: dto.link.receiver.clone(),
                bit_rate_bps: dto.link.bit_rate_bps,
                required_ebn0_db: dto.link.required_ebn0_db,
                time_span,
                sample_step_s: dto.sample_step_s,
                // `RfPropagationConfig` is `Copy`: the one lowered config is
                // shared by every per-terminal request.
                rf_propagation,
                central_mu_km3_s2,
                modem: modem.clone(),
            },
            closure_threshold_db: dto.closure_threshold_db,
            access_config: access_config_into_core(dto.config.clone()),
        };
        let result =
            ContactService::compute(request, &per_terminal_refs, ctx).map_err(CliError::from)?;
        station_results.push((station_id, result));
    }
    build_comms_contacts_output(
        direction,
        modem_enabled,
        tracking_limits_enabled,
        &station_results,
    )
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
        other => Err(CliError::unsupported(format!(
            "operation '{other}' is not a comms operation"
        ))),
    }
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
            // frequency-validity windows.
            let transmitter = match direction {
                LinkDirection::Downlink => spacecraft_comms.transmitter(&dto.link.transmitter),
                LinkDirection::Uplink => terminal.transmitter(&dto.link.transmitter),
            };
            if let Some(transmitter) = transmitter {
                validate_rf_carrier(&rf_config, transmitter.frequency_hz())?;
            }
            // C4 blocks (Context-free): the explicit central mu when
            // present (the registry fallback needs no check — resolution
            // happens at run time) and the lowered modem block.
            if let Some(mu_km3_s2) = dto.central_mu_km3_s2 {
                validate_explicit_central_mu(mu_km3_s2)?;
            }
            if let Some(modem) = dto.modem {
                modem_into_core(modem)?;
            }
            // Lower the scenario / options / spacecraft / state constructors.
            analysis_propagation_into_core(dto.propagation, "/spec/propagation")?;
            Ok(())
        }
        "comms-contacts" => {
            let dto: CommsContactsDto =
                serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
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
            let direction = direction_into_core(&dto.link.direction);
            validate_contact_link_ends(&dto.link, direction, &terminals, &spacecraft_comms)?;
            validate_link_numbers(&dto.link)?;
            validate_closure_threshold(dto.closure_threshold_db)?;
            validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
            let rf_config = validate_rf_propagation(dto.rf_propagation)?;
            // The transmitting end resolved above (validate_contact_link_
            // ends): cross-check every resolved carrier against the RF
            // model's frequency-validity windows (uplink terminals may
            // carry different transmitter frequencies).
            match direction {
                LinkDirection::Downlink => {
                    if let Some(tx) = spacecraft_comms.transmitter(&dto.link.transmitter) {
                        validate_rf_carrier(&rf_config, tx.frequency_hz())?;
                    }
                }
                LinkDirection::Uplink => {
                    for terminal in &terminals {
                        if let Some(tx) = terminal.transmitter(&dto.link.transmitter) {
                            validate_rf_carrier(&rf_config, tx.frequency_hz())?;
                        }
                    }
                }
            }
            // C4 blocks (Context-free): the explicit central mu when
            // present (the registry fallback needs no check — resolution
            // happens at run time), the lowered modem block, and the
            // lowered tracking limits.
            if let Some(mu_km3_s2) = dto.central_mu_km3_s2 {
                validate_explicit_central_mu(mu_km3_s2)?;
            }
            if let Some(modem) = dto.modem {
                modem_into_core(modem)?;
            }
            if let Some(limits) = dto.tracking_limits {
                tracking_limits_into_core(limits)?;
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
/// 250 kHz receiver Doppler tracking bound.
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
        for operation in ["comms-link-budget", "comms-contacts"] {
            let err = require_full_backend(operation, Backend::AnalyticOnly)
                .expect_err("analytic backend must be rejected");
            assert_eq!(err.kind, ErrorKind::Config);
            assert_eq!(err.path.as_deref(), Some("/spec"));
            assert!(
                err.message.contains(operation),
                "message must name the operation, got: {}",
                err.message
            );
            require_full_backend(operation, Backend::Full)
                .expect("full backend must be accepted");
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

    #[test]
    fn validate_rejects_empty_terminals() {
        let mut spec = contacts_example_spec();
        spec["ground_terminals"] = json!([]);
        let err = validate("comms-contacts", spec)
            .expect_err("empty ground_terminals must be rejected");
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
        let err = validate("comms-contacts", spec)
            .expect_err("empty occluder list must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        let path = err.path.as_deref().expect("error should carry a path");
        assert!(
            path.starts_with("/spec/extra_constraints/0"),
            "unexpected path {path}"
        );

        // Unknown registry body fails with the name in the message.
        let mut spec = contacts_example_spec();
        spec["extra_constraints"] = json!([{ "type": "occlusion", "bodies": ["krypton"] }]);
        let err = validate("comms-contacts", spec)
            .expect_err("unknown occluder body must be rejected");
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
        let err = validate("comms-contacts", spec)
            .expect_err("duplicate station ids must be rejected");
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
            above_min_elevation: true,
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
            (
                "dss-14".to_string(),
                ContactResult {
                    windows: vec![
                        synthetic_window(100.0, 220.0, Some(0.9)),
                        synthetic_window(300.0, 360.0, None),
                    ],
                    series: vec![synthetic_sample(100.0, 3.5), synthetic_sample(160.0, 4.1)],
                },
            ),
            (
                "dss-43".to_string(),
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
        let out = build_comms_contacts_output(LinkDirection::Downlink, false, false, &station_results)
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
            ["contact", "contact", "sample", "sample", "contact", "sample"]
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
        validate("comms-link-budget", spec)
            .expect("spec without rf_propagation should validate");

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
        let station_results = vec![(
            "dss-14".to_string(),
            ContactResult {
                windows: vec![synthetic_window(100.0, 220.0, Some(0.9))],
                series: vec![synthetic_sample(100.0, 3.5)],
            },
        )];
        let out = build_comms_contacts_output(LinkDirection::Downlink, false, false, &station_results)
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
        let err = validate("comms-link-budget", spec)
            .expect_err("unknown modcod id must be rejected");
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
        let err =
            validate("comms-contacts", spec).expect_err("unknown modcod id must be rejected");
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
        let err = validate("comms-link-budget", spec)
            .expect_err("equal ACM thresholds must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/modem"));
        assert!(
            err.message.contains("up_threshold_db")
                && err.message.contains("down_threshold_db"),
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
            let err =
                validate(operation, spec).expect_err("negative central mu must be rejected");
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
        assert!(dto.modem.map(modem_into_core).transpose().expect("lowers").is_none());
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
}
