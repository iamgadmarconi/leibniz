//! The comms operations: `comms-link-budget`.
//!
//! Recipe (mirrors `operations/analysis.rs`): deserialize the envelope
//! spec into the mirror DTO, lower the shared `propagation` block and run
//! it for the pass trajectory, lower the ground terminal / spacecraft RF
//! chain through the core validated constructors, build the core
//! [`LinkBudgetRequest`], call [`LinkAnalysisService`], then shape the
//! result into row-streaming [`OperationOutput`].
//!
//! FROZEN deg-in convention: angles are degrees at the DTO boundary and
//! radians in core (the lowering here converts). Link direction is frozen:
//! uplink = ground to space, downlink = space to ground; the link's
//! transmitter/receiver names resolve on the direction-appropriate ends.
//!
//! The operation resolves real body rotations (station geometry), so it
//! requires a full SPICE backend; the analytic `NullSpice` backend is
//! rejected up front with an actionable message.

use native_core::{
    analysis::coverage::GroundStationSpec,
    comms::{
        GainPattern, GroundTerminalSpec, LinkAnalysisService, LinkBudgetRequest, LinkDirection,
        link::{LinkBudgetSamplePoint, LinkBudgetSeries},
    },
    mission::comms::{
        AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
    },
    runtime::context::Context,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::comms::{
        AntennaDto, CommsLinkBudgetDto, CommsSubsystemDto, GainPatternDto, GroundTerminalDto,
        LinkDirectionDto, LinkSelectionDto, PolarizationDto, ReceiverDto, ReceiverNoiseDto,
        TransmitterDto,
    },
    error::CliError,
    operations::analysis::{absolute_trajectory_span, propagate_trajectory},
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

// ── Output shaping ───────────────────────────────────────────────────────────

/// Flat per-sample mirror of [`LinkBudgetSamplePoint`]: topocentric geometry
/// plus the full dB chain. One ndjson row per evaluated instant.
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

// ── Run ──────────────────────────────────────────────────────────────────────

/// Deserialize, lower, run, and shape the `comms-link-budget` operation.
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

    // The link budget needs only the trajectory; the validated scenario is
    // not otherwise used (station geometry comes from the terminal spec).
    let (trajectory, _scenario) = propagate_trajectory(dto.propagation, ctx)?;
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
    };

    let series = LinkAnalysisService::compute(request, ctx).map_err(CliError::from)?;
    build_link_budget_output(direction, &series)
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
        _ => None,
    }
}

/// Canonical `comms-link-budget` example: an X-band LEO downlink to a
/// DSS-14-like 34 m ground terminal.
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
        let out = build_link_budget_output(LinkDirection::Downlink, &series)
            .expect("output should build");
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
        let out = build_link_budget_output(LinkDirection::Downlink, &none_visible)
            .expect("output should build");
        assert_eq!(out.json["visible_sample_count"], json!(0));
        assert_eq!(out.json["closed_sample_count"], json!(0));
        assert!(out.json["min_margin_db"].is_null());
        assert!(out.json["max_margin_db"].is_null());
    }

    #[test]
    fn analytic_backend_is_rejected() {
        let err = require_full_backend("comms-link-budget", Backend::AnalyticOnly)
            .expect_err("analytic backend must be rejected");
        assert_eq!(err.kind, ErrorKind::Config);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        require_full_backend("comms-link-budget", Backend::Full)
            .expect("full backend must be accepted");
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
}
