//! DTO-to-core lowering for comms operations.

use super::*;

fn gain_point_count(pattern: &GainPatternDto) -> usize {
    match pattern {
        GainPatternDto::Tabulated { points } => points.len(),
        GainPatternDto::Isotropic
        | GainPatternDto::Gaussian { .. }
        | GainPatternDto::Parabolic { .. } => 0,
    }
}

fn preflight_rf_dto_shape(
    antennas: &[AntennaDto],
    transmitters: &[TransmitterDto],
    receivers: &[ReceiverDto],
    transponders: &[TransponderDto],
    path: &str,
) -> Result<(), CliError> {
    CommsInputBudget
        .validate_rf_chain_shape(
            antennas.len(),
            transmitters.len(),
            receivers.len(),
            transponders.len(),
            antennas
                .iter()
                .map(|antenna| gain_point_count(&antenna.pattern)),
        )
        .map_err(|error| CliError::from(error).at(path))
}

pub(super) fn gain_pattern_into_core(
    dto: GainPatternDto,
    path: &str,
) -> Result<GainPattern, CliError> {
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
pub(super) fn polarization_into_core(dto: PolarizationDto) -> Polarization {
    match dto {
        PolarizationDto::Rhcp => Polarization::Rhcp,
        PolarizationDto::Lhcp => Polarization::Lhcp,
        PolarizationDto::Linear => Polarization::Linear,
    }
}

/// Lower an antenna through the core validated constructor.
pub(super) fn antenna_into_core(dto: AntennaDto, path: &str) -> Result<AntennaSpec, CliError> {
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
pub(super) fn transmitter_into_core(
    dto: TransmitterDto,
    path: &str,
) -> Result<TransmitterSpec, CliError> {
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
pub(super) fn receiver_noise_into_core(dto: ReceiverNoiseDto) -> ReceiverNoise {
    match dto {
        ReceiverNoiseDto::SystemNoiseTemperature { temp_k } => {
            ReceiverNoise::SystemNoiseTemperature { temp_k }
        }
        ReceiverNoiseDto::GOverT { g_over_t_db_k } => ReceiverNoise::GOverT { g_over_t_db_k },
    }
}

/// Lower a receiver through the core validated constructor.
pub(super) fn receiver_into_core(dto: ReceiverDto, path: &str) -> Result<ReceiverSpec, CliError> {
    let noise = receiver_noise_into_core(dto.noise);
    ReceiverSpec::new(dto.name, dto.antenna, noise, dto.line_loss_db)
        .map_err(|e| CliError::from(e).at(path))
}

/// Lower an antenna list, threading per-element JSON-pointer paths.
pub(super) fn antennas_into_core(
    dtos: Vec<AntennaDto>,
    base_path: &str,
) -> Result<Vec<AntennaSpec>, CliError> {
    dtos.into_iter()
        .enumerate()
        .map(|(i, dto)| antenna_into_core(dto, &format!("{base_path}/antennas/{i}")))
        .collect()
}

/// Lower a transmitter list, threading per-element JSON-pointer paths.
pub(super) fn transmitters_into_core(
    dtos: Vec<TransmitterDto>,
    base_path: &str,
) -> Result<Vec<TransmitterSpec>, CliError> {
    dtos.into_iter()
        .enumerate()
        .map(|(i, dto)| transmitter_into_core(dto, &format!("{base_path}/transmitters/{i}")))
        .collect()
}

/// Lower a receiver list, threading per-element JSON-pointer paths.
pub(super) fn receivers_into_core(
    dtos: Vec<ReceiverDto>,
    base_path: &str,
) -> Result<Vec<ReceiverSpec>, CliError> {
    dtos.into_iter()
        .enumerate()
        .map(|(i, dto)| receiver_into_core(dto, &format!("{base_path}/receivers/{i}")))
        .collect()
}

/// Lower a transponder through the core validated constructor (C5).
pub(super) fn transponder_into_core(
    dto: TransponderDto,
    path: &str,
) -> Result<TransponderSpec, CliError> {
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
pub(super) fn transponders_into_core(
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
pub(super) fn ground_terminal_into_core(
    dto: GroundTerminalDto,
    path: &str,
) -> Result<GroundTerminalSpec, CliError> {
    preflight_rf_dto_shape(&dto.antennas, &dto.transmitters, &dto.receivers, &[], path)?;
    let body_key = BodyRegistryKey::new(dto.station.body)
        .map_err(|error| CliError::from(error).at(&format!("{path}/station/body")))?;
    let station = GroundStationSpec::new(
        dto.station.id,
        dto.station.lat_deg,
        dto.station.lon_deg,
        dto.station.alt_km,
        dto.station.min_elevation_deg,
        body_key,
        dto.station.body_radius_km,
    )
    .map_err(|error| CliError::from(error).at(&format!("{path}/station")))?;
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
pub(super) fn comms_subsystem_into_core(
    dto: CommsSubsystemDto,
    path: &str,
) -> Result<CommsSubsystem, CliError> {
    preflight_rf_dto_shape(
        &dto.antennas,
        &dto.transmitters,
        &dto.receivers,
        &dto.transponders,
        path,
    )?;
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
pub(super) fn direction_into_core(dto: &LinkDirectionDto) -> LinkDirection {
    match dto {
        LinkDirectionDto::Uplink => LinkDirection::Uplink,
        LinkDirectionDto::Downlink => LinkDirection::Downlink,
    }
}

/// Lower a rain polarization selector (infallible string-enum mapping).
pub(super) fn rain_polarization_into_core(dto: RainPolarizationDto) -> RainPolarization {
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
pub(super) fn rf_propagation_into_core(dto: Option<RfPropagationDto>) -> RfPropagationConfig {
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

pub(super) fn modem_into_core(dto: ModemDto, path: &str) -> Result<ModemConfig, CliError> {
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
pub(super) fn tracking_limits_into_core(
    dto: TrackingLimitsDto,
) -> Result<TrackingLimits, CliError> {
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
pub(super) fn attitude_into_core(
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

pub(super) fn validate_explicit_central_mu(mu_km3_s2: f64) -> Result<(), CliError> {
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
/// body looked up in the caller's context body registry, taking its
/// `mu_km3_s2`. Force-free analysis requires an explicit `0.0`; an absent or
/// unknown central body is an error rather than an implicit physics choice.
pub(super) fn resolve_central_mu(
    explicit_mu_km3_s2: Option<f64>,
    central_body: Option<&str>,
    ctx: &Context<'_>,
) -> Result<f64, CliError> {
    if let Some(mu_km3_s2) = explicit_mu_km3_s2 {
        validate_explicit_central_mu(mu_km3_s2)?;
        return Ok(mu_km3_s2);
    }
    let central_body = central_body.ok_or_else(|| {
        CliError::validation(
            "central_mu_km3_s2 must be provided explicitly when the trajectory has no central-body identity (use 0.0 only for a deliberate force-free analysis)",
        )
        .at("/spec/central_mu_km3_s2")
    })?;
    let body = ctx.bodies().get(central_body).ok_or_else(|| {
        CliError::validation(format!(
            "trajectory central body '{central_body}' is not registered; provide central_mu_km3_s2 explicitly",
        ))
        .at("/spec/central_mu_km3_s2")
    })?;
    if !body.mu_km3_s2.is_finite() || body.mu_km3_s2 <= 0.0 {
        return Err(CliError::validation(format!(
            "trajectory central body '{central_body}' has no finite positive gravitational parameter; provide 0.0 explicitly for force-free analysis",
        ))
        .at("/spec/central_mu_km3_s2"));
    }
    Ok(body.mu_km3_s2)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn antenna(pattern: GainPatternDto) -> AntennaDto {
        AntennaDto {
            name: "antenna".to_string(),
            position_b: [0.0; 3],
            boresight_b: [0.0, 0.0, 1.0],
            reference_b: [1.0, 0.0, 0.0],
            pattern,
            polarization: PolarizationDto::Rhcp,
        }
    }

    fn transmitter() -> TransmitterDto {
        TransmitterDto {
            name: "tx".to_string(),
            frequency_hz: 1.0,
            rf_power_w: 1.0,
            line_loss_db: 0.0,
            antenna: "antenna".to_string(),
        }
    }

    fn receiver() -> ReceiverDto {
        ReceiverDto {
            name: "rx".to_string(),
            antenna: "antenna".to_string(),
            noise: ReceiverNoiseDto::SystemNoiseTemperature { temp_k: 1.0 },
            line_loss_db: 0.0,
        }
    }

    fn transponder() -> TransponderDto {
        TransponderDto {
            name: "xp".to_string(),
            receive_antenna: "antenna".to_string(),
            transmit_antenna: "antenna".to_string(),
            translation_frequency_hz: 0.0,
            gain_db: 0.0,
        }
    }

    #[test]
    fn rf_dto_aggregate_preflight_precedes_element_lowering() {
        let antennas = vec![antenna(GainPatternDto::Isotropic); 64];
        let transmitters = vec![transmitter(); 64];
        let receivers = vec![receiver(); 64];
        let transponders = vec![transponder(); 64];
        preflight_rf_dto_shape(
            &antennas,
            &transmitters,
            &receivers,
            &transponders,
            "/spec/comms",
        )
        .expect("aggregate RF component limit should validate");

        let mut above_limit = antennas;
        above_limit.push(antenna(GainPatternDto::Isotropic));
        let error = preflight_rf_dto_shape(
            &above_limit,
            &transmitters,
            &receivers,
            &transponders,
            "/spec/comms",
        )
        .expect_err("aggregate RF component limit + 1 must fail");
        assert!(error.message.contains("total component count"));
    }

    #[test]
    fn rf_dto_nested_gain_aggregate_is_preflighted() {
        let mut antennas = (0..(native_core::comms::MAX_RF_CHAIN_GAIN_POINTS
            / native_core::comms::MAX_GAIN_PATTERN_POINTS))
            .map(|_| {
                antenna(GainPatternDto::Tabulated {
                    points: vec![(0.0, 0.0); native_core::comms::MAX_GAIN_PATTERN_POINTS],
                })
            })
            .collect::<Vec<_>>();
        preflight_rf_dto_shape(&antennas, &[], &[], &[], "/spec/comms")
            .expect("aggregate gain-point limit should validate");

        antennas.push(antenna(GainPatternDto::Tabulated {
            points: vec![(0.0, 0.0)],
        }));
        let error = preflight_rf_dto_shape(&antennas, &[], &[], &[], "/spec/comms")
            .expect_err("aggregate gain-point limit + 1 must fail");
        assert!(error.message.contains("tabulated gain point count"));
    }
}
