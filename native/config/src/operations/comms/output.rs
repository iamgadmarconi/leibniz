//! Output DTOs and serializers for link-budget and contact operations.

use super::{contacts::LoweredRelayLeg, *};

/// Flat per-sample mirror of [`LinkBudgetSamplePoint`].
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

pub(super) fn link_budget_row(sample: &LinkBudgetSamplePoint) -> LinkBudgetRowDto {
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
pub(super) fn build_link_budget_output(
    direction: LinkDirection,
    modem_enabled: bool,
    series: &LinkBudgetSeries,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match projection {
        OutputProjection::CanonicalJson => {
            let (min_margin_db, max_margin_db) = match series.margin_summary_db() {
                Some((lo, hi)) => (json!(lo), json!(hi)),
                None => (Value::Null, Value::Null),
            };
            Ok(OperationOutput::single(json!({
                "ok": true,
                "operation": "comms-link-budget",
                "direction": direction.as_str(),
                "modem_enabled": modem_enabled,
                "sample_count": series.len(),
                "visible_sample_count": series.visible_sample_count(),
                "closed_sample_count": series.closed_sample_count(),
                "min_margin_db": min_margin_db,
                "max_margin_db": max_margin_db,
            })))
        }
        OutputProjection::NdjsonRows => series
            .samples
            .iter()
            .map(|sample| serde_json::to_value(link_budget_row(sample)).map_err(CliError::from))
            .collect::<Result<Vec<_>, _>>()
            .map(|rows| OperationOutput::row_stream(true, rows)),
    }
}

/// One RF-feasible contact window (`kind = "contact"`), tagged with the
/// terminal's station id. Mirror of the access engine's [`AccessPass`];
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
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tca_epoch_et_s: Option<f64>,
    /// Slant range at closest approach (km).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tca_range_km: Option<f64>,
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

pub(super) fn contact_row(station_id: &str, w: &AccessPass) -> ContactRowDto {
    ContactRowDto {
        kind: "contact".to_string(),
        station_id: station_id.to_string(),
        start_epoch_et_s: w.start_epoch_et(),
        end_epoch_et_s: w.end_epoch_et(),
        duration_s: w.duration_s(),
        tca_epoch_et_s: w.tca_epoch_et(),
        tca_range_km: w.tca_range_km(),
        max_elevation_rad: w.max_elevation_rad(),
    }
}

pub(super) fn contact_sample_row(station_id: &str, s: &ContactSamplePoint) -> ContactSampleRowDto {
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
pub(super) fn geometric_contact_row(station_id: &str, w: &AccessPass) -> ContactRowDto {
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
pub(super) struct StationAttitudeReport {
    /// Ideal-pointing contact windows, in window order.
    pub(super) geometric_windows: Vec<AccessPass>,
    /// Report over `geometric_windows` vs the achieved windows.
    pub(super) report: AchievedContactReport,
}

/// Per-station input to [`build_comms_contacts_output`]: the station id,
/// the contact result whose windows and samples the rows ALWAYS carry
/// (the ACHIEVED attitude-driven result when the run carried an attitude
/// block; the plain single-run result otherwise), and the optional C9
/// attitude-comparison block (present iff attitude was enabled).
pub(super) struct StationContactData {
    pub(super) station_id: String,
    pub(super) result: ContactResult,
    pub(super) attitude: Option<StationAttitudeReport>,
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
pub(super) fn build_comms_contacts_output(
    direction: LinkDirection,
    modem_enabled: bool,
    tracking_limits_enabled: bool,
    attitude_enabled: bool,
    station_results: &[StationContactData],
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    if projection == OutputProjection::NdjsonRows {
        let mut rows = Vec::new();
        for station in station_results {
            let station_id = &station.station_id;
            for window in &station.result.windows {
                rows.push(
                    serde_json::to_value(contact_row(station_id, window))
                        .map_err(CliError::from)?,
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
            for sample in &station.result.series {
                rows.push(
                    serde_json::to_value(contact_sample_row(station_id, sample))
                        .map_err(CliError::from)?,
                );
            }
        }
        return Ok(OperationOutput::row_stream(true, rows));
    }

    let mut stations: Vec<Value> = Vec::with_capacity(station_results.len());
    let mut contact_count = 0usize;
    let mut sample_count = 0usize;
    for station in station_results {
        let station_id = &station.station_id;
        let result = &station.result;
        contact_count += result.windows.len();
        sample_count += result.series.len();
        let total_contact_duration_s: f64 = result.windows.iter().map(|w| w.duration_s()).sum();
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
            if let Some(entries) = summary.as_object_mut() {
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
    Ok(OperationOutput::single(json))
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
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tca_epoch_et_s: Option<f64>,
    /// Slant range at closest approach (km).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tca_range_km: Option<f64>,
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

pub(super) fn relay_leg_contact_row(
    leg_index: usize,
    tx: &str,
    rx: &str,
    w: &AccessPass,
) -> RelayLegContactRowDto {
    RelayLegContactRowDto {
        kind: "leg_contact".to_string(),
        leg_index,
        tx: tx.to_string(),
        rx: rx.to_string(),
        start_epoch_et_s: w.start_epoch_et(),
        end_epoch_et_s: w.end_epoch_et(),
        duration_s: w.duration_s(),
        tca_epoch_et_s: w.tca_epoch_et(),
        tca_range_km: w.tca_range_km(),
        max_elevation_rad: w.max_elevation_rad(),
    }
}

pub(super) fn relay_ground_leg_sample_row(
    leg_index: usize,
    s: &ContactSamplePoint,
) -> RelayLegSampleRowDto {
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

pub(super) fn relay_crosslink_leg_sample_row(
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

pub(super) fn relay_path_contact_row(w: &AccessPass) -> RelayPathContactRowDto {
    RelayPathContactRowDto {
        kind: "path_contact".to_string(),
        start_epoch_et_s: w.start_epoch_et(),
        end_epoch_et_s: w.end_epoch_et(),
        duration_s: w.duration_s(),
    }
}

pub(super) fn relay_path_sample_row(s: &RelayEndToEndSample) -> RelayPathSampleRowDto {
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

/// Build the relay-mode `comms-contacts` output. Row order: for each leg
/// in path order, all `leg_contact` rows (window order) then all
/// `leg_sample` rows (time order); then all `path_contact` rows; then
/// all `path_sample` rows. The top-level json carries only counts plus
/// the per-leg summary (no duplicated row vectors); `sample_count` is
/// the shared deterministic per-series grid length (every leg and the
/// end-to-end series share it).
pub(super) fn build_relay_contacts_output(
    legs: &[LoweredRelayLeg],
    result: &RelayContactResult,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    if projection == OutputProjection::NdjsonRows {
        let mut rows = Vec::new();
        for (leg_index, (lowered_leg, leg)) in legs.iter().zip(&result.legs).enumerate() {
            let tx = lowered_leg.tx_descriptor();
            let rx = lowered_leg.rx_descriptor();
            match leg {
                RelayLegContact::Ground(ground) => {
                    for window in &ground.windows {
                        rows.push(
                            serde_json::to_value(relay_leg_contact_row(
                                leg_index, &tx, &rx, window,
                            ))
                            .map_err(CliError::from)?,
                        );
                    }
                    for sample in &ground.series {
                        rows.push(
                            serde_json::to_value(relay_ground_leg_sample_row(leg_index, sample))
                                .map_err(CliError::from)?,
                        );
                    }
                }
                RelayLegContact::Crosslink(crosslink) => {
                    for window in &crosslink.windows {
                        rows.push(
                            serde_json::to_value(relay_leg_contact_row(
                                leg_index, &tx, &rx, window,
                            ))
                            .map_err(CliError::from)?,
                        );
                    }
                    for sample in &crosslink.series {
                        rows.push(
                            serde_json::to_value(relay_crosslink_leg_sample_row(leg_index, sample))
                                .map_err(CliError::from)?,
                        );
                    }
                }
            }
        }
        for window in &result.end_to_end_windows {
            rows.push(
                serde_json::to_value(relay_path_contact_row(window)).map_err(CliError::from)?,
            );
        }
        for sample in &result.series {
            rows.push(serde_json::to_value(relay_path_sample_row(sample)).map_err(CliError::from)?);
        }
        return Ok(OperationOutput::row_stream(true, rows));
    }

    let mut legs_summary: Vec<Value> = Vec::with_capacity(result.legs.len());
    for (leg_index, (lowered_leg, leg)) in legs.iter().zip(&result.legs).enumerate() {
        let (kind, windows) = match leg {
            RelayLegContact::Ground(ground) => ("ground", &ground.windows),
            RelayLegContact::Crosslink(crosslink) => ("crosslink", &crosslink.windows),
        };
        let total_contact_duration_s: f64 = windows.iter().map(|w| w.duration_s()).sum();
        legs_summary.push(json!({
            "leg_index": leg_index,
            "kind": kind,
            "direction": lowered_leg.direction(),
            "contact_count": windows.len(),
            "total_contact_duration_s": total_contact_duration_s,
        }));
    }
    let path_total_contact_duration_s: f64 = result
        .end_to_end_windows
        .iter()
        .map(|w| w.duration_s())
        .sum();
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
    Ok(OperationOutput::single(json))
}
