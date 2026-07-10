//! Comms schedule lowering, execution, output, and structural validation.

use super::{lowering::*, validation::*, *};

pub(super) fn validate_schedule_spacecraft_entries(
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
pub(super) fn validate_contact_floor(
    label: &str,
    floor: Option<f64>,
    path: &str,
) -> Result<(), CliError> {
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
pub(super) fn validate_trim_floor(trim_min_contact_s: Option<f64>) -> Result<(), CliError> {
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
    link: &LoweredLinkSelection,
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

/// One structurally lowered constellation spacecraft. The propagation block
/// is already a validated unified-simulation request; execution cannot lower
/// its transport DTO again.
struct LoweredScheduleSpacecraft {
    id: String,
    priority: f64,
    propagation: LoweredAnalysisSimulation,
    comms: CommsSubsystem,
}

/// The structurally lowered `comms-schedule` inputs: everything the
/// Context-free chain shared by `validate` and `run` produces (no
/// propagation, no contact batch, no scheduling).
pub(super) struct LoweredCommsSchedule {
    batch_shape: ContactBatchShape,
    spacecraft: Vec<LoweredScheduleSpacecraft>,
    central_body: Option<String>,
    terminals: Vec<GroundTerminalSpec>,
    link: LoweredLinkSelection,
    rf_propagation: RfPropagationConfig,
    modem: Option<ModemConfig>,
    central_mu_km3_s2: Option<f64>,
    closure_threshold_db: f64,
    time_span_et_s: Option<[f64; 2]>,
    sample_step_s: f64,
    access_config: AccessConfig,
    trim_min_contact_s: Option<f64>,
}

fn shared_schedule_central_body(
    spacecraft: &[LoweredScheduleSpacecraft],
) -> Result<Option<String>, CliError> {
    let describe = |central: &Option<String>| {
        central.clone().map_or_else(
            || "no central body".to_string(),
            |body| format!("central body '{body}'"),
        )
    };
    let Some(first) = spacecraft.first() else {
        return Err(
            CliError::validation("comms-schedule requires at least one spacecraft")
                .at("/spec/spacecraft"),
        );
    };
    let first_central = first
        .propagation
        .scenario()
        .central_body()
        .map(|body| body.as_str().to_string());
    for spacecraft in spacecraft.iter().skip(1) {
        let central = spacecraft
            .propagation
            .scenario()
            .central_body()
            .map(|body| body.as_str().to_string());
        if central != first_central {
            return Err(CliError::validation(format!(
                "comms-schedule requires every spacecraft scenario to share one central body: \
                 spacecraft '{}' has {}, but spacecraft '{}' has {}",
                first.id,
                describe(&first_central),
                spacecraft.id,
                describe(&central)
            ))
            .at("/spec/spacecraft"));
        }
    }
    Ok(first_central)
}

/// The shared Context-free structural chain of `comms-schedule` (both
/// the `validate` surface and the front of `run`): spacecraft-list
/// checks, the structural contact-batch cap (spacecraft count times
/// terminal count is exactly the batch item count, so the core
/// the shared contact-batch limit is enforced here — `validate` and `run`
/// both reject an oversized product BEFORE any propagation), terminal
/// lowering (including the C8 capacity fields) with unique station ids,
/// the shared numeric checks, the trimming floor, per-spacecraft
/// RF-chain lowering, per-pair link-end resolution, and the modem/RF
/// lowering with the carrier cross-check exactly as `validate` does for
/// `comms-contacts`.
pub(super) fn lower_comms_schedule(
    dto: CommsScheduleDto,
) -> Result<LoweredCommsSchedule, CliError> {
    validate_schedule_spacecraft_entries(&dto.spacecraft)?;
    if dto.ground_terminals.is_empty() {
        return Err(
            CliError::validation("comms-schedule requires at least one ground terminal")
                .at("/spec/ground_terminals"),
        );
    }
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    // The shape is computable without Context or propagation, so reject an
    // oversized/overflowing Cartesian product before lowering any item.
    let mut batch_shape = ContactBatchShape::new(dto.spacecraft.len(), dto.ground_terminals.len())
        .map_err(|error| CliError::from(error).at("/spec/spacecraft"))?;
    if let Some([start, end]) = dto.time_span_et_s {
        batch_shape = batch_shape
            .with_sample_work((start, end), dto.sample_step_s, 1)
            .map_err(|error| CliError::from(error).at("/spec/spacecraft"))?;
    }
    let terminals: Vec<GroundTerminalSpec> = dto
        .ground_terminals
        .into_iter()
        .enumerate()
        .map(|(i, t)| ground_terminal_into_core(t, &format!("/spec/ground_terminals/{i}")))
        .collect::<Result<_, _>>()?;
    validate_unique_station_ids(&terminals)?;
    let link = LoweredLinkSelection::new(dto.link)?;
    let direction = link.direction();
    validate_closure_threshold(dto.closure_threshold_db)?;
    validate_trim_floor(dto.trim_min_contact_s)?;
    let spacecraft: Vec<LoweredScheduleSpacecraft> = dto
        .spacecraft
        .into_iter()
        .enumerate()
        .map(|(i, sc)| {
            let comms =
                comms_subsystem_into_core(sc.comms, &format!("/spec/spacecraft/{i}/comms"))?;
            let propagation = analysis_simulation_into_core(
                sc.propagation,
                &format!("/spec/spacecraft/{i}/propagation"),
            )?;
            Ok(LoweredScheduleSpacecraft {
                id: sc.id,
                priority: sc.priority,
                propagation,
                comms,
            })
        })
        .collect::<Result<_, CliError>>()?;
    let central_body = shared_schedule_central_body(&spacecraft)?;
    validate_schedule_link_ends(&link, direction, &terminals, &spacecraft)?;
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
        link.transmitter(),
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
    let access_config = access_config_into_core(dto.config, "/spec/config")?;
    Ok(LoweredCommsSchedule {
        batch_shape,
        spacecraft,
        central_body,
        terminals,
        link,
        rf_propagation,
        modem,
        central_mu_km3_s2: dto.central_mu_km3_s2,
        closure_threshold_db: dto.closure_threshold_db,
        time_span_et_s: dto.time_span_et_s,
        sample_step_s: dto.sample_step_s,
        access_config,
        trim_min_contact_s: dto.trim_min_contact_s,
    })
}

/// One propagated constellation spacecraft on the `run` path.
pub(super) struct PropagatedScheduleSpacecraft {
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

pub(super) fn scheduled_contact_row(contact: &ScheduledContact) -> ScheduledContactRowDto {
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

pub(super) fn rejected_opportunity_row(
    rejected: &RejectedOpportunity,
) -> RejectedOpportunityRowDto {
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
pub(super) fn build_comms_schedule_output(
    spacecraft_count: usize,
    station_count: usize,
    schedule: &Schedule,
    metrics: &ScheduleMetrics,
    time_span: (f64, f64),
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    if projection == OutputProjection::NdjsonRows {
        let rows = schedule
            .contacts
            .iter()
            .map(|contact| {
                serde_json::to_value(scheduled_contact_row(contact)).map_err(CliError::from)
            })
            .chain(schedule.rejected.iter().map(|rejected| {
                serde_json::to_value(rejected_opportunity_row(rejected)).map_err(CliError::from)
            }))
            .collect::<Result<Vec<_>, _>>()?;
        return Ok(OperationOutput::row_stream(true, rows));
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
    Ok(OperationOutput::single(json))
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
pub(super) fn run_comms_schedule_with_projection(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let dto: CommsScheduleDto = deserialize_spec(spec)?;
    let lowered = lower_comms_schedule(dto)?;
    let direction = lowered.link.direction();

    let mut propagated: Vec<PropagatedScheduleSpacecraft> =
        Vec::with_capacity(lowered.spacecraft.len());
    for (i, sc) in lowered.spacecraft.into_iter().enumerate() {
        let (trajectory, scenario) = run_lowered_simulation_trajectory(
            sc.propagation,
            &format!("/spec/spacecraft/{i}/propagation"),
            ctx.clone(),
        )?;
        drop(scenario);
        propagated.push(PropagatedScheduleSpacecraft {
            id: sc.id,
            priority: sc.priority,
            comms: sc.comms,
            trajectory,
        });
    }
    let central_mu_km3_s2 = resolve_central_mu(
        lowered.central_mu_km3_s2,
        lowered.central_body.as_deref(),
        &ctx,
    )?;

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
    lowered
        .batch_shape
        .with_sample_work(time_span, lowered.sample_step_s, 1)
        .map_err(|error| CliError::from(error).at("/spec/spacecraft"))?;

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
                        direction,
                        transmitter: lowered.link.transmitter().to_string(),
                        receiver: lowered.link.receiver().to_string(),
                        bit_rate_bps: lowered.link.bit_rate_bps(),
                        required_ebn0_db: lowered.link.required_ebn0_db(),
                        time_span,
                        sample_step_s: lowered.sample_step_s,
                        // `RfPropagationConfig` is `Copy`: the one lowered
                        // config is shared by every pair.
                        rf_propagation: lowered.rf_propagation,
                        central_mu_km3_s2,
                        modem: lowered.modem.clone(),
                    },
                    closure_threshold_db: lowered.closure_threshold_db,
                    access_config: lowered.access_config.clone(),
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
        projection,
    )
}
