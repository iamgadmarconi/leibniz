//! Station and relay contact execution.

use native_core::comms::{LinkHardwareEnd, LinkHardwareSpec, RelayPathDefinition};

use super::{lowering::*, output::*, validation::*, *};

pub(super) fn validate_mode_exclusivity(dto: &CommsContactsDto) -> Result<(), CliError> {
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
pub(super) fn validate_relay_v1_rejections(dto: &CommsContactsDto) -> Result<(), CliError> {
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
pub(super) fn validate_relay_structure(relay: &RelayDto) -> Result<(), CliError> {
    CommsInputBudget
        .validate_relay_path_shape(relay.legs.len(), relay.transponders.len())
        .map_err(|error| CliError::from(error).at("/spec/relay"))?;
    native_core::analysis::budget::validate_occluder_count(relay.occluders.len())
        .map_err(|error| CliError::from(error).at("/spec/relay/occluders"))?;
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
pub(super) fn relay_end_kind(end: &RelayEndDto) -> &'static str {
    match end {
        RelayEndDto::Ground { .. } => "ground",
        RelayEndDto::Relay => "relay",
        RelayEndDto::User => "user",
    }
}

/// Structural end-kind sanity (validate-time mirror of the core
/// `RelayPath` junction rules, which need built `LinkSpec`s): no
/// ground-to-ground leg, and at junction `i` leg `i`'s receive end and
/// leg `i + 1`'s transmit end must be the SAME non-ground end kind (the
/// junction spacecraft).
pub(super) fn validate_relay_junctions(relay: &RelayDto) -> Result<(), CliError> {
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
pub(super) fn resolve_relay_ground_ends(
    relay: &RelayDto,
    terminals: &[GroundTerminalSpec],
) -> Result<(), CliError> {
    for (i, leg) in relay.legs.iter().enumerate() {
        for (end, side) in [(&leg.tx, "tx"), (&leg.rx, "rx")] {
            if let RelayEndDto::Ground { station_id } = end
                && !terminals.iter().any(|t| t.station().id() == station_id)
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
pub(super) fn relay_has_user_end(relay: &RelayDto) -> bool {
    relay
        .legs
        .iter()
        .any(|leg| matches!(leg.tx, RelayEndDto::User) || matches!(leg.rx, RelayEndDto::User))
}

fn configured_extra_constraint_work(
    constraints: &[AccessConstraintDto],
) -> Result<usize, CliError> {
    constraints.iter().try_fold(0usize, |total, constraint| {
        let leaves = match constraint {
            AccessConstraintDto::Occlusion { bodies, .. } => bodies.len().max(1),
            AccessConstraintDto::Range { .. }
            | AccessConstraintDto::Elevation { .. }
            | AccessConstraintDto::LineOfSight { .. } => 1,
        };
        total.checked_add(leaves).ok_or_else(|| {
            CliError::validation("contact constraint-work arithmetic overflow")
                .at("/spec/extra_constraints")
        })
    })
}

/// A `user` leg end requires BOTH `user_propagation` and `user_comms`.
pub(super) fn validate_relay_user_blocks(relay: &RelayDto) -> Result<(), CliError> {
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

/// Canonicalize relay occluder body keys. Catalog membership is a runtime
/// dependency and is checked against the caller's context by the run path and
/// the core relay service.
pub(super) fn relay_occluders_into_core(
    occluders: &[String],
) -> Result<Vec<BodyRegistryKey>, CliError> {
    native_core::analysis::budget::validate_occluder_count(occluders.len())
        .map_err(|error| CliError::from(error).at("/spec/relay/occluders"))?;
    let ids: Vec<BodyRegistryKey> = occluders
        .iter()
        .enumerate()
        .map(|(i, name)| {
            BodyRegistryKey::new(name.clone())
                .map_err(|e| CliError::from(e).at(&format!("/spec/relay/occluders/{i}")))
        })
        .collect::<Result<_, _>>()?;
    Ok(ids)
}

/// Relay endpoint after transport parsing. Ground ids have already resolved
/// against the lowered terminal set.
enum LoweredRelayEnd {
    Ground { station_id: String },
    Relay,
    User,
}

impl From<RelayEndDto> for LoweredRelayEnd {
    fn from(end: RelayEndDto) -> Self {
        match end {
            RelayEndDto::Ground { station_id } => Self::Ground { station_id },
            RelayEndDto::Relay => Self::Relay,
            RelayEndDto::User => Self::User,
        }
    }
}

impl LoweredRelayEnd {
    fn descriptor(&self) -> String {
        match self {
            Self::Ground { station_id } => format!("ground:{station_id}"),
            Self::Relay => "relay".to_string(),
            Self::User => "user".to_string(),
        }
    }

    fn is_ground(&self) -> bool {
        matches!(self, Self::Ground { .. })
    }

    fn is_user(&self) -> bool {
        matches!(self, Self::User)
    }

    fn is_relay(&self) -> bool {
        matches!(self, Self::Relay)
    }
}

/// One structurally lowered relay leg. Output mapping consumes these domain
/// descriptors rather than reaching back into transport DTOs.
pub(super) struct LoweredRelayLeg {
    tx: LoweredRelayEnd,
    rx: LoweredRelayEnd,
    transmitter: String,
    receiver: String,
}

impl From<RelayLegDto> for LoweredRelayLeg {
    fn from(leg: RelayLegDto) -> Self {
        Self {
            tx: leg.tx.into(),
            rx: leg.rx.into(),
            transmitter: leg.transmitter,
            receiver: leg.receiver,
        }
    }
}

impl LoweredRelayLeg {
    pub(super) fn tx_descriptor(&self) -> String {
        self.tx.descriptor()
    }

    pub(super) fn rx_descriptor(&self) -> String {
        self.rx.descriptor()
    }

    pub(super) fn direction(&self) -> &'static str {
        match (self.tx.is_ground(), self.rx.is_ground()) {
            (true, false) => LinkDirection::Uplink.as_str(),
            (false, true) => LinkDirection::Downlink.as_str(),
            (false, false) => LinkDirection::Crosslink.as_str(),
            (true, true) => "invalid",
        }
    }
}

fn relay_hardware_end<'a>(
    end: &LoweredRelayEnd,
    leg_index: usize,
    side: &str,
    terminals: &'a [GroundTerminalSpec],
    relay_comms: &'a CommsSubsystem,
    user_comms: Option<&'a CommsSubsystem>,
) -> Result<LinkHardwareEnd<'a>, CliError> {
    match end {
        LoweredRelayEnd::Ground { station_id } => terminals
            .iter()
            .find(|terminal| terminal.station().id() == station_id)
            .map(LinkHardwareEnd::Ground)
            .ok_or_else(|| {
                CliError::validation(format!(
                    "relay leg {leg_index} {side} ground end station_id '{station_id}' does not \
                     match any ground terminal"
                ))
                .at(&format!("/spec/relay/legs/{leg_index}/{side}"))
            }),
        LoweredRelayEnd::Relay => Ok(LinkHardwareEnd::Spacecraft(relay_comms)),
        LoweredRelayEnd::User => user_comms.map(LinkHardwareEnd::Spacecraft).ok_or_else(|| {
            CliError::validation("a relay leg references the user end, so user_comms is required")
                .at("/spec/relay/user_comms")
        }),
    }
}

/// Validate the complete deterministic relay definition before either relay
/// or user propagation is executed. `RelayPath` delegates to the same core
/// abstraction, so structural and executable validation cannot drift.
fn validate_relay_path_definition(
    legs: &[LoweredRelayLeg],
    transponders: &[String],
    terminals: &[GroundTerminalSpec],
    relay_comms: &CommsSubsystem,
    user_comms: Option<&CommsSubsystem>,
    bit_rate_bps: f64,
    required_ebn0_db: f64,
    rf_propagation: RfPropagationConfig,
) -> Result<(), CliError> {
    let mut definitions = Vec::with_capacity(legs.len());
    for (leg_index, leg) in legs.iter().enumerate() {
        let tx = relay_hardware_end(&leg.tx, leg_index, "tx", terminals, relay_comms, user_comms)?;
        let rx = relay_hardware_end(&leg.rx, leg_index, "rx", terminals, relay_comms, user_comms)?;
        definitions.push(LinkHardwareSpec {
            tx,
            transmitter: &leg.transmitter,
            rx,
            receiver: &leg.receiver,
            bit_rate_bps,
            required_ebn0_db,
            rf_propagation: if leg.tx.is_ground() || leg.rx.is_ground() {
                rf_propagation
            } else {
                RfPropagationConfig::FreeSpaceOnly
            },
            modem: None,
        });
    }

    RelayPathDefinition::new(
        definitions,
        transponders.iter().map(String::as_str).collect(),
    )
    .map(drop)
    .map_err(|error| CliError::from(error).at("/spec/relay"))
}

/// Fully lowered direct-to-ground contact request.
pub(super) struct LoweredStationContacts {
    batch_shape: ContactBatchShape,
    propagation: LoweredAnalysisSimulation,
    terminals: Vec<GroundTerminalSpec>,
    spacecraft_comms: CommsSubsystem,
    link: LoweredLinkSelection,
    rf_propagation: RfPropagationConfig,
    modem: Option<ModemConfig>,
    central_mu_km3_s2: Option<f64>,
    tracking_limits: Option<TrackingLimits>,
    closure_threshold_db: f64,
    extra_constraints: Vec<LoweredAccessConstraint>,
    time_span_et_s: Option<[f64; 2]>,
    sample_step_s: f64,
    access_config: AccessConfig,
    attitude: Option<Arc<dyn AttitudeSource>>,
}

/// Fully lowered relay contact request. User truth is retained as an optional
/// lowered simulation and only executed when a leg actually references it.
pub(super) struct LoweredRelayContacts {
    propagation: LoweredAnalysisSimulation,
    terminals: Vec<GroundTerminalSpec>,
    relay_comms: CommsSubsystem,
    legs: Vec<LoweredRelayLeg>,
    transponders: Vec<String>,
    bit_rate_bps: f64,
    required_ebn0_db: f64,
    occluders: Vec<BodyRegistryKey>,
    skimming_altitude_km: f64,
    user_propagation: Option<LoweredAnalysisSimulation>,
    user_comms: Option<CommsSubsystem>,
    rf_propagation: RfPropagationConfig,
    central_mu_km3_s2: Option<f64>,
    closure_threshold_db: f64,
    time_span_et_s: Option<[f64; 2]>,
    sample_step_s: f64,
    access_config: AccessConfig,
}

/// Domain request selected by the mutually exclusive station/relay transport
/// shape. Both static validation and execution construct this exact enum.
pub(super) enum LoweredCommsContacts {
    Station(LoweredStationContacts),
    Relay(LoweredRelayContacts),
}

fn lower_station_contacts(
    dto: CommsContactsDto,
    link: LinkSelectionDto,
) -> Result<LoweredCommsContacts, CliError> {
    let extra_constraint_work = configured_extra_constraint_work(&dto.extra_constraints)?;
    CommsInputBudget
        .validate_contact_extra_constraints(dto.extra_constraints.len(), extra_constraint_work)
        .map_err(|error| CliError::from(error).at("/spec/extra_constraints"))?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    let service_runs_per_terminal = if dto.attitude.is_some() { 2 } else { 1 };
    let mut batch_shape = ContactBatchShape::new(1, dto.ground_terminals.len())
        .map_err(|error| CliError::from(error).at("/spec/ground_terminals"))?;
    if let Some([start, end]) = dto.time_span_et_s {
        batch_shape = batch_shape
            .with_sample_work((start, end), dto.sample_step_s, service_runs_per_terminal)
            .map_err(|error| CliError::from(error).at("/spec/ground_terminals"))?;
    }
    let spacecraft_comms =
        comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
    let terminals = dto
        .ground_terminals
        .into_iter()
        .enumerate()
        .map(|(i, terminal)| {
            ground_terminal_into_core(terminal, &format!("/spec/ground_terminals/{i}"))
        })
        .collect::<Result<Vec<_>, _>>()?;
    validate_unique_station_ids(&terminals)?;
    let link = LoweredLinkSelection::new(link)?;
    let direction = link.direction();
    validate_contact_link_ends(&link, direction, &terminals, &spacecraft_comms)?;
    validate_closure_threshold(dto.closure_threshold_db)?;
    let rf_propagation = validate_rf_propagation(dto.rf_propagation)?;
    validate_direction_carrier(
        &rf_propagation,
        direction,
        link.transmitter(),
        &[&spacecraft_comms],
        &terminals,
        "comms-contacts",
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
    let tracking_limits = dto
        .tracking_limits
        .map(tracking_limits_into_core)
        .transpose()?;
    let attitude = dto
        .attitude
        .map(|attitude| attitude_into_core(attitude, "/spec/attitude"))
        .transpose()?;
    let extra_constraints = dto
        .extra_constraints
        .into_iter()
        .enumerate()
        .map(|(i, constraint)| {
            lower_access_constraint(constraint, &format!("/spec/extra_constraints/{i}"))
        })
        .collect::<Result<_, _>>()?;
    let access_config = access_config_into_core(dto.config, "/spec/config")?;
    let propagation = analysis_simulation_into_core(dto.propagation, "/spec/propagation")?;

    Ok(LoweredCommsContacts::Station(LoweredStationContacts {
        batch_shape,
        propagation,
        terminals,
        spacecraft_comms,
        link,
        rf_propagation,
        modem,
        central_mu_km3_s2: dto.central_mu_km3_s2,
        tracking_limits,
        closure_threshold_db: dto.closure_threshold_db,
        extra_constraints,
        time_span_et_s: dto.time_span_et_s,
        sample_step_s: dto.sample_step_s,
        access_config,
        attitude,
    }))
}

fn lower_relay_contacts(mut dto: CommsContactsDto) -> Result<LoweredCommsContacts, CliError> {
    let mut relay = dto
        .relay
        .take()
        .ok_or_else(|| CliError::validation("relay block is required in relay mode").at("/spec"))?;
    validate_relay_v1_rejections(&dto)?;
    validate_relay_structure(&relay)?;
    validate_relay_junctions(&relay)?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    if let Some([start, end]) = dto.time_span_et_s {
        let sample_grid = SampleGrid::new((start, end), dto.sample_step_s)
            .map_err(|error| CliError::from(error).at("/spec/time_span_et_s"))?;
        let crosslink_leg_count = relay
            .legs
            .iter()
            .filter(|leg| {
                !matches!(leg.tx, RelayEndDto::Ground { .. })
                    && !matches!(leg.rx, RelayEndDto::Ground { .. })
            })
            .count();
        CommsInputBudget
            .validate_relay_execution(
                relay.legs.len(),
                crosslink_leg_count,
                relay.occluders.len(),
                sample_grid.sample_count(),
            )
            .map_err(|error| CliError::from(error).at("/spec/relay"))?;
    }
    let terminals = dto
        .ground_terminals
        .into_iter()
        .enumerate()
        .map(|(i, terminal)| {
            ground_terminal_into_core(terminal, &format!("/spec/ground_terminals/{i}"))
        })
        .collect::<Result<Vec<_>, _>>()?;
    validate_unique_station_ids(&terminals)?;
    let relay_comms = comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
    resolve_relay_ground_ends(&relay, &terminals)?;
    validate_relay_user_blocks(&relay)?;
    let occluders = relay_occluders_into_core(&relay.occluders)?;
    if !relay.skimming_altitude_km.is_finite() || relay.skimming_altitude_km < 0.0 {
        return Err(CliError::validation(format!(
            "relay request skimming_altitude_km must be finite and >= 0, got {}",
            relay.skimming_altitude_km
        ))
        .at("/spec/relay/skimming_altitude_km"));
    }
    validate_link_rate_numbers(
        "relay",
        relay.bit_rate_bps,
        relay.required_ebn0_db,
        "/spec/relay",
    )?;
    validate_closure_threshold(dto.closure_threshold_db)?;
    let rf_propagation = validate_rf_propagation(dto.rf_propagation)?;
    if let Some(mu_km3_s2) = dto.central_mu_km3_s2 {
        validate_explicit_central_mu(mu_km3_s2)?;
    }
    let user_comms = relay
        .user_comms
        .take()
        .map(|comms| comms_subsystem_into_core(comms, "/spec/relay/user_comms"))
        .transpose()?;
    let legs: Vec<LoweredRelayLeg> = std::mem::take(&mut relay.legs)
        .into_iter()
        .map(Into::into)
        .collect();
    validate_relay_path_definition(
        &legs,
        &relay.transponders,
        &terminals,
        &relay_comms,
        user_comms.as_ref(),
        relay.bit_rate_bps,
        relay.required_ebn0_db,
        rf_propagation,
    )?;
    let user_propagation = relay
        .user_propagation
        .take()
        .map(|propagation| {
            analysis_simulation_into_core(propagation, "/spec/relay/user_propagation")
        })
        .transpose()?;
    let access_config = access_config_into_core(dto.config, "/spec/config")?;
    let propagation = analysis_simulation_into_core(dto.propagation, "/spec/propagation")?;

    Ok(LoweredCommsContacts::Relay(LoweredRelayContacts {
        propagation,
        terminals,
        relay_comms,
        legs,
        transponders: relay.transponders,
        bit_rate_bps: relay.bit_rate_bps,
        required_ebn0_db: relay.required_ebn0_db,
        occluders,
        skimming_altitude_km: relay.skimming_altitude_km,
        user_propagation,
        user_comms,
        rf_propagation,
        central_mu_km3_s2: dto.central_mu_km3_s2,
        closure_threshold_db: dto.closure_threshold_db,
        time_span_et_s: dto.time_span_et_s,
        sample_step_s: dto.sample_step_s,
        access_config,
    }))
}

/// Lower a contacts transport request once, selecting station or relay mode.
pub(super) fn lower_comms_contacts(
    mut dto: CommsContactsDto,
) -> Result<LoweredCommsContacts, CliError> {
    validate_mode_exclusivity(&dto)?;
    validate_relay_attitude_rejection(&dto)?;
    if dto.relay.is_some() {
        lower_relay_contacts(dto)
    } else {
        let link = dto.link.take().ok_or_else(|| {
            CliError::validation("provide exactly one of link or relay").at("/spec")
        })?;
        lower_station_contacts(dto, link)
    }
}

/// Lower one relay leg end onto a core [`LinkEnd`]: `Ground` clones the
/// matched terminal, `Relay` the relay trajectory/chain, `User` the user
/// pair. The ground/user resolutions were checked up front
/// ([`resolve_relay_ground_ends`] / [`validate_relay_user_blocks`]);
/// failures here are defensive.
fn relay_end_into_core(
    end: &LoweredRelayEnd,
    leg_index: usize,
    side: &str,
    terminals: &[GroundTerminalSpec],
    relay_trajectory: &Trajectory,
    relay_comms: &CommsSubsystem,
    user: Option<&(Trajectory, CommsSubsystem)>,
) -> Result<LinkEnd, CliError> {
    match end {
        LoweredRelayEnd::Ground { station_id } => {
            let terminal = terminals
                .iter()
                .find(|t| t.station().id() == station_id)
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
        LoweredRelayEnd::Relay => Ok(LinkEnd::SpacecraftAntenna {
            trajectory: relay_trajectory.clone(),
            comms: relay_comms.clone(),
        }),
        LoweredRelayEnd::User => {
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

/// Execute an already-lowered relay request. The only preparation left here
/// is context-dependent body resolution and trace-dependent `LinkEnd`
/// assembly; no transport or simulation lowering is repeated.
fn run_lowered_relay_contacts(
    mut lowered: LoweredRelayContacts,
    ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    OcclusionConstraint::validate_bodies_in(&lowered.occluders, &ctx)
        .map_err(|e| CliError::from(e).at("/spec/relay/occluders"))?;
    let (relay_trajectory, scenario) =
        run_lowered_simulation_trajectory(lowered.propagation, "/spec/propagation", ctx.clone())?;
    let central = scenario.central_body().cloned();
    drop(scenario);
    let central_mu_km3_s2 = resolve_central_mu(
        lowered.central_mu_km3_s2,
        central.as_ref().map(BodyRegistryKey::as_str),
        &ctx,
    )?;

    let has_user_end = lowered
        .legs
        .iter()
        .any(|leg| leg.tx.is_user() || leg.rx.is_user());
    let has_relay_end = lowered
        .legs
        .iter()
        .any(|leg| leg.tx.is_relay() || leg.rx.is_relay());
    let user: Option<(Trajectory, CommsSubsystem)> = if has_user_end {
        let user_propagation = lowered.user_propagation.take().ok_or_else(|| {
            CliError::validation("user_propagation is required").at("/spec/relay/user_propagation")
        })?;
        let (user_trajectory, user_scenario) = run_lowered_simulation_trajectory(
            user_propagation,
            "/spec/relay/user_propagation",
            ctx.clone(),
        )?;
        drop(user_scenario);
        let user_comms = lowered.user_comms.take().ok_or_else(|| {
            CliError::validation("user_comms is required").at("/spec/relay/user_comms")
        })?;
        Some((user_trajectory, user_comms))
    } else {
        None
    };

    let time_span = match lowered.time_span_et_s {
        Some([start, end]) => (start, end),
        None => {
            let mut span: Option<(f64, f64)> = None;
            let mut fold = |candidate: (f64, f64)| {
                span = Some(match span {
                    None => candidate,
                    Some((start, end)) => (start.max(candidate.0), end.min(candidate.1)),
                });
            };
            if has_relay_end {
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

    let mut leg_specs: Vec<LinkSpec> = Vec::with_capacity(lowered.legs.len());
    for (i, leg) in lowered.legs.iter().enumerate() {
        let tx = relay_end_into_core(
            &leg.tx,
            i,
            "tx",
            &lowered.terminals,
            &relay_trajectory,
            &lowered.relay_comms,
            user.as_ref(),
        )?;
        let rx = relay_end_into_core(
            &leg.rx,
            i,
            "rx",
            &lowered.terminals,
            &relay_trajectory,
            &lowered.relay_comms,
            user.as_ref(),
        )?;
        let ground_ended = leg.tx.is_ground() || leg.rx.is_ground();
        leg_specs.push(LinkSpec {
            tx,
            transmitter: leg.transmitter.clone(),
            rx,
            receiver: leg.receiver.clone(),
            bit_rate_bps: lowered.bit_rate_bps,
            required_ebn0_db: lowered.required_ebn0_db,
            rf_propagation: if ground_ended {
                lowered.rf_propagation
            } else {
                RfPropagationConfig::FreeSpaceOnly
            },
            modem: None,
        });
    }

    let path = RelayPath::new(leg_specs, lowered.transponders)
        .map_err(|e| CliError::from(e).at("/spec/relay"))?;
    let request = RelayContactRequest {
        path,
        occluders: lowered.occluders,
        skimming_altitude_km: lowered.skimming_altitude_km,
        closure_threshold_db: lowered.closure_threshold_db,
        time_span,
        sample_step_s: lowered.sample_step_s,
        central_mu_km3_s2,
        access_config: lowered.access_config,
    };
    let result = RelayContactService::compute(request, ctx).map_err(CliError::from)?;
    build_relay_contacts_output(&lowered.legs, &result, projection)
}

fn run_lowered_station_contacts(
    lowered: LoweredStationContacts,
    ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let LoweredStationContacts {
        batch_shape,
        propagation,
        terminals,
        spacecraft_comms,
        link,
        rf_propagation,
        modem,
        central_mu_km3_s2,
        tracking_limits,
        closure_threshold_db,
        extra_constraints,
        time_span_et_s,
        sample_step_s,
        access_config,
        attitude,
    } = lowered;
    check_terminal_blockers(&terminals, &extra_constraints, &ctx)?;
    let direction = link.direction();
    let modem_enabled = modem.is_some();
    let tracking_limits_enabled = tracking_limits.is_some();
    let attitude_enabled = attitude.is_some();
    let edge_tol_s = access_config.brent_tol_s;

    let (trajectory, scenario) =
        run_lowered_simulation_trajectory(propagation, "/spec/propagation", ctx.clone())?;
    // Preserve the central body for C4 μ resolution. Access constraints use
    // the trajectory provider's exact output frame instead of a body default.
    let central = scenario.central_body().cloned();
    drop(scenario);
    let source_frame = StateProvider::frame(&trajectory);
    let central_mu_km3_s2 = resolve_central_mu(
        central_mu_km3_s2,
        central.as_ref().map(BodyRegistryKey::as_str),
        &ctx,
    )?;
    let time_span = match time_span_et_s {
        Some([start, end]) => (start, end),
        None => absolute_trajectory_span(&trajectory)?,
    };
    batch_shape
        .with_sample_work(
            time_span,
            sample_step_s,
            if attitude_enabled { 2 } else { 1 },
        )
        .map_err(|error| CliError::from(error).at("/spec/ground_terminals"))?;

    let owned_constraints: Vec<Box<dyn AccessConstraint>> = extra_constraints
        .into_iter()
        .enumerate()
        .map(|(i, constraint)| {
            resolve_lowered_constraint_into_core(
                constraint,
                Some(&source_frame),
                &format!("/spec/extra_constraints/{i}"),
                &ctx,
            )
        })
        .collect::<Result<_, _>>()?;
    let constraint_refs: Vec<&dyn AccessConstraint> =
        owned_constraints.iter().map(|c| c.as_ref()).collect();

    let mut station_results: Vec<StationContactData> = Vec::with_capacity(terminals.len());
    for terminal in terminals {
        let station_id = terminal.station().id().to_owned();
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
                    LinkDirection::Downlink => spacecraft_comms.transmitter(link.transmitter()),
                    LinkDirection::Uplink => terminal.transmitter(link.transmitter()),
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
                        link.transmitter()
                    ))
                    .at("/spec/link/transmitter")
                })?;
                Some(
                    DopplerTrackableConstraint::new(frequency_hz, limits)
                        .map_err(|e| CliError::from(e).at("/spec/tracking_limits"))?
                        .with_central_mu(central_mu_km3_s2)
                        .map_err(|e| CliError::from(e).at("/spec/central_mu_km3_s2"))?
                        .with_station_body(terminal.station().body_name().clone()),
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
                transmitter: link.transmitter().to_string(),
                receiver: link.receiver().to_string(),
                bit_rate_bps: link.bit_rate_bps(),
                required_ebn0_db: link.required_ebn0_db(),
                time_span,
                sample_step_s,
                // `RfPropagationConfig` is `Copy`: the one lowered config is
                // shared by every per-terminal request.
                rf_propagation,
                central_mu_km3_s2,
                modem: modem.clone(),
            },
            closure_threshold_db,
            access_config: access_config.clone(),
            // The GEOMETRIC ideal-pointing baseline; the C9 achieved run
            // below overrides this with a clone of the shared source.
            attitude: None,
        };
        match &attitude {
            // No attitude block: the single ideal-pointing run (the exact
            // C1-C8 behavior, regression-locked).
            None => {
                let result = ContactService::compute(request, &per_terminal_refs, ctx.clone())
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
                let geometric =
                    ContactService::compute(request.clone(), &per_terminal_refs, ctx.clone())
                        .map_err(CliError::from)?;
                let mut achieved_request = request;
                achieved_request.attitude = Some(Arc::clone(source));
                let achieved =
                    ContactService::compute(achieved_request, &per_terminal_refs, ctx.clone())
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
        projection,
    )
}

/// Deserialize once, lower once, then execute analysis over completed
/// canonical simulation traces.
pub fn run_comms_contacts(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
) -> Result<OperationOutput, CliError> {
    run_comms_contacts_with_projection(spec, ctx, _backend, OutputProjection::CanonicalJson)
}

pub(super) fn run_comms_contacts_with_projection(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let dto: CommsContactsDto = deserialize_spec(spec)?;
    match lower_comms_contacts(dto)? {
        LoweredCommsContacts::Station(lowered) => {
            run_lowered_station_contacts(lowered, ctx, projection)
        }
        LoweredCommsContacts::Relay(lowered) => {
            run_lowered_relay_contacts(lowered, ctx, projection)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nested_extra_constraint_work_is_preflighted_before_lowering() {
        let at_limit = vec![AccessConstraintDto::Occlusion {
            bodies: vec!["earth".to_string(); native_core::comms::MAX_CONTACT_EXTRA_CONSTRAINTS],
            skimming_altitude_km: 0.0,
        }];
        let work = configured_extra_constraint_work(&at_limit).expect("representable work");
        CommsInputBudget
            .validate_contact_extra_constraints(at_limit.len(), work)
            .expect("constraint leaf limit should validate");

        let above_limit = vec![AccessConstraintDto::Occlusion {
            bodies: vec![
                "earth".to_string();
                native_core::comms::MAX_CONTACT_EXTRA_CONSTRAINTS + 1
            ],
            skimming_altitude_km: 0.0,
        }];
        let work = configured_extra_constraint_work(&above_limit).expect("representable work");
        let error = CommsInputBudget
            .validate_contact_extra_constraints(above_limit.len(), work)
            .expect_err("constraint leaf limit + 1 must fail before lowering");
        assert!(error.to_string().contains("leaf-evaluation count"));
    }
}
