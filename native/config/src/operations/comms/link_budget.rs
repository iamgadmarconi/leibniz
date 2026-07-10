//! Link-budget lowering and execution.

use super::{lowering::*, output::*, validation::*, *};

/// Context-free domain request shared by static validation and execution.
/// Transport DTOs never cross this boundary, and the simulation truth block
/// is lowered exactly once.
pub(super) struct LoweredCommsLinkBudget {
    propagation: LoweredAnalysisSimulation,
    terminal: GroundTerminalSpec,
    spacecraft_comms: CommsSubsystem,
    link: LoweredLinkSelection,
    rf_propagation: RfPropagationConfig,
    modem: Option<ModemConfig>,
    central_mu_km3_s2: Option<f64>,
    time_span_et_s: Option<[f64; 2]>,
    sample_step_s: f64,
}

/// Lower the complete link-budget request through the one structural path
/// used by both `validate` and `run`.
pub(super) fn lower_comms_link_budget(
    dto: CommsLinkBudgetDto,
) -> Result<LoweredCommsLinkBudget, CliError> {
    let terminal = ground_terminal_into_core(dto.ground_terminal, "/spec/ground_terminal")?;
    let spacecraft_comms =
        comms_subsystem_into_core(dto.spacecraft_comms, "/spec/spacecraft_comms")?;
    let link = LoweredLinkSelection::new(dto.link)?;
    let direction = link.direction();
    validate_link_ends(&link, direction, &terminal, &spacecraft_comms)?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    let rf_propagation = validate_rf_propagation(dto.rf_propagation)?;
    validate_direction_carrier(
        &rf_propagation,
        direction,
        link.transmitter(),
        &[&spacecraft_comms],
        std::slice::from_ref(&terminal),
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
    let propagation = analysis_simulation_into_core(dto.propagation, "/spec/propagation")?;

    Ok(LoweredCommsLinkBudget {
        propagation,
        terminal,
        spacecraft_comms,
        link,
        rf_propagation,
        modem,
        central_mu_km3_s2: dto.central_mu_km3_s2,
        time_span_et_s: dto.time_span_et_s,
        sample_step_s: dto.sample_step_s,
    })
}

pub fn run_comms_link_budget(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
) -> Result<OperationOutput, CliError> {
    run_comms_link_budget_with_projection(spec, ctx, _backend, OutputProjection::CanonicalJson)
}

pub(super) fn run_comms_link_budget_with_projection(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let dto: CommsLinkBudgetDto = deserialize_spec(spec)?;
    let lowered = lower_comms_link_budget(dto)?;
    let modem_enabled = lowered.modem.is_some();
    let direction = lowered.link.direction();

    // The link budget needs the trajectory and — for the C4 central-mu
    // resolution — the scenario's central body name.
    let (trajectory, scenario) =
        run_lowered_simulation_trajectory(lowered.propagation, "/spec/propagation", ctx.clone())?;
    let central: Option<String> = scenario
        .central_body()
        .map(|body| body.as_str().to_string());
    drop(scenario);
    let central_mu_km3_s2 =
        resolve_central_mu(lowered.central_mu_km3_s2, central.as_deref(), &ctx)?;
    let time_span = match lowered.time_span_et_s {
        Some([start, end]) => (start, end),
        None => absolute_trajectory_span(&trajectory)?,
    };

    let request = LinkBudgetRequest {
        trajectory,
        terminal: lowered.terminal,
        spacecraft_comms: lowered.spacecraft_comms,
        direction,
        transmitter: lowered.link.transmitter().to_string(),
        receiver: lowered.link.receiver().to_string(),
        bit_rate_bps: lowered.link.bit_rate_bps(),
        required_ebn0_db: lowered.link.required_ebn0_db(),
        time_span,
        sample_step_s: lowered.sample_step_s,
        rf_propagation: lowered.rf_propagation,
        central_mu_km3_s2,
        modem: lowered.modem,
    };

    let series = LinkAnalysisService::compute(request, ctx).map_err(CliError::from)?;
    build_link_budget_output(direction, modem_enabled, &series, projection)
}
