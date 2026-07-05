//! Comms compute pyfunctions (C10 + N4): the five python-facing entry
//! points over the landed C0-C9 core comms surface and the N1-N4
//! store-and-forward network simulation.
//!
//! FROZEN conventions restated for every function here:
//! - dB discipline: all chain math in core `comms/link/units.rs`;
//! - margin sign: `margin_db = achieved - required`; the link closes iff
//!   `margin_db >= closure_threshold_db`; the access switching function
//!   is `g = closure_threshold_db - margin_db` (g below zero = access);
//! - link direction: uplink = ground to space, downlink = space to
//!   ground; every selection is unidirectional;
//! - Doppler sign: `f_rx = f_tx * (1 - range_rate/c)`, positive range
//!   rate = opening;
//! - throughput: `achieved_bits` integrates `rate * (1 - FER)` over
//!   scheduled INTERSECT link-closed intervals, protocol overhead as a
//!   single efficiency factor;
//! - time spans are absolute TDB `et` seconds past J2000;
//! - determinism: the scheduler and data-flow sim are fully
//!   deterministic (bit-identical replay is a test invariant).
//!
//! Every compute clones its inputs, then runs the core service inside
//! `py.detach` (GIL released) and maps `LeibnizError` via `to_py_err`.
//!
//! `simulate_comms_network` (N4) is the exception to the typed-DTO
//! pattern: requests are marshaled as JSON strings through the SINGLE
//! frozen transport schema (`leibniz_config::dto::comms::CommsNetworkDto`,
//! dispatched via the `simulate-comms-network` operation runner) — never
//! a parallel typed tree — so the CLI, Python, and the golden tests
//! share exactly one network config schema and python-vs-CLI parity is
//! bitwise by construction (the `assess_payload` precedent). serde stays
//! confined to `leibniz-config` and this bindings crate; `native-core`
//! never sees it.

use std::sync::Arc;

use native_core::{
    analysis::{access::AccessConstraint, adcs::AttitudeSource},
    comms::{
        ContactBatchItem, ContactBatchItemResult, ContactBatchService, ContactRequest,
        ContactResult, ContactScheduler, ContactService, DopplerTrackableConstraint,
        GreedyPriorityScheduler, LinkAnalysisService, LinkBudgetRequest, LinkDirection, Schedule,
        ScheduleMetrics, StationCapacity,
        simulation::{CommsSimulationRequest, CommsSimulationService, ContactSource},
    },
    environment::{bodies::global_body_registry, rf::RfPropagationConfig},
    runtime::errors::{LeibnizError, LeibnizResult},
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyModule, wrap_pyfunction};

/// Resolve the two-body `mu` for the analytic Doppler-rate acceleration,
/// matching the JSON transport's `resolve_central_mu` precedence so the
/// Python and CLI paths agree on an OMITTED value: an explicit
/// `central_mu_km3_s2` wins (finite and >= 0.0; 0.0 = force-free); else the
/// trajectory central body's registry `mu`; else 0.0 (force-free — the
/// Doppler-rate column then carries only the station-rotation term).
///
/// Defaulting the facade to `0.0` instead would make an omitted value an
/// implicit force-free request, diverging from the CLI/config path (which
/// resolves the central body's mu) for the same Earth-centered pass.
fn resolve_central_mu(explicit: Option<f64>, central_body: Option<&str>) -> PyResult<f64> {
    if let Some(mu) = explicit {
        if !mu.is_finite() || mu < 0.0 {
            return Err(PyValueError::new_err(format!(
                "central_mu_km3_s2 must be finite and >= 0.0 (0.0 = force-free), got {mu}"
            )));
        }
        return Ok(mu);
    }
    Ok(central_body
        .and_then(|name| global_body_registry().get(name))
        .map_or(0.0, |body| body.mu_km3_s2))
}

use crate::{
    support::{py_errors::to_py_err, time_span::absolute_time_span},
    types::{
        analysis::access::PyAccessConfig,
        comms::{
            modem::{Modem, TrackingLimits},
            power::PowerSubsystem,
            results::{
                CommsContactsResult, CommsLinkBudgetResult, CommsScheduleResult,
                CommsSimulationResult,
            },
            specs::{
                AttitudeTelemetry, CommsSubsystem, DataGeneration, GroundTerminal, LinkSelection,
                Recorder, RfPropagation, ScheduleSpacecraft,
            },
        },
        dynamics::trajectory::Trajectory,
        runtime::context::PyContext,
    },
};

/// Build one direction-resolved [`DopplerTrackableConstraint`] for a
/// terminal, mirroring the transport lowering in
/// `native/config/src/operations/comms.rs::run_comms_contacts`: the
/// carrier is the transmitting end's frequency (FROZEN direction
/// convention: downlink = the spacecraft transmitter, uplink = that
/// terminal's own transmitter), with the caller's central mu and the
/// terminal station's parent body.
fn doppler_constraint_for_terminal(
    limits: native_core::comms::TrackingLimits,
    direction: LinkDirection,
    transmitter: &str,
    spacecraft_comms: &native_core::mission::comms::CommsSubsystem,
    terminal: &native_core::comms::GroundTerminalSpec,
    central_mu_km3_s2: f64,
) -> LeibnizResult<DopplerTrackableConstraint> {
    let station_id = &terminal.station().id;
    let carrier = match direction {
        LinkDirection::Downlink => spacecraft_comms.transmitter(transmitter),
        LinkDirection::Uplink => terminal.transmitter(transmitter),
        // Unreachable through the python surface: `LinkSelection` only
        // parses 'uplink' and 'downlink' (the FROZEN direction set).
        LinkDirection::Crosslink => {
            return Err(LeibnizError::validation(
                "link direction must be 'uplink' or 'downlink'",
            ));
        }
    };
    let frequency_hz = carrier.map(|tx| tx.frequency_hz()).ok_or_else(|| {
        LeibnizError::validation(format!(
            "link transmitter '{transmitter}' does not resolve on the transmitting end for \
             station '{station_id}'"
        ))
    })?;
    Ok(DopplerTrackableConstraint::new(frequency_hz, limits)?
        .with_central_mu(central_mu_km3_s2)?
        .with_station_body(terminal.station().body_name.clone()))
}

/// Evaluate a static link budget over one pass (the C1/C3/C4 chain:
/// EIRP, path losses, G/T, C/N0, Eb/N0, margin).
///
/// FROZEN conventions: `margin_db = achieved - required`; the link
/// closes iff `margin_db >= closure_threshold_db`; uplink = ground to
/// space, downlink = space to ground (the selection is unidirectional);
/// Doppler `f_rx = f_tx * (1 - range_rate/c)` with positive range rate =
/// opening; `time_span` is absolute TDB `et` seconds past J2000 and
/// defaults to the trajectory span; `rf_propagation=None` selects the
/// free-space-only model (atmospheric term exactly 0.0); degrees at the
/// python boundary, radians in core.
#[pyfunction]
#[pyo3(signature = (trajectory, ground_terminal, spacecraft_comms, link, ctx, *, rf_propagation = None, modem = None, central_mu_km3_s2 = None, time_span = None, sample_step_s = 10.0))]
#[expect(
    clippy::too_many_arguments,
    reason = "frozen python signature: one keyword-only argument per optional model block"
)]
fn compute_comms_link_budget(
    py: Python<'_>,
    trajectory: &Trajectory,
    ground_terminal: &GroundTerminal,
    spacecraft_comms: &CommsSubsystem,
    link: &LinkSelection,
    ctx: &PyContext,
    rf_propagation: Option<RfPropagation>,
    modem: Option<Modem>,
    central_mu_km3_s2: Option<f64>,
    time_span: Option<(f64, f64)>,
    sample_step_s: f64,
) -> PyResult<CommsLinkBudgetResult> {
    let central_mu_km3_s2 = resolve_central_mu(
        central_mu_km3_s2,
        trajectory.inner.frame().origin.body_name(),
    )?;
    let trajectory = trajectory.inner.clone();
    let terminal = ground_terminal.spec.clone();
    let spacecraft_comms = spacecraft_comms.spec.clone();
    let link = link.clone();
    let rf_propagation = rf_propagation.map_or(RfPropagationConfig::FreeSpaceOnly, |r| r.inner);
    let modem = modem.map(|m| m.inner);
    let time_span = match time_span {
        Some(span) => span,
        None => absolute_time_span(&trajectory)?,
    };
    let ctx = ctx.inner;

    let series = py
        .detach(move || {
            let request = LinkBudgetRequest {
                trajectory,
                terminal,
                spacecraft_comms,
                direction: link.direction,
                transmitter: link.transmitter,
                receiver: link.receiver,
                bit_rate_bps: link.bit_rate_bps,
                required_ebn0_db: link.required_ebn0_db,
                time_span,
                sample_step_s,
                rf_propagation,
                central_mu_km3_s2,
                modem,
            };
            LinkAnalysisService::compute(request, ctx)
        })
        .map_err(to_py_err)?;
    Ok(CommsLinkBudgetResult::from_core(series))
}

/// Search RF-feasible contact windows against one or more ground
/// terminals, returning one `CommsContactsResult` per terminal in input
/// order.
///
/// Constraint stack (AND semantics): elevation mask AND link closure AND
/// — when `tracking_limits` is given — Doppler trackability at the
/// direction-resolved carrier. FROZEN conventions:
/// `margin_db = achieved - required`; the link closes iff
/// `margin_db >= closure_threshold_db`; the access switching function is
/// `g = closure_threshold_db - margin_db` (g below zero = access);
/// uplink = ground to space, downlink = space to ground; Doppler
/// `f_rx = f_tx * (1 - range_rate/c)`, positive range rate = opening;
/// `time_span` is absolute TDB `et` seconds and defaults to the
/// trajectory span. `attitude` drives the spacecraft antenna on the
/// direction-resolved pointed end (C9); `None` means ideal pointing.
#[pyfunction]
#[pyo3(signature = (trajectory, ground_terminals, spacecraft_comms, link, ctx, *, closure_threshold_db = 0.0, rf_propagation = None, modem = None, tracking_limits = None, central_mu_km3_s2 = None, attitude = None, time_span = None, sample_step_s = 10.0, config = None))]
#[expect(
    clippy::too_many_arguments,
    reason = "frozen python signature: one keyword-only argument per optional model block"
)]
fn compute_comms_contacts(
    py: Python<'_>,
    trajectory: &Trajectory,
    ground_terminals: Vec<GroundTerminal>,
    spacecraft_comms: &CommsSubsystem,
    link: &LinkSelection,
    ctx: &PyContext,
    closure_threshold_db: f64,
    rf_propagation: Option<RfPropagation>,
    modem: Option<Modem>,
    tracking_limits: Option<TrackingLimits>,
    central_mu_km3_s2: Option<f64>,
    attitude: Option<AttitudeTelemetry>,
    time_span: Option<(f64, f64)>,
    sample_step_s: f64,
    config: Option<PyAccessConfig>,
) -> PyResult<Vec<CommsContactsResult>> {
    let central_mu_km3_s2 = resolve_central_mu(
        central_mu_km3_s2,
        trajectory.inner.frame().origin.body_name(),
    )?;
    let trajectory = trajectory.inner.clone();
    let terminals: Vec<native_core::comms::GroundTerminalSpec> =
        ground_terminals.into_iter().map(|t| t.spec).collect();
    let spacecraft_comms = spacecraft_comms.spec.clone();
    let link = link.clone();
    let rf_propagation = rf_propagation.map_or(RfPropagationConfig::FreeSpaceOnly, |r| r.inner);
    let modem = modem.map(|m| m.inner);
    let limits = tracking_limits.map(|t| t.inner);
    let attitude: Option<Arc<dyn AttitudeSource>> = attitude.map(|a| {
        let source: Arc<dyn AttitudeSource> = a.source;
        source
    });
    let access_config = config.map(|c| c.inner).unwrap_or_default();
    let time_span = match time_span {
        Some(span) => span,
        None => absolute_time_span(&trajectory)?,
    };
    let ctx = ctx.inner;

    let results = py
        .detach(move || -> LeibnizResult<Vec<(String, ContactResult)>> {
            let mut out = Vec::with_capacity(terminals.len());
            for terminal in terminals {
                let station_id = terminal.station().id.clone();
                // C4 tracking-limits gate: ONE per-terminal constraint at
                // that terminal's resolved transmitting carrier (the
                // owned-then-refs lifetime dance, per terminal).
                let doppler_constraint = match limits {
                    Some(limits) => Some(doppler_constraint_for_terminal(
                        limits,
                        link.direction,
                        &link.transmitter,
                        &spacecraft_comms,
                        &terminal,
                        central_mu_km3_s2,
                    )?),
                    None => None,
                };
                let mut extra_constraints: Vec<&dyn AccessConstraint> = Vec::new();
                if let Some(constraint) = &doppler_constraint {
                    extra_constraints.push(constraint);
                }
                let request = ContactRequest {
                    link: LinkBudgetRequest {
                        trajectory: trajectory.clone(),
                        terminal,
                        spacecraft_comms: spacecraft_comms.clone(),
                        direction: link.direction,
                        transmitter: link.transmitter.clone(),
                        receiver: link.receiver.clone(),
                        bit_rate_bps: link.bit_rate_bps,
                        required_ebn0_db: link.required_ebn0_db,
                        time_span,
                        sample_step_s,
                        // `RfPropagationConfig` is `Copy`: the one lowered
                        // config is shared by every per-terminal request.
                        rf_propagation,
                        central_mu_km3_s2,
                        modem: modem.clone(),
                    },
                    closure_threshold_db,
                    access_config: access_config.clone(),
                    attitude: attitude.as_ref().map(Arc::clone),
                };
                let result = ContactService::compute(request, &extra_constraints, ctx)?;
                out.push((station_id, result));
            }
            Ok(out)
        })
        .map_err(to_py_err)?;
    Ok(results
        .into_iter()
        .map(|(station_id, result)| CommsContactsResult::from_core(station_id, result))
        .collect())
}

/// Run the comms data-flow simulation (C6/C7/C8): recorder fill/drain
/// over RF-feasible contact windows against ONE ground terminal, with
/// optional power gating and schedule intervals.
///
/// FROZEN throughput convention: `achieved_bits` integrates
/// `rate * (1 - FER)` over scheduled INTERSECT link-closed intervals;
/// `overhead_efficiency` in (0, 1] scales the drained volume only (the
/// RF-side Eb/N0 chain is unaffected). `margin_db = achieved - required`
/// and the link closes iff `margin_db >= closure_threshold_db`; uplink =
/// ground to space, downlink = space to ground; times are absolute TDB
/// `et` seconds past J2000; `sim_step_s=None` marches on the contact
/// sample grid; `schedule` intervals are absolute `(start_et_s,
/// end_et_s)` tuples. Relay-fed sources are a documented v1 deferral on
/// the python surface (the JSON operation carries them). Fully
/// deterministic: bit-identical replay is a test invariant.
#[pyfunction]
#[pyo3(signature = (trajectory, ground_terminal, spacecraft_comms, link, recorder, generation, ctx, *, closure_threshold_db = 0.0, rf_propagation = None, modem = None, central_mu_km3_s2 = None, sim_step_s = None, overhead_efficiency = 1.0, power = None, schedule = None, attitude = None, time_span = None, sample_step_s = 10.0, config = None))]
#[expect(
    clippy::too_many_arguments,
    reason = "frozen python signature: one keyword-only argument per optional model block"
)]
fn simulate_comms(
    py: Python<'_>,
    trajectory: &Trajectory,
    ground_terminal: &GroundTerminal,
    spacecraft_comms: &CommsSubsystem,
    link: &LinkSelection,
    recorder: &Recorder,
    generation: &DataGeneration,
    ctx: &PyContext,
    closure_threshold_db: f64,
    rf_propagation: Option<RfPropagation>,
    modem: Option<Modem>,
    central_mu_km3_s2: Option<f64>,
    sim_step_s: Option<f64>,
    overhead_efficiency: f64,
    power: Option<PowerSubsystem>,
    schedule: Option<Vec<(f64, f64)>>,
    attitude: Option<AttitudeTelemetry>,
    time_span: Option<(f64, f64)>,
    sample_step_s: f64,
    config: Option<PyAccessConfig>,
) -> PyResult<CommsSimulationResult> {
    let central_mu_km3_s2 = resolve_central_mu(
        central_mu_km3_s2,
        trajectory.inner.frame().origin.body_name(),
    )?;
    let trajectory = trajectory.inner.clone();
    let terminal = ground_terminal.spec.clone();
    let spacecraft_comms = spacecraft_comms.spec.clone();
    let link = link.clone();
    let recorder = recorder.spec;
    let generation = generation.inner.clone();
    let rf_propagation = rf_propagation.map_or(RfPropagationConfig::FreeSpaceOnly, |r| r.inner);
    let modem = modem.map(|m| m.inner);
    let power = power.map(|p| p.spec);
    let attitude: Option<Arc<dyn AttitudeSource>> = attitude.map(|a| {
        let source: Arc<dyn AttitudeSource> = a.source;
        source
    });
    let access_config = config.map(|c| c.inner).unwrap_or_default();
    let time_span = match time_span {
        Some(span) => span,
        None => absolute_time_span(&trajectory)?,
    };
    let ctx = ctx.inner;

    let response = py
        .detach(move || {
            let contact = ContactRequest {
                link: LinkBudgetRequest {
                    trajectory,
                    terminal,
                    spacecraft_comms,
                    direction: link.direction,
                    transmitter: link.transmitter,
                    receiver: link.receiver,
                    bit_rate_bps: link.bit_rate_bps,
                    required_ebn0_db: link.required_ebn0_db,
                    time_span,
                    sample_step_s,
                    rf_propagation,
                    central_mu_km3_s2,
                    modem,
                },
                closure_threshold_db,
                access_config,
                attitude,
            };
            let request = CommsSimulationRequest {
                source: ContactSource::Ground(contact),
                generation,
                recorder,
                sim_step_s,
                overhead_efficiency,
                power,
                schedule,
            };
            CommsSimulationService::simulate(request, ctx)
        })
        .map_err(to_py_err)?;
    Ok(CommsSimulationResult::from_core(response))
}

/// Schedule a constellation's contact opportunities against per-station
/// antenna capacity (the C8 greedy priority scheduler).
///
/// Mirrors the canonical `comms-schedule` transport lowering: batch
/// items in row-major order (spacecraft OUTER in input order, terminals
/// INNER in input order) over the rayon [`ContactBatchService`]; ANY
/// failed item fails the whole call with the FIRST error in input order;
/// opportunities derive per window with each spacecraft's priority;
/// per-station capacity comes from each terminal's
/// `antenna_count`/`setup_s`/`teardown_s`; `trim_min_contact_s` enables
/// trimming; metrics reduce over the shared span. FROZEN conventions:
/// `margin_db = achieved - required`, closure iff
/// `margin_db >= closure_threshold_db`; uplink = ground to space,
/// downlink = space to ground; times absolute TDB `et` seconds past
/// J2000; the default `time_span` is the INTERSECTION of the spacecraft
/// trajectory spans; the scheduler is fully deterministic (bit-identical
/// replay is a test invariant).
#[pyfunction]
#[pyo3(signature = (spacecraft, ground_terminals, link, ctx, *, closure_threshold_db = 0.0, rf_propagation = None, modem = None, central_mu_km3_s2 = None, trim_min_contact_s = None, time_span = None, sample_step_s = 10.0, config = None, max_threads = None))]
#[expect(
    clippy::too_many_arguments,
    reason = "frozen python signature: one keyword-only argument per optional model block"
)]
fn compute_comms_schedule(
    py: Python<'_>,
    spacecraft: Vec<ScheduleSpacecraft>,
    ground_terminals: Vec<GroundTerminal>,
    link: &LinkSelection,
    ctx: &PyContext,
    closure_threshold_db: f64,
    rf_propagation: Option<RfPropagation>,
    modem: Option<Modem>,
    central_mu_km3_s2: Option<f64>,
    trim_min_contact_s: Option<f64>,
    time_span: Option<(f64, f64)>,
    sample_step_s: f64,
    config: Option<PyAccessConfig>,
    max_threads: Option<usize>,
) -> PyResult<CommsScheduleResult> {
    if spacecraft.is_empty() {
        return Err(PyValueError::new_err(
            "compute_comms_schedule requires at least one spacecraft",
        ));
    }
    if ground_terminals.is_empty() {
        return Err(PyValueError::new_err(
            "compute_comms_schedule requires at least one ground terminal",
        ));
    }
    // Mirror the JSON `comms-schedule` per-spacecraft validation: the
    // scheduler keys occupancy and the per-spacecraft volume summary by
    // spacecraft id, so a blank or duplicate id silently blocks or merges
    // contacts, and a non-finite priority corrupts the greedy ordering.
    // (The JSON transport rejects the same cases before lowering.)
    let mut seen_ids = std::collections::HashSet::new();
    for (i, sc) in spacecraft.iter().enumerate() {
        if sc.id.trim().is_empty() {
            return Err(PyValueError::new_err(format!(
                "spacecraft[{i}].id must be non-empty (scheduled contacts are attributed by \
                 spacecraft id)"
            )));
        }
        if !seen_ids.insert(sc.id.clone()) {
            return Err(PyValueError::new_err(format!(
                "duplicate spacecraft id '{}' at spacecraft[{i}]: contacts and the per-spacecraft \
                 volume summary are keyed by spacecraft id, so each must be unique",
                sc.id
            )));
        }
        if !sc.priority.is_finite() {
            return Err(PyValueError::new_err(format!(
                "spacecraft[{i}].priority must be finite, got {}",
                sc.priority
            )));
        }
    }
    // Resolve the shared two-body mu (matching the CLI comms-schedule
    // precedence) from the first spacecraft's central body: a constellation
    // shares one scheduling scenario, so a single central body governs the
    // batch's Doppler-rate term.
    let central_mu_km3_s2 = resolve_central_mu(
        central_mu_km3_s2,
        spacecraft
            .first()
            .and_then(|sc| sc.trajectory.frame().origin.body_name()),
    )?;
    let terminals: Vec<native_core::comms::GroundTerminalSpec> =
        ground_terminals.into_iter().map(|t| t.spec).collect();
    let link = link.clone();
    let rf_propagation = rf_propagation.map_or(RfPropagationConfig::FreeSpaceOnly, |r| r.inner);
    let modem = modem.map(|m| m.inner);
    let scheduler = match trim_min_contact_s {
        Some(floor) => GreedyPriorityScheduler::with_trimming(floor).map_err(to_py_err)?,
        None => GreedyPriorityScheduler::new(),
    };
    let access_config = config.map(|c| c.inner).unwrap_or_default();

    // Time span: an explicit window wins; otherwise the INTERSECTION of
    // the per-spacecraft absolute trajectory spans (max of starts, min
    // of ends) — the canonical `comms-schedule` default.
    let time_span = match time_span {
        Some(span) => span,
        None => {
            let mut span: Option<(f64, f64)> = None;
            for sc in &spacecraft {
                let candidate = absolute_time_span(&sc.trajectory)?;
                span = Some(match span {
                    None => candidate,
                    Some((start, end)) => (start.max(candidate.0), end.min(candidate.1)),
                });
            }
            // Non-empty `spacecraft` was checked above.
            let Some((start, end)) = span else {
                return Err(PyValueError::new_err(
                    "compute_comms_schedule requires at least one spacecraft",
                ));
            };
            if start >= end {
                return Err(PyValueError::new_err(format!(
                    "derived schedule time span [{start}, {end}] is empty: the spacecraft \
                     trajectory spans do not intersect; set time_span explicitly"
                )));
            }
            (start, end)
        }
    };
    let ctx = ctx.inner;

    let (schedule, metrics) = py
        .detach(move || -> LeibnizResult<(Schedule, ScheduleMetrics)> {
            // Batch items in the FROZEN row-major order: spacecraft OUTER
            // (input order), terminals INNER (input order).
            let mut items: Vec<ContactBatchItem> =
                Vec::with_capacity(spacecraft.len() * terminals.len());
            for sc in &spacecraft {
                for terminal in &terminals {
                    items.push(ContactBatchItem {
                        spacecraft_id: sc.id.clone(),
                        priority: sc.priority,
                        request: ContactRequest {
                            link: LinkBudgetRequest {
                                trajectory: sc.trajectory.clone(),
                                terminal: terminal.clone(),
                                spacecraft_comms: sc.comms.clone(),
                                direction: link.direction,
                                transmitter: link.transmitter.clone(),
                                receiver: link.receiver.clone(),
                                bit_rate_bps: link.bit_rate_bps,
                                required_ebn0_db: link.required_ebn0_db,
                                time_span,
                                sample_step_s,
                                rf_propagation,
                                central_mu_km3_s2,
                                modem: modem.clone(),
                            },
                            closure_threshold_db,
                            access_config: access_config.clone(),
                            // C9 documented deferral: the schedule surface
                            // carries no attitude block (opportunities stay
                            // ideal-pointing in v1).
                            attitude: None,
                        },
                    });
                }
            }

            // FROZEN: any failed item fails the whole call with the FIRST
            // error in input order (partial schedules are never emitted).
            let response = ContactBatchService::run_with_parallelism(items, ctx, max_threads)?;
            let mut opportunities = Vec::new();
            for result in response.results {
                match result {
                    ContactBatchItemResult::Ok(item) => opportunities.extend(item.opportunities),
                    ContactBatchItemResult::Err(e) => return Err(e),
                }
            }

            // Deterministic greedy scheduling against per-terminal
            // capacity (input order), then the metrics over the shared
            // horizon.
            let capacities: Vec<StationCapacity> = terminals
                .iter()
                .map(StationCapacity::from_terminal)
                .collect();
            let schedule = scheduler.schedule(&opportunities, &capacities)?;
            let metrics = ScheduleMetrics::compute(&schedule, &capacities, time_span)?;
            Ok((schedule, metrics))
        })
        .map_err(to_py_err)?;
    Ok(CommsScheduleResult::from_core(schedule, metrics))
}

/// Run one `simulate-comms-network` operation (N4) from a JSON spec
/// string, returning the response as a compact JSON string.
///
/// `spec_json` is the frozen `simulate-comms-network` transport schema
/// shared with the CLI (`leibniz_config::dto::comms::CommsNetworkDto`):
/// nodes with per-destination INTEGER-BIT buffers and optional C7
/// `power` blocks (spacecraft only — ground Tx is ungated by the FROZEN
/// convention), directed edges each embedding exactly one C2
/// ground-contact or C5 crosslink engine spec plus the N4 `duplex` flag
/// and contention `priority`, C6 generation-profile demands, the
/// routing `policy` (`greedy` | `min_cost_max_flow` |
/// `contact_graph_routing`), an optional (Tx node x Rx antenna)
/// `contention` block, and the ONE shared sim grid (`time_span_et_s` +
/// `sample_step_s`).
///
/// FROZEN conventions restated: integer-bit conservation holds EXACTLY
/// (`generated == delivered + in_transit_end + dropped` on zero initial
/// fills — no float tolerance); uplink = ground to space, downlink =
/// space to ground, crosslink = space to space;
/// `margin_db = achieved - required` with closure iff
/// `margin_db >= closure_threshold_db`; times are absolute TDB `et`
/// seconds; fully deterministic (bit-identical replay is a test
/// invariant). The caller's context supplies the REAL SPICE backend
/// (station geometry needs body rotations); failures map to
/// `ValueError` carrying the `CliError` display — kind, JSON-pointer
/// path, and message.
#[pyfunction]
fn simulate_comms_network(py: Python<'_>, spec_json: &str, ctx: &PyContext) -> PyResult<String> {
    use leibniz_config::{CliError, registry::Backend};

    let ctx = ctx.inner;
    // Pure-Rust run (no controller-callback path exists in the network
    // op): parse + lower + propagate + march with the GIL released.
    py.detach(move || -> Result<String, String> {
        let value: serde_json::Value = serde_json::from_str(spec_json)
            .map_err(|e| CliError::from(e).at("/spec").to_string())?;
        let output = leibniz_config::operations::comms::run_simulate_comms_network(
            value,
            ctx,
            Backend::Full,
        )
        .map_err(|err| err.to_string())?;
        serde_json::to_string(&output.json).map_err(|err| CliError::from(err).to_string())
    })
    .map_err(PyValueError::new_err)
}

/// Register the five comms compute entry points on the extension module.
pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compute_comms_link_budget, m)?)?;
    m.add_function(wrap_pyfunction!(compute_comms_contacts, m)?)?;
    m.add_function(wrap_pyfunction!(simulate_comms, m)?)?;
    m.add_function(wrap_pyfunction!(compute_comms_schedule, m)?)?;
    m.add_function(wrap_pyfunction!(simulate_comms_network, m)?)?;
    Ok(())
}
