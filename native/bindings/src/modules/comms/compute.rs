//! Comms analysis pyfunctions: link budget, contacts, and constellation
//! scheduling over trajectories produced by the unified simulation API.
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
//! - time spans are absolute TDB `et` seconds past J2000;
//! - determinism: the scheduler is fully deterministic.
//!
//! Every compute clones its inputs, then runs the core service inside
//! `py.detach` (GIL released) and maps `LeibnizError` via `to_py_err`.

use std::sync::Arc;

use native_core::{
    analysis::{access::AccessConstraint, adcs::AttitudeSource},
    comms::{
        ContactBatchItem, ContactBatchItemResult, ContactBatchService, ContactBatchShape,
        ContactRequest, ContactResult, ContactScheduler, ContactService,
        DopplerTrackableConstraint, GreedyPriorityScheduler, LinkAnalysisService,
        LinkBudgetRequest, LinkDirection, Schedule, ScheduleMetrics, StationCapacity,
    },
    environment::{bodies::BodyRegistryKey, rf::RfPropagationConfig},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        parallelism::ParallelismLimit,
    },
};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyList, PyListMethods, PyModule},
    wrap_pyfunction,
};

/// Resolve the two-body `mu` for the analytic Doppler-rate acceleration,
/// matching the JSON transport's `resolve_central_mu` precedence so the
/// Python and CLI paths agree on an OMITTED value: an explicit
/// `central_mu_km3_s2` wins (finite and >= 0.0; 0.0 = force-free); else the
/// trajectory central body's registry `mu`. Force-free analysis requires an
/// explicit `0.0`; an absent or unknown central body is an error.
///
/// Defaulting the facade to `0.0` instead would make an omitted value an
/// implicit force-free request, diverging from the CLI/config path (which
/// resolves the central body's mu) for the same Earth-centered pass.
fn resolve_central_mu(
    explicit: Option<f64>,
    central_body: Option<&str>,
    ctx: &Context<'_>,
) -> PyResult<f64> {
    if let Some(mu) = explicit {
        if !mu.is_finite() || mu < 0.0 {
            return Err(PyValueError::new_err(format!(
                "central_mu_km3_s2 must be finite and >= 0.0 (0.0 = force-free), got {mu}"
            )));
        }
        return Ok(mu);
    }
    let central_body = central_body.ok_or_else(|| {
        PyValueError::new_err(
            "central_mu_km3_s2 must be provided explicitly when the trajectory has no central-body identity (use 0.0 only for a deliberate force-free analysis)",
        )
    })?;
    let body = ctx.bodies().get(central_body).ok_or_else(|| {
        PyValueError::new_err(format!(
            "trajectory central body '{central_body}' is not registered; provide central_mu_km3_s2 explicitly",
        ))
    })?;
    if !body.mu_km3_s2.is_finite() || body.mu_km3_s2 <= 0.0 {
        return Err(PyValueError::new_err(format!(
            "trajectory central body '{central_body}' has no finite positive gravitational parameter; provide 0.0 explicitly for force-free analysis",
        )));
    }
    Ok(body.mu_km3_s2)
}

use crate::{
    support::{py_errors::to_py_err, time_span::absolute_time_span},
    types::{
        analysis::access::PyAccessConfig,
        comms::{
            modem::{Modem, TrackingLimits},
            results::{CommsContactsResult, CommsLinkBudgetResult, CommsScheduleResult},
            specs::{
                AttitudeTelemetry, CommsSubsystem, GroundTerminal, LinkSelection, RfPropagation,
                ScheduleSpacecraft,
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
    let station_id = terminal.station().id();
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
        .with_station_body(terminal.station().body_name().clone()))
}

fn preflight_comms_schedule_shape(
    spacecraft_count: usize,
    terminal_count: usize,
    max_threads: Option<usize>,
) -> PyResult<(ContactBatchShape, Option<usize>)> {
    let shape = ContactBatchShape::new(spacecraft_count, terminal_count).map_err(to_py_err)?;
    let max_threads = ParallelismLimit::new(max_threads)
        .map_err(to_py_err)?
        .effective_for_work_items(shape.item_count());
    Ok((shape, max_threads))
}

fn preflight_comms_contacts_shape(
    terminal_count: usize,
    time_span: (f64, f64),
    sample_step_s: f64,
    attitude_enabled: bool,
) -> PyResult<ContactBatchShape> {
    ContactBatchShape::new(1, terminal_count)
        .and_then(|shape| {
            shape.with_sample_work(
                time_span,
                sample_step_s,
                if attitude_enabled { 2 } else { 1 },
            )
        })
        .map_err(to_py_err)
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
    let ctx = ctx.get();
    let central_mu_km3_s2 = resolve_central_mu(
        central_mu_km3_s2,
        trajectory
            .inner
            .frame()
            .origin
            .body_key()
            .map(BodyRegistryKey::as_str),
        &ctx,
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
    ground_terminals: &Bound<'_, PyList>,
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
    let time_span = match time_span {
        Some(span) => span,
        None => absolute_time_span(&trajectory.inner)?,
    };
    preflight_comms_contacts_shape(
        ground_terminals.len(),
        time_span,
        sample_step_s,
        attitude.is_some(),
    )?;

    let terminals = ground_terminals
        .iter()
        .map(|item| {
            item.extract::<PyRef<'_, GroundTerminal>>()
                .map(|terminal| terminal.spec.clone())
                .map_err(PyErr::from)
        })
        .collect::<PyResult<Vec<_>>>()?;
    let ctx = ctx.get();
    let central_mu_km3_s2 = resolve_central_mu(
        central_mu_km3_s2,
        trajectory
            .inner
            .frame()
            .origin
            .body_key()
            .map(BodyRegistryKey::as_str),
        &ctx,
    )?;
    let trajectory = trajectory.inner.clone();
    let spacecraft_comms = spacecraft_comms.spec.clone();
    let link = link.clone();
    let rf_propagation = rf_propagation.map_or(RfPropagationConfig::FreeSpaceOnly, |r| r.inner);
    let modem = modem.map(|m| m.inner);
    let limits = tracking_limits.map(|t| t.inner);
    let attitude: Option<Arc<dyn AttitudeSource>> = attitude.map(|a| {
        let source: Arc<dyn AttitudeSource> = a.source;
        source
    });
    let access_config = config
        .map(|c| c.inner.as_config().clone())
        .unwrap_or_default();
    let results = py
        .detach(move || -> LeibnizResult<Vec<(String, ContactResult)>> {
            let mut out = Vec::with_capacity(terminals.len());
            for terminal in terminals {
                let station_id = terminal.station().id().to_owned();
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
                let result = ContactService::compute(request, &extra_constraints, ctx.clone())?;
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
fn compute_comms_schedule<'py>(
    py: Python<'py>,
    spacecraft: &Bound<'py, PyList>,
    ground_terminals: &Bound<'py, PyList>,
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
    let (batch_shape, max_threads) =
        preflight_comms_schedule_shape(spacecraft.len(), ground_terminals.len(), max_threads)?;
    // Mirror the JSON `comms-schedule` per-spacecraft validation: the
    // scheduler keys occupancy and the per-spacecraft volume summary by
    // spacecraft id, so a blank or duplicate id silently blocks or merges
    // contacts, and a non-finite priority corrupts the greedy ordering.
    // (The JSON transport rejects the same cases before lowering.)
    let mut seen_ids = std::collections::HashSet::new();
    let mut derived_span: Option<(f64, f64)> = None;
    let mut central_body = None;
    for (i, item) in spacecraft.iter().enumerate() {
        let sc = item.extract::<PyRef<'_, ScheduleSpacecraft>>()?;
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
        if i == 0 {
            central_body = sc.trajectory.frame().origin.body_key().cloned();
        }
        if time_span.is_none() {
            let candidate = absolute_time_span(&sc.trajectory)?;
            derived_span = Some(match derived_span {
                None => candidate,
                Some((start, end)) => (start.max(candidate.0), end.min(candidate.1)),
            });
        }
    }

    // Time span: an explicit window wins; otherwise the INTERSECTION of
    // the per-spacecraft absolute trajectory spans (max of starts, min
    // of ends) — the canonical `comms-schedule` default.
    let time_span = match time_span {
        Some(span) => span,
        None => {
            // Non-empty `spacecraft` was checked above.
            let Some((start, end)) = derived_span else {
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
    let batch_shape = batch_shape
        .with_sample_work(time_span, sample_step_s, 1)
        .map_err(to_py_err)?;

    // Only clone the deep transport objects after the complete Cartesian and
    // sample-work shape has passed.
    let spacecraft = spacecraft
        .iter()
        .map(|item| {
            item.extract::<PyRef<'_, ScheduleSpacecraft>>()
                .map(|spacecraft| (*spacecraft).clone())
                .map_err(PyErr::from)
        })
        .collect::<PyResult<Vec<_>>>()?;
    let terminals = ground_terminals
        .iter()
        .map(|item| {
            item.extract::<PyRef<'_, GroundTerminal>>()
                .map(|terminal| terminal.spec.clone())
                .map_err(PyErr::from)
        })
        .collect::<PyResult<Vec<_>>>()?;

    // Resolve the shared two-body mu (matching the CLI comms-schedule
    // precedence) from the first spacecraft's central body: a constellation
    // shares one scheduling scenario, so a single central body governs the
    // batch's Doppler-rate term.
    let ctx = ctx.get();
    let central_mu_km3_s2 = resolve_central_mu(
        central_mu_km3_s2,
        central_body.as_ref().map(BodyRegistryKey::as_str),
        &ctx,
    )?;
    let link = link.clone();
    let rf_propagation = rf_propagation.map_or(RfPropagationConfig::FreeSpaceOnly, |r| r.inner);
    let modem = modem.map(|m| m.inner);
    let scheduler = match trim_min_contact_s {
        Some(floor) => GreedyPriorityScheduler::with_trimming(floor).map_err(to_py_err)?,
        None => GreedyPriorityScheduler::new(),
    };
    let access_config = config
        .map(|c| c.inner.as_config().clone())
        .unwrap_or_default();
    let (schedule, metrics) = py
        .detach(move || -> LeibnizResult<(Schedule, ScheduleMetrics)> {
            // Batch items in the FROZEN row-major order: spacecraft OUTER
            // (input order), terminals INNER (input order).
            let mut items: Vec<ContactBatchItem> = Vec::with_capacity(batch_shape.item_count());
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

/// Register the comms analysis entry points on the extension module.
pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add(
        "MAX_CONTACT_BATCH_SIZE",
        native_core::comms::MAX_CONTACT_BATCH_SIZE,
    )?;
    m.add_function(wrap_pyfunction!(compute_comms_link_budget, m)?)?;
    m.add_function(wrap_pyfunction!(compute_comms_contacts, m)?)?;
    m.add_function(wrap_pyfunction!(compute_comms_schedule, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn comms_schedule_binding_rejects_cartesian_batch_before_materialization() {
        assert_eq!(
            preflight_comms_schedule_shape(10, 100, Some(256))
                .unwrap()
                .0
                .item_count(),
            1_000
        );
        assert!(preflight_comms_schedule_shape(1, 1_001, None).is_err());
        assert!(preflight_comms_schedule_shape(usize::MAX, 2, None).is_err());
    }

    #[test]
    fn comms_contacts_binding_rejects_aggregate_sample_work_before_terminal_extraction() {
        assert!(preflight_comms_contacts_shape(0, (0.0, 10.0), 1.0, false).is_err());
        assert!(preflight_comms_contacts_shape(1_001, (0.0, 10.0), 1.0, false).is_err());
        assert!(preflight_comms_contacts_shape(10, (0.0, 99_999.0), 1.0, false).is_ok());
        assert!(preflight_comms_contacts_shape(10, (0.0, 99_999.0), 1.0, true).is_err());
    }

    #[test]
    fn comms_schedule_preflights_borrowed_lists_before_deep_cloning() {
        let source = include_str!("compute.rs");
        let schedule = source
            .split("fn compute_comms_schedule")
            .nth(1)
            .and_then(|body| body.split("pub fn register").next())
            .expect("schedule binding source should be present");

        assert!(schedule.contains("spacecraft: &Bound<'py, PyList>"));
        assert!(schedule.contains("ground_terminals: &Bound<'py, PyList>"));
        let shape = schedule
            .find("preflight_comms_schedule_shape")
            .expect("shape preflight should be present");
        let deep_clone = schedule
            .find("Only clone the deep transport objects")
            .expect("deep-clone boundary should be documented");
        assert!(shape < deep_clone);
    }
}
