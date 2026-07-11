//! Power simulation pyfunction (P8; owner: package `p8-bindings`).
//!
//! FROZEN conventions restated:
//! - units: power W, battery energy Wh, capacity Ah, voltage V,
//!   current A, temperature K; time is absolute TDB `et` seconds past
//!   J2000 (`time_span` included);
//! - SoC in [0,1] over FULL capacity; battery current positive =
//!   CHARGING;
//! - `EnergyBalance` tier output carries `None` electrical channels;
//! - the march is fully deterministic (no RNG anywhere).
//!
//! The compute clones its inputs, then runs the core
//! `PowerSimulationService` inside `py.detach` (GIL released) and maps
//! `LeibnizError` via `to_py_err` (the `modules/comms/compute.rs`
//! idiom).

use std::sync::Arc;

use native_core::{
    analysis::{access::StateProvider, adcs::AttitudeSource},
    environment::{eclipse::EclipseModel, frames::FrameOrigin},
    mission::power::LoadSpec,
    power::{CommsTransmitSource, LoadSource, PowerSimulationRequest, PowerSimulationService},
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyModule, wrap_pyfunction};

use crate::{
    support::{py_errors::to_py_err, time_span::absolute_time_span},
    types::{
        comms::specs::AttitudeTelemetry,
        dynamics::trajectory::Trajectory,
        power::{
            results::PowerSimulationResult,
            specs::{PanelArray, PowerLoad, PowerLoadKind, PowerSubsystem},
        },
        runtime::context::PyContext,
    },
};

/// Parse a python eclipse-model string into the closed core
/// `EclipseModel` (single home `environment/eclipse`); unknown strings
/// raise `ValueError` listing every supported id.
pub(crate) fn parse_eclipse_model(value: &str) -> PyResult<EclipseModel> {
    EclipseModel::parse(value).ok_or_else(|| {
        PyValueError::new_err(format!(
            "unknown eclipse_model '{value}'; expected one of: {}",
            EclipseModel::supported_ids().join(", ")
        ))
    })
}

/// Lower the python `PowerLoad` DTOs into core `LoadSource`s.
///
/// `CommsTransmit` resolves its wattage HERE through
/// `CommsTransmitSource::from_schedule` against the subsystem
/// `LoadSpec` (the mission single home of per-transmitter wattage) —
/// the DTO stores its intervals raw because the subsystem is unknown at
/// DTO construction time.
fn lower_loads(loads: Vec<PowerLoad>, subsystem_loads: &LoadSpec) -> PyResult<Vec<LoadSource>> {
    loads
        .into_iter()
        .map(|load| match load.kind {
            PowerLoadKind::Base { load_w } => Ok(LoadSource::Base { load_w }),
            PowerLoadKind::Modes(spec) => Ok(LoadSource::Modes(spec)),
            PowerLoadKind::CommsTransmit {
                transmitter,
                schedule,
            } => CommsTransmitSource::from_schedule(subsystem_loads, &transmitter, schedule)
                .map(LoadSource::CommsTransmit)
                .map_err(to_py_err),
            PowerLoadKind::PayloadDuty(source) => Ok(LoadSource::PayloadDuty(source)),
        })
        .collect()
}

/// Simulate the spacecraft electrical power subsystem over a propagated
/// trajectory (the P6 standalone power march).
///
/// FROZEN conventions: `time_span` is absolute TDB `et` seconds past
/// J2000 and defaults to the trajectory span; SoC in [0,1] over FULL
/// capacity; battery current positive = CHARGING; the `EnergyBalance`
/// tier result carries `None` electrical channels; `eclipse_model`
/// accepts the `environment/eclipse` supported ids (default
/// `'cylindrical'`); `attitude` drives attitude-first incidence via the
/// shared `AttitudeSource` seam (analytic fallback when `None`); the
/// march is fully deterministic.
#[pyfunction]
#[pyo3(signature = (trajectory, power, ctx, *, attitude = None, panels = None, eclipse_model = "cylindrical", loads = None, time_span = None, sample_step_s = 10.0))]
#[expect(
    clippy::too_many_arguments,
    reason = "frozen python signature: one keyword-only argument per optional model block"
)]
fn compute_power_simulation(
    py: Python<'_>,
    trajectory: &Trajectory,
    power: &PowerSubsystem,
    ctx: &PyContext,
    attitude: Option<&AttitudeTelemetry>,
    panels: Option<&PanelArray>,
    eclipse_model: &str,
    loads: Option<Vec<PowerLoad>>,
    time_span: Option<(f64, f64)>,
    sample_step_s: f64,
) -> PyResult<PowerSimulationResult> {
    let eclipse_model = parse_eclipse_model(eclipse_model)?;
    // The power march's shadow/solar geometry assumes the occulting
    // body sits at the trajectory frame origin: require a central-body
    // origin (the frozen comms-precompute guard form).
    let FrameOrigin::CentralBody(central_body) = trajectory.inner.frame().origin.clone() else {
        return Err(PyValueError::new_err(format!(
            "power simulation requires a trajectory frame with a central-body origin \
             (the occulting body sits at the frame origin), got '{}'",
            trajectory.inner.frame().origin
        )));
    };
    let subsystem = power.spec.clone();
    // Capture the usable floor BEFORE the subsystem moves into the
    // request (single home `BatterySpec::soc_floor`).
    let soc_floor = subsystem.battery().soc_floor();
    let loads = match loads {
        Some(loads) => Some(lower_loads(loads, subsystem.loads())?),
        None => None,
    };
    let attitude: Option<Arc<dyn AttitudeSource>> = attitude.map(|a| {
        let source: Arc<dyn AttitudeSource> = a.source.clone();
        source
    });
    let panels = panels.map(|p| p.spec.clone());
    let time_span = match time_span {
        Some(span) => span,
        None => absolute_time_span(&trajectory.inner)?,
    };
    let state_provider: Arc<dyn StateProvider> = Arc::new(trajectory.inner.clone());
    let ctx = ctx.get();

    let response = py
        .detach(move || {
            let request = PowerSimulationRequest {
                state_provider,
                central_body: central_body.as_str().to_string(),
                time_span,
                step_s: sample_step_s,
                power: Some(subsystem),
                spacecraft: None,
                attitude,
                panels,
                eclipse_model,
                loads,
            };
            PowerSimulationService::simulate(request, ctx)
        })
        .map_err(to_py_err)?;
    PowerSimulationResult::from_core(response.telemetry, soc_floor)
}

/// Register the power analysis entry points on the extension module.
pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compute_power_simulation, m)?)?;
    Ok(())
}
