//! Power-analysis adapters over canonical [`SimulationRun`] outputs.
//!
//! This module is the seam between kernel-run artifacts and the
//! audit-safe power request fields: callers resolve trajectories,
//! state providers, and attitude sources by simulation object id, and
//! only materialize owned request fields at the power service
//! boundary. It lives OUTSIDE the `power/` layering audit tree, so it
//! may import `dynamics`/`runtime`/`simulation` freely; attitude flows
//! ONLY through the `analysis/adcs` [`AttitudeSource`] seam.

use std::sync::Arc;

use crate::{
    analysis::{
        access::StateProvider,
        adcs::{AttitudeSource, TelemetryAttitudeSource},
    },
    dynamics::trajectory::Trajectory,
    environment::frames::FrameOrigin,
    power::simulation::PowerSimulationRequest,
    runtime::errors::{LeibnizError, LeibnizResult},
    simulation::{SimulationRun, SpacecraftRun},
};

/// Run-scoped power adapter for resolving canonical spacecraft
/// trajectories, state providers, and attitude sources by id.
#[derive(Debug, Clone, Copy)]
pub struct SimulationRunPowerAdapter<'run> {
    run: &'run SimulationRun,
}

impl<'run> SimulationRunPowerAdapter<'run> {
    /// Create an adapter over one canonical simulation run.
    pub fn new(run: &'run SimulationRun) -> Self {
        Self { run }
    }

    /// Lookup a spacecraft run by canonical simulation object id.
    pub fn spacecraft_run(&self, spacecraft_id: &str) -> LeibnizResult<&'run SpacecraftRun> {
        self.run.spacecraft_by_id(spacecraft_id).ok_or_else(|| {
            LeibnizError::validation(format!(
                "simulation run has no spacecraft result with id '{spacecraft_id}'"
            ))
        })
    }

    /// Lookup the canonical trajectory for a spacecraft id.
    pub fn trajectory(&self, spacecraft_id: &str) -> LeibnizResult<&'run Trajectory> {
        require_trajectory_output(
            spacecraft_id,
            self.spacecraft_run(spacecraft_id)?.trajectory(),
        )
    }

    /// Lookup the canonical trajectory as an owned, shareable
    /// [`StateProvider`] handle for the power request.
    ///
    /// The power request holds `Arc<dyn StateProvider>`, so the borrowed
    /// canonical trajectory is cloned once into the owned handle here (the
    /// same materialize-at-the-request-boundary compromise as the comms
    /// adapter's owned trajectory fields).
    pub fn state_provider_arc(&self, spacecraft_id: &str) -> LeibnizResult<Arc<dyn StateProvider>> {
        Ok(Arc::new(self.trajectory(spacecraft_id)?.clone()))
    }

    /// Resolve the central-body name of a spacecraft's trajectory frame.
    ///
    /// The occulting body of the power march sits at the origin of the
    /// trajectory frame, so a non-central-body origin is rejected loudly.
    pub fn central_body(&self, spacecraft_id: &str) -> LeibnizResult<String> {
        trajectory_central_body(self.trajectory(spacecraft_id)?)
    }

    /// Fill a power simulation request with run-resolved state
    /// (provider + central body) for a spacecraft id.
    pub fn with_run_state(
        &self,
        spacecraft_id: &str,
        mut request: PowerSimulationRequest,
    ) -> LeibnizResult<PowerSimulationRequest> {
        request.state_provider = self.state_provider_arc(spacecraft_id)?;
        request.central_body = self.central_body(spacecraft_id)?;
        Ok(request)
    }

    /// Build an [`AttitudeSource`] from the run's rigid-body attitude
    /// samples for a spacecraft id, or `None` for translational-only
    /// lanes (analytic-pointing fallback).
    ///
    /// `epoch_et_s` is an EXPLICIT caller parameter: the run time grid is
    /// epoch-relative and the scenario epoch is not stored on the run, so
    /// the caller anchors the samples on the absolute TDB axis (exactly
    /// like [`TelemetryAttitudeSource::from_samples`]).
    pub fn attitude_source(
        &self,
        spacecraft_id: &str,
        epoch_et_s: f64,
    ) -> LeibnizResult<Option<Arc<dyn AttitudeSource>>> {
        let samples = self.spacecraft_run(spacecraft_id)?.object_state_samples();
        let mut times_s = Vec::with_capacity(samples.len());
        let mut attitudes = Vec::with_capacity(samples.len());
        for sample in samples {
            times_s.push(sample.time_s);
            attitudes.push(sample.state.attitude());
        }
        attitude_samples_to_source(&times_s, &attitudes, epoch_et_s)
    }
}

/// Require a resolved trajectory output for a spacecraft id, with
/// attach-a-trajectory-component guidance on `None`.
///
/// Factored out of [`SimulationRunPowerAdapter::trajectory`] as a thin
/// test seam: every COMPLETED kernel run publishes a trajectory for
/// every lane (the single-truth-writer invariant unconditionally
/// records the trajectory payload at finalize), so the `None` arm is a
/// defensive guard that cannot be reached by building a run through
/// the public kernel surface.
pub fn require_trajectory_output<'t>(
    spacecraft_id: &str,
    trajectory: Option<&'t Trajectory>,
) -> LeibnizResult<&'t Trajectory> {
    trajectory.ok_or_else(|| {
        LeibnizError::validation(format!(
            "simulation result '{spacecraft_id}' has no trajectory output; attach a trajectory component before running power analysis"
        ))
    })
}

/// Resolve the central-body name from a trajectory's frame origin.
///
/// Power evaluation assumes the occulting body sits at the trajectory
/// frame origin, so only [`FrameOrigin::CentralBody`] frames are
/// accepted (the same let-else guard as the comms power precompute).
pub fn trajectory_central_body(trajectory: &Trajectory) -> LeibnizResult<String> {
    let origin = &trajectory.frame().origin;
    let FrameOrigin::CentralBody(name) = origin else {
        return Err(LeibnizError::validation(format!(
            "power evaluation needs a central-body-centered trajectory frame \
             (FrameOrigin::CentralBody), got frame origin {origin:?}"
        )));
    };
    Ok(name.as_str().to_string())
}

/// Build an [`AttitudeSource`] from sampled optional quaternions
/// (scalar-first Hamilton body-to-inertial), or `None` when no sample
/// carries attitude (translational-only lanes).
///
/// `times_s` are RELATIVE to `epoch_et_s` (the
/// [`TelemetryAttitudeSource::from_samples`] contract). Presence must be
/// consistent: every sample `Some` builds a source, every sample `None`
/// returns `Ok(None)` (the analytic fallback applies downstream), and
/// MIXED presence is a loud validation error — an inconsistent run must
/// not silently drop attitude (the no-silent-fallback rule).
pub fn attitude_samples_to_source(
    times_s: &[f64],
    attitudes: &[Option<[f64; 4]>],
    epoch_et_s: f64,
) -> LeibnizResult<Option<Arc<dyn AttitudeSource>>> {
    if times_s.len() != attitudes.len() {
        return Err(LeibnizError::validation(format!(
            "attitude_samples_to_source: times_s has {} entries but attitudes has {}; \
             the channels must be parallel",
            times_s.len(),
            attitudes.len(),
        )));
    }
    let Some(first) = attitudes.first() else {
        // No samples at all: nothing to anchor a source on; the analytic
        // fallback applies downstream exactly as for a translational lane.
        return Ok(None);
    };
    let first_present = first.is_some();
    if let Some(index) = attitudes.iter().position(|a| a.is_some() != first_present) {
        return Err(LeibnizError::validation(format!(
            "attitude_samples_to_source: sample {index} {} attitude while sample 0 {}; \
             a run with inconsistent attitude presence must not silently drop attitude",
            if attitudes[index].is_some() {
                "carries"
            } else {
                "is missing"
            },
            if first_present {
                "carries it"
            } else {
                "does not"
            },
        )));
    }
    if !first_present {
        // Translational-only lane: the analytic fallback applies downstream.
        return Ok(None);
    }
    let q_bi: Vec<[f64; 4]> = attitudes
        .iter()
        .map(|a| a.expect("presence was verified above"))
        .collect();
    let source = TelemetryAttitudeSource::from_samples(times_s.to_vec(), q_bi, epoch_et_s)?;
    Ok(Some(Arc::new(source)))
}

impl SimulationRun {
    /// Borrow this run through the power-analysis adapter.
    pub fn power_analysis(&self) -> SimulationRunPowerAdapter<'_> {
        SimulationRunPowerAdapter::new(self)
    }
}
