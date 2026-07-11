//! Numerical integrators for the dynamics engine.
//!
//! This module exposes the public integrator surface: the [`IntegratorMethod`]
//! registry, the [`IntegratorConfig`] parameter bundle, the [`IntegrationResult`]
//! output type, and the [`dispatch`] entry point that selects and runs an
//! integrator. Concrete integrators live in the submodules (`fixed`, `rk45`,
//! `dop853`, `symplectic`).

use crate::{
    dynamics::propagation::events::EventOptions,
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub(crate) mod adaptive;
pub mod budget;
pub(crate) mod coefficients;
pub(crate) mod common;
pub mod dop853;
pub mod fixed;
pub mod fixed_step;
pub mod rk45;
pub mod symplectic;
pub(crate) mod utils;

pub type RhsCallback<'a> = dyn FnMut(f64, &[f64], &mut [f64]) -> LeibnizResult<()> + 'a;

/// Bundles the non-callback parameters for integrator dispatch.
pub struct IntegratorInput<'a> {
    pub config: IntegratorConfig,
    pub y0: &'a [f64],
    pub t_eval: &'a [f64],
    pub retain_internal_history: bool,
    pub event_options: &'a EventOptions,
}

pub(crate) type IntegratorDispatchFn = for<'rhs, 'event> fn(
    &IntegratorInput<'_>,
    &mut RhsCallback<'rhs>,
    Option<&mut EventFn<'event>>,
) -> LeibnizResult<IntegrationResult>;

pub enum EventFn<'a> {
    /// Pure-Rust surface event (plane or sphere crossing).
    Surface(crate::dynamics::events::SurfaceEvent),
    /// Callback event function (e.g. from Python). Returns a scalar whose zero-crossings
    /// define events.
    Custom(&'a mut dyn FnMut(f64, &[f64]) -> LeibnizResult<f64>),
    /// Infallible event function for callers whose scalar expression cannot fail.
    /// Like `Custom` but the closure cannot fail, so no `Result` wrapping is needed.
    Infallible(&'a dyn Fn(f64, &[f64]) -> f64),
}

impl EventFn<'_> {
    #[inline]
    pub fn eval(&mut self, t: f64, y: &[f64]) -> LeibnizResult<f64> {
        let value = match self {
            EventFn::Surface(ev) => ev.eval(t, y),
            EventFn::Custom(f) => f(t, y),
            EventFn::Infallible(f) => Ok(f(t, y)),
        }?;
        if !value.is_finite() {
            return Err(LeibnizError::integration(format!(
                "event function returned non-finite value {value} at epoch {t}"
            )));
        }
        Ok(value)
    }
}

/// One complete, finite event-refinement result.
///
/// Construction validates the refined epoch, exact state dimension, every
/// state component, and the switching-function value. Consumers therefore
/// cannot observe a hit with independently missing metadata.
#[derive(Debug, Clone, PartialEq)]
pub struct RefinedEventHit {
    epoch: f64,
    state: Vec<f64>,
    edge: crate::dynamics::events::EventEdge,
    value: f64,
}

impl RefinedEventHit {
    pub(crate) fn new(
        expected_dim: usize,
        epoch: f64,
        state: Vec<f64>,
        edge: crate::dynamics::events::EventEdge,
        value: f64,
    ) -> LeibnizResult<Self> {
        if expected_dim == 0 {
            return Err(LeibnizError::integration(
                "refined event state dimension must be positive",
            ));
        }
        if !epoch.is_finite() {
            return Err(LeibnizError::integration(format!(
                "refined event epoch must be finite, got {epoch}"
            )));
        }
        if state.len() != expected_dim {
            return Err(LeibnizError::dimension_mismatch(
                "refined event state",
                expected_dim,
                state.len(),
            ));
        }
        if let Some((index, component)) = state
            .iter()
            .copied()
            .enumerate()
            .find(|(_, component)| !component.is_finite())
        {
            return Err(LeibnizError::integration(format!(
                "refined event state component {index} must be finite, got {component}"
            )));
        }
        if !value.is_finite() {
            return Err(LeibnizError::integration(format!(
                "refined event switching value must be finite, got {value}"
            )));
        }
        Ok(Self {
            epoch,
            state,
            edge,
            value,
        })
    }

    pub fn epoch(&self) -> f64 {
        self.epoch
    }

    pub fn state(&self) -> &[f64] {
        &self.state
    }

    pub fn edge(&self) -> crate::dynamics::events::EventEdge {
        self.edge
    }

    pub fn value(&self) -> f64 {
        self.value
    }

    pub(crate) fn into_state(self) -> Vec<f64> {
        self.state
    }
}

/// Output of an integration run.
///
/// Holds the sampled trajectory (`times`, row-major `states_flat`, and matching
/// `derivatives_flat`, each row of length `dim`), optional retained internal
/// (per-step) history, step-acceptance statistics, and any event that was hit.
#[derive(Debug, Clone)]
pub struct IntegrationResult {
    pub dim: usize,
    pub times: Vec<f64>,
    pub states_flat: Vec<f64>,
    pub derivatives_flat: Vec<f64>,
    pub internal_times: Option<Vec<f64>>,
    pub internal_states_flat: Option<Vec<f64>>,
    pub accepted_steps: usize,
    pub rejected_steps: usize,
    pub(crate) event: Option<RefinedEventHit>,
}

impl IntegrationResult {
    pub fn event(&self) -> Option<&RefinedEventHit> {
        self.event.as_ref()
    }

    pub fn event_hit(&self) -> bool {
        self.event.is_some()
    }

    pub fn event_time(&self) -> Option<f64> {
        self.event.as_ref().map(RefinedEventHit::epoch)
    }

    pub fn event_state(&self) -> Option<&[f64]> {
        self.event.as_ref().map(RefinedEventHit::state)
    }

    pub fn event_edge(&self) -> Option<crate::dynamics::events::EventEdge> {
        self.event.as_ref().map(RefinedEventHit::edge)
    }

    pub fn event_value(&self) -> Option<f64> {
        self.event.as_ref().map(RefinedEventHit::value)
    }
}

/// Selects which numerical integrator [`dispatch`] runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntegratorMethod {
    /// Fixed-step forward integration.
    Fixed,
    /// Classic fixed-step 4th-order Runge-Kutta.
    Rk4,
    /// Fixed-step 6th-order Runge-Kutta.
    Rk6,
    /// Fixed-step 8th-order Runge-Kutta.
    Rk8,
    /// Adaptive Runge-Kutta-Fehlberg 4(5).
    Rk45,
    /// Adaptive Dormand-Prince 8(5,3) with dense output.
    Dop853,
}

#[derive(Debug, Clone, Copy)]
pub struct IntegratorDescriptor {
    pub method: IntegratorMethod,
    pub id: &'static str,
    pub dispatch: IntegratorDispatchFn,
}

impl IntegratorMethod {
    /// Returns the stable string identifier for this method (e.g. `"dop853"`).
    pub fn as_str(self) -> &'static str {
        self.descriptor().id
    }

    /// Parses a method string identifier, returning `None` if it is unknown.
    pub fn parse(method: &str) -> Option<Self> {
        descriptors()
            .iter()
            .find(|descriptor| descriptor.id == method)
            .map(|descriptor| descriptor.method)
    }

    /// Returns the static [`IntegratorDescriptor`] for this method.
    ///
    /// # Panics
    ///
    /// Panics if no descriptor is registered for this method; every
    /// [`IntegratorMethod`] variant has a registered descriptor, so this cannot
    /// occur for a value obtained through the public API.
    pub fn descriptor(self) -> &'static IntegratorDescriptor {
        descriptors()
            .iter()
            .find(|descriptor| descriptor.method == self)
            .expect("integrator descriptor must exist for every integrator method")
    }

    pub fn stages_per_step(self, configured_order: u8) -> LeibnizResult<usize> {
        match self {
            Self::Fixed => match configured_order {
                4 => Ok(4),
                6 => Ok(7),
                8 => Ok(13),
                _ => Err(LeibnizError::validation(
                    "fixed integrator order must be 4, 6, or 8",
                )),
            },
            Self::Rk4 => Ok(4),
            Self::Rk6 => Ok(7),
            Self::Rk8 => Ok(13),
            Self::Rk45 => Ok(7),
            Self::Dop853 => Ok(16),
        }
    }

    pub(crate) const fn is_fixed_step(self) -> bool {
        matches!(self, Self::Fixed | Self::Rk4 | Self::Rk6 | Self::Rk8)
    }
}

/// Parameter bundle controlling an integration run: the chosen [`IntegratorMethod`],
/// method order, relative/absolute tolerances, and step-size limits.
#[derive(Debug, Clone, Copy)]
pub struct IntegratorConfig {
    pub method: IntegratorMethod,
    pub order: u8,
    pub rtol: f64,
    pub atol: f64,
    pub max_step: f64,
    pub min_step: f64,
    pub max_steps: usize,
}

impl IntegratorConfig {
    /// Builds a config from a method string identifier and integrator parameters.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError::ValueError`] if `method` is not a known integrator
    /// identifier (see [`IntegratorMethod::parse`]).
    pub fn from_method_str(
        method: &str,
        order: u8,
        rtol: f64,
        atol: f64,
        max_step: f64,
        min_step: f64,
        max_steps: usize,
    ) -> LeibnizResult<Self> {
        let config = Self {
            method: IntegratorMethod::parse(method)
                .ok_or_else(|| LeibnizError::ValueError(format!("unknown method: '{method}'")))?,
            order,
            rtol,
            atol,
            max_step,
            min_step,
            max_steps,
        };
        config.validate()?;
        Ok(config)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.method.stages_per_step(self.order)?;
        validate_tol(self.rtol, self.atol)?;
        validate_steps(self.max_step, self.min_step, self.max_steps)?;
        if self.max_steps > budget::MAX_INTEGRATION_STEPS {
            return Err(LeibnizError::validation(format!(
                "max_steps must not exceed {}",
                budget::MAX_INTEGRATION_STEPS
            )));
        }
        Ok(())
    }

    /// Maximum integration steps the dispatcher can execute for this grid.
    pub(crate) fn maximum_steps_for_grid(&self, requested_points: usize) -> usize {
        if self.method.is_fixed_step() {
            requested_points.saturating_sub(1).max(1)
        } else {
            self.max_steps
        }
    }
}

impl Default for IntegratorConfig {
    fn default() -> Self {
        Self {
            method: IntegratorMethod::Dop853,
            order: 4,
            rtol: 1.0e-12,
            atol: 1.0e-12,
            max_step: 1.0e300,
            min_step: 1.0e-15,
            max_steps: budget::MAX_INTEGRATION_STEPS,
        }
    }
}

pub(crate) fn validate_tol(rtol: f64, atol: f64) -> LeibnizResult<()> {
    if !rtol.is_finite() || rtol <= 0.0 {
        return Err(LeibnizError::ValueError(
            "rtol must be finite and > 0".into(),
        ));
    }
    if !atol.is_finite() || atol <= 0.0 {
        return Err(LeibnizError::ValueError(
            "atol must be finite and > 0".into(),
        ));
    }
    Ok(())
}

pub(crate) fn validate_steps(max_step: f64, min_step: f64, max_steps: usize) -> LeibnizResult<()> {
    if max_step.is_nan() {
        return Err(LeibnizError::ValueError(
            "max_step must be finite or +inf (got NaN)".into(),
        ));
    }
    if max_step <= 0.0 {
        return Err(LeibnizError::ValueError("max_step must be > 0".into()));
    }
    if !min_step.is_finite() || min_step <= 0.0 {
        return Err(LeibnizError::ValueError(
            "min_step must be finite and > 0".into(),
        ));
    }
    if max_step < min_step {
        return Err(LeibnizError::ValueError(
            "max_step must be >= min_step".into(),
        ));
    }
    if max_steps == 0 {
        return Err(LeibnizError::ValueError("max_steps must be > 0".into()));
    }
    Ok(())
}

/// Runs the integrator selected by `config.method` over the sample grid `t_vec`.
///
/// `rhs` evaluates the system derivative; `event_fn`, when provided, defines a
/// scalar event whose zero-crossings are detected (and optionally terminate the
/// run per `event_options`).
///
/// # Errors
///
/// Propagates any error from the selected integrator, including tolerance/step
/// validation, empty/invalid sample grids, and RHS or event evaluation failures.
pub fn dispatch(
    config: IntegratorConfig,
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t_vec: &[f64],
    retain_internal_history: bool,
    event_fn: Option<&mut EventFn<'_>>,
    event_options: &EventOptions,
) -> LeibnizResult<IntegrationResult> {
    config.validate()?;
    event_options.validate()?;
    let stages_per_step = config.method.stages_per_step(config.order)?;
    let maximum_steps = config.maximum_steps_for_grid(t_vec.len());
    budget::IntegrationWorkBudget.validate_request(
        y0,
        t_vec,
        maximum_steps,
        stages_per_step,
        event_fn.is_some() && !config.method.is_fixed_step(),
        retain_internal_history,
    )?;
    let input = IntegratorInput {
        config,
        y0,
        t_eval: t_vec,
        retain_internal_history,
        event_options,
    };
    (config.method.descriptor().dispatch)(&input, rhs, event_fn)
}

/// Returns the static registry of all available [`IntegratorDescriptor`]s.
pub fn descriptors() -> &'static [IntegratorDescriptor] {
    const INTEGRATOR_DESCRIPTORS: [IntegratorDescriptor; 6] = [
        fixed::fixed_descriptor(),
        fixed::rk4_descriptor(),
        fixed::rk6_descriptor(),
        fixed::rk8_descriptor(),
        rk45::descriptor(),
        dop853::descriptor(),
    ];
    &INTEGRATOR_DESCRIPTORS
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn integrator_config_owns_numeric_and_method_invariants() {
        assert!(
            IntegratorConfig::from_method_str("dop853", 0, f64::NAN, 1.0e-12, 1.0, 1.0e-12, 100,)
                .is_err()
        );
        assert!(IntegratorConfig::from_method_str("fixed", 5, 1.0, 1.0, 1.0, 1.0, 1,).is_err());
        assert!(
            IntegratorConfig::from_method_str(
                "dop853",
                0,
                1.0e-9,
                1.0e-12,
                1.0,
                1.0e-12,
                budget::MAX_INTEGRATION_STEPS + 1,
            )
            .is_err()
        );
    }

    #[test]
    fn public_integrator_defaults_remain_strict_and_long_running() {
        let config = IntegratorConfig::default();

        assert_eq!(config.rtol, 1.0e-12);
        assert_eq!(config.atol, 1.0e-12);
        assert_eq!(config.min_step, 1.0e-15);
        assert_eq!(config.max_steps, 10_000_000);
    }

    #[test]
    fn default_integrator_accepts_six_state_terminal_event() {
        let mut rhs = |_: f64, _: &[f64], out: &mut [f64]| {
            out.fill(0.0);
            out[0] = 1.0;
            Ok(())
        };
        let event_surface = |t: f64, _: &[f64]| t - 0.5;
        let mut event = EventFn::Infallible(&event_surface);
        let result = dispatch(
            IntegratorConfig::default(),
            &mut rhs,
            &[0.0; 6],
            &[0.0, 1.0],
            false,
            Some(&mut event),
            &EventOptions {
                terminal: true,
                ..EventOptions::default()
            },
        )
        .expect("default terminal event should integrate without preflight rejection");

        assert!(result.event_hit());
    }

    #[test]
    fn fixed_integrator_rejects_empty_grid_without_rhs_or_allocation() {
        let mut calls = 0_usize;
        let mut rhs = |_: f64, _: &[f64], _: &mut [f64]| {
            calls += 1;
            Ok(())
        };
        let config = IntegratorConfig {
            method: IntegratorMethod::Fixed,
            order: 4,
            rtol: 1.0,
            atol: 1.0,
            max_step: 1.0,
            min_step: 1.0,
            max_steps: 1,
        };

        let error = dispatch(
            config,
            &mut rhs,
            &[0.0],
            &[],
            false,
            None,
            &EventOptions::default(),
        )
        .expect_err("empty fixed grid must be rejected at dispatch");

        assert!(error.to_string().contains("point count"));
        assert_eq!(calls, 0);
    }
}
