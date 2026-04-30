use crate::{
    dynamics::propagation::events::EventOptions,
    runtime::errors::{LeibnizError, LeibnizResult},
};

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
    /// Infallible event function (e.g. from maneuver event conditions).
    /// Like `Custom` but the closure cannot fail, so no `Result` wrapping is needed.
    Infallible(&'a dyn Fn(f64, &[f64]) -> f64),
}

impl EventFn<'_> {
    #[inline]
    pub fn eval(&mut self, t: f64, y: &[f64]) -> LeibnizResult<f64> {
        match self {
            EventFn::Surface(ev) => Ok(ev.eval(t, y)),
            EventFn::Custom(f) => f(t, y),
            EventFn::Infallible(f) => Ok(f(t, y)),
        }
    }
}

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
    pub event_hit: bool,
    pub event_time: Option<f64>,
    pub event_state: Option<Vec<f64>>,
    pub event_edge: Option<crate::dynamics::events::EventEdge>,
    pub event_value: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntegratorMethod {
    Fixed,
    Rk4,
    Rk6,
    Rk8,
    Rk45,
    Dop853,
}

#[derive(Debug, Clone, Copy)]
pub struct IntegratorDescriptor {
    pub method: IntegratorMethod,
    pub id: &'static str,
    pub dispatch: IntegratorDispatchFn,
}

impl IntegratorMethod {
    pub fn as_str(self) -> &'static str {
        self.descriptor().id
    }

    pub fn parse(method: &str) -> Option<Self> {
        descriptors()
            .iter()
            .find(|descriptor| descriptor.id == method)
            .map(|descriptor| descriptor.method)
    }

    pub fn descriptor(self) -> &'static IntegratorDescriptor {
        descriptors()
            .iter()
            .find(|descriptor| descriptor.method == self)
            .expect("integrator descriptor must exist for every integrator method")
    }
}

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
    pub fn from_method_str(
        method: &str,
        order: u8,
        rtol: f64,
        atol: f64,
        max_step: f64,
        min_step: f64,
        max_steps: usize,
    ) -> LeibnizResult<Self> {
        Ok(Self {
            method: IntegratorMethod::parse(method)
                .ok_or_else(|| LeibnizError::ValueError(format!("unknown method: '{method}'")))?,
            order,
            rtol,
            atol,
            max_step,
            min_step,
            max_steps,
        })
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

pub fn dispatch(
    config: IntegratorConfig,
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    t_vec: &[f64],
    retain_internal_history: bool,
    event_fn: Option<&mut EventFn<'_>>,
    event_options: &EventOptions,
) -> LeibnizResult<IntegrationResult> {
    let input = IntegratorInput {
        config,
        y0,
        t_eval: t_vec,
        retain_internal_history,
        event_options,
    };
    (config.method.descriptor().dispatch)(&input, rhs, event_fn)
}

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
