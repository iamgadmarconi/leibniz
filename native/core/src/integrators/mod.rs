use crate::errors::{LeibnizError, LeibnizResult};

pub(crate) mod coefficients;
pub mod dop853;
pub mod fixed;
pub mod fixed_step;
pub mod rk45;
pub mod symplectic;
pub(crate) mod utils;

pub type RhsCallback<'a> = dyn FnMut(f64, &[f64], &mut [f64]) -> LeibnizResult<()> + 'a;

pub enum EventFn<'a> {
    /// Pure-Rust surface event (plane or sphere crossing).
    Surface(crate::events::SurfaceEvent),
    /// Callback event function (e.g. from Python). Returns a scalar whose zero-crossings
    /// define events.
    Custom(&'a mut dyn FnMut(f64, &[f64]) -> LeibnizResult<f64>),
}

impl EventFn<'_> {
    #[inline]
    pub fn eval(&mut self, t: f64, y: &[f64]) -> LeibnizResult<f64> {
        match self {
            EventFn::Surface(ev) => Ok(ev.eval(t, y)),
            EventFn::Custom(f) => f(t, y),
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

impl IntegratorMethod {
    pub fn parse(method: &str) -> Option<Self> {
        match method {
            "fixed" => Some(Self::Fixed),
            "rk4" => Some(Self::Rk4),
            "rk6" => Some(Self::Rk6),
            "rk8" => Some(Self::Rk8),
            "rk45" => Some(Self::Rk45),
            "dop853" => Some(Self::Dop853),
            _ => None,
        }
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

fn validate_tol(rtol: f64, atol: f64) -> LeibnizResult<()> {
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

fn validate_steps(max_step: f64, min_step: f64, max_steps: usize) -> LeibnizResult<()> {
    if !max_step.is_finite() && !max_step.is_infinite() {
        return Err(LeibnizError::ValueError(
            "max_step must be finite or +inf".into(),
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
    direction: i32,
    terminal: bool,
    xtol: f64,
    gtol: f64,
) -> LeibnizResult<IntegrationResult> {
    let result = match config.method {
        IntegratorMethod::Rk4 => {
            fixed::integrate_fixed(rhs, y0, t_vec, 4, event_fn, direction, terminal, xtol, gtol)
        }
        IntegratorMethod::Rk6 => {
            fixed::integrate_fixed(rhs, y0, t_vec, 6, event_fn, direction, terminal, xtol, gtol)
        }
        IntegratorMethod::Rk8 => {
            fixed::integrate_fixed(rhs, y0, t_vec, 8, event_fn, direction, terminal, xtol, gtol)
        }
        IntegratorMethod::Fixed => {
            if !matches!(config.order, 4 | 6 | 8) {
                return Err(LeibnizError::ValueError("order must be 4, 6, or 8".into()));
            }
            fixed::integrate_fixed(
                rhs,
                y0,
                t_vec,
                config.order,
                event_fn,
                direction,
                terminal,
                xtol,
                gtol,
            )
        }
        IntegratorMethod::Rk45 => {
            validate_tol(config.rtol, config.atol)?;
            validate_steps(config.max_step, config.min_step, config.max_steps)?;
            rk45::integrate_rk45(
                rhs,
                y0,
                t_vec,
                config.rtol,
                config.atol,
                config.max_step,
                config.min_step,
                config.max_steps,
                retain_internal_history,
                event_fn,
                direction,
                terminal,
                xtol,
                gtol,
            )
        }
        IntegratorMethod::Dop853 => {
            validate_tol(config.rtol, config.atol)?;
            validate_steps(config.max_step, config.min_step, config.max_steps)?;
            dop853::integrate_dop853(
                rhs,
                y0,
                t_vec,
                config.rtol,
                config.atol,
                config.max_step,
                config.min_step,
                config.max_steps,
                retain_internal_history,
                event_fn,
                direction,
                terminal,
                xtol,
                gtol,
            )
        }
    }?;
    Ok(result)
}
