//! Explicit dependency context for domain operations.
//!
//! [`Context`] bundles the two cross-cutting resources — SPICE ephemeris and
//! the body registry — that most domain computations need.  Passing it as a
//! `&Context` parameter (ANISE pattern) makes the dependency explicit at every
//! call site, avoids hidden global state, and keeps providers lightweight (no
//! `Arc` ownership required).

use crate::{
    environment::bodies::BodyRegistry,
    dynamics::dynamics::providers::{
        EnvironmentResolutionRequirements, ResolvedEnvironment, resolve_environment,
        resolve_environment_with_requirements,
    },
    runtime::errors::LeibnizResult,
    mission::scenario::ScenarioSpec,
    environment::spice::SpiceBackend,
};

/// Shared, immutable context for domain computations.
///
/// Carries references to SPICE ephemeris and the body registry.  Designed to
/// be constructed once and passed by shared reference (`&Context`) through
/// trait methods and computation functions.
///
/// # Thread safety
///
/// `Context` is `Send + Sync` (both fields are shared references to
/// `Sync` types), so `&Context` can be captured by rayon parallel iterators.
#[derive(Clone, Copy)]
pub struct Context<'a> {
    spice: &'a dyn SpiceBackend,
    bodies: &'a BodyRegistry,
}

impl<'a> Context<'a> {
    /// Create a new context from a SPICE backend and body registry.
    pub fn new(spice: &'a dyn SpiceBackend, bodies: &'a BodyRegistry) -> Self {
        Self { spice, bodies }
    }

    /// The SPICE ephemeris backend.
    pub fn spice(&self) -> &'a dyn SpiceBackend {
        self.spice
    }

    /// The celestial body registry.
    pub fn bodies(&self) -> &'a BodyRegistry {
        self.bodies
    }

    /// Resolve runtime environment state for a symbolic scenario over the request span.
    pub(crate) fn resolve_environment(
        &self,
        scenario: &ScenarioSpec,
        t_eval: &[f64],
    ) -> LeibnizResult<ResolvedEnvironment> {
        resolve_environment(scenario, t_eval, self)
    }

    pub(crate) fn resolve_environment_with_requirements(
        &self,
        scenario: &ScenarioSpec,
        t_eval: &[f64],
        requirements: &EnvironmentResolutionRequirements,
    ) -> LeibnizResult<ResolvedEnvironment> {
        resolve_environment_with_requirements(scenario, t_eval, self, requirements)
    }
}
