//! Operation catalog and dispatch entry point.
//!
//! [`operations`] is the authoritative, static list of every operation the
//! agent-native interface exposes. Each entry advertises whether the operation
//! requires SPICE ephemerides and whether it is actually implemented in this
//! build. During Phase 0 every operation is `implemented = false` and
//! [`dispatch`] returns an `unsupported` error for all of them.

use native_core::runtime::context::Context;
use serde_json::Value;

use crate::{OutputOptions, error::CliError};

/// Metadata describing a single operation in the catalog.
#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct OperationInfo {
    /// Stable operation name (e.g. `"propagate"`, `"cr3bp-manifold"`).
    pub operation: &'static str,
    /// Coarse domain grouping (e.g. `"propagation"`, `"transfer"`, `"cr3bp"`).
    pub domain: &'static str,
    /// One-line human summary.
    pub summary: &'static str,
    /// Whether this operation needs a real SPICE backend (ephemerides).
    pub needs_spice: bool,
    /// Whether this build actually implements the operation.
    pub implemented: bool,
}

/// The full, authoritative catalog of operations.
pub fn operations() -> &'static [OperationInfo] {
    const fn op(
        operation: &'static str,
        domain: &'static str,
        summary: &'static str,
        needs_spice: bool,
    ) -> OperationInfo {
        op_impl(operation, domain, summary, needs_spice, false)
    }

    const fn op_impl(
        operation: &'static str,
        domain: &'static str,
        summary: &'static str,
        needs_spice: bool,
        implemented: bool,
    ) -> OperationInfo {
        OperationInfo {
            operation,
            domain,
            summary,
            needs_spice,
            implemented,
        }
    }

    static OPS: &[OperationInfo] = &[
        // Propagation
        op_impl(
            "propagate",
            "propagation",
            "Propagate a spacecraft state under a dynamics scenario",
            false,
            true,
        ),
        // Transfers
        op_impl(
            "transfer-lambert",
            "transfer",
            "Solve a Lambert two-point boundary-value transfer",
            false,
            true,
        ),
        op_impl(
            "transfer-porkchop",
            "transfer",
            "Compute a porkchop grid of departure/arrival transfers",
            true,
            true,
        ),
        op(
            "transfer-mga-named",
            "transfer",
            "Multi-gravity-assist transfer along a named body sequence",
            true,
        ),
        op_impl(
            "transfer-mga-enumeration",
            "transfer",
            "Enumerate multi-gravity-assist transfer sequences",
            false,
            true,
        ),
        op(
            "transfer-mga-propagation",
            "transfer",
            "Propagated multi-gravity-assist transfer trajectory",
            true,
        ),
        op(
            "transfer-manifold",
            "transfer",
            "Manifold-based transfer construction",
            false,
        ),
        op_impl(
            "transfer-flyby",
            "transfer",
            "Single-body flyby transfer geometry",
            true,
            true,
        ),
        op_impl(
            "transfer-tisserand",
            "transfer",
            "Tisserand-graph transfer exploration",
            true,
            true,
        ),
        // CR3BP
        op_impl(
            "cr3bp-libration-points",
            "cr3bp",
            "Compute the five libration points of a CR3BP system",
            false,
            true,
        ),
        op_impl(
            "cr3bp-initial-condition",
            "cr3bp",
            "Generate a CR3BP periodic-orbit initial condition",
            false,
            true,
        ),
        op_impl(
            "cr3bp-orbit-family",
            "cr3bp",
            "Continue a CR3BP periodic-orbit family",
            false,
            true,
        ),
        op_impl(
            "cr3bp-manifold",
            "cr3bp",
            "Compute stable/unstable manifolds of a CR3BP orbit",
            false,
            true,
        ),
        op_impl(
            "cr3bp-center-manifold",
            "cr3bp",
            "Compute the CR3BP center manifold normal form",
            false,
            true,
        ),
        op_impl(
            "cr3bp-center-manifold-map",
            "cr3bp",
            "Evaluate the CR3BP center-manifold Poincare map",
            false,
            true,
        ),
        op_impl(
            "cr3bp-center-manifold-lift",
            "cr3bp",
            "Lift center-manifold coordinates to full phase space",
            false,
            true,
        ),
        op_impl(
            "cr3bp-state-geometry",
            "cr3bp",
            "Compute CR3BP state geometry (energy, Jacobi constant, etc.)",
            false,
            true,
        ),
        op_impl(
            "cr3bp-heteroclinic",
            "cr3bp",
            "Find CR3BP heteroclinic connections",
            false,
            true,
        ),
        // Continuation / correction
        op_impl(
            "continuation",
            "continuation",
            "Numerical continuation of a solution family",
            false,
            true,
        ),
        op_impl(
            "correct",
            "correction",
            "Differential correction of a trajectory or orbit",
            false,
            true,
        ),
        // Access / coverage / ground-track
        op_impl(
            "access",
            "access",
            "Compute access windows between observer and target",
            true,
            true,
        ),
        op_impl(
            "coverage-grid",
            "coverage",
            "Compute coverage over a geographic grid",
            true,
            true,
        ),
        op_impl(
            "ground-track",
            "coverage",
            "Compute the ground track of a trajectory",
            true,
            true,
        ),
        // Planning / discovery
        op_impl(
            "plan",
            "planning",
            "Build a maneuver/mission plan from a high-level spec",
            false,
            true,
        ),
        op_impl(
            "list-recipes",
            "planning",
            "List available high-level mission recipes",
            false,
            true,
        ),
    ];

    OPS
}

/// Capability level of the active SPICE backend.
///
/// Threaded into [`dispatch`] so individual handlers can reject inputs that the
/// analytic backend cannot satisfy (cross-body ephemeris, real frames,
/// spherical-harmonics gravity, NRLMSIS) instead of silently producing wrong
/// results from a zero-ephemeris `NullSpice`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Backend {
    /// The analytic `NullSpice` backend: identity frames, zero ephemeris.
    /// Adequate for two-body, CR3BP, and Hamiltonian dynamics.
    AnalyticOnly,
    /// A real SPICE backend with loaded kernels and ephemerides.
    Full,
}

impl Backend {
    /// Whether this backend can supply real ephemerides / frames.
    pub fn is_full(self) -> bool {
        matches!(self, Backend::Full)
    }
}

/// Output of a successful operation: a single JSON object plus optional
/// streaming rows (for ndjson output).
#[derive(Debug, Clone)]
pub struct OperationOutput {
    /// The primary single-object JSON result.
    pub json: Value,
    /// Optional row stream for ndjson emission. `None` => emit `json` alone.
    pub rows: Option<Vec<Value>>,
}

impl OperationOutput {
    /// Build an output carrying only a single JSON object.
    pub fn single(json: Value) -> Self {
        Self { json, rows: None }
    }
}

/// Dispatch an operation by name.
///
/// During Phase 0, every known operation and any unknown name returns an
/// `unsupported` [`CliError`]. Later phases replace individual match arms with
/// real implementations that build core requests via the mirror DTOs.
pub fn dispatch(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    _out: &OutputOptions,
) -> Result<OperationOutput, CliError> {
    match operation {
        "propagate" => crate::operations::propagate::run(spec, ctx, backend),
        "transfer-lambert"
        | "transfer-porkchop"
        | "transfer-flyby"
        | "transfer-tisserand"
        | "transfer-mga-enumeration" => {
            crate::operations::transfers::run(operation, spec, ctx, backend)
        }
        "transfer-mga-named" | "transfer-mga-propagation" | "transfer-manifold" => {
            Err(crate::operations::transfers::unsupported(operation))
        }
        "cr3bp-libration-points"
        | "cr3bp-initial-condition"
        | "cr3bp-orbit-family"
        | "cr3bp-manifold"
        | "cr3bp-state-geometry"
        | "cr3bp-heteroclinic"
        | "cr3bp-center-manifold"
        | "cr3bp-center-manifold-map"
        | "cr3bp-center-manifold-lift" => crate::operations::cr3bp::run(operation, spec, ctx),
        "access" | "coverage-grid" | "ground-track" => {
            crate::operations::analysis::run(operation, spec, ctx, backend)
        }
        "plan" | "list-recipes" => crate::operations::planning::run(operation, spec, ctx, backend),
        "correct" | "continuation" => crate::operations::dynamics::run(operation, spec),
        other => {
            let known = operations().iter().any(|o| o.operation == other);
            if known {
                Err(CliError::unsupported(format!(
                    "operation '{other}' is not implemented in this build"
                )))
            } else {
                Err(CliError::unsupported(format!(
                    "unknown operation '{other}'"
                )))
            }
        }
    }
}

/// Return a canonical example envelope for an operation, when one exists.
pub fn example(operation: &str) -> Option<Value> {
    match operation {
        "propagate" => Some(crate::operations::propagate::example()),
        _ => crate::operations::transfers::example(operation)
            .or_else(|| crate::operations::cr3bp::example(operation))
            .or_else(|| crate::operations::analysis::example(operation))
            .or_else(|| crate::operations::planning::example(operation))
            .or_else(|| crate::operations::dynamics::example(operation)),
    }
}

/// Validate an operation `spec` by running its full `into_core` constructor
/// chain *without* invoking the (expensive) service.
///
/// Returns `Ok(())` if the spec is accepted. Operations whose validation path is
/// not yet wired return an `unsupported` [`CliError`] so the caller can report
/// "validation not yet available" distinctly from a genuine validation failure.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    match operation {
        "propagate" => crate::operations::propagate::validate(spec),
        "transfer-lambert"
        | "transfer-porkchop"
        | "transfer-flyby"
        | "transfer-tisserand"
        | "transfer-mga-enumeration" => crate::operations::transfers::validate(operation, spec),
        "transfer-mga-named" | "transfer-mga-propagation" | "transfer-manifold" => {
            Err(crate::operations::transfers::unsupported(operation))
        }
        "cr3bp-libration-points"
        | "cr3bp-initial-condition"
        | "cr3bp-orbit-family"
        | "cr3bp-manifold"
        | "cr3bp-state-geometry"
        | "cr3bp-heteroclinic"
        | "cr3bp-center-manifold"
        | "cr3bp-center-manifold-map"
        | "cr3bp-center-manifold-lift" => crate::operations::cr3bp::validate(operation, spec),
        "access" | "coverage-grid" | "ground-track" => {
            crate::operations::analysis::validate(operation, spec)
        }
        "plan" | "list-recipes" => crate::operations::planning::validate(operation, spec),
        "correct" | "continuation" => crate::operations::dynamics::validate(operation, spec),
        other => {
            let known = operations().iter().any(|o| o.operation == other);
            if known {
                Err(CliError::unsupported(format!(
                    "validation for operation '{other}' is not yet available in this build"
                )))
            } else {
                Err(CliError::unsupported(format!(
                    "unknown operation '{other}'"
                )))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_is_nonempty_and_propagate_is_implemented() {
        let ops = operations();
        assert!(!ops.is_empty());
        let propagate = ops
            .iter()
            .find(|o| o.operation == "propagate")
            .expect("propagate must be in the catalog");
        assert!(propagate.implemented, "propagate should be implemented");
    }

    #[test]
    fn catalog_has_no_duplicate_names() {
        let ops = operations();
        for (i, a) in ops.iter().enumerate() {
            for b in &ops[i + 1..] {
                assert_ne!(a.operation, b.operation, "duplicate op {}", a.operation);
            }
        }
    }

    #[test]
    fn catalog_contains_expected_entries() {
        let names: Vec<&str> = operations().iter().map(|o| o.operation).collect();
        for expected in [
            "propagate",
            "transfer-lambert",
            "cr3bp-libration-points",
            "cr3bp-heteroclinic",
            "continuation",
            "correct",
            "access",
            "coverage-grid",
            "ground-track",
            "plan",
            "list-recipes",
        ] {
            assert!(names.contains(&expected), "missing {expected}");
        }
    }
}
