//! Operation catalog and dispatch entry point.
//!
//! [`operations`] is the authoritative, static list of every operation the
//! agent-native interface exposes. Each entry advertises whether the operation
//! requires SPICE ephemerides and whether it is actually implemented in this
//! build, and carries the handlers ([`dispatch`] / [`validate`] / [`example`],
//! plus the schema emitter under the `schema` feature) that route it. The
//! catalog is the single source of truth: adding an operation means adding one
//! entry here, and every routing surface picks it up by lookup.

use native_core::runtime::context::Context;
use serde_json::Value;

use crate::{OutputOptions, error::CliError};

/// Run an operation: deserialize its `spec`, lower it, and execute the service.
pub(crate) type RunFn = fn(&str, Value, Context<'_>, Backend) -> Result<OperationOutput, CliError>;
/// Validate an operation `spec` without invoking the (expensive) service.
pub(crate) type ValidateFn = fn(&str, Value) -> Result<(), CliError>;
/// Produce the canonical example envelope for an operation, when one exists.
pub(crate) type ExampleFn = fn(&str) -> Option<Value>;
/// Emit the JSON Schema for an operation's spec DTO.
#[cfg(feature = "schema")]
pub(crate) type SchemaFn = fn(&str) -> Result<Value, CliError>;

/// Metadata describing a single operation in the catalog, together with the
/// handlers that route it. The handler fields are skipped during
/// serialization, so the catalog dump (`leibniz operations`) is unchanged by
/// their presence.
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
    /// Run the operation.
    #[serde(skip)]
    pub(crate) run: RunFn,
    /// Validate the operation's spec.
    #[serde(skip)]
    pub(crate) validate: ValidateFn,
    /// Canonical example envelope, when one exists.
    #[serde(skip)]
    pub(crate) example: ExampleFn,
    /// JSON Schema for the operation's spec DTO.
    #[cfg(feature = "schema")]
    #[serde(skip)]
    pub(crate) schema: SchemaFn,
}

// ── Handler adapters ─────────────────────────────────────────────────────────
//
// Per-module entry points that already match the shared handler signatures are
// referenced directly in the catalog; the adapters below bridge the ones whose
// signatures differ (no `operation` name, no `Context`, …).

fn run_propagate(
    _operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    crate::operations::propagate::run(spec, ctx, backend)
}

fn validate_propagate(_operation: &str, spec: Value) -> Result<(), CliError> {
    crate::operations::propagate::validate(spec)
}

fn example_propagate(_operation: &str) -> Option<Value> {
    Some(crate::operations::propagate::example())
}

fn run_simulate(
    _operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    crate::operations::simulate::run(spec, ctx, backend)
}

fn validate_simulate(_operation: &str, spec: Value) -> Result<(), CliError> {
    crate::operations::simulate::validate(spec)
}

fn example_simulate(_operation: &str) -> Option<Value> {
    Some(crate::operations::simulate::example())
}

fn run_adcs(
    _operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    crate::operations::adcs::run(spec, ctx, backend)
}

fn validate_adcs(_operation: &str, spec: Value) -> Result<(), CliError> {
    crate::operations::adcs::validate(spec)
}

fn example_adcs(_operation: &str) -> Option<Value> {
    Some(crate::operations::adcs::example())
}

fn run_assess(
    _operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    crate::operations::assess::run(spec, ctx, backend)
}

fn validate_assess(_operation: &str, spec: Value) -> Result<(), CliError> {
    crate::operations::assess::validate(spec)
}

fn example_assess(_operation: &str) -> Option<Value> {
    Some(crate::operations::assess::example())
}

fn run_rpo(
    _operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    crate::operations::rpo::run(spec, ctx, backend)
}

fn validate_rpo(_operation: &str, spec: Value) -> Result<(), CliError> {
    crate::operations::rpo::validate(spec)
}

fn example_rpo(_operation: &str) -> Option<Value> {
    Some(crate::operations::rpo::example())
}

fn run_unimplemented_transfer(
    operation: &str,
    _spec: Value,
    _ctx: Context<'_>,
    _backend: Backend,
) -> Result<OperationOutput, CliError> {
    Err(crate::operations::transfers::unsupported(operation))
}

fn validate_unimplemented_transfer(operation: &str, _spec: Value) -> Result<(), CliError> {
    Err(crate::operations::transfers::unsupported(operation))
}

fn run_cr3bp(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
) -> Result<OperationOutput, CliError> {
    crate::operations::cr3bp::run(operation, spec, ctx)
}

fn run_dynamics(
    operation: &str,
    spec: Value,
    _ctx: Context<'_>,
    _backend: Backend,
) -> Result<OperationOutput, CliError> {
    crate::operations::dynamics::run(operation, spec)
}

/// The full, authoritative catalog of operations.
pub fn operations() -> &'static [OperationInfo] {
    use crate::operations::{analysis, comms, cr3bp, dynamics, planning, transfers};
    #[cfg(feature = "schema")]
    use crate::schema::{
        TransferFlybySchema, TransferLambertSchema, TransferMgaEnumerationSchema,
        TransferPorkchopSchema, TransferTisserandSchema, schema_of, unavailable,
    };

    static OPS: &[OperationInfo] = &[
        // Propagation
        OperationInfo {
            operation: "propagate",
            domain: "propagation",
            summary: "Propagate a scalar spacecraft config through the unified simulation service",
            needs_spice: false,
            implemented: true,
            run: run_propagate,
            validate: validate_propagate,
            example: example_propagate,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::PropagationDto>,
        },
        OperationInfo {
            operation: "simulate",
            domain: "simulation",
            summary: "Unified spacecraft-centric simulation over one scenario and one or more spacecraft",
            needs_spice: false,
            implemented: true,
            run: run_simulate,
            validate: validate_simulate,
            example: example_simulate,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::SimulationDto>,
        },
        // ADCS
        OperationInfo {
            operation: "simulate-adcs",
            domain: "adcs",
            summary: "Closed-loop AOCS attitude simulation (truth dynamics + FSW pipeline) from a JSON spec",
            needs_spice: false,
            implemented: true,
            run: run_adcs,
            validate: validate_adcs,
            example: example_adcs,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::adcs::AdcsSimulationDto>,
        },
        // RPO
        OperationInfo {
            operation: "simulate-rpo",
            domain: "rpo",
            summary: "Closed-loop RPO simulation (target ephemeris + chaser 6DOF FSW + translational guidance) from a JSON spec",
            needs_spice: false,
            implemented: true,
            run: run_rpo,
            validate: validate_rpo,
            example: example_rpo,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::rpo::RpoSimulationDto>,
        },
        // Payload assessment
        OperationInfo {
            operation: "assess-payload",
            domain: "adcs",
            summary: "Payload pointing/agility/budget/achieved-access assessment over an embedded closed-loop AOCS simulation",
            needs_spice: false,
            implemented: true,
            run: run_assess,
            validate: validate_assess,
            example: example_assess,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::assess::AssessPayloadDto>,
        },
        // Transfers
        OperationInfo {
            operation: "transfer-lambert",
            domain: "transfer",
            summary: "Solve a Lambert two-point boundary-value transfer",
            needs_spice: false,
            implemented: true,
            run: transfers::run,
            validate: transfers::validate,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferLambertSchema>,
        },
        OperationInfo {
            operation: "transfer-porkchop",
            domain: "transfer",
            summary: "Compute a porkchop grid of departure/arrival transfers",
            needs_spice: true,
            implemented: true,
            run: transfers::run,
            validate: transfers::validate,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferPorkchopSchema>,
        },
        OperationInfo {
            operation: "transfer-mga-named",
            domain: "transfer",
            summary: "Multi-gravity-assist transfer along a named body sequence",
            needs_spice: true,
            implemented: false,
            run: run_unimplemented_transfer,
            validate: validate_unimplemented_transfer,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: unavailable,
        },
        OperationInfo {
            operation: "transfer-mga-enumeration",
            domain: "transfer",
            summary: "Enumerate multi-gravity-assist transfer sequences",
            needs_spice: false,
            implemented: true,
            run: transfers::run,
            validate: transfers::validate,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferMgaEnumerationSchema>,
        },
        OperationInfo {
            operation: "transfer-mga-propagation",
            domain: "transfer",
            summary: "Propagated multi-gravity-assist transfer trajectory",
            needs_spice: true,
            implemented: false,
            run: run_unimplemented_transfer,
            validate: validate_unimplemented_transfer,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: unavailable,
        },
        OperationInfo {
            operation: "transfer-manifold",
            domain: "transfer",
            summary: "Manifold-based transfer construction",
            needs_spice: false,
            implemented: false,
            run: run_unimplemented_transfer,
            validate: validate_unimplemented_transfer,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: unavailable,
        },
        OperationInfo {
            operation: "transfer-flyby",
            domain: "transfer",
            summary: "Single-body flyby transfer geometry",
            needs_spice: true,
            implemented: true,
            run: transfers::run,
            validate: transfers::validate,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferFlybySchema>,
        },
        OperationInfo {
            operation: "transfer-tisserand",
            domain: "transfer",
            summary: "Tisserand-graph transfer exploration",
            needs_spice: true,
            implemented: true,
            run: transfers::run,
            validate: transfers::validate,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferTisserandSchema>,
        },
        // CR3BP
        OperationInfo {
            operation: "cr3bp-libration-points",
            domain: "cr3bp",
            summary: "Compute the five libration points of a CR3BP system",
            needs_spice: false,
            implemented: true,
            run: run_cr3bp,
            validate: cr3bp::validate,
            example: cr3bp::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::cr3bp::Cr3bpLibrationPointsDto>,
        },
        OperationInfo {
            operation: "cr3bp-initial-condition",
            domain: "cr3bp",
            summary: "Generate a CR3BP periodic-orbit initial condition",
            needs_spice: false,
            implemented: true,
            run: run_cr3bp,
            validate: cr3bp::validate,
            example: cr3bp::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::cr3bp::Cr3bpInitialConditionDto>,
        },
        OperationInfo {
            operation: "cr3bp-orbit-family",
            domain: "cr3bp",
            summary: "Continue a CR3BP periodic-orbit family",
            needs_spice: false,
            implemented: true,
            run: run_cr3bp,
            validate: cr3bp::validate,
            example: cr3bp::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::cr3bp::Cr3bpOrbitFamilyDto>,
        },
        OperationInfo {
            operation: "cr3bp-manifold",
            domain: "cr3bp",
            summary: "Compute stable/unstable manifolds of a CR3BP orbit",
            needs_spice: false,
            implemented: true,
            run: run_cr3bp,
            validate: cr3bp::validate,
            example: cr3bp::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::cr3bp::Cr3bpManifoldDto>,
        },
        OperationInfo {
            operation: "cr3bp-center-manifold",
            domain: "cr3bp",
            summary: "Compute the CR3BP center manifold normal form",
            needs_spice: false,
            implemented: true,
            run: run_cr3bp,
            validate: cr3bp::validate,
            example: cr3bp::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::cr3bp::Cr3bpCenterManifoldDto>,
        },
        OperationInfo {
            operation: "cr3bp-center-manifold-map",
            domain: "cr3bp",
            summary: "Evaluate the CR3BP center-manifold Poincare map",
            needs_spice: false,
            implemented: true,
            run: run_cr3bp,
            validate: cr3bp::validate,
            example: cr3bp::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::cr3bp::Cr3bpCenterManifoldMapDto>,
        },
        OperationInfo {
            operation: "cr3bp-center-manifold-lift",
            domain: "cr3bp",
            summary: "Lift center-manifold coordinates to full phase space",
            needs_spice: false,
            implemented: true,
            run: run_cr3bp,
            validate: cr3bp::validate,
            example: cr3bp::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::cr3bp::Cr3bpCenterManifoldLiftDto>,
        },
        OperationInfo {
            operation: "cr3bp-state-geometry",
            domain: "cr3bp",
            summary: "Compute CR3BP state geometry (energy, Jacobi constant, etc.)",
            needs_spice: false,
            implemented: true,
            run: run_cr3bp,
            validate: cr3bp::validate,
            example: cr3bp::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::cr3bp::Cr3bpStateGeometryDto>,
        },
        OperationInfo {
            operation: "cr3bp-heteroclinic",
            domain: "cr3bp",
            summary: "Find CR3BP heteroclinic connections",
            needs_spice: false,
            implemented: true,
            run: run_cr3bp,
            validate: cr3bp::validate,
            example: cr3bp::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::cr3bp::Cr3bpHeteroclinicDto>,
        },
        // Continuation / correction
        OperationInfo {
            operation: "continuation",
            domain: "continuation",
            summary: "Numerical continuation of a solution family",
            needs_spice: false,
            implemented: true,
            run: run_dynamics,
            validate: dynamics::validate,
            example: dynamics::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::dynamics::ContinuationDto>,
        },
        OperationInfo {
            operation: "correct",
            domain: "correction",
            summary: "Differential correction of a trajectory or orbit",
            needs_spice: false,
            implemented: true,
            run: run_dynamics,
            validate: dynamics::validate,
            example: dynamics::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::dynamics::CorrectionDto>,
        },
        // Access / coverage / ground-track
        OperationInfo {
            operation: "access",
            domain: "access",
            summary: "Compute access windows between observer and target",
            needs_spice: true,
            implemented: true,
            run: analysis::run,
            validate: analysis::validate,
            example: analysis::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::analysis::AccessDto>,
        },
        OperationInfo {
            operation: "coverage-grid",
            domain: "coverage",
            summary: "Compute coverage over a geographic grid",
            needs_spice: true,
            implemented: true,
            run: analysis::run,
            validate: analysis::validate,
            example: analysis::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::analysis::CoverageGridDto>,
        },
        OperationInfo {
            operation: "ground-track",
            domain: "coverage",
            summary: "Compute the ground track of a trajectory",
            needs_spice: true,
            implemented: true,
            run: analysis::run,
            validate: analysis::validate,
            example: analysis::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::analysis::GroundTrackDto>,
        },
        // Comms
        OperationInfo {
            operation: "comms-link-budget",
            domain: "comms",
            summary: "Evaluate a static RF link-budget time series over a propagated pass",
            needs_spice: true,
            implemented: true,
            run: comms::run,
            validate: comms::validate,
            example: comms::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::comms::CommsLinkBudgetDto>,
        },
        OperationInfo {
            operation: "comms-contacts",
            domain: "comms",
            summary: "Compute RF-feasible contact windows and a per-sample \
                      az/el/range/range-rate/Doppler/margin series over a propagated pass",
            needs_spice: true,
            implemented: true,
            run: comms::run,
            validate: comms::validate,
            example: comms::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::comms::CommsContactsDto>,
        },
        OperationInfo {
            operation: "simulate-comms",
            domain: "comms",
            summary: "Simulate onboard data generation, recorder fill/drain, and downlinked \
                      volume over RF-feasible contacts (v1: ideal pointing, no power gating)",
            needs_spice: true,
            implemented: true,
            run: comms::run,
            validate: comms::validate,
            example: comms::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::comms::SimulateCommsDto>,
        },
        OperationInfo {
            operation: "comms-schedule",
            domain: "comms",
            summary: "Compute pairwise RF contact opportunities for a constellation over \
                      ground terminals and schedule them greedily against per-station antenna \
                      capacity with setup/teardown gaps.",
            needs_spice: true,
            implemented: true,
            run: comms::run,
            validate: comms::validate,
            example: comms::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::comms::CommsScheduleDto>,
        },
        OperationInfo {
            operation: "simulate-comms-network",
            domain: "comms",
            summary: "Simulate a multi-node store-and-forward comms network (uplink, \
                      downlink, and inter-satellite links; per-destination integer-bit \
                      buffers; greedy/max-flow/CGR routing; FDD/TDD duplex, power gating, \
                      and Tx-to-Rx antenna contention).",
            needs_spice: true,
            implemented: true,
            run: comms::run,
            validate: comms::validate,
            example: comms::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::comms::CommsNetworkDto>,
        },
        // Planning / discovery
        OperationInfo {
            operation: "plan",
            domain: "planning",
            summary: "Build a maneuver/mission plan from a high-level spec",
            needs_spice: false,
            implemented: true,
            run: planning::run,
            validate: planning::validate,
            example: planning::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::planning::PlanningDto>,
        },
        OperationInfo {
            operation: "list-recipes",
            domain: "planning",
            summary: "List available high-level mission recipes",
            needs_spice: false,
            implemented: true,
            run: planning::run,
            validate: planning::validate,
            example: planning::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::planning::PlanningDto>,
        },
    ];

    OPS
}

/// Look up an operation's catalog entry by name.
pub(crate) fn find(operation: &str) -> Option<&'static OperationInfo> {
    operations().iter().find(|info| info.operation == operation)
}

/// The structured error for an operation name absent from the catalog.
fn unknown_operation(operation: &str) -> CliError {
    CliError::unsupported(format!("unknown operation '{operation}'"))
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
/// The catalog entry's `run` handler does the work; a name absent from the
/// catalog returns an `unsupported` [`CliError`].
pub fn dispatch(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    _out: &OutputOptions,
) -> Result<OperationOutput, CliError> {
    match find(operation) {
        Some(info) => (info.run)(operation, spec, ctx, backend),
        None => Err(unknown_operation(operation)),
    }
}

/// Return a canonical example envelope for an operation, when one exists.
pub fn example(operation: &str) -> Option<Value> {
    (find(operation)?.example)(operation)
}

/// Validate an operation `spec` by running its full `into_core` constructor
/// chain *without* invoking the (expensive) service.
///
/// Returns `Ok(())` if the spec is accepted. Operations whose validation path is
/// not yet wired return an `unsupported` [`CliError`] so the caller can report
/// "validation not yet available" distinctly from a genuine validation failure.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    match find(operation) {
        Some(info) => (info.validate)(operation, spec),
        None => Err(unknown_operation(operation)),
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
            "simulate",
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

    #[test]
    fn unknown_operation_is_rejected_by_dispatch_surfaces() {
        let err = validate("does-not-exist", Value::Null).expect_err("unknown op must fail");
        assert_eq!(err.kind, crate::error::ErrorKind::Unsupported);
        assert!(err.message.contains("unknown operation 'does-not-exist'"));
        assert!(example("does-not-exist").is_none());
    }
}
