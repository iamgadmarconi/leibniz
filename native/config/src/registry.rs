//! Operation catalog and dispatch entry point.
//!
//! [`operations`] is the authoritative, static list of every operation the
//! agent-native interface exposes. Each entry advertises whether the operation
//! requires SPICE ephemerides, whether that requirement depends on the input,
//! whether the operation is available in this build, and which output policy
//! it supports. Each row also declares and, when supported, owns its
//! executable-validation strategy. Dispatch executes catalog policy before
//! invoking a handler.
//! The catalog also carries the handlers ([`dispatch`] / [`validate`] /
//! [`example`], plus the schema emitter under the `schema` feature) that route
//! it. Adding an operation means adding one entry here, and every routing
//! surface picks it up by lookup.

use native_core::{runtime::context::Context, simulation::SimulationRun};
use serde_json::Value;

use crate::{OutputOptions, error::CliError};

/// Transport projection selected before an operation constructs its output.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum OutputProjection {
    /// Construct the complete canonical JSON object.
    #[default]
    CanonicalJson,
    /// Construct the NDJSON row projection without the canonical object tree.
    NdjsonRows,
}

/// Run an operation: deserialize its `spec`, lower it, and execute the service.
pub(crate) type RunFn =
    fn(&str, Value, Context<'_>, Backend, OutputProjection) -> Result<OperationOutput, CliError>;
/// Validate an operation's context-free serialized and domain structure.
pub(crate) type ValidateFn = fn(&str, Value) -> Result<(), CliError>;
/// Validate an operation through deterministic executable preparation only.
pub(crate) type ExecutableValidateFn =
    fn(&str, Value, Context<'_>, Backend) -> Result<(), CliError>;
/// Produce the canonical example envelope for an operation, when one exists.
pub(crate) type ExampleFn = fn(&str) -> Option<Value>;
/// Emit the JSON Schema for an operation's spec DTO.
#[cfg(feature = "schema")]
pub(crate) type SchemaFn = fn(&str) -> Result<Value, CliError>;

/// Availability of an operation in the running build.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum OperationAvailability {
    /// The operation has an executable handler in this build.
    Available,
    /// The operation name is reserved but execution is not wired yet.
    Unavailable,
}

/// Backend capability contract enforced by the operation catalog.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum BackendRequirement {
    /// Both the analytic and full SPICE backends satisfy the static policy.
    AnalyticOrFull,
    /// A full SPICE backend is required before the handler may run.
    FullSpice,
    /// The handler/compiler derives the requirement from the deserialized spec.
    InputDependent,
}

/// Output shaping policy supported by an operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum OutputPolicy {
    /// Emit the operation's complete canonical record; shaping is unsupported.
    CanonicalOnly,
}

/// Opaque executable-validation handler retained by a catalog entry.
#[derive(Clone, Copy)]
pub struct ExecutableValidator(ExecutableValidateFn);

impl std::fmt::Debug for ExecutableValidator {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("ExecutableValidator(..)")
    }
}

/// Whether and how an operation supports deterministic executable validation.
///
/// Serialization exposes only the stable `supported` / `unsupported`
/// capability. The supported variant also retains the catalog-owned strategy
/// used by [`validate`] and [`validate_at_level`].
#[derive(Debug, Clone, Copy)]
pub enum ExecutableValidation {
    /// The catalog entry owns a prepare-only executable validator.
    Supported(ExecutableValidator),
    /// Only explicitly requested structural validation is available.
    Unsupported,
}

impl ExecutableValidation {
    const fn supported(handler: ExecutableValidateFn) -> Self {
        Self::Supported(ExecutableValidator(handler))
    }

    /// Whether deterministic executable preparation is available.
    pub const fn is_supported(self) -> bool {
        matches!(self, Self::Supported(_))
    }

    /// Stable serialized capability name.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Supported(_) => "supported",
            Self::Unsupported => "unsupported",
        }
    }

    fn validate(
        self,
        operation: &str,
        spec: Value,
        ctx: Context<'_>,
        backend: Backend,
    ) -> Result<(), CliError> {
        match self {
            Self::Supported(validator) => (validator.0)(operation, spec, ctx, backend),
            Self::Unsupported => Err(CliError::unsupported(format!(
                "executable validation is not available for operation '{operation}'; use structural validation explicitly instead"
            ))),
        }
    }
}

impl serde::Serialize for ExecutableValidation {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        serializer.serialize_str(self.as_str())
    }
}

/// Metadata describing a single operation in the catalog, together with the
/// handlers that route it. Handler fields are skipped during serialization.
#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct OperationInfo {
    /// Stable operation name (e.g. `"propagate"`, `"cr3bp-manifold"`).
    pub operation: &'static str,
    /// Coarse domain grouping (e.g. `"propagation"`, `"transfer"`, `"cr3bp"`).
    pub domain: &'static str,
    /// One-line human summary.
    pub summary: &'static str,
    /// Whether this build has an executable implementation.
    pub availability: OperationAvailability,
    /// Static or input-dependent backend capability requirement.
    pub backend_requirement: BackendRequirement,
    /// Output shaping behavior enforced before handler dispatch.
    pub output_policy: OutputPolicy,
    /// Whether this operation has a prepare-only executable validator.
    pub executable_validation: ExecutableValidation,
    /// Run the operation.
    #[serde(skip)]
    pub(crate) run: RunFn,
    /// Validate the operation's context-free structure.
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

impl OperationInfo {
    /// Whether this operation can execute in the running build.
    pub fn is_available(self) -> bool {
        self.availability == OperationAvailability::Available
    }

    /// Whether the catalog's static policy requires a full SPICE backend.
    pub fn requires_full_spice(self) -> bool {
        self.backend_requirement == BackendRequirement::FullSpice
    }

    /// Whether this operation can run deterministic executable preparation.
    pub fn supports_executable_validation(self) -> bool {
        self.executable_validation.is_supported()
    }

    pub(crate) fn enforce_availability(self) -> Result<(), CliError> {
        if self.is_available() {
            return Ok(());
        }
        Err(CliError::unsupported(format!(
            "operation '{}' is unavailable in this build",
            self.operation
        )))
    }

    fn enforce_backend(self, backend: Backend) -> Result<(), CliError> {
        if !self.requires_full_spice() || backend.is_full() {
            return Ok(());
        }
        Err(CliError::config(format!(
            "operation '{}' requires a real SPICE backend according to its catalog policy; \
             the analytic backend cannot supply this. Pass --cspice <cspice-dll> together with \
             --kernels-dir (or set LEIBNIZ_KERNELS / LEIBNIZ_DATA)",
            self.operation
        ))
        .at("/spec"))
    }

    fn enforce_output(self, output: &OutputOptions) -> Result<(), CliError> {
        match self.output_policy {
            OutputPolicy::CanonicalOnly => {
                if output.include.is_some() {
                    return Err(CliError::unsupported(format!(
                        "operation '{}' emits one complete canonical record; output.include is not supported",
                        self.operation
                    ))
                    .at("/output/include"));
                }
                if output.trajectory_format.is_some() {
                    return Err(CliError::unsupported(format!(
                        "operation '{}' emits its canonical trajectory representation; output.trajectory_format is not supported",
                        self.operation
                    ))
                    .at("/output/trajectory_format"));
                }
                Ok(())
            }
        }
    }

    /// Enforce the catalog policy shared by executable validation and dispatch.
    ///
    /// Check order is part of the public error contract: availability first,
    /// then backend capability, then output shaping. Keeping that order here
    /// prevents the two executable entry points from disagreeing when a request
    /// violates more than one policy at once.
    fn enforce_executable_policy(
        self,
        backend: Backend,
        output: &OutputOptions,
    ) -> Result<(), CliError> {
        self.enforce_availability()?;
        self.enforce_backend(backend)?;
        self.enforce_output(output)
    }

    fn validate_executable(
        self,
        spec: Value,
        ctx: Context<'_>,
        backend: Backend,
    ) -> Result<(), CliError> {
        self.executable_validation
            .validate(self.operation, spec, ctx, backend)
    }
}

// ── Handler adapters ─────────────────────────────────────────────────────────
//
// Per-module entry points that already match the shared handler signatures are
// referenced directly in the catalog; the adapters below bridge the ones whose
// signatures differ (no `operation` name, no `Context`, …).

fn run_simulate(
    _operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    crate::operations::simulate::run_with_projection(spec, ctx, backend, projection)
}

fn validate_simulate(_operation: &str, spec: Value) -> Result<(), CliError> {
    crate::operations::simulate::validate_structural(spec)
}

fn validate_executable_simulate(
    _operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<(), CliError> {
    crate::operations::simulate::validate(spec, ctx, backend)
}

fn example_simulate(_operation: &str) -> Option<Value> {
    Some(crate::operations::simulate::example())
}

fn run_assess(
    _operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    crate::operations::assess::run_with_projection(spec, ctx, backend, projection)
}

fn validate_assess(_operation: &str, spec: Value) -> Result<(), CliError> {
    crate::operations::assess::validate(spec)
}

fn example_assess(_operation: &str) -> Option<Value> {
    Some(crate::operations::assess::example())
}

fn run_unimplemented_transfer(
    operation: &str,
    _spec: Value,
    _ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match projection {
        OutputProjection::CanonicalJson | OutputProjection::NdjsonRows => {
            Err(crate::operations::transfers::unsupported(operation))
        }
    }
}

fn validate_unimplemented_transfer(operation: &str, _spec: Value) -> Result<(), CliError> {
    Err(crate::operations::transfers::unsupported(operation))
}

fn run_cr3bp(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    crate::operations::cr3bp::run_with_projection(operation, spec, ctx, projection)
}

fn run_dynamics(
    operation: &str,
    spec: Value,
    _ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    crate::operations::dynamics::run_with_projection(operation, spec, projection)
}

fn run_transfer(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    crate::operations::transfers::run_with_projection(operation, spec, ctx, backend, projection)
}

fn run_analysis(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    crate::operations::analysis::run_with_projection(operation, spec, ctx, backend, projection)
}

fn run_comms(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    crate::operations::comms::run_with_projection(operation, spec, ctx, backend, projection)
}

fn run_planning(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    crate::operations::planning::run_with_projection(operation, spec, ctx, backend, projection)
}

fn run_power(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    crate::operations::power::run_with_projection(operation, spec, ctx, backend, projection)
}

/// The full, authoritative catalog of operations.
pub fn operations() -> &'static [OperationInfo] {
    use crate::operations::{analysis, comms, cr3bp, dynamics, planning, power, transfers};
    #[cfg(feature = "schema")]
    use crate::schema::{
        TransferFlybySchema, TransferLambertSchema, TransferMgaEnumerationSchema,
        TransferPorkchopSchema, TransferTisserandSchema, schema_of, unavailable,
    };

    static OPS: &[OperationInfo] = &[
        OperationInfo {
            operation: "simulate",
            domain: "simulation",
            summary: "Unified spacecraft-centric simulation over one scenario and one or more spacecraft",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::InputDependent,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::supported(validate_executable_simulate),
            run: run_simulate,
            validate: validate_simulate,
            example: example_simulate,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::SimulationDto>,
        },
        // Payload assessment
        OperationInfo {
            operation: "assess-payload",
            domain: "adcs",
            summary: "Payload pointing/agility/budget/achieved-access assessment over an embedded closed-loop AOCS component",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::supported(transfers::validate),
            run: run_transfer,
            validate: transfers::validate_structural,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferLambertSchema>,
        },
        OperationInfo {
            operation: "transfer-porkchop",
            domain: "transfer",
            summary: "Compute a porkchop grid of departure/arrival transfers",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::supported(transfers::validate),
            run: run_transfer,
            validate: transfers::validate_structural,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferPorkchopSchema>,
        },
        OperationInfo {
            operation: "transfer-mga-named",
            domain: "transfer",
            summary: "Multi-gravity-assist transfer along a named body sequence",
            availability: OperationAvailability::Unavailable,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::supported(transfers::validate),
            run: run_transfer,
            validate: transfers::validate_structural,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferMgaEnumerationSchema>,
        },
        OperationInfo {
            operation: "transfer-mga-propagation",
            domain: "transfer",
            summary: "Propagated multi-gravity-assist transfer trajectory",
            availability: OperationAvailability::Unavailable,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Unavailable,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::supported(transfers::validate),
            run: run_transfer,
            validate: transfers::validate_structural,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferFlybySchema>,
        },
        OperationInfo {
            operation: "transfer-tisserand",
            domain: "transfer",
            summary: "Tisserand-graph transfer exploration",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::supported(transfers::validate),
            run: run_transfer,
            validate: transfers::validate_structural,
            example: transfers::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<TransferTisserandSchema>,
        },
        // CR3BP
        OperationInfo {
            operation: "cr3bp-libration-points",
            domain: "cr3bp",
            summary: "Compute the five libration points of a CR3BP system",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::AnalyticOrFull,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
            run: run_analysis,
            validate: analysis::validate,
            example: analysis::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::analysis::AccessDto>,
        },
        OperationInfo {
            operation: "coverage-grid",
            domain: "coverage",
            summary: "Compute coverage over a geographic grid",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
            run: run_analysis,
            validate: analysis::validate,
            example: analysis::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::analysis::CoverageGridDto>,
        },
        OperationInfo {
            operation: "ground-track",
            domain: "coverage",
            summary: "Compute the ground track of a trajectory",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
            run: run_analysis,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
            run: run_comms,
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
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
            run: run_comms,
            validate: comms::validate,
            example: comms::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::comms::CommsContactsDto>,
        },
        OperationInfo {
            operation: "comms-schedule",
            domain: "comms",
            summary: "Compute pairwise RF contact opportunities for a constellation over \
                      ground terminals and schedule them greedily against per-station antenna \
                      capacity with setup/teardown gaps.",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
            run: run_comms,
            validate: comms::validate,
            example: comms::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::comms::CommsScheduleDto>,
        },
        // Power
        OperationInfo {
            operation: "simulate-power",
            domain: "power",
            summary: "Simulate the spacecraft electrical power subsystem (solar array, \
                      battery, EPS bus, load timeline) over a propagated trajectory",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::FullSpice,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
            run: run_power,
            validate: power::validate,
            example: power::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::power::SimulatePowerDto>,
        },
        // Planning / discovery
        OperationInfo {
            operation: "plan",
            domain: "planning",
            summary: "Build a maneuver/mission plan from a high-level spec",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::InputDependent,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
            run: run_planning,
            validate: planning::validate,
            example: planning::example,
            #[cfg(feature = "schema")]
            schema: schema_of::<crate::dto::planning::PlanningDto>,
        },
        OperationInfo {
            operation: "list-recipes",
            domain: "planning",
            summary: "List available high-level mission recipes",
            availability: OperationAvailability::Available,
            backend_requirement: BackendRequirement::InputDependent,
            output_policy: OutputPolicy::CanonicalOnly,
            executable_validation: ExecutableValidation::Unsupported,
            run: run_planning,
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

/// Depth of deterministic validation requested by a caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ValidationLevel {
    /// Deserialize and lower through domain constructors only.
    ///
    /// This level does not claim that runtime capabilities can prepare the
    /// request for execution.
    Structural,
    /// Run every deterministic preparation/compilation gate using the active
    /// [`Context`] and [`Backend`], but do not integrate, solve, or optimize.
    Executable,
}

impl ValidationLevel {
    /// Stable machine-readable name used by CLI validation responses.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Structural => "structural",
            Self::Executable => "executable",
        }
    }
}

impl Default for ValidationLevel {
    fn default() -> Self {
        Self::Executable
    }
}

/// Output of a successful operation.
///
/// Exactly one transport projection is retained. Materialized row operations
/// carry a compact status object plus their rows. Unified simulation instead
/// retains its typed run so the CLI can serialize each row directly from the
/// run without constructing a second full JSON tree.
#[derive(Debug, Clone)]
pub struct OperationOutput {
    /// The primary single-object JSON result.
    pub json: Value,
    /// Optional materialized NDJSON rows. Unified simulation keeps this
    /// `None` and exposes its typed source through [`Self::simulation_row_source`].
    pub rows: Option<Vec<Value>>,
    simulation_rows: Option<SimulationRun>,
}

impl OperationOutput {
    /// Build an output carrying only a single JSON object.
    pub fn single(json: Value) -> Self {
        Self {
            json,
            rows: None,
            simulation_rows: None,
        }
    }

    /// Build an explicitly selected NDJSON row projection.
    ///
    /// The compact status value supplies framing metadata and is never a
    /// substitute for the operation's canonical JSON record. Callers obtain
    /// this shape only through [`dispatch_with_projection`] with
    /// [`OutputProjection::NdjsonRows`].
    pub fn row_stream(ok: bool, rows: Vec<Value>) -> Self {
        Self {
            json: serde_json::json!({ "ok": ok }),
            rows: Some(rows),
            simulation_rows: None,
        }
    }

    /// Build a lazily serialized NDJSON projection over a typed simulation run.
    pub(crate) fn simulation_row_stream(run: SimulationRun) -> Self {
        Self {
            json: serde_json::json!({ "ok": true }),
            rows: None,
            simulation_rows: Some(run),
        }
    }

    /// Borrow the typed simulation source retained for lazy NDJSON emission.
    pub fn simulation_row_source(&self) -> Option<&SimulationRun> {
        self.simulation_rows.as_ref()
    }

    /// Whether this output has a row projection.
    pub fn has_rows(&self) -> bool {
        self.rows.is_some() || self.simulation_rows.is_some()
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
    output: &OutputOptions,
) -> Result<OperationOutput, CliError> {
    dispatch_with_projection(
        operation,
        spec,
        ctx,
        backend,
        output,
        OutputProjection::CanonicalJson,
    )
}

/// Dispatch an operation with an explicit transport projection.
///
/// Operation lookup and policy enforcement remain identical to [`dispatch`];
/// the catalog-owned handler receives the projection only after those gates.
/// This keeps the operation catalog as the sole routing authority.
pub fn dispatch_with_projection(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    output: &OutputOptions,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let info = find(operation).ok_or_else(|| unknown_operation(operation))?;
    info.enforce_executable_policy(backend, output)?;
    (info.run)(operation, spec, ctx, backend, projection)
}

/// Return a canonical example envelope for an operation, when one exists.
pub fn example(operation: &str) -> Option<Value> {
    let info = find(operation)?;
    info.is_available()
        .then(|| (info.example)(operation))
        .flatten()
}

/// Validate only an operation's serialized and domain structure.
///
/// This explicitly named API is for schema/example tooling that has no runtime
/// context. It does not claim the request is executable.
pub fn validate_structural(
    operation: &str,
    spec: Value,
    output: &OutputOptions,
) -> Result<(), CliError> {
    let info = find(operation).ok_or_else(|| unknown_operation(operation))?;
    info.enforce_availability()?;
    info.enforce_output(output)?;
    (info.validate)(operation, spec)
}

/// Validate an operation through executable preparation using the same
/// context and backend capabilities as [`dispatch`].
///
/// This is the default validation contract. It never integrates, solves, or
/// optimizes the request.
pub fn validate(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    output: &OutputOptions,
) -> Result<(), CliError> {
    validate_at_level(
        operation,
        spec,
        ctx,
        backend,
        ValidationLevel::Executable,
        output,
    )
}

/// Validate an operation at an explicitly selected [`ValidationLevel`].
pub fn validate_at_level(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    level: ValidationLevel,
    output: &OutputOptions,
) -> Result<(), CliError> {
    let info = find(operation).ok_or_else(|| unknown_operation(operation))?;
    if level == ValidationLevel::Structural {
        info.enforce_availability()?;
        info.enforce_output(output)?;
        return (info.validate)(operation, spec);
    }
    info.enforce_executable_policy(backend, output)?;
    info.validate_executable(spec, ctx, backend)
}

#[cfg(test)]
mod tests {
    use native_core::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::errors::LeibnizResult,
    };

    use super::*;

    struct TestSpice;

    impl SpiceBackend for TestSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn rust_function_body<'a>(source: &'a str, declaration: &str) -> &'a str {
        let declaration_start = source
            .find(declaration)
            .unwrap_or_else(|| panic!("missing Rust function `{declaration}`"));
        let open = declaration_start
            + source[declaration_start..]
                .find('{')
                .unwrap_or_else(|| panic!("missing body for Rust function `{declaration}`"));
        let mut depth = 0_u32;
        for (offset, character) in source[open..].char_indices() {
            match character {
                '{' => depth += 1,
                '}' => {
                    depth -= 1;
                    if depth == 0 {
                        return &source[open + 1..open + offset];
                    }
                }
                _ => {}
            }
        }
        panic!("unterminated Rust function `{declaration}`");
    }

    #[test]
    fn catalog_is_nonempty_and_simulate_is_implemented() {
        let ops = operations();
        assert!(!ops.is_empty());
        let simulate = ops
            .iter()
            .find(|o| o.operation == "simulate")
            .expect("simulate must be in the catalog");
        assert!(simulate.is_available(), "simulate should be available");
        assert!(
            ops.iter().all(|o| o.operation != "propagate"),
            "legacy scalar propagate must not be in the catalog"
        );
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
        let err = validate_structural("does-not-exist", Value::Null, &OutputOptions::default())
            .expect_err("unknown op must fail");
        assert_eq!(err.kind, crate::error::ErrorKind::Unsupported);
        assert!(err.message.contains("unknown operation 'does-not-exist'"));
        assert!(example("does-not-exist").is_none());
    }

    #[test]
    fn executable_is_the_default_validation_level() {
        assert_eq!(ValidationLevel::default(), ValidationLevel::Executable);
        assert_eq!(ValidationLevel::Structural.as_str(), "structural");
        assert_eq!(ValidationLevel::Executable.as_str(), "executable");
    }

    #[test]
    fn catalog_serializes_complete_executable_policy() {
        let values = serde_json::to_value(operations())
            .expect("catalog must serialize")
            .as_array()
            .expect("catalog must be an array")
            .clone();

        for value in values {
            let object = value
                .as_object()
                .expect("operation metadata must be an object");
            assert!(object.contains_key("availability"));
            assert!(object.contains_key("backend_requirement"));
            assert_eq!(object["output_policy"], "canonical_only");
            assert!(matches!(
                object["executable_validation"].as_str(),
                Some("supported" | "unsupported")
            ));
            assert!(!object.contains_key("implemented"));
            assert!(!object.contains_key("needs_spice"));
        }
    }

    #[test]
    fn catalog_executable_validation_support_matches_documented_operations() {
        let supported: Vec<&str> = operations()
            .iter()
            .copied()
            .filter(|info| info.supports_executable_validation())
            .map(|info| info.operation)
            .collect();

        assert_eq!(
            supported,
            [
                "simulate",
                "transfer-lambert",
                "transfer-porkchop",
                "transfer-mga-enumeration",
                "transfer-flyby",
                "transfer-tisserand",
            ]
        );
    }

    #[test]
    fn supported_executable_validation_reaches_catalog_handler() {
        let spice = TestSpice;
        let bodies = BodyRegistry::new();

        for info in operations()
            .iter()
            .copied()
            .filter(|info| info.supports_executable_validation())
        {
            let error = validate(
                info.operation,
                Value::Null,
                Context::new(&spice, &bodies),
                Backend::Full,
                &OutputOptions::default(),
            )
            .expect_err("null spec must reach the catalog executable validator");

            assert_eq!(
                error.kind,
                crate::error::ErrorKind::Parse,
                "{} did not reach its executable validator: {error}",
                info.operation
            );
        }
    }

    #[test]
    fn available_operations_without_executable_validation_report_unsupported() {
        let spice = TestSpice;
        let bodies = BodyRegistry::new();

        for info in operations()
            .iter()
            .copied()
            .filter(|info| info.is_available() && !info.supports_executable_validation())
        {
            let error = validate(
                info.operation,
                Value::Null,
                Context::new(&spice, &bodies),
                Backend::Full,
                &OutputOptions::default(),
            )
            .expect_err("unsupported executable validation must fail before parsing");

            assert_eq!(error.kind, crate::error::ErrorKind::Unsupported);
            assert!(error.message.contains(info.operation));
            assert!(error.message.contains("use structural validation"));
        }
    }

    #[test]
    fn executable_validation_dispatch_is_catalog_driven() {
        let source = include_str!("registry.rs");
        let body = rust_function_body(source, "pub fn validate_at_level(");

        for forbidden in [
            "match operation",
            "starts_with",
            "\"simulate\"",
            "\"transfer-",
        ] {
            assert!(
                !body.contains(forbidden),
                "validate_at_level must not route by operation name token `{forbidden}`"
            );
        }
        assert!(body.contains("info.validate_executable(spec, ctx, backend)"));
    }

    #[test]
    fn unavailable_catalog_entries_fail_before_handler_deserialization() {
        let spice = TestSpice;
        let bodies = BodyRegistry::new();

        for info in operations()
            .iter()
            .copied()
            .filter(|info| !info.is_available())
        {
            let error = dispatch(
                info.operation,
                serde_json::json!({ "must_not_be_deserialized": true }),
                Context::new(&spice, &bodies),
                Backend::Full,
                &OutputOptions::default(),
            )
            .expect_err("unavailable operation must fail in catalog preflight");

            assert_eq!(error.kind, crate::error::ErrorKind::Unsupported);
            assert!(error.message.contains("unavailable in this build"));
        }
    }

    #[test]
    fn full_spice_catalog_entries_reject_analytic_backend_before_handlers() {
        let spice = TestSpice;
        let bodies = BodyRegistry::new();

        for info in operations()
            .iter()
            .copied()
            .filter(|info| info.is_available() && info.requires_full_spice())
        {
            let error = dispatch(
                info.operation,
                serde_json::json!({ "must_not_be_deserialized": true }),
                Context::new(&spice, &bodies),
                Backend::AnalyticOnly,
                &OutputOptions::default(),
            )
            .expect_err("full-SPICE catalog policy must reject analytic backend");

            assert_eq!(error.kind, crate::error::ErrorKind::Config);
            assert_eq!(error.path.as_deref(), Some("/spec"));
            assert!(error.message.contains(info.operation));
            assert!(error.message.contains("catalog policy"));
        }
    }

    #[test]
    fn executable_validation_enforces_catalog_backend_before_handler_routing() {
        let spice = TestSpice;
        let bodies = BodyRegistry::new();
        let error = validate_at_level(
            "access",
            Value::Null,
            Context::new(&spice, &bodies),
            Backend::AnalyticOnly,
            ValidationLevel::Executable,
            &OutputOptions::default(),
        )
        .expect_err("catalog capability must fail before executable handler routing");

        assert_eq!(error.kind, crate::error::ErrorKind::Config);
        assert!(error.message.contains("catalog policy"));
    }

    #[test]
    fn input_dependent_backend_policy_is_explicit_and_delegates_to_spec_preflight() {
        for operation in ["simulate", "plan", "list-recipes"] {
            let info = find(operation).expect("input-dependent operation must be catalogued");
            assert_eq!(info.backend_requirement, BackendRequirement::InputDependent);
        }

        let spice = TestSpice;
        let bodies = BodyRegistry::new();
        let error = dispatch(
            "simulate",
            Value::Null,
            Context::new(&spice, &bodies),
            Backend::AnalyticOnly,
            &OutputOptions::default(),
        )
        .expect_err("null spec must reach the simulate deserializer");
        assert_eq!(error.kind, crate::error::ErrorKind::Parse);
    }

    #[test]
    fn canonical_output_policy_rejects_include_before_handler() {
        let spice = TestSpice;
        let bodies = BodyRegistry::new();
        let output = OutputOptions {
            include: Some(vec!["trajectory".to_string()]),
            trajectory_format: None,
        };
        let error = dispatch(
            "simulate",
            Value::Null,
            Context::new(&spice, &bodies),
            Backend::AnalyticOnly,
            &output,
        )
        .expect_err("unsupported include must fail before parsing the spec");

        assert_eq!(error.kind, crate::error::ErrorKind::Unsupported);
        assert_eq!(error.path.as_deref(), Some("/output/include"));
    }

    #[test]
    fn canonical_output_policy_rejects_trajectory_format_before_handler() {
        let spice = TestSpice;
        let bodies = BodyRegistry::new();
        let output = OutputOptions {
            include: None,
            trajectory_format: Some("compact".to_string()),
        };
        let error = dispatch(
            "simulate",
            Value::Null,
            Context::new(&spice, &bodies),
            Backend::AnalyticOnly,
            &output,
        )
        .expect_err("unsupported trajectory format must fail before parsing the spec");

        assert_eq!(error.kind, crate::error::ErrorKind::Unsupported);
        assert_eq!(error.path.as_deref(), Some("/output/trajectory_format"));
    }

    #[test]
    fn validation_and_dispatch_enforce_the_same_output_policy_before_handlers() {
        let output = OutputOptions {
            include: Some(vec!["trajectory".to_string()]),
            trajectory_format: None,
        };
        let structural = validate_structural("simulate", Value::Null, &output)
            .expect_err("structural validation must reject authored output policy");

        let spice = TestSpice;
        let bodies = BodyRegistry::new();
        let executable = validate(
            "simulate",
            Value::Null,
            Context::new(&spice, &bodies),
            Backend::AnalyticOnly,
            &output,
        )
        .expect_err("executable validation must reject authored output policy");
        let run = dispatch(
            "simulate",
            Value::Null,
            Context::new(&spice, &bodies),
            Backend::AnalyticOnly,
            &output,
        )
        .expect_err("dispatch must reject authored output policy");

        for error in [&structural, &executable, &run] {
            assert_eq!(error.kind, crate::error::ErrorKind::Unsupported);
            assert_eq!(error.path.as_deref(), Some("/output/include"));
            assert_eq!(error.message, run.message);
        }
    }

    #[test]
    fn executable_validation_and_dispatch_share_combined_policy_precedence() {
        let spice = TestSpice;
        let bodies = BodyRegistry::new();
        let output = OutputOptions {
            include: Some(vec!["trajectory".to_string()]),
            trajectory_format: None,
        };

        let executable = validate(
            "access",
            Value::Null,
            Context::new(&spice, &bodies),
            Backend::AnalyticOnly,
            &output,
        )
        .expect_err("backend policy must win before output policy in executable validation");
        let run = dispatch(
            "access",
            Value::Null,
            Context::new(&spice, &bodies),
            Backend::AnalyticOnly,
            &output,
        )
        .expect_err("backend policy must win before output policy in dispatch");

        assert_eq!(executable.kind, crate::error::ErrorKind::Config);
        assert_eq!(executable.path.as_deref(), Some("/spec"));
        assert_eq!(executable.kind, run.kind);
        assert_eq!(executable.path, run.path);
        assert_eq!(executable.message, run.message);
    }

    #[test]
    fn simulate_parse_error_reports_exact_nested_json_pointer() {
        let mut spec = crate::operations::simulate::example()["spec"].clone();
        spec["spacecraft"][1]["spacecraft"]["mass_kg"] = Value::String("not-a-number".to_string());

        let error = validate_structural("simulate", spec, &OutputOptions::default())
            .expect_err("nested spacecraft type mismatch must fail");

        assert_eq!(error.kind, crate::error::ErrorKind::Parse);
        assert_eq!(
            error.path.as_deref(),
            Some("/spec/spacecraft/1/spacecraft/mass_kg")
        );
    }

    #[test]
    fn comms_parse_error_reports_exact_nested_json_pointer() {
        let mut spec = crate::operations::comms::example("comms-link-budget")
            .expect("comms link budget example")["spec"]
            .clone();
        spec["ground_terminal"]["station"]["lat_deg"] = Value::String("not-a-number".to_string());

        let error = validate_structural("comms-link-budget", spec, &OutputOptions::default())
            .expect_err("nested ground terminal type mismatch must fail");

        assert_eq!(error.kind, crate::error::ErrorKind::Parse);
        assert_eq!(
            error.path.as_deref(),
            Some("/spec/ground_terminal/station/lat_deg")
        );
    }
}
