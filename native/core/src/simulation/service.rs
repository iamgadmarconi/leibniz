//! Public application service for unified spacecraft simulation.

use super::{
    SimulationRun, SimulationSpec,
    kernel::{
        compile::{CompiledSimulation, KernelCompiler},
        scheduler,
    },
};
use crate::runtime::{
    context::Context, errors::LeibnizResult, observability::run_observed,
    parallelism::ParallelismLimit, validation::Validated,
};

/// An opaque, execution-ready simulation plan.
///
/// Preparation resolves the shared clock, constructs deferred object lanes,
/// and runs every static compiler validation gate. It does not resolve runtime
/// providers, initialize stateful FSW stages, or advance simulation time. The
/// plan deliberately exposes no execution method: [`Simulation::run`] remains
/// the single public execution authority.
pub struct PreparedSimulation<'ctx> {
    compiled: CompiledSimulation<'ctx>,
}

impl<'ctx> PreparedSimulation<'ctx> {
    /// Canonical schedule that the prepared simulation would execute.
    pub fn time_grid_s(&self) -> &[f64] {
        self.compiled.time_grid_s()
    }

    /// Number of object lanes in the prepared simulation.
    pub fn spacecraft_count(&self) -> usize {
        self.compiled.spacecraft_count()
    }

    fn into_compiled(self) -> CompiledSimulation<'ctx> {
        self.compiled
    }
}

/// Sole public service for preparing, validating, and running simulations.
///
/// All three operations enter through the same kernel compiler. `prepare`
/// performs structural compilation, `validate` additionally resolves every
/// runtime provider required for execution, and `run` hands the opaque plan to
/// the private scheduler.
///
/// # Examples
///
/// ```no_run
/// use native_core::{
///     runtime::{context::Context, errors::LeibnizResult, validation::Validated},
///     simulation::{Simulation, SimulationRun, SimulationSpec},
/// };
///
/// fn run(
///     spec: Validated<SimulationSpec>,
///     context: Context<'_>,
/// ) -> LeibnizResult<SimulationRun> {
///     Simulation::run(spec, context, None)
/// }
/// ```
///
/// Kernel scheduler types are intentionally not part of the public API:
///
/// ```compile_fail
/// use native_core::simulation::SimulationKernel;
/// ```
///
/// The kernel namespace and its mutable store are private as well:
///
/// ```compile_fail
/// use native_core::simulation::kernel::scheduler;
/// ```
///
/// ```compile_fail
/// use native_core::simulation::ObjectStateStore;
/// ```
pub struct Simulation;

impl Simulation {
    /// Compile a simulation into an opaque plan without beginning execution.
    pub fn prepare<'ctx>(
        spec: Validated<SimulationSpec>,
        context: Context<'ctx>,
    ) -> LeibnizResult<PreparedSimulation<'ctx>> {
        run_observed("simulation.prepare", || {
            KernelCompiler::compile(spec, context).map(|compiled| PreparedSimulation { compiled })
        })
    }

    /// Validate an executable simulation, including runtime provider
    /// resolution, without stateful pipeline initialization or integration.
    pub fn validate(spec: Validated<SimulationSpec>, context: Context<'_>) -> LeibnizResult<()> {
        Self::prepare(spec, context)?
            .into_compiled()
            .validate_runtime_providers()
    }

    /// Prepare and execute a simulation using the requested lane parallelism.
    pub fn run(
        spec: Validated<SimulationSpec>,
        context: Context<'_>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<SimulationRun> {
        let parallelism = ParallelismLimit::new(max_threads)?;
        let lane_count = spec.spacecraft().len();
        let prepared = Self::prepare(spec, context)?;
        scheduler::execute(
            prepared.into_compiled(),
            parallelism.effective_for_work_items(lane_count),
        )
    }
}
