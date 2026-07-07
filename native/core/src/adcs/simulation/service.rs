//! AOCS closed-loop flight-software runtime (K3 pure-FSW strategy).
//!
//! K3 cutover: the ADCS component no longer owns any truth. [`AocsFswRuntime`]
//! is a pure flight-software strategy — it holds the assembled [`FswPipeline`],
//! reads kernel truth (the authoritative `ObjectState` at the tick boundary and
//! the latest dense `TrajectoryInterval`), runs one pipeline tick, and stages
//! actuator commands + telemetry. There is NO owned dynamics, integrator,
//! truth-state vector, or reference-orbit truth model here; the single writer of
//! truth is the lane's trajectory (universal dynamics) component. The runtime
//! keeps only a decode context: an `Option<ReferenceOrbit>` sourced from the
//! lane dynamics spec, used solely to supply position/velocity when decoding an
//! attitude-only rigid-body truth row (coupled layouts read r, v from the
//! translational state block instead).
//!
//! Sub-tick sensing (M5, restored under kernel truth): at tick `k > 0` the
//! runtime samples the latest committed `[t_{k-1}, t_k]` interval on the frozen
//! interior gyro sub-grid ([`build_segment_t_eval`] with tick index `k - 1`) and
//! decodes rows `1..len` — the interior gyro sub-samples of segment `k - 1` plus
//! the boundary truth at `t_k`. Tick 0 senses exactly the initial `ObjectState`
//! at `t_start`. FROZEN grid formula (shared with the `adcs/pipeline.rs` cadence
//! docs): with interior multiplicity `m` and `sub_dt = control_dt_s / m as f64`,
//! tick `k`'s `t_eval` is `t_k = t_start + k as f64 * dt`, then
//! `t_k + j as f64 * sub_dt` for `j = 1..m-1`, then the boundary EXACTLY
//! `t_(k+1) = t_start + (k + 1) as f64 * dt` — multiplicative, never accumulated.
//!
//! KNOWLEDGE SEAM (deliberate): the FSW environment's magnetic field
//! (`AocsEnvironmentSpec.magnetic_field`, what the flight software believes) and
//! the TRUTH actuator field consumed by the lane dynamics are configured
//! independently and MAY differ — that mismatch models magnetic-field knowledge
//! error. The truth field is a lane property (see `simulation/trajectory.rs`);
//! the ADCS actuator suite carries no truth field.
//!
//! The event-free segment / integrator helpers ([`step_event_free_segment`],
//! [`build_segment_t_eval`], [`decode_truth`], [`renormalize_quat_block`]) and
//! the FSW-assembly helpers ([`build_allocator_chain`], [`build_fsw_pipeline`],
//! [`record_nav_tick`], [`HeldCommands`]) remain crate-internal seams reused by
//! the RPO component runtime.

use nalgebra::{Cholesky, SMatrix, SVector};

use super::{
    nav_telemetry::{NavCovarianceRow, NavTelemetry, NavTelemetryRecorder},
    request::{AocsComponentRunRequest, EstimatorConfig},
    telemetry::AocsTelemetryRecorder,
};
use crate::{
    adcs::{
        allocation::{
            AllocationFeedback, AllocationResult, CmgSteeringAllocator, CmgSteeringConfig,
            CompositeAllocator, MtqAllocator, RcsAllocator, RcsAllocatorConfig, TorqueAllocator,
            WheelAllocatorConfig, WheelPseudoinverseAllocator,
        },
        control::{
            ControllerConfig, ControllerOutput, ControllerRegistry, MomentumManager,
            MomentumManagerConfig,
        },
        estimation::{AttitudeEstimator, AttitudeTruth, Mekf, PerfectNav},
        guidance::ModeManager,
        pipeline::{FswPipeline, FswTickOutput},
        sensors::{
            AocsEnvironmentSpec, SensorSuiteSpec, build_aocs_environment, build_sensor_suite,
        },
    },
    analysis::adcs::AdcsTelemetryView,
    dynamics::{
        attitude::{
            ActuatorSuiteSpec,
            commands::{ActuatorCommandSource, ActuatorCommands},
            reference_orbit::ReferenceOrbit,
            rigid_body::RigidBodyDynamics,
            state,
        },
        integrators::IntegratorConfig,
        maneuvers::segment::propagate_segment,
        propagation::EventOptions,
    },
    math::numerics::{
        math::sub3,
        quaternion::{Quat, quat_error, quat_normalize, quat_rotation_vector},
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        validation::Validated,
    },
    simulation::kernel::TrajectoryInterval,
};

/// 6x6 matrix for the NEES covariance solve (nalgebra stays inside this
/// file; telemetry carries plain arrays).
type NavMat6 = SMatrix<f64, 6, 6>;
/// 6-vector for the NEES error stack.
type NavVec6 = SVector<f64, 6>;

/// Absolute tolerance for matching a kernel-supplied truth sample to the
/// runtime's expected tick time (frozen `ClockPlan::ENDPOINT_TOL_S`).
const AUTHORITATIVE_STATE_TIME_TOL_S: f64 = 1.0e-9;

/// Closed-loop ADCS component-run response.
#[derive(Debug, Clone)]
pub struct AocsComponentRunResponse {
    /// Recorded telemetry (frozen SoA contract, `analysis/adcs` — the
    /// frozen FSW-analysis seam).
    pub telemetry: AdcsTelemetryView,
    /// Final truth state in the canonical flat layout order.
    pub final_state_flat: Vec<f64>,
    /// Final simulation time, seconds.
    pub t_final_s: f64,
    /// Master determinism seed the run used.
    pub seed: u64,
    /// Navigation telemetry (M5): one row per control tick, no terminal
    /// row; covariance-family channels empty for estimators without a
    /// covariance (`PerfectNav`).
    pub nav: NavTelemetry,
}

/// Constant per-segment command source: one command set for ALL `t`, no
/// discontinuities.
///
/// A constant source per segment IS the exact ZOH. The M3 endpoint-leakage
/// hazard (see the `ZohCommandSchedule` module docs in
/// `dynamics/attitude/commands.rs`: a raw right-continuous lookup hands the
/// NEXT command to integrator stages evaluated exactly at a segment's
/// closed right endpoint) cannot occur here, because the source never
/// changes inside a segment — the RPO truth runtime swaps it only BETWEEN
/// segments via `RigidBodyDynamics::set_command_source`.
pub(crate) struct HeldCommands(pub(crate) ActuatorCommands);

impl ActuatorCommandSource for HeldCommands {
    fn commands_at(&self, _t: f64) -> Option<&ActuatorCommands> {
        Some(&self.0)
    }

    fn discontinuity_times(&self) -> &[f64] {
        &[]
    }
}

/// Prepared (compiled) closed-loop ADCS component run. Internal representation
/// is owned by the ADCS component kernel.
///
/// K3: pure FSW — carries the assembled pipeline, the rigid-body layout, and the
/// attitude-only decode context (`reference_orbit`). No dynamics, integrator, or
/// truth-state vector.
pub struct PreparedAocsComponentRun {
    /// Assembled FSW pipeline.
    pipeline: FswPipeline,
    /// Rigid-body layout (attitude-only or coupled).
    layout: RigidBodyLayout,
    /// Reference orbit used only to decode position/velocity for attitude-only
    /// layouts (`None` for coupled layouts, whose translational block carries
    /// r, v). Sourced from the lane dynamics spec, not owned truth.
    reference_orbit: Option<ReferenceOrbit>,
    /// Simulation start time, seconds.
    t_start_s: f64,
    /// Control tick length, seconds.
    control_dt_s: f64,
    /// Number of control ticks.
    tick_count: usize,
    /// Interior gyro multiplicity `m`: truth sub-samples per control tick
    /// (gyro rate over the control rate; 1 when no gyros — the M4
    /// two-point `t_eval`).
    interior_multiplicity: usize,
    /// Master determinism seed.
    seed: u64,
}

/// Engine-owned execution state for one prepared AOCS component.
///
/// K3 pure-FSW strategy: the runtime owns the FSW pipeline and telemetry
/// recorders. It reads kernel truth (`ObjectState` + the latest dense
/// `TrajectoryInterval`) at each tick, runs the pipeline, and stages actuator
/// commands + telemetry, preserving the frozen ADCS response contract.
pub struct AocsFswRuntime {
    pipeline: FswPipeline,
    layout: RigidBodyLayout,
    reference_orbit: Option<ReferenceOrbit>,
    t_start_s: f64,
    control_dt_s: f64,
    tick_count: usize,
    interior_multiplicity: usize,
    seed: u64,
    recorder: AocsTelemetryRecorder,
    nav_recorder: NavTelemetryRecorder,
    last_actuator_commands: Option<ActuatorCommands>,
    next_tick_index: usize,
}

impl AocsFswRuntime {
    /// Initialize the runtime from a prepared AOCS component run.
    pub fn new(prepared: PreparedAocsComponentRun) -> LeibnizResult<Self> {
        let PreparedAocsComponentRun {
            mut pipeline,
            layout,
            reference_orbit,
            t_start_s,
            control_dt_s,
            tick_count,
            interior_multiplicity,
            seed,
        } = prepared;

        let interior_multiplicity = interior_multiplicity.max(1);
        let wheel_count = layout.wheel_count();
        pipeline.initialize(t_start_s)?;

        Ok(Self {
            pipeline,
            layout,
            reference_orbit,
            t_start_s,
            control_dt_s,
            tick_count,
            interior_multiplicity,
            seed,
            recorder: AocsTelemetryRecorder::new(wheel_count, tick_count + 1),
            nav_recorder: NavTelemetryRecorder::new(tick_count),
            last_actuator_commands: None,
            next_tick_index: 0,
        })
    }

    /// Advance one control tick against kernel-published truth.
    ///
    /// `object_state_flat` / `object_time_s` are the authoritative `ObjectState`
    /// at the tick boundary `t_k` (committed by the previous tick's integrate
    /// phase, or the kernel seed at tick 0). `latest_interval` is the latest
    /// committed dense trajectory interval, required for tick `k > 0` (it is the
    /// `[t_{k-1}, t_k]` interval the previous tick integrated). Returns `false`
    /// when the runtime has already consumed every tick.
    pub fn advance_next_tick(
        &mut self,
        object_state_flat: &[f64],
        object_time_s: f64,
        latest_interval: Option<&TrajectoryInterval>,
    ) -> LeibnizResult<bool> {
        if self.next_tick_index >= self.tick_count {
            return Ok(false);
        }

        let k = self.next_tick_index;
        let t_k = self.t_start_s + k as f64 * self.control_dt_s;
        if (object_time_s - t_k).abs() > AUTHORITATIVE_STATE_TIME_TOL_S {
            return Err(LeibnizError::runtime(format!(
                "aocs runtime expected authoritative object state at tick {k} time {t_k} s, got {object_time_s} s",
            )));
        }

        let pending_truths = if k == 0 {
            // Tick 0 senses exactly the initial object state at t_start.
            vec![decode_truth(
                self.layout,
                object_state_flat,
                t_k,
                self.reference_orbit.as_ref(),
            )?]
        } else {
            // Tick k > 0 senses the interior gyro sub-grid of segment k - 1 plus
            // the boundary truth at t_k, sampled from the latest [t_{k-1}, t_k]
            // dense interval — restoring M5 sub-tick sensing under kernel truth.
            let interval = latest_interval.ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "aocs runtime requires the latest trajectory interval at tick {k} (t={t_k} s) but none was published",
                ))
            })?;
            if (interval.end_time_s - t_k).abs() > AUTHORITATIVE_STATE_TIME_TOL_S {
                return Err(LeibnizError::runtime(format!(
                    "aocs runtime trajectory interval is stale at tick {k}: interval end time {} s, tick time {t_k} s",
                    interval.end_time_s,
                )));
            }
            let t_eval = build_segment_t_eval(
                self.t_start_s,
                self.control_dt_s,
                k - 1,
                self.interior_multiplicity,
            );
            let sampled = interval.trajectory.sample_at(&t_eval)?;
            let dim = self.layout.dim();
            let states_flat = sampled.states_flat();
            let times = sampled.times();
            if times.len() != t_eval.len() || states_flat.len() != t_eval.len() * dim {
                return Err(LeibnizError::runtime(format!(
                    "aocs runtime interval resample at tick {k} returned {} rows, expected {} (the full interior sub-sample grid must be evaluated)",
                    times.len(),
                    t_eval.len(),
                )));
            }
            let mut pending = Vec::with_capacity(t_eval.len().saturating_sub(1));
            for j in 1..t_eval.len() {
                let row = &states_flat[j * dim..(j + 1) * dim];
                pending.push(decode_truth(
                    self.layout,
                    row,
                    times[j],
                    self.reference_orbit.as_ref(),
                )?);
            }
            pending
        };

        let boundary = pending_truths.last().ok_or_else(|| {
            LeibnizError::validation("aocs simulation: no pending truth sample at a control tick")
        })?;
        let mut tick_output = self.pipeline.tick(&pending_truths, self.control_dt_s)?;
        self.recorder.record_tick(
            t_k,
            boundary.q_bi,
            boundary.omega_b_rad_s,
            &boundary.wheel_momenta_nms,
            &tick_output,
        )?;

        record_nav_tick(
            &mut self.nav_recorder,
            t_k,
            &tick_output,
            boundary.q_bi,
            &self.pipeline,
        )?;
        self.nav_recorder.record_events(
            std::mem::take(&mut tick_output.update_records),
            std::mem::take(&mut tick_output.dropouts),
        );

        self.last_actuator_commands = Some(tick_output.allocation.commands.clone());
        self.next_tick_index += 1;
        Ok(true)
    }

    /// Last actuator command set issued at the most recently completed tick.
    pub(crate) fn last_actuator_commands(&self) -> Option<&ActuatorCommands> {
        self.last_actuator_commands.as_ref()
    }

    /// Interior sensor sub-grid multiplicity: the number of interior points the
    /// runtime samples per control tick (1 means no sub-grid).
    pub(crate) fn interior_multiplicity(&self) -> usize {
        self.interior_multiplicity
    }

    /// Finish after all ticks and emit the frozen ADCS response.
    ///
    /// `terminal_state_flat` / `terminal_time_s` are the terminal authoritative
    /// `ObjectState` from the kernel store (at `t_final`).
    pub fn finish(
        mut self,
        terminal_state_flat: &[f64],
        terminal_time_s: f64,
    ) -> LeibnizResult<AocsComponentRunResponse> {
        if self.next_tick_index != self.tick_count {
            return Err(LeibnizError::runtime(format!(
                "aocs runtime finish called after {} of {} ticks",
                self.next_tick_index, self.tick_count
            )));
        }

        let t_final_s = self.t_start_s + self.tick_count as f64 * self.control_dt_s;
        if (terminal_time_s - t_final_s).abs() > AUTHORITATIVE_STATE_TIME_TOL_S {
            return Err(LeibnizError::runtime(format!(
                "aocs runtime expected terminal authoritative object state at {t_final_s} s, got {terminal_time_s} s",
            )));
        }
        let terminal_truth = decode_truth(
            self.layout,
            terminal_state_flat,
            t_final_s,
            self.reference_orbit.as_ref(),
        )?;
        let terminal_reference = self.pipeline.terminal_reference(&terminal_truth)?;
        self.recorder.record_terminal(
            t_final_s,
            terminal_truth.q_bi,
            terminal_truth.omega_b_rad_s,
            &terminal_truth.wheel_momenta_nms,
            &terminal_reference,
        )?;
        let telemetry = self.recorder.finish()?;
        let nav = self.nav_recorder.finish()?;

        Ok(AocsComponentRunResponse {
            telemetry,
            final_state_flat: terminal_state_flat.to_vec(),
            t_final_s,
            seed: self.seed,
            nav,
        })
    }
}

/// Crate-internal closed-loop AOCS component compiler.
pub struct AocsComponentCompiler;

impl AocsComponentCompiler {
    /// Compile a validated request into a prepared ADCS component run.
    ///
    /// K3: assembles the FSW pipeline (estimator, sensors, environment,
    /// controller, allocator chain, momentum manager, guidance) and captures the
    /// attitude-only decode context. No truth dynamics are built here.
    pub fn prepare(
        validated: Validated<AocsComponentRunRequest>,
    ) -> LeibnizResult<PreparedAocsComponentRun> {
        let request = validated.into_inner();
        let layout = request.rigid_body.layout;

        let mode_manager = ModeManager::new(&request.guidance, request.slew.clone())?;
        let actuators = request.rigid_body.actuators.as_ref().ok_or_else(|| {
            // Unreachable: request validation enforces an actuator suite.
            LeibnizError::validation(
                "aocs simulation prepare: rigid_body.actuators must declare an \
                 actuator suite",
            )
        })?;
        // Suite-shaped allocator chain and FSW pipeline via the shared adcs
        // simulation helpers: construction is byte-identical to the RPO prepare
        // path. The estimator, allocator chain, momentum manager, sensor suite,
        // environment, and `FswPipeline::new` all live in `build_fsw_pipeline`;
        // only the mode manager (an AOCS timeline here, a phase mode manager
        // under RPO) differs.
        let allocator = build_allocator_chain(
            actuators,
            layout,
            request.cmg_allocator.as_ref(),
            request.allocator,
            request
                .momentum_manager
                .as_ref()
                .and_then(|m| m.rcs.as_ref())
                .is_some(),
            request.rigid_body.mass_properties.com_offset_b_m(),
        )?;
        let pipeline = build_fsw_pipeline(
            &request.estimator,
            &request.sensors,
            &request.environment,
            &request.controller,
            request.momentum_manager.as_ref(),
            actuators,
            mode_manager,
            allocator,
            request.control_dt_s,
            request.seed,
        )?;

        // Attitude-only truth decodes position/velocity from the reference orbit
        // (a lane property, threaded onto `rigid_body.reference_orbit` by the
        // ADCS compile path); coupled layouts read r, v from the translational
        // block and carry no reference orbit.
        let reference_orbit = request.rigid_body.reference_orbit.clone();

        // Interior gyro multiplicity m: every gyro shares one rate m x the
        // control rate (request validation enforced integrality and
        // 1..=100), so the first gyro fixes the sub-grid; no gyros means
        // no interior sub-samples (m = 1, the M4 two-point t_eval).
        let interior_multiplicity = request
            .sensors
            .gyros
            .first()
            .map(|gyro| (gyro.sample_rate_hz() * request.control_dt_s).round() as usize)
            .unwrap_or(1)
            .max(1);

        Ok(PreparedAocsComponentRun {
            pipeline,
            layout,
            reference_orbit,
            t_start_s: request.t_start_s,
            control_dt_s: request.control_dt_s,
            tick_count: request.tick_count,
            interior_multiplicity,
            seed: request.seed,
        })
    }
}

/// Suite-shaping primary allocator wrapper: pads the primary's wheel and
/// CMG gimbal command channels with zeros up to the layout counts, so a
/// CMG-steering primary alongside an (optional, never-commanded) wheel set
/// — or a wheel primary alongside idle CMGs — always produces suite-shaped
/// commands for the truth-side `ActuatorSuite::validate_commands` backstop
/// and the telemetry recorder. For the M4/M5 wheel-only shape the resize is
/// a no-op, preserving bit-identical behavior.
pub(crate) struct SuiteShapedPrimary {
    pub(crate) inner: Box<dyn TorqueAllocator>,
    pub(crate) wheel_count: usize,
    pub(crate) gimbal_count: usize,
}

impl TorqueAllocator for SuiteShapedPrimary {
    fn allocator_id(&self) -> &'static str {
        "suite_shaped_primary"
    }

    fn allocate(
        &mut self,
        output: &ControllerOutput,
        feedback: &AllocationFeedback<'_>,
    ) -> LeibnizResult<AllocationResult> {
        let mut result = self.inner.allocate(output, feedback)?;
        if result.commands.wheel_torques_nm.len() < self.wheel_count {
            result
                .commands
                .wheel_torques_nm
                .resize(self.wheel_count, 0.0);
        }
        if result.commands.cmg_gimbal_rates_rad_s.len() < self.gimbal_count {
            result
                .commands
                .cmg_gimbal_rates_rad_s
                .resize(self.gimbal_count, 0.0);
        }
        Ok(result)
    }
}

/// Decode one truth sample from a flat rigid-body state row via the
/// `state.rs` readers (RAW-row quaternion projection: `normalized_quat`
/// normalizes on read without touching the stored row). Position/velocity
/// come from the leading translational block for coupled layouts, and from
/// the reference orbit sampled at `t_s` for attitude-only layouts.
pub(crate) fn decode_truth(
    layout: RigidBodyLayout,
    y: &[f64],
    t_s: f64,
    reference_orbit: Option<&ReferenceOrbit>,
) -> LeibnizResult<AttitudeTruth> {
    let q_bi = state::normalized_quat(layout, y)?;
    let omega_b_rad_s = state::read_omega(layout, y);
    let wheel_momenta_nms = state::read_wheel_momenta(layout, y).to_vec();
    let gimbal_angles_rad = state::read_gimbal_angles(layout, y).to_vec();
    let (position_i_km, velocity_i_km_s) = match state::translational_block(layout, y) {
        Some(block) => (
            [block[0], block[1], block[2]],
            [block[3], block[4], block[5]],
        ),
        None => reference_orbit
            .ok_or_else(|| {
                // Unreachable: the ADCS compile path pairs `None` with coupled
                // layouts, whose translational block is always present.
                LeibnizError::validation(
                    "aocs simulation: attitude-only truth decode requires a \
                     reference orbit",
                )
            })?
            .state_at(t_s)?,
    };
    Ok(AttitudeTruth {
        t_s,
        q_bi,
        omega_b_rad_s,
        wheel_momenta_nms,
        gimbal_angles_rad,
        position_i_km,
        velocity_i_km_s,
    })
}

/// Build tick `k`'s truth-segment `t_eval` on the interior gyro sub-grid.
///
/// FROZEN grid formula (shared with the `adcs/pipeline.rs` cadence docs):
/// `sub_dt = control_dt_s / m as f64`; the entries are
/// `t_k = t_start + k as f64 * dt`, then `t_k + j as f64 * sub_dt` for
/// `j = 1..m-1`, and the boundary EXACTLY
/// `t_(k+1) = t_start + (k + 1) as f64 * dt` — multiplicative from the
/// tick anchors, never accumulated, so the boundary is bit-identical to
/// the next tick's `t_k`. For `m = 1` this is the M4 two-point `t_eval`.
pub(crate) fn build_segment_t_eval(
    t_start_s: f64,
    control_dt_s: f64,
    tick_index: usize,
    interior_multiplicity: usize,
) -> Vec<f64> {
    let t_k = t_start_s + tick_index as f64 * control_dt_s;
    let t_next = t_start_s + (tick_index + 1) as f64 * control_dt_s;
    let sub_dt = control_dt_s / interior_multiplicity as f64;
    let mut t_eval = Vec::with_capacity(interior_multiplicity + 1);
    t_eval.push(t_k);
    for j in 1..interior_multiplicity {
        t_eval.push(t_k + j as f64 * sub_dt);
    }
    t_eval.push(t_next);
    t_eval
}

/// Record one control tick's navigation telemetry row.
///
/// Estimators without a covariance (`PerfectNav`) record only the base
/// channels — the covariance-family channels stay EMPTY (the frozen M0
/// empty-equals-absent convention). Estimators with a covariance (the M5
/// MEKF) additionally record the covariance diagonal, the bias estimate
/// (zeros when absent), the true attitude error
/// `quat_rotation_vector(quat_error(q_est, q_true))`, and the 6-dof NEES
/// `e6^T P^-1 e6` with `e6 = [attitude_err, b_true - b_est]`, solved via a
/// nalgebra Cholesky factorization of the covariance (a factorization
/// failure is a validation error naming the tick time).
pub(crate) fn record_nav_tick(
    recorder: &mut NavTelemetryRecorder,
    t_k: f64,
    tick_output: &FswTickOutput,
    q_true_bi: Quat,
    pipeline: &FswPipeline,
) -> LeibnizResult<()> {
    let nav = &tick_output.nav;
    let Some(covariance) = nav.covariance else {
        return recorder.record_tick(t_k, nav.q_bi, nav.omega_b_rad_s, None);
    };

    let bias_true = pipeline.first_gyro_true_bias_rad_s().ok_or_else(|| {
        // Unreachable through the request path: EstimatorConfig::Mekf
        // requires at least one gyro, and only estimators with a
        // covariance reach this branch.
        LeibnizError::validation(format!(
            "aocs simulation: the estimator reports a covariance at t = \
             {t_k} s but no sensor provides the true-gyro-bias diagnostic \
             channel needed for the 6-dof NEES",
        ))
    })?;
    let bias_est = nav.gyro_bias_rad_s.unwrap_or([0.0; 3]);
    let attitude_err_rad = quat_rotation_vector(quat_error(nav.q_bi, q_true_bi));
    let bias_err = sub3(bias_true, bias_est);

    let mut p = NavMat6::zeros();
    for (row_index, row) in covariance.iter().enumerate() {
        for (col_index, entry) in row.iter().enumerate() {
            p[(row_index, col_index)] = *entry;
        }
    }
    let cholesky = Cholesky::new(p).ok_or_else(|| {
        LeibnizError::validation(format!(
            "aocs simulation: error-state covariance is not positive \
             definite at tick time {t_k} s (Cholesky factorization failed)",
        ))
    })?;
    let e6 = NavVec6::from([
        attitude_err_rad[0],
        attitude_err_rad[1],
        attitude_err_rad[2],
        bias_err[0],
        bias_err[1],
        bias_err[2],
    ]);
    let nees = e6.dot(&cholesky.solve(&e6));

    recorder.record_tick(
        t_k,
        nav.q_bi,
        nav.omega_b_rad_s,
        Some(NavCovarianceRow {
            bias_est_rad_s: bias_est,
            cov_diag: [
                covariance[0][0],
                covariance[1][1],
                covariance[2][2],
                covariance[3][3],
                covariance[4][4],
                covariance[5][5],
            ],
            attitude_err_rad,
            nees,
        }),
    )
}

/// Renormalize the quaternion block of a segment-handoff state in place
/// (frozen scalar-first Hamilton convention, homed in
/// `math/numerics/quaternion.rs`; mirrors `renormalize_rigid_body_handoff`
/// in `dynamics/propagation/service.rs`).
pub(crate) fn renormalize_quat_block(
    state: &mut [f64],
    layout: RigidBodyLayout,
) -> LeibnizResult<()> {
    let offset = layout.quat_offset();
    if state.len() < offset + 4 {
        return Err(LeibnizError::validation(format!(
            "aocs simulation: segment state length {} is shorter than the \
             layout quaternion block end {}",
            state.len(),
            offset + 4
        )));
    }
    let q = [
        state[offset],
        state[offset + 1],
        state[offset + 2],
        state[offset + 3],
    ];
    let normalized = quat_normalize(q).ok_or_else(|| {
        LeibnizError::validation(
            "aocs simulation: rigid-body quaternion norm degenerated at a \
             control-tick segment boundary",
        )
    })?;
    state[offset..offset + 4].copy_from_slice(&normalized);
    Ok(())
}

/// Build the suite-shaped composite allocator chain shared by the AOCS and
/// RPO prepare paths (Finding 1). The primary is the SR-inverse CMG
/// steering law when a CMG steering config is present, else the wheel
/// pseudoinverse; it is wrapped in [`SuiteShapedPrimary`] so its command
/// channels are always suite-shaped (a CMG primary zero-fills an optional
/// wheel channel and vice versa). Suite magnetorquers add an MTQ stage; an
/// RCS stage is built ONLY when BOTH an RCS suite exists AND a
/// momentum-manager RCS desat config exists (`momentum_has_rcs`) — the
/// `RcsAllocatorConfig` `min_duty` is FROZEN at 0.0 for M6. The composite is
/// shaped by the LAYOUT wheel/gimbal counts, and its throttle channel is
/// shaped by the SUITE thruster count (a suite can carry an RCS system
/// without an RCS desat stage, and the truth-side
/// `ActuatorSuite::validate_commands` still demands a suite-shaped throttle
/// vector every tick).
pub(crate) fn build_allocator_chain(
    actuators: &ActuatorSuiteSpec,
    layout: RigidBodyLayout,
    cmg_allocator: Option<&CmgSteeringConfig>,
    wheel_allocator: WheelAllocatorConfig,
    momentum_has_rcs: bool,
    com_offset_b_m: [f64; 3],
) -> LeibnizResult<CompositeAllocator> {
    let primary: Box<dyn TorqueAllocator> = match cmg_allocator {
        Some(config) => Box::new(CmgSteeringAllocator::new(&actuators.cmgs, config.clone())?),
        None => Box::new(WheelPseudoinverseAllocator::new(
            &actuators.reaction_wheels,
            wheel_allocator,
        )?),
    };
    let primary = SuiteShapedPrimary {
        inner: primary,
        wheel_count: layout.wheel_count(),
        gimbal_count: layout.gimbal_count(),
    };
    let mtq = if actuators.magnetorquers.is_empty() {
        None
    } else {
        Some(MtqAllocator::new(&actuators.magnetorquers)?)
    };
    let rcs = match (actuators.rcs.as_ref(), momentum_has_rcs) {
        (Some(system), true) => Some(RcsAllocator::new(
            system,
            com_offset_b_m,
            RcsAllocatorConfig { min_duty: 0.0 },
        )?),
        _ => None,
    };
    let suite_rcs_thruster_count = actuators
        .rcs
        .as_ref()
        .map_or(0, |system| system.thrusters().len());
    Ok(CompositeAllocator::new(
        Box::new(primary),
        layout.wheel_count(),
        layout.gimbal_count(),
        mtq,
        rcs,
        suite_rcs_thruster_count,
    ))
}

/// Assemble the FSW pipeline shared by the AOCS and RPO component prepare paths
/// (Finding 1): the compile-checked estimator (no wildcard arm — a new
/// `EstimatorConfig` variant must not compile until it gets an arm), the
/// registry-built controller, the momentum manager (staged between CONTROL
/// and ALLOCATE by the pipeline), the sensor suite, and the environment,
/// wired into `FswPipeline::new` with the pre-built `allocator` and the
/// caller's `mode_manager` (an AOCS timeline manager for the ADCS component,
/// a single-entry phase manager for the RPO component).
///
/// Frozen per-sensor substream convention: the pipeline derives one stream
/// per sensor, `substream(seed, "adcs.sensors.<name>")`. An empty suite
/// builds no sensors (and thus no streams, no draws).
///
/// KNOWLEDGE SEAM: `environment` is the FSW-side belief; the truth field is a
/// lane property consumed by the dynamics component and may deliberately differ.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_fsw_pipeline(
    estimator_config: &EstimatorConfig,
    sensors_spec: &SensorSuiteSpec,
    environment_spec: &AocsEnvironmentSpec,
    controller_config: &ControllerConfig,
    momentum_config: Option<&MomentumManagerConfig>,
    actuators: &ActuatorSuiteSpec,
    mode_manager: ModeManager,
    allocator: CompositeAllocator,
    control_dt_s: f64,
    seed: u64,
) -> LeibnizResult<FswPipeline> {
    let estimator: Box<dyn AttitudeEstimator> = match estimator_config {
        EstimatorConfig::PerfectNav => Box::new(PerfectNav::new()),
        EstimatorConfig::Mekf(config) => Box::new(Mekf::new(config.clone())?),
    };
    let controller = ControllerRegistry::build(controller_config)?;
    let momentum = match momentum_config {
        Some(config) => Some(MomentumManager::new(
            &actuators.reaction_wheels,
            config.clone(),
        )?),
        None => None,
    };
    let sensors = build_sensor_suite(sensors_spec, control_dt_s)?;
    let environment = build_aocs_environment(environment_spec)?;
    FswPipeline::new(
        sensors,
        estimator,
        mode_manager,
        controller,
        Box::new(allocator),
        momentum,
        environment,
        control_dt_s,
        seed,
    )
}

/// One event-free truth segment step shared by both RPO event-free paths
/// (Finding 3): propagate `state` over `t_eval`, guard the row count against
/// the full sub-sample grid, decode every row AFTER the first into the next
/// pending truths, and renormalize the quaternion block of the handoff (final)
/// state in place — the frozen renormalize-between-segments hook. Returns the
/// decoded pending truths and the renormalized handoff state.
///
/// Row-indexing contract (identical at every call site): an event-free
/// segment must evaluate EXACTLY `t_eval.len()` rows, and the pending
/// truths are rows `1..t_eval.len()` (the boundary at index 0 is the tick's
/// own start, already consumed). The renormalization touches only the
/// quaternion block, so translational-margin evaluators reading the handoff
/// state see the same value whether or not the block was renormalized.
pub(crate) fn step_event_free_segment(
    dynamics: &RigidBodyDynamics,
    state: &[f64],
    t_eval: &[f64],
    integrator: IntegratorConfig,
    event_options: &EventOptions,
    layout: RigidBodyLayout,
    reference_orbit: Option<&ReferenceOrbit>,
) -> LeibnizResult<(Vec<AttitudeTruth>, Vec<f64>)> {
    let dim = layout.dim();
    let segment = propagate_segment(dynamics, state, t_eval, integrator, None, event_options)?;
    if segment.times.len() != t_eval.len() || segment.states_flat.len() != t_eval.len() * dim {
        return Err(LeibnizError::validation(format!(
            "closed-loop simulation: an event-free truth segment returned {} \
             sample rows, expected {} (the full sub-sample grid must be \
             evaluated)",
            segment.times.len(),
            t_eval.len(),
        )));
    }
    let mut pending_truths = Vec::with_capacity(t_eval.len().saturating_sub(1));
    for j in 1..t_eval.len() {
        let row = &segment.states_flat[j * dim..(j + 1) * dim];
        pending_truths.push(decode_truth(
            layout,
            row,
            segment.times[j],
            reference_orbit,
        )?);
    }
    let mut final_state = segment.final_state;
    renormalize_quat_block(&mut final_state, layout)?;
    Ok((pending_truths, final_state))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            allocation::WheelAllocatorConfig,
            control::{ControllerConfig, PdGains},
            guidance::{GuidanceModeConfig, ModeTimeline, ModeTimelineEntry},
            sensors::{AocsEnvironmentSpec, SensorSuiteSpec},
        },
        dynamics::attitude::{ActuatorSuiteSpec, RigidBodySpec},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::attitude::{MassProperties, ReactionWheelSpec},
        runtime::validation::Validatable,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn request(tick_count: usize) -> AocsComponentRunRequest {
        let mass_properties = MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
            [0.0; 3],
        )
        .expect("SPD inertia builds");
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let actuators = ActuatorSuiteSpec {
            reaction_wheels: axes
                .iter()
                .enumerate()
                .map(|(i, &axis)| {
                    ReactionWheelSpec::new(format!("rw-{i}"), axis, 0.2, 50.0, 0.05)
                        .expect("wheel spec builds")
                })
                .collect(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: Vec::new(),
        };
        AocsComponentRunRequest {
            rigid_body: RigidBodySpec {
                mass_properties,
                layout: RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
                torques: Vec::new(),
                reference_orbit: Some(ReferenceOrbit::Kepler {
                    mu_km3_s2: MU_EARTH_KM3_S2,
                    r0_km: [7000.0, 0.0, 0.0],
                    v0_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
                }),
                actuators: Some(actuators),
            },
            q0_bi: QUAT_IDENTITY,
            omega0_b_rad_s: [0.0; 3],
            wheel_momenta0_nms: vec![0.0; 3],
            t_start_s: 0.0,
            control_dt_s: 1.0,
            tick_count,
            estimator: EstimatorConfig::PerfectNav,
            sensors: SensorSuiteSpec::default(),
            environment: AocsEnvironmentSpec::default(),
            guidance: ModeTimeline::new(vec![ModeTimelineEntry {
                start_s: 0.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            }])
            .expect("timeline builds"),
            controller: ControllerConfig::QuaternionFeedbackPd {
                gains: PdGains {
                    kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
                    kd_nms_per_rad: [1.99, 1.99, 1.59],
                },
            },
            allocator: WheelAllocatorConfig {
                null_space_unload_per_s: 0.0,
            },
            integrator: AocsComponentRunRequest::default_integrator(),
            slew: None,
            cmg_allocator: None,
            momentum_manager: None,
            seed: 42,
        }
    }

    /// Attitude-only initial truth row in canonical layout order for the
    /// `(false, false, 3, 0)` layout: identity attitude, zero rate, zero wheel
    /// momenta (10 entries).
    fn attitude_only_state0() -> Vec<f64> {
        vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    }

    #[test]
    fn held_commands_source_is_constant_for_all_times() {
        let commands = ActuatorCommands {
            wheel_torques_nm: vec![0.1, -0.2, 0.3],
            mtq_dipoles_a_m2: Vec::new(),
            rcs_throttles: Vec::new(),
            cmg_gimbal_rates_rad_s: Vec::new(),
        };
        let source = HeldCommands(commands.clone());
        for t in [-1.0e9, -1.0, 0.0, 1.0e-9, 42.0, 1.0e9] {
            assert_eq!(
                source.commands_at(t),
                Some(&commands),
                "held command must be active at t = {t}",
            );
        }
        assert!(
            source.discontinuity_times().is_empty(),
            "a constant source has no discontinuities",
        );
    }

    #[test]
    fn t_eval_matches_the_frozen_interior_grid_formula() {
        // m = 5 interior sub-samples, t_start 0, dt 0.1, tick k = 3.
        let t_eval = build_segment_t_eval(0.0, 0.1, 3, 5);
        let expected = [0.3, 0.32, 0.34, 0.36, 0.38, 0.4];
        assert_eq!(t_eval.len(), expected.len());
        for (index, (actual, want)) in t_eval.iter().zip(expected).enumerate() {
            assert!(
                (actual - want).abs() < 1.0e-12,
                "t_eval[{index}] = {actual}, expected about {want}",
            );
        }
        // The boundary entry is EXACTLY the multiplicative tick time
        // t_start + (k + 1) * dt — never an accumulated sum of sub_dt.
        let exact_boundary = 0.0 + 4.0_f64 * 0.1;
        assert_eq!(
            t_eval[5].to_bits(),
            exact_boundary.to_bits(),
            "boundary must be bit-identical to t_start + (k + 1) as f64 * dt",
        );

        // m = 1 degenerates to the M4 two-point t_eval.
        let two_point = build_segment_t_eval(0.0, 1.0, 2, 1);
        assert_eq!(two_point.len(), 2);
        assert_eq!(two_point[0].to_bits(), 2.0_f64.to_bits());
        assert_eq!(two_point[1].to_bits(), 3.0_f64.to_bits());
    }

    #[test]
    fn single_tick_fsw_run_records_telemetry_and_nav_rows() {
        // A pure-FSW single-tick run reads the tick-0 object state (no interval
        // needed at tick 0), runs the pipeline, and records telemetry + nav.
        let prepared = AocsComponentCompiler::prepare(request(1).validate().expect("validates"))
            .expect("prepare succeeds");
        let mut runtime = AocsFswRuntime::new(prepared).expect("runtime initializes");
        let state0 = attitude_only_state0();
        let advanced = runtime
            .advance_next_tick(&state0, 0.0, None)
            .expect("tick 0 advances");
        assert!(advanced, "the first tick advances");
        assert!(
            runtime.last_actuator_commands().is_some(),
            "advancing a tick stages actuator commands",
        );
        let response = runtime.finish(&state0, 1.0).expect("finish succeeds");
        assert_eq!(response.t_final_s, 1.0);
        assert_eq!(response.seed, 42);
        // One telemetry row per control tick plus the terminal row.
        assert_eq!(response.telemetry.len(), 2);
        // One nav row per control tick, NO terminal row.
        assert_eq!(response.nav.times_s.len(), 1);
        assert!(
            response.nav.bias_est_rad_s.is_empty(),
            "PerfectNav has no covariance",
        );
        assert_eq!(
            response.final_state_flat.len(),
            RigidBodyLayout::new(false, false, 3, 0)
                .expect("layout builds")
                .dim(),
        );
    }

    #[test]
    fn finish_before_all_ticks_consumed_is_rejected() {
        // A two-tick run finished after only the first tick must be rejected.
        let prepared = AocsComponentCompiler::prepare(request(2).validate().expect("validates"))
            .expect("prepare succeeds");
        let mut runtime = AocsFswRuntime::new(prepared).expect("runtime initializes");
        let state0 = attitude_only_state0();
        runtime
            .advance_next_tick(&state0, 0.0, None)
            .expect("tick 0 advances");
        let err = runtime
            .finish(&state0, 2.0)
            .expect_err("finish before all ticks are consumed must fail");
        assert!(
            err.to_string().contains("finish called after"),
            "unexpected error: {err}",
        );
    }

    #[test]
    fn tick_beyond_boundary_without_interval_is_rejected() {
        // Tick k > 0 requires the latest trajectory interval; omitting it is a
        // runtime error naming the missing interval.
        let prepared = AocsComponentCompiler::prepare(request(2).validate().expect("validates"))
            .expect("prepare succeeds");
        let mut runtime = AocsFswRuntime::new(prepared).expect("runtime initializes");
        let state0 = attitude_only_state0();
        runtime
            .advance_next_tick(&state0, 0.0, None)
            .expect("tick 0 advances");
        let err = runtime
            .advance_next_tick(&state0, 1.0, None)
            .expect_err("tick 1 without an interval must fail");
        assert!(
            err.to_string().contains("latest trajectory interval"),
            "unexpected error: {err}",
        );
    }
}
