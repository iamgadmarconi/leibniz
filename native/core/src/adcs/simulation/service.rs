//! AOCS closed-loop component runtime (M4/M5/M6): compiles a validated
//! request into an engine-owned lane that advances on the unified simulation
//! time grid.
//!
//! Truth modes (M6): attitude-only truth samples the reference orbit for
//! position/velocity; coupled truth wraps a two-body translational base
//! (`ModelFactory` + `align_state_layout` for the mass-carrying layout)
//! with the rigid-body decorator via `build_coupled_rigid_body`, and reads
//! position/velocity from the leading translational state block. FROZEN
//! (M6): initial CMG gimbal angles are ZEROS — the request carries no
//! initial-gimbal field.
//!
//! KNOWLEDGE SEAM (deliberate): the FSW environment's magnetic field
//! (`AocsEnvironmentSpec.magnetic_field`, what the flight software believes)
//! and the TRUTH actuator suite's `magnetic_field` (what the magnetorquers
//! physically actuate against) are configured independently and MAY differ
//! — that mismatch models magnetic-field knowledge error.
//!
//! M5 sensor cadence: each control tick's truth segment is evaluated on
//! the interior gyro sub-grid. FROZEN grid formula (shared with the
//! `adcs/pipeline.rs` cadence docs): with interior multiplicity `m` (the
//! gyro rate over the control rate) and `sub_dt = control_dt_s / m as
//! f64`, tick `k`'s `t_eval` is `t_k = t_start + k as f64 * dt`, then
//! `t_k + j as f64 * sub_dt` for `j = 1..m-1`, then the boundary EXACTLY
//! `t_(k+1) = t_start + (k + 1) as f64 * dt` — multiplicative, never
//! accumulated ([`build_segment_t_eval`]). The decoded sub-sample truths
//! feed the NEXT pipeline tick, so tick `k > 0` sees the gyro sub-samples
//! of segment `k - 1` plus the boundary truth at `t_k`; tick 0 sees
//! exactly the initial state at `t_start`.

use std::sync::Arc;

use nalgebra::{Cholesky, SMatrix, SVector};

use super::{
    nav_telemetry::{NavCovarianceRow, NavTelemetry, NavTelemetryRecorder},
    request::{AocsComponentRunRequest, EstimatorConfig},
    telemetry::AocsTelemetryRecorder,
};
#[cfg(test)]
use crate::{
    adcs::control::AttitudeController,
    runtime::{observability::run_observed, validation::Validatable},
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
            composition::{build_attitude_only_rigid_body, build_coupled_rigid_body},
            reference_orbit::ReferenceOrbit,
            rigid_body::RigidBodyDynamics,
            state,
        },
        dynamics::{ModelFactory, ModelSpec, service::align_state_layout},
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
        state_layout::StateLayout,
        units::GravParam,
        validation::Validated,
    },
};

/// 6x6 matrix for the NEES covariance solve (nalgebra stays inside this
/// file; telemetry carries plain arrays).
type NavMat6 = SMatrix<f64, 6, 6>;
/// 6-vector for the NEES error stack.
type NavVec6 = SVector<f64, 6>;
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
/// changes inside a segment — the service swaps it only BETWEEN segments
/// via `RigidBodyDynamics::set_command_source`.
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
pub struct PreparedAocsComponentRun {
    /// Concrete truth dynamics (concrete so `set_command_source` is
    /// reachable between segments).
    dynamics: RigidBodyDynamics,
    /// Assembled FSW pipeline.
    pipeline: FswPipeline,
    /// Rigid-body layout (attitude-only or coupled).
    layout: RigidBodyLayout,
    /// Reference orbit sampled for guidance context per tick; `None` under
    /// coupled truth (position/velocity decode from the translational state
    /// block instead).
    reference_orbit: Option<ReferenceOrbit>,
    /// Initial flat truth state in the canonical layout order
    /// `[r(3), v(3)] [m] [q(4), omega(3)] [h_wheels(N)] [delta_gimbals(M)]`
    /// (attitude-only layouts drop the translational and mass blocks).
    state0: Vec<f64>,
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
    /// Truth-segment integrator configuration.
    integrator: IntegratorConfig,
    /// Master determinism seed.
    seed: u64,
}

impl PreparedAocsComponentRun {
    /// Replace the registry-built control law with `controller` AFTER
    /// `prepare` — the bindings-injection seam (M7): used by
    /// `native-python` to swap in Python-callback controllers. The
    /// request's declared controller config still governs the validation
    /// pairings (e.g. output-kind/actuator compatibility), and the
    /// pipeline still calls `reset()` on the replacement at every guidance
    /// mode transition.
    #[cfg(test)]
    pub fn with_controller_override(mut self, controller: Box<dyn AttitudeController>) -> Self {
        self.pipeline.replace_controller(controller);
        self
    }
}

/// Engine-owned execution state for one prepared AOCS component.
///
/// The runtime owns the mutable truth, FSW pipeline, pending sensor truths,
/// and telemetry recorders for this component. This gives the unified
/// simulation engine a concrete lane component to execute while preserving the
/// frozen ADCS response contract.
pub struct AocsLaneRuntime {
    dynamics: RigidBodyDynamics,
    pipeline: FswPipeline,
    layout: RigidBodyLayout,
    reference_orbit: Option<ReferenceOrbit>,
    state: Vec<f64>,
    state_time_s: f64,
    t_start_s: f64,
    control_dt_s: f64,
    tick_count: usize,
    interior_multiplicity: usize,
    integrator: IntegratorConfig,
    seed: u64,
    recorder: AocsTelemetryRecorder,
    nav_recorder: NavTelemetryRecorder,
    pending_truths: Vec<AttitudeTruth>,
    last_actuator_commands: Option<ActuatorCommands>,
    next_tick_index: usize,
    event_options: EventOptions,
}

impl AocsLaneRuntime {
    /// Initialize the runtime from a prepared AOCS component run.
    pub fn new(prepared: PreparedAocsComponentRun) -> LeibnizResult<Self> {
        let PreparedAocsComponentRun {
            dynamics,
            mut pipeline,
            layout,
            reference_orbit,
            state0,
            t_start_s,
            control_dt_s,
            tick_count,
            interior_multiplicity,
            integrator,
            seed,
        } = prepared;

        let interior_multiplicity = interior_multiplicity.max(1);
        let wheel_count = layout.wheel_count();
        pipeline.initialize(t_start_s)?;
        let pending_truths = vec![decode_truth(
            layout,
            &state0,
            t_start_s,
            reference_orbit.as_ref(),
        )?];

        Ok(Self {
            dynamics,
            pipeline,
            layout,
            reference_orbit,
            state: state0,
            state_time_s: t_start_s,
            t_start_s,
            control_dt_s,
            tick_count,
            interior_multiplicity,
            integrator,
            seed,
            recorder: AocsTelemetryRecorder::new(wheel_count, tick_count + 1),
            nav_recorder: NavTelemetryRecorder::new(tick_count),
            pending_truths,
            last_actuator_commands: None,
            next_tick_index: 0,
            event_options: EventOptions::default(),
        })
    }

    /// Advance one control tick. Returns `false` when the runtime has already
    /// consumed every tick and is ready to finish.
    pub fn advance_next_tick(&mut self) -> LeibnizResult<bool> {
        if self.next_tick_index >= self.tick_count {
            return Ok(false);
        }

        let k = self.next_tick_index;
        let t_k = self.t_start_s + k as f64 * self.control_dt_s;
        let mut tick_output = self
            .pipeline
            .tick(&self.pending_truths, self.control_dt_s)?;

        let boundary = self.pending_truths.last().ok_or_else(|| {
            LeibnizError::validation("aocs simulation: no pending truth sample at a control tick")
        })?;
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

        self.dynamics
            .set_command_source(Some(Arc::new(HeldCommands(
                tick_output.allocation.commands.clone(),
            ))))?;
        self.last_actuator_commands = Some(tick_output.allocation.commands.clone());

        let t_eval = build_segment_t_eval(
            self.t_start_s,
            self.control_dt_s,
            k,
            self.interior_multiplicity,
        );
        let (next_truths, next_state) = step_event_free_segment(
            &self.dynamics,
            &self.state,
            &t_eval,
            self.integrator,
            &self.event_options,
            self.layout,
            self.reference_orbit.as_ref(),
        )?;
        self.pending_truths = next_truths;
        self.state = next_state;
        self.next_tick_index += 1;
        self.state_time_s = self.t_start_s + self.next_tick_index as f64 * self.control_dt_s;
        Ok(true)
    }

    /// Advance one control tick using the authoritative object state published
    /// by the simulation kernel instead of propagating a private truth segment.
    pub(crate) fn advance_next_tick_from_authoritative_state(
        &mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<bool> {
        if self.next_tick_index >= self.tick_count {
            return Ok(false);
        }

        let k = self.next_tick_index;
        let t_k = self.t_start_s + k as f64 * self.control_dt_s;
        if (time_s - t_k).abs() > AUTHORITATIVE_STATE_TIME_TOL_S {
            return Err(LeibnizError::runtime(format!(
                "aocs runtime expected authoritative object state at tick {k} time {t_k} s, got {time_s} s",
            )));
        }
        let boundary = decode_truth(self.layout, state, t_k, self.reference_orbit.as_ref())?;
        self.pending_truths.clear();
        self.pending_truths.push(boundary.clone());

        let mut tick_output = self
            .pipeline
            .tick(&self.pending_truths, self.control_dt_s)?;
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
        self.state.clear();
        self.state.extend_from_slice(state);
        self.state_time_s = t_k;
        self.next_tick_index += 1;
        Ok(true)
    }

    /// Next tick index to be executed; after a successful advance this is the
    /// number of completed ticks.
    pub(crate) fn next_tick_index(&self) -> usize {
        self.next_tick_index
    }

    /// Current boundary time represented by the runtime state.
    pub(crate) fn current_time_s(&self) -> f64 {
        self.state_time_s
    }

    /// Current component-native truth state.
    pub(crate) fn current_state_flat(&self) -> &[f64] {
        &self.state
    }

    /// Last actuator command set issued at the most recently completed tick.
    pub(crate) fn last_actuator_commands(&self) -> Option<&ActuatorCommands> {
        self.last_actuator_commands.as_ref()
    }

    /// Interior sensor sub-grid multiplicity: the number of interior points the
    /// runtime samples/integrates per control tick (1 means no sub-grid).
    pub(crate) fn interior_multiplicity(&self) -> usize {
        self.interior_multiplicity
    }

    /// Finish after all ticks and emit the frozen ADCS response.
    pub fn finish(mut self) -> LeibnizResult<AocsComponentRunResponse> {
        if self.next_tick_index != self.tick_count {
            return Err(LeibnizError::runtime(format!(
                "aocs runtime finish called after {} of {} ticks",
                self.next_tick_index, self.tick_count
            )));
        }

        let t_final_s = self.t_start_s + self.tick_count as f64 * self.control_dt_s;
        let terminal_truth = decode_truth(
            self.layout,
            &self.state,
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
            final_state_flat: self.state,
            t_final_s,
            seed: self.seed,
            nav,
        })
    }

    /// Finish using the terminal object state produced by another kernel
    /// component as the authoritative truth state.
    pub(crate) fn finish_from_authoritative_state(
        mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<AocsComponentRunResponse> {
        let t_final_s = self.t_start_s + self.tick_count as f64 * self.control_dt_s;
        if (time_s - t_final_s).abs() > AUTHORITATIVE_STATE_TIME_TOL_S {
            return Err(LeibnizError::runtime(format!(
                "aocs runtime expected terminal authoritative object state at {t_final_s} s, got {time_s} s",
            )));
        }
        self.state.clear();
        self.state.extend_from_slice(state);
        self.state_time_s = t_final_s;
        self.finish()
    }

    /// Run all remaining ticks and finish.
    #[cfg(test)]
    pub fn run_to_response(mut self) -> LeibnizResult<AocsComponentRunResponse> {
        while self.advance_next_tick()? {}
        self.finish()
    }
}

/// Crate-internal closed-loop AOCS component compiler.
pub struct AocsComponentCompiler;

impl AocsComponentCompiler {
    /// Test helper: validate, prepare, and run a request through the lane runtime.
    #[cfg(test)]
    pub fn run_request_for_test(
        request: AocsComponentRunRequest,
    ) -> LeibnizResult<AocsComponentRunResponse> {
        run_observed("adcs.simulate", || {
            let validated = request.validate()?;
            let prepared = Self::prepare(validated)?;
            Self::run_prepared_for_test(prepared)
        })
    }

    /// Test helper: validate, prepare, and run a request with the
    /// registry-built control law replaced by `controller` at prepare time
    /// (the bindings-injection seam, M7 — see
    /// [`PreparedAocsComponentRun::with_controller_override`]).
    ///
    /// Wrapped in the SAME `adcs.simulate` observability span as
    /// [`Self::run_request_for_test`]: injected-controller runs must show up
    /// in the test metrics exactly like built-in-controller runs.
    #[cfg(test)]
    pub fn run_request_with_controller_for_test(
        request: AocsComponentRunRequest,
        controller: Box<dyn AttitudeController>,
    ) -> LeibnizResult<AocsComponentRunResponse> {
        run_observed("adcs.simulate", || {
            let validated = request.validate()?;
            let prepared = Self::prepare(validated)?.with_controller_override(controller);
            Self::run_prepared_for_test(prepared)
        })
    }

    /// Compile a validated request into a prepared ADCS component run.
    pub fn prepare(
        validated: Validated<AocsComponentRunRequest>,
    ) -> LeibnizResult<PreparedAocsComponentRun> {
        let request = validated.into_inner();
        let layout = request.rigid_body.layout;

        // Validated unit within 1e-9, so this is a projection onto the unit
        // sphere; a degenerate norm is defensive.
        let q0 = quat_normalize(request.q0_bi).ok_or_else(|| {
            LeibnizError::validation("aocs simulation prepare: q0_bi norm is degenerate")
        })?;

        // Concrete dynamics (not the boxed wrapper) so the run loop can
        // swap the held command source between segments; no environment
        // (the request rejects Srp torque configs) and no initial command
        // source. Coupled truth (M6) wraps a two-body translational base —
        // aligned to the mass-carrying layout via the single
        // `align_state_layout` promotion seam when has_mass — with the
        // rigid-body decorator; attitude-only truth builds as in M4/M5.
        let dynamics = match &request.coupled {
            Some(coupled) => {
                let base = ModelFactory::build(&ModelSpec::TwoBody {
                    mu: GravParam::new(coupled.mu_km3_s2),
                })?;
                let base = if layout.has_mass() {
                    align_state_layout(base, StateLayout::TranslationalMass7)?
                } else {
                    base
                };
                build_coupled_rigid_body(&request.rigid_body, base, None, None)?
            }
            None => build_attitude_only_rigid_body(&request.rigid_body, None, None)?,
        };

        let mode_manager = ModeManager::new(&request.guidance, request.slew.clone())?;
        let actuators = request.rigid_body.actuators.as_ref().ok_or_else(|| {
            // Unreachable: request validation enforces an actuator suite.
            LeibnizError::validation(
                "aocs simulation prepare: rigid_body.actuators must declare an \
                 actuator suite",
            )
        })?;
        // Suite-shaped allocator chain and FSW pipeline via the shared adcs
        // simulation helpers (Finding 1): construction is byte-identical to
        // the RPO prepare path. The estimator, allocator chain, momentum
        // manager, sensor suite, environment, and `FswPipeline::new` all
        // live in `build_fsw_pipeline`; only the mode manager (an AOCS
        // timeline here, a phase mode manager under RPO) differs.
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

        // Attitude-only truth samples the reference orbit per tick; coupled
        // truth decodes position/velocity from the translational block.
        let reference_orbit = match &request.coupled {
            Some(_) => None,
            None => Some(request.rigid_body.reference_orbit.clone().ok_or_else(|| {
                // Unreachable: RigidBodySpec::validate enforces the orbit
                // for attitude-only layouts.
                LeibnizError::validation(
                    "aocs simulation prepare: attitude-only rigid_body requires a \
                     reference orbit",
                )
            })?),
        };

        // Encode the initial flat state in the canonical layout order via
        // the RigidBodyState codec. Coupled truth seeds the translational
        // (and mass) blocks from the coupled config. FROZEN (M6): initial
        // gimbal angles are ZEROS — there is deliberately no request field
        // for them.
        let (position_km, velocity_km_s, mass_kg) = match &request.coupled {
            Some(coupled) => (coupled.r0_km, coupled.v0_km_s, coupled.mass0_kg),
            None => ([0.0; 3], [0.0; 3], None),
        };
        let state0 = state::RigidBodyState {
            position_km,
            velocity_km_s,
            mass_kg,
            q_bi: q0,
            omega_b_rad_s: request.omega0_b_rad_s,
            wheel_momenta_nms: request.wheel_momenta0_nms,
            gimbal_angles_rad: vec![0.0; layout.gimbal_count()],
        }
        .encode(layout)?;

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
            dynamics,
            pipeline,
            layout,
            reference_orbit,
            state0,
            t_start_s: request.t_start_s,
            control_dt_s: request.control_dt_s,
            tick_count: request.tick_count,
            interior_multiplicity,
            integrator: request.integrator,
            seed: request.seed,
        })
    }

    /// Test helper: run a prepared component to completion, one truth segment per
    /// control tick evaluated on the interior gyro sub-grid, the held
    /// command source swapped between segments, navigation telemetry
    /// recorded once per tick.
    #[cfg(test)]
    pub fn run_prepared_for_test(
        prepared: PreparedAocsComponentRun,
    ) -> LeibnizResult<AocsComponentRunResponse> {
        AocsLaneRuntime::new(prepared)?.run_to_response()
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
                // Unreachable: prepare() pairs `None` with coupled layouts,
                // whose translational block is always present.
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
/// KNOWLEDGE SEAM: `environment` is the FSW-side belief; the truth suite's
/// `magnetic_field` was consumed by the dynamics build in the caller and
/// may deliberately differ.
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

/// One event-free truth segment step shared by the AOCS run loop and both
/// RPO event-free paths (Finding 3): propagate `state` over `t_eval`, guard
/// the row count against the full sub-sample grid, decode every row AFTER
/// the first into the next pending truths, and renormalize the quaternion
/// block of the handoff (final) state in place — the frozen
/// renormalize-between-segments hook. Returns the decoded pending truths
/// and the renormalized handoff state.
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
            coupled: None,
            seed: 42,
        }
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
    fn request_helper_smoke_run_produces_tick_plus_one_samples() {
        let tick_count = 3;
        let response = AocsComponentCompiler::run_request_for_test(request(tick_count))
            .expect("smoke run succeeds");
        assert_eq!(response.telemetry.len(), tick_count + 1);
        assert_eq!(response.t_final_s, tick_count as f64);
        assert_eq!(response.seed, 42);
        assert_eq!(
            response.final_state_flat.len(),
            RigidBodyLayout::new(false, false, 3, 0)
                .expect("layout builds")
                .dim(),
        );
        response
            .telemetry
            .validate()
            .expect("response telemetry validates");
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
    fn perfect_nav_run_records_nav_rows_without_covariance_channels() {
        let tick_count = 3;
        let response = AocsComponentCompiler::run_request_for_test(request(tick_count))
            .expect("smoke run succeeds");
        let nav = &response.nav;
        nav.validate().expect("nav telemetry validates");
        assert_eq!(
            nav.times_s.len(),
            tick_count,
            "one nav row per control tick, NO terminal row",
        );
        assert_eq!(nav.q_est_bi.len(), tick_count);
        assert_eq!(nav.omega_est_b_rad_s.len(), tick_count);
        assert!(
            nav.bias_est_rad_s.is_empty(),
            "PerfectNav has no covariance"
        );
        assert!(nav.cov_diag.is_empty());
        assert!(nav.attitude_err_rad.is_empty());
        assert!(nav.nees.is_empty());
        assert!(nav.update_records.is_empty());
        assert!(nav.dropouts.is_empty());
        for (k, t) in nav.times_s.iter().enumerate() {
            assert_eq!(
                t.to_bits(),
                (k as f64).to_bits(),
                "nav row {k} carries the multiplicative tick time",
            );
        }
    }

    /// The injected-controller test path must run inside the SAME
    /// `adcs.simulate` observability span as the default request helper.
    /// Callback-driven runs are exactly the ones operational metrics must not
    /// under-count.
    #[test]
    fn run_request_with_controller_is_observed_as_adcs_component() {
        use std::sync::{Arc, Mutex};

        use metrics::{
            Counter, CounterFn, Gauge, Histogram, Key, KeyName, Metadata, Recorder, SharedString,
            Unit,
        };

        #[derive(Clone, Default)]
        struct CapturingRecorder {
            counter_keys: Arc<Mutex<Vec<Key>>>,
        }

        struct NoopCounter;
        impl CounterFn for NoopCounter {
            fn increment(&self, _value: u64) {}
            fn absolute(&self, _value: u64) {}
        }

        impl Recorder for CapturingRecorder {
            fn describe_counter(&self, _: KeyName, _: Option<Unit>, _: SharedString) {}
            fn describe_gauge(&self, _: KeyName, _: Option<Unit>, _: SharedString) {}
            fn describe_histogram(&self, _: KeyName, _: Option<Unit>, _: SharedString) {}
            fn register_counter(&self, key: &Key, _: &Metadata<'_>) -> Counter {
                self.counter_keys
                    .lock()
                    .expect("counter key lock")
                    .push(key.clone());
                Counter::from_arc(Arc::new(NoopCounter))
            }
            fn register_gauge(&self, _: &Key, _: &Metadata<'_>) -> Gauge {
                Gauge::noop()
            }
            fn register_histogram(&self, _: &Key, _: &Metadata<'_>) -> Histogram {
                Histogram::noop()
            }
        }

        let recorder = CapturingRecorder::default();
        let via_injected = metrics::with_local_recorder(&recorder, || {
            let controller = ControllerRegistry::build(&request(2).controller)
                .expect("registry controller builds");
            AocsComponentCompiler::run_request_with_controller_for_test(request(2), controller)
                .expect("injected-controller run succeeds")
        });

        let keys = recorder.counter_keys.lock().expect("counter key lock");
        assert!(
            keys.iter().any(|key| {
                key.name() == "native.service.calls_total"
                    && key
                        .labels()
                        .any(|label| label.key() == "service" && label.value() == "adcs.simulate")
            }),
            "run_request_with_controller_for_test must record the adcs.simulate service \
             call metric; recorded counter keys: {keys:?}",
        );

        // Injecting the identical registry-built controller reproduces
        // request helper bit-for-bit (the override seam changes observability
        // and construction, never physics).
        let via_request = AocsComponentCompiler::run_request_for_test(request(2))
            .expect("request helper succeeds");
        assert_eq!(
            via_request.final_state_flat.len(),
            via_injected.final_state_flat.len(),
        );
        for (i, (a, b)) in via_request
            .final_state_flat
            .iter()
            .zip(&via_injected.final_state_flat)
            .enumerate()
        {
            assert_eq!(
                a.to_bits(),
                b.to_bits(),
                "final_state_flat[{i}] must be bit-identical across entry points",
            );
        }
    }

    #[test]
    fn prepare_then_runtime_matches_request_helper_bitwise() {
        let via_request = AocsComponentCompiler::run_request_for_test(request(2))
            .expect("request helper succeeds");
        let validated = request(2).validate().expect("request validates");
        let prepared = AocsComponentCompiler::prepare(validated).expect("prepare succeeds");
        let via_prepare =
            AocsComponentCompiler::run_prepared_for_test(prepared).expect("run succeeds");
        let validated = request(2).validate().expect("request validates");
        let prepared = AocsComponentCompiler::prepare(validated).expect("prepare succeeds");
        let via_runtime = AocsLaneRuntime::new(prepared)
            .expect("runtime initializes")
            .run_to_response()
            .expect("runtime run succeeds");

        assert_eq!(
            via_request.final_state_flat.len(),
            via_prepare.final_state_flat.len()
        );
        for (i, (a, b)) in via_request
            .final_state_flat
            .iter()
            .zip(&via_prepare.final_state_flat)
            .enumerate()
        {
            assert_eq!(
                a.to_bits(),
                b.to_bits(),
                "final_state_flat[{i}] must be bit-identical across entry points",
            );
        }
        for (i, (a, b)) in via_request
            .final_state_flat
            .iter()
            .zip(&via_runtime.final_state_flat)
            .enumerate()
        {
            assert_eq!(
                a.to_bits(),
                b.to_bits(),
                "final_state_flat[{i}] must be bit-identical through AocsLaneRuntime",
            );
        }
    }
}
