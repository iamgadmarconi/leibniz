//! AOCS closed-loop simulation service (M4/M5): mirrors the propagation
//! service's validated-request + prepare/run split
//! (`dynamics/propagation/service.rs`), wrapped in
//! `run_observed("adcs.simulate", ...)`.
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
    request::{AocsSimulationRequest, EstimatorConfig},
    telemetry::AocsTelemetryRecorder,
};
use crate::{
    adcs::{
        allocation::WheelPseudoinverseAllocator,
        control::ControllerRegistry,
        estimation::{AttitudeEstimator, AttitudeTruth, Mekf, PerfectNav},
        guidance::ModeManager,
        pipeline::{FswPipeline, FswTickOutput},
        sensors::{build_aocs_environment, build_sensor_suite},
    },
    analysis::adcs::AdcsTelemetryView,
    dynamics::{
        attitude::{
            commands::{ActuatorCommandSource, ActuatorCommands},
            composition::build_attitude_only_rigid_body,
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
        observability::run_observed,
        rigid_body_layout::RigidBodyLayout,
        validation::{Validatable, Validated},
    },
};

/// 6x6 matrix for the NEES covariance solve (nalgebra stays inside this
/// file; telemetry carries plain arrays).
type NavMat6 = SMatrix<f64, 6, 6>;
/// 6-vector for the NEES error stack.
type NavVec6 = SVector<f64, 6>;

/// Closed-loop simulation response.
#[derive(Debug, Clone)]
pub struct AocsSimulationResponse {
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
struct HeldCommands(ActuatorCommands);

impl ActuatorCommandSource for HeldCommands {
    fn commands_at(&self, _t: f64) -> Option<&ActuatorCommands> {
        Some(&self.0)
    }

    fn discontinuity_times(&self) -> &[f64] {
        &[]
    }
}

/// Prepared (compiled) closed-loop simulation. Internal representation is
/// owned by the adcs-simulation package.
pub struct PreparedAocsSimulation {
    /// Concrete truth dynamics (concrete so `set_command_source` is
    /// reachable between segments).
    dynamics: RigidBodyDynamics,
    /// Assembled FSW pipeline.
    pipeline: FswPipeline,
    /// Attitude-only rigid-body layout.
    layout: RigidBodyLayout,
    /// Reference orbit sampled for guidance context per tick.
    reference_orbit: ReferenceOrbit,
    /// Initial flat truth state, canonical order [q(4), omega(3), h_wheels(N)].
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

/// Closed-loop AOCS simulation orchestration boundary.
pub struct AocsSimulationService;

impl AocsSimulationService {
    /// Validate, prepare, and run a closed-loop simulation.
    pub fn simulate(request: AocsSimulationRequest) -> LeibnizResult<AocsSimulationResponse> {
        run_observed("adcs.simulate", || {
            let validated = request.validate()?;
            let prepared = Self::prepare(validated)?;
            Self::run(prepared)
        })
    }

    /// Compile a validated request into a prepared simulation.
    pub fn prepare(
        validated: Validated<AocsSimulationRequest>,
    ) -> LeibnizResult<PreparedAocsSimulation> {
        let request = validated.into_inner();
        let layout = request.rigid_body.layout;

        // Validated unit within 1e-9, so this is a projection onto the unit
        // sphere; a degenerate norm is defensive.
        let q0 = quat_normalize(request.q0_bi).ok_or_else(|| {
            LeibnizError::validation("aocs simulation prepare: q0_bi norm is degenerate")
        })?;

        // Concrete dynamics (not the boxed wrapper) so the run loop can
        // swap the held command source between segments. M4 truth is
        // attitude-only: no environment, and no initial command source.
        let dynamics = build_attitude_only_rigid_body(&request.rigid_body, None, None)?;

        // Compile-checked closed set (no wildcard arm): a new
        // EstimatorConfig variant must not compile until it gets an arm.
        let estimator: Box<dyn AttitudeEstimator> = match &request.estimator {
            EstimatorConfig::PerfectNav => Box::new(PerfectNav::new()),
            EstimatorConfig::Mekf(config) => Box::new(Mekf::new(config.clone())?),
        };
        let mode_manager = ModeManager::new(&request.guidance)?;
        let controller = ControllerRegistry::build(&request.controller)?;
        let actuators = request.rigid_body.actuators.as_ref().ok_or_else(|| {
            // Unreachable: request validation enforces a wheel suite.
            LeibnizError::validation(
                "aocs simulation prepare: rigid_body.actuators must declare a \
                 reaction-wheel suite",
            )
        })?;
        let allocator =
            WheelPseudoinverseAllocator::new(&actuators.reaction_wheels, request.allocator)?;
        // Frozen per-sensor substream convention: the pipeline derives one
        // stream per sensor, `substream(seed, "adcs.sensors.<name>")`. An
        // empty suite builds no sensors (and thus no streams, no draws) —
        // the M4-equivalent behavior.
        let sensors = build_sensor_suite(&request.sensors, request.control_dt_s)?;
        let environment = build_aocs_environment(&request.environment)?;
        let pipeline = FswPipeline::new(
            sensors,
            estimator,
            mode_manager,
            controller,
            Box::new(allocator),
            environment,
            request.control_dt_s,
            request.seed,
        )?;

        let reference_orbit = request.rigid_body.reference_orbit.clone().ok_or_else(|| {
            // Unreachable: RigidBodySpec::validate enforces the orbit for
            // attitude-only layouts.
            LeibnizError::validation(
                "aocs simulation prepare: attitude-only rigid_body requires a \
                 reference orbit",
            )
        })?;

        // Encode the initial flat state in the canonical attitude-only
        // order [q(4), omega(3), h_wheels(N)] via the RigidBodyState codec.
        let state0 = state::RigidBodyState {
            position_km: [0.0; 3],
            velocity_km_s: [0.0; 3],
            mass_kg: None,
            q_bi: q0,
            omega_b_rad_s: request.omega0_b_rad_s,
            wheel_momenta_nms: request.wheel_momenta0_nms,
            gimbal_angles_rad: Vec::new(),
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

        Ok(PreparedAocsSimulation {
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

    /// Run a prepared simulation to completion: one truth segment per
    /// control tick evaluated on the interior gyro sub-grid, the held
    /// command source swapped between segments, navigation telemetry
    /// recorded once per tick.
    pub fn run(mut prepared: PreparedAocsSimulation) -> LeibnizResult<AocsSimulationResponse> {
        let layout = prepared.layout;
        let t_start = prepared.t_start_s;
        let dt = prepared.control_dt_s;
        let interior_multiplicity = prepared.interior_multiplicity.max(1);
        let dim = layout.dim();
        let wheel_count = layout.wheel_count();
        let event_options = EventOptions::default();

        let mut recorder = AocsTelemetryRecorder::new(wheel_count, prepared.tick_count + 1);
        let mut nav_recorder = NavTelemetryRecorder::new(prepared.tick_count);
        let mut state = std::mem::take(&mut prepared.state0);

        prepared.pipeline.initialize(t_start)?;

        // Truth samples handed to the NEXT pipeline tick: tick 0 sees
        // exactly the initial state at t_start; tick k > 0 sees the m
        // sub-samples of segment k-1 (interior gyro times plus the
        // boundary truth at t_k).
        let mut pending_truths =
            vec![decode_truth(layout, &state, t_start, &prepared.reference_orbit)?];

        for k in 0..prepared.tick_count {
            // Multiplicative tick times, never accumulated: the same k
            // always yields the bit-identical t_k (determinism contract;
            // the same frozen formula builds the segment t_eval below).
            let t_k = t_start + k as f64 * dt;

            // (a)+(b) One FSW tick in the frozen order, fed the pending
            // truth sub-samples (sensors sample on their own cadence).
            let mut tick_output = prepared.pipeline.tick(&pending_truths, dt)?;

            // (c) Record main telemetry from the LAST pending truth — the
            // boundary sample at t_k — exactly as M4 (recorder API and
            // channel semantics unchanged).
            let boundary = pending_truths.last().ok_or_else(|| {
                // Unreachable: pending_truths is rebuilt non-empty below.
                LeibnizError::validation(
                    "aocs simulation: no pending truth sample at a control tick",
                )
            })?;
            recorder.record_tick(
                t_k,
                boundary.q_bi,
                boundary.omega_b_rad_s,
                &boundary.wheel_momenta_nms,
                &tick_output,
            )?;

            // (c') Record navigation telemetry (one row per tick), then
            // fold this tick's update records and dropouts in.
            record_nav_tick(
                &mut nav_recorder,
                t_k,
                &tick_output,
                boundary.q_bi,
                &prepared.pipeline,
            )?;
            nav_recorder.record_events(
                std::mem::take(&mut tick_output.update_records),
                std::mem::take(&mut tick_output.dropouts),
            );

            // (d) Swap the held command source BETWEEN segments — never
            // during one (the exclusive borrow makes an in-flight swap
            // statically impossible).
            prepared
                .dynamics
                .set_command_source(Some(Arc::new(HeldCommands(
                    tick_output.allocation.commands.clone(),
                ))))?;

            // (e) One truth segment per control tick, evaluated on the
            // interior gyro sub-grid (the M4 two-point t_eval when m = 1).
            let t_eval = build_segment_t_eval(t_start, dt, k, interior_multiplicity);
            let segment = propagate_segment(
                &prepared.dynamics,
                &state,
                &t_eval,
                prepared.integrator,
                None,
                &event_options,
            )?;
            if segment.times.len() != interior_multiplicity + 1
                || segment.states_flat.len() != (interior_multiplicity + 1) * dim
            {
                return Err(LeibnizError::validation(format!(
                    "aocs simulation: truth segment for tick {k} returned {} \
                     sample rows, expected {} (an event-free segment must \
                     evaluate the full sub-sample grid)",
                    segment.times.len(),
                    interior_multiplicity + 1,
                )));
            }

            // Decode rows 1..=m into the next pending truths. Decoded
            // truths use the RAW-row quaternion projection
            // (`state::normalized_quat` normalizes on read); the handoff
            // state below renormalizes the same raw row-m quaternion in
            // place, so the boundary truth and the next segment's initial
            // state agree bit-for-bit.
            pending_truths.clear();
            for j in 1..=interior_multiplicity {
                let row = &segment.states_flat[j * dim..(j + 1) * dim];
                pending_truths.push(decode_truth(
                    layout,
                    row,
                    segment.times[j],
                    &prepared.reference_orbit,
                )?);
            }

            state = segment.final_state;

            // (f) Renormalize the quaternion block between segments — the
            // frozen renormalize-between-segments hook (mirror of
            // `renormalize_rigid_body_handoff` in propagation/service.rs).
            renormalize_quat_block(&mut state, layout)?;
        }

        // Terminal sample: the command channels repeat the last tick
        // (commands are ZOH-held, so the terminal sample carries the
        // still-active hold), while the REFERENCE is re-evaluated at
        // t_final by the active guidance mode — repeating the previous
        // tick's reference would pair fresh truth with a one-tick-stale
        // reference and manufacture a spurious n*dt pointing-error sample
        // for rotating references (e.g. LVLH). No navigation row is
        // recorded here: the terminal sample has no FSW tick behind it.
        let t_final_s = t_start + prepared.tick_count as f64 * dt;
        let terminal_truth = decode_truth(layout, &state, t_final_s, &prepared.reference_orbit)?;
        let terminal_reference = prepared.pipeline.terminal_reference(&terminal_truth)?;
        recorder.record_terminal(
            t_final_s,
            terminal_truth.q_bi,
            terminal_truth.omega_b_rad_s,
            &terminal_truth.wheel_momenta_nms,
            &terminal_reference,
        )?;
        let telemetry = recorder.finish()?;
        let nav = nav_recorder.finish()?;

        Ok(AocsSimulationResponse {
            telemetry,
            final_state_flat: state,
            t_final_s,
            seed: prepared.seed,
            nav,
        })
    }
}

/// Decode one truth sample from a flat rigid-body state row via the
/// `state.rs` readers (RAW-row quaternion projection: `normalized_quat`
/// normalizes on read without touching the stored row) plus the reference
/// orbit sampled at `t_s`.
fn decode_truth(
    layout: RigidBodyLayout,
    y: &[f64],
    t_s: f64,
    reference_orbit: &ReferenceOrbit,
) -> LeibnizResult<AttitudeTruth> {
    let q_bi = state::normalized_quat(layout, y)?;
    let omega_b_rad_s = state::read_omega(layout, y);
    let wheel_momenta_nms = state::read_wheel_momenta(layout, y).to_vec();
    let (position_i_km, velocity_i_km_s) = reference_orbit.state_at(t_s)?;
    Ok(AttitudeTruth {
        t_s,
        q_bi,
        omega_b_rad_s,
        wheel_momenta_nms,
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
fn build_segment_t_eval(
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
fn record_nav_tick(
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
fn renormalize_quat_block(state: &mut [f64], layout: RigidBodyLayout) -> LeibnizResult<()> {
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

    fn request(tick_count: usize) -> AocsSimulationRequest {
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
        };
        AocsSimulationRequest {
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
            integrator: AocsSimulationRequest::default_integrator(),
            seed: 42,
        }
    }

    #[test]
    fn held_commands_source_is_constant_for_all_times() {
        let commands = ActuatorCommands {
            wheel_torques_nm: vec![0.1, -0.2, 0.3],
            mtq_dipoles_a_m2: Vec::new(),
            rcs_throttles: Vec::new(),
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
    fn simulate_smoke_run_produces_tick_plus_one_samples() {
        let tick_count = 3;
        let response =
            AocsSimulationService::simulate(request(tick_count)).expect("smoke run succeeds");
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
        let response =
            AocsSimulationService::simulate(request(tick_count)).expect("smoke run succeeds");
        let nav = &response.nav;
        nav.validate().expect("nav telemetry validates");
        assert_eq!(
            nav.times_s.len(),
            tick_count,
            "one nav row per control tick, NO terminal row",
        );
        assert_eq!(nav.q_est_bi.len(), tick_count);
        assert_eq!(nav.omega_est_b_rad_s.len(), tick_count);
        assert!(nav.bias_est_rad_s.is_empty(), "PerfectNav has no covariance");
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

    #[test]
    fn prepare_then_run_matches_simulate_bitwise() {
        let via_simulate = AocsSimulationService::simulate(request(2)).expect("simulate succeeds");
        let validated = request(2).validate().expect("request validates");
        let prepared = AocsSimulationService::prepare(validated).expect("prepare succeeds");
        let via_prepare = AocsSimulationService::run(prepared).expect("run succeeds");

        assert_eq!(
            via_simulate.final_state_flat.len(),
            via_prepare.final_state_flat.len()
        );
        for (i, (a, b)) in via_simulate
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
    }
}
