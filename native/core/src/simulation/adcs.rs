//! ADCS component configuration for the unified simulation API.
//!
//! K3 pure-FSW cutover: the ADCS component owns no truth. Truth models are lane
//! properties (see [`crate::simulation::lane_dynamics`]); the ADCS component
//! reads the kernel-published `ObjectState` and dense `TrajectoryInterval`, runs
//! the FSW pipeline, and stages actuator commands + telemetry. The component
//! never writes `StateChannel::ObjectState`; lane truth comes from the lane
//! dynamics component.
//!
//! K5: FSW requests carry no truth seeds and no truth-segment integration
//! configuration; the lane dynamics component is the single writer of truth
//! and performs all truth integration.
//!
//! K6 (frozen convention 7): `StateChannel::Attitude` carries FSW-derived
//! telemetry only — the per-tick echo of the authoritative object state is
//! deleted; the finalize-staged `ComponentOutput` response is the sole
//! `Attitude` payload, and authoritative absolute state lives only on the run
//! trace.

use std::{any::Any, num::NonZeroU32, sync::Arc};

use super::{
    ComponentClockRequirement, ComponentCommandOutputs, SpacecraftComponentBlueprint,
    kernel::{
        ComponentCadence, ComponentContract, ComponentKind, ComponentOutput, ObjectStateStore,
        SimulationComponent, SimulationPhase, SimulationTickContext, StateChannel, StateUnitOfWork,
        clock::ClockPlan,
    },
};
use crate::{
    adcs::{
        AocsComponentRunRequest, AocsEnvironmentSpec, CmgSteeringConfig, ControllerConfig,
        EstimatorConfig, ModeTimeline, ModeTimelineEntry, MomentumManagerConfig, SensorSuiteSpec,
        SlewConfig, WheelAllocatorConfig,
        simulation::{AocsComponentCompiler, AocsFswRuntime},
    },
    dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
    mission::spacecraft::{Spacecraft, SpacecraftState, TimeTag},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
        validation::Validatable,
    },
};

/// ADCS component configuration compiled from canonical spacecraft hardware and
/// the lane's initial object state.
///
/// K5 frozen field set (in order): the FSW control cadence, tick count,
/// estimator, environment, guidance, controller, allocator, slew,
/// CMG allocator, momentum manager, and determinism seed. Truth models
/// (reference orbit, coupled base, truth magnetic field, torques, and the
/// truth-segment integration configuration) are lane properties and no
/// longer live here.
#[derive(Debug, Clone)]
pub struct AdcsSpacecraftConfig {
    /// Simulation control tick length, seconds.
    pub control_dt_s: f64,
    /// Number of control ticks to run.
    pub tick_count: usize,
    /// Estimator configuration.
    pub estimator: EstimatorConfig,
    /// AOCS environment model.
    pub environment: AocsEnvironmentSpec,
    /// Guidance mode timeline.
    pub guidance: ModeTimeline,
    /// Controller configuration.
    pub controller: ControllerConfig,
    /// Torque allocator configuration.
    pub allocator: WheelAllocatorConfig,
    /// Optional slew shaping for guidance transitions.
    pub slew: Option<SlewConfig>,
    /// Optional CMG steering allocator.
    pub cmg_allocator: Option<CmgSteeringConfig>,
    /// Optional momentum manager.
    pub momentum_manager: Option<MomentumManagerConfig>,
    /// Master determinism seed.
    pub seed: u64,
}

impl AdcsSpacecraftConfig {
    fn validate(&self) -> LeibnizResult<()> {
        if !self.control_dt_s.is_finite() || self.control_dt_s <= 0.0 {
            return Err(LeibnizError::validation(
                "ADCS component control_dt_s must be finite and positive",
            ));
        }
        if self.tick_count == 0 {
            return Err(LeibnizError::validation(
                "ADCS component tick_count must be at least 1",
            ));
        }
        self.estimator.validate()?;
        self.environment.validate()?;
        self.controller.validate()?;
        self.allocator.validate()?;
        if let Some(slew) = &self.slew {
            slew.validate()?;
        }
        if let Some(cmg_allocator) = &self.cmg_allocator {
            cmg_allocator.validate()?;
        }
        if let Some(momentum_manager) = &self.momentum_manager {
            momentum_manager.validate()?;
        }
        Ok(())
    }

    /// Compile the ADCS FSW request from the spacecraft model, the lane's initial
    /// object state, and the lane-sourced reference orbit (decode context for
    /// attitude-only truth). `reference_orbit` must be `Some` for an attitude-only
    /// (uncoupled) RigidBody layout and is ignored (dead config) for a coupled
    /// layout, whose position/velocity decode from the translational state block.
    fn compile_request(
        &self,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        scenario_epoch_et: Option<f64>,
        simulation_start_s: f64,
        reference_orbit: Option<&ReferenceOrbit>,
    ) -> LeibnizResult<AocsComponentRunRequest> {
        self.validate()?;
        validate_adcs_state_time(initial_state.time(), scenario_epoch_et, simulation_start_s)?;
        let attitude = spacecraft.attitude().ok_or_else(|| {
            LeibnizError::validation(
                "spacecraft-derived ADCS components require spacecraft.attitude",
            )
        })?;
        let layout = match initial_state.state_layout() {
            StateLayout::RigidBody(layout) => layout,
            other => {
                return Err(LeibnizError::validation(format!(
                    "spacecraft-derived ADCS components require a RigidBody initial_state layout, got {other:?}",
                )));
            }
        };

        // Attitude-only (uncoupled) truth has no translational state block, so the
        // decode needs a reference orbit for position/velocity. That reference
        // orbit is a lane property (LaneDynamicsModel::ReferenceOrbit); reject an
        // attitude-only ADCS lane that lacks one. Coupled layouts decode r, v from
        // the state block and carry no reference orbit.
        let reference_orbit = if layout.coupled() {
            None
        } else {
            Some(
                reference_orbit
                    .cloned()
                    .ok_or_else(|| {
                        LeibnizError::validation(
                            "ADCS attitude-only lane (uncoupled RigidBody initial state) requires a \
                             reference-orbit lane dynamics model to supply position/velocity for the \
                             attitude-only truth decode; attach \
                             SimulatedSpacecraft::with_dynamics(LaneDynamicsSpec::reference_orbit(..)) \
                             (or use a coupled RigidBody layout with two-body/scenario dynamics)",
                        )
                    })?,
            )
        };

        // K5: the FSW request carries no truth seeds — these gates validate the
        // lane's initial object state shape and are kept as discard-value
        // statements (the lane dynamics component owns the truth state).
        initial_state.attitude().ok_or_else(|| {
            LeibnizError::validation(
                "spacecraft-derived ADCS components require initial_state.attitude",
            )
        })?;
        initial_state.angular_rate().ok_or_else(|| {
            LeibnizError::validation(
                "spacecraft-derived ADCS components require initial_state.angular_rate",
            )
        })?;
        let wheel_count = layout.wheel_count();
        let gimbal_count = layout.gimbal_count();
        let additional = initial_state.additional_state();
        if additional.len() != wheel_count + gimbal_count {
            return Err(LeibnizError::validation(format!(
                "spacecraft-derived ADCS state requires {} wheel/gimbal additional values, got {}",
                wheel_count + gimbal_count,
                additional.len()
            )));
        }
        if additional[wheel_count..]
            .iter()
            .any(|gimbal_angle| gimbal_angle.abs() > 1.0e-12)
        {
            return Err(LeibnizError::validation(
                "spacecraft-derived ADCS components do not yet support non-zero initial CMG gimbal angles",
            ));
        }
        // Initial wheel momenta must respect each wheel's momentum limit:
        // the truth dynamics zeroes motor torque commanded into a saturated
        // wheel while the FSW allocator knows only the torque limit, so a
        // wheel starting beyond its limit would make telemetry silently
        // diverge from truth (commanded/achieved torque recorded, zero
        // torque applied) from tick 0. Pre-K5 this gate lived on the
        // request's deleted `wheel_momenta0_nms` field; the lane's initial
        // object state now carries the truth momenta, so the gate lives at
        // the compile seam where the state meets the actuator suite.
        // Suite/layout wheel-count agreement is enforced downstream by
        // `RigidBodySpec::validate`, so the zip is over the common prefix.
        for (index, (momentum, wheel)) in additional[..wheel_count]
            .iter()
            .zip(attitude.reaction_wheels())
            .enumerate()
        {
            if momentum.abs() > wheel.max_momentum_nms() {
                return Err(LeibnizError::validation(format!(
                    "spacecraft-derived ADCS initial state: wheel momentum [{index}] = \
                     {momentum} N*m*s exceeds the max_momentum_nms {} of wheel '{}' — \
                     the wheel would be saturated from tick 0 (truth applies zero \
                     motor torque while telemetry records the commanded torque)",
                    wheel.max_momentum_nms(),
                    wheel.name(),
                )));
            }
        }

        // FSW actuator suite: the ADCS allocator chain reads the actuator
        // geometry only. The truth-side magnetic field magnetorquers actuate
        // against is a lane property, so the FSW suite carries no field.
        let actuators = ActuatorSuiteSpec {
            reaction_wheels: attitude.reaction_wheels().to_vec(),
            magnetorquers: attitude.magnetorquers().to_vec(),
            magnetic_field: None,
            cmgs: attitude.cmgs().to_vec(),
            rcs: spacecraft.propulsion().cloned(),
        };
        let sensors = SensorSuiteSpec {
            gyros: attitude.gyros().to_vec(),
            star_trackers: attitude.star_trackers().to_vec(),
            magnetometers: attitude.magnetometers().to_vec(),
            sun_sensors: attitude.sun_sensors().to_vec(),
            orbit: attitude.orbit_knowledge().cloned(),
        };

        Ok(AocsComponentRunRequest {
            rigid_body: RigidBodySpec {
                mass_properties: attitude.mass_properties().clone(),
                layout,
                // Torques are lane properties consumed by the dynamics component
                // only; the FSW request carries none.
                torques: Vec::new(),
                reference_orbit,
                actuators: Some(actuators),
            },
            t_start_s: simulation_start_s,
            control_dt_s: self.control_dt_s,
            tick_count: self.tick_count,
            estimator: self.estimator.clone(),
            sensors,
            environment: self.environment.clone(),
            guidance: self.guidance.clone(),
            controller: self.controller.clone(),
            allocator: self.allocator.clone(),
            slew: self.slew.clone(),
            cmg_allocator: self.cmg_allocator.clone(),
            momentum_manager: self.momentum_manager.clone(),
            seed: self.seed,
        })
    }
}

/// ADCS component configuration accepted by the unified simulation API.
#[derive(Debug, Clone)]
pub struct AdcsComponentConfig {
    config: AdcsSpacecraftConfig,
}

impl AdcsComponentConfig {
    /// Build an ADCS config whose hardware and initial truth state come from
    /// the modeled spacecraft object.
    pub fn from_spacecraft(config: AdcsSpacecraftConfig) -> Self {
        Self { config }
    }

    pub(crate) fn clock_requirement(&self, simulation_start_s: f64) -> ComponentClockRequirement {
        ComponentClockRequirement::new(
            simulation_start_s,
            self.config.control_dt_s,
            self.config.tick_count,
        )
    }

    pub(crate) fn validate(&self) -> LeibnizResult<()> {
        self.config.validate()
    }

    pub(crate) fn compile_request(
        &self,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        scenario_epoch_et: Option<f64>,
        simulation_start_s: f64,
        reference_orbit: Option<&ReferenceOrbit>,
    ) -> LeibnizResult<AocsComponentRunRequest> {
        self.config.compile_request(
            spacecraft,
            initial_state,
            scenario_epoch_et,
            simulation_start_s,
            reference_orbit,
        )
    }
}

impl SpacecraftComponentBlueprint for AdcsComponentConfig {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn kind(&self) -> ComponentKind {
        ComponentKind::Adcs
    }

    fn clock_requirement(&self, simulation_start_s: f64) -> Option<ComponentClockRequirement> {
        Some(AdcsComponentConfig::clock_requirement(
            self,
            simulation_start_s,
        ))
    }

    fn command_outputs(&self) -> ComponentCommandOutputs {
        ComponentCommandOutputs::actuator_only()
    }

    fn rebased_by_s(
        &self,
        shift_s: f64,
        span_s: f64,
    ) -> LeibnizResult<Option<Arc<dyn SpacecraftComponentBlueprint>>> {
        // Time-axis normalization: absolute-axis guidance starts
        // (`epoch + offset`) rebase with an absolute `t_eval`; relative-axis
        // starts (the common Python/CLI form: `0`, `100`, …) pass through so
        // they still fire on the rebased clock. Ambiguous starts (within one
        // grid span of both axis origins) are rejected rather than
        // misclassified. Cadence (`control_dt_s`, `tick_count`) is axis-free
        // and unchanged.
        use crate::dynamics::propagation::time_axis::rebase_time_checked;
        let entries: Vec<ModeTimelineEntry> = self
            .config
            .guidance
            .entries()
            .iter()
            .map(|entry| {
                Ok(ModeTimelineEntry {
                    start_s: rebase_time_checked(
                        entry.start_s,
                        shift_s,
                        span_s,
                        "guidance mode start",
                    )?,
                    mode: entry.mode.clone(),
                })
            })
            .collect::<LeibnizResult<_>>()?;
        // No absolute-axis starts → nothing changed; keep the existing Arc.
        if entries
            .iter()
            .zip(self.config.guidance.entries())
            .all(|(rebased, original)| rebased.start_s == original.start_s)
        {
            return Ok(None);
        }
        let mut config = self.config.clone();
        // Re-validate ordering: ModeTimeline::new requires finite, strictly
        // increasing starts, guarding against a mixed rebase/pass-through
        // classification inverting the timeline order.
        config.guidance = ModeTimeline::new(entries)?;
        Ok(Some(
            Arc::new(Self::from_spacecraft(config)) as Arc<dyn SpacecraftComponentBlueprint>
        ))
    }

    fn validate(&self) -> LeibnizResult<()> {
        AdcsComponentConfig::validate(self)
    }
}

impl From<AdcsSpacecraftConfig> for AdcsComponentConfig {
    fn from(config: AdcsSpacecraftConfig) -> Self {
        Self::from_spacecraft(config)
    }
}

/// The lane's initial state must sit AT the simulation start on the kernel's
/// clock axis. `TimeTag::EphemerisTime` is an ABSOLUTE anchor: with a
/// scenario epoch it maps to `state_epoch - scenario_epoch` on the clock axis
/// (the FROZEN input time-axis normalization,
/// `dynamics/propagation/time_axis.rs`, keeps the clock epoch-relative, so
/// the clock start no longer coincides with the absolute epoch); without a
/// scenario epoch the clock rides the request's raw axis and the tag is
/// compared directly. Relative/nondimensional tags already ride the clock
/// axis.
fn validate_adcs_state_time(
    time: &TimeTag,
    scenario_epoch_et: Option<f64>,
    simulation_start_s: f64,
) -> LeibnizResult<()> {
    let state_time_s = match (time, scenario_epoch_et) {
        (TimeTag::EphemerisTime(value), Some(epoch_et)) => value - epoch_et,
        (
            TimeTag::EphemerisTime(value)
            | TimeTag::RelativeSeconds(value)
            | TimeTag::Nondimensional(value),
            _,
        ) => *value,
    };
    if (state_time_s - simulation_start_s).abs() > ClockPlan::ENDPOINT_TOL_S {
        return Err(LeibnizError::validation(format!(
            "spacecraft-derived ADCS initial_state time {state_time_s} must match simulation start {simulation_start_s}",
        )));
    }
    Ok(())
}

pub(in crate::simulation) struct AdcsComponent {
    contract: ComponentContract,
    runtime: Option<AocsFswRuntime>,
}

impl AdcsComponent {
    #[allow(clippy::too_many_arguments)]
    pub(in crate::simulation) fn prepare(
        component_id: String,
        config: AdcsComponentConfig,
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        scenario_epoch_et: Option<f64>,
        clock: &ClockPlan,
        reference_orbit: Option<ReferenceOrbit>,
    ) -> LeibnizResult<Self> {
        let requirement = config.clock_requirement(clock.t_start_s());
        let request = config.compile_request(
            spacecraft,
            initial_state,
            scenario_epoch_et,
            clock.t_start_s(),
            reference_orbit.as_ref(),
        )?;
        clock.require_component_grid("ADCS", requirement)?;
        let control_dt_s = requirement.dt_s();
        let tick_count = requirement.tick_count();
        let validated = request.validate()?;
        let prepared = AocsComponentCompiler::prepare(validated)?;
        let runtime = AocsFswRuntime::new(prepared)?;
        let reads = vec![StateChannel::ObjectState, StateChannel::Trajectory];
        let writes = vec![
            StateChannel::Actuation,
            StateChannel::Attitude,
            StateChannel::Diagnostics,
        ];
        let mut contract = ComponentContract::new(
            component_id,
            ComponentKind::Adcs,
            SimulationPhase::Control,
            ComponentCadence::ControlTick {
                dt_s: control_dt_s,
                tick_count,
            },
            reads,
            writes,
        );
        // Surface the runtime's interior gyro sub-grid as a declared sub-cadence
        // (multiplicity 1 means no interior sub-grid — declare nothing) so the
        // lane dynamics component folds the matching interior grid into its dense
        // trajectory intervals.
        let interior_multiplicity = runtime.interior_multiplicity();
        if interior_multiplicity > 1 {
            contract = contract.with_sub_cadence(
                NonZeroU32::new(interior_multiplicity as u32)
                    .expect("interior multiplicity > 1 is a valid NonZeroU32"),
            );
        }
        Ok(Self {
            contract,
            runtime: Some(runtime),
        })
    }
}

impl SimulationComponent for AdcsComponent {
    fn contract(&self) -> &ComponentContract {
        &self.contract
    }

    fn tick(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<bool> {
        let tick = context.tick();
        let snapshot = context.local_state();
        let object_sample = snapshot.latest_object_state_sample().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "ADCS component '{}' requires authoritative object state at tick {} (t={} s)",
                self.contract.id(),
                tick.index,
                tick.time_s
            ))
        })?;
        let object_flat = object_sample.state.to_state_vector();
        let object_time_s = object_sample.time_s;
        let latest_interval = snapshot.latest_trajectory_interval();

        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("ADCS component was executed after it was finalized")
        })?;
        let advanced = runtime.advance_next_tick(&object_flat, object_time_s, latest_interval)?;
        if advanced {
            let actuator_commands = runtime.last_actuator_commands().cloned().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "ADCS component '{}' advanced tick {} without publishing actuator commands",
                    self.contract.id(),
                    tick.index
                ))
            })?;
            writes.put_actuator_command_sample(
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                actuator_commands,
            );
            // K6 (frozen convention 7): the per-tick echo of the authoritative
            // object state on `StateChannel::Attitude` is deleted — the run
            // trace (`object_state_samples` / `trajectory`) is the only
            // carrier of absolute state. `Attitude` now carries only the
            // FSW-derived `ComponentOutput` response staged at finalize.
        }
        Ok(advanced)
    }

    fn finalize(
        &mut self,
        state: &ObjectStateStore,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let runtime = self.runtime.take().ok_or_else(|| {
            LeibnizError::runtime("ADCS component was executed more than once in one lane")
        })?;
        let terminal = state.latest_object_state_sample().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "ADCS component '{}' requires terminal authoritative object state during finalization",
                self.contract.id()
            ))
        })?;
        let terminal_flat = terminal.state.to_state_vector();
        let response = runtime.finish(&terminal_flat, terminal.time_s)?;
        writes.put_component_output(ComponentOutput::new(
            self.contract.id().to_string(),
            ComponentKind::Adcs,
            StateChannel::Attitude,
            response,
        ));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{ControllerConfig, GuidanceModeConfig, ModeTimeline, ModeTimelineEntry, PdGains},
        dynamics::attitude::ReferenceOrbit,
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::{
            attitude::{AttitudeSubsystem, MassProperties, ReactionWheelSpec},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::rigid_body_layout::RigidBodyLayout,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn mass_properties() -> MassProperties {
        MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
            [0.0; 3],
        )
        .expect("SPD inertia builds")
    }

    fn reaction_wheels() -> Vec<ReactionWheelSpec> {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
            .iter()
            .enumerate()
            .map(|(index, &axis)| {
                ReactionWheelSpec::new(format!("rw-{index}"), axis, 0.2, 50.0, 0.05)
                    .expect("wheel spec builds")
            })
            .collect()
    }

    fn attitude_only_spacecraft() -> Spacecraft {
        let physical =
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("physical properties build");
        let attitude = AttitudeSubsystem::new(mass_properties())
            .with_reaction_wheels(reaction_wheels())
            .expect("attitude subsystem builds");
        Spacecraft::new(physical)
            .expect("spacecraft builds")
            .with_attitude(attitude)
            .expect("spacecraft attitude builds")
    }

    fn attitude_only_state() -> SpacecraftState {
        attitude_only_state_with_momenta(vec![0.0, 0.0, 0.0])
    }

    fn attitude_only_state_with_momenta(wheel_momenta_nms: Vec<f64>) -> SpacecraftState {
        SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(false, false, 3, 0).expect("layout builds"),
            None,
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            wheel_momenta_nms,
            Vec::new(),
        )
        .expect("attitude-only state builds")
    }

    fn config() -> AdcsSpacecraftConfig {
        AdcsSpacecraftConfig {
            control_dt_s: 1.0,
            tick_count: 10,
            estimator: EstimatorConfig::PerfectNav,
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
            slew: None,
            cmg_allocator: None,
            momentum_manager: None,
            seed: 42,
        }
    }

    fn reference_orbit() -> ReferenceOrbit {
        ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
        }
    }

    /// FROZEN time-axis normalization (propagation/time_axis.rs): absolute-
    /// axis guidance starts (`epoch + offset`) rebase with an absolute
    /// `t_eval`; relative-axis starts pass through. Cadence is unchanged.
    #[test]
    fn rebased_adcs_blueprint_shifts_absolute_guidance_starts_only() {
        let epoch = 8.0e8;
        let mut absolute_config = config();
        absolute_config.guidance = ModeTimeline::new(vec![
            ModeTimelineEntry {
                start_s: epoch,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            },
            ModeTimelineEntry {
                start_s: epoch + 5.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            },
        ])
        .expect("timeline builds");
        let component = AdcsComponentConfig::from_spacecraft(absolute_config);

        let rebased = component
            .rebased_by_s(epoch, 600.0)
            .expect("uniform shift preserves timeline validity")
            .expect("absolute-axis ADCS guidance starts must rebase");
        let rebased = rebased
            .downcast_ref::<AdcsComponentConfig>()
            .expect("rebased blueprint keeps its concrete type");

        let starts: Vec<f64> = rebased
            .config
            .guidance
            .entries()
            .iter()
            .map(|entry| entry.start_s)
            .collect();
        assert_eq!(starts, vec![0.0, 5.0]);
        assert_eq!(rebased.config.control_dt_s, 1.0);
        assert_eq!(rebased.config.tick_count, 10);
    }

    /// Relative-axis guidance starts (the common Python/CLI form) must NOT
    /// shift when `t_eval` alone was absolute — otherwise a mode switch at
    /// relative `t=5 s` becomes `5 - epoch` and never activates.
    #[test]
    fn rebased_adcs_blueprint_leaves_relative_guidance_starts_unchanged() {
        let epoch = 8.0e8;
        let mut relative_config = config();
        relative_config.guidance = ModeTimeline::new(vec![
            ModeTimelineEntry {
                start_s: 0.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            },
            ModeTimelineEntry {
                start_s: 5.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            },
        ])
        .expect("timeline builds");
        let component = AdcsComponentConfig::from_spacecraft(relative_config);

        let rebased = component
            .rebased_by_s(epoch, 600.0)
            .expect("relative-axis starts are a no-op rebase");
        assert!(
            rebased.is_none(),
            "relative-axis ADCS guidance must not be rewritten"
        );
    }

    /// An epoch magnitude comparable to the span makes a guidance start
    /// ambiguous under the magnitude heuristic: it must be rejected instead
    /// of silently rebased onto the wrong axis.
    #[test]
    fn rebased_adcs_blueprint_rejects_an_ambiguous_guidance_start() {
        let epoch = 86_400.0;
        let span = 86_400.0;
        let mut ambiguous_config = config();
        ambiguous_config.guidance = ModeTimeline::new(vec![
            ModeTimelineEntry {
                start_s: 0.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            },
            ModeTimelineEntry {
                start_s: 50_000.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            },
        ])
        .expect("timeline builds");
        let component = AdcsComponentConfig::from_spacecraft(ambiguous_config);

        let err = component
            .rebased_by_s(epoch, span)
            .expect_err("an ambiguous guidance start must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        let msg = err.to_string();
        assert!(msg.contains("ambiguous"), "message was: {msg}");
        assert!(msg.contains("guidance mode start"), "message was: {msg}");
    }

    #[test]
    fn attitude_only_compile_without_reference_orbit_is_rejected() {
        let spacecraft = attitude_only_spacecraft();
        let state = attitude_only_state();
        let err = config()
            .compile_request(&spacecraft, &state, None, 0.0, None)
            .expect_err("attitude-only ADCS lane without a reference orbit must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("attitude-only") && msg.contains("reference-orbit"),
            "error should name the missing reference-orbit decode context: {msg}"
        );
    }

    #[test]
    fn attitude_only_compile_with_reference_orbit_validates() {
        let spacecraft = attitude_only_spacecraft();
        let state = attitude_only_state();
        let orbit = reference_orbit();
        let request = config()
            .compile_request(&spacecraft, &state, None, 0.0, Some(&orbit))
            .expect("attitude-only ADCS lane with a reference orbit compiles");
        request
            .validate()
            .expect("the compiled attitude-only request validates");
    }

    /// K5 surviving-behavior pin: the non-zero-gimbal early gate in
    /// `compile_request` outlives the truth-seed deletion, with its message
    /// unchanged.
    #[test]
    fn non_zero_initial_gimbal_angles_rejected() {
        let spacecraft = attitude_only_spacecraft();
        let state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(false, false, 3, 1).expect("gimbal layout builds"),
            None,
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            vec![0.0, 0.0, 0.0],
            vec![0.5],
        )
        .expect("gimbal state builds");
        let orbit = reference_orbit();
        let err = config()
            .compile_request(&spacecraft, &state, None, 0.0, Some(&orbit))
            .expect_err("non-zero initial gimbal angles must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("non-zero initial CMG gimbal angles"),
            "error should name the non-zero gimbal rejection: {msg}"
        );
    }

    /// K5 relocated gate (resurrects the pre-K5 request-level
    /// `wheel_momenta_beyond_spec_limit_rejected`): an initial wheel
    /// momentum whose magnitude exceeds that wheel's `max_momentum_nms` is
    /// rejected at compile — the truth dynamics zeroes motor torque
    /// commanded into a saturated wheel while telemetry records the
    /// commanded torque, so an over-limit seed silently corrupts
    /// closed-loop results from tick 0.
    #[test]
    fn initial_wheel_momentum_beyond_spec_limit_rejected() {
        let spacecraft = attitude_only_spacecraft();
        let orbit = reference_orbit();
        // The fixture wheels carry max_momentum_nms = 50.
        let over = attitude_only_state_with_momenta(vec![0.0, 60.0, 0.0]);
        let err = config()
            .compile_request(&spacecraft, &over, None, 0.0, Some(&orbit))
            .expect_err("over-limit initial wheel momentum must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("wheel momentum [1]")
                && msg.contains("max_momentum_nms")
                && msg.contains("rw-1"),
            "error should name the over-limit wheel and its momentum limit: {msg}"
        );

        // Saturation is symmetric: a negative over-limit momentum is rejected too.
        let negative_over = attitude_only_state_with_momenta(vec![-50.001, 0.0, 0.0]);
        let err = config()
            .compile_request(&spacecraft, &negative_over, None, 0.0, Some(&orbit))
            .expect_err("negative over-limit initial wheel momentum must be rejected");
        assert!(
            err.to_string().contains("wheel momentum [0]"),
            "error should name the over-limit wheel: {err}"
        );

        // Exactly at the limit is allowed (the gate is strict-greater).
        let at_limit = attitude_only_state_with_momenta(vec![50.0, -50.0, 0.0]);
        config()
            .compile_request(&spacecraft, &at_limit, None, 0.0, Some(&orbit))
            .expect("at-limit initial wheel momenta compile");
    }

    /// K5 surviving-behavior pin: the initial-object-state shape gates in
    /// `compile_request` (attitude present, angular rate present,
    /// wheel/gimbal additional-length agreement) survive the truth-seed
    /// deletion as discard-value validations with unchanged messages.
    /// `SpacecraftState`'s constructors make the malformed states
    /// unbuildable from a unit test, so the defense-in-depth gates are
    /// pinned on the production source text (the repo's guardrail idiom).
    #[test]
    fn compile_request_state_shape_gate_messages_are_pinned() {
        let source = include_str!("adcs.rs");
        for needle in [
            format!(
                "spacecraft-derived ADCS components require initial_state.{}",
                "attitude"
            ),
            format!(
                "spacecraft-derived ADCS components require initial_state.{}",
                "angular_rate"
            ),
            format!("wheel/gimbal {} values", "additional"),
        ] {
            assert!(
                source.contains(&needle),
                "compile_request must keep the state-shape gate message: {needle}"
            );
        }
    }
}
