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

use std::num::NonZeroU32;

use super::{
    AdcsOutputResources, ComponentClockRequirement, SimulationComponentOutputResources,
    SimulationComponentOutputWork,
    fsw::{
        FswSpacecraftInputs, FswSpacecraftUse, PhysicalFswStateRole,
        require_authoritative_sample_at_tick, validate_physical_simulation_time,
    },
    kernel::{
        ComponentCadence, ComponentContract, ComponentKind, ComponentOutput, ComponentStateReader,
        ComponentTickOutcome, SimulationComponent, SimulationPhase, SimulationTickContext,
        StatePort, StateReadDependency, StateUnitOfWork, clock::ClockPlan,
    },
    trajectory::SYNTHESIZED_DYNAMICS_COMPONENT_ID,
};
use crate::{
    adcs::{
        AocsComponentRunRequest, AocsEnvironmentSpec, CmgSteeringConfig, ControllerConfig,
        EstimatorConfig, ModeTimeline, ModeTimelineEntry, MomentumManagerConfig, SlewConfig,
        WheelAllocatorConfig,
        simulation::{
            AocsComponentCompiler, AocsFswRuntime, FswTrajectoryInterval, PreparedAocsComponentRun,
        },
    },
    dynamics::attitude::ReferenceOrbit,
    mission::spacecraft::{Spacecraft, SpacecraftState},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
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
        validate_physical_simulation_time(
            PhysicalFswStateRole::Adcs,
            initial_state.time(),
            scenario_epoch_et,
            simulation_start_s,
        )?;
        let FswSpacecraftInputs {
            rigid_body,
            sensors,
            ..
        } = FswSpacecraftInputs::lower(
            spacecraft,
            initial_state,
            FswSpacecraftUse::Adcs {
                attitude_only_reference_orbit: reference_orbit,
            },
        )?;

        Ok(AocsComponentRunRequest {
            rigid_body,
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

    pub(crate) fn output_work(
        &self,
        spacecraft: &Spacecraft,
        component_id_bytes: usize,
    ) -> LeibnizResult<SimulationComponentOutputWork> {
        let attitude = spacecraft.attitude().ok_or_else(|| {
            LeibnizError::validation(
                "simulation ADCS output descriptor requires spacecraft attitude hardware",
            )
        })?;
        let gyro_count = attitude.gyros().len();
        let sensor_count = gyro_count
            .checked_add(attitude.star_trackers().len())
            .and_then(|value| value.checked_add(attitude.magnetometers().len()))
            .and_then(|value| value.checked_add(attitude.sun_sensors().len()))
            .and_then(|value| value.checked_add(usize::from(attitude.orbit_knowledge().is_some())))
            .ok_or_else(|| {
                LeibnizError::validation("simulation ADCS output sensor-count arithmetic overflow")
            })?;
        let gyro_interior_multiplicity = crate::adcs::validated_gyro_interior_multiplicity(
            attitude.gyros(),
            self.config.control_dt_s,
            "simulation ADCS output descriptor",
        )? as usize;
        Ok(SimulationComponentOutputWork::adcs(AdcsOutputResources {
            component: SimulationComponentOutputResources {
                tick_count: self.config.tick_count,
                component_id_bytes,
                sensor_count,
                gyro_count,
                gyro_interior_multiplicity,
            },
            guidance_entry_count: self.config.guidance.entries().len(),
            guidance_profile_point_count: self.config.guidance.profile_point_count()?,
        }))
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

impl AdcsComponentConfig {
    pub(crate) fn rebased_by_s(&self, shift_s: f64, span_s: f64) -> LeibnizResult<Option<Self>> {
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
        Ok(Some(Self::from_spacecraft(config)))
    }
}

impl From<AdcsSpacecraftConfig> for AdcsComponentConfig {
    fn from(config: AdcsSpacecraftConfig) -> Self {
        Self::from_spacecraft(config)
    }
}

pub(in crate::simulation) struct AdcsComponent {
    contract: ComponentContract,
    prepared: Option<PreparedAocsComponentRun>,
    runtime: Option<AocsFswRuntime>,
}

impl AdcsComponent {
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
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
        let reads = vec![
            StateReadDependency::new(StatePort::object_state(SYNTHESIZED_DYNAMICS_COMPONENT_ID)),
            StateReadDependency::new(StatePort::trajectory_interval(
                SYNTHESIZED_DYNAMICS_COMPONENT_ID,
            )),
        ];
        let writes = vec![
            StatePort::actuator_command(component_id.as_str()),
            StatePort::adcs_output(component_id.as_str()),
        ];
        let mut contract = ComponentContract::new(
            component_id.as_str(),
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
        let interior_multiplicity = prepared.interior_multiplicity();
        if interior_multiplicity > 1 {
            contract = contract.with_sub_cadence(
                NonZeroU32::new(interior_multiplicity as u32)
                    .expect("interior multiplicity > 1 is a valid NonZeroU32"),
            );
        }
        Ok(Self {
            contract,
            prepared: Some(prepared),
            runtime: None,
        })
    }
}

impl SimulationComponent for AdcsComponent {
    fn contract(&self) -> &ComponentContract {
        &self.contract
    }

    fn initialize(
        &mut self,
        _environment: &super::kernel::environment::ResolvedSimulationEnvironment,
        _writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let prepared = self.prepared.take().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "ADCS component '{}' lost its prepared runtime before execution initialization",
                self.contract.id()
            ))
        })?;
        self.runtime = Some(AocsFswRuntime::new(prepared)?);
        Ok(())
    }

    fn tick(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<ComponentTickOutcome> {
        let tick = context.tick();
        let snapshot = context.local_state();
        snapshot.require_lane_valid_at(tick.time_s)?;
        let object_sample = snapshot
            .latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "ADCS component '{}' requires authoritative object state at tick {} (t={} s)",
                    self.contract.id(),
                    tick.index,
                    tick.time_s
                ))
            })?;
        require_authoritative_sample_at_tick(
            self.contract.id(),
            object_sample.time_s,
            tick.index,
            tick.time_s,
        )?;
        let object_flat = object_sample.state.to_state_vector();
        let object_time_s = object_sample.time_s;
        let latest_interval =
            snapshot.latest_trajectory_interval(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?;
        let fsw_interval = latest_interval.map(|interval| {
            FswTrajectoryInterval::new(interval.end_time_s, interval.trajectory.as_ref())
        });

        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "ADCS component '{}' ticked before execution initialization",
                self.contract.id()
            ))
        })?;
        runtime.advance_tick(
            tick.index,
            tick.time_s,
            &object_flat,
            object_time_s,
            fsw_interval.as_ref(),
        )?;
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
        Ok(ComponentTickOutcome::Continue)
    }

    fn finalize(
        self: Box<Self>,
        state: ComponentStateReader<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let Self {
            contract, runtime, ..
        } = *self;
        let runtime = runtime.ok_or_else(|| {
            LeibnizError::runtime(format!(
                "ADCS component '{}' finalized before execution initialization",
                contract.id()
            ))
        })?;
        let terminal = state
            .latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "ADCS component '{}' requires terminal authoritative object state during finalization",
                    contract.id()
                ))
            })?;
        let terminal_flat = terminal.state.to_state_vector();
        let response = runtime.finish(&terminal_flat, terminal.time_s)?;
        writes.put_component_output(ComponentOutput::adcs(contract.id().to_string(), response));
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
        attitude_only_state_at_time(TimeTag::EphemerisTime(0.0), wheel_momenta_nms)
    }

    fn attitude_only_state_at_time(time: TimeTag, wheel_momenta_nms: Vec<f64>) -> SpacecraftState {
        SpacecraftState::rigid_body(
            time,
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
    fn rebased_adcs_config_shifts_absolute_guidance_starts_only() {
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
    fn rebased_adcs_config_leaves_relative_guidance_starts_unchanged() {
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
    fn rebased_adcs_config_rejects_an_ambiguous_guidance_start() {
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

    #[test]
    fn request_preparation_rejects_nondimensional_adcs_state_time() {
        let state = attitude_only_state_at_time(TimeTag::Nondimensional(0.0), vec![0.0, 0.0, 0.0]);
        let error = config()
            .compile_request(
                &attitude_only_spacecraft(),
                &state,
                None,
                0.0,
                Some(&reference_orbit()),
            )
            .expect_err("nondimensional state time must fail ADCS preparation");

        assert!(error.to_string().contains("Physical Simulation Time"));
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

    /// Malformed state shapes are unconstructable through `SpacecraftState`;
    /// keep their defense-in-depth gates in the shared lowerer rather than
    /// reintroducing an ADCS copy.
    #[test]
    fn compile_request_delegates_state_shape_gates_to_shared_fsw_lowerer() {
        let source = include_str!("adcs.rs");
        assert!(source.contains("FswSpacecraftInputs::lower"));
        assert!(!source.contains(&["wheel/gimbal", " additional values"].concat()));
    }
}
