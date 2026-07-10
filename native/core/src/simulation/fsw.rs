//! Shared spacecraft-to-FSW input lowering.

use crate::{
    adcs::SensorSuiteSpec,
    dynamics::attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
    mission::spacecraft::{Spacecraft, SpacecraftState, TimeTag},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
    },
};
/// Component-specific truth-layout policy applied by the common FSW lowerer.
#[derive(Debug, Clone, Copy)]
pub(super) enum FswSpacecraftUse<'a> {
    /// ADCS accepts coupled truth or attitude-only truth backed by a reference
    /// orbit supplied by the lane dynamics declaration.
    Adcs {
        attitude_only_reference_orbit: Option<&'a ReferenceOrbit>,
    },
    /// RPO needs coupled truth because relative translation is part of its FSW
    /// input.
    RpoChaser,
}

impl FswSpacecraftUse<'_> {
    fn component_subject(self) -> &'static str {
        match self {
            Self::Adcs { .. } => "spacecraft-derived ADCS components",
            Self::RpoChaser => "spacecraft-derived RPO components",
        }
    }

    fn state_subject(self) -> &'static str {
        match self {
            Self::Adcs { .. } => "spacecraft-derived ADCS state",
            Self::RpoChaser => "spacecraft-derived RPO chaser state",
        }
    }

    fn initial_state_subject(self) -> &'static str {
        match self {
            Self::Adcs { .. } => "initial_state",
            Self::RpoChaser => "chaser initial_state",
        }
    }

    fn spacecraft_attitude_subject(self) -> &'static str {
        match self {
            Self::Adcs { .. } => "spacecraft.attitude",
            Self::RpoChaser => "chaser spacecraft.attitude",
        }
    }

    fn reference_orbit(
        self,
        layout: crate::runtime::rigid_body_layout::RigidBodyLayout,
    ) -> LeibnizResult<Option<ReferenceOrbit>> {
        if layout.coupled() {
            return Ok(None);
        }
        match self {
            Self::Adcs {
                attitude_only_reference_orbit,
            } => attitude_only_reference_orbit
                .cloned()
                .map(Some)
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "ADCS attitude-only lane (uncoupled RigidBody initial state) requires a \
                     reference-orbit lane dynamics model to supply position/velocity for the \
                     attitude-only truth decode; attach \
                     SimulatedSpacecraft::with_dynamics(LaneDynamicsSpec::reference_orbit(..)) \
                     (or use a coupled RigidBody layout with two-body/scenario dynamics)",
                    )
                }),
            Self::RpoChaser => Err(LeibnizError::validation(
                "spacecraft-derived RPO components require a coupled RigidBody initial_state layout",
            )),
        }
    }
}

/// Validated hardware, layout, and state-derived inputs shared by physical FSW
/// components.
#[derive(Debug, Clone)]
pub(super) struct FswSpacecraftInputs {
    pub(super) rigid_body: RigidBodySpec,
    pub(super) sensors: SensorSuiteSpec,
    pub(super) translational_state: Option<([f64; 3], [f64; 3])>,
}

impl FswSpacecraftInputs {
    /// Lower the common spacecraft hardware and initial-state facts used by
    /// ADCS and RPO. Component guidance, target, safety, and controller policy
    /// deliberately remain outside this abstraction.
    pub(super) fn lower(
        spacecraft: &Spacecraft,
        initial_state: &SpacecraftState,
        use_case: FswSpacecraftUse<'_>,
    ) -> LeibnizResult<Self> {
        let attitude = spacecraft.attitude().ok_or_else(|| {
            LeibnizError::validation(format!(
                "{} require {}",
                use_case.component_subject(),
                use_case.spacecraft_attitude_subject(),
            ))
        })?;
        let layout = match initial_state.state_layout() {
            StateLayout::RigidBody(layout) => layout,
            other => {
                return Err(LeibnizError::validation(match use_case {
                    FswSpacecraftUse::Adcs { .. } => format!(
                        "spacecraft-derived ADCS components require a RigidBody initial_state layout, got {other:?}",
                    ),
                    FswSpacecraftUse::RpoChaser => format!(
                        "spacecraft-derived RPO components require a coupled RigidBody initial_state layout, got {other:?}",
                    ),
                }));
            }
        };
        let reference_orbit = use_case.reference_orbit(layout)?;

        initial_state.attitude().ok_or_else(|| {
            LeibnizError::validation(format!(
                "{} require {}.attitude",
                use_case.component_subject(),
                use_case.initial_state_subject(),
            ))
        })?;
        initial_state.angular_rate().ok_or_else(|| {
            LeibnizError::validation(format!(
                "{} require {}.angular_rate",
                use_case.component_subject(),
                use_case.initial_state_subject(),
            ))
        })?;

        let wheel_count = layout.wheel_count();
        let gimbal_count = layout.gimbal_count();
        let additional = initial_state.additional_state();
        if additional.len() != wheel_count + gimbal_count {
            return Err(LeibnizError::validation(format!(
                "{} requires {} wheel/gimbal additional values, got {}",
                use_case.state_subject(),
                wheel_count + gimbal_count,
                additional.len(),
            )));
        }
        if additional[wheel_count..]
            .iter()
            .any(|gimbal_angle| gimbal_angle.abs() > 1.0e-12)
        {
            return Err(LeibnizError::validation(format!(
                "{} do not yet support non-zero initial CMG gimbal angles",
                use_case.component_subject(),
            )));
        }
        for (index, (momentum, wheel)) in additional[..wheel_count]
            .iter()
            .zip(attitude.reaction_wheels())
            .enumerate()
        {
            if momentum.abs() > wheel.max_momentum_nms() {
                return Err(LeibnizError::validation(format!(
                    "{}: wheel momentum [{index}] = {momentum} N*m*s exceeds the \
                     max_momentum_nms {} of wheel '{}' — the wheel would be saturated from \
                     tick 0 (truth applies zero motor torque while telemetry records the \
                     commanded torque)",
                    use_case.state_subject(),
                    wheel.max_momentum_nms(),
                    wheel.name(),
                )));
            }
        }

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
        let rigid_body = RigidBodySpec {
            mass_properties: attitude.mass_properties().clone(),
            layout,
            torques: Vec::new(),
            reference_orbit,
            actuators: Some(actuators),
        };
        rigid_body.validate()?;
        sensors.validate()?;

        let translational_state = layout
            .coupled()
            .then(|| initial_state.translational_components())
            .transpose()?;
        Ok(Self {
            rigid_body,
            sensors,
            translational_state,
        })
    }
}

/// Physical FSW state whose clock position is being validated.
#[derive(Debug, Clone, Copy)]
pub(super) enum PhysicalFswStateRole {
    Adcs,
    RpoChaser,
    RpoTarget,
}

impl PhysicalFswStateRole {
    fn label(self) -> &'static str {
        match self {
            Self::Adcs => "ADCS",
            Self::RpoChaser => "RPO chaser",
            Self::RpoTarget => "RPO target",
        }
    }
}

/// Validate and normalize a physical FSW state time onto the simulation clock.
pub(super) fn validate_physical_simulation_time(
    role: PhysicalFswStateRole,
    time: &TimeTag,
    scenario_epoch_et: Option<f64>,
    simulation_start_s: f64,
) -> LeibnizResult<()> {
    let state_time_s = match (time, scenario_epoch_et) {
        (TimeTag::EphemerisTime(value), Some(epoch_et)) => value - epoch_et,
        (TimeTag::EphemerisTime(value) | TimeTag::RelativeSeconds(value), _) => *value,
        (TimeTag::Nondimensional(value), _) => {
            return Err(LeibnizError::validation(format!(
                "spacecraft-derived {} initial_state must use Physical Simulation Time; \
                 nondimensional time {value} cannot drive physical FSW",
                role.label(),
            )));
        }
    };
    if (state_time_s - simulation_start_s).abs()
        > super::ComponentClockRequirement::ENDPOINT_TOLERANCE_S
    {
        return Err(LeibnizError::validation(format!(
            "spacecraft-derived {} initial_state time {state_time_s} must match simulation start {simulation_start_s}",
            role.label(),
        )));
    }
    Ok(())
}

/// Require an FSW component's authoritative local sample to be committed at
/// the current scheduler tick rather than silently consuming stale truth.
pub(super) fn require_authoritative_sample_at_tick(
    component_id: &str,
    sample_time_s: f64,
    tick_index: usize,
    tick_time_s: f64,
) -> LeibnizResult<()> {
    if (sample_time_s - tick_time_s).abs() > super::ComponentClockRequirement::ENDPOINT_TOLERANCE_S
    {
        return Err(LeibnizError::runtime(format!(
            "FSW component '{component_id}' authoritative object-state sample time {sample_time_s} s does not match scheduler tick {tick_index} at {tick_time_s} s",
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{AttitudeSensor, SensorKind, fsw_control::SensorCadencePlan},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::{
            attitude::{AttitudeSubsystem, MassProperties, ReactionWheelSpec},
            spacecraft::{FrameSpec, PhysicalProperties},
        },
        runtime::rigid_body_layout::RigidBodyLayout,
    };

    fn common_spacecraft_and_state() -> LeibnizResult<(Spacecraft, SpacecraftState)> {
        let wheels = [
            ("rw-x", [1.0, 0.0, 0.0]),
            ("rw-y", [0.0, 1.0, 0.0]),
            ("rw-z", [0.0, 0.0, 1.0]),
        ]
        .into_iter()
        .map(|(name, axis)| ReactionWheelSpec::new(name, axis, 0.2, 50.0, 0.05))
        .collect::<LeibnizResult<Vec<_>>>()?;
        let attitude = AttitudeSubsystem::new(MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
            [0.0; 3],
        )?)
        .with_reaction_wheels(wheels)?;
        let spacecraft = Spacecraft::new(PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?)?
            .with_attitude(attitude)?;
        let state = SpacecraftState::rigid_body(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::physical("J2000"),
            RigidBodyLayout::new(true, false, 3, 0)?,
            Some(([7000.0, 0.0, 0.0], [0.0, 7.5, 0.0])),
            None,
            QUAT_IDENTITY,
            [0.0; 3],
            vec![0.125, -0.25, 0.5],
            Vec::new(),
        )?;
        Ok((spacecraft, state))
    }

    fn field_bytes(inputs: &FswSpacecraftInputs) -> Vec<u8> {
        format!(
            "rigid_body={:?};sensors={:?};translational_state={:?}",
            inputs.rigid_body, inputs.sensors, inputs.translational_state,
        )
        .into_bytes()
    }

    #[test]
    fn adcs_and_rpo_lower_field_identical_common_inputs_for_same_spacecraft() -> LeibnizResult<()> {
        let (spacecraft, state) = common_spacecraft_and_state()?;
        let adcs = FswSpacecraftInputs::lower(
            &spacecraft,
            &state,
            FswSpacecraftUse::Adcs {
                attitude_only_reference_orbit: None,
            },
        )?;
        let rpo = FswSpacecraftInputs::lower(&spacecraft, &state, FswSpacecraftUse::RpoChaser)?;

        assert_eq!(field_bytes(&adcs), field_bytes(&rpo));
        Ok(())
    }

    #[test]
    fn physical_fsw_time_rejects_nondimensional_tags() {
        let error = validate_physical_simulation_time(
            PhysicalFswStateRole::Adcs,
            &TimeTag::Nondimensional(0.0),
            None,
            0.0,
        )
        .expect_err("nondimensional time must not drive physical FSW");

        assert!(error.to_string().contains("Physical Simulation Time"));
    }

    #[test]
    fn physical_fsw_time_accepts_relative_and_ephemeris_tags() -> LeibnizResult<()> {
        validate_physical_simulation_time(
            PhysicalFswStateRole::Adcs,
            &TimeTag::RelativeSeconds(4.0),
            None,
            4.0,
        )?;
        validate_physical_simulation_time(
            PhysicalFswStateRole::RpoTarget,
            &TimeTag::EphemerisTime(104.0),
            Some(100.0),
            4.0,
        )?;
        validate_physical_simulation_time(
            PhysicalFswStateRole::RpoChaser,
            &TimeTag::RelativeSeconds(4.0),
            Some(100.0),
            4.0,
        )?;
        Ok(())
    }

    #[test]
    fn authoritative_fsw_sample_must_match_scheduler_tick() {
        require_authoritative_sample_at_tick("adcs", 4.0, 2, 4.0)
            .expect("same-tick truth is valid");
        let error = require_authoritative_sample_at_tick("adcs", 2.0, 2, 4.0)
            .expect_err("stale truth must not drive FSW");

        assert!(
            error
                .to_string()
                .contains("does not match scheduler tick 2")
        );
    }

    struct RateSensor {
        name: &'static str,
        rate_hz: f64,
    }

    impl AttitudeSensor for RateSensor {
        fn name(&self) -> &str {
            self.name
        }

        fn kind(&self) -> SensorKind {
            SensorKind::Gyro
        }

        fn sample_rate_hz(&self) -> f64 {
            self.rate_hz
        }

        fn sample(
            &mut self,
            _truth: &crate::adcs::estimation::AttitudeTruth,
            _env: &dyn crate::adcs::AocsEnvironment,
            _rng: &mut crate::math::rng::SeededRng,
        ) -> LeibnizResult<Option<crate::adcs::Measurement>> {
            Ok(None)
        }
    }

    #[test]
    fn one_cadence_plan_drives_subgrid_and_runtime_due_rules() -> LeibnizResult<()> {
        let sensors: Vec<Box<dyn AttitudeSensor>> = vec![
            Box::new(RateSensor {
                name: "gyro",
                rate_hz: 40.0,
            }),
            Box::new(RateSensor {
                name: "tracker",
                rate_hz: 5.0,
            }),
        ];
        let plan = SensorCadencePlan::compile_runtime_sensors(&sensors, 0.1, "test FSW")?;

        assert_eq!(plan.interior_multiplicity(), 4);
        let gyro = plan.channel_cadence(0, "gyro")?;
        let tracker = plan.channel_cadence(1, "tracker")?;
        assert!(gyro.is_due(1, false));
        assert!(!tracker.is_due(1, true));
        assert!(tracker.is_due(2, true));
        assert!(!tracker.is_due(2, false));
        Ok(())
    }

    #[test]
    fn cadence_plan_rejects_an_unresolvable_control_tick() {
        let sensors: Vec<Box<dyn AttitudeSensor>> = Vec::new();
        let error = SensorCadencePlan::compile_runtime_sensors(&sensors, f64::NAN, "test FSW")
            .expect_err("NaN cadence must fail before runtime due checks");
        assert!(error.to_string().contains("control_dt_s"));
    }
}
