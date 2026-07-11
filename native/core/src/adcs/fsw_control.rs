//! Shared validated FSW control policy and sensor cadence planning.

#[cfg(test)]
use crate::adcs::AttitudeSensor;
use crate::{
    adcs::{
        AocsEnvironmentSpec, CmgSteeringConfig, ControllerConfig, EstimatorConfig,
        MomentumManagerConfig, SensorSuiteSpec, SlewConfig, WheelAllocatorConfig,
        control::ScriptedOutputKind, estimation::InitialAttitude,
        sensors::orbit::ORBIT_KNOWLEDGE_SENSOR_NAME,
    },
    dynamics::attitude::{
        RigidBodySpec, commands::MAX_ZOH_COMMAND_TICKS, torques::TorqueModelConfig,
    },
    mission::attitude::GyroSpec,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_finite, require_positive_finite},
    },
};

/// Validate the shared gyro cadence and return its exact interior-grid
/// multiplicity (`1` when the spacecraft has no gyro sub-grid).
pub(crate) fn validated_gyro_interior_multiplicity(
    gyros: &[GyroSpec],
    control_dt_s: f64,
    label: &str,
) -> LeibnizResult<u32> {
    require_positive_finite(control_dt_s, &format!("{label} control_dt_s"))?;
    let control_rate_hz = 1.0 / control_dt_s;
    let mut shared: Option<(String, u32)> = None;
    for gyro in gyros {
        let (_, multiplicity) = classify_gyro_cadence(
            gyro.name(),
            gyro.sample_rate_hz(),
            control_dt_s,
            control_rate_hz,
            label,
        )?;
        if let Some((first_name, first_multiplicity)) = &shared
            && *first_multiplicity != multiplicity
        {
            return Err(LeibnizError::validation(format!(
                "{label}: gyro '{}' declares interior multiplicity \
                 {multiplicity}, but gyro '{first_name}' declares \
                 {first_multiplicity}; all gyros must share one interior \
                 truth sub-grid",
                gyro.name(),
            )));
        }
        shared.get_or_insert_with(|| (gyro.name().to_string(), multiplicity));
    }
    Ok(shared.map_or(1, |(_, multiplicity)| multiplicity))
}

/// Absolute tolerance for integer sensor-cadence classification.
const CADENCE_INTEGRALITY_TOL: f64 = 1.0e-6;

/// Maximum gyro samples represented inside one control tick.
const MAX_INTERIOR_MULTIPLICITY: f64 = 100.0;

/// Maximum control-tick divisor for a slower non-gyro sensor.
const MAX_SENSOR_DIVISOR: f64 = 1_000_000.0;

/// Runtime schedule for one sensor channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SensorCadence {
    /// The channel is due at every truth sub-sample.
    EverySubSample,
    /// The channel is due at the boundary of every `d`th control tick.
    EveryDTicks(u64),
}

impl SensorCadence {
    /// Decide whether this channel is due using index arithmetic only.
    pub(crate) fn is_due(self, tick_index: u64, is_boundary: bool) -> bool {
        match self {
            Self::EverySubSample => true,
            Self::EveryDTicks(divisor) => is_boundary && tick_index.is_multiple_of(divisor),
        }
    }
}

/// One validated cadence decision per declared sensor, plus the single gyro
/// interior-grid multiplicity consumed by both ADCS and RPO runtimes.
#[derive(Debug, Clone)]
pub(crate) struct SensorCadencePlan {
    channels: Vec<(String, SensorCadence)>,
    interior_multiplicity: u32,
}

impl SensorCadencePlan {
    /// Compile the production cadence plan from the canonical sensor suite.
    fn compile(
        sensors: &SensorSuiteSpec,
        estimator: &EstimatorConfig,
        environment: &AocsEnvironmentSpec,
        control_dt_s: f64,
        label: &str,
    ) -> LeibnizResult<Self> {
        require_positive_finite(control_dt_s, &format!("{label} control_dt_s"))?;
        let control_rate_hz = 1.0 / control_dt_s;
        let mut channels = Vec::new();
        let interior_multiplicity =
            validated_gyro_interior_multiplicity(&sensors.gyros, control_dt_s, label)?;

        for gyro in &sensors.gyros {
            let (cadence, _) = classify_gyro_cadence(
                gyro.name(),
                gyro.sample_rate_hz(),
                control_dt_s,
                control_rate_hz,
                label,
            )?;
            channels.push((gyro.name().to_string(), cadence));
        }
        for star_tracker in &sensors.star_trackers {
            channels.push((
                star_tracker.name().to_string(),
                classify_divisor_cadence(
                    "star tracker",
                    star_tracker.name(),
                    star_tracker.sample_rate_hz(),
                    control_dt_s,
                    control_rate_hz,
                    label,
                )?,
            ));
        }
        for magnetometer in &sensors.magnetometers {
            channels.push((
                magnetometer.name().to_string(),
                classify_divisor_cadence(
                    "magnetometer",
                    magnetometer.name(),
                    magnetometer.sample_rate_hz(),
                    control_dt_s,
                    control_rate_hz,
                    label,
                )?,
            ));
        }
        for sun_sensor in &sensors.sun_sensors {
            channels.push((
                sun_sensor.name().to_string(),
                classify_divisor_cadence(
                    "sun sensor",
                    sun_sensor.name(),
                    sun_sensor.sample_rate_hz(),
                    control_dt_s,
                    control_rate_hz,
                    label,
                )?,
            ));
        }
        if sensors.orbit.is_some() {
            channels.push((
                ORBIT_KNOWLEDGE_SENSOR_NAME.to_string(),
                SensorCadence::EveryDTicks(1),
            ));
        }

        let plan = Self {
            channels,
            interior_multiplicity,
        };
        plan.validate_estimator_initialization(sensors, estimator, environment, label)?;
        Ok(plan)
    }

    /// Preserve the low-level pipeline constructor for unit-level stage tests
    /// while routing its cadence classification through this single policy.
    #[cfg(test)]
    pub(crate) fn compile_runtime_sensors(
        sensors: &[Box<dyn AttitudeSensor>],
        control_dt_s: f64,
        label: &str,
    ) -> LeibnizResult<Self> {
        require_positive_finite(control_dt_s, &format!("{label} control_dt_s"))?;
        let mut channels = Vec::with_capacity(sensors.len());
        let mut interior: Option<(String, u32)> = None;
        for sensor in sensors {
            let (cadence, multiplicity) = classify_runtime_cadence(
                sensor.name(),
                sensor.sample_rate_hz(),
                control_dt_s,
                label,
            )?;
            if let Some(multiplicity) = multiplicity {
                match &interior {
                    Some((first_name, first_multiplicity))
                        if *first_multiplicity != multiplicity =>
                    {
                        return Err(LeibnizError::validation(format!(
                            "{label}: sensor {:?} declares interior multiplicity \
                             {multiplicity} but sensor {first_name:?} already fixed \
                             it at {first_multiplicity}; every gyro-cadenced sensor \
                             must share one interior truth sub-grid",
                            sensor.name(),
                        )));
                    }
                    None => interior = Some((sensor.name().to_string(), multiplicity)),
                    Some(_) => {}
                }
            }
            channels.push((sensor.name().to_string(), cadence));
        }
        Ok(Self {
            channels,
            interior_multiplicity: interior.map_or(1, |(_, multiplicity)| multiplicity),
        })
    }

    fn validate_estimator_initialization(
        &self,
        sensors: &SensorSuiteSpec,
        estimator: &EstimatorConfig,
        environment: &AocsEnvironmentSpec,
        label: &str,
    ) -> LeibnizResult<()> {
        let EstimatorConfig::Mekf(config) = estimator else {
            return Ok(());
        };
        if sensors.gyros.is_empty() {
            return Err(LeibnizError::validation(format!(
                "{label}: EstimatorConfig::Mekf requires at least one gyro in \
                 the sensor suite (the MEKF propagates by gyro measurements)",
            )));
        }
        if !matches!(config.initial_attitude, InitialAttitude::Triad) {
            return Ok(());
        }

        let due_every_tick = |name: &str| {
            self.channels.iter().any(|(candidate, cadence)| {
                candidate == name && *cadence == SensorCadence::EveryDTicks(1)
            })
        };
        let star_tracker_each_tick = sensors
            .star_trackers
            .iter()
            .any(|sensor| due_every_tick(sensor.name()));
        let sun_each_tick = environment.sun.is_some()
            && sensors
                .sun_sensors
                .iter()
                .any(|sensor| due_every_tick(sensor.name()));
        let magnetometer_each_tick = environment.magnetic_field.is_some()
            && sensors
                .magnetometers
                .iter()
                .any(|sensor| due_every_tick(sensor.name()));
        if star_tracker_each_tick || (sun_each_tick && magnetometer_each_tick) {
            return Ok(());
        }
        Err(LeibnizError::validation(format!(
            "{label}: InitialAttitude::Triad needs same-tick vector pairs at \
             tick 0 — declare either a star tracker with divisor 1 (sample \
             rate equal to the control rate) or BOTH a sun sensor and a \
             magnetometer with divisor 1 (plus environment.sun and \
             environment.magnetic_field) so TRIAD can initialize at t_start",
        )))
    }

    /// Cadence for the channel at the frozen sensor-suite build index.
    pub(crate) fn channel_cadence(
        &self,
        index: usize,
        sensor_name: &str,
    ) -> LeibnizResult<SensorCadence> {
        let Some((planned_name, cadence)) = self.channels.get(index) else {
            return Err(LeibnizError::validation(format!(
                "sensor cadence plan has no entry for runtime sensor {sensor_name:?} at index {index}",
            )));
        };
        if planned_name != sensor_name {
            return Err(LeibnizError::validation(format!(
                "sensor cadence plan expected sensor {planned_name:?} at index {index}, got {sensor_name:?}",
            )));
        }
        Ok(*cadence)
    }

    /// Ensure the runtime sensor build did not omit a planned channel.
    pub(crate) fn validate_runtime_channel_count(&self, actual: usize) -> LeibnizResult<()> {
        if self.channels.len() != actual {
            return Err(LeibnizError::validation(format!(
                "sensor cadence plan declares {} channels but the runtime built {actual}",
                self.channels.len(),
            )));
        }
        Ok(())
    }

    /// One when no gyro sub-grid is needed; otherwise the shared gyro rate
    /// multiple relative to the control rate.
    pub(crate) fn interior_multiplicity(&self) -> usize {
        self.interior_multiplicity as usize
    }
}

fn classify_gyro_cadence(
    name: &str,
    rate_hz: f64,
    control_dt_s: f64,
    control_rate_hz: f64,
    label: &str,
) -> LeibnizResult<(SensorCadence, u32)> {
    let ratio = rate_hz * control_dt_s;
    let multiplicity = ratio.round();
    if multiplicity < 1.0 || (ratio - multiplicity).abs() > CADENCE_INTEGRALITY_TOL {
        return Err(LeibnizError::validation(format!(
            "{label}: gyro '{name}' sample_rate_hz {rate_hz} Hz is not an \
             integer multiple of the control rate {control_rate_hz} Hz \
             (rate * control_dt_s = {ratio} must be an integer within \
             {CADENCE_INTEGRALITY_TOL:e}) — the truth segment's interior \
             sub-grid derives from the gyro rate",
        )));
    }
    if multiplicity > MAX_INTERIOR_MULTIPLICITY {
        return Err(LeibnizError::validation(format!(
            "{label}: gyro '{name}' sample_rate_hz {rate_hz} Hz gives \
             interior multiplicity {multiplicity}, above the supported \
             maximum {MAX_INTERIOR_MULTIPLICITY} sub-samples per control tick",
        )));
    }
    let multiplicity = multiplicity as u32;
    let cadence = if multiplicity == 1 {
        SensorCadence::EveryDTicks(1)
    } else {
        SensorCadence::EverySubSample
    };
    Ok((cadence, multiplicity))
}

fn classify_divisor_cadence(
    category: &str,
    name: &str,
    rate_hz: f64,
    control_dt_s: f64,
    control_rate_hz: f64,
    label: &str,
) -> LeibnizResult<SensorCadence> {
    let ratio = rate_hz * control_dt_s;
    let inverse = 1.0 / ratio;
    let divisor = inverse.round();
    if divisor < 1.0 || (inverse - divisor).abs() > CADENCE_INTEGRALITY_TOL {
        return Err(LeibnizError::validation(format!(
            "{label}: {category} '{name}' sample_rate_hz {rate_hz} Hz does \
             not divide the control rate {control_rate_hz} Hz (1 / (rate * \
             control_dt_s) = {inverse} must be an integer within \
             {CADENCE_INTEGRALITY_TOL:e}) — non-gyro sensors are due only at \
             control-tick boundaries",
        )));
    }
    if divisor > MAX_SENSOR_DIVISOR {
        return Err(LeibnizError::validation(format!(
            "{label}: {category} '{name}' sample_rate_hz {rate_hz} Hz gives \
             cadence divisor {divisor}, above the supported maximum \
             {MAX_SENSOR_DIVISOR}",
        )));
    }
    Ok(SensorCadence::EveryDTicks(divisor as u64))
}

#[cfg(test)]
fn classify_runtime_cadence(
    name: &str,
    rate_hz: f64,
    control_dt_s: f64,
    label: &str,
) -> LeibnizResult<(SensorCadence, Option<u32>)> {
    if !rate_hz.is_finite() || rate_hz <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label}: sensor {name:?} sample_rate_hz must be a finite positive number, got {rate_hz}",
        )));
    }
    let ratio = rate_hz * control_dt_s;
    if ratio >= 1.0 - CADENCE_INTEGRALITY_TOL {
        let multiplicity = ratio.round();
        if (ratio - multiplicity).abs() > CADENCE_INTEGRALITY_TOL {
            return Err(LeibnizError::validation(format!(
                "{label}: sensor {name:?} sample_rate_hz {rate_hz} Hz is not \
                 an integer multiple of the control rate (rate * \
                 control_dt_s = {ratio} must be an integer within \
                 {CADENCE_INTEGRALITY_TOL:e})",
            )));
        }
        if multiplicity > MAX_INTERIOR_MULTIPLICITY {
            return Err(LeibnizError::validation(format!(
                "{label}: sensor {name:?} interior multiplicity {multiplicity} \
                 exceeds the supported maximum {MAX_INTERIOR_MULTIPLICITY}",
            )));
        }
        if multiplicity <= 1.0 {
            Ok((SensorCadence::EveryDTicks(1), None))
        } else {
            Ok((SensorCadence::EverySubSample, Some(multiplicity as u32)))
        }
    } else {
        let cadence = classify_divisor_cadence(
            "sensor",
            name,
            rate_hz,
            control_dt_s,
            1.0 / control_dt_s,
            label,
        )?;
        Ok((cadence, None))
    }
}

/// Borrowed raw FSW-control inputs used to compile an owned validated spec.
pub(crate) struct FswControlInputs<'a> {
    pub(crate) control_dt_s: f64,
    pub(crate) tick_count: usize,
    pub(crate) estimator: &'a EstimatorConfig,
    pub(crate) sensors: &'a SensorSuiteSpec,
    pub(crate) environment: &'a AocsEnvironmentSpec,
    pub(crate) controller: &'a ControllerConfig,
    pub(crate) allocator: &'a WheelAllocatorConfig,
    pub(crate) slew: Option<&'a SlewConfig>,
    pub(crate) cmg_allocator: Option<&'a CmgSteeringConfig>,
    pub(crate) momentum_manager: Option<&'a MomentumManagerConfig>,
    pub(crate) seed: u64,
}

/// Validated flight-software control policy shared by ADCS and RPO compilers.
/// Mission guidance and authoritative truth remain outside this value.
#[derive(Debug, Clone)]
pub(crate) struct FswControlSpec {
    pub(crate) control_dt_s: f64,
    pub(crate) tick_count: usize,
    pub(crate) estimator: EstimatorConfig,
    pub(crate) sensors: SensorSuiteSpec,
    pub(crate) environment: AocsEnvironmentSpec,
    pub(crate) controller: ControllerConfig,
    pub(crate) allocator: WheelAllocatorConfig,
    pub(crate) slew: Option<SlewConfig>,
    pub(crate) cmg_allocator: Option<CmgSteeringConfig>,
    pub(crate) momentum_manager: Option<MomentumManagerConfig>,
    pub(crate) seed: u64,
    cadence: SensorCadencePlan,
}

impl FswControlSpec {
    /// Compile and validate the common FSW policy against the spacecraft's
    /// declared actuator geometry.
    pub(crate) fn compile(
        rigid_body: &RigidBodySpec,
        inputs: FswControlInputs<'_>,
        label: &str,
    ) -> LeibnizResult<Self> {
        require_positive_finite(inputs.control_dt_s, &format!("{label} control_dt_s"))?;
        if inputs.tick_count == 0 {
            return Err(LeibnizError::validation(format!(
                "{label}: tick_count must be at least 1",
            )));
        }
        if inputs.tick_count > MAX_ZOH_COMMAND_TICKS {
            return Err(LeibnizError::validation(format!(
                "{label}: tick_count {} exceeds the supported limit of \
                 {MAX_ZOH_COMMAND_TICKS} (every tick becomes one truth \
                 integration segment)",
                inputs.tick_count,
            )));
        }

        rigid_body.validate()?;
        let Some(actuators) = rigid_body.actuators.as_ref() else {
            return Err(LeibnizError::validation(format!(
                "{label}: rigid_body.actuators must declare an actuator suite \
                 (three-axis closed-loop control needs at least 3 reaction \
                 wheels, or at least 3 CMGs with cmg_allocator)",
            )));
        };
        if let Some(cmg_allocator) = inputs.cmg_allocator {
            cmg_allocator.validate()?;
            let gimbal_count = rigid_body.layout.gimbal_count();
            if gimbal_count < 3 {
                return Err(LeibnizError::validation(format!(
                    "{label}: cmg_allocator requires a layout with at least 3 \
                     gimbal states backed by a matching CMG suite (got \
                     gimbal_count {gimbal_count})",
                )));
            }
        } else if actuators.reaction_wheels.len() < 3 {
            return Err(LeibnizError::validation(format!(
                "{label}: rigid_body.actuators must declare at least 3 reaction \
                 wheels for three-axis closed-loop control (got {})",
                actuators.reaction_wheels.len(),
            )));
        }
        let mtq_count = actuators.magnetorquers.len();
        if mtq_count > 0 && mtq_count < 3 {
            return Err(LeibnizError::validation(format!(
                "{label}: rigid_body.actuators.magnetorquers declares \
                 {mtq_count} magnetorquer(s), but three-axis dipole allocation \
                 needs at least 3 devices — declare at least 3 or none",
            )));
        }
        if rigid_body.layout.coupled() && actuators.rcs.is_some() && !rigid_body.layout.has_mass() {
            return Err(LeibnizError::validation(format!(
                "{label}: an RCS suite under coupled truth requires has_mass == \
                 true on the rigid-body layout",
            )));
        }
        if rigid_body
            .torques
            .iter()
            .any(|torque| matches!(torque, TorqueModelConfig::Srp { .. }))
        {
            return Err(LeibnizError::validation(format!(
                "{label}: rigid_body.torques must not contain the Srp variant — \
                 SRP torque needs a resolved environment, and that plumbing is \
                 deferred to a later environment-resolution milestone",
            )));
        }

        inputs.estimator.validate()?;
        inputs.sensors.validate()?;
        inputs.environment.validate()?;
        inputs.controller.validate()?;
        inputs.allocator.validate()?;
        if let Some(slew) = inputs.slew {
            slew.validate()?;
        }
        if let Some(momentum_manager) = inputs.momentum_manager {
            momentum_manager.validate()?;
        }

        let cadence = SensorCadencePlan::compile(
            inputs.sensors,
            inputs.estimator,
            inputs.environment,
            inputs.control_dt_s,
            label,
        )?;
        if !inputs.sensors.magnetometers.is_empty() && inputs.environment.magnetic_field.is_none() {
            return Err(LeibnizError::validation(format!(
                "{label}: the sensor suite declares magnetometer(s) but \
                 environment.magnetic_field is None",
            )));
        }
        if !inputs.sensors.sun_sensors.is_empty() && inputs.environment.sun.is_none() {
            return Err(LeibnizError::validation(format!(
                "{label}: the sensor suite declares sun sensor(s) but \
                 environment.sun is None",
            )));
        }

        if let Some(momentum_manager) = inputs.momentum_manager {
            if actuators.reaction_wheels.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "{label}: momentum_manager requires a non-empty \
                     reaction-wheel suite",
                )));
            }
            let mtq_authority = momentum_manager.k_mtq_per_s > 0.0
                && !actuators.magnetorquers.is_empty()
                && inputs.environment.magnetic_field.is_some();
            let rcs_authority = momentum_manager.rcs.is_some() && actuators.rcs.is_some();
            if !(mtq_authority || rcs_authority) {
                return Err(LeibnizError::validation(format!(
                    "{label}: momentum_manager has no desaturation authority — \
                     declare either the MTQ path (k_mtq_per_s > 0, \
                     magnetorquers, and environment.magnetic_field) or the RCS \
                     path (an rcs stage config and an RCS suite)",
                )));
            }
            if momentum_manager.k_mtq_per_s > 0.0 && actuators.magnetorquers.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "{label}: momentum_manager.k_mtq_per_s is above 0 but the \
                     actuator suite declares no magnetorquers",
                )));
            }
            if momentum_manager.rcs.is_some() {
                let Some(system) = actuators.rcs.as_ref() else {
                    return Err(LeibnizError::validation(format!(
                        "{label}: momentum_manager.rcs is configured but \
                         rigid_body.actuators.rcs is None",
                    )));
                };
                if system.thrusters().len() < 3 {
                    return Err(LeibnizError::validation(format!(
                        "{label}: momentum_manager.rcs requires at least 3 RCS \
                         thrusters for three-axis torque allocation (got {})",
                        system.thrusters().len(),
                    )));
                }
            }
        }

        if matches!(inputs.controller, ControllerConfig::Bdot { .. }) {
            if inputs.environment.magnetic_field.is_none() {
                return Err(LeibnizError::validation(format!(
                    "{label}: ControllerConfig::Bdot requires \
                     environment.magnetic_field",
                )));
            }
            if actuators.magnetorquers.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "{label}: ControllerConfig::Bdot requires at least one \
                     magnetorquer in the actuator suite",
                )));
            }
        }
        if let ControllerConfig::Scripted { config } = inputs.controller
            && config.output == ScriptedOutputKind::Dipole
            && actuators.magnetorquers.is_empty()
        {
            return Err(LeibnizError::validation(format!(
                "{label}: a Scripted controller with output Dipole requires at \
                least one magnetorquer in the actuator suite",
            )));
        }
        if let ControllerConfig::Scripted { config } = inputs.controller
            && config.requires_magnetic_field()?
            && inputs.environment.magnetic_field.is_none()
        {
            return Err(LeibnizError::validation(format!(
                "{label}: the Scripted controller reads magnetic-field slots \
                 y[16]..y[18] and requires environment.magnetic_field",
            )));
        }

        let unload_per_tick = inputs.allocator.null_space_unload_per_s * inputs.control_dt_s;
        if unload_per_tick >= 2.0 {
            return Err(LeibnizError::validation(format!(
                "{label}: null_space_unload_per_s ({} 1/s) times control_dt_s \
                 ({} s) is {unload_per_tick}, but the discrete null-space \
                 momentum update bleeds momentum only for k*dt < 2",
                inputs.allocator.null_space_unload_per_s, inputs.control_dt_s,
            )));
        }
        if let ControllerConfig::Scripted { config } = inputs.controller {
            let leak_per_tick = config.integral_leak_per_s * inputs.control_dt_s;
            if leak_per_tick >= 2.0 {
                return Err(LeibnizError::validation(format!(
                    "{label}: the scripted controller's integral_leak_per_s \
                     ({} 1/s) times control_dt_s ({} s) is {leak_per_tick}, \
                     but the discrete integral update bleeds stored integral \
                     only for leak*dt < 2",
                    config.integral_leak_per_s, inputs.control_dt_s,
                )));
            }
        }

        Ok(Self {
            control_dt_s: inputs.control_dt_s,
            tick_count: inputs.tick_count,
            estimator: inputs.estimator.clone(),
            sensors: inputs.sensors.clone(),
            environment: inputs.environment.clone(),
            controller: inputs.controller.clone(),
            allocator: inputs.allocator.clone(),
            slew: inputs.slew.cloned(),
            cmg_allocator: inputs.cmg_allocator.cloned(),
            momentum_manager: inputs.momentum_manager.cloned(),
            seed: inputs.seed,
            cadence,
        })
    }

    /// Validate that this control grid remains resolvable at the selected run
    /// epoch.
    pub(crate) fn validate_time_grid(&self, t_start_s: f64, label: &str) -> LeibnizResult<()> {
        require_finite(t_start_s, &format!("{label} t_start_s"))?;
        let t_end_s = t_start_s + self.tick_count as f64 * self.control_dt_s;
        if !t_end_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "{label}: t_start_s + tick_count * control_dt_s overflows f64 \
                 (t_start_s {t_start_s}, control_dt_s {}, tick_count {})",
                self.control_dt_s, self.tick_count,
            )));
        }
        let grid_scale = t_start_s.abs().max(t_end_s.abs());
        let min_resolvable_dt_s = 4.0 * f64::EPSILON * grid_scale;
        if self.control_dt_s <= min_resolvable_dt_s {
            return Err(LeibnizError::validation(format!(
                "{label}: control_dt_s = {} s is at or below the f64 time-grid \
                 resolution for this epoch (grid times reach |t| = \
                 {grid_scale} s, requiring control_dt_s > \
                 {min_resolvable_dt_s:e} s)",
                self.control_dt_s,
            )));
        }
        Ok(())
    }

    /// Cadence authority consumed directly by the assembled pipeline and the
    /// truth sub-grid builder.
    pub(crate) fn cadence(&self) -> &SensorCadencePlan {
        &self.cadence
    }
}
