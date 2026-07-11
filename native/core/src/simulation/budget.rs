//! Aggregate work limits for the unified simulation kernel.

use crate::{
    dynamics::{
        integrators::IntegratorConfig,
        maneuvers::types::{
            MAX_FINITE_BURN_DENSE_ROWS_PER_SEGMENT, MIN_MANEUVER_EVENT_SEARCH_ROWS_PER_SEGMENT,
            ManeuverExecutionEstimate,
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
    simulation::SimulatedObjectId,
};

/// Return the maximum integration-step work represented by one lane's
/// scheduler shape.
///
/// Adaptive dispatches share the configured run-wide step pool. Fixed-step
/// dispatches execute their requested grid once per scheduler segment, so
/// their per-segment grid work must be multiplied by the bounded number of
/// integration repetitions.
pub fn integration_step_work(
    estimate: ManeuverExecutionEstimate,
    integrator: IntegratorConfig,
    additional_integration_repetitions: usize,
) -> LeibnizResult<usize> {
    if !integrator.method.is_fixed_step() {
        return Ok(integrator.max_steps);
    }

    let mut maximum_segment_rows = 2usize;
    if estimate.finite_burn_segment_count() > 0 {
        maximum_segment_rows = maximum_segment_rows.max(MAX_FINITE_BURN_DENSE_ROWS_PER_SEGMENT);
    }
    if estimate.event_search_segment_count() > 0 {
        maximum_segment_rows = maximum_segment_rows.max(MIN_MANEUVER_EVENT_SEARCH_ROWS_PER_SEGMENT);
    }
    let integration_repetition_count = estimate
        .integration_repetition_count()
        .checked_add(additional_integration_repetitions)
        .ok_or_else(|| {
            LeibnizError::validation(
                "simulation integration-repetition count arithmetic overflowed",
            )
        })?;
    integrator
        .maximum_steps_for_grid(maximum_segment_rows)
        .checked_mul(integration_repetition_count)
        .ok_or_else(|| {
            LeibnizError::validation("simulation fixed-step integration-work arithmetic overflowed")
        })
}

/// Maximum independently modeled spacecraft lanes in one simulation.
pub const MAX_SIMULATION_LANES: usize = 1_000;
/// Maximum executable components, including one synthesized dynamics
/// component per lane, in one simulation.
pub const MAX_SIMULATION_COMPONENTS: usize = 10_000;
/// Maximum UTF-8 byte length of a simulation object or component id.
///
/// These ids are copied into provenance records on every retained control
/// sample, so an unbounded id is an output-memory amplifier.
pub const MAX_SIMULATION_ID_BYTES: usize = 128;
/// Maximum aggregate lane/component/tick work units in one simulation.
pub const MAX_SIMULATION_WORK: usize = 1_000_000_000;
/// Maximum numeric trajectory-output scalars accepted by the coarse legacy
/// execution-shape preflight.
pub const MAX_SIMULATION_NUMERIC_OUTPUT_SCALARS: usize = 100_000_000;
/// Bytes represented by one canonical simulation allocation-work unit.
pub const SIMULATION_ALLOCATION_UNIT_BYTES: usize = 8;
/// Conservative textual/container expansion over retained eight-byte units.
pub const SIMULATION_TRANSPORT_EXPANSION_FACTOR: usize = 4;
/// Maximum simultaneous source/projection/serialized copies sanctioned by the
/// canonical transport budget.
pub const SIMULATION_TRANSPORT_COPY_COUNT: usize = 3;
/// Default raw retained-output ceiling for one complete simulation run.
///
/// 1 GiB is calibrated against the production two-hour, 1 Hz sensor-bearing
/// ADCS profile and a six-hour, 1 Hz two-lane RPO profile. The conservative
/// RPO shape retains 97,852,264 units (746.55 MiB), leaving 277.45 MiB (37.2%
/// of the profile) as headroom. Transport expansion is accounted separately
/// so this raw ceiling is not silently divided by adapter copies.
pub const MAX_SIMULATION_RETAINED_OUTPUT_BYTES: usize = 1024 * 1024 * 1024;
/// Default estimated peak bytes for expanded transport materialization.
pub const MAX_SIMULATION_TRANSPORT_COPY_BYTES: usize = MAX_SIMULATION_RETAINED_OUTPUT_BYTES
    * SIMULATION_TRANSPORT_EXPANSION_FACTOR
    * SIMULATION_TRANSPORT_COPY_COUNT;
/// Maximum heterogeneous eight-byte allocation units retained or materialized
/// at peak by one simulation.
///
/// This is derived directly from the raw retained-output ceiling. Expanded
/// transport copies are accounted independently by
/// [`MAX_SIMULATION_TRANSPORT_COPY_BYTES`].
pub const MAX_SIMULATION_ALLOCATION_UNITS: usize =
    MAX_SIMULATION_RETAINED_OUTPUT_BYTES / SIMULATION_ALLOCATION_UNIT_BYTES;

/// Per-run limits applied by every simulation preflight boundary.
///
/// Overrides are carried with the simulation request so adapter-side early
/// validation and final core validation cannot disagree about admitted work.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimulationBudget {
    max_aggregate_work: usize,
    max_retained_output_bytes: usize,
    max_maneuver_work: usize,
}

impl SimulationBudget {
    /// Construct explicit finite per-run ceilings.
    pub fn new(
        max_aggregate_work: usize,
        max_retained_output_bytes: usize,
        max_maneuver_work: usize,
    ) -> LeibnizResult<Self> {
        validate_nonzero("simulation aggregate-work ceiling", max_aggregate_work)?;
        validate_nonzero(
            "simulation retained-output byte ceiling",
            max_retained_output_bytes,
        )?;
        validate_nonzero("simulation maneuver-work ceiling", max_maneuver_work)?;
        Ok(Self {
            max_aggregate_work,
            max_retained_output_bytes,
            max_maneuver_work,
        })
    }

    /// Return the aggregate lane/component/tick work ceiling.
    pub const fn max_aggregate_work(self) -> usize {
        self.max_aggregate_work
    }

    /// Return the raw retained-output byte ceiling.
    pub const fn max_retained_output_bytes(self) -> usize {
        self.max_retained_output_bytes
    }

    /// Return the aggregate maneuver execution-work ceiling.
    pub const fn max_maneuver_work(self) -> usize {
        self.max_maneuver_work
    }

    /// Validate aggregate maneuver execution work for the complete run.
    pub fn validate_maneuver_work(self, work: usize) -> LeibnizResult<()> {
        if work > self.max_maneuver_work {
            return Err(LeibnizError::validation(format!(
                "simulation aggregate maneuver execution work {work} exceeds configured ceiling {}",
                self.max_maneuver_work
            )));
        }
        Ok(())
    }

    /// Return the raw retained-output ceiling in canonical eight-byte units.
    pub const fn max_retained_output_units(self) -> usize {
        self.max_retained_output_bytes / SIMULATION_ALLOCATION_UNIT_BYTES
    }
}

impl Default for SimulationBudget {
    fn default() -> Self {
        Self {
            max_aggregate_work: MAX_SIMULATION_WORK,
            max_retained_output_bytes: MAX_SIMULATION_RETAINED_OUTPUT_BYTES,
            max_maneuver_work: crate::dynamics::maneuvers::types::MAX_MANEUVER_EXECUTION_WORK,
        }
    }
}

// Derivative-bearing trajectory enrichment materializes one state row and
// one derivative row for every interior sub-cadence sample. Rigid-body lanes
// use only the state row, so two is the conservative aggregate-work factor.
const SUB_CADENCE_SCALAR_BUFFERS: usize = 2;

// Scalar-equivalent retained-output accounting. These constants mirror the
// frozen structure-of-arrays contracts in adcs/simulation/telemetry.rs,
// adcs/simulation/nav_telemetry.rs, and
// dynamics/rpo/simulation/telemetry.rs.
const AOCS_TELEMETRY_FIXED_SCALARS_PER_SAMPLE: usize = 21;
const AOCS_TELEMETRY_WHEEL_SCALARS_PER_SAMPLE: usize = 2;
const NAV_TELEMETRY_SCALARS_PER_TICK: usize = 21;
const RPO_TELEMETRY_FIXED_SCALARS_PER_SAMPLE: usize = 22;
const RPO_DOCKING_SCALARS_PER_SAMPLE: usize = 5;
const RPO_PASSIVE_ABORT_SCALARS_PER_SAMPLE: usize = 1;
const ACTUATOR_COMMAND_FIXED_SCALARS_PER_TICK: usize = 3;
const TRANSLATIONAL_COMMAND_SCALARS_PER_TICK: usize = 9;

// Heap/container accounting in eight-byte allocation units. These deliberately
// over-approximate Rust layout and JSON/Python projection metadata so the
// budget remains conservative across adapters and targets.
const VEC_HEADER_UNITS: usize = 3;
const STRING_HEADER_UNITS: usize = 3;
const LANE_FIXED_CONTAINER_UNITS: usize = 192;
const COMPONENT_FIXED_CONTAINER_UNITS: usize = 256;
const STATE_RECORD_METADATA_FIXED_UNITS: usize = 40;
const DIAGNOSTIC_PROVENANCE_FIXED_UNITS: usize = 16;
const ESTIMATOR_UPDATE_FIXED_UNITS: usize = 20;
const ESTIMATOR_MAX_MEASUREMENT_DIMENSION: usize = 6;
const SENSOR_DROPOUT_FIXED_UNITS: usize = 4;
const MODE_TRANSITION_FIXED_UNITS: usize = 12;
const GUIDANCE_ENTRY_FIXED_UNITS: usize = 16;
const DESAT_EVENT_FIXED_UNITS: usize = 3;
const RPO_PHASE_FIXED_UNITS: usize = 32;
const RPO_EXIT_RULE_FIXED_UNITS: usize = 12;
const RPO_SAFETY_CONDITION_FIXED_UNITS: usize = 16;
const RPO_DOCKING_CONFIG_FIXED_UNITS: usize = 24;
const RPO_PASSIVE_ABORT_CONFIG_FIXED_UNITS: usize = 16;
const RPO_BURN_FIXED_UNITS: usize = 14;
const RPO_TRANSITION_FIXED_UNITS: usize = 8;
const RPO_SAFETY_EVENT_FIXED_UNITS: usize = 8;
const LOCATED_EVENT_FIXED_UNITS: usize = 12;
const EVENT_OUTCOME_FIXED_UNITS: usize = 8;
// Includes the propulsion-specific finite-burn delta-v scalar retained per command.
const MANEUVER_REPORT_FIXED_UNITS: usize = 17;
// Two inline IntegrationSegment layouts per retained segment cover Vec growth
// capacity as well as the segment's owned buffer headers and event metadata.
const INTEGRATION_SEGMENT_FIXED_UNITS: usize = 64;
const TRAJECTORY_BUFFER_HEADER_UNITS: usize = 3 * VEC_HEADER_UNITS;
const MAX_DIAGNOSTIC_TERM_ID_BYTES: usize = 256;

/// Allocation-driving diagnostics declaration for one simulation lane.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SimulationDiagnosticsOutputWork {
    pub acceleration_enabled: bool,
    pub torque_enabled: bool,
    pub max_points: usize,
    pub acceleration_term_count: usize,
    pub torque_term_count: usize,
}

impl SimulationDiagnosticsOutputWork {
    pub const fn new(
        acceleration_enabled: bool,
        torque_enabled: bool,
        max_points: usize,
        acceleration_term_count: usize,
        torque_term_count: usize,
    ) -> Self {
        Self {
            acceleration_enabled,
            torque_enabled,
            max_points,
            acceleration_term_count,
            torque_term_count,
        }
    }
}

/// Output multipliers shared by every tick-driven simulation component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimulationComponentOutputResources {
    pub tick_count: usize,
    pub component_id_bytes: usize,
    pub sensor_count: usize,
    pub gyro_count: usize,
    pub gyro_interior_multiplicity: usize,
}

/// Allocation-driving resources retained by one ADCS component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdcsOutputResources {
    pub component: SimulationComponentOutputResources,
    pub guidance_entry_count: usize,
    pub guidance_profile_point_count: usize,
}

/// Allocation-driving resources retained by one RPO component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RpoOutputResources {
    pub component: SimulationComponentOutputResources,
    pub phase_count: usize,
    pub exit_rule_count: usize,
    pub profile_point_count: usize,
    pub safety_condition_count: usize,
    pub docking: bool,
    pub passive_abort: bool,
}

/// Declarative output family for one simulation component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimulationComponentOutputWork {
    /// ADCS telemetry, variable navigation records, and command history.
    Adcs(AdcsOutputResources),
    /// ADCS/RPO telemetry, variable records, and both command histories.
    Rpo(RpoOutputResources),
}

impl SimulationComponentOutputWork {
    pub const fn adcs(resources: AdcsOutputResources) -> Self {
        Self::Adcs(resources)
    }

    pub const fn rpo(resources: RpoOutputResources) -> Self {
        Self::Rpo(resources)
    }

    pub const fn tick_count(self) -> usize {
        match self {
            Self::Adcs(resources) => resources.component.tick_count,
            Self::Rpo(resources) => resources.component.tick_count,
        }
    }
}

/// Complete allocation-driving declaration for one simulation lane.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SimulationLaneOutputResources {
    pub prepared_state_dimension: usize,
    pub execution_tick_count: usize,
    pub output_sample_count: usize,
    pub wheel_count: usize,
    pub actuator_scalar_count: usize,
    pub object_id_bytes: usize,
    pub event_enabled: bool,
    pub maneuver: ManeuverExecutionEstimate,
    pub diagnostics: SimulationDiagnosticsOutputWork,
    pub components: Vec<SimulationComponentOutputWork>,
}

/// Canonical retained and peak-allocation work shape for one lane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimulationLaneOutputWork {
    trajectory_allocation_work: usize,
    retained_state_scalar_work: usize,
    telemetry_scalar_work: usize,
    command_history_scalar_work: usize,
    variable_record_work: usize,
    diagnostics_work: usize,
    state_record_metadata_work: usize,
    fixed_metadata_work: usize,
}

impl SimulationLaneOutputWork {
    pub fn from_resources(resources: SimulationLaneOutputResources) -> LeibnizResult<Self> {
        let SimulationLaneOutputResources {
            prepared_state_dimension,
            execution_tick_count,
            output_sample_count,
            wheel_count,
            actuator_scalar_count,
            object_id_bytes,
            event_enabled,
            maneuver,
            diagnostics,
            components,
        } = resources;
        validate_nonzero_bounded(
            "simulation prepared state dimension",
            prepared_state_dimension,
            MAX_SIMULATION_ALLOCATION_UNITS,
        )?;
        if execution_tick_count == 0 {
            return Err(LeibnizError::validation(
                "simulation execution tick count must be greater than zero",
            ));
        }
        if output_sample_count == 0 {
            return Err(LeibnizError::validation(
                "simulation output sample count must be greater than zero",
            ));
        }
        if maneuver.execution_tick_count() != execution_tick_count {
            return Err(LeibnizError::validation(format!(
                "simulation maneuver execution estimate has {} ticks, expected {execution_tick_count}",
                maneuver.execution_tick_count()
            )));
        }
        if object_id_bytes > MAX_SIMULATION_ID_BYTES {
            return Err(LeibnizError::validation(format!(
                "simulation object id is {object_id_bytes} bytes, exceeding the supported limit of {MAX_SIMULATION_ID_BYTES}"
            )));
        }

        let retained_state_rows = execution_tick_count.checked_add(1).ok_or_else(|| {
            LeibnizError::validation("simulation retained state-row count arithmetic overflow")
        })?;
        let derivative_bearing_width = checked_product(
            "trajectory state and derivative width",
            prepared_state_dimension,
            2,
        )?
        .checked_add(1)
        .ok_or_else(|| {
            LeibnizError::validation("simulation trajectory row width arithmetic overflow")
        })?;
        // Every Abort condition is latched after its first located hit, and a
        // Terminate hit ends the lane. A declared safety condition can
        // therefore add at most one retained split segment over the complete
        // run. The public resource descriptor does not expose policies, so
        // conservatively count every declared condition as armable.
        let armed_safety_split_segment_count =
            components
                .iter()
                .try_fold(0usize, |total, component| -> LeibnizResult<usize> {
                    let SimulationComponentOutputWork::Rpo(resources) = component else {
                        return Ok(total);
                    };
                    checked_sum(
                        "armed safety split-segment count",
                        total,
                        resources.safety_condition_count,
                    )
                })?;
        let trajectory_allocation_work = trajectory_peak_allocation_work(
            output_sample_count,
            derivative_bearing_width,
            maneuver,
            armed_safety_split_segment_count,
        )?;
        let retained_state_scalar_work = checked_product(
            "retained control-grid state scalar work",
            retained_state_rows,
            prepared_state_dimension,
        )?;
        let aocs_scalars_per_sample = checked_product(
            "AOCS wheel telemetry scalar width",
            wheel_count,
            AOCS_TELEMETRY_WHEEL_SCALARS_PER_SAMPLE,
        )?
        .checked_add(AOCS_TELEMETRY_FIXED_SCALARS_PER_SAMPLE)
        .ok_or_else(|| {
            LeibnizError::validation("simulation AOCS telemetry width arithmetic overflow")
        })?;
        let actuator_command_scalars_per_tick = actuator_scalar_count
            .checked_add(ACTUATOR_COMMAND_FIXED_SCALARS_PER_TICK)
            .ok_or_else(|| {
                LeibnizError::validation(
                    "simulation actuator-command history width arithmetic overflow",
                )
            })?;

        let diagnostics_work = diagnostics_output_work(diagnostics)?;
        let mut telemetry_scalar_work = 0usize;
        let mut command_history_scalar_work = 0usize;
        let mut variable_record_work = checked_product(
            "maneuver report retained work",
            maneuver.command_count(),
            MANEUVER_REPORT_FIXED_UNITS,
        )?;
        if event_enabled {
            variable_record_work = checked_sum(
                "event outcome retained work",
                variable_record_work,
                EVENT_OUTCOME_FIXED_UNITS
                    .checked_add(prepared_state_dimension)
                    .ok_or_else(|| {
                        LeibnizError::validation(
                            "simulation event outcome retained work arithmetic overflow",
                        )
                    })?,
            )?;
        }

        // Base trajectory/object-state records plus final trajectory and cache
        // summaries. The dense sample/interval projections retain metadata even
        // when their payload retention is latest-only.
        let mut state_record_count = retained_state_rows
            .checked_add(retained_state_rows)
            .and_then(|value| value.checked_add(execution_tick_count))
            .and_then(|value| value.checked_add(3))
            .and_then(|value| value.checked_add(usize::from(event_enabled)))
            .and_then(|value| value.checked_add(usize::from(maneuver.command_count() > 0)))
            .and_then(|value| value.checked_add(usize::from(diagnostics.acceleration_enabled)))
            .and_then(|value| value.checked_add(usize::from(diagnostics.torque_enabled)))
            .ok_or_else(|| {
                LeibnizError::validation("simulation state-record count arithmetic overflow")
            })?;

        let mut component_count = 0usize;
        let mut component_identifier_work = 0usize;
        for component in components {
            component_count = component_count.checked_add(1).ok_or_else(|| {
                LeibnizError::validation("simulation component output-count arithmetic overflow")
            })?;
            let tick_count = component.tick_count();
            if tick_count == 0 {
                return Err(LeibnizError::validation(
                    "simulation component output tick count must be greater than zero",
                ));
            }
            let terminal_sample_count = tick_count.checked_add(1).ok_or_else(|| {
                LeibnizError::validation(
                    "simulation component terminal sample count arithmetic overflow",
                )
            })?;
            let (component_resources, profile_point_count) = match component {
                SimulationComponentOutputWork::Adcs(resources) => {
                    (resources.component, resources.guidance_profile_point_count)
                }
                SimulationComponentOutputWork::Rpo(resources) => {
                    (resources.component, resources.profile_point_count)
                }
            };
            let SimulationComponentOutputResources {
                component_id_bytes,
                sensor_count,
                gyro_count,
                gyro_interior_multiplicity,
                ..
            } = component_resources;
            if component_id_bytes > MAX_SIMULATION_ID_BYTES {
                return Err(LeibnizError::validation(format!(
                    "simulation component id is {component_id_bytes} bytes, exceeding the supported limit of {MAX_SIMULATION_ID_BYTES}"
                )));
            }
            if gyro_count > sensor_count || gyro_interior_multiplicity == 0 {
                return Err(LeibnizError::validation(
                    "simulation component sensor descriptor is inconsistent",
                ));
            }
            component_identifier_work = checked_sum(
                "component identifier retained work",
                component_identifier_work,
                bounded_string_units(component_id_bytes)?,
            )?;

            let aocs_work = checked_product(
                "AOCS telemetry scalar work",
                terminal_sample_count,
                aocs_scalars_per_sample,
            )?;
            let nav_work = checked_product(
                "navigation telemetry scalar work",
                tick_count,
                NAV_TELEMETRY_SCALARS_PER_TICK,
            )?;
            telemetry_scalar_work = checked_sum(
                "component telemetry scalar work",
                telemetry_scalar_work,
                checked_sum("AOCS/navigation telemetry scalar work", aocs_work, nav_work)?,
            )?;

            // Command channels include the terminal cessation sample.
            let actuator_payload_width = actuator_command_scalars_per_tick
                .checked_add(bounded_string_units(component_id_bytes)?)
                .and_then(|value| value.checked_add(4 * VEC_HEADER_UNITS))
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "simulation actuator-command payload width arithmetic overflow",
                    )
                })?;
            let actuator_work = checked_product(
                "actuator-command history scalar work",
                terminal_sample_count,
                actuator_payload_width,
            )?;
            command_history_scalar_work = checked_sum(
                "component command-history scalar work",
                command_history_scalar_work,
                actuator_work,
            )?;
            state_record_count = checked_sum(
                "simulation state-record count",
                state_record_count,
                terminal_sample_count.checked_add(1).ok_or_else(|| {
                    LeibnizError::validation(
                        "simulation component state-record count arithmetic overflow",
                    )
                })?,
            )?;

            let non_gyro_count = sensor_count - gyro_count;
            let gyro_samples_per_tick = checked_product(
                "gyro sample multiplicity",
                gyro_count,
                gyro_interior_multiplicity,
            )?;
            let sensor_samples_per_tick = checked_sum(
                "sensor samples per tick",
                non_gyro_count,
                gyro_samples_per_tick,
            )?;
            let scheduled_sensor_samples = checked_product(
                "scheduled sensor sample work",
                tick_count,
                sensor_samples_per_tick,
            )?;
            let estimator_record_units = ESTIMATOR_UPDATE_FIXED_UNITS
                .checked_add(bounded_string_units(
                    crate::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES,
                )?)
                .and_then(|value| {
                    value.checked_add(2 * (VEC_HEADER_UNITS + ESTIMATOR_MAX_MEASUREMENT_DIMENSION))
                })
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "simulation estimator-record width arithmetic overflow",
                    )
                })?;
            let dropout_record_units = SENSOR_DROPOUT_FIXED_UNITS
                .checked_add(bounded_string_units(
                    crate::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES,
                )?)
                .ok_or_else(|| {
                    LeibnizError::validation("simulation dropout-record width arithmetic overflow")
                })?;
            // A scheduled sample can produce either a measurement/update or a
            // dropout. Counting both is deliberately allocation-conservative.
            let navigation_record_units = checked_product(
                "navigation variable-record work",
                scheduled_sensor_samples,
                checked_sum(
                    "navigation variable-record width",
                    estimator_record_units,
                    dropout_record_units,
                )?,
            )?;
            variable_record_work = checked_sum(
                "component variable-record work",
                variable_record_work,
                navigation_record_units,
            )?;
            variable_record_work = checked_sum(
                "component variable-record work",
                variable_record_work,
                checked_product("component profile retained work", profile_point_count, 5)?,
            )?;
            if let SimulationComponentOutputWork::Adcs(resources) = component {
                variable_record_work = checked_sum(
                    "component variable-record work",
                    variable_record_work,
                    checked_product(
                        "guidance-entry retained work",
                        resources.guidance_entry_count,
                        GUIDANCE_ENTRY_FIXED_UNITS,
                    )?,
                )?;
            }

            let mode_transition_count = tick_count;
            let mode_transition_width = MODE_TRANSITION_FIXED_UNITS
                .checked_add(
                    2 * bounded_string_units(
                        crate::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES,
                    )?,
                )
                .ok_or_else(|| {
                    LeibnizError::validation("simulation mode-transition width arithmetic overflow")
                })?;
            variable_record_work = checked_sum(
                "component variable-record work",
                variable_record_work,
                checked_product(
                    "mode-transition retained work",
                    mode_transition_count,
                    mode_transition_width,
                )?,
            )?;
            variable_record_work = checked_sum(
                "component variable-record work",
                variable_record_work,
                checked_product(
                    "desaturation-event retained work",
                    tick_count,
                    DESAT_EVENT_FIXED_UNITS,
                )?,
            )?;

            if let SimulationComponentOutputWork::Rpo(resources) = component {
                let RpoOutputResources {
                    phase_count,
                    exit_rule_count,
                    safety_condition_count,
                    docking,
                    passive_abort,
                    ..
                } = resources;
                let rpo_scalars_per_sample = RPO_TELEMETRY_FIXED_SCALARS_PER_SAMPLE
                    .checked_add(usize::from(docking) * RPO_DOCKING_SCALARS_PER_SAMPLE)
                    .and_then(|value| {
                        value.checked_add(
                            usize::from(passive_abort) * RPO_PASSIVE_ABORT_SCALARS_PER_SAMPLE,
                        )
                    })
                    .and_then(|value| value.checked_add(safety_condition_count))
                    .ok_or_else(|| {
                        LeibnizError::validation(
                            "simulation RPO telemetry width arithmetic overflow",
                        )
                    })?;
                telemetry_scalar_work = checked_sum(
                    "component telemetry scalar work",
                    telemetry_scalar_work,
                    checked_product(
                        "RPO telemetry scalar work",
                        terminal_sample_count,
                        rpo_scalars_per_sample,
                    )?,
                )?;
                command_history_scalar_work = checked_sum(
                    "component command-history scalar work",
                    command_history_scalar_work,
                    checked_product(
                        "translational-command history scalar work",
                        terminal_sample_count,
                        TRANSLATIONAL_COMMAND_SCALARS_PER_TICK
                            .checked_add(bounded_string_units(component_id_bytes)?)
                            .ok_or_else(|| {
                                LeibnizError::validation(
                                    "simulation translational-command payload width arithmetic overflow",
                                )
                            })?,
                    )?,
                )?;
                state_record_count = checked_sum(
                    "simulation state-record count",
                    state_record_count,
                    terminal_sample_count,
                )?;

                let phase_name_units =
                    bounded_string_units(crate::dynamics::rpo::MAX_RPO_PHASE_NAME_BYTES)?;
                let condition_id_units = bounded_string_units(64)?;
                let rpo_records = checked_product(
                    "RPO burn retained work",
                    tick_count,
                    RPO_BURN_FIXED_UNITS
                        .checked_add(phase_name_units)
                        .ok_or_else(|| {
                            LeibnizError::validation(
                                "simulation RPO burn width arithmetic overflow",
                            )
                        })?,
                )?
                .checked_add(checked_product(
                    "RPO phase-transition retained work",
                    tick_count,
                    RPO_TRANSITION_FIXED_UNITS
                        .checked_add(2 * phase_name_units)
                        .and_then(|value| value.checked_add(condition_id_units))
                        .ok_or_else(|| {
                            LeibnizError::validation(
                                "simulation RPO transition width arithmetic overflow",
                            )
                        })?,
                )?)
                .ok_or_else(|| {
                    LeibnizError::validation("simulation RPO record-work arithmetic overflow")
                })?;
                variable_record_work = checked_sum(
                    "component variable-record work",
                    variable_record_work,
                    rpo_records,
                )?;
                variable_record_work = checked_sum(
                    "component variable-record work",
                    variable_record_work,
                    checked_product(
                        "RPO phase-name retained work",
                        phase_count,
                        phase_name_units
                            .checked_add(RPO_PHASE_FIXED_UNITS)
                            .ok_or_else(|| {
                                LeibnizError::validation(
                                    "simulation RPO phase width arithmetic overflow",
                                )
                            })?,
                    )?,
                )?;
                variable_record_work = checked_sum(
                    "component variable-record work",
                    variable_record_work,
                    checked_product(
                        "RPO exit-rule retained work",
                        exit_rule_count,
                        RPO_EXIT_RULE_FIXED_UNITS,
                    )?,
                )?;
                variable_record_work = checked_sum(
                    "component variable-record work",
                    variable_record_work,
                    checked_product(
                        "RPO safety-id retained work",
                        safety_condition_count,
                        condition_id_units
                            .checked_add(RPO_SAFETY_CONDITION_FIXED_UNITS)
                            .ok_or_else(|| {
                                LeibnizError::validation(
                                    "simulation RPO safety-condition width arithmetic overflow",
                                )
                            })?,
                    )?,
                )?;
                variable_record_work = checked_sum(
                    "component variable-record work",
                    variable_record_work,
                    usize::from(docking) * RPO_DOCKING_CONFIG_FIXED_UNITS
                        + usize::from(passive_abort) * RPO_PASSIVE_ABORT_CONFIG_FIXED_UNITS,
                )?;

                let possible_safety_events_per_tick = safety_condition_count
                    .checked_add(usize::from(passive_abort))
                    .ok_or_else(|| {
                        LeibnizError::validation(
                            "simulation RPO safety-event width arithmetic overflow",
                        )
                    })?;
                let possible_safety_events = checked_product(
                    "RPO safety-event count",
                    tick_count,
                    possible_safety_events_per_tick,
                )?;
                variable_record_work = checked_sum(
                    "component variable-record work",
                    variable_record_work,
                    checked_product(
                        "RPO safety-event retained work",
                        possible_safety_events,
                        RPO_SAFETY_EVENT_FIXED_UNITS
                            .checked_add(condition_id_units)
                            .ok_or_else(|| {
                                LeibnizError::validation(
                                    "simulation RPO safety-event width arithmetic overflow",
                                )
                            })?,
                    )?,
                )?;

                let event_arming_indices = checked_product(
                    "RPO event-arming index work",
                    tick_count,
                    safety_condition_count,
                )?;
                let event_arming_payload_metadata = checked_product(
                    "RPO event-arming payload metadata work",
                    tick_count,
                    bounded_string_units(component_id_bytes)?
                        .checked_add(VEC_HEADER_UNITS)
                        .ok_or_else(|| {
                            LeibnizError::validation(
                                "simulation event-arming payload width arithmetic overflow",
                            )
                        })?,
                )?;
                let located_event_work = checked_product(
                    "RPO located-event retained work",
                    possible_safety_events,
                    LOCATED_EVENT_FIXED_UNITS
                        .checked_add(prepared_state_dimension)
                        .ok_or_else(|| {
                            LeibnizError::validation(
                                "simulation located-event width arithmetic overflow",
                            )
                        })?,
                )?;
                variable_record_work = checked_sum(
                    "component variable-record work",
                    variable_record_work,
                    checked_sum(
                        "RPO event retained work",
                        checked_sum(
                            "RPO event-arming retained work",
                            event_arming_indices,
                            event_arming_payload_metadata,
                        )?,
                        located_event_work,
                    )?,
                )?;
                state_record_count = checked_sum(
                    "simulation state-record count",
                    state_record_count,
                    tick_count
                        .checked_add(possible_safety_events)
                        .ok_or_else(|| {
                            LeibnizError::validation(
                                "simulation RPO state-record count arithmetic overflow",
                            )
                        })?,
                )?;
            }
        }

        let state_record_metadata_work = checked_product(
            "state-record metadata allocation work",
            state_record_count,
            STATE_RECORD_METADATA_FIXED_UNITS
                .checked_add(2 * bounded_string_units(MAX_SIMULATION_ID_BYTES)?)
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "simulation state-record metadata width arithmetic overflow",
                    )
                })?,
        )?;
        let component_container_work = checked_product(
            "component fixed-container work",
            component_count,
            COMPONENT_FIXED_CONTAINER_UNITS,
        )?;
        let fixed_metadata_work = LANE_FIXED_CONTAINER_UNITS
            .checked_add(bounded_string_units(object_id_bytes)?)
            .and_then(|value| value.checked_add(component_container_work))
            .and_then(|value| value.checked_add(component_identifier_work))
            .ok_or_else(|| {
                LeibnizError::validation("simulation fixed metadata work arithmetic overflow")
            })?;

        Ok(Self {
            trajectory_allocation_work,
            retained_state_scalar_work,
            telemetry_scalar_work,
            command_history_scalar_work,
            variable_record_work,
            diagnostics_work,
            state_record_metadata_work,
            fixed_metadata_work,
        })
    }

    /// Complete eight-byte allocation work retained or materialized at peak.
    pub fn total_scalar_work(self) -> LeibnizResult<usize> {
        [
            self.trajectory_allocation_work,
            self.retained_state_scalar_work,
            self.telemetry_scalar_work,
            self.command_history_scalar_work,
            self.variable_record_work,
            self.diagnostics_work,
            self.state_record_metadata_work,
            self.fixed_metadata_work,
        ]
        .into_iter()
        .try_fold(0usize, |total, work| {
            checked_sum("lane retained-output allocation work", total, work)
        })
    }

    pub const fn trajectory_allocation_work(self) -> usize {
        self.trajectory_allocation_work
    }

    pub const fn retained_state_scalar_work(self) -> usize {
        self.retained_state_scalar_work
    }

    pub const fn telemetry_scalar_work(self) -> usize {
        self.telemetry_scalar_work
    }

    pub const fn command_history_scalar_work(self) -> usize {
        self.command_history_scalar_work
    }

    pub const fn variable_record_work(self) -> usize {
        self.variable_record_work
    }

    pub const fn diagnostics_work(self) -> usize {
        self.diagnostics_work
    }

    pub const fn state_record_metadata_work(self) -> usize {
        self.state_record_metadata_work
    }
}

fn trajectory_peak_allocation_work(
    output_sample_count: usize,
    derivative_bearing_width: usize,
    maneuver: ManeuverExecutionEstimate,
    armed_safety_split_segment_count: usize,
) -> LeibnizResult<usize> {
    let segment_count = maneuver
        .retained_segment_count()
        .checked_add(armed_safety_split_segment_count)
        .ok_or_else(|| {
            LeibnizError::validation(
                "simulation trajectory armed split-segment count arithmetic overflow",
            )
        })?;
    if segment_count == 0 {
        return Err(LeibnizError::validation(
            "simulation trajectory requires at least one retained integration segment",
        ));
    }

    // Each segmented coast retains its two endpoints plus requested epochs in
    // its span. When the proportional dense-output floor adds a different
    // grid, its union contributes at most one further requested-grid budget
    // across the monotonic run. This bounds all coast/transition source rows
    // without multiplying the whole requested grid by every scheduler tick.
    // Abort/Terminate safety hits can split a coast once per declared
    // condition over the complete run: Abort hits latch, and Terminate ends
    // the lane. Their checked condition-count bound is included in
    // `segment_count`. Transient accepted-step event history is compacted
    // before segment retention and remains governed by IntegrationWorkBudget.
    let base_source_rows = checked_product(
        "trajectory requested-grid source rows",
        output_sample_count,
        2,
    )?
    .checked_add(checked_product(
        "trajectory segmented endpoint rows",
        segment_count,
        2,
    )?)
    .ok_or_else(|| {
        LeibnizError::validation("simulation trajectory source-row count arithmetic overflow")
    })?;
    // A finite-burn chunk uses a dedicated dense grid capped at 64 rows. Its
    // two endpoints are already covered by the generic segment bound above.
    let finite_burn_extra_rows = checked_product(
        "finite-burn dense source rows",
        maneuver.finite_burn_segment_count(),
        MAX_FINITE_BURN_DENSE_ROWS_PER_SEGMENT - 2,
    )?;
    let event_search_extra_rows = checked_product(
        "event-search dense source rows",
        maneuver.event_search_segment_count(),
        MIN_MANEUVER_EVENT_SEARCH_ROWS_PER_SEGMENT - 2,
    )?;
    let source_rows = checked_sum(
        "trajectory source-row count",
        base_source_rows,
        checked_sum(
            "trajectory finite-burn and event-search dense rows",
            finite_burn_extra_rows,
            event_search_extra_rows,
        )?,
    )?;

    // Response assembly retains source segment buffers while constructing the
    // stitched trajectory, then materializes the caller's requested-grid
    // derivative-bearing trajectory. Charge all three representations before
    // execution, even though their exact lifetimes overlap only in pairs.
    let peak_rows = checked_product("trajectory source and stitched row count", source_rows, 2)?
        .checked_add(output_sample_count)
        .ok_or_else(|| {
            LeibnizError::validation("simulation trajectory peak-row count arithmetic overflow")
        })?;
    let row_work = checked_product(
        "peak derivative-bearing trajectory allocation work",
        peak_rows,
        derivative_bearing_width,
    )?;
    let segment_metadata_work = checked_product(
        "integration-segment metadata allocation work",
        segment_count,
        INTEGRATION_SEGMENT_FIXED_UNITS,
    )?;
    let trajectory_headers = checked_product(
        "trajectory buffer-header allocation work",
        TRAJECTORY_BUFFER_HEADER_UNITS,
        3,
    )?;
    checked_sum(
        "trajectory row and metadata allocation work",
        row_work,
        checked_sum(
            "trajectory metadata allocation work",
            segment_metadata_work,
            trajectory_headers,
        )?,
    )
}

fn diagnostics_output_work(diagnostics: SimulationDiagnosticsOutputWork) -> LeibnizResult<usize> {
    if !diagnostics.acceleration_enabled && !diagnostics.torque_enabled {
        return Ok(0);
    }
    if diagnostics.max_points == 0 {
        return Err(LeibnizError::validation(
            "simulation diagnostics max_points must be greater than zero when enabled",
        ));
    }
    let channel_work = |label: &str, enabled: bool, term_count: usize| {
        if !enabled {
            return Ok(0);
        }
        if term_count
            > crate::dynamics::dynamics::perturbations::diagnostics::MAX_VECTOR_DIAGNOSTIC_TERMS
        {
            return Err(LeibnizError::validation(format!(
                "simulation {label} term count {term_count} exceeds the supported limit of {}",
                crate::dynamics::dynamics::perturbations::diagnostics::MAX_VECTOR_DIAGNOSTIC_TERMS
            )));
        }
        let vectors = checked_product(label, diagnostics.max_points, term_count)?;
        if vectors
            > crate::dynamics::dynamics::perturbations::diagnostics::MAX_VECTOR_DIAGNOSTIC_VECTORS
        {
            return Err(LeibnizError::validation(format!(
                "simulation {label} {vectors} exceeds the supported limit of {}",
                crate::dynamics::dynamics::perturbations::diagnostics::MAX_VECTOR_DIAGNOSTIC_VECTORS
            )));
        }
        let provenance_units = DIAGNOSTIC_PROVENANCE_FIXED_UNITS
            .checked_add(bounded_string_units(
                crate::environment::atmosphere::MAX_DENSITY_PROVENANCE_REASON_BYTES,
            )?)
            .ok_or_else(|| {
                LeibnizError::validation(
                    "simulation diagnostic provenance width arithmetic overflow",
                )
            })?;
        let vector_work = checked_product(
            "diagnostic vector/provenance work",
            vectors,
            3usize.checked_add(provenance_units).ok_or_else(|| {
                LeibnizError::validation("simulation diagnostic vector width arithmetic overflow")
            })?,
        )?;
        let term_id_work = checked_product(
            "diagnostic term-id work",
            term_count,
            bounded_string_units(MAX_DIAGNOSTIC_TERM_ID_BYTES)?,
        )?;
        diagnostics
            .max_points
            .checked_add(vector_work)
            .and_then(|value| value.checked_add(term_id_work))
            .and_then(|value| value.checked_add(4 * VEC_HEADER_UNITS))
            .ok_or_else(|| {
                LeibnizError::validation(
                    "simulation diagnostic retained-output work arithmetic overflow",
                )
            })
    };
    checked_sum(
        "diagnostic channel retained-output work",
        channel_work(
            "acceleration diagnostic vector count",
            diagnostics.acceleration_enabled,
            diagnostics.acceleration_term_count,
        )?,
        channel_work(
            "torque diagnostic vector count",
            diagnostics.torque_enabled,
            diagnostics.torque_term_count,
        )?,
    )
}

fn bounded_string_units(byte_count: usize) -> LeibnizResult<usize> {
    byte_count
        .checked_add(SIMULATION_ALLOCATION_UNIT_BYTES - 1)
        .map(|rounded| rounded / SIMULATION_ALLOCATION_UNIT_BYTES)
        .and_then(|payload| payload.checked_add(STRING_HEADER_UNITS))
        .ok_or_else(|| {
            LeibnizError::validation("simulation string allocation-work arithmetic overflow")
        })
}

/// Canonical allocation-free guard for adapter-side projection and transport
/// copies. Adapters use the same retained-output units as the kernel preflight
/// instead of inventing byte multipliers independently.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimulationTransportCopyBudget {
    retained_allocation_units: usize,
}

impl SimulationTransportCopyBudget {
    pub const fn new(retained_allocation_units: usize) -> Self {
        Self {
            retained_allocation_units,
        }
    }

    pub const fn retained_allocation_units(self) -> usize {
        self.retained_allocation_units
    }

    pub fn estimated_peak_bytes(
        self,
        simultaneous_copies: usize,
        expansion_factor: usize,
    ) -> LeibnizResult<usize> {
        checked_product(
            "transport retained-byte work",
            self.retained_allocation_units,
            SIMULATION_ALLOCATION_UNIT_BYTES,
        )
        .and_then(|bytes| checked_product("transport expansion work", bytes, expansion_factor))
        .and_then(|bytes| {
            checked_product(
                "transport simultaneous-copy work",
                bytes,
                simultaneous_copies,
            )
        })
    }

    pub fn validate(
        self,
        simultaneous_copies: usize,
        expansion_factor: usize,
    ) -> LeibnizResult<()> {
        self.validate_with_limit(
            simultaneous_copies,
            expansion_factor,
            MAX_SIMULATION_TRANSPORT_COPY_BYTES,
        )
    }

    pub fn validate_with_limit(
        self,
        simultaneous_copies: usize,
        expansion_factor: usize,
        maximum_bytes: usize,
    ) -> LeibnizResult<()> {
        let estimated = self.estimated_peak_bytes(simultaneous_copies, expansion_factor)?;
        if estimated > maximum_bytes {
            return Err(LeibnizError::validation(format!(
                "simulation transport-copy peak {estimated} bytes exceeds the configured limit of {maximum_bytes} bytes"
            )));
        }
        Ok(())
    }

    pub fn validate_default(self) -> LeibnizResult<()> {
        self.validate(
            SIMULATION_TRANSPORT_COPY_COUNT,
            SIMULATION_TRANSPORT_EXPANSION_FACTOR,
        )
    }
}

/// Allocation-free aggregate simulation resource validation.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SimulationWorkBudget;

impl SimulationWorkBudget {
    /// Validate the complete multiplicative shape of a simulation.
    ///
    /// `component_count` includes the dynamics component synthesized for each
    /// lane. `state_scalars_per_sample` is the sum of lane state dimensions.
    pub fn validate(
        self,
        lane_count: usize,
        component_count: usize,
        execution_tick_count: usize,
        output_sample_count: usize,
        state_scalars_per_sample: usize,
        sub_cadence_scalar_work: usize,
        maneuver_execution_work: usize,
    ) -> LeibnizResult<()> {
        self.validate_with_budget(
            SimulationBudget::default(),
            lane_count,
            component_count,
            execution_tick_count,
            output_sample_count,
            state_scalars_per_sample,
            sub_cadence_scalar_work,
            maneuver_execution_work,
        )
    }

    #[allow(
        clippy::too_many_arguments,
        reason = "the budget boundary keeps each independently checked work factor explicit"
    )]
    pub fn validate_with_budget(
        self,
        budget: SimulationBudget,
        lane_count: usize,
        component_count: usize,
        execution_tick_count: usize,
        output_sample_count: usize,
        state_scalars_per_sample: usize,
        sub_cadence_scalar_work: usize,
        maneuver_execution_work: usize,
    ) -> LeibnizResult<()> {
        validate_nonzero_bounded("simulation lane count", lane_count, MAX_SIMULATION_LANES)?;
        validate_nonzero_bounded(
            "simulation component count",
            component_count,
            MAX_SIMULATION_COMPONENTS,
        )?;
        if component_count < lane_count {
            return Err(LeibnizError::validation(format!(
                "simulation component count {component_count} cannot be smaller than lane count {lane_count}"
            )));
        }
        if execution_tick_count == 0 {
            return Err(LeibnizError::validation(
                "simulation execution tick count must be greater than zero",
            ));
        }
        if output_sample_count == 0 {
            return Err(LeibnizError::validation(
                "simulation output sample count must be greater than zero",
            ));
        }
        if state_scalars_per_sample == 0 {
            return Err(LeibnizError::validation(
                "simulation state scalars per sample must be greater than zero",
            ));
        }

        let lane_ticks = checked_product("lane tick work", lane_count, execution_tick_count)?;
        let component_ticks =
            checked_product("component tick work", component_count, execution_tick_count)?;
        let output_scalars = checked_product(
            "output scalar work",
            output_sample_count,
            state_scalars_per_sample,
        )?;
        if output_scalars > MAX_SIMULATION_NUMERIC_OUTPUT_SCALARS {
            return Err(LeibnizError::validation(format!(
                "simulation output scalar work {output_scalars} exceeds the supported limit of {MAX_SIMULATION_NUMERIC_OUTPUT_SCALARS}"
            )));
        }
        if output_scalars > budget.max_retained_output_units() {
            return Err(LeibnizError::validation(format!(
                "simulation coarse retained-output work {output_scalars} exceeds the configured limit of {} allocation units",
                budget.max_retained_output_units()
            )));
        }

        let total_work = lane_ticks
            .checked_add(component_ticks)
            .and_then(|value| value.checked_add(output_scalars))
            .and_then(|value| value.checked_add(sub_cadence_scalar_work))
            .and_then(|value| value.checked_add(maneuver_execution_work))
            .ok_or_else(|| {
                LeibnizError::validation("simulation aggregate work arithmetic overflow")
            })?;
        if total_work > budget.max_aggregate_work() {
            return Err(LeibnizError::validation(format!(
                "simulation aggregate work {total_work} exceeds the configured limit of {}",
                budget.max_aggregate_work()
            )));
        }
        Ok(())
    }

    /// Validate aggregate execution and canonical per-lane retained outputs.
    pub fn validate_lane_outputs(
        self,
        lane_count: usize,
        component_count: usize,
        execution_tick_count: usize,
        lane_outputs: impl IntoIterator<Item = LeibnizResult<SimulationLaneOutputWork>>,
        sub_cadence_scalar_work: usize,
        maneuver_execution_work: usize,
    ) -> LeibnizResult<()> {
        self.validate_lane_outputs_with_budget(
            SimulationBudget::default(),
            lane_count,
            component_count,
            execution_tick_count,
            lane_outputs,
            sub_cadence_scalar_work,
            maneuver_execution_work,
        )
    }

    #[allow(
        clippy::too_many_arguments,
        reason = "the budget boundary keeps each independently checked work factor explicit"
    )]
    pub fn validate_lane_outputs_with_budget(
        self,
        budget: SimulationBudget,
        lane_count: usize,
        component_count: usize,
        execution_tick_count: usize,
        lane_outputs: impl IntoIterator<Item = LeibnizResult<SimulationLaneOutputWork>>,
        sub_cadence_scalar_work: usize,
        maneuver_execution_work: usize,
    ) -> LeibnizResult<()> {
        validate_nonzero_bounded("simulation lane count", lane_count, MAX_SIMULATION_LANES)?;
        validate_nonzero_bounded(
            "simulation component count",
            component_count,
            MAX_SIMULATION_COMPONENTS,
        )?;
        if component_count < lane_count {
            return Err(LeibnizError::validation(format!(
                "simulation component count {component_count} cannot be smaller than lane count {lane_count}"
            )));
        }
        if execution_tick_count == 0 {
            return Err(LeibnizError::validation(
                "simulation execution tick count must be greater than zero",
            ));
        }

        let lane_ticks = checked_product("lane tick work", lane_count, execution_tick_count)?;
        let component_ticks =
            checked_product("component tick work", component_count, execution_tick_count)?;
        // The shared schedule is retained once independently of per-lane
        // derivative-bearing trajectories.
        let mut retained_output_scalars = execution_tick_count.checked_add(1).ok_or_else(|| {
            LeibnizError::validation("simulation retained schedule work arithmetic overflow")
        })?;
        let mut output_lane_count = 0usize;
        for lane_output in lane_outputs {
            retained_output_scalars = checked_sum(
                "aggregate retained-output scalar work",
                retained_output_scalars,
                lane_output?.total_scalar_work()?,
            )?;
            output_lane_count = output_lane_count.checked_add(1).ok_or_else(|| {
                LeibnizError::validation("simulation output lane-count arithmetic overflow")
            })?;
        }
        if output_lane_count != lane_count {
            return Err(LeibnizError::validation(format!(
                "simulation lane-output shape count {output_lane_count} must equal lane count {lane_count}"
            )));
        }
        let max_retained_output_units = budget.max_retained_output_units();
        if retained_output_scalars > max_retained_output_units {
            return Err(LeibnizError::validation(format!(
                "simulation retained-output allocation work {retained_output_scalars} exceeds the configured limit of {max_retained_output_units}"
            )));
        }
        // Raw and transport ceilings use the same fixed expansion/copy
        // factors. The raw-unit comparison above is therefore equivalent and
        // avoids overflowing while multiplying a deliberately generous
        // per-run override merely to compare both sides by the same factor.

        let total_work = lane_ticks
            .checked_add(component_ticks)
            .and_then(|value| value.checked_add(retained_output_scalars))
            .and_then(|value| value.checked_add(sub_cadence_scalar_work))
            .and_then(|value| value.checked_add(maneuver_execution_work))
            .ok_or_else(|| {
                LeibnizError::validation("simulation aggregate work arithmetic overflow")
            })?;
        if total_work > budget.max_aggregate_work() {
            return Err(LeibnizError::validation(format!(
                "simulation aggregate work {total_work} exceeds the configured limit of {}",
                budget.max_aggregate_work()
            )));
        }
        Ok(())
    }

    /// Compute aggregate interior-grid scalar work for every lane.
    ///
    /// Each item is `(state_dimension, folded_sub_cadence_multiplicity)`. The
    /// multiplicity is the exact LCM used by the lane dynamics compiler.
    pub(crate) fn checked_sub_cadence_scalar_work(
        self,
        execution_tick_count: usize,
        lane_shapes: impl IntoIterator<Item = LeibnizResult<(usize, u32)>>,
    ) -> LeibnizResult<usize> {
        let mut total = 0usize;
        for lane_shape in lane_shapes {
            let (state_dimension, multiplicity) = lane_shape?;
            if state_dimension == 0 {
                return Err(LeibnizError::validation(
                    "simulation sub-cadence state dimension must be greater than zero",
                ));
            }
            if multiplicity == 0 {
                return Err(LeibnizError::validation(
                    "simulation sub-cadence multiplicity must be greater than zero",
                ));
            }
            let interior_samples = usize::try_from(multiplicity - 1).map_err(|_| {
                LeibnizError::validation(
                    "simulation sub-cadence multiplicity does not fit the platform usize",
                )
            })?;
            let derivative_bearing_width = checked_product(
                "sub-cadence state and derivative width",
                state_dimension,
                SUB_CADENCE_SCALAR_BUFFERS,
            )?
            .checked_add(1)
            .ok_or_else(|| {
                LeibnizError::validation(
                    "simulation sub-cadence derivative-bearing width arithmetic overflow",
                )
            })?;
            let lane_work = checked_product(
                "sub-cadence interior row work",
                execution_tick_count,
                interior_samples,
            )
            .and_then(|scalars| {
                checked_product(
                    "sub-cadence time, state, and derivative allocation work",
                    scalars,
                    derivative_bearing_width,
                )
            })?;
            total = total.checked_add(lane_work).ok_or_else(|| {
                LeibnizError::validation(
                    "simulation aggregate sub-cadence scalar work arithmetic overflow",
                )
            })?;
        }
        Ok(total)
    }
}

/// Fold declared sibling sub-cadences into the exact interior-grid
/// multiplicity used by lane dynamics.
pub(crate) fn fold_sub_cadence_multiplicities(
    id: &SimulatedObjectId,
    multiplicities: impl Iterator<Item = u32>,
) -> LeibnizResult<u32> {
    let overflow_error = || {
        LeibnizError::validation(format!(
            "simulation spacecraft '{}' declared sub-cadences whose least common multiple \
             exceeds the supported interior grid density",
            id.as_str()
        ))
    };
    let mut folded: u64 = 1;
    for multiplicity in multiplicities {
        let multiplicity = u64::from(multiplicity.max(1));
        folded = (folded / gcd(folded, multiplicity))
            .checked_mul(multiplicity)
            .ok_or_else(overflow_error)?;
    }
    u32::try_from(folded).map_err(|_| overflow_error())
}

fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a
}

fn checked_product(label: &str, lhs: usize, rhs: usize) -> LeibnizResult<usize> {
    lhs.checked_mul(rhs).ok_or_else(|| {
        LeibnizError::validation(format!(
            "simulation {label} arithmetic overflow while multiplying {lhs} by {rhs}"
        ))
    })
}

fn checked_sum(label: &str, lhs: usize, rhs: usize) -> LeibnizResult<usize> {
    lhs.checked_add(rhs).ok_or_else(|| {
        LeibnizError::validation(format!(
            "simulation {label} arithmetic overflow while adding {lhs} and {rhs}"
        ))
    })
}

fn validate_nonzero_bounded(label: &str, value: usize, maximum: usize) -> LeibnizResult<()> {
    if value == 0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be greater than zero"
        )));
    }
    if value > maximum {
        return Err(LeibnizError::validation(format!(
            "{label} {value} exceeds the supported limit of {maximum}"
        )));
    }
    Ok(())
}

fn validate_nonzero(label: &str, value: usize) -> LeibnizResult<()> {
    if value == 0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be greater than zero"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::dynamics::{
        integrators::IntegratorMethod,
        maneuvers::{
            guidance::FixedGuidance,
            types::{
                BurnFrame, BurnTrigger, EventCondition, EventTrigger, FiniteBurnDuration,
                FiniteBurnSpec, FrameReference, ImpulsiveBurnSpec, ManeuverCommand,
                ManeuverPlanWorkBudget,
            },
        },
        propagation::response::IntegrationSegment,
    };

    fn component_resources(tick_count: usize) -> SimulationComponentOutputResources {
        SimulationComponentOutputResources {
            tick_count,
            component_id_bytes: 0,
            sensor_count: 0,
            gyro_count: 0,
            gyro_interior_multiplicity: 1,
        }
    }

    fn rpo_output_component(
        tick_count: usize,
        safety_condition_count: usize,
    ) -> SimulationComponentOutputWork {
        SimulationComponentOutputWork::rpo(RpoOutputResources {
            component: component_resources(tick_count),
            phase_count: 0,
            exit_rule_count: 0,
            profile_point_count: 0,
            safety_condition_count,
            docking: false,
            passive_abort: false,
        })
    }

    fn lane_resources(
        prepared_state_dimension: usize,
        execution_tick_count: usize,
        output_sample_count: usize,
        wheel_count: usize,
        actuator_scalar_count: usize,
        components: Vec<SimulationComponentOutputWork>,
    ) -> SimulationLaneOutputResources {
        SimulationLaneOutputResources {
            prepared_state_dimension,
            execution_tick_count,
            output_sample_count,
            wheel_count,
            actuator_scalar_count,
            object_id_bytes: 0,
            event_enabled: false,
            maneuver: ManeuverPlanWorkBudget
                .estimate_execution(&[], execution_tick_count)
                .expect("empty maneuver execution shape should validate"),
            diagnostics: SimulationDiagnosticsOutputWork::default(),
            components,
        }
    }

    fn finite_burn_execution(execution_tick_count: usize) -> ManeuverExecutionEstimate {
        let command = ManeuverCommand::Finite(FiniteBurnSpec {
            thruster_throttles: vec![("main".to_string(), 1.0)],
            trigger: BurnTrigger::Epoch(0.0),
            duration: FiniteBurnDuration::FixedSeconds(execution_tick_count as f64),
            frame: FrameReference::integration_origin(BurnFrame::Inertial),
            guidance: Arc::new(
                FixedGuidance::new([1.0, 0.0, 0.0], 1.0).expect("fixed guidance should validate"),
            ),
        });
        ManeuverPlanWorkBudget
            .estimate_execution(&[command], execution_tick_count)
            .expect("finite-burn execution shape should validate")
    }

    fn event_search_execution(execution_tick_count: usize) -> ManeuverExecutionEstimate {
        let command = ManeuverCommand::Impulsive(ImpulsiveBurnSpec::event_triggered(
            EventTrigger {
                condition: EventCondition::Periapsis,
                occurrence: 1,
                window: None,
                offset: 0.0,
            },
            [0.0, 0.001, 0.0],
            BurnFrame::Inertial,
        ));
        ManeuverPlanWorkBudget
            .estimate_execution(&[command], execution_tick_count)
            .expect("event-search execution shape should validate")
    }

    #[test]
    fn simulation_work_budget_rejects_aggregate_lane_component_and_output_work() {
        let budget = SimulationWorkBudget;
        assert!(budget.validate(1, 1, 1, 1, 1, 0, 0).is_ok());
        assert!(
            budget
                .validate(
                    MAX_SIMULATION_LANES + 1,
                    MAX_SIMULATION_LANES + 1,
                    1,
                    1,
                    1,
                    0,
                    0,
                )
                .is_err()
        );
        assert!(
            budget
                .validate(1, MAX_SIMULATION_COMPONENTS + 1, 1, 1, 1, 0, 0)
                .is_err()
        );
        assert!(budget.validate(1, 1, usize::MAX, 1, 1, 0, 0).is_err());
        assert!(
            budget
                .validate(1, 1, 1, MAX_SIMULATION_NUMERIC_OUTPUT_SCALARS, 1, 0, 0,)
                .is_ok()
        );
        assert!(
            budget
                .validate(1, 1, 1, MAX_SIMULATION_NUMERIC_OUTPUT_SCALARS + 1, 1, 0, 0,)
                .is_err()
        );
        assert!(budget.validate(1, 1, 1, usize::MAX, 2, 0, 0).is_err());
        assert!(
            budget
                .validate(1, 1, 1, 1, 1, 0, MAX_SIMULATION_WORK)
                .is_err(),
            "maneuver execution work must contribute to the unified run ceiling"
        );
    }

    #[test]
    fn multi_lane_maneuver_work_is_bounded_by_one_run_cap() {
        let budget = SimulationBudget::new(MAX_SIMULATION_WORK, 1024, 20_000_000)
            .expect("positive explicit budget should construct");
        let per_lane_work = 10_000_001;

        budget
            .validate_maneuver_work(per_lane_work)
            .expect("each individual lane fits the configured run cap");
        let aggregate = per_lane_work.checked_mul(2).unwrap();
        let error = budget
            .validate_maneuver_work(aggregate)
            .expect_err("two individually valid lanes must still share one run cap");
        assert!(
            error
                .to_string()
                .contains("aggregate maneuver execution work")
        );
    }

    #[test]
    fn fixed_step_maneuver_work_counts_every_segment_grid_against_override() {
        let estimate = finite_burn_execution(1_000);
        let integrator = IntegratorConfig {
            method: IntegratorMethod::Rk4,
            max_steps: 1,
            ..IntegratorConfig::default()
        };
        let integration_work = integration_step_work(estimate, integrator, 0)
            .expect("fixed-step integration work should fit arithmetic");
        assert_eq!(
            integration_work,
            (MAX_FINITE_BURN_DENSE_ROWS_PER_SEGMENT - 1) * estimate.integration_repetition_count()
        );

        let exact_work =
            integration_work + estimate.integration_repetition_count() + estimate.command_count();
        let error = ManeuverPlanWorkBudget
            .validate_execution_with_limit(estimate, integration_work, exact_work - 1)
            .expect_err("a fixed-step run must not reset its low cap for every segment");
        assert!(error.to_string().contains("configured ceiling"));
        ManeuverPlanWorkBudget
            .validate_execution_with_limit(estimate, integration_work, exact_work)
            .expect("the exact fixed-step maneuver-work cap must validate");
    }

    #[test]
    fn fixed_step_integration_work_counts_armed_safety_split_dispatches() {
        let estimate = ManeuverPlanWorkBudget
            .estimate_execution(&[], 10)
            .expect("empty maneuver shape should validate");
        let integrator = IntegratorConfig {
            method: IntegratorMethod::Rk4,
            max_steps: 1,
            ..IntegratorConfig::default()
        };

        // Two armable conditions can each split at most once over the run;
        // Abort latches and Terminate ends the lane.
        let work = integration_step_work(estimate, integrator, 2)
            .expect("armed split integration work should fit arithmetic");

        assert_eq!(work, 12);
    }

    #[test]
    fn segment_metadata_units_cover_vector_capacity_growth() {
        assert!(
            2 * std::mem::size_of::<IntegrationSegment>()
                <= INTEGRATION_SEGMENT_FIXED_UNITS * SIMULATION_ALLOCATION_UNIT_BYTES
        );
    }

    #[test]
    fn simulation_work_budget_counts_sub_cadence_state_and_derivative_rows() {
        let budget = SimulationWorkBudget;
        let execution_ticks = 250_000;
        assert!(
            budget
                .validate(1_000, 2_000, execution_ticks, 1, 1, 0, 0)
                .is_ok(),
            "the pre-H102 aggregate shape intentionally fits without interior-grid work"
        );

        let sub_cadence_work = budget
            .checked_sub_cadence_scalar_work(execution_ticks, (0..1_000).map(|_| Ok((42, 100))))
            .expect("bounded lane dimensions and multiplicities must not overflow");
        let error = budget
            .validate(1_000, 2_000, execution_ticks, 1, 1, sub_cadence_work, 0)
            .expect_err("aggregate interior-grid work must be included in the run ceiling");
        assert!(error.to_string().contains("aggregate work"));
    }

    #[test]
    fn lane_output_shape_counts_state_telemetry_and_command_histories() {
        let adcs = SimulationLaneOutputWork::from_resources(lane_resources(
            7,
            10,
            2,
            3,
            4,
            vec![SimulationComponentOutputWork::adcs(AdcsOutputResources {
                component: component_resources(10),
                guidance_entry_count: 0,
                guidance_profile_point_count: 0,
            })],
        ))
        .expect("bounded ADCS lane shape should validate");
        assert_eq!(adcs.trajectory_allocation_work(), 1_417);
        assert_eq!(adcs.retained_state_scalar_work(), 77);
        assert_eq!(adcs.telemetry_scalar_work(), 507);
        assert_eq!(adcs.command_history_scalar_work(), 242);
        assert_eq!(adcs.state_record_metadata_work(), 3_666);
        assert_eq!(adcs.total_scalar_work().expect("sum should fit"), 6_893);

        let rpo = SimulationLaneOutputWork::from_resources(lane_resources(
            7,
            10,
            2,
            3,
            4,
            vec![SimulationComponentOutputWork::rpo(RpoOutputResources {
                component: component_resources(10),
                phase_count: 0,
                exit_rule_count: 0,
                profile_point_count: 0,
                safety_condition_count: 2,
                docking: true,
                passive_abort: true,
            })],
        ))
        .expect("bounded RPO lane shape should validate");
        assert_eq!(rpo.trajectory_allocation_work(), 1_665);
        assert_eq!(rpo.retained_state_scalar_work(), 77);
        assert_eq!(rpo.telemetry_scalar_work(), 837);
        assert_eq!(rpo.command_history_scalar_work(), 374);
        assert_eq!(rpo.variable_record_work(), 2_744);
        assert_eq!(rpo.state_record_metadata_work(), 7_644);
        assert_eq!(rpo.total_scalar_work().expect("sum should fit"), 13_795);
    }

    #[test]
    fn safety_split_segments_are_charged_to_trajectory_peak_and_raw_cap() {
        let tick_count = 10;
        let unarmed = SimulationLaneOutputWork::from_resources(lane_resources(
            7,
            tick_count,
            tick_count + 1,
            0,
            0,
            vec![rpo_output_component(tick_count, 0)],
        ))
        .expect("unarmed RPO output shape should validate");
        let armed = SimulationLaneOutputWork::from_resources(lane_resources(
            7,
            tick_count,
            tick_count + 1,
            0,
            0,
            vec![rpo_output_component(tick_count, 2)],
        ))
        .expect("armed RPO output shape should validate");
        assert!(armed.trajectory_allocation_work() > unarmed.trajectory_allocation_work());

        let unarmed_units = tick_count + 1 + unarmed.total_scalar_work().unwrap();
        let defaults = SimulationBudget::default();
        let unarmed_cap = SimulationBudget::new(
            defaults.max_aggregate_work(),
            unarmed_units * SIMULATION_ALLOCATION_UNIT_BYTES,
            defaults.max_maneuver_work(),
        )
        .expect("exact unarmed raw cap should construct");
        SimulationWorkBudget
            .validate_lane_outputs_with_budget(unarmed_cap, 1, 2, tick_count, [Ok(unarmed)], 0, 0)
            .expect("unarmed output should fit its exact raw cap");
        let error = SimulationWorkBudget
            .validate_lane_outputs_with_budget(unarmed_cap, 1, 2, tick_count, [Ok(armed)], 0, 0)
            .expect_err("armed split segments must exceed an unarmed-only raw cap");
        assert!(
            error
                .to_string()
                .contains("retained-output allocation work")
        );
    }

    #[test]
    fn maximum_configured_raw_cap_accepts_a_tiny_run_without_ceiling_overflow() {
        let lane =
            SimulationLaneOutputWork::from_resources(lane_resources(6, 1, 2, 0, 0, Vec::new()))
                .expect("tiny lane output shape should validate");
        let generous = SimulationBudget::new(usize::MAX, usize::MAX, usize::MAX)
            .expect("maximum explicit ceilings should construct");

        SimulationWorkBudget
            .validate_lane_outputs_with_budget(generous, 1, 1, 1, [Ok(lane)], 0, 0)
            .expect("a generous raw cap must not overflow its derived transport comparison");
    }

    #[test]
    fn two_hour_one_hz_sensor_adcs_profile_fits_default_and_rejects_low_raw_cap() {
        let execution_ticks = 7_200;
        let component = SimulationComponentOutputWork::adcs(AdcsOutputResources {
            component: SimulationComponentOutputResources {
                tick_count: execution_ticks,
                component_id_bytes: 4,
                sensor_count: 6,
                gyro_count: 2,
                gyro_interior_multiplicity: 10,
            },
            guidance_entry_count: 3,
            guidance_profile_point_count: 4,
        });
        let lane = SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
            object_id_bytes: 8,
            ..lane_resources(
                17,
                execution_ticks,
                execution_ticks + 1,
                4,
                7,
                vec![component],
            )
        })
        .expect("production ADCS profile shape should fit arithmetic");
        let retained_units = execution_ticks + 1 + lane.total_scalar_work().unwrap();
        assert_eq!(retained_units, 19_858_945);
        SimulationWorkBudget
            .validate_lane_outputs_with_budget(
                SimulationBudget::default(),
                1,
                2,
                execution_ticks,
                [Ok(lane)],
                0,
                0,
            )
            .expect("two-hour 1 Hz sensor ADCS must fit the default run budget");

        let defaults = SimulationBudget::default();
        let low = SimulationBudget::new(
            defaults.max_aggregate_work(),
            retained_units * SIMULATION_ALLOCATION_UNIT_BYTES - 1,
            defaults.max_maneuver_work(),
        )
        .unwrap();
        let error = SimulationWorkBudget
            .validate_lane_outputs_with_budget(low, 1, 2, execution_ticks, [Ok(lane)], 0, 0)
            .expect_err("an explicit raw retained-output cap below the profile must reject");
        assert!(
            error
                .to_string()
                .contains("retained-output allocation work")
        );
    }

    #[test]
    fn six_hour_one_hz_rpo_profile_fits_default_and_rejects_low_raw_cap() {
        let execution_ticks = 21_600;
        let target = SimulationLaneOutputWork::from_resources(lane_resources(
            6,
            execution_ticks,
            execution_ticks + 1,
            0,
            0,
            Vec::new(),
        ))
        .expect("RPO target profile shape should fit arithmetic");
        let rpo = SimulationComponentOutputWork::rpo(RpoOutputResources {
            component: SimulationComponentOutputResources {
                tick_count: execution_ticks,
                component_id_bytes: 3,
                sensor_count: 7,
                gyro_count: 2,
                gyro_interior_multiplicity: 10,
            },
            phase_count: 6,
            exit_rule_count: 12,
            profile_point_count: 24,
            safety_condition_count: 6,
            docking: true,
            passive_abort: true,
        });
        let chaser = SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
            object_id_bytes: 10,
            ..lane_resources(20, execution_ticks, execution_ticks + 1, 4, 12, vec![rpo])
        })
        .expect("RPO chaser profile shape should fit arithmetic");
        let retained_units = execution_ticks
            + 1
            + target.total_scalar_work().unwrap()
            + chaser.total_scalar_work().unwrap();
        assert_eq!(retained_units, 97_852_264);
        SimulationWorkBudget
            .validate_lane_outputs_with_budget(
                SimulationBudget::default(),
                2,
                3,
                execution_ticks,
                [Ok(target), Ok(chaser)],
                0,
                0,
            )
            .expect("six-hour 1 Hz RPO must fit the default run budget");

        let defaults = SimulationBudget::default();
        let low = SimulationBudget::new(
            defaults.max_aggregate_work(),
            retained_units * SIMULATION_ALLOCATION_UNIT_BYTES - 1,
            defaults.max_maneuver_work(),
        )
        .unwrap();
        let error = SimulationWorkBudget
            .validate_lane_outputs_with_budget(
                low,
                2,
                3,
                execution_ticks,
                [Ok(target), Ok(chaser)],
                0,
                0,
            )
            .expect_err("an explicit raw retained-output cap below the RPO profile must reject");
        assert!(
            error
                .to_string()
                .contains("retained-output allocation work")
        );
    }

    #[test]
    fn sparse_requested_grid_charges_dense_finite_burn_source_stitch_and_final_rows() {
        let execution_ticks = 10;
        let empty = SimulationLaneOutputWork::from_resources(lane_resources(
            7,
            execution_ticks,
            2,
            0,
            0,
            Vec::new(),
        ))
        .expect("ordinary sparse-grid lane should validate");
        let finite = SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
            maneuver: finite_burn_execution(execution_ticks),
            ..lane_resources(7, execution_ticks, 2, 0, 0, Vec::new())
        })
        .expect("ordinary sparse-grid finite burn should validate");

        assert_eq!(empty.trajectory_allocation_work(), 1_417);
        assert_eq!(finite.trajectory_allocation_work(), 22_125);
        assert!(finite.trajectory_allocation_work() > empty.trajectory_allocation_work());
    }

    #[test]
    fn sparse_requested_grid_charges_event_search_dense_rows_without_duplicate_coast() {
        let execution_ticks = 10;
        let event_search =
            SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
                maneuver: event_search_execution(execution_ticks),
                ..lane_resources(7, execution_ticks, 2, 0, 0, Vec::new())
            })
            .expect("ordinary sparse-grid event search should validate");

        assert_eq!(event_search.trajectory_allocation_work(), 4_305);
    }

    #[test]
    fn sparse_grid_long_finite_burn_rejects_at_first_tick_above_retained_ceiling() {
        let retained_work = |execution_ticks| {
            let maneuver = finite_burn_execution(execution_ticks);
            let lane = SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
                maneuver,
                ..lane_resources(7, execution_ticks, 2, 0, 0, Vec::new())
            })?;
            let retained = execution_ticks
                .checked_add(1)
                .and_then(|schedule| {
                    lane.total_scalar_work()
                        .ok()
                        .and_then(|work| schedule.checked_add(work))
                })
                .ok_or_else(|| {
                    LeibnizError::validation("test retained-output arithmetic overflow")
                })?;
            Ok::<_, LeibnizError>((lane, maneuver, retained))
        };

        let mut accepted_ticks = 1usize;
        let mut rejected_ticks = MAX_SIMULATION_ALLOCATION_UNITS;
        while accepted_ticks + 1 < rejected_ticks {
            let candidate = accepted_ticks + (rejected_ticks - accepted_ticks) / 2;
            if retained_work(candidate)
                .is_ok_and(|(_, _, retained)| retained <= MAX_SIMULATION_ALLOCATION_UNITS)
            {
                accepted_ticks = candidate;
            } else {
                rejected_ticks = candidate;
            }
        }

        let (accepted_lane, accepted_maneuver, accepted_retained) =
            retained_work(accepted_ticks).expect("last accepted shape should fit arithmetic");
        assert!(accepted_retained <= MAX_SIMULATION_ALLOCATION_UNITS);
        SimulationWorkBudget
            .validate_lane_outputs(
                1,
                1,
                accepted_ticks,
                [Ok(accepted_lane)],
                0,
                accepted_maneuver.integration_repetition_count(),
            )
            .expect("last finite-burn tick below the retained ceiling should validate");

        let (rejected_lane, rejected_maneuver, rejected_retained) =
            retained_work(rejected_ticks).expect("first rejected shape should fit arithmetic");
        assert!(rejected_retained > MAX_SIMULATION_ALLOCATION_UNITS);
        let error = SimulationWorkBudget
            .validate_lane_outputs(
                1,
                1,
                rejected_ticks,
                [Ok(rejected_lane)],
                0,
                rejected_maneuver.integration_repetition_count(),
            )
            .expect_err("first finite-burn tick above the retained ceiling must reject");
        assert!(
            error
                .to_string()
                .contains("retained-output allocation work")
        );
    }

    #[test]
    fn adcs_guidance_entries_and_profile_points_are_retained_work() {
        let lane_with_guidance = |guidance_entry_count, guidance_profile_point_count| {
            SimulationLaneOutputWork::from_resources(lane_resources(
                7,
                10,
                2,
                0,
                0,
                vec![SimulationComponentOutputWork::adcs(AdcsOutputResources {
                    component: component_resources(10),
                    guidance_entry_count,
                    guidance_profile_point_count,
                })],
            ))
            .expect("bounded ADCS guidance resources should validate")
        };
        let empty = lane_with_guidance(0, 0);
        let populated = lane_with_guidance(3, 4);

        assert_eq!(
            populated.variable_record_work() - empty.variable_record_work(),
            3 * GUIDANCE_ENTRY_FIXED_UNITS + 4 * 5,
        );
    }

    #[test]
    fn retained_control_grid_rows_reject_shape_that_legacy_output_grid_misses() {
        let execution_ticks = 250_000;
        assert!(
            SimulationWorkBudget
                .validate(1_000, 1_000, execution_ticks, 1, 1, 0, 0)
                .is_ok(),
            "the legacy requested-grid-only accounting intentionally misses retained rows"
        );
        let lane = SimulationLaneOutputWork::from_resources(lane_resources(
            7,
            execution_ticks,
            1,
            0,
            0,
            Vec::new(),
        ))
        .expect("one lane shape should fit platform arithmetic");
        let error = SimulationWorkBudget
            .validate_lane_outputs(
                1_000,
                1_000,
                execution_ticks,
                (0..1_000).map(|_| Ok(lane)),
                0,
                0,
            )
            .expect_err("retained component-tick state rows must hit the output ceiling");
        assert!(
            error
                .to_string()
                .contains("retained-output allocation work")
        );
    }

    #[test]
    fn diagnostic_channels_are_counted_separately_and_reject_vector_overflow() {
        let acceleration_only =
            SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
                object_id_bytes: 3,
                diagnostics: SimulationDiagnosticsOutputWork::new(true, false, 10, 1, 2),
                ..lane_resources(7, 1, 2, 0, 0, Vec::new())
            })
            .expect("one bounded diagnostic channel should validate");
        let both = SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
            object_id_bytes: 3,
            diagnostics: SimulationDiagnosticsOutputWork::new(true, true, 10, 1, 2),
            ..lane_resources(7, 1, 2, 0, 0, Vec::new())
        })
        .expect("two bounded diagnostic channels should validate");
        assert!(both.diagnostics_work() > acceleration_only.diagnostics_work());

        let error = SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
            object_id_bytes: 3,
            diagnostics: SimulationDiagnosticsOutputWork::new(true, false, 50_000, 21, 0),
            ..lane_resources(7, 1, 2, 0, 0, Vec::new())
        })
        .expect_err("diagnostic vector count must reject before integration");
        assert!(error.to_string().contains("vector count"));
    }

    #[test]
    fn transport_copy_budget_accepts_exact_ceiling_and_rejects_one_more_unit() {
        let bytes_per_unit = SIMULATION_ALLOCATION_UNIT_BYTES
            * SIMULATION_TRANSPORT_EXPANSION_FACTOR
            * SIMULATION_TRANSPORT_COPY_COUNT;
        let exact_units = MAX_SIMULATION_TRANSPORT_COPY_BYTES / bytes_per_unit;
        assert_eq!(MAX_SIMULATION_ALLOCATION_UNITS, exact_units);
        SimulationTransportCopyBudget::new(exact_units)
            .validate_default()
            .expect("floor of byte ceiling should validate");
        let error = SimulationTransportCopyBudget::new(exact_units + 1)
            .validate_default()
            .expect_err("one allocation unit above the transport ceiling must reject");
        assert!(error.to_string().contains("transport-copy peak"));
    }

    #[test]
    fn lane_output_shape_rejects_component_telemetry_arithmetic_overflow() {
        let error = SimulationLaneOutputWork::from_resources(lane_resources(
            7,
            1,
            2,
            0,
            0,
            vec![SimulationComponentOutputWork::rpo(RpoOutputResources {
                component: component_resources(usize::MAX),
                phase_count: 0,
                exit_rule_count: 0,
                profile_point_count: 0,
                safety_condition_count: usize::MAX,
                docking: true,
                passive_abort: true,
            })],
        ))
        .expect_err("unbounded RPO output products must not wrap");
        assert!(error.to_string().contains("overflow"));
    }
}
