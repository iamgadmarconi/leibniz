//! Power domain module (sibling of `comms`), created in milestone P0 of
//! the power master plan.
//!
//! Architecture decision: the power subsystem is an ANALYSIS-LAYER
//! post-hoc march over a completed run (like comms) — never a kernel
//! component.
//!
//! Layering freeze: this module NEVER imports `comms/` (`comms` may
//! import `power/`) and never imports `dynamics/`; it may import
//! `mission/`, `environment/` (home of the shared `AU_KM` sun-flux
//! constant, re-exported by the SRP models), `math/` numerics, and
//! analysis contracts. serde/PyO3 are forbidden here (they live in
//! `native/config` and `native/bindings` only). Fully deterministic —
//! no RNG anywhere in this domain.
//!
//! Submodules per the plan: `electrical/` landed in P1, `eps/` landed
//! in P2, `geometry/` landed in P4, `loads/` landed in P5, and
//! `simulation/` landed in P6 (extended in P7 with the per-step
//! transmit power coupling, `simulation/transmit.rs`); still future is
//! `degradation/` (P9).

pub mod electrical;
pub mod energy;
pub mod eps;
pub mod geometry;
pub mod loads;
pub mod simulation;

pub use eps::{
    ChargeSplit, DetOperatingPoint, EpsModel, EpsStepInput, EpsStepResult, EpsTopology,
    apply_charge, charge_headroom_current_a, charge_headroom_power_w, det_operating_point,
    taper_factor,
};
pub use energy::{
    PowerFlowInput, SECONDS_PER_HOUR, SOLAR_CONSTANT_W_M2, battery_delta_wh, battery_step_wh,
    solar_input_w, solar_irradiance_w_m2, transmit_gate_allows,
};
pub use geometry::{
    ArrayIllumination, IncidenceGeometry, PanelArraySpec, PanelSpec, PointingSource,
    ResolvedPointing, SolarSampleGeometry, attitude_incidence, evaluate_array_illumination,
    lvlh_incidence,
};
pub use loads::{
    AdcsActuatorSource, CommsTransmitSource, LoadChannel, LoadSource, LoadTimeline, MarchGrid,
    ModeScheduleSpec, ModeWindow, MtqDipoleSeries, PayloadDutySource, TimeInterval,
    UNIFORM_GRID_REL_TOL, interval_flags, mtq_coil_power_w, quantize_interval,
    transmit_intervals_from_telemetry, uniform_grid_step, validate_disjoint_sorted,
    wheel_electrical_power_w, zoh_resample_index,
};
pub use simulation::{
    ElectricalMarchInput, ElectricalMarchOutput, ElectricalModel, EnergyBalanceModel,
    EnergyMarchInput, EnergyMarchOutput, MAX_POWER_SIM_SAMPLES, PowerSimulationRequest,
    PowerSimulationResponse, PowerSimulationService, SolarFluxSample, TransmitPowerModel,
    TransmitPowerSample, TransmitPowerStep, array_temperature_series_k, default_panel_array,
    electrical_march, energy_balance_march, evaluate_solar_flux_sample,
};
