//! P5 load-composition home per the power master plan: the explicit
//! march grid and interval primitives, the closed [`LoadSource`] enum
//! (base / modes / comms-transmit / adcs-actuators / payload-duty),
//! and the composed [`LoadTimeline`].
//!
//! FROZEN conventions: power W, battery energy Wh, time TDB `et`
//! seconds past J2000 (UTC only at the SPICE boundary); ZOH march on
//! an explicit grid with semantics identical to the comms march — the
//! ZOH grid-math single home is `math/numerics/grid.rs` (relocated in
//! P5; comms re-imports it); intervals are half-open (start-inclusive,
//! end-exclusive) with gate/shed decisions evaluated at step START and
//! events grid-quantized; channel names are frozen in
//! [`LoadSource::channel_name`].
//!
//! Layering: `power/` never imports `comms/` or `dynamics/` — comms
//! and adcs data enter ONLY via the analysis contracts
//! (`CommsTelemetry`, `AdcsTelemetryView`); mission specs
//! (`LoadSpec`, `PayloadSpec`, actuator electrical specs) are the
//! single value homes. serde/PyO3 are forbidden here. Fully
//! deterministic — no RNG, bit-identical replay is a test invariant.

pub mod adcs;
pub mod comms_transmit;
pub mod interval;
pub mod modes;
pub mod payload;
pub mod timeline;

pub use adcs::{AdcsActuatorSource, MtqDipoleSeries, mtq_coil_power_w, wheel_electrical_power_w};
pub use comms_transmit::{CommsTransmitSource, transmit_intervals_from_telemetry};
pub use interval::{
    MarchGrid, TimeInterval, UNIFORM_GRID_REL_TOL, interval_flags, quantize_interval,
    uniform_grid_step, validate_disjoint_sorted, zoh_resample_index,
};
pub use modes::{ModeScheduleSpec, ModeWindow};
pub use payload::PayloadDutySource;
pub use timeline::{LoadChannel, LoadSource, LoadTimeline};
