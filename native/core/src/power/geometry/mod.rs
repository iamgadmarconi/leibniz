//! P4 geometry home per the power master plan: multi-panel arrays,
//! attitude-first incidence, and eclipse-model selection.
//!
//! FROZEN convention 9: incidence = max(0, dot of `R(q_bi)` applied to
//! the body-frame unit panel normal with the inertial sun direction).
//!
//! Layering: `power/` never imports `comms/` or `dynamics/`; attitude
//! is obtained ONLY via `analysis::adcs::AttitudeSource`; quaternions
//! ONLY via `math/numerics/quaternion.rs` (scalar-first Hamilton,
//! body-to-inertial); shadow math ONLY via `environment/eclipse`.
//!
//! Fully deterministic — no RNG anywhere.

pub mod illumination;
pub mod incidence;
pub mod panel;
pub mod pointing;

pub use illumination::{ArrayIllumination, SolarSampleGeometry, evaluate_array_illumination};
pub use incidence::{IncidenceGeometry, attitude_incidence, lvlh_incidence};
pub use panel::{PanelArraySpec, PanelSpec};
pub use pointing::{PointingSource, ResolvedPointing};
