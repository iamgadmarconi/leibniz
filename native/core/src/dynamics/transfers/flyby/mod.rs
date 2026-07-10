/// Flyby mechanics: gravity-assist geometry, B-plane mapping, departure and
/// arrival maneuver computations.
pub mod arrival;
pub mod departure;
pub mod geometry;
pub mod types;

pub use arrival::{arrival_delta_v, arrival_delta_v_from_altitude};
pub use departure::{departure_delta_v, departure_delta_v_from_altitude};
pub use geometry::{
    bplane_frame, bplane_from_rp_beta, bplane_from_state, flyby_eccentricity,
    flyby_semi_major_axis, gtop_flyby_frame, impact_parameter, powered_flyby,
    powered_swingby_inverse, rp_beta_from_bplane, soi_radius, turning_angle, unpowered_flyby,
    unpowered_flyby_gtop,
};
pub use types::{
    ArrivalResult, BPlane, DepartureResult, FlybyResult, PoweredFlybyResult,
    PoweredSwingbyInverseResult,
};
