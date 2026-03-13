/// Result types for flyby, departure, and arrival computations.

/// Result of an unpowered gravity-assist flyby.
#[derive(Debug, Clone, PartialEq)]
pub struct FlybyResult {
    /// Outgoing v-infinity vector (km/s) in the heliocentric frame.
    pub v_inf_out: [f64; 3],
    /// Turning angle (rad).
    pub turning_angle: f64,
    /// Eccentricity of the flyby hyperbola.
    pub eccentricity: f64,
    /// Semi-major axis of the flyby hyperbola (km, negative).
    pub semi_major_axis: f64,
    /// Periapsis radius used (km).
    pub periapsis_radius: f64,
    /// Impact parameter B (km).
    pub impact_parameter: f64,
}

/// Result of a powered flyby where a delta-V is applied at periapsis.
#[derive(Debug, Clone, PartialEq)]
pub struct PoweredFlybyResult {
    /// Outgoing v-infinity vector (km/s).
    pub v_inf_out: [f64; 3],
    /// Turning angle on the incoming leg (rad).
    pub turning_angle_in: f64,
    /// Turning angle on the outgoing leg (rad).
    pub turning_angle_out: f64,
    /// Total bending angle (rad).
    pub total_bending: f64,
    /// Periapsis delta-V magnitude (km/s).
    pub delta_v_periapsis: f64,
    /// Periapsis radius (km).
    pub periapsis_radius: f64,
}

/// Result of inverting a powered swingby from incoming/outgoing v-infinity
/// magnitudes and a required total bending angle.
#[derive(Debug, Clone, PartialEq)]
pub struct PoweredSwingbyInverseResult {
    /// Incoming-side half deflection angle (rad).
    pub turning_angle_in: f64,
    /// Outgoing-side half deflection angle (rad).
    pub turning_angle_out: f64,
    /// Total bending angle (rad).
    pub total_bending: f64,
    /// Periapsis delta-V magnitude (km/s).
    pub delta_v_periapsis: f64,
    /// Periapsis radius (km).
    pub periapsis_radius: f64,
}

/// Result of a departure maneuver from a circular parking orbit.
#[derive(Debug, Clone, PartialEq)]
pub struct DepartureResult {
    /// Departure delta-V magnitude (km/s).
    pub delta_v: f64,
    /// Hyperbolic excess velocity magnitude (km/s).
    pub v_inf: f64,
    /// Velocity on the hyperbolic escape trajectory at the parking orbit radius (km/s).
    pub v_escape: f64,
    /// Circular velocity at the parking orbit (km/s).
    pub v_circular: f64,
    /// Departure C3 (km^2/s^2).
    pub c3: f64,
    /// Parking orbit radius (km).
    pub orbit_radius: f64,
}

/// Result of an arrival/capture maneuver into a circular orbit.
#[derive(Debug, Clone, PartialEq)]
pub struct ArrivalResult {
    /// Capture delta-V magnitude (km/s).
    pub delta_v: f64,
    /// Hyperbolic excess velocity magnitude (km/s).
    pub v_inf: f64,
    /// Velocity on the hyperbolic approach trajectory at the capture orbit radius (km/s).
    pub v_approach: f64,
    /// Circular velocity at the capture orbit (km/s).
    pub v_circular: f64,
    /// Capture orbit radius (km).
    pub orbit_radius: f64,
}

/// B-plane coordinates for a flyby.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BPlane {
    /// B dot T component (km).
    pub b_t: f64,
    /// B dot R component (km).
    pub b_r: f64,
    /// Impact parameter magnitude (km).
    pub b_mag: f64,
    /// B-plane angle beta (rad).
    pub beta: f64,
}
