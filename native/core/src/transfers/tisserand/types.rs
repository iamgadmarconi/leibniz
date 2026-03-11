/// Types for Tisserand graph computation.

/// Request for Tisserand graph contour data for a single body.
#[derive(Debug, Clone)]
pub struct TisserandBodySpec {
    /// Body name/identifier.
    pub body_id: String,
    /// Heliocentric semi-major axis of the body (km).
    pub semi_major_axis_km: f64,
    /// Gravitational parameter of the body (km^3/s^2).
    pub mu_body: f64,
    /// Equatorial radius of the body (km).
    pub radius_km: f64,
}

/// Grid of Tisserand contour data for rendering.
#[derive(Debug, Clone)]
pub struct TisserandGrid {
    /// Body identifier.
    pub body_id: String,
    /// v-infinity values (km/s) along one axis.
    pub v_inf_values: Vec<f64>,
    /// Periapsis radius values (km) along the other axis for each v-inf.
    /// For each v-inf, this contains the feasible range of r_p values.
    pub contour_lines: Vec<TisserandContour>,
}

/// A single contour of constant v-infinity at a given body.
#[derive(Debug, Clone)]
pub struct TisserandContour {
    /// v-infinity magnitude for this contour (km/s).
    pub v_inf: f64,
    /// Periapsis radius values (AU) along the contour.
    pub r_p_au: Vec<f64>,
    /// Apoapsis radius values (AU) along the contour.
    pub r_a_au: Vec<f64>,
}
