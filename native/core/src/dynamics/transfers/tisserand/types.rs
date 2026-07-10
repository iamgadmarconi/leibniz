/// Types for Tisserand graph computation.
use crate::{
    environment::bodies::BodyRegistryKey,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Request for Tisserand graph contour data for a single body.
#[derive(Debug, Clone)]
pub struct TisserandBodySpec {
    /// Body name/identifier.
    pub body_id: BodyRegistryKey,
    /// Heliocentric semi-major axis of the body (km).
    pub semi_major_axis_km: f64,
    /// Gravitational parameter of the body (km^3/s^2).
    pub mu_body: f64,
    /// Equatorial radius of the body (km).
    pub radius_km: f64,
}

impl TisserandBodySpec {
    /// Validate that this body specification defines a physically feasible orbit.
    ///
    /// Checks that all orbital parameters are positive and finite, and that
    /// the radius is smaller than the semi-major axis (body fits inside its orbit).
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.semi_major_axis_km <= 0.0 || !self.semi_major_axis_km.is_finite() {
            return Err(LeibnizError::validation(format!(
                "TisserandBodySpec '{}': semi_major_axis_km must be positive and finite, got {}",
                self.body_id, self.semi_major_axis_km,
            )));
        }
        if self.mu_body <= 0.0 || !self.mu_body.is_finite() {
            return Err(LeibnizError::validation(format!(
                "TisserandBodySpec '{}': mu_body must be positive and finite, got {}",
                self.body_id, self.mu_body,
            )));
        }
        if self.radius_km <= 0.0 || !self.radius_km.is_finite() {
            return Err(LeibnizError::validation(format!(
                "TisserandBodySpec '{}': radius_km must be positive and finite, got {}",
                self.body_id, self.radius_km,
            )));
        }
        if self.radius_km >= self.semi_major_axis_km {
            return Err(LeibnizError::validation(format!(
                "TisserandBodySpec '{}': radius_km ({}) must be smaller than semi_major_axis_km ({})",
                self.body_id, self.radius_km, self.semi_major_axis_km,
            )));
        }
        Ok(())
    }
}

/// Grid of Tisserand contour data for rendering.
#[derive(Debug, Clone)]
pub struct TisserandGrid {
    /// Body identifier.
    pub body_id: BodyRegistryKey,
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
