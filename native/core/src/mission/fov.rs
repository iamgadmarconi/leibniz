//! Field-of-view geometry — the single home of [`FovGeometry`].
//!
//! Moved verbatim from `analysis/coverage/sensor.rs` in M8 so the
//! mission-layer `PayloadSpec` can reference FOV geometry without a
//! mission-to-analysis dependency; `analysis::coverage` re-exports it
//! (`pub use crate::mission::fov::FovGeometry`) so every existing
//! coverage/access/footprint call site compiles unchanged.

/// Field-of-view geometry for a sensor or instrument.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FovGeometry {
    /// Circular (conical) FOV defined by the half-cone angle.
    Circular { half_angle_rad: f64 },
    /// Rectangular FOV defined by cross-track and along-track half-angles.
    Rectangular {
        cross_track_rad: f64,
        along_track_rad: f64,
    },
}

impl FovGeometry {
    /// Half-angle of the smallest circular cone that encloses this FOV.
    ///
    /// For a rectangular FOV, the limiting ray passes through a corner of the
    /// tangent plane. Its angular offset is therefore
    /// `atan(hypot(tan(cross_track), tan(along_track)))`, not the larger of the
    /// two axis half-angles.
    pub fn max_half_angle_rad(&self) -> f64 {
        match self {
            Self::Circular { half_angle_rad } => *half_angle_rad,
            Self::Rectangular {
                cross_track_rad,
                along_track_rad,
            } => cross_track_rad.tan().hypot(along_track_rad.tan()).atan(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn max_half_angle_for_circular_returns_its_half_angle_exactly() {
        let fov = FovGeometry::Circular {
            half_angle_rad: 0.25,
        };
        assert_eq!(fov.max_half_angle_rad(), 0.25);
    }

    #[test]
    fn rectangular_enclosing_cone_reaches_the_corner_ray() {
        let fov = FovGeometry::Rectangular {
            cross_track_rad: 0.3,
            along_track_rad: 0.1,
        };
        let expected = 0.3_f64.tan().hypot(0.1_f64.tan()).atan();
        assert!((fov.max_half_angle_rad() - expected).abs() < 1e-15);
        assert!(fov.max_half_angle_rad() > 0.3);
    }
}
