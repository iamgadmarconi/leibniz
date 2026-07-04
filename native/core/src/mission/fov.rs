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
    /// Maximum half-angle across all dimensions.
    ///
    /// Useful as a bounding-circle radius for spatial culling in coverage grids.
    pub fn max_half_angle_rad(&self) -> f64 {
        match self {
            Self::Circular { half_angle_rad } => *half_angle_rad,
            Self::Rectangular {
                cross_track_rad,
                along_track_rad,
            } => cross_track_rad.max(*along_track_rad),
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
    fn max_half_angle_for_rectangular_returns_max_of_the_two_exactly() {
        let fov = FovGeometry::Rectangular {
            cross_track_rad: 0.3,
            along_track_rad: 0.1,
        };
        assert_eq!(fov.max_half_angle_rad(), 0.3);

        let fov = FovGeometry::Rectangular {
            cross_track_rad: 0.1,
            along_track_rad: 0.4,
        };
        assert_eq!(fov.max_half_angle_rad(), 0.4);
    }
}
