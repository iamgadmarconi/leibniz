use crate::math::numerics::math::{dot, norm3};

/// Surface event: defines a signed scalar function g(t, y) whose zero-crossings
/// mark a Poincaré section boundary. Pure Rust — no PyO3 dependency.
#[derive(Debug, Clone)]
pub enum SurfaceEvent {
    /// Hyperplane: g(y) = y[component] - value
    Plane {
        component: usize,
        value: f64,
        direction: Option<i8>,
    },
    /// Affine hyperplane: g(y) = dot(normal, y) - offset
    ///
    /// Unlike `Plane`, this supports arbitrary section orientations in state
    /// space and is the natural shared event representation for synodic
    /// Poincare sections.
    AffinePlane {
        normal: Vec<f64>,
        offset: f64,
        direction: Option<i8>,
    },
    /// Sphere:    g(y) = ||y[0..3]|| - radius
    Sphere { radius: f64, direction: Option<i8> },
}

impl SurfaceEvent {
    /// Evaluate g(t, y). Sign indicates which side of the surface the state is on.
    #[inline]
    pub fn eval(&self, _t: f64, y: &[f64]) -> f64 {
        match self {
            SurfaceEvent::Plane {
                component, value, ..
            } => y[*component] - *value,
            SurfaceEvent::AffinePlane { normal, offset, .. } => {
                assert_eq!(
                    normal.len(),
                    y.len(),
                    "affine-plane normal must match state dimension"
                );
                assert!(
                    normal.iter().all(|value| value.is_finite()),
                    "affine-plane normal must contain only finite values"
                );
                dot(normal, y) - *offset
            }
            SurfaceEvent::Sphere { radius, .. } => {
                let r = norm3([y[0], y[1], y[2]]);
                r - *radius
            }
        }
    }

    /// Return the stored crossing direction filter.
    #[inline]
    pub fn direction(&self) -> Option<i8> {
        match self {
            SurfaceEvent::Plane { direction, .. } => *direction,
            SurfaceEvent::AffinePlane { direction, .. } => *direction,
            SurfaceEvent::Sphere { direction, .. } => *direction,
        }
    }

    /// True if the trajectory crossed the surface in the configured direction.
    /// `g_prev` and `g_next` are consecutive evaluations of `eval`.
    #[inline]
    pub fn crosses(&self, g_prev: f64, g_next: f64) -> bool {
        match self.direction() {
            None => g_prev * g_next <= 0.0 && g_prev != g_next,
            Some(1) => g_prev < 0.0 && g_next >= 0.0,
            Some(-1) | Some(_) => g_prev > 0.0 && g_next <= 0.0,
        }
    }
}

// ---------------------------------------------------------------------------
// Crossing-detection helpers used by the integration step loop.
// ---------------------------------------------------------------------------

/// True if the event function value is within tolerance of zero.
#[inline]
pub fn event_satisfied(g: f64, gtol: f64) -> bool {
    g.abs() <= gtol
}

/// True if g changed sign (or touched zero) in the requested direction.
///
/// `direction`: 0 = either, +1 = negative→positive, -1 = positive→negative.
#[inline]
pub fn event_crossed(g_prev: f64, g_new: f64, direction: i32) -> bool {
    if direction == 0 {
        (g_prev < 0.0 && g_new >= 0.0) || (g_prev > 0.0 && g_new <= 0.0)
    } else if direction > 0 {
        g_prev < 0.0 && g_new >= 0.0
    } else {
        g_prev > 0.0 && g_new <= 0.0
    }
}

// ---------------------------------------------------------------------------
// Poincaré section output types — shared between the future `poincare/` and
// `connections/` modules. Defined here because they are the natural result
// type of surface-crossing detection.
// ---------------------------------------------------------------------------

/// One trajectory/surface intersection. Mirrors hiten's `_SectionHit` NamedTuple.
#[derive(Debug, Clone)]
pub struct SectionHit {
    /// Time of crossing (nondimensional).
    pub time: f64,
    /// Full state vector at the crossing.
    pub state: Vec<f64>,
    /// 2-D projection onto the Poincaré plane (coordinates chosen by the caller).
    pub point2d: [f64; 2],
    /// Index of the originating trajectory when multiple are integrated together.
    pub trajectory_index: usize,
}

/// A collection of hits forming one Poincaré map section. Mirrors hiten's `_Section`.
#[derive(Debug, Clone)]
pub struct MapSection {
    /// 2-D projected points, one per crossing.
    pub points: Vec<[f64; 2]>,
    /// Full state at each crossing.
    pub states: Vec<Vec<f64>>,
    /// Crossing times, if the integrator records them.
    pub times: Option<Vec<f64>>,
    /// Axis labels for the two projected coordinates (for display).
    pub labels: (String, String),
}

/// Direction of an event-function zero-crossing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventEdge {
    /// Switching function went from negative to non-negative.
    Rising,
    /// Switching function went from non-negative to negative.
    Falling,
    /// Initial state was already on the event surface (within tolerance).
    AtSurface,
}

#[cfg(test)]
mod tests {
    use super::SurfaceEvent;

    #[test]
    fn affine_plane_eval_matches_dot_product() {
        let event = SurfaceEvent::AffinePlane {
            normal: vec![1.0, -2.0, 0.5],
            offset: 3.0,
            direction: None,
        };
        let y = [4.0, 1.0, 2.0];
        let g = event.eval(0.0, &y);
        assert!((g - 0.0).abs() < 1e-14, "expected zero, got {g}");
    }

    #[test]
    fn affine_plane_direction_is_preserved() {
        let event = SurfaceEvent::AffinePlane {
            normal: vec![1.0, 0.0],
            offset: 0.0,
            direction: Some(1),
        };
        assert_eq!(event.direction(), Some(1));
        assert!(event.crosses(-1.0, 0.5));
        assert!(!event.crosses(1.0, -0.5));
    }
}
