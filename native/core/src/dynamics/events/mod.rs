use crate::{
    math::numerics::math::norm3,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Direction accepted for a switching-function zero crossing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CrossingDirection {
    /// Accept either negative-to-positive or positive-to-negative crossings.
    #[default]
    Either,
    /// Accept only negative-to-positive crossings.
    Ascending,
    /// Accept only positive-to-negative crossings.
    Descending,
}

impl CrossingDirection {
    /// Convert to the integrator wire convention: 0, +1, or -1.
    pub const fn as_i32(self) -> i32 {
        match self {
            Self::Either => 0,
            Self::Ascending => 1,
            Self::Descending => -1,
        }
    }

    /// Reverse the accepted crossing direction.
    pub const fn reversed(self) -> Self {
        match self {
            Self::Either => Self::Either,
            Self::Ascending => Self::Descending,
            Self::Descending => Self::Ascending,
        }
    }

    /// Return whether adjacent switching values cross in this direction.
    pub fn crossed(self, previous: f64, next: f64) -> bool {
        match self {
            Self::Either => (previous < 0.0 && next >= 0.0) || (previous > 0.0 && next <= 0.0),
            Self::Ascending => previous < 0.0 && next >= 0.0,
            Self::Descending => previous > 0.0 && next <= 0.0,
        }
    }
}

impl TryFrom<i8> for CrossingDirection {
    type Error = LeibnizError;

    fn try_from(value: i8) -> Result<Self, Self::Error> {
        Self::try_from(i32::from(value))
    }
}

impl TryFrom<i32> for CrossingDirection {
    type Error = LeibnizError;

    fn try_from(value: i32) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Either),
            1 => Ok(Self::Ascending),
            -1 => Ok(Self::Descending),
            _ => Err(LeibnizError::config(format!(
                "crossing direction must be -1, 0, or 1, got {value}"
            ))),
        }
    }
}

/// Validated two-coordinate projection of one fixed-dimension state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StateProjection2 {
    expected_dim: usize,
    axes: [usize; 2],
}

impl StateProjection2 {
    /// Validate the state dimension and two distinct coordinate axes.
    pub fn new(expected_dim: usize, axes: [usize; 2]) -> LeibnizResult<Self> {
        if expected_dim == 0 {
            return Err(LeibnizError::validation(
                "state projection dimension must be positive",
            ));
        }
        if axes[0] >= expected_dim || axes[1] >= expected_dim {
            return Err(LeibnizError::validation(format!(
                "state projection axes [{}, {}] must be within dimension {expected_dim}",
                axes[0], axes[1]
            )));
        }
        if axes[0] == axes[1] {
            return Err(LeibnizError::validation(format!(
                "state projection axes must be distinct, got [{}, {}]",
                axes[0], axes[1]
            )));
        }
        Ok(Self { expected_dim, axes })
    }

    /// State dimension required by this projection.
    pub const fn expected_dim(self) -> usize {
        self.expected_dim
    }

    /// Validated coordinate axes.
    pub const fn axes(self) -> [usize; 2] {
        self.axes
    }

    /// Project one exact-dimension finite state without unchecked indexing.
    pub fn project(self, state: &[f64]) -> LeibnizResult<[f64; 2]> {
        if state.len() != self.expected_dim {
            return Err(LeibnizError::dimension_mismatch(
                "two-coordinate state projection",
                self.expected_dim,
                state.len(),
            ));
        }
        if let Some((index, value)) = state
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "state projection component {index} must be finite, got {value}"
            )));
        }
        let first = state.get(self.axes[0]).copied().ok_or_else(|| {
            LeibnizError::dimension_mismatch(
                "first state projection axis",
                self.expected_dim,
                state.len(),
            )
        })?;
        let second = state.get(self.axes[1]).copied().ok_or_else(|| {
            LeibnizError::dimension_mismatch(
                "second state projection axis",
                self.expected_dim,
                state.len(),
            )
        })?;
        Ok([first, second])
    }
}

/// Surface event: defines a signed scalar function g(t, y) whose zero-crossings
/// mark a Poincaré section boundary. Pure Rust — no PyO3 dependency.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceEvent {
    expected_dim: usize,
    geometry: SurfaceGeometry,
    direction: CrossingDirection,
}

#[derive(Debug, Clone, PartialEq)]
enum SurfaceGeometry {
    Plane { component: usize, value: f64 },
    AffinePlane { normal: Vec<f64>, offset: f64 },
    Sphere { radius: f64 },
}

impl SurfaceEvent {
    /// Construct `g(y) = y[component] - value` for one exact state dimension.
    pub fn plane(expected_dim: usize, component: usize, value: f64) -> LeibnizResult<Self> {
        if expected_dim == 0 {
            return Err(LeibnizError::config(
                "plane surface dimension must be positive",
            ));
        }
        if component >= expected_dim {
            return Err(LeibnizError::config(format!(
                "plane surface component {component} is out of range for dimension {expected_dim}"
            )));
        }
        if !value.is_finite() {
            return Err(LeibnizError::config(format!(
                "plane surface target must be finite, got {value}"
            )));
        }
        Ok(Self {
            expected_dim,
            geometry: SurfaceGeometry::Plane { component, value },
            direction: CrossingDirection::Either,
        })
    }

    /// Construct `g(y) = dot(normal, y) - offset` for one exact state dimension.
    pub fn affine_plane(expected_dim: usize, normal: Vec<f64>, offset: f64) -> LeibnizResult<Self> {
        if expected_dim == 0 {
            return Err(LeibnizError::config(
                "affine-plane surface dimension must be positive",
            ));
        }
        if normal.is_empty() || normal.len() != expected_dim {
            return Err(LeibnizError::config(format!(
                "affine-plane normal length {} must equal state dimension {expected_dim}",
                normal.len()
            )));
        }
        if let Some((index, value)) = normal
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::config(format!(
                "affine-plane normal component {index} must be finite, got {value}"
            )));
        }
        if normal.iter().all(|value| *value == 0.0) {
            return Err(LeibnizError::config(
                "affine-plane normal must contain a non-zero component",
            ));
        }
        if !offset.is_finite() {
            return Err(LeibnizError::config(format!(
                "affine-plane offset must be finite, got {offset}"
            )));
        }
        Ok(Self {
            expected_dim,
            geometry: SurfaceGeometry::AffinePlane { normal, offset },
            direction: CrossingDirection::Either,
        })
    }

    /// Construct `g(y) = norm(y[0..3]) - radius` for one exact state dimension.
    pub fn sphere(expected_dim: usize, radius: f64) -> LeibnizResult<Self> {
        if expected_dim < 3 {
            return Err(LeibnizError::config(format!(
                "sphere surface requires dimension at least 3, got {expected_dim}"
            )));
        }
        if !radius.is_finite() || radius <= 0.0 {
            return Err(LeibnizError::config(format!(
                "sphere surface radius must be finite and positive, got {radius}"
            )));
        }
        Ok(Self {
            expected_dim,
            geometry: SurfaceGeometry::Sphere { radius },
            direction: CrossingDirection::Either,
        })
    }

    /// Return a copy configured for the selected typed crossing direction.
    pub fn with_direction(mut self, direction: CrossingDirection) -> Self {
        self.direction = direction;
        self
    }

    /// Exact state dimension accepted by this event.
    pub const fn expected_dim(&self) -> usize {
        self.expected_dim
    }

    /// Evaluate g(t, y). Sign indicates which side of the surface the state is on.
    #[inline]
    pub fn eval(&self, t: f64, y: &[f64]) -> LeibnizResult<f64> {
        if !t.is_finite() {
            return Err(LeibnizError::integration(format!(
                "surface-event epoch must be finite, got {t}"
            )));
        }
        if y.len() != self.expected_dim {
            return Err(LeibnizError::dimension_mismatch(
                "surface-event state",
                self.expected_dim,
                y.len(),
            ));
        }
        if let Some((index, value)) = y
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::integration(format!(
                "surface-event state component {index} must be finite, got {value}"
            )));
        }
        let value = match &self.geometry {
            SurfaceGeometry::Plane { component, value } => {
                y.get(*component).copied().ok_or_else(|| {
                    LeibnizError::dimension_mismatch(
                        "plane surface component",
                        self.expected_dim,
                        y.len(),
                    )
                })? - *value
            }
            SurfaceGeometry::AffinePlane { normal, offset } => {
                normal
                    .iter()
                    .zip(y)
                    .map(|(left, right)| left * right)
                    .sum::<f64>()
                    - *offset
            }
            SurfaceGeometry::Sphere { radius } => {
                let x = y.first().copied().ok_or_else(|| {
                    LeibnizError::dimension_mismatch("sphere x component", 3, y.len())
                })?;
                let y_component = y.get(1).copied().ok_or_else(|| {
                    LeibnizError::dimension_mismatch("sphere y component", 3, y.len())
                })?;
                let z = y.get(2).copied().ok_or_else(|| {
                    LeibnizError::dimension_mismatch("sphere z component", 3, y.len())
                })?;
                norm3([x, y_component, z]) - *radius
            }
        };
        if !value.is_finite() {
            return Err(LeibnizError::integration(format!(
                "surface-event evaluation must be finite, got {value} at epoch {t}"
            )));
        }
        Ok(value)
    }

    /// Return the stored crossing direction filter.
    #[inline]
    pub const fn direction(&self) -> CrossingDirection {
        self.direction
    }

    /// True if the trajectory crossed the surface in the configured direction.
    /// `g_prev` and `g_next` are consecutive evaluations of `eval`.
    #[inline]
    pub fn crosses(&self, g_prev: f64, g_next: f64) -> bool {
        self.direction.crossed(g_prev, g_next)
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
#[inline]
pub fn event_crossed(g_prev: f64, g_new: f64, direction: CrossingDirection) -> bool {
    direction.crossed(g_prev, g_new)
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
    use super::{CrossingDirection, StateProjection2, SurfaceEvent};

    #[test]
    fn affine_plane_eval_matches_dot_product() {
        let event = SurfaceEvent::affine_plane(3, vec![1.0, -2.0, 0.5], 3.0).unwrap();
        let y = [4.0, 1.0, 2.0];
        let g = event.eval(0.0, &y).unwrap();
        assert!((g - 0.0).abs() < 1e-14, "expected zero, got {g}");
    }

    #[test]
    fn affine_plane_direction_is_preserved() {
        let event = SurfaceEvent::affine_plane(2, vec![1.0, 0.0], 0.0)
            .unwrap()
            .with_direction(CrossingDirection::Ascending);
        assert_eq!(event.direction(), CrossingDirection::Ascending);
        assert!(event.crosses(-1.0, 0.5));
        assert!(!event.crosses(1.0, -0.5));
    }

    #[test]
    fn typed_crossing_direction_rejects_unknown_numeric_values() {
        assert!(CrossingDirection::try_from(2_i32).is_err());
        assert!(CrossingDirection::try_from(-2_i8).is_err());
    }

    #[test]
    fn state_projection_rejects_duplicate_axes_and_checks_runtime_state() {
        assert!(StateProjection2::new(6, [1, 1]).is_err());
        let projection = StateProjection2::new(3, [0, 2]).unwrap();
        assert_eq!(projection.project(&[1.0, 2.0, 3.0]).unwrap(), [1.0, 3.0]);
        assert!(projection.project(&[1.0, 2.0]).is_err());
    }
}
