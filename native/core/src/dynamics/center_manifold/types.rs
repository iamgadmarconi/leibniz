use super::runtime::PreparedCenterManifold;
use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub const DEFAULT_CENTER_MANIFOLD_SEEDS: usize = 20;
pub const DEFAULT_CENTER_MANIFOLD_MAP_ITERATIONS: usize = 10;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CenterSectionCoord {
    Q2,
    P2,
    Q3,
    P3,
}

impl CenterSectionCoord {
    /// Returns the reduced (4D center-manifold) coordinate index: Q2=0, P2=1, Q3=2, P3=3.
    pub(crate) fn index(self) -> usize {
        match self {
            Self::Q2 => 0,
            Self::P2 => 1,
            Self::Q3 => 2,
            Self::P3 => 3,
        }
    }

    pub(crate) fn section_index(self) -> usize {
        match self {
            Self::Q2 => 1,
            Self::P2 => 4,
            Self::Q3 => 2,
            Self::P3 => 5,
        }
    }

    pub(crate) fn orientation_index(self) -> usize {
        match self {
            Self::Q2 => 4,
            Self::P2 => 1,
            Self::Q3 => 5,
            Self::P3 => 2,
        }
    }

    pub(crate) fn plane_coords(self) -> (usize, usize) {
        match self {
            Self::Q3 | Self::P3 => (0, 1),
            Self::Q2 | Self::P2 => (2, 3),
        }
    }

    pub(crate) fn missing_reduced_index(self) -> usize {
        match self {
            Self::Q3 => 3,
            Self::P3 => 2,
            Self::Q2 => 1,
            Self::P2 => 0,
        }
    }

    pub(crate) fn full_index_from_reduced(reduced_index: usize) -> usize {
        match reduced_index {
            0 => 1,
            1 => 4,
            2 => 2,
            3 => 5,
            _ => unreachable!("reduced CM index must be in 0..4"),
        }
    }

    pub fn plane_labels(self) -> [&'static str; 2] {
        match self {
            Self::Q3 | Self::P3 => ["q2", "p2"],
            Self::Q2 | Self::P2 => ["q3", "p3"],
        }
    }

    pub fn section_label(self) -> &'static str {
        match self {
            Self::Q2 => "q2",
            Self::P2 => "p2",
            Self::Q3 => "q3",
            Self::P3 => "p3",
        }
    }

    /// Returns the section coordinate for the requested plane axis.
    ///
    /// `axis_index` selects the abscissa (`0`) or ordinate (`1`) of the
    /// section plane associated with this coordinate.
    ///
    /// # Panics
    ///
    /// Panics if `axis_index` is not `0` or `1`; the section plane only ever
    /// has two axes.
    pub fn plane_axis(self, axis_index: usize) -> Self {
        match (self, axis_index) {
            (Self::Q3 | Self::P3, 0) => Self::Q2,
            (Self::Q3 | Self::P3, 1) => Self::P2,
            (Self::Q2 | Self::P2, 0) => Self::Q3,
            (Self::Q2 | Self::P2, 1) => Self::P3,
            _ => unreachable!("plane axis index must be 0 or 1"),
        }
    }

    pub(crate) fn plane_axes(self) -> [Self; 2] {
        [self.plane_axis(0), self.plane_axis(1)]
    }

    pub(crate) fn resolve_plane_axis(self, axis: Self) -> LeibnizResult<Self> {
        let [axis0, axis1] = self.plane_axes();
        if axis == axis0 || axis == axis1 {
            Ok(axis)
        } else {
            Err(LeibnizError::validation(format!(
                "single-axis seeding coordinate '{}' is not in the '{}' section plane; expected '{}' or '{}'",
                axis.section_label(),
                self.section_label(),
                axis0.section_label(),
                axis1.section_label(),
            )))
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CenterStepMethod {
    Rk4,
    Rk6,
    Rk8,
    Symplectic { order: usize, c_omega: f64 },
}

impl CenterStepMethod {
    pub(crate) fn fixed_order(self) -> Option<u8> {
        match self {
            Self::Rk4 => Some(4),
            Self::Rk6 => Some(6),
            Self::Rk8 => Some(8),
            Self::Symplectic { .. } => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CenterEnergySolveOptions {
    pub initial_guess: f64,
    pub expand_factor: f64,
    pub max_expand: usize,
    pub symmetric: bool,
    pub xtol: f64,
}

impl Default for CenterEnergySolveOptions {
    fn default() -> Self {
        Self {
            initial_guess: 1.0e-3,
            expand_factor: 2.0,
            max_expand: 40,
            symmetric: false,
            xtol: 1.0e-12,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CenterMapIntegrationOptions {
    pub dt: f64,
    pub method: CenterStepMethod,
    pub max_steps: usize,
}

impl Default for CenterMapIntegrationOptions {
    fn default() -> Self {
        Self {
            dt: 1.0e-2,
            method: CenterStepMethod::Rk8,
            max_steps: 2_000,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CenterManifoldSeedingStrategy {
    SingleAxis { axis: CenterSectionCoord },
    AxisAligned,
    LevelSets,
    Radial,
    Random { seed: Option<u64> },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CenterManifoldSeedingOptions {
    pub strategy: CenterManifoldSeedingStrategy,
    pub n_seeds: usize,
}

impl Default for CenterManifoldSeedingOptions {
    fn default() -> Self {
        Self {
            strategy: CenterManifoldSeedingStrategy::AxisAligned,
            n_seeds: DEFAULT_CENTER_MANIFOLD_SEEDS,
        }
    }
}

#[derive(Debug, Clone)]
pub struct CenterManifoldMapSpec {
    pub runtime: PreparedCenterManifold,
    pub energy: f64,
    pub section_coord: CenterSectionCoord,
    pub seeding: CenterManifoldSeedingOptions,
    pub integration: CenterMapIntegrationOptions,
    pub energy_solve: CenterEnergySolveOptions,
    pub iterations: usize,
}

impl CenterManifoldMapSpec {
    pub fn new(
        runtime: PreparedCenterManifold,
        energy: f64,
        section_coord: CenterSectionCoord,
    ) -> Self {
        Self {
            runtime,
            energy,
            section_coord,
            seeding: CenterManifoldSeedingOptions::default(),
            integration: CenterMapIntegrationOptions::default(),
            energy_solve: CenterEnergySolveOptions::default(),
            iterations: DEFAULT_CENTER_MANIFOLD_MAP_ITERATIONS,
        }
    }
}

#[derive(Debug, Clone)]
pub struct CenterManifoldMapPoint {
    pub plane_point: [f64; 2],
    pub reduced_state: [f64; 4],
    pub time: f64,
    pub iteration: usize,
}

#[derive(Debug, Clone)]
pub struct CenterManifoldMapResult {
    pub points: Vec<CenterManifoldMapPoint>,
    pub labels: [String; 2],
    pub section_coord: CenterSectionCoord,
    pub seed_count: usize,
    pub iterations: usize,
}
