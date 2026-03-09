use crate::errors::{LeibnizError, LeibnizResult};

use super::types::{
    CenterEnergySolveOptions, CenterManifoldMapSpec, CenterManifoldSeedingOptions,
    CenterManifoldSeedingStrategy, CenterSectionCoord, CenterStepMethod,
};

pub const MAX_CENTER_MANIFOLD_SEEDS: usize = 100_000;
pub const MAX_CENTER_MANIFOLD_STEPS: usize = 1_000_000;
pub const MAX_CENTER_MANIFOLD_ITERATIONS: usize = 10_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ResolvedSeedingStrategy {
    SingleAxis { axis: CenterSectionCoord },
    AxisAligned,
    LevelSets,
    Radial,
    Random { seed: Option<u64> },
}

#[derive(Debug, Clone)]
pub struct CenterManifoldMapRequest {
    pub spec: CenterManifoldMapSpec,
    pub(crate) seeding_strategy: ResolvedSeedingStrategy,
}

impl CenterManifoldMapRequest {
    pub fn from_spec(spec: CenterManifoldMapSpec) -> LeibnizResult<Self> {
        let request = Self {
            seeding_strategy: resolve_seeding_strategy(spec.section_coord, &spec.seeding),
            spec,
        };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_seeding(self.spec.seeding.clone())?;
        validate_integration(
            self.spec.integration.method,
            self.spec.integration.dt,
            self.spec.integration.max_steps,
        )?;
        validate_energy_solve(self.spec.energy_solve)?;

        if !self.spec.energy.is_finite() {
            return Err(LeibnizError::validation("energy must be finite"));
        }
        if self.spec.iterations == 0 || self.spec.iterations > MAX_CENTER_MANIFOLD_ITERATIONS {
            return Err(LeibnizError::validation(format!(
                "iterations must be in 1..={MAX_CENTER_MANIFOLD_ITERATIONS}"
            )));
        }
        Ok(())
    }

    pub(crate) fn plane_labels(&self) -> [&'static str; 2] {
        self.spec.section_coord.plane_labels()
    }
}

fn resolve_seeding_strategy(
    section_coord: CenterSectionCoord,
    seeding: &CenterManifoldSeedingOptions,
) -> ResolvedSeedingStrategy {
    match seeding.strategy {
        CenterManifoldSeedingStrategy::SingleAxis { axis } => {
            let labels = section_coord.plane_labels();
            let resolved_axis =
                if axis.section_label() == labels[0] || axis.section_label() == labels[1] {
                    axis
                } else {
                    section_coord.plane_axis(0)
                };
            ResolvedSeedingStrategy::SingleAxis {
                axis: resolved_axis,
            }
        }
        CenterManifoldSeedingStrategy::AxisAligned => ResolvedSeedingStrategy::AxisAligned,
        CenterManifoldSeedingStrategy::LevelSets => ResolvedSeedingStrategy::LevelSets,
        CenterManifoldSeedingStrategy::Radial => ResolvedSeedingStrategy::Radial,
        CenterManifoldSeedingStrategy::Random { seed } => ResolvedSeedingStrategy::Random { seed },
    }
}

fn validate_seeding(seeding: CenterManifoldSeedingOptions) -> LeibnizResult<()> {
    if seeding.n_seeds == 0 || seeding.n_seeds > MAX_CENTER_MANIFOLD_SEEDS {
        return Err(LeibnizError::validation(format!(
            "seeding.n_seeds must be in 1..={MAX_CENTER_MANIFOLD_SEEDS}"
        )));
    }
    Ok(())
}

fn validate_integration(method: CenterStepMethod, dt: f64, max_steps: usize) -> LeibnizResult<()> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err(LeibnizError::validation(
            "integration.dt must be finite and > 0",
        ));
    }
    if max_steps == 0 || max_steps > MAX_CENTER_MANIFOLD_STEPS {
        return Err(LeibnizError::validation(format!(
            "integration.max_steps must be in 1..={MAX_CENTER_MANIFOLD_STEPS}"
        )));
    }
    if let CenterStepMethod::Symplectic { order, c_omega } = method {
        if order == 0 {
            return Err(LeibnizError::validation(
                "symplectic integration order must be > 0",
            ));
        }
        if !c_omega.is_finite() || c_omega <= 0.0 {
            return Err(LeibnizError::validation(
                "symplectic c_omega must be finite and > 0",
            ));
        }
    }
    Ok(())
}

fn validate_energy_solve(options: CenterEnergySolveOptions) -> LeibnizResult<()> {
    if !options.initial_guess.is_finite() || options.initial_guess <= 0.0 {
        return Err(LeibnizError::validation(
            "energy_solve.initial_guess must be finite and > 0",
        ));
    }
    if !options.expand_factor.is_finite() || options.expand_factor <= 1.0 {
        return Err(LeibnizError::validation(
            "energy_solve.expand_factor must be finite and > 1",
        ));
    }
    if options.max_expand == 0 {
        return Err(LeibnizError::validation(
            "energy_solve.max_expand must be > 0",
        ));
    }
    if !options.xtol.is_finite() || options.xtol <= 0.0 {
        return Err(LeibnizError::validation(
            "energy_solve.xtol must be finite and > 0",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::center_manifold::runtime::PreparedCenterManifold;
    use crate::polynomial::algebra::C64;
    use crate::polynomial::{IndexTables, ops};

    fn sample_runtime() -> PreparedCenterManifold {
        let tables = IndexTables::new(2);
        let q1 = ops::poly_variable(1, 2, &tables);
        let p1 = ops::poly_variable(4, 2, &tables);
        let q1_sq = ops::power(&q1, 2, 2, &tables);
        let p1_sq = ops::power(&p1, 2, 2, &tables);
        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q1_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p1_sq, C64::new(0.5, 0.0), Some(2));
        PreparedCenterManifold::from_poly(h, tables, 1.0e-12).unwrap()
    }

    #[test]
    fn resolves_single_axis_to_plane_axis() {
        let mut spec = CenterManifoldMapSpec::new(sample_runtime(), 0.1, CenterSectionCoord::Q3);
        spec.seeding.strategy = CenterManifoldSeedingStrategy::SingleAxis {
            axis: CenterSectionCoord::Q3,
        };
        let request = CenterManifoldMapRequest::from_spec(spec).unwrap();
        assert_eq!(
            request.seeding_strategy,
            ResolvedSeedingStrategy::SingleAxis {
                axis: CenterSectionCoord::Q2
            }
        );
    }
}
