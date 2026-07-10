use super::types::{
    CenterEnergySolveOptions, CenterManifoldMapSpec, CenterManifoldSeedingOptions,
    CenterManifoldSeedingStrategy, CenterSectionCoord, CenterStepMethod,
};
use crate::{
    dynamics::integrators::symplectic::SymplecticOrder,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{
            Validatable, Validated, require_finite, require_finite_gt, require_positive_finite,
        },
    },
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
        let seeding_strategy = resolve_seeding_strategy(spec.section_coord, &spec.seeding)?;
        let request = Self {
            seeding_strategy,
            spec,
        };
        Self::validate(&request)?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_seeding(&self.spec.seeding)?;
        let resolved_seeding_strategy =
            resolve_seeding_strategy(self.spec.section_coord, &self.spec.seeding)?;
        if resolved_seeding_strategy != self.seeding_strategy {
            return Err(LeibnizError::validation(
                "center-manifold seeding configuration changed after request preparation",
            ));
        }
        validate_integration(
            self.spec.integration.method,
            self.spec.integration.dt,
            self.spec.integration.max_steps,
        )?;
        validate_energy_solve(self.spec.energy_solve)?;

        require_finite(self.spec.energy, "energy")?;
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

impl Validatable for CenterManifoldMapRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        CenterManifoldMapRequest::validate(&self)?;
        Ok(Validated::new(self))
    }
}

fn resolve_seeding_strategy(
    section_coord: CenterSectionCoord,
    seeding: &CenterManifoldSeedingOptions,
) -> LeibnizResult<ResolvedSeedingStrategy> {
    Ok(match seeding.strategy {
        CenterManifoldSeedingStrategy::SingleAxis { axis } => ResolvedSeedingStrategy::SingleAxis {
            axis: section_coord.resolve_plane_axis(axis)?,
        },
        CenterManifoldSeedingStrategy::AxisAligned => ResolvedSeedingStrategy::AxisAligned,
        CenterManifoldSeedingStrategy::LevelSets => ResolvedSeedingStrategy::LevelSets,
        CenterManifoldSeedingStrategy::Radial => ResolvedSeedingStrategy::Radial,
        CenterManifoldSeedingStrategy::Random { seed } => ResolvedSeedingStrategy::Random { seed },
    })
}

fn validate_seeding(seeding: &CenterManifoldSeedingOptions) -> LeibnizResult<()> {
    if seeding.n_seeds == 0 || seeding.n_seeds > MAX_CENTER_MANIFOLD_SEEDS {
        return Err(LeibnizError::validation(format!(
            "seeding.n_seeds must be in 1..={MAX_CENTER_MANIFOLD_SEEDS}"
        )));
    }
    Ok(())
}

fn validate_integration(method: CenterStepMethod, dt: f64, max_steps: usize) -> LeibnizResult<()> {
    require_positive_finite(dt, "integration.dt")?;
    if max_steps == 0 || max_steps > MAX_CENTER_MANIFOLD_STEPS {
        return Err(LeibnizError::validation(format!(
            "integration.max_steps must be in 1..={MAX_CENTER_MANIFOLD_STEPS}"
        )));
    }
    if let CenterStepMethod::Symplectic { order, c_omega } = method {
        let order = SymplecticOrder::new(order)?;
        order.checked_stage_work(max_steps)?;
        order.validate_frequency(dt, c_omega)?;
    }
    Ok(())
}

fn validate_energy_solve(options: CenterEnergySolveOptions) -> LeibnizResult<()> {
    require_positive_finite(options.initial_guess, "energy_solve.initial_guess")?;
    require_finite_gt(options.expand_factor, 1.0, "energy_solve.expand_factor")?;
    if options.max_expand == 0 {
        return Err(LeibnizError::validation(
            "energy_solve.max_expand must be > 0",
        ));
    }
    require_positive_finite(options.xtol, "energy_solve.xtol")?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::center_manifold::runtime::PreparedCenterManifold,
        math::polynomial::{IndexTables, algebra::C64, ops},
    };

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
    fn incompatible_center_manifold_single_axis_is_rejected_not_rewritten() {
        let mut spec = CenterManifoldMapSpec::new(sample_runtime(), 0.1, CenterSectionCoord::Q3);
        spec.seeding.strategy = CenterManifoldSeedingStrategy::SingleAxis {
            axis: CenterSectionCoord::Q3,
        };
        let error = CenterManifoldMapRequest::from_spec(spec)
            .expect_err("an explicit axis outside the selected section plane must be rejected");

        assert!(matches!(
            error,
            LeibnizError::Validation(message)
                if message
                    == "single-axis seeding coordinate 'q3' is not in the 'q3' section plane; expected 'q2' or 'p2'"
        ));
    }
}
