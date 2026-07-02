use super::{
    map::{LiftContext, lift_plane_to_center_manifold, poincare_map},
    request::CenterManifoldMapRequest,
    seeding::generate_plane_seeds,
    types::{CenterManifoldMapPoint, CenterManifoldMapResult},
};
use crate::runtime::{
    errors::{LeibnizError, LeibnizResult},
    validation::Validated,
};

pub struct CenterManifoldService;

impl CenterManifoldService {
    pub fn run(
        validated: Validated<CenterManifoldMapRequest>,
    ) -> LeibnizResult<CenterManifoldMapResult> {
        let prepared = Self::prepare(validated)?;
        prepared.run()
    }

    pub fn prepare(
        validated: Validated<CenterManifoldMapRequest>,
    ) -> LeibnizResult<PreparedCenterManifoldMap> {
        let request = validated.into_inner();
        let plane_seeds = generate_plane_seeds(&request)?;
        let initial_states = lift_plane_seeds(&request, &plane_seeds);
        if initial_states.is_empty() {
            return Err(LeibnizError::Runtime(
                "seed strategy produced no valid points inside the Hill boundary".into(),
            ));
        }
        Ok(PreparedCenterManifoldMap {
            request,
            initial_seed_count: initial_states.len(),
            initial_states,
        })
    }
}

pub struct PreparedCenterManifoldMap {
    request: CenterManifoldMapRequest,
    initial_seed_count: usize,
    initial_states: Vec<[f64; 4]>,
}

impl PreparedCenterManifoldMap {
    fn run(self) -> LeibnizResult<CenterManifoldMapResult> {
        let PreparedCenterManifoldMap {
            request,
            initial_seed_count,
            initial_states,
        } = self;
        let labels = request.plane_labels().map(str::to_string);
        let mut points = Vec::new();
        let mut current_states = initial_states;

        for iteration in 0..request.spec.iterations {
            if current_states.is_empty() {
                break;
            }

            let mapped = poincare_map(
                &current_states,
                request.spec.integration.dt,
                request.spec.runtime.system(),
                request.spec.integration.method,
                request.spec.integration.max_steps,
                request.spec.section_coord,
            )?;

            let mut next_states = Vec::new();

            let (plane_i0, plane_i1) = request.spec.section_coord.plane_coords();

            for mapped_state in mapped {
                let Some((state, time)) = mapped_state else {
                    continue;
                };
                next_states.push(state);
                points.push(CenterManifoldMapPoint {
                    plane_point: [state[plane_i0], state[plane_i1]],
                    reduced_state: state,
                    time,
                    iteration: iteration + 1,
                });
            }

            current_states = next_states;
        }

        Ok(CenterManifoldMapResult {
            points,
            labels,
            section_coord: request.spec.section_coord,
            seed_count: initial_seed_count,
            iterations: request.spec.iterations,
        })
    }
}

fn lift_plane_seeds(request: &CenterManifoldMapRequest, plane_seeds: &[[f64; 2]]) -> Vec<[f64; 4]> {
    let solve = request.spec.energy_solve;
    plane_seeds
        .iter()
        .filter_map(|plane| {
            lift_plane_to_center_manifold(&LiftContext {
                plane,
                section_coord: request.spec.section_coord,
                h0: request.spec.energy,
                poly_h: request.spec.runtime.energy_polynomial(),
                tables: request.spec.runtime.tables(),
                initial_guess: solve.initial_guess,
                expand_factor: solve.expand_factor,
                max_expand: solve.max_expand,
                symmetric: solve.symmetric,
                xtol: solve.xtol,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::center_manifold::{
            runtime::PreparedCenterManifold,
            types::{
                CenterManifoldMapSpec, CenterManifoldSeedingOptions, CenterManifoldSeedingStrategy,
                CenterSectionCoord,
            },
        },
        math::polynomial::{IndexTables, algebra::C64, ops},
        runtime::validation::Validatable,
    };

    fn harmonic_runtime() -> PreparedCenterManifold {
        let tables = IndexTables::new(2);
        let q2 = ops::poly_variable(1, 2, &tables);
        let p2 = ops::poly_variable(4, 2, &tables);
        let q3 = ops::poly_variable(2, 2, &tables);
        let p3 = ops::poly_variable(5, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        for poly in [&q2, &p2, &q3, &p3] {
            let sq = ops::power(poly, 2, 2, &tables);
            ops::add_inplace(&mut h, &sq, C64::new(0.5, 0.0), Some(2));
        }

        PreparedCenterManifold::from_poly(h, tables, 1.0e-12).unwrap()
    }

    #[test]
    fn service_runs_short_center_map() {
        let mut spec = CenterManifoldMapSpec::new(harmonic_runtime(), 0.5, CenterSectionCoord::Q3);
        spec.iterations = 2;
        spec.seeding = CenterManifoldSeedingOptions {
            strategy: CenterManifoldSeedingStrategy::AxisAligned,
            n_seeds: 6,
        };
        let request = CenterManifoldMapRequest::from_spec(spec).unwrap();
        let validated = Validatable::validate(request).unwrap();
        let result = CenterManifoldService::run(validated).unwrap();

        assert_eq!(result.labels, ["q2".to_string(), "p2".to_string()]);
        assert!(result.seed_count > 0);
        assert!(!result.points.is_empty());
        assert!(result.points.iter().all(|point| point.time > 0.0));
        assert!(result.points.iter().all(|point| point.iteration <= 2));
    }
}
