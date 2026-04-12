use std::time::{SystemTime, UNIX_EPOCH};

use super::{
    map::{find_turning_point, lift_plane_to_center_manifold},
    request::{CenterManifoldMapRequest, ResolvedSeedingStrategy},
    types::CenterSectionCoord,
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub(crate) fn generate_plane_seeds(
    request: &CenterManifoldMapRequest,
) -> LeibnizResult<Vec<[f64; 2]>> {
    let limits = hill_boundary_limits(request)?;
    let seeds = match request.seeding_strategy {
        ResolvedSeedingStrategy::SingleAxis { axis } => generate_single_axis(request, limits, axis),
        ResolvedSeedingStrategy::AxisAligned => generate_axis_aligned(request, limits),
        ResolvedSeedingStrategy::LevelSets => generate_level_sets(request, limits),
        ResolvedSeedingStrategy::Radial => generate_radial(request, limits),
        ResolvedSeedingStrategy::Random { seed } => generate_random(request, limits, seed),
    };
    Ok(seeds)
}

fn hill_boundary_limits(request: &CenterManifoldMapRequest) -> LeibnizResult<[f64; 2]> {
    let axes = request.spec.section_coord.plane_axes();
    let poly_h = request.spec.runtime.energy_polynomial();
    let tables = request.spec.runtime.tables();
    let solve = request.spec.energy_solve;
    let limit0 = find_turning_point(
        axes[0],
        request.spec.energy,
        poly_h,
        tables,
        solve.initial_guess,
        solve.expand_factor,
        solve.max_expand,
        solve.symmetric,
        solve.xtol,
    )
    .ok_or_else(|| {
        LeibnizError::Runtime("failed to determine the first Hill-boundary limit".into())
    })?;
    let limit1 = find_turning_point(
        axes[1],
        request.spec.energy,
        poly_h,
        tables,
        solve.initial_guess,
        solve.expand_factor,
        solve.max_expand,
        solve.symmetric,
        solve.xtol,
    )
    .ok_or_else(|| {
        LeibnizError::Runtime("failed to determine the second Hill-boundary limit".into())
    })?;
    Ok([limit0, limit1])
}

fn generate_single_axis(
    request: &CenterManifoldMapRequest,
    limits: [f64; 2],
    axis: CenterSectionCoord,
) -> Vec<[f64; 2]> {
    let axes = request.spec.section_coord.plane_axes();
    let axis_index = usize::from(axis == axes[1]);
    let values = linspace(
        -0.9 * limits[axis_index],
        0.9 * limits[axis_index],
        request.spec.seeding.n_seeds,
    );

    let mut seeds = Vec::new();
    for value in values {
        let mut plane = [0.0_f64; 2];
        plane[axis_index] = value;
        if validate_plane_seed(plane, request) {
            seeds.push(plane);
        }
    }
    seeds
}

fn generate_axis_aligned(request: &CenterManifoldMapRequest, limits: [f64; 2]) -> Vec<[f64; 2]> {
    let seeds_per_axis = (request.spec.seeding.n_seeds / 2).max(1);
    let mut seeds = Vec::new();

    for value in linspace(-0.9 * limits[0], 0.9 * limits[0], seeds_per_axis) {
        let plane = [value, 0.0];
        if validate_plane_seed(plane, request) {
            seeds.push(plane);
        }
    }
    for value in linspace(-0.9 * limits[1], 0.9 * limits[1], seeds_per_axis) {
        let plane = [0.0, value];
        if validate_plane_seed(plane, request) {
            seeds.push(plane);
        }
    }

    seeds.truncate(request.spec.seeding.n_seeds);
    seeds
}

fn generate_level_sets(request: &CenterManifoldMapRequest, limits: [f64; 2]) -> Vec<[f64; 2]> {
    let n_levels = ((request.spec.seeding.n_seeds as f64).sqrt() as usize).max(2);
    let seeds_per_level = (request.spec.seeding.n_seeds / (2 * n_levels)).max(1);
    let mut seeds = Vec::new();

    for axis in 0..2 {
        let other_axis = 1 - axis;
        let mut level_vals = linspace(
            -0.7 * limits[other_axis],
            0.7 * limits[other_axis],
            n_levels + 2,
        );
        if level_vals.len() > 2 {
            level_vals.remove(0);
            level_vals.pop();
        }

        for level in level_vals {
            if level.abs() < 0.05 * limits[other_axis] {
                continue;
            }
            let varying = linspace(-0.8 * limits[axis], 0.8 * limits[axis], seeds_per_level);
            for value in varying {
                let mut plane = [0.0_f64; 2];
                plane[axis] = value;
                plane[other_axis] = level;
                if validate_plane_seed(plane, request) {
                    seeds.push(plane);
                }
            }
        }
    }

    seeds
}

fn generate_radial(request: &CenterManifoldMapRequest, limits: [f64; 2]) -> Vec<[f64; 2]> {
    let max_radius = 0.8 * limits[0].min(limits[1]);
    let n_radial = (((request.spec.seeding.n_seeds as f64) / (2.0 * std::f64::consts::PI)).sqrt()
        as usize)
        .max(1);
    let n_angular = (request.spec.seeding.n_seeds / n_radial).max(4);
    let mut seeds = Vec::new();

    for i in 0..n_radial {
        let r = ((i + 1) as f64 / n_radial as f64) * max_radius;
        for j in 0..n_angular {
            let theta = 2.0 * std::f64::consts::PI * j as f64 / n_angular as f64;
            let plane = [r * theta.cos(), r * theta.sin()];
            if plane[0].abs() >= limits[0] || plane[1].abs() >= limits[1] {
                continue;
            }
            if validate_plane_seed(plane, request) {
                seeds.push(plane);
            }
            if seeds.len() >= request.spec.seeding.n_seeds {
                return seeds;
            }
        }
    }

    seeds
}

fn generate_random(
    request: &CenterManifoldMapRequest,
    limits: [f64; 2],
    seed: Option<u64>,
) -> Vec<[f64; 2]> {
    let mut rng = SimpleRng::new(seed.unwrap_or_else(seed_from_clock));
    let mut seeds = Vec::new();
    let max_attempts = request.spec.seeding.n_seeds * 10;
    let x_range = (-0.9 * limits[0], 0.9 * limits[0]);
    let y_range = (-0.9 * limits[1], 0.9 * limits[1]);

    for _ in 0..max_attempts {
        if seeds.len() >= request.spec.seeding.n_seeds {
            break;
        }
        let plane = [
            rng.uniform(x_range.0, x_range.1),
            rng.uniform(y_range.0, y_range.1),
        ];
        if validate_plane_seed(plane, request) {
            seeds.push(plane);
        }
    }

    seeds
}

fn validate_plane_seed(plane: [f64; 2], request: &CenterManifoldMapRequest) -> bool {
    let solve = request.spec.energy_solve;
    lift_plane_to_center_manifold(
        plane,
        request.spec.section_coord,
        request.spec.energy,
        request.spec.runtime.energy_polynomial(),
        request.spec.runtime.tables(),
        solve.initial_guess,
        solve.expand_factor,
        solve.max_expand,
        solve.symmetric,
        solve.xtol,
    )
    .is_some()
}

fn linspace(start: f64, end: f64, count: usize) -> Vec<f64> {
    if count <= 1 {
        return vec![start];
    }
    let step = (end - start) / (count as f64 - 1.0);
    (0..count)
        .map(|index| start + step * index as f64)
        .collect()
}

fn seed_from_clock() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|duration| duration.as_nanos() as u64)
        .unwrap_or(0x9E37_79B9_7F4A_7C15)
}

#[derive(Debug, Clone, Copy)]
struct SimpleRng {
    state: u64,
}

impl SimpleRng {
    fn new(seed: u64) -> Self {
        let state = if seed == 0 {
            0xA076_1D64_78BD_642F
        } else {
            seed
        };
        Self { state }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn next_f64(&mut self) -> f64 {
        let bits = self.next_u64() >> 11;
        bits as f64 / ((1_u64 << 53) as f64)
    }

    fn uniform(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.next_f64()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::center_manifold::{
            runtime::PreparedCenterManifold,
            types::{
                CenterManifoldMapSpec, CenterManifoldSeedingOptions, CenterManifoldSeedingStrategy,
            },
        },
        math::polynomial::{IndexTables, algebra::C64, ops},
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

    fn build_request(strategy: CenterManifoldSeedingStrategy) -> CenterManifoldMapRequest {
        let mut spec = CenterManifoldMapSpec::new(harmonic_runtime(), 0.5, CenterSectionCoord::Q3);
        spec.seeding = CenterManifoldSeedingOptions {
            strategy,
            n_seeds: 8,
        };
        CenterManifoldMapRequest::from_spec(spec).unwrap()
    }

    #[test]
    fn all_seeding_strategies_generate_valid_plane_points() {
        let strategies = [
            CenterManifoldSeedingStrategy::SingleAxis {
                axis: CenterSectionCoord::Q2,
            },
            CenterManifoldSeedingStrategy::AxisAligned,
            CenterManifoldSeedingStrategy::LevelSets,
            CenterManifoldSeedingStrategy::Radial,
            CenterManifoldSeedingStrategy::Random { seed: Some(42) },
        ];

        for strategy in strategies {
            let request = build_request(strategy);
            let seeds = generate_plane_seeds(&request).unwrap();
            assert!(!seeds.is_empty());
            assert!(seeds.len() <= request.spec.seeding.n_seeds);
        }
    }
}
