use super::equilibria::{Cr3bpLibrationPointId, point_data};
use crate::{
    dynamics::center_manifold::runtime::PreparedCenterManifold,
    runtime::errors::LeibnizResult,
    dynamics::hamiltonian::{
        center::{lie_expansion, lie_transform_center},
        construction::{build_hamiltonian_collinear, build_hamiltonian_triangular},
        point::LibrationPoint,
        transforms::{
            poly_local_to_real_modal, restrict_to_center_manifold, substitute_complex,
            substitute_real,
        },
    },
    math::polynomial::{IndexTables, Poly},
};

#[derive(Debug, Clone)]
pub struct PreparedCr3bpCenterManifold {
    pub runtime: PreparedCenterManifold,
    pub energy_polynomial: Poly,
    pub generating_functions: Vec<Poly>,
}

pub(crate) fn prepare_center_manifold_runtime(
    mu: f64,
    libration_point: Cr3bpLibrationPointId,
    degree: usize,
) -> LeibnizResult<PreparedCr3bpCenterManifold> {
    let point = point_data(mu, libration_point, degree)?;
    let tables = IndexTables::new(degree);
    let tol = 1.0e-12;
    let local = match &point {
        LibrationPoint::Collinear(data) => build_hamiltonian_collinear(data, degree),
        LibrationPoint::Triangular(data) => build_hamiltonian_triangular(data, degree),
    };
    let real_modal = poly_local_to_real_modal(&point, &local, degree, tol, &tables);
    let complex_modal = substitute_complex(&real_modal, degree, tol, point.mix_pairs(), &tables);
    let (complex_partial, generating_poly, _) =
        lie_transform_center(&point, &complex_modal, degree, tol, &tables);
    let complex_center = restrict_to_center_manifold(&point, &complex_partial, tol, &tables);
    let real_center = substitute_real(&complex_center, degree, tol, point.mix_pairs(), &tables);
    let runtime = PreparedCenterManifold::from_poly(real_center.clone(), tables, tol)?;
    let generating_functions =
        lie_expansion(&generating_poly, degree, false, true, tol, runtime.tables());
    Ok(PreparedCr3bpCenterManifold {
        runtime,
        energy_polynomial: real_center,
        generating_functions,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU: f64 = 0.012150585609624;

    #[test]
    fn center_manifold_runtime_builds_for_earth_moon_l1() {
        let prepared = prepare_center_manifold_runtime(MU, Cr3bpLibrationPointId::L1, 4).unwrap();
        assert_eq!(prepared.runtime.tables().max_deg, 4);
    }
}
