use super::{
    cr3bp_operator::Cr3bpPeriodicOrbitOperator,
    newton,
    operators::{CorrectionOperator, DenseJacobian},
    request::Cr3bpPeriodicOrbitCorrectionRequest,
    types::CorrectionResult,
};
use crate::{dynamics::events::SectionHit, runtime::errors::LeibnizResult};

pub(crate) fn correct_periodic_orbit(
    request: &Cr3bpPeriodicOrbitCorrectionRequest,
) -> LeibnizResult<CorrectionResult> {
    let operator = Cr3bpSingleShootingOperator::new(request)?;
    let solved = newton::solve(
        &operator,
        request.spec.convergence,
        request.spec.line_search,
    )?;
    let corrected_state = operator.reconstruct_state(&solved.params)?;
    let hit = operator.event_hit(&solved.params)?;
    Ok(CorrectionResult {
        corrected_state,
        event_state: hit.state,
        event_time: hit.time,
        half_period: hit.time,
        iterations: solved.iterations,
        residual_norm: solved.residual_norm,
        residual: solved.residual,
    })
}

struct Cr3bpSingleShootingOperator {
    shared: Cr3bpPeriodicOrbitOperator,
}

impl Cr3bpSingleShootingOperator {
    fn new(request: &Cr3bpPeriodicOrbitCorrectionRequest) -> LeibnizResult<Self> {
        Ok(Self {
            shared: Cr3bpPeriodicOrbitOperator::new(request)?,
        })
    }
}

impl CorrectionOperator for Cr3bpSingleShootingOperator {
    fn initial_guess(&self) -> LeibnizResult<Vec<f64>> {
        self.shared
            .family()
            .control_indices
            .iter()
            .map(|&index| {
                self.shared.base_state().get(index).copied().ok_or_else(|| {
                    crate::runtime::errors::LeibnizError::validation(format!(
                        "CR3BP correction control index {index} is out of range"
                    ))
                })
            })
            .collect()
    }

    fn residual(&self, params: &[f64]) -> LeibnizResult<Vec<f64>> {
        let state = self
            .shared
            .reconstruct_state_checked(params, &self.shared.family().control_indices)?;
        self.shared
            .residual_for_state(&state, self.shared.target_jacobi())
    }

    fn analytic_jacobian(&self, params: &[f64]) -> LeibnizResult<Option<DenseJacobian>> {
        let state = self
            .shared
            .reconstruct_state_checked(params, &self.shared.family().control_indices)?;
        self.shared.square_jacobian_for_state(&state)
    }

    fn reconstruct_state(&self, params: &[f64]) -> LeibnizResult<Vec<f64>> {
        self.shared
            .reconstruct_state_checked(params, &self.shared.family().control_indices)
    }

    fn event_hit(&self, params: &[f64]) -> LeibnizResult<SectionHit> {
        let state = self
            .shared
            .reconstruct_state_checked(params, &self.shared.family().control_indices)?;
        self.shared.event_hit_for_state(&state)
    }
}

#[cfg(test)]
mod tests {
    use crate::{
        dynamics::{
            correctors::{
                cr3bp_operator::{VX, VZ, Z, family_definition},
                request::CorrectionRequest,
                service::CorrectionService,
                types::{Cr3bpPeriodicOrbitCorrectionSpec, Cr3bpPeriodicOrbitFamily},
            },
            cr3bp::{
                Cr3bpLibrationPointId, Cr3bpZenith, OrbitFamilySeedRequest,
                families::corrected_initial_condition,
            },
        },
        environment::coordinates::cr3bp::{crtbp_energy, energy_to_jacobi},
    };

    const EARTH_MOON_MU: f64 = 0.012150585609624;
    const EARTH_MOON_L1_X: f64 = 0.8369151258197125;

    fn jacobi_from_state(state: &[f64]) -> f64 {
        let mut full = [0.0; 6];
        full.copy_from_slice(state);
        energy_to_jacobi(crtbp_energy(&full, EARTH_MOON_MU))
    }

    #[test]
    fn vertical_family_uses_finite_difference_jacobian() {
        let family = family_definition(Cr3bpPeriodicOrbitFamily::Vertical, None).unwrap();
        assert!(family.finite_difference_jacobian);
    }

    #[test]
    fn lyapunov_correction_converges_from_simple_l1_seed() {
        let mut spec = Cr3bpPeriodicOrbitCorrectionSpec::lyapunov(
            EARTH_MOON_MU,
            [EARTH_MOON_L1_X + 0.01, 0.0, 0.0, 0.0, -0.12, 0.0],
        );
        spec.half_period_guess = Some(1.5);
        spec.half_period_window = Some(0.6);
        spec.line_search.enabled = false;
        let request = CorrectionRequest::from_spec(
            super::super::types::CorrectionSpec::Cr3bpPeriodicOrbit(spec),
        )
        .unwrap();
        let result = CorrectionService::run(request).unwrap();

        assert!(result.residual_norm < 1.0e-9);
        assert!(result.half_period.is_finite() && result.half_period > 0.0);
        assert!(result.event_state[VX].abs() < 1.0e-8);
        assert!(result.event_state[Z].abs() < 1.0e-8);
    }

    #[test]
    fn halo_correction_converges_from_simple_l1_seed() {
        let spec = Cr3bpPeriodicOrbitCorrectionSpec::halo(
            EARTH_MOON_MU,
            [EARTH_MOON_L1_X + 0.01, 0.0, 0.01, 0.0, 0.0, 0.0],
        );
        let request = CorrectionRequest::from_spec(
            super::super::types::CorrectionSpec::Cr3bpPeriodicOrbit(spec),
        )
        .unwrap();
        let result = CorrectionService::run(request).unwrap();

        assert!(result.residual_norm < 1.0e-9);
        assert!(result.half_period.is_finite() && result.half_period > 0.0);
        assert!(result.event_state[VX].abs() < 1.0e-8);
        assert!(result.event_state[VZ].abs() < 1.0e-8);
    }

    #[test]
    fn halo_correction_can_enforce_target_jacobi() {
        let baseline = corrected_initial_condition(OrbitFamilySeedRequest {
            mu: EARTH_MOON_MU,
            family: Cr3bpPeriodicOrbitFamily::Halo,
            libration_point: Cr3bpLibrationPointId::L1,
            amplitude_x: None,
            amplitude_y: None,
            amplitude_z: Some(0.01),
            zenith: Cr3bpZenith::Northern,
            target_jacobi: None,
        })
        .unwrap();
        let mut spec =
            Cr3bpPeriodicOrbitCorrectionSpec::halo(EARTH_MOON_MU, baseline.initial_state);
        spec.target_jacobi = Some(baseline.jacobi);
        spec.half_period_guess = Some(baseline.half_period);
        spec.half_period_window = Some((0.5 * baseline.half_period).max(0.2));
        let request = CorrectionRequest::from_spec(
            super::super::types::CorrectionSpec::Cr3bpPeriodicOrbit(spec),
        )
        .unwrap();
        let result = CorrectionService::run(request).unwrap();
        assert_eq!(result.residual.len(), 3);
        assert!((jacobi_from_state(&result.corrected_state) - baseline.jacobi).abs() < 1.0e-8);
    }

    #[test]
    fn lyapunov_correction_can_enforce_target_jacobi() {
        let baseline = corrected_initial_condition(OrbitFamilySeedRequest {
            mu: EARTH_MOON_MU,
            family: Cr3bpPeriodicOrbitFamily::Lyapunov,
            libration_point: Cr3bpLibrationPointId::L1,
            amplitude_x: Some(0.01),
            amplitude_y: None,
            amplitude_z: None,
            zenith: Cr3bpZenith::Northern,
            target_jacobi: None,
        })
        .unwrap();
        let mut spec =
            Cr3bpPeriodicOrbitCorrectionSpec::lyapunov(EARTH_MOON_MU, baseline.initial_state);
        spec.target_jacobi = Some(baseline.jacobi);
        spec.half_period_guess = Some(baseline.half_period);
        spec.half_period_window = Some((0.5 * baseline.half_period).max(0.2));
        spec.line_search.enabled = false;
        let request = CorrectionRequest::from_spec(
            super::super::types::CorrectionSpec::Cr3bpPeriodicOrbit(spec),
        )
        .unwrap();
        let result = CorrectionService::run(request).unwrap();
        assert_eq!(result.residual.len(), 3);
        assert!((jacobi_from_state(&result.corrected_state) - baseline.jacobi).abs() < 1.0e-8);
    }

    #[test]
    fn vertical_correction_can_enforce_target_jacobi() {
        let baseline = corrected_initial_condition(OrbitFamilySeedRequest {
            mu: EARTH_MOON_MU,
            family: Cr3bpPeriodicOrbitFamily::Vertical,
            libration_point: Cr3bpLibrationPointId::L1,
            amplitude_x: None,
            amplitude_y: None,
            amplitude_z: Some(0.02),
            zenith: Cr3bpZenith::Northern,
            target_jacobi: None,
        })
        .unwrap();
        let mut spec =
            Cr3bpPeriodicOrbitCorrectionSpec::vertical(EARTH_MOON_MU, baseline.initial_state);
        spec.target_jacobi = Some(baseline.jacobi);
        spec.half_period_guess = Some(baseline.half_period);
        spec.half_period_window = Some((0.5 * baseline.half_period).max(0.2));
        let request = CorrectionRequest::from_spec(
            super::super::types::CorrectionSpec::Cr3bpPeriodicOrbit(spec),
        )
        .unwrap();
        let result = CorrectionService::run(request).unwrap();
        assert_eq!(result.residual.len(), 3);
        assert!((jacobi_from_state(&result.corrected_state) - baseline.jacobi).abs() < 1.0e-8);
    }
}
