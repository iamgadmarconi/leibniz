use crate::dynamics::cr3bp::{Cr3bp, Cr3bpVariational};
use crate::dynamics::{Cr3bpScaling, DynamicsModel, propagate_stm};
use crate::errors::{LeibnizError, LeibnizResult};
use crate::events::{SectionHit, SurfaceEvent};
use crate::poincare::singlehit::find_crossing_with_guess;

use super::newton;
use super::operators::{CorrectionOperator, DenseJacobian};
use super::request::Cr3bpPeriodicOrbitCorrectionRequest;
use super::types::{CorrectionResult, Cr3bpPeriodicOrbitFamily};

const X: usize = 0;
const Y: usize = 1;
const Z: usize = 2;
const VX: usize = 3;
const VY: usize = 4;
const VZ: usize = 5;

#[derive(Clone)]
struct FamilyDefinition {
    control_indices: [usize; 2],
    residual_indices: [usize; 2],
    target: [f64; 2],
    surface: SurfaceEvent,
    finite_difference_jacobian: bool,
    extra_jacobian: Option<ExtraJacobianKind>,
}

#[derive(Clone, Copy)]
enum ExtraJacobianKind {
    HaloQuadratic,
}

fn family_definition(family: Cr3bpPeriodicOrbitFamily) -> FamilyDefinition {
    match family {
        Cr3bpPeriodicOrbitFamily::Halo => FamilyDefinition {
            control_indices: [X, VY],
            residual_indices: [VX, VZ],
            target: [0.0, 0.0],
            surface: SurfaceEvent::Plane {
                component: Y,
                value: 0.0,
                direction: None,
            },
            finite_difference_jacobian: false,
            extra_jacobian: Some(ExtraJacobianKind::HaloQuadratic),
        },
        Cr3bpPeriodicOrbitFamily::Lyapunov => FamilyDefinition {
            control_indices: [VY, VZ],
            residual_indices: [VX, Z],
            target: [0.0, 0.0],
            surface: SurfaceEvent::Plane {
                component: Y,
                value: 0.0,
                direction: None,
            },
            finite_difference_jacobian: false,
            extra_jacobian: None,
        },
        Cr3bpPeriodicOrbitFamily::Vertical => FamilyDefinition {
            control_indices: [VZ, VY],
            residual_indices: [VX, Y],
            target: [0.0, 0.0],
            surface: SurfaceEvent::Plane {
                component: Z,
                value: 0.0,
                direction: None,
            },
            finite_difference_jacobian: true,
            extra_jacobian: None,
        },
    }
}

pub(crate) fn correct_periodic_orbit(
    request: &Cr3bpPeriodicOrbitCorrectionRequest,
) -> LeibnizResult<CorrectionResult> {
    let operator = Cr3bpSingleShootingOperator::new(request);
    let solved = newton::solve(
        &operator,
        request.spec.convergence,
        request.spec.line_search,
    )?;
    let corrected_state = operator.reconstruct_state(&solved.params);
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
    mu: f64,
    base_state: [f64; 6],
    family: FamilyDefinition,
    half_period_guess: Option<f64>,
    half_period_window: Option<f64>,
    event_search: crate::poincare::singlehit::SingleHitSearchSpec,
    stm_options: crate::dynamics::StmPropagationOptions,
}

impl Cr3bpSingleShootingOperator {
    fn new(request: &Cr3bpPeriodicOrbitCorrectionRequest) -> Self {
        Self {
            mu: request.spec.mu,
            base_state: request.spec.initial_state,
            family: family_definition(request.spec.family),
            half_period_guess: request.spec.half_period_guess,
            half_period_window: request.spec.half_period_window,
            event_search: request.spec.event_search,
            stm_options: request.spec.stm_options,
        }
    }

    fn compute_hit(&self, state: &[f64]) -> LeibnizResult<SectionHit> {
        let model = Cr3bp::new(self.mu, Option::<Cr3bpScaling>::None);
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
        find_crossing_with_guess(
            &mut rhs,
            state,
            self.family.surface.clone(),
            self.half_period_guess,
            self.half_period_window,
            self.event_search,
        )?
        .ok_or_else(|| {
            LeibnizError::Runtime(
                "failed to locate a CR3BP section crossing during correction".into(),
            )
        })
    }

    fn compute_stm(&self, state: &[f64], time: f64) -> LeibnizResult<Vec<f64>> {
        let dynamics = Cr3bpVariational::new(self.mu);
        Ok(propagate_stm(&dynamics, state, time, self.stm_options)?.stm)
    }

    fn reduced_values(&self, values: &[f64], indices: &[usize; 2]) -> [f64; 2] {
        [values[indices[0]], values[indices[1]]]
    }

    fn analytic_extra_jacobian(&self, event_state: &[f64], phi: &[f64]) -> LeibnizResult<[f64; 4]> {
        match self.family.extra_jacobian {
            Some(ExtraJacobianKind::HaloQuadratic) => {
                halo_quadratic_term(self.mu, event_state, phi)
            }
            None => Ok([0.0; 4]),
        }
    }
}

impl CorrectionOperator for Cr3bpSingleShootingOperator {
    fn initial_guess(&self) -> Vec<f64> {
        self.family
            .control_indices
            .iter()
            .map(|&index| self.base_state[index])
            .collect()
    }

    fn residual(&self, params: &[f64]) -> LeibnizResult<Vec<f64>> {
        let state = self.reconstruct_state(params);
        let hit = self.compute_hit(&state)?;
        let values = self.reduced_values(&hit.state, &self.family.residual_indices);
        Ok(vec![
            values[0] - self.family.target[0],
            values[1] - self.family.target[1],
        ])
    }

    fn analytic_jacobian(&self, params: &[f64]) -> LeibnizResult<Option<DenseJacobian>> {
        if self.family.finite_difference_jacobian {
            return Ok(None);
        }
        let state = self.reconstruct_state(params);
        let hit = self.compute_hit(&state)?;
        let phi = self.compute_stm(&state, hit.time)?;
        let mut values = vec![0.0_f64; 4];
        for row in 0..2 {
            for col in 0..2 {
                let source_row = self.family.residual_indices[row];
                let source_col = self.family.control_indices[col];
                values[row * 2 + col] = phi[source_row * 6 + source_col];
            }
        }
        let extra = self.analytic_extra_jacobian(&hit.state, &phi)?;
        for i in 0..4 {
            values[i] -= extra[i];
        }
        Ok(Some(DenseJacobian {
            rows: 2,
            cols: 2,
            values,
        }))
    }

    fn reconstruct_state(&self, params: &[f64]) -> Vec<f64> {
        let mut state = self.base_state.to_vec();
        for (target_index, value) in self
            .family
            .control_indices
            .iter()
            .zip(params.iter().copied())
        {
            state[*target_index] = value;
        }
        state
    }

    fn event_hit(&self, params: &[f64]) -> LeibnizResult<SectionHit> {
        let state = self.reconstruct_state(params);
        self.compute_hit(&state)
    }
}

fn halo_quadratic_term(mu: f64, event_state: &[f64], phi: &[f64]) -> LeibnizResult<[f64; 4]> {
    if event_state.len() != 6 || phi.len() != 36 {
        return Err(LeibnizError::validation(
            "halo extra Jacobian requires a 6D event state and 6x6 STM",
        ));
    }

    let x = event_state[X];
    let y = event_state[Y];
    let z = event_state[Z];
    let _vx = event_state[VX];
    let mut vy = event_state[VY];
    let _vz = event_state[VZ];
    let mu2 = 1.0 - mu;
    let rho1 = 1.0 / (((x + mu) * (x + mu) + y * y + z * z).powf(1.5));
    let rho2 = 1.0 / (((x - mu2) * (x - mu2) + y * y + z * z).powf(1.5));
    let omega_x = -(mu2 * (x + mu) * rho1) - (mu * (x - mu2) * rho2) + x;
    let ddx = 2.0 * vy + omega_x;
    let ddz = -(mu2 * z * rho1) - (mu * z * rho2);

    if vy.abs() < 1.0e-9 {
        vy = if vy == 0.0 {
            1.0e-9
        } else {
            vy.signum() * 1.0e-9
        };
    }

    let phi_y_x = phi[Y * 6 + X];
    let phi_y_vy = phi[Y * 6 + VY];
    Ok([
        ddx * phi_y_x / vy,
        ddx * phi_y_vy / vy,
        ddz * phi_y_x / vy,
        ddz * phi_y_vy / vy,
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::correctors::request::CorrectionRequest;
    use crate::correctors::service::CorrectionService;
    use crate::correctors::types::Cr3bpPeriodicOrbitCorrectionSpec;

    const EARTH_MOON_MU: f64 = 0.012150585609624;
    const EARTH_MOON_L1_X: f64 = 0.8369151258197125;

    #[test]
    fn vertical_family_uses_finite_difference_jacobian() {
        let family = family_definition(Cr3bpPeriodicOrbitFamily::Vertical);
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
}
