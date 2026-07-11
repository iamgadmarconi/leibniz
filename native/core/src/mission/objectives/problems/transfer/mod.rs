/// Transfer problem implementations: analytical Hohmann/bi-elliptic and
/// Lambert-based transfers.
///
/// These solvers derive delta-v in the actual inertial frame by:
/// 1. Using vis-viva to get the scalar magnitude at each burn point.
/// 2. Propagating to each burn epoch to get the local velocity direction.
/// 3. Projecting the magnitude along that direction.
mod burns;
mod capture;
mod lambert;
pub(crate) mod nbody;

// Re-export internal helpers for the objective planner.
pub(crate) use burns::{
    solve_bielliptic, solve_circularize, solve_escape, solve_hohmann, solve_match_plane,
    solve_tangential_burn,
};
pub(crate) use capture::{
    solve_capture_and_circularize, solve_hyperbolic_capture, solve_multi_burn_insertion,
};
pub(crate) use lambert::{
    BallisticWorkReceipt, resolve_ballistic_handoff, solve_ballistic_periapsis_candidates,
    solve_lambert_arc,
};

use super::targeting::bplane_from_state;
// ---------------------------------------------------------------------------
// Shared private helpers (used across sub-modules)
// ---------------------------------------------------------------------------
use crate::{
    dynamics::{
        correctors::{
            newton::{self, NewtonSolveResult},
            operators::CorrectionOperator,
            types::{ConvergenceOptions, LineSearchOptions},
        },
        maneuvers::types::{BurnFrame, ImpulsiveBurnSpec},
    },
    math::numerics::math::{add3, norm3, scale3},
    mission::objectives::types::{BPlaneInfo, OrbitalElement, TransferMetadata},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Run a differential correction and accept only a finite, converged velocity.
///
/// N-body solvers share this gate so a failed or malformed correction can
/// never be reinterpreted as permission to use the analytical seed velocity.
pub(super) fn solve_corrected_velocity<O: CorrectionOperator>(
    operator: &O,
    convergence: ConvergenceOptions,
    line_search: LineSearchOptions,
    operation: &str,
) -> LeibnizResult<[f64; 3]> {
    let result = newton::solve(operator, convergence, line_search)?;
    validated_corrected_velocity(&result, convergence.tol, operation)
}

fn validated_corrected_velocity(
    result: &NewtonSolveResult,
    tolerance: f64,
    operation: &str,
) -> LeibnizResult<[f64; 3]> {
    if !tolerance.is_finite() || tolerance <= 0.0 {
        return Err(LeibnizError::runtime(format!(
            "{operation} correction has invalid convergence tolerance {tolerance}"
        )));
    }
    if !result.residual_norm.is_finite() || result.residual_norm >= tolerance {
        return Err(LeibnizError::runtime(format!(
            "{operation} correction did not satisfy tolerance: residual {} >= {tolerance}",
            result.residual_norm
        )));
    }
    let params = result.params.get(..3).ok_or_else(|| {
        LeibnizError::runtime(format!(
            "{operation} correction returned {} parameters; expected at least 3",
            result.params.len()
        ))
    })?;
    if params.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::runtime(format!(
            "{operation} correction returned a non-finite velocity"
        )));
    }
    Ok([params[0], params[1], params[2]])
}

/// Build a tangential burn in the actual inertial frame.
/// `dv_mag` is signed: positive = prograde, negative = retrograde.
pub(super) fn tangential_burn(v: [f64; 3], dv_mag: f64) -> LeibnizResult<[f64; 3]> {
    let v_norm = norm3(v);
    if !v_norm.is_finite() || v_norm < 1.0e-15 {
        return Err(LeibnizError::validation(
            "tangential burn requires a finite non-zero velocity",
        ));
    }
    if !dv_mag.is_finite() {
        return Err(LeibnizError::validation(
            "tangential burn magnitude must be finite",
        ));
    }
    Ok(scale3(v, dv_mag / v_norm))
}

/// Compute DLA and RLA from a v-infinity vector.
pub(super) fn dla_rla(v_inf: [f64; 3]) -> (Option<f64>, Option<f64>) {
    let mag = norm3(v_inf);
    if mag > 1.0e-12 {
        (
            Some((v_inf[2] / mag).clamp(-1.0, 1.0).asin()),
            Some(v_inf[1].atan2(v_inf[0])),
        )
    } else {
        (None, None)
    }
}

/// Build departure metadata for a Lambert arc.
pub(super) fn lambert_departure_metadata(
    v_inf_dep: [f64; 3],
    v_inf_arr: Option<[f64; 3]>,
) -> TransferMetadata {
    let v_inf_dep_mag = norm3(v_inf_dep);
    let (dla, rla) = dla_rla(v_inf_dep);
    TransferMetadata {
        v_inf_departure: Some(v_inf_dep),
        v_inf_arrival: v_inf_arr,
        c3_departure: Some(v_inf_dep_mag * v_inf_dep_mag),
        v_inf_arrival_mag: v_inf_arr.map(norm3),
        dla,
        rla,
        ..Default::default()
    }
}

/// Build arrival metadata from a hyperbolic approach state.
///
/// The B-plane solution is the authority for both the coordinates and the
/// incoming asymptotic velocity. Non-hyperbolic or degenerate geometry is an
/// error, never absent metadata.
pub(super) fn arrival_metadata(
    r: [f64; 3],
    v: [f64; 3],
    mu: f64,
) -> LeibnizResult<TransferMetadata> {
    let (bp, v_inf_arr) = bplane_from_state(r, v, mu)?;
    let v_inf_mag = norm3(v_inf_arr);
    Ok(TransferMetadata {
        v_inf_arrival: Some(v_inf_arr),
        v_inf_arrival_mag: Some(v_inf_mag),
        b_plane: Some(BPlaneInfo {
            b_t: bp.b_t,
            b_r: bp.b_r,
            b_mag: bp.b_mag,
            theta: bp.beta,
        }),
        ..Default::default()
    })
}

/// Extract capture SMA from element targets, falling back to a default radius.
///
/// Looks for `SemiMajorAxis` first; if absent, derives SMA from `Eccentricity`
/// via `a = r_peri / (1 - e)`. Returns `r_peri_default` (circular at periapsis)
/// when neither is specified.
pub(super) fn capture_sma_from_targets(
    targets: &[crate::mission::objectives::types::ElementTarget],
    r_peri: f64,
) -> LeibnizResult<f64> {
    let target_sma = targets
        .iter()
        .find_map(|t| (t.element == OrbitalElement::SemiMajorAxis).then_some(t.value));
    let target_ecc = targets
        .iter()
        .find_map(|t| (t.element == OrbitalElement::Eccentricity).then_some(t.value));

    match (target_sma, target_ecc) {
        (Some(a), _) => Ok(a),
        (None, Some(e)) => {
            if e >= 1.0 {
                return Err(LeibnizError::validation(
                    "capture eccentricity must be < 1.0 for a bound orbit",
                ));
            }
            Ok(r_peri / (1.0 - e))
        }
        _ => Ok(r_peri),
    }
}

/// Compute the capture burn (vis-viva) and VNB burn spec at periapsis.
///
/// Returns `(burns, dv_magnitude, v_post_burn)` where burns is empty if
/// the required Δv is negligible.
pub(super) fn build_capture_burn(
    r_peri: [f64; 3],
    v_peri: [f64; 3],
    peri_epoch: f64,
    a_capture: f64,
    mu: f64,
) -> LeibnizResult<(Box<[ImpulsiveBurnSpec]>, f64, [f64; 3])> {
    let r_peri_mag = norm3(r_peri);
    let v_peri_mag = norm3(v_peri);

    let v_capture_sq = mu * (2.0 / r_peri_mag - 1.0 / a_capture);
    if v_capture_sq < 0.0 {
        return Err(LeibnizError::validation(format!(
            "capture SMA {a_capture:.1} km unreachable at periapsis r = {r_peri_mag:.1} km"
        )));
    }
    let v_capture = v_capture_sq.sqrt();
    let dv_mag = v_capture - v_peri_mag;
    let dv_abs = dv_mag.abs();

    let burns = if dv_abs > 1.0e-10 {
        vec![ImpulsiveBurnSpec::with_frame(
            peri_epoch,
            [dv_mag, 0.0, 0.0],
            BurnFrame::Vnb,
        )]
        .into_boxed_slice()
    } else {
        Vec::new().into_boxed_slice()
    };

    let dv_inertial = tangential_burn(v_peri, dv_mag)?;
    let v_post = add3(v_peri, dv_inertial);

    Ok((burns, dv_abs, v_post))
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        dynamics::{
            correctors::types::{ConvergenceOptions, LineSearchOptions},
            dynamics::{
                NBodyEphemerisData,
                providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
            },
            events::SectionHit,
            integrators::IntegratorMethod,
            transfers::kepler::{ic2par_true_anomaly, propagate_kep},
        },
        environment::bodies::BodyRegistry,
        math::numerics::math::{
            add3, cross3, join_state, norm3, normalize3, scale3, split_pos_vel, sub3,
        },
        mission::{
            objectives::{
                problems::targeting::bplane_from_state,
                types::{
                    BPlaneInfo, BallisticEncounterIntent, ElementTarget, EncounterTarget,
                    OrbitalElement, PreparedPlanningContext, SelectedBallisticEncounter,
                    SelectedEncounter, TransferMetadata,
                },
            },
            recipes::types::{BallisticEncounterCompletion, RecipeStep, StepKind},
        },
        runtime::units::GravitationalParameterKm3S2,
    };

    const MU_MARS: f64 = 4.282_837_362_069_91e4;
    const MU_SUN: f64 = 1.327_124_400_18e11;

    fn test_integrator() -> crate::dynamics::integrators::IntegratorConfig {
        crate::dynamics::integrators::IntegratorConfig {
            method: IntegratorMethod::Rk45,
            order: 0,
            rtol: 1.0e-12,
            atol: 1.0e-14,
            max_step: 86400.0,
            min_step: 1.0e-6,
            max_steps: 100_000,
        }
    }

    fn erased_environment(mu: f64) -> Arc<dyn EnvironmentQuery> {
        Arc::new(ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: GravitationalParameterKm3S2::new(mu)
                    .expect("test gravitational parameter should be valid"),
            },
            None,
            Vec::new(),
            None,
            None,
            None,
        ))
    }

    fn twobody_ctx(state: [f64; 6], mu: f64) -> PreparedPlanningContext {
        PreparedPlanningContext::new(
            state,
            0.0,
            test_integrator(),
            crate::mission::objectives::types::TimeWindow {
                earliest: 0.0,
                latest: 86_400.0,
            },
            crate::dynamics::dynamics::ModelSpec::TwoBody {
                mu: GravitationalParameterKm3S2::new(mu)
                    .expect("test gravitational parameter should be valid"),
            },
            0.0,
            erased_environment(mu),
        )
        .expect("two-body test context should be internally consistent")
    }

    fn nbody_without_runtime_ctx(
        state: [f64; 6],
        mu: f64,
    ) -> LeibnizResult<PreparedPlanningContext> {
        PreparedPlanningContext::new(
            state,
            0.0,
            test_integrator(),
            crate::mission::objectives::types::TimeWindow {
                earliest: 0.0,
                latest: 86_400.0,
            },
            crate::dynamics::dynamics::ModelSpec::NBody {
                central_mu: mu,
                mus: Vec::new(),
                positions: Arc::<[f64]>::from(Vec::new()),
                velocities: Arc::<[f64]>::from(Vec::new()),
                sample_times: Arc::<[f64]>::from(vec![0.0, 86_400.0]),
            },
            0.0,
            erased_environment(mu),
        )
    }

    fn nbody_runtime_ctx(state: [f64; 6], mu: f64) -> PreparedPlanningContext {
        let sample_times = Arc::<[f64]>::from(vec![0.0, 86_400.0]);
        let environment = ResolvedEnvironment::new(
            ResolvedDynamicsData::NBody(NBodyEphemerisData {
                reference_frame: crate::environment::frames::Frame::body_j2000("mars"),
                central_mu: mu,
                third_body_mus: Vec::new(),
                third_body_positions_flat: Arc::<[f64]>::from(Vec::new()),
                third_body_velocities_flat: Arc::<[f64]>::from(Vec::new()),
                sample_times_rel: sample_times.clone(),
                n_third_bodies: 0,
                all_positions_flat: vec![0.0; 6],
                all_velocities_flat: vec![0.0; 6],
                all_n_bodies: 1,
                body_ids: vec![crate::environment::bodies::BodyRegistryKey::from_static(
                    "mars",
                )],
                body_radii: vec![3_396.2],
                soi_radii: vec![None],
                sun_body_index: None,
                central_body_index: Some(0),
            }),
            Some(
                BodyRegistry::default_solar_system()
                    .get("mars")
                    .expect("Mars should exist in the default catalog")
                    .clone(),
            ),
            Vec::new(),
            None,
            None,
            None,
        );
        PreparedPlanningContext::new(
            state,
            0.0,
            test_integrator(),
            crate::mission::objectives::types::TimeWindow {
                earliest: 0.0,
                latest: 86_400.0,
            },
            crate::dynamics::dynamics::ModelSpec::NBody {
                central_mu: mu,
                mus: Vec::new(),
                positions: Arc::<[f64]>::from(Vec::new()),
                velocities: Arc::<[f64]>::from(Vec::new()),
                sample_times,
            },
            0.0,
            Arc::new(environment),
        )
        .expect("n-body test context should be internally consistent")
    }

    struct FailingCorrection;

    impl CorrectionOperator for FailingCorrection {
        fn initial_guess(&self) -> LeibnizResult<Vec<f64>> {
            Ok(vec![1.0, 2.0, 3.0])
        }

        fn residual(&self, _params: &[f64]) -> LeibnizResult<Vec<f64>> {
            Err(LeibnizError::runtime("forced correction failure"))
        }

        fn reconstruct_state(&self, params: &[f64]) -> LeibnizResult<Vec<f64>> {
            Ok(params.to_vec())
        }

        fn event_hit(&self, _params: &[f64]) -> LeibnizResult<SectionHit> {
            Err(LeibnizError::runtime("unused correction event"))
        }
    }

    // -----------------------------------------------------------------------
    // N-body physics selection
    // -----------------------------------------------------------------------

    #[test]
    fn planning_context_rejects_nbody_model_without_nbody_runtime() {
        let radius = 7_000.0;
        let speed = (MU_MARS / radius).sqrt();
        let error =
            nbody_without_runtime_ctx(join_state([radius, 0.0, 0.0], [0.0, speed, 0.0]), MU_MARS)
                .expect_err("missing n-body runtime must abort context preparation");

        assert!(error.to_string().contains("n-body planning model"));
    }

    #[test]
    fn planning_context_rejects_nbody_capture_without_nbody_runtime() {
        let state = join_state([10_000.0, 0.0, 0.0], [-1.0, 3.0, 0.0]);
        let error = nbody_without_runtime_ctx(state, MU_MARS)
            .expect_err("capture must not prepare mismatched dynamics");

        assert!(error.to_string().contains("n-body planning model"));
    }

    #[test]
    fn nbody_model_construction_error_is_propagated() {
        let ctx = nbody_runtime_ctx([7_000.0, 0.0, 0.0, 0.0, 2.0, 0.0], MU_MARS);

        let error = nbody::require_nbody_model(&ctx, 10.0, 10.0, "test objective")
            .expect_err("invalid model interval must be propagated");

        assert!(error.to_string().contains("finite and increasing"));
    }

    #[test]
    fn nbody_model_rejects_partial_ephemeris_coverage() {
        let ctx = nbody_runtime_ctx([7_000.0, 0.0, 0.0, 0.0, 2.0, 0.0], MU_MARS);

        let error = nbody::require_nbody_model(&ctx, 0.0, 90_000.0, "test objective")
            .expect_err("partial ephemeris coverage must not be extrapolated");

        assert!(error.to_string().contains("entire requested interval"));
    }

    #[test]
    fn correction_solver_error_is_propagated_instead_of_using_seed() {
        let error = solve_corrected_velocity(
            &FailingCorrection,
            ConvergenceOptions {
                max_attempts: 1,
                tol: 1.0,
                max_delta: None,
                fd_step: 1.0e-5,
            },
            LineSearchOptions::default(),
            "n-body capture",
        )
        .expect_err("correction failure must abort the objective");

        assert!(error.to_string().contains("forced correction failure"));
    }

    #[test]
    fn correction_gate_rejects_nonconverged_result_instead_of_using_seed() {
        let result = NewtonSolveResult {
            params: vec![1.0, 2.0, 3.0],
            iterations: 3,
            residual_norm: 1.0,
            residual: vec![1.0],
        };

        let error = validated_corrected_velocity(&result, 1.0, "n-body capture")
            .expect_err("nonconverged correction must abort the objective");

        assert!(error.to_string().contains("did not satisfy tolerance"));
    }

    #[test]
    fn correction_gate_rejects_short_velocity_result() {
        let result = NewtonSolveResult {
            params: vec![1.0, 2.0],
            iterations: 1,
            residual_norm: 0.1,
            residual: vec![0.1],
        };

        let error = validated_corrected_velocity(&result, 1.0, "n-body Lambert arc")
            .expect_err("short corrected velocity must abort the objective");

        assert!(error.to_string().contains("expected at least 3"));
    }

    #[test]
    fn correction_gate_rejects_nonfinite_velocity_result() {
        let result = NewtonSolveResult {
            params: vec![1.0, f64::NAN, 3.0],
            iterations: 1,
            residual_norm: 0.1,
            residual: vec![0.1],
        };

        let error = validated_corrected_velocity(&result, 1.0, "n-body Lambert arc")
            .expect_err("non-finite corrected velocity must abort the objective");

        assert!(error.to_string().contains("non-finite velocity"));
    }

    #[test]
    fn two_body_coast_remains_explicit_kepler_propagation() {
        let radius = 7_000.0;
        let velocity = [0.0, (MU_MARS / radius).sqrt(), 0.0];
        let position = [radius, 0.0, 0.0];
        let ctx = twobody_ctx(join_state(position, velocity), MU_MARS);
        let dt = 1_000.0;
        let expected = propagate_kep(position, velocity, dt, MU_MARS).unwrap();

        let actual = nbody::propagate_coast(position, velocity, dt, &ctx, ctx.epoch)
            .expect("two-body coast should remain available");

        assert_eq!(actual, expected);
    }

    // -----------------------------------------------------------------------
    // solve_escape
    // -----------------------------------------------------------------------

    #[test]
    fn escape_tangential_at_periapsis() {
        // Circular orbit at 200 km above Mars, escape with C3 = 9 km²/s²
        let r_park = 3596.2; // Mars radius + 200 km
        let v_circ = (MU_MARS / r_park).sqrt();
        let state = join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);
        let c3 = 9.0;

        let result = solve_escape(&ctx, c3, None).unwrap();

        // Expected: dv = sqrt(2*mu/r + C3) - v_circ
        let v_needed = (2.0 * MU_MARS / r_park + c3).sqrt();
        let expected_dv = v_needed - v_circ;

        assert!(
            (result.delta_v - expected_dv).abs() < 1.0e-6,
            "escape dv={:.6}, expected={:.6}",
            result.delta_v,
            expected_dv,
        );
        let burns = result.plan.impulsive_burns().collect::<Vec<_>>();
        assert_eq!(burns.len(), 1);
        assert_eq!(burns[0].frame.basis, BurnFrame::Vnb);
    }

    #[test]
    fn escape_accepts_zero_c3_under_explicit_tangential_policy() {
        let r_park = 3_596.2;
        let v_circ = (MU_MARS / r_park).sqrt();
        let ctx = twobody_ctx(join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]), MU_MARS);

        let result = solve_escape(&ctx, 0.0, None).unwrap();

        assert_eq!(
            result.metadata.and_then(|metadata| metadata.e_departure),
            Some(1.0)
        );
    }

    #[test]
    fn escape_rejects_nonfinite_or_negative_c3_before_maneuver() {
        let r_park = 3_596.2;
        let v_circ = (MU_MARS / r_park).sqrt();
        let ctx = twobody_ctx(join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]), MU_MARS);

        for c3 in [-1.0, f64::NAN, f64::INFINITY] {
            let error = solve_escape(&ctx, c3, None)
                .expect_err("invalid C3 must not produce an escape maneuver");
            assert_eq!(
                error.to_string(),
                "validation: escape C3 must be finite and nonnegative"
            );
        }
    }

    #[test]
    fn escape_rejects_zero_or_nonfinite_requested_asymptote() {
        let r_park = 3_596.2;
        let v_circ = (MU_MARS / r_park).sqrt();
        let ctx = twobody_ctx(join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]), MU_MARS);

        for direction in [[0.0; 3], [f64::NAN, 1.0, 0.0]] {
            let error = solve_escape(&ctx, 9.0, Some(direction))
                .expect_err("invalid asymptote must not produce an escape maneuver");
            assert_eq!(
                error.to_string(),
                "validation: escape asymptote direction must be finite and non-zero"
            );
        }
    }

    #[test]
    fn escape_rejects_parallel_incompatible_asymptote_instead_of_tangential_fallback() {
        let r_park = 3_596.2;
        let v_circ = (MU_MARS / r_park).sqrt();
        let ctx = twobody_ctx(join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]), MU_MARS);

        let error = solve_escape(&ctx, 9.0, Some([0.0, 1.0, 0.0]))
            .expect_err("a parallel requested asymptote must fail loud");

        assert!(
            error
                .to_string()
                .contains("incompatible with the periapsis")
        );
    }

    #[test]
    fn escape_rejects_zero_angular_momentum_before_periapsis_search() {
        let state = join_state([3_596.2, 0.0, 0.0], [-1.0, 0.0, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);

        let error = solve_escape(&ctx, 9.0, None)
            .expect_err("a radial state cannot define an escape burn basis");

        assert_eq!(
            error.to_string(),
            "validation: escape requires finite non-zero angular momentum"
        );
    }

    #[test]
    fn escape_asymptote_burns_match_final_state() {
        // Circular orbit, escape with asymptote direction
        let r_park = 3596.2;
        let v_circ = (MU_MARS / r_park).sqrt();
        let state = join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);
        let c3 = 9.0;
        let eccentricity = 1.0 + r_park * c3 / MU_MARS;
        let radial_projection = -1.0 / eccentricity;
        let transverse_projection = (1.0 - radial_projection * radial_projection).sqrt();
        let transverse_hat = normalize3([0.0, 1.0, 0.3]).unwrap();
        let asymptote = [
            radial_projection,
            transverse_projection * transverse_hat[1],
            transverse_projection * transverse_hat[2],
        ];

        let result = solve_escape(&ctx, c3, Some(asymptote)).unwrap();

        let burns = result.plan.impulsive_burns().collect::<Vec<_>>();
        assert_eq!(burns.len(), 1);
        let burn = burns[0];

        // Reconstruct inertial dv from VNB burn components
        let (r_p, v_p) = split_pos_vel(&[r_park, 0.0, 0.0, 0.0, v_circ, 0.0]);
        let v_hat = normalize3(v_p).unwrap();
        let h_vec = cross3(r_p, v_p);
        let n_hat = normalize3(h_vec).unwrap();
        let b_hat = cross3(v_hat, n_hat);
        let dv_reconstructed = [
            burn.delta_v[0] * v_hat[0] + burn.delta_v[1] * n_hat[0] + burn.delta_v[2] * b_hat[0],
            burn.delta_v[0] * v_hat[1] + burn.delta_v[1] * n_hat[1] + burn.delta_v[2] * b_hat[1],
            burn.delta_v[0] * v_hat[2] + burn.delta_v[1] * n_hat[2] + burn.delta_v[2] * b_hat[2],
        ];

        // final_state velocity should equal v_peri + dv_reconstructed
        let v_final_expected = add3(v_p, dv_reconstructed);
        let (_, v_final_actual) = split_pos_vel(&result.final_state);
        let err = norm3(sub3(v_final_actual, v_final_expected));
        assert!(
            err < 1.0e-10,
            "burns/final_state inconsistency: velocity error = {err:.2e} km/s",
        );
    }

    #[test]
    fn escape_requested_asymptote_matches_resulting_hyperbola() {
        let r_park = 3_596.2;
        let v_circ = (MU_MARS / r_park).sqrt();
        let c3 = 9.0;
        let eccentricity = 1.0 + r_park * c3 / MU_MARS;
        let radial_projection = -1.0 / eccentricity;
        let transverse_projection = (1.0 - radial_projection * radial_projection).sqrt();
        let asymptote = [radial_projection, transverse_projection, 0.0];
        let ctx = twobody_ctx(join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]), MU_MARS);

        let result = solve_escape(&ctx, c3, Some(asymptote)).unwrap();
        let (r_post, v_post) = split_pos_vel(&result.final_state);
        let h_hat = normalize3(cross3(r_post, v_post)).expect("escape angular momentum");
        let e_vec = sub3(
            scale3(cross3(v_post, cross3(r_post, v_post)), 1.0 / MU_MARS),
            normalize3(r_post).expect("escape radius"),
        );
        let eccentricity = norm3(e_vec);
        let e_hat = normalize3(e_vec).expect("escape eccentricity vector");
        let p_hat = cross3(h_hat, e_hat);
        let cos_nu_inf = -1.0 / eccentricity;
        let sin_nu_inf = (1.0 - cos_nu_inf * cos_nu_inf).sqrt();
        let actual_outgoing_v_inf = scale3(
            add3(scale3(e_hat, cos_nu_inf), scale3(p_hat, sin_nu_inf)),
            c3.sqrt(),
        );
        let expected_outgoing_v_inf = scale3(asymptote, c3.sqrt());

        assert!(
            norm3(sub3(actual_outgoing_v_inf, expected_outgoing_v_inf)) < 1.0e-10,
            "resulting hyperbola does not match the requested outbound asymptote"
        );
    }

    // -----------------------------------------------------------------------
    // Arrival metadata
    // -----------------------------------------------------------------------

    #[test]
    fn arrival_metadata_exactly_matches_authoritative_bplane_solution() {
        let v_inf = 3.0;
        let r_peri = 3_600.0;
        let v_peri = (v_inf * v_inf + 2.0 * MU_MARS / r_peri).sqrt();
        let position = [r_peri, 0.0, 0.0];
        let velocity = [0.0, v_peri, 0.0];
        let (b_plane, v_inf_arrival) = bplane_from_state(position, velocity, MU_MARS).unwrap();
        let expected = TransferMetadata {
            v_inf_arrival: Some(v_inf_arrival),
            v_inf_arrival_mag: Some(norm3(v_inf_arrival)),
            b_plane: Some(BPlaneInfo {
                b_t: b_plane.b_t,
                b_r: b_plane.b_r,
                b_mag: b_plane.b_mag,
                theta: b_plane.beta,
            }),
            ..Default::default()
        };

        let actual = arrival_metadata(position, velocity, MU_MARS).unwrap();

        assert_eq!(actual, expected);
    }

    #[test]
    fn capture_callers_propagate_arrival_geometry_failure_without_plan() {
        let radius = 3_600.0;
        let circular_velocity = (MU_MARS / radius).sqrt();
        let ctx = twobody_ctx(
            join_state([radius, 0.0, 0.0], [0.0, circular_velocity, 0.0]),
            MU_MARS,
        );
        let targets = vec![ElementTarget {
            element: OrbitalElement::SemiMajorAxis,
            value: 10_000.0,
        }];

        let direct = solve_hyperbolic_capture(&ctx, &targets).unwrap_err();
        let composite = solve_capture_and_circularize(&ctx, &targets, 10_000.0).unwrap_err();
        let multi_burn = solve_multi_burn_insertion(&ctx, &targets).unwrap_err();

        assert_eq!(
            [
                direct.to_string(),
                composite.to_string(),
                multi_burn.to_string()
            ],
            ["validation: orbit is not hyperbolic (energy <= 0) for B-plane computation"; 3]
        );
    }

    #[test]
    fn composite_capture_preserves_authoritative_arrival_metadata() {
        let v_inf = 3.0;
        let r_peri = 3_600.0;
        let v_peri = (v_inf * v_inf + 2.0 * MU_MARS / r_peri).sqrt();
        let ctx = twobody_ctx(join_state([r_peri, 0.0, 0.0], [0.0, v_peri, 0.0]), MU_MARS);
        let targets = vec![ElementTarget {
            element: OrbitalElement::SemiMajorAxis,
            value: 10_000.0,
        }];

        let direct = solve_hyperbolic_capture(&ctx, &targets).unwrap();
        let composite = solve_capture_and_circularize(&ctx, &targets, 10_000.0).unwrap();

        assert_eq!(composite.metadata, direct.metadata);
    }

    // -----------------------------------------------------------------------
    // solve_hyperbolic_capture
    // -----------------------------------------------------------------------

    #[test]
    fn capture_twobody_retrograde_vnb() {
        // Hyperbolic approach: v_inf=3 km/s at Mars, r_p=3600 km
        let v_inf = 3.0;
        let r_p = 3600.0;
        let v_p = (v_inf * v_inf + 2.0 * MU_MARS / r_p).sqrt();
        // Start at periapsis — simplifies the test (no coast needed)
        let state = join_state([r_p, 0.0, 0.0], [0.0, v_p, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);

        let targets = vec![ElementTarget {
            element: OrbitalElement::SemiMajorAxis,
            value: 10_000.0,
        }];

        let result = solve_hyperbolic_capture(&ctx, &targets).unwrap();

        let burns = result.plan.impulsive_burns().collect::<Vec<_>>();
        assert!(!burns.is_empty(), "should produce a capture burn");
        let burn = burns[0];
        assert_eq!(burn.frame.basis, BurnFrame::Vnb);
        // Capture = deceleration → V-component should be negative
        assert!(
            burn.delta_v[0] < 0.0,
            "capture burn V-component should be negative (retrograde), got {:.4}",
            burn.delta_v[0],
        );
    }

    #[test]
    fn nbody_capture_at_periapsis_uses_actual_velocity_and_emits_full_correction() {
        let v_inf = 3.0_f64;
        let r_p = 3_600.0_f64;
        let v_incoming = (v_inf.powi(2) + 2.0 * MU_MARS / r_p).sqrt();
        let target_sma = 10_000.0_f64;
        let v_captured = (MU_MARS * (2.0 / r_p - 1.0 / target_sma)).sqrt();
        let expected_delta_v = v_captured - v_incoming;
        let ctx = nbody_runtime_ctx(join_state([r_p, 0.0, 0.0], [0.0, v_incoming, 0.0]), MU_MARS);
        let targets = [ElementTarget::new(OrbitalElement::SemiMajorAxis, target_sma).unwrap()];

        let result = solve_hyperbolic_capture(&ctx, &targets)
            .expect("an exact n-body periapsis handoff should burn directly");
        let burns = result.plan.impulsive_burns().collect::<Vec<_>>();

        assert_eq!(burns.len(), 1);
        assert_eq!(burns[0].epoch(), Some(0.0));
        assert!((burns[0].delta_v[0] - expected_delta_v).abs() <= 1.0e-12);
        assert_eq!(burns[0].delta_v[1].to_bits(), 0.0_f64.to_bits());
        assert_eq!(burns[0].delta_v[2].to_bits(), 0.0_f64.to_bits());
        assert_eq!(result.final_epoch.to_bits(), 0.0_f64.to_bits());
        assert_eq!(result.final_state[0].to_bits(), r_p.to_bits());
        assert!((result.final_state[4] - v_captured).abs() <= 1.0e-12);
        assert!((result.delta_v - expected_delta_v.abs()).abs() <= 1.0e-12);
    }

    #[test]
    fn nbody_capture_propagates_actual_inbound_state_without_hidden_velocity_control() {
        let v_inf = 3.0_f64;
        let r_p = 3_600.0_f64;
        let v_periapsis = (v_inf.powi(2) + 2.0 * MU_MARS / r_p).sqrt();
        let approach_duration = 1_000.0;
        let (r_approach, v_approach) = propagate_kep(
            [r_p, 0.0, 0.0],
            [0.0, v_periapsis, 0.0],
            -approach_duration,
            MU_MARS,
        )
        .unwrap();
        let target_sma = 10_000.0_f64;
        let v_captured = (MU_MARS * (2.0 / r_p - 1.0 / target_sma)).sqrt();
        let expected_delta_v = v_captured - v_periapsis;
        let ctx = nbody_runtime_ctx(join_state(r_approach, v_approach), MU_MARS);
        let targets = [ElementTarget::new(OrbitalElement::SemiMajorAxis, target_sma).unwrap()];

        let result = solve_hyperbolic_capture(&ctx, &targets)
            .expect("the actual inbound n-body state should propagate to physical periapsis");
        let burns = result.plan.impulsive_burns().collect::<Vec<_>>();

        assert_eq!(burns.len(), 1);
        assert!((burns[0].epoch().unwrap() - approach_duration).abs() <= 1.0e-4);
        assert!((burns[0].delta_v[0] - expected_delta_v).abs() <= 1.0e-8);
        assert!((result.final_state[0] - r_p).abs() <= 1.0e-4);
        assert!((result.final_state[4] - v_captured).abs() <= 1.0e-8);
    }

    // -----------------------------------------------------------------------
    // solve_lambert_arc
    // -----------------------------------------------------------------------

    #[test]
    fn lambert_roundtrip_recovers_target() {
        // Earth-like orbit at 1 AU, transfer to a position at 1.5 AU
        let r1 = 1.496e8; // km
        let v_circ = (MU_SUN / r1).sqrt();
        let state = join_state([r1, 0.0, 0.0], [0.0, v_circ, 0.0]);
        let ctx = twobody_ctx(state, MU_SUN);

        let target_pos = [0.0, 2.0e8, 0.0]; // ~1.5 AU, 90° away
        let tof = 1.5e7; // ~174 days

        let encounter = crate::mission::objectives::types::EncounterTarget::rendezvous(
            crate::environment::bodies::BodyRegistryKey::from_static("target"),
            tof,
            join_state(target_pos, [0.0, 0.0, 0.0]),
        )
        .unwrap();
        let selected =
            crate::mission::objectives::types::SelectedEncounter::new(0.0, encounter).unwrap();
        let result = solve_lambert_arc(&ctx, &selected, 0, true).unwrap();
        let burns = result.plan.impulsive_burns().collect::<Vec<_>>();
        assert!(!burns.is_empty());

        // Apply departure burn and propagate — should reach target_pos
        let (r0, v0) = split_pos_vel(&ctx.state);
        let v_post = add3(v0, burns[0].delta_v);
        let (r_final, _) = propagate_kep(r0, v_post, tof, MU_SUN).unwrap();

        let pos_err = norm3(sub3(r_final, target_pos));
        assert!(
            pos_err < 1.0, // < 1 km
            "Lambert roundtrip position error = {pos_err:.2} km",
        );
    }

    #[test]
    fn selected_departure_arrival_epochs_and_target_state_survive_planning_exactly() {
        let departure_epoch = 12_345.25_f64;
        let arrival_epoch = 98_765.5_f64;
        let target_state = [220_000_000.0, -30_000_000.0, 4_000.0, 5.0, 21.0, -0.25];
        let encounter = EncounterTarget::rendezvous(
            crate::environment::bodies::BodyRegistryKey::from_static("mars"),
            arrival_epoch,
            target_state,
        )
        .expect("selected body state should define a rendezvous encounter");
        let selected = SelectedEncounter::new(departure_epoch, encounter)
            .expect("selected transfer epochs should be ordered");

        let executable_step = RecipeStep::lambert(selected);
        let StepKind::LambertArc {
            selected_encounter: selected,
            ..
        } = &executable_step.kind
        else {
            panic!("selected encounter was not retained by the executable Lambert step");
        };

        assert_eq!(
            selected.departure_epoch().to_bits(),
            departure_epoch.to_bits()
        );
        assert_eq!(selected.target().epoch().to_bits(), arrival_epoch.to_bits());
        assert_eq!(selected.target().body_state(), target_state);
        assert_eq!(selected.target().handoff_state(), target_state);
        assert_eq!(
            selected.time_of_flight().to_bits(),
            (arrival_epoch - departure_epoch).to_bits()
        );
    }

    #[test]
    fn ballistic_intent_defers_bplane_choice_and_binds_insertion_to_one_encounter() {
        let body = crate::environment::bodies::BodyRegistryKey::from_static("earth");
        let body_state = [1.0e8, -2.0e7, 1.0e6, 4.0, 27.0, -0.5];
        let inbound_v_inf = [-4.0, 2.0, 0.5];
        let epoch = 42_000.0;
        let intent = BallisticEncounterIntent::new(
            body.clone(),
            epoch,
            body_state,
            inbound_v_inf,
            7_000.0,
            398_600.441_8,
            6_378.136_3,
        )
        .expect("physical periapsis and asymptote should define an encounter intent");
        let selected = SelectedBallisticEncounter::new(epoch - 1_000.0, intent)
            .expect("ballistic encounter should bind to an earlier departure");
        let insertion_step = RecipeStep::ballistic_insertion(
            selected,
            vec![ElementTarget {
                element: OrbitalElement::SemiMajorAxis,
                value: 10_000.0,
            }],
        );

        let StepKind::BallisticEncounter {
            selected_encounter,
            completion: BallisticEncounterCompletion::OrbitInsertion { target_elements },
        } = &insertion_step.kind
        else {
            panic!("insertion should retain one unresolved ballistic encounter");
        };
        assert_eq!(selected_encounter.intent().body(), &body);
        assert_eq!(
            selected_encounter.intent().epoch().to_bits(),
            epoch.to_bits()
        );
        assert_eq!(selected_encounter.intent().body_state(), body_state);
        assert_eq!(
            selected_encounter.intent().periapsis_km().to_bits(),
            7_000.0_f64.to_bits()
        );
        assert_eq!(target_elements.len(), 1);
        let first_orientation = selected_encounter
            .intent()
            .periapsis_position(-0.35, std::f64::consts::FRAC_PI_2)
            .expect("one candidate orientation should be physical");
        let second_orientation = selected_encounter
            .intent()
            .periapsis_position(0.35, std::f64::consts::FRAC_PI_2)
            .expect("another candidate orientation should be physical");
        assert_ne!(
            first_orientation, second_orientation,
            "the executable step must search the full periapsis sphere"
        );
    }

    // -----------------------------------------------------------------------
    // solve_multi_burn_insertion
    // -----------------------------------------------------------------------

    #[test]
    fn multi_burn_insertion_three_burns() {
        // Hyperbolic approach at Mars, target: SMA=10000, e=0.0 (circular)
        let v_inf = 3.0;
        let r_p = 3600.0;
        let v_p = (v_inf * v_inf + 2.0 * MU_MARS / r_p).sqrt();
        let state = join_state([r_p, 0.0, 0.0], [0.0, v_p, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);

        let targets = vec![
            ElementTarget {
                element: OrbitalElement::SemiMajorAxis,
                value: 10_000.0,
            },
            ElementTarget {
                element: OrbitalElement::Eccentricity,
                value: 0.0,
            },
        ];

        let result = solve_multi_burn_insertion(&ctx, &targets).unwrap();
        let burns = result.plan.impulsive_burns().collect::<Vec<_>>();

        assert!(
            burns.len() >= 2,
            "multi-burn insertion should produce at least 2 burns, got {}",
            burns.len(),
        );

        // Final orbit should be roughly circular at target SMA
        let (r_f, v_f) = split_pos_vel(&result.final_state);
        let el_f = ic2par_true_anomaly(r_f, v_f, MU_MARS).unwrap();
        let a_final = el_f.sma;
        let e_final = el_f.ecc;

        assert!(
            (a_final - 10_000.0).abs() < 500.0,
            "final SMA={a_final:.1}, expected ~10000",
        );
        assert!(
            e_final < 0.05,
            "final eccentricity={e_final:.4}, expected ~0",
        );
    }
}
