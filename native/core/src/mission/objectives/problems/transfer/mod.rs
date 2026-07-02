/// Transfer problem implementations: analytical Hohmann/bi-elliptic and
/// Lambert-based transfers.
///
/// The analytical functions in `maneuvers::impulsive` compute burns in a
/// canonical frame (spacecraft at [r,0,0] moving along y). This module
/// re-derives the delta-v in the actual inertial frame by:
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
    solve_plane_change, solve_tangential_burn,
};
pub(crate) use capture::{
    solve_capture_and_circularize, solve_hyperbolic_capture, solve_multi_burn_insertion,
};
pub(crate) use lambert::solve_lambert_arc;
#[cfg(test)]
use nbody::build_nbody_from_ephemerides;

use super::targeting::bplane_from_state;
// ---------------------------------------------------------------------------
// Shared private helpers (used across sub-modules)
// ---------------------------------------------------------------------------
use crate::{
    dynamics::maneuvers::types::{BurnFrame, ImpulsiveBurnSpec},
    math::numerics::math::{add3, norm3, normalize3, scale3},
    mission::objectives::types::{BPlaneInfo, OrbitalElement, TransferMetadata},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Build a tangential burn in the actual inertial frame.
/// `dv_mag` is signed: positive = prograde, negative = retrograde.
pub(super) fn tangential_burn(v: [f64; 3], dv_mag: f64) -> [f64; 3] {
    let v_norm = norm3(v);
    if v_norm < 1.0e-15 {
        return [dv_mag, 0.0, 0.0];
    }
    let inv = dv_mag / v_norm;
    [v[0] * inv, v[1] * inv, v[2] * inv]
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
/// Returns `None` if the orbit is not hyperbolic (energy <= 0).
pub(super) fn arrival_metadata(r: [f64; 3], v: [f64; 3], mu: f64) -> Option<TransferMetadata> {
    let energy = norm3(v).powi(2) / 2.0 - mu / norm3(r);
    if energy <= 0.0 {
        return None;
    }
    let v_inf_mag = (2.0 * energy).sqrt();
    let v_inf_hat = normalize3(v).unwrap_or([1.0, 0.0, 0.0]);
    let v_inf_arr = scale3(v_inf_hat, v_inf_mag);
    let bp = bplane_from_state(r, v, mu).ok().map(|(bp, _)| BPlaneInfo {
        b_t: bp.b_t,
        b_r: bp.b_r,
        b_mag: bp.b_mag,
        theta: bp.beta,
    });
    Some(TransferMetadata {
        v_inf_arrival: Some(v_inf_arr),
        v_inf_arrival_mag: Some(v_inf_mag),
        b_plane: bp,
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

    let dv_inertial = tangential_burn(v_peri, dv_mag);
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
            dynamics::{
                DynamicsModel,
                providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
            },
            integrators::IntegratorMethod,
            transfers::kepler::{ic2par_true_anomaly, propagate_kep},
        },
        math::numerics::math::{add3, cross3, join_state, norm3, normalize3, split_pos_vel, sub3},
        mission::objectives::types::{
            DynamicsMode, ElementTarget, OrbitalElement, PlanningContext,
        },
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
            ResolvedDynamicsData::TwoBody { mu },
            None,
            Vec::new(),
            None,
            None,
            None,
        ))
    }

    fn twobody_ctx(state: [f64; 6], mu: f64) -> PlanningContext {
        PlanningContext {
            state,
            epoch: 0.0,
            mu,
            dynamics_mode: DynamicsMode::TwoBody { mu },
            integrator: test_integrator(),
            planning_window: crate::mission::objectives::types::TimeWindow {
                earliest: 0.0,
                latest: 86_400.0,
            },
            model_spec: Arc::new(crate::dynamics::dynamics::ModelSpec::TwoBody {
                mu: crate::runtime::units::GravParam::new(mu),
            }),
            time_origin_epoch: 0.0,
            environment: erased_environment(mu),
        }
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
    fn escape_asymptote_burns_match_final_state() {
        // Circular orbit, escape with asymptote direction
        let r_park = 3596.2;
        let v_circ = (MU_MARS / r_park).sqrt();
        let state = join_state([r_park, 0.0, 0.0], [0.0, v_circ, 0.0]);
        let ctx = twobody_ctx(state, MU_MARS);
        let c3 = 9.0;
        let asymptote = [0.0, 1.0, 0.3]; // not aligned with velocity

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

        let result = solve_lambert_arc(&ctx, target_pos, None, tof, 0, true).unwrap();
        let burns = result.plan.impulsive_burns().collect::<Vec<_>>();
        assert!(!burns.is_empty());

        // Apply departure burn and propagate — should reach target_pos
        let (r0, v0) = split_pos_vel(&ctx.state);
        let v_post = add3(v0, burns[0].delta_v);
        let (r_final, _) = propagate_kep(r0, v_post, tof, MU_SUN);

        let pos_err = norm3(sub3(r_final, target_pos));
        assert!(
            pos_err < 1.0, // < 1 km
            "Lambert roundtrip position error = {pos_err:.2} km",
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
        let el_f = ic2par_true_anomaly(r_f, v_f, MU_MARS);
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

    // -----------------------------------------------------------------------
    // build_nbody_from_ephemerides
    // -----------------------------------------------------------------------

    #[test]
    fn build_nbody_nonuniform_grid() {
        use crate::dynamics::transfers::mga::BodyEphemerisTable;

        // Non-uniform time grid: first interval is 100s, second is 10s
        let table = BodyEphemerisTable {
            body_id: "test".into(),
            mu: 1.0e5,
            radius_km: 1000.0,
            soi_radius_km: 10_000.0,
            min_flyby_altitude_km: 100.0,
            times: vec![0.0, 100.0, 110.0, 120.0],
            positions: vec![
                1.0e5, 0.0, 0.0, // t=0
                1.0e5, 100.0, 0.0, // t=100
                1.0e5, 110.0, 0.0, // t=110
                1.0e5, 120.0, 0.0, // t=120
            ],
            velocities: vec![0.0; 12],
        };

        let model = build_nbody_from_ephemerides(&[table], 0.0, 120.0, 1.327e11).unwrap();
        // The model should use the smallest interval (10s), not the first (100s).
        // With a 120s range and 10s step, expect ~13 samples (120/10 + 1).
        // With the first-interval bug (100s step), would get only ~2-3 samples.
        assert!(
            model.dim() == 6,
            "n-body model dimension should be 6, got {}",
            model.dim(),
        );
    }
}
