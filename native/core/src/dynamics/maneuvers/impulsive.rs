/// Classical impulsive maneuver planning: Hohmann, bi-elliptic, plane change,
/// and Lambert-based two-impulse transfers.
use std::f64::consts::PI;

use super::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan};
use crate::{
    dynamics::transfers::{LambertRequest, LambertService, MultiRevBranch, TransferPath},
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Validation helper
// ---------------------------------------------------------------------------

fn validate_positive(name: &str, value: f64) -> LeibnizResult<()> {
    if !value.is_finite() || value <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{name} must be positive and finite"
        )));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Hohmann transfer
// ---------------------------------------------------------------------------

/// Compute a Hohmann transfer between two coplanar circular orbits.
///
/// Returns a two-burn plan in a canonical x-y plane frame where the initial
/// state is `[r1, 0, 0, 0, v_circ, 0]`.
///
/// `r1`: radius of the initial circular orbit (km)
/// `r2`: radius of the target circular orbit (km)
/// `mu`: gravitational parameter (km^3/s^2)
pub fn hohmann_transfer(r1: f64, r2: f64, mu: f64) -> LeibnizResult<ManeuverPlan> {
    validate_positive("r1", r1)?;
    validate_positive("r2", r2)?;
    validate_positive("mu", mu)?;
    if (r1 - r2).abs() < 1.0e-12 * r1 {
        return Err(LeibnizError::validation(
            "initial and target radii must differ for a Hohmann transfer",
        ));
    }

    let a_t = (r1 + r2) / 2.0;
    let v_c1 = (mu / r1).sqrt();
    let v_c2 = (mu / r2).sqrt();
    let v_t1 = (mu * (2.0 / r1 - 1.0 / a_t)).sqrt();
    let v_t2 = (mu * (2.0 / r2 - 1.0 / a_t)).sqrt();

    let tof = PI * (a_t.powi(3) / mu).sqrt();

    // Burn 1 at [r1, 0, 0]: tangential (y-direction)
    let dv1 = v_t1 - v_c1;
    // Burn 2 at [-r2, 0, 0]: velocity is in -y direction on the transfer
    // orbit; circularize to v_c2 in -y direction.
    let dv2 = v_t2 - v_c2;

    let burns = vec![
        ImpulsiveBurnSpec::new(0.0, [0.0, dv1, 0.0]),
        ImpulsiveBurnSpec::new(tof, [0.0, dv2, 0.0]),
    ];

    ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())
        .map(|validated| validated.into_inner())
}

// ---------------------------------------------------------------------------
// Bi-elliptic transfer
// ---------------------------------------------------------------------------

/// Compute a bi-elliptic transfer between two coplanar circular orbits via
/// an intermediate radius.
///
/// Returns a three-burn plan in the canonical x-y plane frame.
///
/// `r1`: initial orbit radius (km)
/// `r2`: target orbit radius (km)
/// `r_b`: intermediate (apoapsis) radius (km), must exceed both `r1` and `r2`
/// `mu`: gravitational parameter (km^3/s^2)
pub fn bielliptic_transfer(r1: f64, r2: f64, r_b: f64, mu: f64) -> LeibnizResult<ManeuverPlan> {
    validate_positive("r1", r1)?;
    validate_positive("r2", r2)?;
    validate_positive("r_b", r_b)?;
    validate_positive("mu", mu)?;
    if r_b <= r1 || r_b <= r2 {
        return Err(LeibnizError::validation(
            "intermediate radius r_b must exceed both r1 and r2",
        ));
    }

    let a_1 = (r1 + r_b) / 2.0;
    let a_2 = (r_b + r2) / 2.0;

    let v_c1 = (mu / r1).sqrt();
    let v_c2 = (mu / r2).sqrt();

    // Speeds on transfer ellipses at each apse
    let v_t1 = (mu * (2.0 / r1 - 1.0 / a_1)).sqrt();
    let v_t1_b = (mu * (2.0 / r_b - 1.0 / a_1)).sqrt();
    let v_t2_b = (mu * (2.0 / r_b - 1.0 / a_2)).sqrt();
    let v_t2_r2 = (mu * (2.0 / r2 - 1.0 / a_2)).sqrt();

    let tof1 = PI * (a_1.powi(3) / mu).sqrt();
    let tof2 = PI * (a_2.powi(3) / mu).sqrt();

    // Burn 1 at [r1, 0, 0]: enter first transfer
    let dv1 = v_t1 - v_c1;
    // Burn 2 at [-r_b, 0, 0]: transition to second transfer
    // Velocity direction is -y; delta is along -y.
    let dv2 = v_t1_b - v_t2_b;
    // Burn 3 at [r2, 0, 0]: circularize
    let dv3 = v_c2 - v_t2_r2;

    let burns = vec![
        ImpulsiveBurnSpec::new(0.0, [0.0, dv1, 0.0]),
        ImpulsiveBurnSpec::new(tof1, [0.0, dv2, 0.0]),
        ImpulsiveBurnSpec::new(tof1 + tof2, [0.0, dv3, 0.0]),
    ];

    ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())
        .map(|validated| validated.into_inner())
}

// ---------------------------------------------------------------------------
// Plane change
// ---------------------------------------------------------------------------

/// Compute the delta-V for a pure inclination change at the ascending node
/// of a circular orbit in the canonical x-y plane.
///
/// `v`: orbital velocity magnitude (km/s)
/// `delta_inclination`: inclination change (radians)
pub fn plane_change(v: f64, delta_inclination: f64) -> LeibnizResult<ManeuverPlan> {
    validate_positive("v", v)?;
    if !delta_inclination.is_finite() {
        return Err(LeibnizError::validation("delta_inclination must be finite"));
    }

    let dv_y = v * (delta_inclination.cos() - 1.0);
    let dv_z = v * delta_inclination.sin();

    let burns = vec![ImpulsiveBurnSpec::new(0.0, [0.0, dv_y, dv_z])];
    ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())
        .map(|validated| validated.into_inner())
}

// ---------------------------------------------------------------------------
// General two-impulse (Lambert-based)
// ---------------------------------------------------------------------------

/// Compute a two-impulse transfer between arbitrary position/velocity states
/// using the Lambert solver.
///
/// `r1`, `v1`: departure position (km) and velocity (km/s)
/// `r2`, `v2`: arrival position (km) and velocity (km/s)
/// `tof`: time of flight (seconds)
/// `mu`: gravitational parameter (km^3/s^2)
pub fn general_two_impulse(
    r1: [f64; 3],
    v1: [f64; 3],
    r2: [f64; 3],
    v2: [f64; 3],
    tof: f64,
    mu: f64,
) -> LeibnizResult<ManeuverPlan> {
    let request = LambertRequest {
        r1,
        r2,
        tof_seconds: tof,
        revolutions: 0,
        mu,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    };

    let solution = LambertService::solve(request)?;

    let dv1 = [
        solution.v1[0] - v1[0],
        solution.v1[1] - v1[1],
        solution.v1[2] - v1[2],
    ];
    let dv2 = [
        v2[0] - solution.v2[0],
        v2[1] - solution.v2[1],
        v2[2] - solution.v2[2],
    ];

    let burns = vec![
        ImpulsiveBurnSpec::new(0.0, dv1),
        ImpulsiveBurnSpec::new(tof, dv2),
    ];

    ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())
        .map(|validated| validated.into_inner())
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    const MU_EARTH: f64 = 398_600.4418;

    #[test]
    fn hohmann_leo_to_geo() {
        let r_leo = 6578.0; // ~200 km altitude
        let r_geo = 42164.0;
        let plan = hohmann_transfer(r_leo, r_geo, MU_EARTH).unwrap();
        let burns = plan.impulsive_burns().collect::<Vec<_>>();

        assert_eq!(burns.len(), 2);

        let dv1 = burns[0].magnitude();
        let dv2 = burns[1].magnitude();

        // Analytical: dv1 ≈ 2.46 km/s, dv2 ≈ 1.48 km/s
        assert!(
            (dv1 - 2.46).abs() < 0.05,
            "departure ΔV: expected ~2.46, got {dv1}"
        );
        assert!(
            (dv2 - 1.48).abs() < 0.05,
            "arrival ΔV: expected ~1.48, got {dv2}"
        );
        assert!(
            (plan.impulsive_delta_v_sum_km_s() - 3.94).abs() < 0.1,
            "total ΔV: expected ~3.94, got {}",
            plan.impulsive_delta_v_sum_km_s()
        );
    }

    #[test]
    fn hohmann_orbit_lowering() {
        let r_high = 42164.0;
        let r_low = 6578.0;
        let plan = hohmann_transfer(r_high, r_low, MU_EARTH).unwrap();
        let plan_burns = plan.impulsive_burns().count();

        assert_eq!(plan_burns, 2);
        // Same total ΔV as raising
        let raise = hohmann_transfer(r_low, r_high, MU_EARTH).unwrap();
        assert!(
            (plan.impulsive_delta_v_sum_km_s() - raise.impulsive_delta_v_sum_km_s()).abs()
                < 1.0e-10,
            "lowering and raising should have same total ΔV"
        );
    }

    #[test]
    fn hohmann_rejects_equal_radii() {
        let result = hohmann_transfer(7000.0, 7000.0, MU_EARTH);
        assert!(result.is_err());
    }

    #[test]
    fn hohmann_transfer_time() {
        let r1 = 6578.0;
        let r2 = 42164.0;
        let plan = hohmann_transfer(r1, r2, MU_EARTH).unwrap();
        let burns = plan.impulsive_burns().collect::<Vec<_>>();
        let tof = burns[1].epoch().unwrap() - burns[0].epoch().unwrap();
        let a_t = (r1 + r2) / 2.0;
        let expected_tof = PI * (a_t.powi(3) / MU_EARTH).sqrt();
        assert!(
            (tof - expected_tof).abs() < 1.0e-6,
            "tof: expected {expected_tof}, got {tof}"
        );
    }

    #[test]
    fn bielliptic_three_burns() {
        let r1 = 7000.0;
        let r2 = 105000.0;
        let r_b = 210000.0;
        let plan = bielliptic_transfer(r1, r2, r_b, MU_EARTH).unwrap();
        assert_eq!(plan.impulsive_burns().count(), 3);
        assert!(plan.impulsive_delta_v_sum_km_s() > 0.0);
        assert!(plan.impulsive_delta_v_sum_km_s() < 10.0);
    }

    #[test]
    fn bielliptic_rejects_small_intermediate() {
        let result = bielliptic_transfer(7000.0, 42164.0, 5000.0, MU_EARTH);
        assert!(result.is_err());
    }

    #[test]
    fn plane_change_magnitude() {
        let v = 7.5; // km/s
        let di = 0.5; // rad (~28.6 deg)
        let plan = plane_change(v, di).unwrap();
        let expected = 2.0 * v * (di / 2.0).sin();
        assert!(
            (plan.impulsive_delta_v_sum_km_s() - expected).abs() < 1.0e-10,
            "ΔV: expected {expected}, got {}",
            plan.impulsive_delta_v_sum_km_s()
        );
    }

    #[test]
    fn general_two_impulse_produces_two_burns() {
        let r1 = [5000.0, 10000.0, 2100.0];
        let v1 = [0.0, 0.0, 0.0];
        let r2 = [-14600.0, 2500.0, 7000.0];
        let v2 = [0.0, 0.0, 0.0];
        let tof = 3600.0;

        let plan = general_two_impulse(r1, v1, r2, v2, tof, MU_EARTH).unwrap();
        let burns = plan.impulsive_burns().collect::<Vec<_>>();
        assert_eq!(burns.len(), 2);
        assert!(plan.impulsive_delta_v_sum_km_s() > 0.0);
        assert!(burns[0].epoch().unwrap() == 0.0);
        assert!(burns[1].epoch().unwrap() == tof);
    }
}
