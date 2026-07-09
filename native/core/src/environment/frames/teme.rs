//! TEME (True Equator, Mean Equinox) → J2000 rotation.
//!
//! SGP4 propagates TLE states in the TEME frame, which SPICE does not model.
//! This module implements the classical IAU-76 precession + IAU-1980 nutation
//! reduction (Vallado, *Fundamentals of Astrodynamics and Applications*,
//! §3.7) to rotate TEME states into the J2000 mean-equator/mean-equinox
//! frame, from which SPICE (`sxform`) can reach any other frame.
//!
//! Accuracy: the nutation series is truncated to the 10 largest IAU-1980
//! terms (error ≲ 0.05″ ≈ 2.5e-7 rad — about 10 m at GEO radius), far below
//! the ~1 km intrinsic accuracy of TLE/SGP4 states. The rotation-rate
//! difference between the frames (≲ 1e-11 rad/s, precession/nutation rates)
//! is neglected when rotating velocities.

use std::f64::consts::PI;

const ARCSEC_TO_RAD: f64 = PI / (180.0 * 3600.0);
const DEG_TO_RAD: f64 = PI / 180.0;
const JULIAN_CENTURY_S: f64 = 36525.0 * 86400.0;

type Mat3 = [[f64; 3]; 3];

fn rotx(a: f64) -> Mat3 {
    let (s, c) = a.sin_cos();
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}

fn rotz(a: f64) -> Mat3 {
    let (s, c) = a.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

fn roty(a: f64) -> Mat3 {
    let (s, c) = a.sin_cos();
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}

fn mat_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    m
}

/// Apply a 3×3 rotation to both halves of a 6-component state.
pub(crate) fn rotate_state(m: &Mat3, state: &[f64; 6]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for i in 0..3 {
        out[i] = m[i][0] * state[0] + m[i][1] * state[1] + m[i][2] * state[2];
        out[i + 3] = m[i][0] * state[3] + m[i][1] * state[4] + m[i][2] * state[5];
    }
    out
}

/// IAU-1980 nutation angles (truncated series) and mean obliquity, radians.
struct Nutation {
    dpsi: f64,
    deps: f64,
    eps0: f64,
    omega: f64,
}

fn nutation_iau1980(t: f64) -> Nutation {
    // Delaunay fundamental arguments, degrees (Meeus, *Astronomical
    // Algorithms*, ch. 22).
    let t2 = t * t;
    let t3 = t2 * t;
    let d = 297.85036 + 445_267.111480 * t - 0.0019142 * t2 + t3 / 189_474.0;
    let m = 357.52772 + 35_999.050340 * t - 0.0001603 * t2 - t3 / 300_000.0;
    let mp = 134.96298 + 477_198.867398 * t + 0.0086972 * t2 + t3 / 56_250.0;
    let f = 93.27191 + 483_202.017538 * t - 0.0036825 * t2 + t3 / 327_270.0;
    let om = 125.04452 - 1_934.136261 * t + 0.0020708 * t2 + t3 / 450_000.0;

    // Ten largest IAU-1980 terms. Columns: multiples of (D, M, M', F, Ω),
    // then Δψ sine coefficient and t-rate, Δε cosine coefficient and t-rate,
    // in units of 1e-4 arcsec (Meeus table 22.A).
    #[allow(clippy::type_complexity)]
    const TERMS: [(f64, f64, f64, f64, f64, f64, f64, f64, f64); 10] = [
        (0.0, 0.0, 0.0, 0.0, 1.0, -171_996.0, -174.2, 92_025.0, 8.9),
        (-2.0, 0.0, 0.0, 2.0, 2.0, -13_187.0, -1.6, 5_736.0, -3.1),
        (0.0, 0.0, 0.0, 2.0, 2.0, -2_274.0, -0.2, 977.0, -0.5),
        (0.0, 0.0, 0.0, 0.0, 2.0, 2_062.0, 0.2, -895.0, 0.5),
        (0.0, 1.0, 0.0, 0.0, 0.0, 1_426.0, -3.4, 54.0, -0.1),
        (0.0, 0.0, 1.0, 0.0, 0.0, 712.0, 0.1, -7.0, 0.0),
        (-2.0, 1.0, 0.0, 2.0, 2.0, -517.0, 1.2, 224.0, -0.6),
        (0.0, 0.0, 0.0, 2.0, 1.0, -386.0, -0.4, 200.0, 0.0),
        (0.0, 0.0, 1.0, 2.0, 2.0, -301.0, 0.0, 129.0, -0.1),
        (-2.0, -1.0, 0.0, 2.0, 2.0, 217.0, -0.5, -95.0, 0.3),
    ];

    let mut dpsi = 0.0;
    let mut deps = 0.0;
    for &(cd, cm, cmp, cf, com, ps, pst, ec, ect) in &TERMS {
        let arg = (cd * d + cm * m + cmp * mp + cf * f + com * om) * DEG_TO_RAD;
        dpsi += (ps + pst * t) * arg.sin();
        deps += (ec + ect * t) * arg.cos();
    }
    dpsi *= 1e-4 * ARCSEC_TO_RAD;
    deps *= 1e-4 * ARCSEC_TO_RAD;

    let eps0 = (84_381.448 - 46.8150 * t - 0.00059 * t2 + 0.001813 * t3) * ARCSEC_TO_RAD;

    Nutation {
        dpsi,
        deps,
        eps0,
        omega: om * DEG_TO_RAD,
    }
}

/// Rotation matrix taking TEME vector components to J2000 components at the
/// given TDB epoch (seconds past J2000; TDB ≈ TT at this accuracy level).
pub fn teme_to_j2000_matrix(et_s: f64) -> Mat3 {
    let t = et_s / JULIAN_CENTURY_S;
    let t2 = t * t;
    let t3 = t2 * t;

    // IAU-76 precession angles (arcsec → rad).
    let zeta = (2306.2181 * t + 0.30188 * t2 + 0.017998 * t3) * ARCSEC_TO_RAD;
    let theta = (2004.3109 * t - 0.42665 * t2 - 0.041833 * t3) * ARCSEC_TO_RAD;
    let z = (2306.2181 * t + 1.09468 * t2 + 0.018203 * t3) * ARCSEC_TO_RAD;

    // Build the inverse (J2000 → TEME) product, then transpose. Composition
    // and signs are pinned by the astropy golden vectors in the tests below.
    let prec = mat_mul(&mat_mul(&rotz(zeta), &roty(-theta)), &rotz(z));

    let nut = nutation_iau1980(t);
    let nut_m = mat_mul(
        &mat_mul(&rotx(-nut.eps0), &rotz(-nut.dpsi)),
        &rotx(nut.eps0 + nut.deps),
    );

    // Equation of the equinoxes, with the post-1997 kinematic terms.
    let eqe = nut.dpsi * nut.eps0.cos()
        + (0.00264 * nut.omega.sin() + 0.000063 * (2.0 * nut.omega).sin()) * ARCSEC_TO_RAD;
    let st = rotz(eqe);

    let j2000_to_teme = mat_mul(&mat_mul(&prec, &nut_m), &st);
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = j2000_to_teme[j][i];
        }
    }
    m
}

/// Rotate a TEME state `[x, y, z, vx, vy, vz]` (km, km/s) into J2000.
pub fn teme_state_to_j2000(et_s: f64, state: &[f64; 6]) -> [f64; 6] {
    rotate_state(&teme_to_j2000_matrix(et_s), state)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Golden vectors generated with astropy 8.0.1 (TEME → GCRS; the frame
    /// bias between GCRS and mean-J2000, ~23 mas, is inside the tolerance).
    /// Case 1 reproduces the worked TEME example in Vallado, AIAA 2006-6753.
    const CASES: [(f64, [f64; 6], [f64; 6]); 3] = [
        (
            134_509_952.571641,
            [
                5094.18016210,
                6127.64465950,
                6380.34453270,
                -4.746131487,
                0.785818041,
                5.531931288,
            ],
            [
                5102.508959,
                6123.011403,
                6378.136925,
                -4.743220106,
                0.790536444,
                5.533755741,
            ],
        ),
        (
            762_523_269.185360,
            [-6045.0, -3490.0, 2500.0, -3.457, 6.618, 2.533],
            [
                -6057.905484,
                -3457.189036,
                2514.309074,
                -3.415254621,
                6.636680160,
                2.540743002,
            ],
        ),
        (
            487_641_667.184533,
            [42_164.0, 0.0, 0.0, 0.0, 3.0746, 0.0],
            [
                42_163.700545,
                -145.701270,
                -63.430671,
                0.010624761,
                3.074581341,
                0.000138950,
            ],
        ),
    ];

    #[test]
    fn matrix_is_orthonormal() {
        for &(et, _, _) in &CASES {
            let m = teme_to_j2000_matrix(et);
            for i in 0..3 {
                for j in 0..3 {
                    let dot: f64 = (0..3).map(|k| m[k][i] * m[k][j]).sum();
                    let expected = if i == j { 1.0 } else { 0.0 };
                    assert!(
                        (dot - expected).abs() < 1e-12,
                        "column {i}·{j} = {dot} at et={et}"
                    );
                }
            }
        }
    }

    #[test]
    fn matches_astropy_golden_vectors() {
        for (idx, &(et, teme, j2000)) in CASES.iter().enumerate() {
            let got = teme_state_to_j2000(et, &teme);
            for i in 0..3 {
                assert!(
                    (got[i] - j2000[i]).abs() < 0.05,
                    "case {idx} position[{i}]: got {}, want {}",
                    got[i],
                    j2000[i]
                );
                assert!(
                    (got[i + 3] - j2000[i + 3]).abs() < 5e-5,
                    "case {idx} velocity[{i}]: got {}, want {}",
                    got[i + 3],
                    j2000[i + 3]
                );
            }
        }
    }

    #[test]
    fn near_identity_at_j2000_epoch() {
        // At the J2000 epoch precession is zero; only nutation (~17″) and the
        // equation of the equinoxes separate TEME from J2000.
        let m = teme_to_j2000_matrix(0.0);
        for (i, row) in m.iter().enumerate() {
            for (j, &v) in row.iter().enumerate() {
                let expected = if i == j { 1.0 } else { 0.0 };
                assert!(
                    (v - expected).abs() < 1e-3,
                    "m[{i}][{j}] = {v} too far from identity"
                );
            }
        }
    }
}
