use std::sync::Arc;

use super::Perturbation;
use super::ephemeris::EphemerisProvider;

/// Zonal gravity harmonics (J2 through J6) for an oblate body.
///
/// The pole direction allows the perturbation to work in any inertial frame
/// (e.g. ECLIPJ2000) without requiring a body-fixed rotation matrix.
///
/// When used with n-body propagation, `cb_provider` gives the central body's
/// position so that the relative position can be computed.  For body-centered
/// propagation (two-body) the provider is `None` and `r` is already relative.
pub struct ZonalHarmonics {
    mu: f64,
    body_radius: f64,
    j_coeffs: Vec<f64>,
    pole: [f64; 3],
    cb_provider: Option<Arc<EphemerisProvider>>,
}

impl ZonalHarmonics {
    pub fn new(
        mu: f64,
        body_radius: f64,
        j_coeffs: Vec<f64>,
        pole_ra_deg: f64,
        pole_dec_deg: f64,
        cb_provider: Option<Arc<EphemerisProvider>>,
    ) -> Self {
        let ra = pole_ra_deg.to_radians();
        let dec = pole_dec_deg.to_radians();
        let pole = [
            dec.cos() * ra.cos(),
            dec.cos() * ra.sin(),
            dec.sin(),
        ];
        Self {
            mu,
            body_radius,
            j_coeffs,
            pole,
            cb_provider,
        }
    }
}

impl Perturbation for ZonalHarmonics {
    fn acceleration(&self, t: f64, r: &[f64; 3], _v: &[f64; 3], a_out: &mut [f64; 3]) {
        let (rx, ry, rz) = if let Some(ref prov) = self.cb_provider {
            let cb = prov.position_at(t);
            (r[0] - cb[0], r[1] - cb[1], r[2] - cb[2])
        } else {
            (r[0], r[1], r[2])
        };

        let r2 = rx * rx + ry * ry + rz * rz;
        let r_mag = r2.sqrt();
        if r_mag < 1.0e-10 {
            return;
        }
        let r_inv = 1.0 / r_mag;

        // Component along the pole axis
        let z_pole = rx * self.pole[0] + ry * self.pole[1] + rz * self.pole[2];
        let sin_phi = z_pole * r_inv;

        let re_r = self.body_radius * r_inv;
        let mu_r2 = self.mu / r2;

        // Legendre polynomials and their derivatives for the acceleration.
        // We accumulate the radial, along-pole, and cross components.
        let mut a_radial = 0.0;
        let mut a_pole = 0.0;

        let mut re_r_n = re_r * re_r; // (R_e/r)^n, starts at n=2

        // P_n(sin_phi) via recursion
        let s = sin_phi;
        let mut p_prev = 1.0_f64; // P_0
        let mut p_curr = s;        // P_1
        let mut dp_prev = 0.0_f64; // dP_0/d(sin_phi)
        let mut dp_curr = 1.0_f64; // dP_1/d(sin_phi)

        for (i, &jn) in self.j_coeffs.iter().enumerate() {
            let n = (i + 2) as f64;
            if jn.abs() < 1.0e-30 {
                // Advance recursion even if coefficient is zero
                let p_next = ((2.0 * n + 1.0) * s * p_curr - n * p_prev) / (n + 1.0);
                let dp_next = ((2.0 * n + 1.0) * (p_curr + s * dp_curr) - n * dp_prev) / (n + 1.0);
                p_prev = p_curr;
                p_curr = p_next;
                dp_prev = dp_curr;
                dp_curr = dp_next;
                re_r_n *= re_r;
                continue;
            }

            // P_n and dP_n/d(sin_phi) for current n
            let p_next = ((2.0 * n - 1.0) * s * p_curr - (n - 1.0) * p_prev) / n;
            let dp_next = ((2.0 * n - 1.0) * (p_curr + s * dp_curr) - (n - 1.0) * dp_prev) / n;

            let pn = p_next;
            let dpn = dp_next;

            // Radial: -(n+1) * (R_e/r)^n * J_n * P_n(sin_phi) * mu/r^2
            a_radial += -(n + 1.0) * re_r_n * jn * pn * mu_r2;
            // Along-pole (latitude): (R_e/r)^n * J_n * dP_n/d(sin_phi) * cos(phi) * mu/r^2
            let cos_phi = (1.0 - sin_phi * sin_phi).max(0.0).sqrt();
            a_pole += re_r_n * jn * dpn * cos_phi * mu_r2;

            p_prev = p_curr;
            p_curr = p_next;
            dp_prev = dp_curr;
            dp_curr = dp_next;
            re_r_n *= re_r;
        }

        // Convert radial + pole-tangential to Cartesian
        let r_hat = [rx * r_inv, ry * r_inv, rz * r_inv];

        // Pole-tangential direction: component of pole perpendicular to r_hat
        let pole_dot_r = r_hat[0] * self.pole[0] + r_hat[1] * self.pole[1] + r_hat[2] * self.pole[2];
        let perp = [
            self.pole[0] - pole_dot_r * r_hat[0],
            self.pole[1] - pole_dot_r * r_hat[1],
            self.pole[2] - pole_dot_r * r_hat[2],
        ];
        let perp_mag = (perp[0] * perp[0] + perp[1] * perp[1] + perp[2] * perp[2]).sqrt();

        a_out[0] += a_radial * r_hat[0];
        a_out[1] += a_radial * r_hat[1];
        a_out[2] += a_radial * r_hat[2];

        if perp_mag > 1.0e-14 {
            let inv = 1.0 / perp_mag;
            a_out[0] += a_pole * perp[0] * inv;
            a_out[1] += a_pole * perp[1] * inv;
            a_out[2] += a_pole * perp[2] * inv;
        }
    }
}
