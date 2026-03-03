use std::sync::Arc;

use super::Perturbation;
use super::ephemeris::EphemerisProvider;

/// Atmospheric drag using an exponential density model.
///
/// Works in km / km/s.  Density is converted from kg/m^3 to kg/km^3
/// internally so the resulting acceleration comes out in km/s^2.
pub struct AtmosphericDrag {
    cd: f64,
    area_over_mass: f64,
    body_radius_km: f64,
    rho0: f64,
    h0_km: f64,
    scale_height_km: f64,
    omega: [f64; 3],
    cb_provider: Option<Arc<EphemerisProvider>>,
}

const KG_PER_M3_TO_KG_PER_KM3: f64 = 1.0e9;

impl AtmosphericDrag {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        cd: f64,
        area_m2: f64,
        mass_kg: f64,
        body_radius_km: f64,
        rho0_kg_m3: f64,
        h0_km: f64,
        scale_height_km: f64,
        omega: [f64; 3],
        cb_provider: Option<Arc<EphemerisProvider>>,
    ) -> Self {
        Self {
            cd,
            area_over_mass: area_m2 / mass_kg,
            body_radius_km,
            rho0: rho0_kg_m3,
            h0_km,
            scale_height_km,
            omega,
            cb_provider,
        }
    }
}

impl Perturbation for AtmosphericDrag {
    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]) {
        let (rx, ry, rz, vx, vy, vz) = if let Some(ref prov) = self.cb_provider {
            let cb = prov.position_at(t);
            (r[0] - cb[0], r[1] - cb[1], r[2] - cb[2], v[0], v[1], v[2])
        } else {
            (r[0], r[1], r[2], v[0], v[1], v[2])
        };

        let r_mag = (rx * rx + ry * ry + rz * rz).sqrt();
        if r_mag < 1.0 {
            return;
        }
        let h = r_mag - self.body_radius_km;
        if h < 0.0 || self.scale_height_km <= 0.0 {
            return;
        }

        let rho = self.rho0 * (-(h - self.h0_km) / self.scale_height_km).exp();
        if !rho.is_finite() || rho < 1.0e-30 {
            return;
        }

        // v_rel = v - omega x r_rel  (all in km/s)
        let vrel_x = vx - (self.omega[1] * rz - self.omega[2] * ry);
        let vrel_y = vy - (self.omega[2] * rx - self.omega[0] * rz);
        let vrel_z = vz - (self.omega[0] * ry - self.omega[1] * rx);
        let vrel_mag = (vrel_x * vrel_x + vrel_y * vrel_y + vrel_z * vrel_z).sqrt();

        // a_drag = -0.5 * Cd * (A/m) * rho * |v_rel| * v_rel
        // rho is kg/m^3; area is m^2; mass is kg -> a is m/s^2.
        // Positions/velocities are km,km/s.
        // |v_rel| is km/s = 1e3 m/s,  v_rel components are km/s.
        // rho_km = rho * 1e9 (kg/km^3), then a = -0.5*Cd*(A/m)*rho_km*|v|*v  in km/s^2
        // Equivalent: factor = 0.5 * Cd * (A/m) * rho * 1e9 * vrel_mag (gives 1/s)
        //             a_i = -factor * vrel_i  (km/s^2)
        let factor =
            0.5 * self.cd * self.area_over_mass * rho * KG_PER_M3_TO_KG_PER_KM3 * vrel_mag;

        a_out[0] -= factor * vrel_x;
        a_out[1] -= factor * vrel_y;
        a_out[2] -= factor * vrel_z;
    }
}
