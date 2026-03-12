use std::sync::Arc;

use crate::dynamics::providers::{ProviderKey, ProviderRuntimeSet};
use crate::errors::LeibnizResult;

use super::config::{PerturbationConfig, PerturbationKind};
use super::ephemeris::EphemerisProvider;
use super::registry::PerturbationDescriptor;
use super::rotation::RotationProvider;
use super::{Perturbation, PerturbationStepContext};

pub trait GravityFieldModel: Send + Sync {
    /// Add gravitational correction acceleration in body-fixed coordinates.
    ///
    /// The correction must exclude the central point-mass term, so it can be
    /// safely stacked on top of two-body or n-body base dynamics.
    fn acceleration_correction_fixed(&self, r_fixed: &[f64; 3], a_fixed_out: &mut [f64; 3]);
}

pub struct ZonalFieldModel {
    mu: f64,
    body_radius_km: f64,
    j_coeffs: Vec<f64>,
}

impl ZonalFieldModel {
    pub fn new(mu: f64, body_radius_km: f64, j_coeffs: Vec<f64>) -> Self {
        Self {
            mu,
            body_radius_km,
            j_coeffs,
        }
    }

    #[inline]
    fn acceleration_correction_fixed_j2(&self, j2: f64, r_fixed: &[f64; 3], a_fixed_out: &mut [f64; 3]) {
        let rx = r_fixed[0];
        let ry = r_fixed[1];
        let rz = r_fixed[2];
        let r2 = rx * rx + ry * ry + rz * rz;
        if r2 < 1.0e-20 {
            return;
        }

        let z2_r2 = (rz * rz) / r2;
        let r = r2.sqrt();
        let inv_r5 = 1.0 / (r2 * r2 * r);
        let factor = 1.5 * j2 * self.mu * self.body_radius_km * self.body_radius_km * inv_r5;
        let xy_term = 1.0 - z2_r2;
        let z_term = -(1.0 + z2_r2);

        a_fixed_out[0] += factor * rx * xy_term;
        a_fixed_out[1] += factor * ry * xy_term;
        a_fixed_out[2] += factor * rz * z_term;
    }

    fn acceleration_correction_fixed_generic(&self, r_fixed: &[f64; 3], a_fixed_out: &mut [f64; 3]) {
        let rx = r_fixed[0];
        let ry = r_fixed[1];
        let rz = r_fixed[2];
        let r2 = rx * rx + ry * ry + rz * rz;
        let r_mag = r2.sqrt();
        if r_mag < 1.0e-10 {
            return;
        }
        let r_inv = 1.0 / r_mag;
        let sin_phi = rz * r_inv;
        let cos_phi = (1.0 - sin_phi * sin_phi).max(0.0).sqrt();

        let re_r = self.body_radius_km * r_inv;
        let mu_r2 = self.mu / r2;

        // Generic high-order zonal terms are evaluated in spherical components.
        let mut a_radial = 0.0;
        let mut a_phi = 0.0;
        let mut re_r_n = re_r * re_r;

        let s = sin_phi;
        let mut p_prev = 1.0_f64;
        let mut p_curr = s;
        let mut dp_prev = 0.0_f64;
        let mut dp_curr = 1.0_f64;

        for (i, &jn) in self.j_coeffs.iter().enumerate() {
            let n = (i + 2) as f64;
            let p_next = ((2.0 * n - 1.0) * s * p_curr - (n - 1.0) * p_prev) / n;
            let dp_next = ((2.0 * n - 1.0) * (p_curr + s * dp_curr) - (n - 1.0) * dp_prev) / n;
            let pn = p_next;
            let d_p_dphi = dp_next * cos_phi;
            a_radial += -(n + 1.0) * re_r_n * jn * pn * mu_r2;
            a_phi += -re_r_n * jn * d_p_dphi * mu_r2;
            p_prev = p_curr;
            p_curr = p_next;
            dp_prev = dp_curr;
            dp_curr = dp_next;
            re_r_n *= re_r;
        }

        let lon = ry.atan2(rx);
        let cos_lon = lon.cos();
        let sin_lon = lon.sin();
        let e_r = [cos_phi * cos_lon, cos_phi * sin_lon, sin_phi];
        let e_phi = [-sin_phi * cos_lon, -sin_phi * sin_lon, cos_phi];

        a_fixed_out[0] += a_radial * e_r[0] + a_phi * e_phi[0];
        a_fixed_out[1] += a_radial * e_r[1] + a_phi * e_phi[1];
        a_fixed_out[2] += a_radial * e_r[2] + a_phi * e_phi[2];
    }
}

pub(crate) const fn zonal_harmonics_descriptor() -> PerturbationDescriptor {
    PerturbationDescriptor {
        kind: PerturbationKind::ZonalHarmonics,
        id: "zonal_harmonics",
        required_providers: &[],
        build: build_zonal_harmonics,
    }
}

pub(crate) fn build_zonal_harmonics(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::ZonalHarmonics {
        body_mu,
        body_radius,
        j_coeffs,
        pole_ra,
        pole_dec,
    } = config
    else {
        unreachable!("zonal harmonics descriptor received non-zonal config")
    };

    let field = Box::new(ZonalFieldModel::new(body_mu, body_radius, j_coeffs));
    let pole_rotation = Arc::new(RotationProvider::from_pole_ra_dec(pole_ra, pole_dec));
    Ok(Box::new(GravityModelPerturbation::new(
        field,
        providers.vector(ProviderKey::CentralBody),
        Some(pole_rotation),
        "gravity.zonal",
    )))
}

impl GravityFieldModel for ZonalFieldModel {
    fn acceleration_correction_fixed(&self, r_fixed: &[f64; 3], a_fixed_out: &mut [f64; 3]) {
        match self.j_coeffs.as_slice() {
            [] => {}
            [j2] => self.acceleration_correction_fixed_j2(*j2, r_fixed, a_fixed_out),
            _ => self.acceleration_correction_fixed_generic(r_fixed, a_fixed_out),
        }
    }
}

pub struct GravityModelPerturbation {
    field: Box<dyn GravityFieldModel>,
    cb_provider: Option<Arc<EphemerisProvider>>,
    rotation_provider: Option<Arc<RotationProvider>>,
    term_label: &'static str,
}

impl GravityModelPerturbation {
    pub fn new(
        field: Box<dyn GravityFieldModel>,
        cb_provider: Option<Arc<EphemerisProvider>>,
        rotation_provider: Option<Arc<RotationProvider>>,
        term_label: &'static str,
    ) -> Self {
        Self {
            field,
            cb_provider,
            rotation_provider,
            term_label,
        }
    }
}

impl Perturbation for GravityModelPerturbation {
    fn term_id(&self) -> &'static str {
        self.term_label
    }

    fn acceleration(&self, t: f64, r: &[f64; 3], _v: &[f64; 3], a_out: &mut [f64; 3]) {
        let r_rel = if let Some(ref prov) = self.cb_provider {
            let cb = prov.position_at(t);
            [r[0] - cb[0], r[1] - cb[1], r[2] - cb[2]]
        } else {
            *r
        };

        let r_fixed = if let Some(ref rot) = self.rotation_provider {
            rot.inertial_to_fixed(t, &r_rel)
        } else {
            r_rel
        };

        let mut a_fixed = [0.0; 3];
        self.field
            .acceleration_correction_fixed(&r_fixed, &mut a_fixed);

        let a_inertial = if let Some(ref rot) = self.rotation_provider {
            rot.fixed_to_inertial(t, &a_fixed)
        } else {
            a_fixed
        };

        a_out[0] += a_inertial[0];
        a_out[1] += a_inertial[1];
        a_out[2] += a_inertial[2];
    }

    fn acceleration_with_context(
        &self,
        t: f64,
        r: &[f64; 3],
        _v: &[f64; 3],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        let r_rel = if let Some(ref prov) = self.cb_provider {
            let cb = prov.position_at_in_step(t, step);
            [r[0] - cb[0], r[1] - cb[1], r[2] - cb[2]]
        } else {
            *r
        };

        let r_fixed = if let Some(ref rot) = self.rotation_provider {
            rot.inertial_to_fixed_in_step(t, &r_rel, step)
        } else {
            r_rel
        };

        let mut a_fixed = [0.0; 3];
        self.field
            .acceleration_correction_fixed(&r_fixed, &mut a_fixed);

        let a_inertial = if let Some(ref rot) = self.rotation_provider {
            rot.fixed_to_inertial_in_step(t, &a_fixed, step)
        } else {
            a_fixed
        };

        a_out[0] += a_inertial[0];
        a_out[1] += a_inertial[1];
        a_out[2] += a_inertial[2];
    }
}

/// Backward-compatible zonal perturbation wrapper.
pub struct ZonalHarmonics {
    inner: GravityModelPerturbation,
}

impl ZonalHarmonics {
    pub fn new(
        mu: f64,
        body_radius_km: f64,
        j_coeffs: Vec<f64>,
        pole_ra_deg: f64,
        pole_dec_deg: f64,
        cb_provider: Option<Arc<EphemerisProvider>>,
    ) -> Self {
        let field = Box::new(ZonalFieldModel::new(mu, body_radius_km, j_coeffs));
        let rotation = Arc::new(RotationProvider::from_pole_ra_dec(
            pole_ra_deg,
            pole_dec_deg,
        ));
        let inner =
            GravityModelPerturbation::new(field, cb_provider, Some(rotation), "gravity.zonal");
        Self { inner }
    }
}

impl Perturbation for ZonalHarmonics {
    fn term_id(&self) -> &'static str {
        self.inner.term_id()
    }

    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]) {
        self.inner.acceleration(t, r, v, a_out);
    }
}

#[cfg(test)]
mod tests {
    use super::{GravityFieldModel, ZonalFieldModel};

    #[test]
    fn j2_specialization_matches_generic_path() {
        let model = ZonalFieldModel::new(398600.4418, 6378.1363, vec![1.08262668e-3]);
        let r_fixed = [7000.0, -1200.0, 900.0];
        let mut specialized = [0.0; 3];
        let mut generic = [0.0; 3];

        model.acceleration_correction_fixed_j2(1.08262668e-3, &r_fixed, &mut specialized);
        model.acceleration_correction_fixed_generic(&r_fixed, &mut generic);

        for i in 0..3 {
            assert!((specialized[i] - generic[i]).abs() < 1.0e-12);
        }
    }

    #[test]
    fn j2_dispatch_produces_finite_acceleration() {
        let model = ZonalFieldModel::new(398600.4418, 6378.1363, vec![1.08262668e-3]);
        let mut accel = [0.0; 3];
        model.acceleration_correction_fixed(&[7000.0, 0.0, 500.0], &mut accel);
        assert!(accel.into_iter().all(f64::is_finite));
    }
}
