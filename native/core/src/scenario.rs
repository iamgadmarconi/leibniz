use std::collections::HashMap;

use crate::{
    atmosphere::AtmosphereConfig,
    cr3bp,
    dynamics::{
        Cr3bpScaling, ModelSpec,
        perturbations::{DragConfig, PerturbationConfig, srp::EclipseModel as SrpEclipseModel},
    },
    errors::{LeibnizError, LeibnizResult},
    jit::JitSystem,
    numerics::cmp::{
        eq_f64, eq_f64_array, eq_f64_array7, eq_f64_slice, eq_hashmap_f64, eq_option_f64,
        eq_optional_arc_slice,
    },
    spacecraft::Spacecraft,
    units::{AngleDeg, AreaM2, BodyRadiusKm, GravParam, MassKg},
    validation::{Validatable, Validated},
};

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct BodyId(String);

impl BodyId {
    pub fn new(value: impl Into<String>) -> LeibnizResult<Self> {
        let value = value.into();
        if value.trim().is_empty() {
            return Err(LeibnizError::validation(
                "scenario body id must be non-empty",
            ));
        }
        Ok(Self(value))
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

fn eq_exponential_atmosphere(
    lhs: &crate::atmosphere::ExponentialAtmosphereConfig,
    rhs: &crate::atmosphere::ExponentialAtmosphereConfig,
) -> bool {
    eq_f64(lhs.rho0, rhs.rho0)
        && eq_f64(lhs.h0, rhs.h0)
        && eq_f64(lhs.scale_height, rhs.scale_height)
}

fn eq_atmosphere(lhs: &AtmosphereConfig, rhs: &AtmosphereConfig) -> bool {
    match (lhs, rhs) {
        (AtmosphereConfig::Exponential(lhs), AtmosphereConfig::Exponential(rhs)) => {
            eq_exponential_atmosphere(lhs, rhs)
        }
        (AtmosphereConfig::Nrlmsis21(lhs), AtmosphereConfig::Nrlmsis21(rhs)) => {
            eq_f64(lhs.f107, rhs.f107)
                && eq_f64(lhs.f107a, rhs.f107a)
                && eq_f64(lhs.ap, rhs.ap)
                && match (&lhs.ap_history, &rhs.ap_history) {
                    (Some(lhs), Some(rhs)) => eq_f64_array7(lhs, rhs),
                    (None, None) => true,
                    _ => false,
                }
                && eq_f64(lhs.epoch_day, rhs.epoch_day)
                && eq_f64(lhs.epoch_utsec, rhs.epoch_utsec)
                && eq_optional_arc_slice(
                    lhs.weather_sample_times.as_deref(),
                    rhs.weather_sample_times.as_deref(),
                )
                && eq_optional_arc_slice(lhs.f107_series.as_deref(), rhs.f107_series.as_deref())
                && eq_optional_arc_slice(lhs.f107a_series.as_deref(), rhs.f107a_series.as_deref())
                && eq_optional_arc_slice(
                    lhs.ap_series_flat.as_deref(),
                    rhs.ap_series_flat.as_deref(),
                )
                && lhs.allow_fallback == rhs.allow_fallback
                && eq_exponential_atmosphere(&lhs.fallback, &rhs.fallback)
        }
        _ => false,
    }
}

#[derive(Debug, Clone)]
pub enum DynamicsSpec {
    TwoBody {
        mu: GravParam,
    },
    Cr3bp {
        system: Option<String>,
        primary: Option<BodyId>,
        secondary: Option<BodyId>,
        mu: Option<GravParam>,
    },
    NBody,
    Hamiltonian {
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    },
    Custom {
        equations: Vec<String>,
        constants: HashMap<String, f64>,
    },
}

impl PartialEq for DynamicsSpec {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::TwoBody { mu: lhs }, Self::TwoBody { mu: rhs }) => eq_f64(lhs.raw(), rhs.raw()),
            (
                Self::Cr3bp {
                    system: lhs_system,
                    primary: lhs_primary,
                    secondary: lhs_secondary,
                    mu: lhs_mu,
                },
                Self::Cr3bp {
                    system: rhs_system,
                    primary: rhs_primary,
                    secondary: rhs_secondary,
                    mu: rhs_mu,
                },
            ) => {
                lhs_system == rhs_system
                    && lhs_primary == rhs_primary
                    && lhs_secondary == rhs_secondary
                    && eq_option_f64(
                        lhs_mu.as_ref().map(|mu| mu.raw()),
                        rhs_mu.as_ref().map(|mu| mu.raw()),
                    )
            }
            (Self::NBody, Self::NBody) => true,
            (
                Self::Custom {
                    equations: lhs_equations,
                    constants: lhs_constants,
                },
                Self::Custom {
                    equations: rhs_equations,
                    constants: rhs_constants,
                },
            ) => lhs_equations == rhs_equations && eq_hashmap_f64(lhs_constants, rhs_constants),
            (
                Self::Hamiltonian {
                    jac_h: lhs_jac_h,
                    clmo: lhs_clmo,
                },
                Self::Hamiltonian {
                    jac_h: rhs_jac_h,
                    clmo: rhs_clmo,
                },
            ) => lhs_jac_h == rhs_jac_h && lhs_clmo == rhs_clmo,
            _ => false,
        }
    }
}

impl Eq for DynamicsSpec {}

impl DynamicsSpec {
    pub(crate) fn to_model_spec(&self) -> LeibnizResult<ModelSpec> {
        match self {
            Self::TwoBody { mu } => Ok(ModelSpec::TwoBody { mu: *mu }),
            Self::Cr3bp { system, mu, .. } => {
                let resolved_system = system
                    .as_deref()
                    .map(cr3bp::systems::named_system)
                    .transpose()?;
                let resolved_mu = match (resolved_system, mu) {
                    (_, Some(value)) => *value,
                    (Some(system), None) => GravParam::new(system.mu),
                    (None, None) => {
                        return Err(LeibnizError::validation(
                            "cr3bp dynamics requires a system or mu",
                        ));
                    }
                };
                let scaling = resolved_system.map(|system| Cr3bpScaling {
                    l_star: system.distance_scale_km,
                    t_star: system.time_scale_s(),
                });
                Ok(ModelSpec::Cr3bp {
                    mu: resolved_mu,
                    scaling,
                })
            }
            Self::NBody => Err(LeibnizError::validation(
                "n-body scenario dynamics require Context-backed ephemeris resolution",
            )),
            Self::Hamiltonian { jac_h, clmo } => {
                crate::dynamics::request::build_hamiltonian_model_spec(jac_h.clone(), clmo.clone())
            }
            Self::Custom { .. } => Err(LeibnizError::validation(
                "custom scenario dynamics require PropagationService preparation",
            )),
        }
    }

    pub fn expected_dim(&self) -> usize {
        match self {
            Self::TwoBody { .. } | Self::Cr3bp { .. } | Self::NBody | Self::Hamiltonian { .. } => 6,
            Self::Custom { equations, .. } => equations.len(),
        }
    }

    fn scenario_perturbation_error(&self) -> Option<&'static str> {
        match self {
            Self::Custom { .. } => Some("custom dynamics does not support scenario perturbations"),
            Self::Hamiltonian { .. } => {
                Some("hamiltonian dynamics does not support scenario perturbations")
            }
            _ => None,
        }
    }

    fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::TwoBody { mu } => {
                if !mu.raw().is_finite() || mu.raw() <= 0.0 {
                    return Err(LeibnizError::validation(
                        "two-body mu must be a finite positive number",
                    ));
                }
                Ok(())
            }
            Self::Cr3bp {
                system,
                primary,
                secondary,
                mu,
            } => {
                if system.as_ref().is_none_or(|value| value.trim().is_empty()) && mu.is_none() {
                    return Err(LeibnizError::validation(
                        "cr3bp dynamics requires a system or mu",
                    ));
                }
                if let Some(mu) = mu
                    && (!mu.raw().is_finite() || mu.raw() <= 0.0 || mu.raw() >= 1.0)
                {
                    return Err(LeibnizError::validation(
                        "cr3bp mu must be finite and in the open interval (0, 1)",
                    ));
                }
                if let Some(system) = system
                    && system.trim().is_empty()
                {
                    return Err(LeibnizError::validation(
                        "cr3bp system must be non-empty when provided",
                    ));
                }
                if let Some(system_id) = system {
                    let resolved = cr3bp::systems::named_system(system_id)?;
                    if let Some(primary) = primary
                        && !primary.as_str().eq_ignore_ascii_case(resolved.primary)
                    {
                        return Err(LeibnizError::validation(format!(
                            "cr3bp primary body '{}' must match named system '{}'",
                            primary.as_str(),
                            resolved.primary
                        )));
                    }
                    if let Some(secondary) = secondary
                        && !secondary.as_str().eq_ignore_ascii_case(resolved.secondary)
                    {
                        return Err(LeibnizError::validation(format!(
                            "cr3bp secondary body '{}' must match named system '{}'",
                            secondary.as_str(),
                            resolved.secondary
                        )));
                    }
                }
                Ok(())
            }
            Self::NBody => Ok(()),
            Self::Hamiltonian { jac_h, clmo } => {
                crate::polynomial::PolynomialSystem::validate_runtime_data(jac_h, clmo)
            }
            Self::Custom {
                equations,
                constants,
            } => {
                if equations.is_empty() {
                    return Err(LeibnizError::validation(
                        "custom dynamics requires at least one equation",
                    ));
                }
                if equations.iter().any(|equation| equation.trim().is_empty()) {
                    return Err(LeibnizError::validation(
                        "custom dynamics equations must be non-empty",
                    ));
                }
                if constants.keys().any(|name| name.trim().is_empty()) {
                    return Err(LeibnizError::validation(
                        "custom dynamics constant names must be non-empty",
                    ));
                }
                if constants.values().any(|value| !value.is_finite()) {
                    return Err(LeibnizError::validation(
                        "custom dynamics constant values must be finite",
                    ));
                }

                let expr_refs = equations.iter().map(String::as_str).collect::<Vec<_>>();
                JitSystem::compile(&expr_refs, constants).map(|_| ())
            }
        }
    }
}

#[derive(Debug, Clone)]
pub enum GravityModel {
    Zonal {
        j_coeffs: Vec<f64>,
        pole_ra: AngleDeg,
        pole_dec: AngleDeg,
    },
    Egm2008 {
        coeff_path: String,
        degree: usize,
        order: usize,
    },
}

impl PartialEq for GravityModel {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (
                Self::Zonal {
                    j_coeffs: lhs_j_coeffs,
                    pole_ra: lhs_pole_ra,
                    pole_dec: lhs_pole_dec,
                },
                Self::Zonal {
                    j_coeffs: rhs_j_coeffs,
                    pole_ra: rhs_pole_ra,
                    pole_dec: rhs_pole_dec,
                },
            ) => {
                eq_f64_slice(lhs_j_coeffs, rhs_j_coeffs)
                    && eq_f64(lhs_pole_ra.raw(), rhs_pole_ra.raw())
                    && eq_f64(lhs_pole_dec.raw(), rhs_pole_dec.raw())
            }
            (
                Self::Egm2008 {
                    coeff_path: lhs_coeff_path,
                    degree: lhs_degree,
                    order: lhs_order,
                },
                Self::Egm2008 {
                    coeff_path: rhs_coeff_path,
                    degree: rhs_degree,
                    order: rhs_order,
                },
            ) => {
                lhs_coeff_path == rhs_coeff_path
                    && lhs_degree == rhs_degree
                    && lhs_order == rhs_order
            }
            _ => false,
        }
    }
}

impl Eq for GravityModel {}

#[derive(Debug, Clone)]
pub struct ZonalGravityOverrides {
    pub body_mu: GravParam,
    pub body_radius: BodyRadiusKm,
    pub j_coeffs: Vec<f64>,
    pub pole_ra: AngleDeg,
    pub pole_dec: AngleDeg,
}

impl PartialEq for ZonalGravityOverrides {
    fn eq(&self, other: &Self) -> bool {
        eq_f64(self.body_mu.raw(), other.body_mu.raw())
            && eq_f64(self.body_radius.raw(), other.body_radius.raw())
            && eq_f64_slice(&self.j_coeffs, &other.j_coeffs)
            && eq_f64(self.pole_ra.raw(), other.pole_ra.raw())
            && eq_f64(self.pole_dec.raw(), other.pole_dec.raw())
    }
}

impl Eq for ZonalGravityOverrides {}

#[derive(Debug, Clone)]
pub struct GravityBodyOverrides {
    pub body_mu: GravParam,
    pub body_radius: BodyRadiusKm,
}

impl PartialEq for GravityBodyOverrides {
    fn eq(&self, other: &Self) -> bool {
        eq_f64(self.body_mu.raw(), other.body_mu.raw())
            && eq_f64(self.body_radius.raw(), other.body_radius.raw())
    }
}

impl Eq for GravityBodyOverrides {}

#[derive(Debug, Clone)]
pub struct DragResolutionOverrides {
    pub body_radius_km: BodyRadiusKm,
    pub omega: [f64; 3],
}

impl PartialEq for DragResolutionOverrides {
    fn eq(&self, other: &Self) -> bool {
        eq_f64(self.body_radius_km.raw(), other.body_radius_km.raw())
            && eq_f64_array(&self.omega, &other.omega)
    }
}

impl Eq for DragResolutionOverrides {}

#[derive(Debug, Clone)]
pub struct SrpResolutionOverrides {
    pub occulting_body_radius_km: BodyRadiusKm,
    pub sun_radius_km: BodyRadiusKm,
}

impl PartialEq for SrpResolutionOverrides {
    fn eq(&self, other: &Self) -> bool {
        eq_f64(
            self.occulting_body_radius_km.raw(),
            other.occulting_body_radius_km.raw(),
        ) && eq_f64(self.sun_radius_km.raw(), other.sun_radius_km.raw())
    }
}

impl Eq for SrpResolutionOverrides {}

#[derive(Debug, Clone)]
pub struct GravityPerturbationDecl {
    pub body: BodyId,
    pub degree: usize,
    pub overrides: Option<ZonalGravityOverrides>,
}

impl PartialEq for GravityPerturbationDecl {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body && self.degree == other.degree && self.overrides == other.overrides
    }
}

impl Eq for GravityPerturbationDecl {}

#[derive(Debug, Clone)]
pub struct Egm2008PerturbationDecl {
    pub body: BodyId,
    pub degree: usize,
    pub order: Option<usize>,
    pub coeff_path: Option<String>,
    pub body_overrides: Option<GravityBodyOverrides>,
}

impl PartialEq for Egm2008PerturbationDecl {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && self.degree == other.degree
            && self.order == other.order
            && self.coeff_path == other.coeff_path
            && self.body_overrides == other.body_overrides
    }
}

impl Eq for Egm2008PerturbationDecl {}

#[derive(Debug, Clone)]
pub struct DragPerturbationDecl {
    pub body: BodyId,
    pub atmosphere: AtmosphereConfig,
    pub overrides: Option<DragResolutionOverrides>,
}

impl PartialEq for DragPerturbationDecl {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && eq_atmosphere(&self.atmosphere, &other.atmosphere)
            && self.overrides == other.overrides
    }
}

impl Eq for DragPerturbationDecl {}

#[derive(Debug, Clone)]
pub struct SrpPerturbationDecl {
    pub body: BodyId,
    pub eclipse_model: SrpEclipseModel,
    pub overrides: Option<SrpResolutionOverrides>,
}

impl PartialEq for SrpPerturbationDecl {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && self.eclipse_model == other.eclipse_model
            && self.overrides == other.overrides
    }
}

impl Eq for SrpPerturbationDecl {}

#[derive(Debug, Clone)]
pub struct GravityPerturbationSpec {
    pub body: BodyId,
    pub body_mu: GravParam,
    pub body_radius: BodyRadiusKm,
    pub model: GravityModel,
}

impl PartialEq for GravityPerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && eq_f64(self.body_mu.raw(), other.body_mu.raw())
            && eq_f64(self.body_radius.raw(), other.body_radius.raw())
            && self.model == other.model
    }
}

impl Eq for GravityPerturbationSpec {}

#[derive(Debug, Clone)]
pub struct DragPerturbationSpec {
    pub body: BodyId,
    pub body_radius_km: BodyRadiusKm,
    pub omega: [f64; 3],
    pub atmosphere: AtmosphereConfig,
}

impl PartialEq for DragPerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && eq_f64(self.body_radius_km.raw(), other.body_radius_km.raw())
            && eq_f64_array(&self.omega, &other.omega)
            && eq_atmosphere(&self.atmosphere, &other.atmosphere)
    }
}

impl Eq for DragPerturbationSpec {}

#[derive(Debug, Clone)]
pub struct SrpPerturbationSpec {
    pub body: BodyId,
    pub occulting_body_radius_km: BodyRadiusKm,
    pub sun_radius_km: BodyRadiusKm,
    pub eclipse_model: SrpEclipseModel,
}

impl PartialEq for SrpPerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && eq_f64(
                self.occulting_body_radius_km.raw(),
                other.occulting_body_radius_km.raw(),
            )
            && eq_f64(self.sun_radius_km.raw(), other.sun_radius_km.raw())
            && self.eclipse_model == other.eclipse_model
    }
}

impl Eq for SrpPerturbationSpec {}

#[derive(Debug, Clone)]
pub enum ResolvedPerturbationSpec {
    Gravity(GravityPerturbationSpec),
    Drag(DragPerturbationSpec),
    Srp(SrpPerturbationSpec),
}

impl PartialEq for ResolvedPerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Gravity(lhs), Self::Gravity(rhs)) => lhs == rhs,
            (Self::Drag(lhs), Self::Drag(rhs)) => lhs == rhs,
            (Self::Srp(lhs), Self::Srp(rhs)) => lhs == rhs,
            _ => false,
        }
    }
}

impl Eq for ResolvedPerturbationSpec {}

impl ResolvedPerturbationSpec {
    pub fn body_id(&self) -> &BodyId {
        match self {
            Self::Gravity(spec) => &spec.body,
            Self::Drag(spec) => &spec.body,
            Self::Srp(spec) => &spec.body,
        }
    }

    pub fn to_config(&self, spacecraft: &Spacecraft) -> PerturbationConfig {
        match self {
            Self::Gravity(spec) => match &spec.model {
                GravityModel::Zonal {
                    j_coeffs,
                    pole_ra,
                    pole_dec,
                } => PerturbationConfig::ZonalHarmonics {
                    body: spec.body.clone(),
                    body_mu: spec.body_mu,
                    body_radius: spec.body_radius,
                    j_coeffs: j_coeffs.clone(),
                    pole_ra: *pole_ra,
                    pole_dec: *pole_dec,
                },
                GravityModel::Egm2008 {
                    coeff_path,
                    degree,
                    order,
                } => PerturbationConfig::Egm2008 {
                    body: spec.body.clone(),
                    body_mu: spec.body_mu,
                    body_radius: spec.body_radius,
                    coeff_path: coeff_path.clone(),
                    degree: *degree,
                    order: *order,
                },
            },
            Self::Drag(spec) => PerturbationConfig::Drag {
                body: spec.body.clone(),
                drag: DragConfig {
                    cd: spacecraft.physical.cd,
                    area_m2: AreaM2::new(spacecraft.physical.area_m2),
                    mass_kg: MassKg::new(spacecraft.physical.mass_kg),
                    body_radius_km: spec.body_radius_km,
                    omega: spec.omega,
                },
                atmosphere: spec.atmosphere.clone(),
            },
            Self::Srp(spec) => PerturbationConfig::Srp {
                occulting_body: spec.body.clone(),
                cr: spacecraft.physical.cr,
                area_m2: AreaM2::new(spacecraft.physical.area_m2),
                mass_kg: MassKg::new(spacecraft.physical.mass_kg),
                occulting_body_radius_km: spec.occulting_body_radius_km,
                sun_radius_km: spec.sun_radius_km,
                eclipse_model: spec.eclipse_model,
            },
        }
    }
}

#[derive(Debug, Clone)]
pub enum PerturbationSpec {
    ZonalGravity(GravityPerturbationDecl),
    Egm2008(Egm2008PerturbationDecl),
    Drag(DragPerturbationDecl),
    Srp(SrpPerturbationDecl),
}

impl PartialEq for PerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::ZonalGravity(lhs), Self::ZonalGravity(rhs)) => lhs == rhs,
            (Self::Egm2008(lhs), Self::Egm2008(rhs)) => lhs == rhs,
            (Self::Drag(lhs), Self::Drag(rhs)) => lhs == rhs,
            (Self::Srp(lhs), Self::Srp(rhs)) => lhs == rhs,
            _ => false,
        }
    }
}

impl Eq for PerturbationSpec {}

impl PerturbationSpec {
    pub fn body_id(&self) -> &BodyId {
        match self {
            Self::ZonalGravity(spec) => &spec.body,
            Self::Egm2008(spec) => &spec.body,
            Self::Drag(spec) => &spec.body,
            Self::Srp(spec) => &spec.body,
        }
    }

    fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::ZonalGravity(spec) => {
                if spec.degree < 2 {
                    return Err(LeibnizError::validation(
                        "zonal harmonics perturbation degree must be at least 2",
                    ));
                }
                if let Some(overrides) = &spec.overrides {
                    if overrides.j_coeffs.is_empty() {
                        return Err(LeibnizError::validation(
                            "zonal harmonics perturbation requires at least one coefficient",
                        ));
                    }
                    if spec.degree != overrides.j_coeffs.len() + 1 {
                        return Err(LeibnizError::validation(
                            "zonal harmonics perturbation degree must match the explicit coefficient count",
                        ));
                    }
                }
                Ok(())
            }
            Self::Egm2008(spec) => {
                if spec.degree < 2 {
                    return Err(LeibnizError::validation(
                        "egm2008 perturbation degree must be at least 2",
                    ));
                }
                if let Some(order) = spec.order
                    && order > spec.degree
                {
                    return Err(LeibnizError::validation(
                        "egm2008 perturbation order must be less than or equal to degree",
                    ));
                }
                if let Some(coeff_path) = &spec.coeff_path
                    && coeff_path.trim().is_empty()
                {
                    return Err(LeibnizError::validation(
                        "egm2008 perturbation requires a non-empty coeff_path when provided",
                    ));
                }
                Ok(())
            }
            Self::Drag(_) | Self::Srp(_) => Ok(()),
        }
    }

    fn kind_name(&self) -> &'static str {
        match self {
            Self::ZonalGravity(_) | Self::Egm2008(_) => "gravity",
            Self::Drag(_) => "drag",
            Self::Srp(_) => "srp",
        }
    }
}

#[derive(Debug, Clone)]
pub struct ScenarioSpec {
    pub dynamics: DynamicsSpec,
    pub frame: String,
    pub epoch_et: Option<f64>,
    pub central_body: Option<BodyId>,
    pub body_ids: Vec<BodyId>,
    pub perturbations: Vec<PerturbationSpec>,
}

impl PartialEq for ScenarioSpec {
    fn eq(&self, other: &Self) -> bool {
        self.dynamics == other.dynamics
            && self.frame == other.frame
            && eq_option_f64(self.epoch_et, other.epoch_et)
            && self.central_body == other.central_body
            && self.body_ids == other.body_ids
            && self.perturbations == other.perturbations
    }
}

impl Eq for ScenarioSpec {}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ScenarioOrigin {
    CentralBody(BodyId),
    SystemBarycenter { primary: BodyId, secondary: BodyId },
}

impl ScenarioSpec {
    pub fn new(
        dynamics: DynamicsSpec,
        frame: impl Into<String>,
        epoch_et: Option<f64>,
        central_body: Option<BodyId>,
        body_ids: Vec<BodyId>,
        perturbations: Vec<PerturbationSpec>,
    ) -> LeibnizResult<Validated<Self>> {
        let spec = Self {
            dynamics,
            frame: frame.into(),
            epoch_et,
            central_body,
            body_ids,
            perturbations,
        };
        <Self as Validatable>::validate(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if self.frame.trim().is_empty() {
            return Err(LeibnizError::validation("scenario frame must be non-empty"));
        }
        if let Some(epoch) = self.epoch_et
            && !epoch.is_finite()
        {
            return Err(LeibnizError::validation(
                "scenario epoch_et must be finite when provided",
            ));
        }
        for perturbation in &self.perturbations {
            if !self.body_ids.contains(perturbation.body_id()) {
                return Err(LeibnizError::validation(format!(
                    "scenario {} perturbation body '{}' must also appear in body_ids",
                    perturbation.kind_name(),
                    perturbation.body_id().as_str()
                )));
            }
        }
        if matches!(self.dynamics, DynamicsSpec::NBody) {
            if self.epoch_et.is_none() {
                return Err(LeibnizError::validation(
                    "n-body scenario dynamics require epoch_et",
                ));
            }
        }
        match &self.dynamics {
            DynamicsSpec::TwoBody { .. } | DynamicsSpec::NBody => {
                if self.body_ids.is_empty() {
                    return Err(LeibnizError::validation(
                        "scenario body_ids must be non-empty",
                    ));
                }
                let central = self
                    .central_body
                    .as_ref()
                    .ok_or_else(|| LeibnizError::validation("scenario central_body is required"))?;
                if !self.body_ids.iter().any(|body| body == central) {
                    return Err(LeibnizError::validation(
                        "scenario central_body must appear in body_ids",
                    ));
                }
            }
            DynamicsSpec::Cr3bp { .. } => {
                let origin = self.origin()?;
                if let ScenarioOrigin::SystemBarycenter { primary, secondary } = origin {
                    for body in [&primary, &secondary] {
                        if !self.body_ids.iter().any(|candidate| candidate == body) {
                            return Err(LeibnizError::validation(format!(
                                "cr3bp body '{}' must appear in body_ids",
                                body.as_str()
                            )));
                        }
                    }
                }
            }
            DynamicsSpec::Hamiltonian { .. } | DynamicsSpec::Custom { .. } => {}
        }
        if !self.perturbations.is_empty()
            && let Some(message) = self.dynamics.scenario_perturbation_error()
        {
            return Err(LeibnizError::validation(message));
        }
        self.dynamics.validate()?;
        for perturbation in &self.perturbations {
            perturbation.validate()?;
        }
        Ok(())
    }

    pub(crate) fn to_model_spec(&self) -> LeibnizResult<ModelSpec> {
        self.dynamics.to_model_spec()
    }

    pub fn origin(&self) -> LeibnizResult<ScenarioOrigin> {
        match &self.dynamics {
            DynamicsSpec::Cr3bp {
                system,
                primary,
                secondary,
                ..
            } => {
                if let Some(system_id) = system {
                    let system = crate::cr3bp::systems::named_system(system_id)?;
                    return Ok(ScenarioOrigin::SystemBarycenter {
                        primary: BodyId::new(system.primary)?,
                        secondary: BodyId::new(system.secondary)?,
                    });
                }
                Ok(ScenarioOrigin::SystemBarycenter {
                    primary: primary.clone().ok_or_else(|| {
                        LeibnizError::validation("cr3bp primary body is required")
                    })?,
                    secondary: secondary.clone().ok_or_else(|| {
                        LeibnizError::validation("cr3bp secondary body is required")
                    })?,
                })
            }
            _ => Ok(ScenarioOrigin::CentralBody(
                self.central_body
                    .clone()
                    .ok_or_else(|| LeibnizError::validation("scenario central_body is required"))?,
            )),
        }
    }

    pub fn expected_dim(&self) -> usize {
        self.dynamics.expected_dim()
    }
}

impl Validatable for ScenarioSpec {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        ScenarioSpec::validate(&self)?;
        Ok(Validated::new(self))
    }
}

#[cfg(test)]
mod tests {
    use super::{
        BodyId, DragPerturbationDecl, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec,
        ScenarioSpec, SrpPerturbationDecl,
    };
    use crate::{
        atmosphere::AtmosphereConfig,
        dynamics::{ModelSpec, perturbations::srp::EclipseModel as SrpEclipseModel},
        units::GravParam,
    };

    fn body(id: &str) -> BodyId {
        BodyId::new(id).expect("body id should build")
    }

    fn two_body_dynamics() -> DynamicsSpec {
        DynamicsSpec::TwoBody {
            mu: GravParam::new(398600.4418),
        }
    }

    fn gravity(body_id: &str) -> PerturbationSpec {
        PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
            body: body(body_id),
            degree: 2,
            overrides: None,
        })
    }

    fn drag(body_id: &str) -> PerturbationSpec {
        PerturbationSpec::Drag(DragPerturbationDecl {
            body: body(body_id),
            atmosphere: AtmosphereConfig::exponential(1.225, 0.0, 8.5),
            overrides: None,
        })
    }

    fn srp(body_id: &str) -> PerturbationSpec {
        PerturbationSpec::Srp(SrpPerturbationDecl {
            body: body(body_id),
            eclipse_model: SrpEclipseModel::Conical,
            overrides: None,
        })
    }

    fn scenario_with_perturbations() -> ScenarioSpec {
        ScenarioSpec::new(
            two_body_dynamics(),
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth"), body("sun")],
            vec![gravity("earth"), drag("earth"), srp("earth")],
        )
        .expect("scenario should build")
        .into_inner()
    }

    #[test]
    fn scenario_spec_rejects_gravity_perturbation_body_not_in_body_ids() {
        let err = ScenarioSpec::new(
            two_body_dynamics(),
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth")],
            vec![gravity("moon")],
        )
        .expect_err("gravity perturbation body outside body_ids should fail");

        assert!(
            err.to_string().contains("gravity") && err.to_string().contains("moon"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn scenario_spec_rejects_drag_perturbation_body_not_in_body_ids() {
        let err = ScenarioSpec::new(
            two_body_dynamics(),
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth")],
            vec![drag("mars")],
        )
        .expect_err("drag perturbation body outside body_ids should fail");

        assert!(
            err.to_string().contains("drag") && err.to_string().contains("mars"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn two_body_scenario_requires_central_body_and_body_membership() {
        let err = ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            "J2000",
            Some(0.0),
            None,
            vec![body("earth")],
            Vec::new(),
        )
        .expect_err("two-body scenario without central_body should fail");

        assert!(
            err.to_string().contains("central_body"),
            "unexpected error: {err}"
        );

        let err = ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            "J2000",
            Some(0.0),
            Some(body("earth")),
            Vec::new(),
            Vec::new(),
        )
        .expect_err("two-body scenario without body_ids should fail");

        assert!(
            err.to_string().contains("body_ids"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn cr3bp_scenario_requires_named_or_explicit_primary_secondary_bodies() {
        let err = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: None,
                primary: None,
                secondary: None,
                mu: Some(GravParam::new(0.0121505856)),
            },
            "EM_ROT",
            None,
            None,
            Vec::new(),
            Vec::new(),
        )
        .expect_err("mu-only cr3bp scenario without primary/secondary should fail");

        assert!(
            err.to_string().contains("primary"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn cr3bp_named_system_rejects_conflicting_explicit_primary_secondary_bodies() {
        let err = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: Some("earth_moon".into()),
                primary: Some(body("mars")),
                secondary: Some(body("phobos")),
                mu: None,
            },
            "EM_ROT",
            None,
            None,
            vec![body("earth"), body("moon"), body("mars"), body("phobos")],
            Vec::new(),
        )
        .expect_err("named CR3BP system should reject conflicting explicit body metadata");

        assert!(
            err.to_string().contains("must match"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn scenario_spec_accepts_when_all_perturbation_bodies_are_in_body_ids() {
        let scenario = ScenarioSpec::new(
            two_body_dynamics(),
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth"), body("sun")],
            vec![gravity("earth"), drag("earth"), srp("earth")],
        );

        assert!(
            scenario.is_ok(),
            "scenario with in-scope perturbation bodies should validate: {scenario:?}"
        );
    }

    #[test]
    fn scenario_spec_structural_equality_matches_identical_values() {
        assert_eq!(scenario_with_perturbations(), scenario_with_perturbations());
    }

    #[test]
    fn scenario_spec_structural_equality_detects_single_field_difference() {
        let baseline = scenario_with_perturbations();
        let mut different = scenario_with_perturbations();
        different.perturbations = vec![gravity("earth"), drag("sun"), srp("earth")];

        assert_ne!(baseline, different);
    }

    #[test]
    fn declarative_zonal_gravity_perturbation_keeps_only_body_and_degree() {
        let spec = PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
            body: body("earth"),
            degree: 4,
            overrides: None,
        });

        match spec {
            PerturbationSpec::ZonalGravity(decl) => {
                assert_eq!(decl.body, body("earth"));
                assert_eq!(decl.degree, 4);
                assert!(decl.overrides.is_none());
            }
            other => panic!("expected declarative zonal gravity variant, got {other:?}"),
        }
    }

    #[test]
    fn cr3bp_dynamics_preserves_named_system_scaling_in_model_spec() {
        let earth_moon =
            crate::cr3bp::named_system("earth_moon").expect("earth_moon should resolve");
        let dynamics = DynamicsSpec::Cr3bp {
            system: Some("earth_moon".into()),
            primary: None,
            secondary: None,
            mu: None,
        };

        match dynamics
            .to_model_spec()
            .expect("cr3bp dynamics should lower to an internal model spec")
        {
            ModelSpec::Cr3bp { mu, scaling } => {
                assert!((mu.raw() - earth_moon.mu).abs() < 1.0e-12);
                let scaling = scaling.expect("named-system cr3bp should preserve scaling");
                assert!((scaling.l_star - earth_moon.distance_scale_km).abs() < 1.0e-12);
                assert!((scaling.t_star - earth_moon.time_scale_s()).abs() < 1.0e-12);
            }
            other => panic!("expected cr3bp model spec, got {other:?}"),
        }
    }

    #[test]
    fn hamiltonian_dynamics_converts_to_internal_model_spec() {
        let tables = crate::polynomial::IndexTables::new(2);
        let q0 = crate::polynomial::ops::poly_variable(0, 2, &tables);
        let p0 = crate::polynomial::ops::poly_variable(3, 2, &tables);
        let q0_sq = crate::polynomial::ops::power(&q0, 2, 2, &tables);
        let p0_sq = crate::polynomial::ops::power(&p0, 2, 2, &tables);

        let mut h = crate::polynomial::ops::zero_list(2, &tables);
        crate::polynomial::ops::add_inplace(
            &mut h,
            &q0_sq,
            crate::polynomial::algebra::C64::new(0.5, 0.0),
            Some(2),
        );
        crate::polynomial::ops::add_inplace(
            &mut h,
            &p0_sq,
            crate::polynomial::algebra::C64::new(0.5, 0.0),
            Some(2),
        );

        let system = crate::polynomial::PolynomialSystem::from_poly(&h, &tables, 1.0e-12)
            .expect("harmonic oscillator polynomial should convert");
        let dynamics = DynamicsSpec::Hamiltonian {
            jac_h: system.jac_h.clone(),
            clmo: system.clmo.clone(),
        };

        match dynamics
            .to_model_spec()
            .expect("hamiltonian dynamics should lower to an internal model spec")
        {
            ModelSpec::Hamiltonian { jac_h, clmo } => {
                assert_eq!(jac_h, system.jac_h);
                assert_eq!(clmo, system.clmo);
            }
            other => panic!("expected Hamiltonian model spec, got {other:?}"),
        }
    }
}
