use std::collections::HashMap;

use crate::{
    atmosphere::AtmosphereConfig,
    cr3bp,
    dynamics::{
        ModelSpec,
        perturbations::{DragConfig, PerturbationConfig, srp::EclipseModel as SrpEclipseModel},
    },
    errors::{LeibnizError, LeibnizResult},
    jit::JitSystem,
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

#[derive(Debug, Clone)]
pub enum DynamicsSpec {
    TwoBody {
        mu: GravParam,
    },
    Cr3bp {
        system: Option<String>,
        mu: Option<GravParam>,
    },
    NBody,
    Custom {
        equations: Vec<String>,
        constants: HashMap<String, f64>,
    },
}

impl DynamicsSpec {
    pub fn to_model_spec(&self) -> LeibnizResult<ModelSpec> {
        match self {
            Self::TwoBody { mu } => Ok(ModelSpec::TwoBody { mu: *mu }),
            Self::Cr3bp { system, mu } => {
                let resolved_mu = match (system.as_deref(), mu) {
                    (_, Some(value)) => *value,
                    (Some(system), None) => {
                        GravParam::new(cr3bp::systems::named_system(system)?.mu)
                    }
                    (None, None) => {
                        return Err(LeibnizError::validation(
                            "cr3bp dynamics requires a system or mu",
                        ));
                    }
                };
                Ok(ModelSpec::Cr3bp {
                    mu: resolved_mu,
                    scaling: None,
                })
            }
            Self::NBody => Err(LeibnizError::validation(
                "n-body scenario dynamics require Context-backed ephemeris resolution",
            )),
            Self::Custom { .. } => Err(LeibnizError::validation(
                "custom scenario dynamics require PropagationService preparation",
            )),
        }
    }

    pub fn expected_dim(&self) -> usize {
        match self {
            Self::TwoBody { .. } | Self::Cr3bp { .. } | Self::NBody => 6,
            Self::Custom { equations, .. } => equations.len(),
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
            Self::Cr3bp { system, mu } => {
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
                Ok(())
            }
            Self::NBody => Ok(()),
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

#[derive(Debug, Clone)]
pub struct GravityPerturbationSpec {
    pub body: BodyId,
    pub body_mu: GravParam,
    pub body_radius: BodyRadiusKm,
    pub model: GravityModel,
}

#[derive(Debug, Clone)]
pub struct DragPerturbationSpec {
    pub body: BodyId,
    pub body_radius_km: BodyRadiusKm,
    pub omega: [f64; 3],
    pub atmosphere: AtmosphereConfig,
}

#[derive(Debug, Clone)]
pub struct SrpPerturbationSpec {
    pub body: BodyId,
    pub occulting_body_radius_km: BodyRadiusKm,
    pub sun_radius_km: BodyRadiusKm,
    pub eclipse_model: SrpEclipseModel,
}

#[derive(Debug, Clone)]
pub enum PerturbationSpec {
    Gravity(GravityPerturbationSpec),
    Drag(DragPerturbationSpec),
    Srp(SrpPerturbationSpec),
}

impl PerturbationSpec {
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
                    body_mu: spec.body_mu,
                    body_radius: spec.body_radius,
                    coeff_path: coeff_path.clone(),
                    degree: *degree,
                    order: *order,
                },
            },
            Self::Drag(spec) => PerturbationConfig::Drag {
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
                cr: spacecraft.physical.cr,
                area_m2: AreaM2::new(spacecraft.physical.area_m2),
                mass_kg: MassKg::new(spacecraft.physical.mass_kg),
                occulting_body_radius_km: spec.occulting_body_radius_km,
                sun_radius_km: spec.sun_radius_km,
                eclipse_model: spec.eclipse_model,
            },
        }
    }

    fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Gravity(spec) => match &spec.model {
                GravityModel::Zonal { j_coeffs, .. } => {
                    if j_coeffs.is_empty() {
                        return Err(LeibnizError::validation(
                            "zonal harmonics perturbation requires at least one coefficient",
                        ));
                    }
                    Ok(())
                }
                GravityModel::Egm2008 { coeff_path, .. } => {
                    if coeff_path.trim().is_empty() {
                        return Err(LeibnizError::validation(
                            "egm2008 perturbation requires a non-empty coeff_path",
                        ));
                    }
                    Ok(())
                }
            },
            Self::Drag(_) | Self::Srp(_) => Ok(()),
        }
    }

    fn kind_name(&self) -> &'static str {
        match self {
            Self::Gravity(_) => "gravity",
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
        if let Some(central_body) = &self.central_body
            && !self.body_ids.iter().any(|body| body == central_body)
        {
            return Err(LeibnizError::validation(format!(
                "scenario central body '{}' must also appear in body_ids",
                central_body.as_str()
            )));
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
            if self.central_body.is_none() {
                return Err(LeibnizError::validation(
                    "n-body scenario dynamics require a central_body",
                ));
            }
            if self.body_ids.is_empty() {
                return Err(LeibnizError::validation(
                    "n-body scenario dynamics require at least one body id",
                ));
            }
        }
        if matches!(self.dynamics, DynamicsSpec::Custom { .. }) && !self.perturbations.is_empty() {
            return Err(LeibnizError::validation(
                "custom dynamics does not support scenario perturbations",
            ));
        }
        self.dynamics.validate()?;
        for perturbation in &self.perturbations {
            perturbation.validate()?;
        }
        Ok(())
    }

    pub fn to_model_spec(&self) -> LeibnizResult<ModelSpec> {
        self.dynamics.to_model_spec()
    }

    pub fn expected_dim(&self) -> usize {
        self.dynamics.expected_dim()
    }

    pub fn to_perturbation_configs(&self, spacecraft: &Spacecraft) -> Vec<PerturbationConfig> {
        self.perturbations
            .iter()
            .map(|perturbation| perturbation.to_config(spacecraft))
            .collect()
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
        BodyId, DragPerturbationSpec, DynamicsSpec, GravityModel, GravityPerturbationSpec,
        PerturbationSpec, ScenarioSpec, SrpPerturbationSpec,
    };
    use crate::{
        atmosphere::AtmosphereConfig,
        dynamics::perturbations::srp::EclipseModel as SrpEclipseModel,
        units::{AngleDeg, BodyRadiusKm, GravParam},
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
        PerturbationSpec::Gravity(GravityPerturbationSpec {
            body: body(body_id),
            body_mu: GravParam::new(398600.4418),
            body_radius: BodyRadiusKm::new(6378.137),
            model: GravityModel::Zonal {
                j_coeffs: vec![1.08263e-3],
                pole_ra: AngleDeg::new(0.0),
                pole_dec: AngleDeg::new(90.0),
            },
        })
    }

    fn drag(body_id: &str) -> PerturbationSpec {
        PerturbationSpec::Drag(DragPerturbationSpec {
            body: body(body_id),
            body_radius_km: BodyRadiusKm::new(6378.137),
            omega: [0.0, 0.0, 7.292_115_9e-5],
            atmosphere: AtmosphereConfig::exponential(1.225, 0.0, 8.5),
        })
    }

    fn srp(body_id: &str) -> PerturbationSpec {
        PerturbationSpec::Srp(SrpPerturbationSpec {
            body: body(body_id),
            occulting_body_radius_km: BodyRadiusKm::new(6378.137),
            sun_radius_km: BodyRadiusKm::new(695700.0),
            eclipse_model: SrpEclipseModel::Conical,
        })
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
}
