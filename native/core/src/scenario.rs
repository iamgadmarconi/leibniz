use crate::{
    cr3bp,
    dynamics::{Cr3bpScaling, ModelSpec, perturbations::srp::EclipseModel as SrpEclipseModel},
    errors::{LeibnizError, LeibnizResult},
    numerics::cmp::eq_option_f64,
    units::GravParam,
    validation::{Validatable, Validated},
};

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct BodyId(String);

impl BodyId {
    pub fn new(value: impl Into<String>) -> LeibnizResult<Self> {
        let value = value.into();
        let canonical = value
            .split_whitespace()
            .collect::<Vec<_>>()
            .join("_")
            .to_ascii_lowercase();
        if canonical.is_empty() {
            return Err(LeibnizError::validation(
                "scenario body id must be non-empty",
            ));
        }
        Ok(Self(canonical))
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

#[derive(Debug, Clone)]
pub enum DynamicsSpec {
    TwoBody,
    Cr3bp {
        system: cr3bp::Cr3bpDynamicSystem,
    },
    NBody,
    Hamiltonian {
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    },
}

impl PartialEq for DynamicsSpec {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::TwoBody, Self::TwoBody) => true,
            (Self::Cr3bp { system: lhs_system }, Self::Cr3bp { system: rhs_system }) => {
                lhs_system == rhs_system
            }
            (Self::NBody, Self::NBody) => true,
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
            Self::TwoBody => Err(LeibnizError::validation(
                "two-body scenario dynamics require Context-backed body resolution",
            )),
            Self::Cr3bp { system } => Ok(ModelSpec::Cr3bp {
                mu: GravParam::new(system.mu),
                scaling: Some(Cr3bpScaling {
                    l_star: system.distance_scale_km,
                    t_star: system.time_scale_s(),
                }),
            }),
            Self::NBody => Err(LeibnizError::validation(
                "n-body scenario dynamics require Context-backed ephemeris resolution",
            )),
            Self::Hamiltonian { jac_h, clmo } => {
                crate::dynamics::request::build_hamiltonian_model_spec(jac_h.clone(), clmo.clone())
            }
        }
    }

    pub fn expected_dim(&self) -> usize {
        match self {
            Self::TwoBody | Self::Cr3bp { .. } | Self::NBody | Self::Hamiltonian { .. } => 6,
        }
    }

    fn scenario_perturbation_error(&self) -> Option<&'static str> {
        match self {
            Self::Hamiltonian { .. } => {
                Some("hamiltonian dynamics does not support scenario perturbations")
            }
            _ => None,
        }
    }

    fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::TwoBody => Ok(()),
            Self::Cr3bp { system } => system.validate(),
            Self::NBody => Ok(()),
            Self::Hamiltonian { jac_h, clmo } => {
                crate::polynomial::PolynomialSystem::validate_runtime_data(jac_h, clmo)
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AtmosphereModelId {
    Exponential,
    Nrlmsis21,
}

impl AtmosphereModelId {
    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "exponential" => Some(Self::Exponential),
            "nrlmsis21" => Some(Self::Nrlmsis21),
            _ => None,
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Exponential => "exponential",
            Self::Nrlmsis21 => "nrlmsis21",
        }
    }

    pub fn supported_ids() -> &'static [&'static str] {
        &["exponential", "nrlmsis21"]
    }
}

#[derive(Debug, Clone)]
pub struct GravityPerturbationDecl {
    pub body: BodyId,
    pub degree: usize,
}

impl PartialEq for GravityPerturbationDecl {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body && self.degree == other.degree
    }
}

impl Eq for GravityPerturbationDecl {}

#[derive(Debug, Clone)]
pub struct Egm2008PerturbationDecl {
    pub body: BodyId,
    pub degree: usize,
    pub order: Option<usize>,
}

impl PartialEq for Egm2008PerturbationDecl {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body && self.degree == other.degree && self.order == other.order
    }
}

impl Eq for Egm2008PerturbationDecl {}

#[derive(Debug, Clone)]
pub struct DragPerturbationDecl {
    pub body: BodyId,
    pub atmosphere_model: AtmosphereModelId,
}

impl PartialEq for DragPerturbationDecl {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body && self.atmosphere_model == other.atmosphere_model
    }
}

impl Eq for DragPerturbationDecl {}

#[derive(Debug, Clone)]
pub struct SrpPerturbationDecl {
    pub body: BodyId,
    pub eclipse_model: SrpEclipseModel,
}

impl PartialEq for SrpPerturbationDecl {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body && self.eclipse_model == other.eclipse_model
    }
}

impl Eq for SrpPerturbationDecl {}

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

/// Declarative scenario value object validated at construction.
///
/// ```compile_fail
/// use native_core::scenario::ScenarioSpec;
///
/// fn mutate(spec: &mut ScenarioSpec) {
///     spec.frame = "ICRF".into();
/// }
/// ```
#[derive(Debug, Clone)]
pub struct ScenarioSpec {
    dynamics: DynamicsSpec,
    frame: String,
    epoch_et: Option<f64>,
    central_body: Option<BodyId>,
    body_ids: Vec<BodyId>,
    environment_body_ids: Vec<BodyId>,
    rotation_body_ids: Vec<BodyId>,
    perturbations: Vec<PerturbationSpec>,
}

impl PartialEq for ScenarioSpec {
    fn eq(&self, other: &Self) -> bool {
        self.dynamics == other.dynamics
            && self.frame == other.frame
            && eq_option_f64(self.epoch_et, other.epoch_et)
            && self.central_body == other.central_body
            && self.body_ids == other.body_ids
            && self.environment_body_ids == other.environment_body_ids
            && self.rotation_body_ids == other.rotation_body_ids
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
            environment_body_ids: Vec::new(),
            rotation_body_ids: Vec::new(),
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
        for body_id in &self.rotation_body_ids {
            if self.body_ids.contains(body_id) || self.environment_body_ids.contains(body_id) {
                continue;
            }
            return Err(LeibnizError::validation(format!(
                "scenario rotation body '{}' must appear in body_ids or environment_body_ids",
                body_id.as_str()
            )));
        }
        if matches!(self.dynamics, DynamicsSpec::NBody) {
            if self.epoch_et.is_none() {
                return Err(LeibnizError::validation(
                    "n-body scenario dynamics require epoch_et",
                ));
            }
        }
        match &self.dynamics {
            DynamicsSpec::TwoBody | DynamicsSpec::NBody => {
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
            DynamicsSpec::Hamiltonian { .. } => {}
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

    pub fn dynamics(&self) -> &DynamicsSpec {
        &self.dynamics
    }

    pub fn frame(&self) -> &str {
        &self.frame
    }

    pub fn epoch_et(&self) -> Option<f64> {
        self.epoch_et
    }

    pub fn central_body(&self) -> Option<&BodyId> {
        self.central_body.as_ref()
    }

    pub fn body_ids(&self) -> &[BodyId] {
        &self.body_ids
    }

    pub(crate) fn environment_body_ids(&self) -> &[BodyId] {
        &self.environment_body_ids
    }

    pub(crate) fn rotation_body_ids(&self) -> &[BodyId] {
        &self.rotation_body_ids
    }

    pub fn perturbations(&self) -> &[PerturbationSpec] {
        &self.perturbations
    }

    pub(crate) fn with_environment_requirements<'a>(
        &self,
        environment_body_ids: impl IntoIterator<Item = &'a BodyId>,
        rotation_body_ids: impl IntoIterator<Item = &'a BodyId>,
    ) -> LeibnizResult<Validated<Self>> {
        let mut spec = self.clone();

        for body_id in environment_body_ids {
            if !spec.body_ids.contains(body_id) && !spec.environment_body_ids.contains(body_id) {
                spec.environment_body_ids.push(body_id.clone());
            }
        }

        for body_id in rotation_body_ids {
            if !spec.body_ids.contains(body_id) && !spec.environment_body_ids.contains(body_id) {
                spec.environment_body_ids.push(body_id.clone());
            }
            if !spec.rotation_body_ids.contains(body_id) {
                spec.rotation_body_ids.push(body_id.clone());
            }
        }

        <Self as Validatable>::validate(spec)
    }

    pub(crate) fn to_model_spec(&self) -> LeibnizResult<ModelSpec> {
        self.dynamics.to_model_spec()
    }

    pub fn origin(&self) -> LeibnizResult<ScenarioOrigin> {
        match &self.dynamics {
            DynamicsSpec::Cr3bp { system } => Ok(ScenarioOrigin::SystemBarycenter {
                primary: BodyId::new(system.primary.clone())?,
                secondary: BodyId::new(system.secondary.clone())?,
            }),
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
        AtmosphereModelId, BodyId, DragPerturbationDecl, DynamicsSpec, GravityPerturbationDecl,
        PerturbationSpec, ScenarioSpec, SrpPerturbationDecl,
    };
    use crate::{
        cr3bp::Cr3bpDynamicSystem,
        dynamics::{ModelSpec, perturbations::srp::EclipseModel as SrpEclipseModel},
    };

    fn body(id: &str) -> BodyId {
        BodyId::new(id).expect("body id should build")
    }

    fn two_body_dynamics() -> DynamicsSpec {
        DynamicsSpec::TwoBody
    }

    fn gravity(body_id: &str) -> PerturbationSpec {
        PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
            body: body(body_id),
            degree: 2,
        })
    }

    fn drag(body_id: &str) -> PerturbationSpec {
        PerturbationSpec::Drag(DragPerturbationDecl {
            body: body(body_id),
            atmosphere_model: AtmosphereModelId::Exponential,
        })
    }

    fn srp(body_id: &str) -> PerturbationSpec {
        PerturbationSpec::Srp(SrpPerturbationDecl {
            body: body(body_id),
            eclipse_model: SrpEclipseModel::Conical,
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
    fn body_id_normalizes_case_and_whitespace_to_canonical_key() {
        let earth = BodyId::new("  Earth  ").expect("body id should canonicalize");
        let jupiter_barycenter =
            BodyId::new("Jupiter   Barycenter").expect("body id should canonicalize");

        assert_eq!(earth.as_str(), "earth");
        assert_eq!(jupiter_barycenter.as_str(), "jupiter_barycenter");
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
            DynamicsSpec::TwoBody,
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
            DynamicsSpec::TwoBody,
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
    fn cr3bp_scenario_uses_typed_dynamic_system_origin() {
        let system = Cr3bpDynamicSystem::new("mars", "phobos", 42828.375816, 0.0007112, 9376.0)
            .expect("dynamic system should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: system.clone(),
            },
            "MARS_PHOBOS_ROT",
            None,
            None,
            vec![body("mars"), body("phobos")],
            Vec::new(),
        )
        .expect("typed dynamic system should build a CR3BP scenario");

        assert_eq!(
            scenario.origin().expect("scenario origin should resolve"),
            super::ScenarioOrigin::SystemBarycenter {
                primary: body("mars"),
                secondary: body("phobos"),
            }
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
    fn scenario_spec_can_declare_additional_environment_requirements() {
        let scenario = ScenarioSpec::new(
            two_body_dynamics(),
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth"), body("moon")],
            Vec::new(),
        )
        .expect("scenario should build")
        .into_inner();

        let enriched = scenario
            .with_environment_requirements([body("sun")].iter(), [body("moon")].iter())
            .expect("environment requirements should be tracked declaratively")
            .into_inner();

        assert_eq!(enriched.body_ids(), &[body("earth"), body("moon")]);
        assert_eq!(enriched.environment_body_ids(), &[body("sun")]);
        assert_eq!(enriched.rotation_body_ids(), &[body("moon")]);
    }

    #[test]
    fn declarative_zonal_gravity_perturbation_keeps_only_body_and_degree() {
        let spec = PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
            body: body("earth"),
            degree: 4,
        });

        match spec {
            PerturbationSpec::ZonalGravity(decl) => {
                assert_eq!(decl.body, body("earth"));
                assert_eq!(decl.degree, 4);
            }
            other => panic!("expected declarative zonal gravity variant, got {other:?}"),
        }
    }

    #[test]
    fn declarative_drag_perturbation_keeps_only_body_and_model_selection() {
        let spec = PerturbationSpec::Drag(DragPerturbationDecl {
            body: body("earth"),
            atmosphere_model: AtmosphereModelId::Nrlmsis21,
        });

        match spec {
            PerturbationSpec::Drag(decl) => {
                assert_eq!(decl.body, body("earth"));
                assert_eq!(decl.atmosphere_model, AtmosphereModelId::Nrlmsis21);
            }
            other => panic!("expected declarative drag variant, got {other:?}"),
        }
    }

    #[test]
    fn cr3bp_dynamics_preserves_named_system_scaling_in_model_spec() {
        let earth_moon =
            crate::cr3bp::named_system("earth_moon").expect("earth_moon should resolve");
        let dynamics = DynamicsSpec::Cr3bp {
            system: Cr3bpDynamicSystem::from_static(&earth_moon),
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
