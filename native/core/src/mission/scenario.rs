use std::collections::HashSet;

pub use crate::environment::bodies::BodyRegistryKey;
use crate::{
    dynamics::{
        cr3bp,
        dynamics::{Cr3bpScaling, ModelSpec, perturbations::srp::EclipseModel as SrpEclipseModel},
    },
    environment::gravity::SphericalHarmonicTruncation,
    math::numerics::cmp::eq_option_f64,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{Validatable, Validated},
    },
};

/// Maximum body identities retained by one scenario declaration.
pub const MAX_SCENARIO_BODY_IDS: usize = crate::environment::bodies::MAX_BODY_STATE_BATCH_BODIES;
/// Maximum additive perturbation declarations retained by one scenario.
pub const MAX_SCENARIO_PERTURBATIONS: usize =
    crate::dynamics::dynamics::perturbations::diagnostics::MAX_VECTOR_DIAGNOSTIC_TERMS;
/// Maximum aggregate acceleration/torque terms evaluated by one propagation lane.
pub const MAX_SCENARIO_FORCE_TERMS: usize =
    crate::dynamics::dynamics::perturbations::diagnostics::MAX_VECTOR_DIAGNOSTIC_TERMS;
/// Maximum aggregate body-provider sample work admitted by one preflight.
pub const MAX_SCENARIO_BODY_SAMPLE_WORK: usize =
    crate::environment::bodies::MAX_BODY_STATE_BATCH_STATES;
/// Maximum aggregate force-term evaluations admitted by one preflight.
pub const MAX_SCENARIO_FORCE_STAGE_WORK: usize =
    crate::dynamics::integrators::budget::MAX_INTEGRATION_STAGE_WORK;

/// Allocation-free declaration and execution budget for scenario-backed work.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ScenarioWorkBudget;

impl ScenarioWorkBudget {
    /// Validate bounded retained declaration counts before inspecting entries.
    pub fn validate_declaration(
        self,
        body_count: usize,
        perturbation_count: usize,
        force_term_count: usize,
    ) -> LeibnizResult<()> {
        if body_count > MAX_SCENARIO_BODY_IDS {
            return Err(LeibnizError::validation(format!(
                "scenario body_ids has {body_count} entries, exceeding ceiling {MAX_SCENARIO_BODY_IDS}"
            )));
        }
        if perturbation_count > MAX_SCENARIO_PERTURBATIONS {
            return Err(LeibnizError::validation(format!(
                "scenario perturbations has {perturbation_count} entries, exceeding ceiling {MAX_SCENARIO_PERTURBATIONS}"
            )));
        }
        if force_term_count > MAX_SCENARIO_FORCE_TERMS {
            return Err(LeibnizError::validation(format!(
                "scenario aggregate force/diagnostic term count {force_term_count} exceeds ceiling {MAX_SCENARIO_FORCE_TERMS}"
            )));
        }
        Ok(())
    }

    /// Validate the sum of `body count * samples per body * repetitions` work items.
    pub fn validate_body_sample_work<I>(self, work_items: I) -> LeibnizResult<usize>
    where
        I: IntoIterator<Item = (usize, usize, usize)>,
    {
        let work = work_items.into_iter().try_fold(
            0_usize,
            |aggregate, (body_count, samples_per_body, repetitions)| {
                let item_work = body_count
                    .checked_mul(samples_per_body)
                    .and_then(|value| value.checked_mul(repetitions))
                    .ok_or_else(|| {
                        LeibnizError::validation("scenario body-sample work arithmetic overflowed")
                    })?;
                aggregate.checked_add(item_work).ok_or_else(|| {
                    LeibnizError::validation(
                        "scenario aggregate body-sample work arithmetic overflowed",
                    )
                })
            },
        )?;
        if work > MAX_SCENARIO_BODY_SAMPLE_WORK {
            return Err(LeibnizError::validation(format!(
                "scenario aggregate body-sample work {work} exceeds ceiling {MAX_SCENARIO_BODY_SAMPLE_WORK}"
            )));
        }
        Ok(work)
    }

    /// Validate the sum of `terms * maximum steps * stages per step * repetitions`.
    pub fn validate_force_stage_work<I>(self, work_items: I) -> LeibnizResult<usize>
    where
        I: IntoIterator<Item = (usize, usize, usize, usize)>,
    {
        let work = work_items.into_iter().try_fold(
            0_usize,
            |aggregate, (term_count, maximum_steps, stages_per_step, repetitions)| {
                let item_work = term_count
                    .checked_mul(maximum_steps)
                    .and_then(|value| value.checked_mul(stages_per_step))
                    .and_then(|value| value.checked_mul(repetitions))
                    .ok_or_else(|| {
                        LeibnizError::validation("scenario force-stage work arithmetic overflowed")
                    })?;
                aggregate.checked_add(item_work).ok_or_else(|| {
                    LeibnizError::validation(
                        "scenario aggregate force-stage work arithmetic overflowed",
                    )
                })
            },
        )?;
        if work > MAX_SCENARIO_FORCE_STAGE_WORK {
            return Err(LeibnizError::validation(format!(
                "scenario aggregate force-stage work {work} exceeds ceiling {MAX_SCENARIO_FORCE_STAGE_WORK}"
            )));
        }
        Ok(work)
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
                mu: system.mu,
                scaling: Some(Cr3bpScaling {
                    l_star: system.distance_scale_km,
                    t_star: system.time_scale_s(),
                }),
            }),
            Self::NBody => Err(LeibnizError::validation(
                "n-body scenario dynamics require Context-backed ephemeris resolution",
            )),
            Self::Hamiltonian { jac_h, clmo } => {
                crate::dynamics::dynamics::request::build_hamiltonian_model_spec(jac_h, clmo)
            }
        }
    }

    pub fn expected_dim(&self) -> usize {
        match self {
            Self::TwoBody | Self::Cr3bp { .. } | Self::NBody | Self::Hamiltonian { .. } => 6,
        }
    }

    fn declared_force_term_count(&self, body_count: usize) -> usize {
        match self {
            Self::TwoBody | Self::Hamiltonian { .. } => 1,
            Self::Cr3bp { .. } => 4,
            Self::NBody => body_count,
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
                crate::math::polynomial::PolynomialSystem::validate_runtime_data(jac_h, clmo)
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
    pub body: BodyRegistryKey,
    pub degree: usize,
}

impl PartialEq for GravityPerturbationDecl {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body && self.degree == other.degree
    }
}

impl Eq for GravityPerturbationDecl {}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SphericalHarmonicsPerturbationDecl {
    pub body: BodyRegistryKey,
    truncation: SphericalHarmonicTruncation,
}

impl SphericalHarmonicsPerturbationDecl {
    pub fn new(body: BodyRegistryKey, degree: usize, order: Option<usize>) -> LeibnizResult<Self> {
        let truncation = SphericalHarmonicTruncation::from_optional_order(degree, order)?;
        Ok(Self::from_truncation(body, truncation))
    }

    pub fn from_truncation(body: BodyRegistryKey, truncation: SphericalHarmonicTruncation) -> Self {
        Self { body, truncation }
    }

    pub const fn truncation(&self) -> SphericalHarmonicTruncation {
        self.truncation
    }

    pub const fn degree(&self) -> usize {
        self.truncation.degree()
    }

    pub const fn order(&self) -> usize {
        self.truncation.order()
    }
}

#[derive(Debug, Clone)]
pub struct DragPerturbationDecl {
    pub body: BodyRegistryKey,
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
    pub body: BodyRegistryKey,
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
    SphericalHarmonics(SphericalHarmonicsPerturbationDecl),
    Drag(DragPerturbationDecl),
    Srp(SrpPerturbationDecl),
}

impl PartialEq for PerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::ZonalGravity(lhs), Self::ZonalGravity(rhs)) => lhs == rhs,
            (Self::SphericalHarmonics(lhs), Self::SphericalHarmonics(rhs)) => lhs == rhs,
            (Self::Drag(lhs), Self::Drag(rhs)) => lhs == rhs,
            (Self::Srp(lhs), Self::Srp(rhs)) => lhs == rhs,
            _ => false,
        }
    }
}

impl Eq for PerturbationSpec {}

impl PerturbationSpec {
    pub fn body_id(&self) -> &BodyRegistryKey {
        match self {
            Self::ZonalGravity(spec) => &spec.body,
            Self::SphericalHarmonics(spec) => &spec.body,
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
            Self::SphericalHarmonics(_) => Ok(()),
            Self::Drag(_) | Self::Srp(_) => Ok(()),
        }
    }

    fn kind_name(&self) -> &'static str {
        match self {
            Self::ZonalGravity(_) | Self::SphericalHarmonics(_) => "gravity",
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
    central_body: Option<BodyRegistryKey>,
    body_ids: Vec<BodyRegistryKey>,
    perturbations: Vec<PerturbationSpec>,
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
    CentralBody(BodyRegistryKey),
    SystemBarycenter {
        primary: BodyRegistryKey,
        secondary: BodyRegistryKey,
    },
}

impl ScenarioSpec {
    pub fn new(
        dynamics: DynamicsSpec,
        frame: impl Into<String>,
        epoch_et: Option<f64>,
        central_body: Option<BodyRegistryKey>,
        body_ids: Vec<BodyRegistryKey>,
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
        let declared_force_terms = self.declared_force_term_count()?;
        ScenarioWorkBudget.validate_declaration(
            self.body_ids.len(),
            self.perturbations.len(),
            declared_force_terms,
        )?;
        let mut unique_bodies = HashSet::with_capacity(self.body_ids.len());
        if let Some(duplicate) = self
            .body_ids
            .iter()
            .find(|body_id| !unique_bodies.insert(body_id.as_str()))
        {
            return Err(LeibnizError::validation(format!(
                "scenario body_ids must contain unique body identities, got duplicate '{}'",
                duplicate.as_str()
            )));
        }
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

    pub fn central_body(&self) -> Option<&BodyRegistryKey> {
        self.central_body.as_ref()
    }

    pub fn body_ids(&self) -> &[BodyRegistryKey] {
        &self.body_ids
    }

    pub fn perturbations(&self) -> &[PerturbationSpec] {
        &self.perturbations
    }

    /// Number of declared acceleration terms produced by the scenario dynamics stack.
    pub fn declared_force_term_count(&self) -> LeibnizResult<usize> {
        self.dynamics
            .declared_force_term_count(self.body_ids.len())
            .checked_add(self.perturbations.len())
            .ok_or_else(|| {
                LeibnizError::validation(
                    "scenario aggregate force/diagnostic term count overflowed",
                )
            })
    }

    pub(crate) fn to_model_spec(&self) -> LeibnizResult<ModelSpec> {
        self.dynamics.to_model_spec()
    }

    pub fn origin(&self) -> LeibnizResult<ScenarioOrigin> {
        match &self.dynamics {
            DynamicsSpec::Cr3bp { system } => Ok(ScenarioOrigin::SystemBarycenter {
                primary: system.primary.clone(),
                secondary: system.secondary.clone(),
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
        AtmosphereModelId, BodyRegistryKey, DragPerturbationDecl, DynamicsSpec,
        GravityPerturbationDecl, MAX_SCENARIO_BODY_IDS, MAX_SCENARIO_BODY_SAMPLE_WORK,
        MAX_SCENARIO_FORCE_STAGE_WORK, MAX_SCENARIO_FORCE_TERMS, MAX_SCENARIO_PERTURBATIONS,
        PerturbationSpec, ScenarioSpec, ScenarioWorkBudget, SphericalHarmonicsPerturbationDecl,
        SrpPerturbationDecl,
    };
    use crate::{
        dynamics::{
            cr3bp::Cr3bpDynamicSystem,
            dynamics::{ModelSpec, perturbations::srp::EclipseModel as SrpEclipseModel},
        },
        runtime::units::GravitationalParameterKm3S2,
    };

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn body(id: &str) -> BodyRegistryKey {
        BodyRegistryKey::new(id).expect("body id should build")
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
    fn body_registry_key_normalizes_case_and_whitespace() {
        let earth = BodyRegistryKey::new("  Earth  ").expect("body id should canonicalize");
        let jupiter_barycenter =
            BodyRegistryKey::new("Jupiter   Barycenter").expect("body id should canonicalize");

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
        let system = Cr3bpDynamicSystem::new(
            "mars".into(),
            "phobos".into(),
            grav(42828.375816),
            grav(0.0007112),
            9376.0,
        )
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
    fn spherical_harmonic_declaration_rejects_degree_above_execution_ceiling() {
        let error = SphericalHarmonicsPerturbationDecl::new(body("earth"), 361, Some(8))
            .expect_err("unsupported execution degree must fail at declaration");

        assert!(error.to_string().contains("execution ceiling of 360"));
    }

    #[test]
    fn spherical_harmonic_declaration_rejects_order_above_degree_without_clamping() {
        let error = SphericalHarmonicsPerturbationDecl::new(body("earth"), 8, Some(9))
            .expect_err("order above degree must fail rather than clamp");

        assert!(error.to_string().contains("order 9") && error.to_string().contains("degree 8"));
    }

    #[test]
    fn cr3bp_dynamics_preserves_named_system_scaling_in_model_spec() {
        let earth_moon =
            crate::dynamics::cr3bp::named_system("earth_moon").expect("earth_moon should resolve");
        let dynamics = DynamicsSpec::Cr3bp {
            system: Cr3bpDynamicSystem::from_static(&earth_moon)
                .expect("registered CR3BP system should validate"),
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
        let tables = crate::math::polynomial::IndexTables::new(2);
        let q0 = crate::math::polynomial::ops::poly_variable(0, 2, &tables);
        let p0 = crate::math::polynomial::ops::poly_variable(3, 2, &tables);
        let q0_sq = crate::math::polynomial::ops::power(&q0, 2, 2, &tables);
        let p0_sq = crate::math::polynomial::ops::power(&p0, 2, 2, &tables);

        let mut h = crate::math::polynomial::ops::zero_list(2, &tables);
        crate::math::polynomial::ops::add_inplace(
            &mut h,
            &q0_sq,
            crate::math::polynomial::algebra::C64::new(0.5, 0.0),
            Some(2),
        );
        crate::math::polynomial::ops::add_inplace(
            &mut h,
            &p0_sq,
            crate::math::polynomial::algebra::C64::new(0.5, 0.0),
            Some(2),
        );

        let system = crate::math::polynomial::PolynomialSystem::from_poly(&h, &tables, 1.0e-12)
            .expect("harmonic oscillator polynomial should convert");
        let (expected_jac_h, expected_clmo) = system.clone_runtime_parts();
        let dynamics = DynamicsSpec::Hamiltonian {
            jac_h: expected_jac_h.clone(),
            clmo: expected_clmo.clone(),
        };

        match dynamics
            .to_model_spec()
            .expect("hamiltonian dynamics should lower to an internal model spec")
        {
            ModelSpec::Hamiltonian { jac_h, clmo } => {
                assert_eq!(jac_h, expected_jac_h);
                assert_eq!(clmo, expected_clmo);
            }
            other => panic!("expected Hamiltonian model spec, got {other:?}"),
        }
    }

    #[test]
    fn scenario_spec_source_does_not_store_service_runtime_requirements() {
        let source = include_str!("scenario.rs");
        let production_surface = source
            .split("#[cfg(test)]")
            .next()
            .expect("scenario production surface should exist");
        for legacy_snippet in [
            "environment_body_ids:",
            "rotation_body_ids:",
            "fn with_environment_requirements",
        ] {
            assert!(
                !production_surface.contains(legacy_snippet),
                "scenario spec should not own service/runtime requirement detail '{legacy_snippet}'",
            );
        }
    }

    #[test]
    fn scenario_declaration_caps_accept_exact_limits_and_reject_limit_plus_one() {
        ScenarioWorkBudget
            .validate_declaration(
                MAX_SCENARIO_BODY_IDS,
                MAX_SCENARIO_PERTURBATIONS,
                MAX_SCENARIO_FORCE_TERMS,
            )
            .expect("exact scenario declaration ceilings should validate");

        for (body_count, perturbation_count, force_term_count, expected) in [
            (MAX_SCENARIO_BODY_IDS + 1, 0, 0, "scenario body_ids"),
            (
                0,
                MAX_SCENARIO_PERTURBATIONS + 1,
                0,
                "scenario perturbations",
            ),
            (
                0,
                0,
                MAX_SCENARIO_FORCE_TERMS + 1,
                "force/diagnostic term count",
            ),
        ] {
            let error = ScenarioWorkBudget
                .validate_declaration(body_count, perturbation_count, force_term_count)
                .expect_err("limit + 1 must fail");
            assert!(
                error.to_string().contains(expected),
                "unexpected error: {error}"
            );
        }
    }

    #[test]
    fn scenario_spec_rejects_duplicate_canonical_body_identity() {
        let error = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body(" Earth "), body("earth")],
            Vec::new(),
        )
        .expect_err("duplicate canonical body identities must fail");

        assert!(
            error.to_string().contains("duplicate 'earth'"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn scenario_spec_enforces_body_and_perturbation_caps_before_entry_walks() {
        let excessive_bodies = (0..=MAX_SCENARIO_BODY_IDS)
            .map(|index| body(&format!("body_{index}")))
            .collect();
        let body_error = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(body("body_0")),
            excessive_bodies,
            Vec::new(),
        )
        .expect_err("body limit + 1 must fail");
        assert!(body_error.to_string().contains("scenario body_ids"));

        let excessive_perturbations = std::iter::repeat_with(|| gravity("earth"))
            .take(MAX_SCENARIO_PERTURBATIONS + 1)
            .collect();
        let perturbation_error = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth")],
            excessive_perturbations,
        )
        .expect_err("perturbation limit + 1 must fail");
        assert!(
            perturbation_error
                .to_string()
                .contains("scenario perturbations")
        );
    }

    #[test]
    fn scenario_execution_work_caps_cover_exact_limit_plus_one_and_overflow() {
        assert_eq!(
            ScenarioWorkBudget
                .validate_body_sample_work([(1, MAX_SCENARIO_BODY_SAMPLE_WORK, 1)])
                .expect("exact body-sample work limit should validate"),
            MAX_SCENARIO_BODY_SAMPLE_WORK
        );
        let body_limit_error = ScenarioWorkBudget
            .validate_body_sample_work([(1, MAX_SCENARIO_BODY_SAMPLE_WORK + 1, 1)])
            .expect_err("body-sample limit + 1 must fail");
        assert!(body_limit_error.to_string().contains("body-sample work"));
        let body_overflow = ScenarioWorkBudget
            .validate_body_sample_work([(usize::MAX, 2, 1)])
            .expect_err("body-sample multiplication overflow must fail");
        assert!(body_overflow.to_string().contains("overflowed"));

        assert_eq!(
            ScenarioWorkBudget
                .validate_force_stage_work([(1, MAX_SCENARIO_FORCE_STAGE_WORK, 1, 1)])
                .expect("exact force-stage work limit should validate"),
            MAX_SCENARIO_FORCE_STAGE_WORK
        );
        let force_limit_error = ScenarioWorkBudget
            .validate_force_stage_work([(1, MAX_SCENARIO_FORCE_STAGE_WORK + 1, 1, 1)])
            .expect_err("force-stage limit + 1 must fail");
        assert!(force_limit_error.to_string().contains("force-stage work"));
        let force_overflow = ScenarioWorkBudget
            .validate_force_stage_work([(usize::MAX, 2, 1, 1)])
            .expect_err("force-stage multiplication overflow must fail");
        assert!(force_overflow.to_string().contains("overflowed"));
    }
}
