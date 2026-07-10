use crate::{
    analysis::{
        access::{
            AccessConstraint, AccessEndpointSpec, AccessPass, BodySurfacePoint, ConstraintWork,
            ScenarioAccessRequest, StateProvider, compute_access_with_budget,
        },
        budget::{AnalysisBudget, SampleGrid},
    },
    dynamics::dynamics::{
        perturbations::ephemeris::EphemerisProvider,
        providers::{BodyQuery, EnvironmentResolutionRequirements, ProviderQuery},
    },
    environment::frames::Frame,
    mission::scenario::{BodyRegistryKey, ScenarioSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

pub struct AccessService;

/// Unified adapter that provides inertial state vectors from a resolved
/// ephemeris provider.
struct EphemerisStateAdapter {
    provider: std::sync::Arc<EphemerisProvider>,
    time_origin_epoch: f64,
    frame: Frame,
}

impl EphemerisStateAdapter {
    fn body(
        provider: std::sync::Arc<EphemerisProvider>,
        time_origin_epoch: f64,
        frame: Frame,
    ) -> Self {
        Self {
            provider,
            time_origin_epoch,
            frame,
        }
    }
}

impl StateProvider for EphemerisStateAdapter {
    fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        self.provider
            .try_state_at(epoch_et - self.time_origin_epoch)
    }

    fn frame(&self) -> Frame {
        self.frame.clone()
    }

    fn time_bounds(&self) -> (f64, f64) {
        let times = self.provider.sample_times();
        (
            self.time_origin_epoch + times[0],
            self.time_origin_epoch + times[times.len() - 1],
        )
    }
}

impl AccessService {
    /// Resolve the scenario environment and compute access passes between the
    /// request's observer and target under the supplied `constraints`.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] when:
    /// - the scenario has no `epoch_et` to anchor environment resolution,
    /// - resolving the environment or either endpoint provider fails, or
    /// - the underlying [`compute_access`] validation fails (invalid
    ///   `time_span`, non-positive/non-finite sample step, empty `constraints`,
    ///   or an excessive sample count).
    pub fn compute(
        request: &ScenarioAccessRequest,
        constraints: &[&dyn AccessConstraint],
        ctx: Context<'_>,
    ) -> LeibnizResult<Vec<AccessPass>> {
        Self::compute_with_budget(request, constraints, AnalysisBudget::default(), ctx)
    }

    /// Resolve the scenario and compute access under an explicit checked
    /// resource budget.
    pub fn compute_with_budget(
        request: &ScenarioAccessRequest,
        constraints: &[&dyn AccessConstraint],
        budget: AnalysisBudget,
        ctx: Context<'_>,
    ) -> LeibnizResult<Vec<AccessPass>> {
        if constraints.is_empty() {
            return Err(LeibnizError::validation(
                "at least one constraint is required",
            ));
        }
        let sample_grid =
            SampleGrid::with_budget(request.time_span, request.sample_step_s, budget)?;
        let constraint_work = ConstraintWork::sum(constraints.iter().copied())?;
        budget.checked_total_work(&[
            ("samples", sample_grid.sample_count()),
            (
                "constraint leaf evaluations",
                constraint_work.leaf_evaluations(),
            ),
        ])?;
        request.config.validate_with_budget(budget)?;

        let time_origin_epoch = request.scenario.epoch_et().ok_or_else(|| {
            LeibnizError::validation(
                "scenario-backed access requires scenario epoch_et to prepare a resolved environment",
            )
        })?;
        let resolve_times = [
            request.time_span.0 - time_origin_epoch,
            request.time_span.1 - time_origin_epoch,
        ];
        let requirements = access_environment_requirements(&request.observer, &request.target);
        let environment = ctx.resolve_environment_with_requirements(
            request.scenario.as_ref(),
            &resolve_times,
            &requirements,
        )?;
        let observer = resolve_endpoint(
            &request.observer,
            request.scenario.as_ref(),
            &environment,
            time_origin_epoch,
        )?;
        let target = resolve_endpoint(
            &request.target,
            request.scenario.as_ref(),
            &environment,
            time_origin_epoch,
        )?;
        compute_access_with_budget(
            observer.as_ref(),
            target.as_ref(),
            constraints,
            request.time_span,
            request.sample_step_s,
            &request.config,
            budget,
            &ctx,
        )
    }
}

fn access_environment_requirements(
    observer: &AccessEndpointSpec,
    target: &AccessEndpointSpec,
) -> EnvironmentResolutionRequirements {
    let mut requirements = EnvironmentResolutionRequirements::default();
    for body in [surface_point_body(observer), surface_point_body(target)]
        .into_iter()
        .flatten()
    {
        requirements = requirements.with_rotation_body(body);
    }
    requirements
}

fn surface_point_body(spec: &AccessEndpointSpec) -> Option<&BodyRegistryKey> {
    match spec {
        AccessEndpointSpec::SurfacePoint { body, .. } => Some(body),
        AccessEndpointSpec::Body(_) | AccessEndpointSpec::Trajectory(_) => None,
    }
}

fn resolve_endpoint<E: BodyQuery + ProviderQuery + ?Sized>(
    spec: &AccessEndpointSpec,
    scenario: &ScenarioSpec,
    environment: &E,
    time_origin_epoch: f64,
) -> LeibnizResult<Box<dyn StateProvider>> {
    match spec {
        AccessEndpointSpec::Body(body) => {
            require_body_in_scenario(body, scenario)?;
            let provider = environment.body_provider(body).cloned().ok_or_else(|| {
                LeibnizError::validation(format!(
                    "access endpoint body '{}' is missing a resolved ephemeris provider",
                    body.as_str()
                ))
            })?;
            let provider_frame = spec.output_frame(scenario)?;
            Ok(Box::new(EphemerisStateAdapter::body(
                provider,
                time_origin_epoch,
                provider_frame,
            )))
        }
        AccessEndpointSpec::Trajectory(trajectory) => Ok(Box::new(trajectory.clone())),
        AccessEndpointSpec::SurfacePoint {
            body,
            lat_deg,
            lon_deg,
            alt_km,
        } => {
            require_body_in_scenario(body, scenario)?;
            let _body_provider = environment.body_provider(body).cloned().ok_or_else(|| {
                LeibnizError::validation(format!(
                    "surface-point body '{}' is missing a resolved ephemeris provider",
                    body.as_str()
                ))
            })?;
            let _rotation_provider =
                environment
                    .rotation_provider(body)
                    .cloned()
                    .ok_or_else(|| {
                        LeibnizError::validation(format!(
                            "surface-point body '{}' is missing a resolved rotation provider",
                            body.as_str()
                        ))
                    })?;
            let resolved_body = environment.resolved_body(body).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "surface-point body '{}' is missing resolved body metadata",
                    body.as_str()
                ))
            })?;
            Ok(Box::new(BodySurfacePoint::new(
                *lat_deg,
                *lon_deg,
                *alt_km,
                body,
                resolved_body.radius_km,
            )?))
        }
    }
}

fn require_body_in_scenario(body: &BodyRegistryKey, scenario: &ScenarioSpec) -> LeibnizResult<()> {
    if scenario
        .body_ids()
        .iter()
        .any(|candidate| candidate == body)
    {
        return Ok(());
    }
    Err(LeibnizError::validation(format!(
        "access endpoint body '{}' must appear in scenario body_ids",
        body.as_str()
    )))
}

#[cfg(test)]
mod tests {
    use crate::{
        analysis::access::{
            AccessConfig, AccessEndpointSpec, AccessService, RangeConstraint, ScenarioAccessRequest,
        },
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        mission::scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
        },
    };

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl MockSpice {
        fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                LeibnizError::validation(format!(
                    "mock spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + 1.0e-3 * et,
                naif_id * -5.0 + 2.0e-3 * et,
                naif_id * 2.5 - 5.0e-4 * et,
                1.0e-3,
                2.0e-3,
                -5.0e-4,
            ])
        }
    }

    #[derive(Clone, Copy)]
    struct BatchOnlySpice;

    #[derive(Clone, Copy)]
    struct NoRotationBatchSpice;

    impl SpiceBackend for BatchOnlySpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Err(LeibnizError::validation(
                "access should not require direct pxform calls after environment resolution",
            ))
        }

        fn pxform_batch(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            ets: &[f64],
        ) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
            Ok(vec![
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
                ets.len()
            ])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Err(LeibnizError::validation(
                "access should not require direct spkezr calls after environment resolution",
            ))
        }

        fn spkezr_batch(
            &self,
            target: &str,
            ets: &[f64],
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<Vec<[f64; 6]>> {
            ets.iter()
                .map(|&et| {
                    let target_state = MockSpice::absolute_state(target, et)?;
                    let observer_state = MockSpice::absolute_state(observer, et)?;
                    Ok([
                        target_state[0] - observer_state[0],
                        target_state[1] - observer_state[1],
                        target_state[2] - observer_state[2],
                        target_state[3] - observer_state[3],
                        target_state[4] - observer_state[4],
                        target_state[5] - observer_state[5],
                    ])
                })
                .collect()
        }
    }

    impl SpiceBackend for NoRotationBatchSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Err(LeibnizError::validation(
                "body-only access should not require direct pxform calls",
            ))
        }

        fn pxform_batch(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _ets: &[f64],
        ) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
            Err(LeibnizError::validation(
                "body-only access should not materialize rotation providers",
            ))
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Err(LeibnizError::validation(
                "access should not require direct spkezr calls after environment resolution",
            ))
        }

        fn spkezr_batch(
            &self,
            target: &str,
            ets: &[f64],
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<Vec<[f64; 6]>> {
            ets.iter()
                .map(|&et| {
                    let target_state = MockSpice::absolute_state(target, et)?;
                    let observer_state = MockSpice::absolute_state(observer, et)?;
                    Ok([
                        target_state[0] - observer_state[0],
                        target_state[1] - observer_state[1],
                        target_state[2] - observer_state[2],
                        target_state[3] - observer_state[3],
                        target_state[4] - observer_state[4],
                        target_state[5] - observer_state[5],
                    ])
                })
                .collect()
        }
    }

    impl SpiceBackend for MockSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            let target_state = Self::absolute_state(target, et)?;
            let observer_state = Self::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }
    }

    fn body(id: &str) -> BodyRegistryKey {
        BodyRegistryKey::new(id).expect("body id should build")
    }

    fn test_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn batch_only_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(BatchOnlySpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn no_rotation_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(NoRotationBatchSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn two_body_scenario() -> crate::runtime::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth"), body("moon")],
            Vec::new(),
        )
        .expect("scenario should build")
    }

    #[test]
    fn scenario_access_service_resolves_body_endpoints_from_scenario_membership() {
        let ctx = test_context();
        let request = ScenarioAccessRequest {
            scenario: two_body_scenario(),
            observer: AccessEndpointSpec::SurfacePoint {
                body: body("earth"),
                lat_deg: 0.0,
                lon_deg: 0.0,
                alt_km: 0.0,
            },
            target: AccessEndpointSpec::Body(body("moon")),
            time_span: (0.0, 600.0),
            sample_step_s: 60.0,
            config: AccessConfig::default(),
        };
        let range = RangeConstraint::new(1.0e9).unwrap();

        let windows = AccessService::compute(&request, &[&range], ctx)
            .expect("scenario-backed access should compute");

        assert!(!windows.is_empty());
    }

    #[test]
    fn scenario_access_service_uses_resolved_environment_runtime_handles() {
        let ctx = batch_only_context();
        let request = ScenarioAccessRequest {
            scenario: two_body_scenario(),
            observer: AccessEndpointSpec::SurfacePoint {
                body: body("earth"),
                lat_deg: 0.0,
                lon_deg: 0.0,
                alt_km: 0.0,
            },
            target: AccessEndpointSpec::Body(body("moon")),
            time_span: (0.0, 600.0),
            sample_step_s: 60.0,
            config: AccessConfig::default(),
        };
        let range = RangeConstraint::new(1.0e9).unwrap();

        let windows = AccessService::compute(&request, &[&range], ctx)
            .expect("scenario-backed access should resolve once and reuse environment handles");

        assert!(!windows.is_empty());
    }

    #[test]
    fn scenario_access_service_body_endpoints_do_not_require_rotation_handles() {
        let ctx = no_rotation_context();
        let request = ScenarioAccessRequest {
            scenario: two_body_scenario(),
            observer: AccessEndpointSpec::Body(body("earth")),
            target: AccessEndpointSpec::Body(body("moon")),
            time_span: (0.0, 600.0),
            sample_step_s: 60.0,
            config: AccessConfig::default(),
        };
        let range = RangeConstraint::new(1.0e9).unwrap();

        let windows = AccessService::compute(&request, &[&range], ctx)
            .expect("body-only access should not require resolved rotation handles");

        assert!(!windows.is_empty());
    }

    #[test]
    fn production_surface_uses_body_and_provider_facets_without_resolved_environment_signatures() {
        let source = include_str!("service.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("BodyQuery + ProviderQuery + ?Sized"),
            "access service should narrow endpoint resolution to body/provider facets",
        );
        assert!(
            !production_surface.contains("ResolvedBodyStateProvider"),
            "legacy resolved-body wrappers should stay deleted",
        );
        assert!(
            !production_surface.contains("ResolvedSurfacePointStateProvider"),
            "legacy resolved-surface wrappers should stay deleted",
        );
        assert!(
            !production_surface.contains("ResolvedEnvironment"),
            "access service production surface should not depend on ResolvedEnvironment",
        );
    }
}
