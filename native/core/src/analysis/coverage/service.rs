use crate::{
    analysis::{
        access::{self, AccessConstraint, ConstraintWork, StateProvider},
        budget::{AnalysisBudget, SampleGrid},
        coverage::{
            CoverageGridRequest, CoverageResult, GroundTrack, GroundTrackRequest,
            GroundTrackService,
        },
    },
    dynamics::{
        dynamics::{
            context::{StateLayout, UnitSystem},
            providers::{BodyQuery, EnvironmentResolutionRequirements, ProviderQuery},
        },
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    mission::scenario::BodyRegistryKey,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

pub struct CoverageService;

impl CoverageService {
    /// Compute a lat/lon coverage grid for the request's sensor over its
    /// trajectory, relative to the resolved reference body.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError::validation`] when the reference body cannot be
    /// determined or is absent from the scenario, the scenario lacks an
    /// `epoch_et`, the trajectory origin is opaque/barycentric, or a required
    /// resolved body/rotation/ephemeris provider is missing. Also propagates
    /// errors from environment resolution and the underlying grid computation.
    pub fn coverage_grid(
        request: &CoverageGridRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<CoverageResult> {
        Self::coverage_grid_with_budget(request, AnalysisBudget::default(), ctx)
    }

    /// Compute a scenario-backed coverage grid under an explicit checked
    /// resource budget.
    pub fn coverage_grid_with_budget(
        request: &CoverageGridRequest,
        budget: AnalysisBudget,
        ctx: Context<'_>,
    ) -> LeibnizResult<CoverageResult> {
        let reference_body = request
            .reference_body
            .as_ref()
            .or(request.scenario.central_body())
            .ok_or_else(|| LeibnizError::validation("coverage grid requires a reference body"))?;
        require_body_in_scenario(reference_body, request.scenario.as_ref())?;
        let scenario_epoch = request.scenario.epoch_et().ok_or_else(|| {
            LeibnizError::validation(
                "scenario-backed coverage grid requires scenario epoch_et to prepare runtime metadata",
            )
        })?;
        let time_span = match request.time_span {
            Some(time_span) => time_span,
            None => request.trajectory.absolute_time_span()?,
        };
        let dimensions = request.grid.dimensions_with_budget(budget)?;
        let sample_grid = SampleGrid::with_budget(time_span, request.sample_step_s, budget)?;
        let supplied_work = ConstraintWork::sum(std::iter::empty::<&dyn AccessConstraint>())?;
        let constraint_work =
            ConstraintWork::for_coverage(std::iter::once(&request.sensor), supplied_work)?;
        budget.checked_total_work(&[
            ("samples", sample_grid.sample_count()),
            ("cells", dimensions.n_cells()),
            (
                "constraint leaf evaluations per cell",
                constraint_work.leaf_evaluations(),
            ),
        ])?;
        let resolve_times = [time_span.0 - scenario_epoch, time_span.1 - scenario_epoch];
        let requirements =
            coverage_grid_environment_requirements(&request.trajectory, reference_body)?;
        let environment = ctx.resolve_environment_with_requirements(
            request.scenario.as_ref(),
            &resolve_times,
            &requirements,
        )?;
        let resolved_body = environment.resolved_body(reference_body).ok_or_else(|| {
            LeibnizError::validation(format!(
                "coverage reference body '{}' is missing resolved body metadata",
                reference_body.as_str()
            ))
        })?;
        let trajectory_epoch = request
            .trajectory
            .metadata()
            .epoch_et
            .unwrap_or(scenario_epoch);
        // The grid pipeline (access::compute_coverage_grid) works in J2000,
        // while environment providers are sampled in the scenario's inertial
        // frame. When those differ, provider offsets must be rotated into
        // J2000 before being combined with the J2000-normalized trajectory.
        let scenario_axes = scenario_inertial_axes(request.scenario.as_ref())?;
        let provider_to_j2000 = if scenario_axes.spice_name() == "J2000" {
            None
        } else {
            // Both frames are inertial, so the rotation is time-independent.
            Some(
                ctx.spice()
                    .pxform(scenario_axes.spice_name(), "J2000", scenario_epoch)?,
            )
        };
        let normalized_trajectory = reference_body_centered_j2000_trajectory(
            &request.trajectory,
            reference_body,
            &environment,
            scenario_epoch,
            trajectory_epoch,
            provider_to_j2000.as_ref(),
            &ctx,
        )?;
        let assets: Vec<(Box<dyn StateProvider>, _)> =
            vec![(Box::new(normalized_trajectory), request.sensor.clone())];

        access::compute_coverage_grid_with_budget(
            &assets,
            reference_body,
            resolved_body.radius_km,
            &request.grid,
            &[],
            time_span,
            request.sample_step_s,
            budget,
            &ctx,
        )
    }

    /// Compute the spacecraft ground track (sub-satellite lat/lon/radius) for
    /// the request's trajectory relative to the resolved reference body.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError::validation`] when the reference body cannot be
    /// determined, the trajectory frame is not inertial, the scenario lacks an
    /// `epoch_et`, the trajectory origin is opaque/barycentric, or a required
    /// resolved rotation/ephemeris provider is missing. Also returns
    /// [`LeibnizError::runtime`] when the ground-track computation yields no
    /// result, and propagates errors from environment resolution.
    pub fn ground_track(
        request: &GroundTrackRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<GroundTrack> {
        Self::ground_track_with_budget(request, AnalysisBudget::default(), ctx)
    }

    /// Compute a scenario-backed ground track under an explicit checked
    /// resource budget.
    pub fn ground_track_with_budget(
        request: &GroundTrackRequest,
        budget: AnalysisBudget,
        ctx: Context<'_>,
    ) -> LeibnizResult<GroundTrack> {
        budget.validate_sample_count(request.trajectory.n_points())?;
        budget.checked_total_work(&[("ground-track samples", request.trajectory.n_points())])?;
        let reference_body = request
            .reference_body
            .as_ref()
            .or(request.scenario.central_body())
            .ok_or_else(|| {
                LeibnizError::validation("coverage ground track requires a reference body")
            })?;
        // The resolved environment samples body vectors and rotations in the
        // scenario's inertial frame, so normalize the trajectory to those
        // same axes before mixing it with provider outputs.
        let scenario_axes = scenario_inertial_axes(request.scenario.as_ref())?;
        let normalized_trajectory = match &request.trajectory.frame().axes {
            FrameAxes::Inertial(axes) if axes.spice_name() == scenario_axes.spice_name() => None,
            FrameAxes::Inertial(_) => {
                Some(request.trajectory.to_inertial_axes(scenario_axes, &ctx)?)
            }
            _ => {
                return Err(LeibnizError::validation(
                    "coverage ground track requires an inertial trajectory frame",
                ));
            }
        };
        let trajectory = normalized_trajectory
            .as_ref()
            .unwrap_or(&request.trajectory);
        let scenario_epoch = request.scenario.epoch_et().ok_or_else(|| {
            LeibnizError::validation(
                "scenario-backed ground track requires scenario epoch_et to prepare a resolved environment",
            )
        })?;
        let trajectory_epoch = trajectory.metadata().epoch_et.unwrap_or(scenario_epoch);
        let sample_times = trajectory.times();
        let resolve_times = [
            trajectory_epoch + sample_times[0] - scenario_epoch,
            trajectory_epoch + sample_times[sample_times.len() - 1] - scenario_epoch,
        ];
        let requirements = ground_track_environment_requirements(trajectory, reference_body)?;
        let environment = ctx.resolve_environment_with_requirements(
            request.scenario.as_ref(),
            &resolve_times,
            &requirements,
        )?;
        let body_fixed_states = trajectory_body_fixed_states(
            trajectory,
            reference_body,
            &environment,
            scenario_epoch,
            trajectory_epoch,
            scenario_axes,
        )?;

        GroundTrackService::from_body_fixed(Some(&body_fixed_states))?
            .ok_or_else(|| LeibnizError::runtime("ground track computation returned no result"))
    }
}

/// Where the trajectory's frame origin sits relative to the coverage reference body.
enum TrajectoryOriginRelation {
    /// Origin already coincides with the reference body — no offset needed.
    SameAsReference,
    /// Origin is the named body, distinct from the reference body.
    OtherBody(BodyRegistryKey),
}

/// Classify the trajectory frame origin against the reference body, rejecting
/// origins coverage cannot resolve (opaque / barycentric).
fn classify_trajectory_origin(
    trajectory: &Trajectory,
    reference_body: &BodyRegistryKey,
) -> LeibnizResult<TrajectoryOriginRelation> {
    match &trajectory.frame().origin {
        FrameOrigin::CentralBody(name)
            if name == reference_body || is_unspecified_origin_name(name) =>
        {
            Ok(TrajectoryOriginRelation::SameAsReference)
        }
        FrameOrigin::CentralBody(name) => Ok(TrajectoryOriginRelation::OtherBody(name.clone())),
        FrameOrigin::Sun => Ok(TrajectoryOriginRelation::OtherBody(
            BodyRegistryKey::from_static("sun"),
        )),
        FrameOrigin::Opaque(_) => Err(LeibnizError::validation(
            "coverage grid does not support opaque trajectory origins",
        )),
        FrameOrigin::SystemBarycenter { .. } => Err(LeibnizError::validation(
            "coverage grid does not support barycentric trajectory origins",
        )),
    }
}

fn coverage_grid_environment_requirements(
    trajectory: &Trajectory,
    reference_body: &BodyRegistryKey,
) -> LeibnizResult<EnvironmentResolutionRequirements> {
    let mut requirements =
        EnvironmentResolutionRequirements::default().with_rotation_body(reference_body);
    if let TrajectoryOriginRelation::OtherBody(name) =
        classify_trajectory_origin(trajectory, reference_body)?
    {
        requirements = requirements.with_vector_body(&name);
    }
    Ok(requirements)
}

fn reference_body_centered_j2000_trajectory<E: BodyQuery + ProviderQuery + ?Sized>(
    trajectory: &Trajectory,
    reference_body: &BodyRegistryKey,
    environment: &E,
    scenario_epoch: f64,
    trajectory_epoch: f64,
    provider_to_j2000: Option<&[[f64; 3]; 3]>,
    ctx: &Context<'_>,
) -> LeibnizResult<Trajectory> {
    let origin = classify_trajectory_origin(trajectory, reference_body)?;

    // Short-circuit when the trajectory is already body-centered J2000 around
    // the reference body — no per-point translation or axis rotation needed,
    // saving the full O(n_points) state-by-state rebuild.
    if matches!(origin, TrajectoryOriginRelation::SameAsReference)
        && matches!(
            trajectory.frame().axes,
            FrameAxes::Inertial(InertialAxes::J2000)
        )
    {
        return Ok(trajectory.clone());
    }

    let origin_body = match origin {
        TrajectoryOriginRelation::SameAsReference => None,
        TrajectoryOriginRelation::OtherBody(ref name) => Some(name),
    };

    // When the trajectory is already reference-centered (no origin shift),
    // the reference-body subtraction is skipped entirely — matching the
    // nested structure this path has always used.
    let subtract_reference =
        origin_body.is_some() && !reference_body_is_environment_origin(environment, reference_body);

    let mut states_flat = Vec::with_capacity(trajectory.n_points() * 6);
    for index in 0..trajectory.n_points() {
        let relative_time = trajectory.times()[index];
        let absolute_epoch = trajectory_epoch + relative_time;
        let sample_time = absolute_epoch - scenario_epoch;
        let state = trajectory.state_at(relative_time)?;
        let (position, velocity) = state.translational_components()?;
        let mut normalized = trajectory.normalize_translational_state_to_inertial_axes(
            [
                position[0],
                position[1],
                position[2],
                velocity[0],
                velocity[1],
                velocity[2],
            ],
            absolute_epoch,
            InertialAxes::J2000,
            ctx,
        )?;

        apply_reference_body_offset(
            environment,
            origin_body,
            reference_body,
            subtract_reference,
            sample_time,
            provider_to_j2000,
            &mut normalized,
        )?;

        states_flat.extend_from_slice(&normalized);
    }

    Trajectory::new(
        trajectory.times().to_vec(),
        states_flat,
        6,
        Frame::body_j2000(reference_body),
        UnitSystem::DimensionalKm,
        TrajectoryMetadata {
            epoch_et: Some(trajectory_epoch),
            state_layout: StateLayout::Translational6,
            accepted_steps: trajectory.metadata().accepted_steps,
            rejected_steps: trajectory.metadata().rejected_steps,
        },
        None,
    )
}

fn is_unspecified_origin_name(name: &BodyRegistryKey) -> bool {
    name.as_str() == "unspecified"
}

/// True when the coverage reference body is the resolved environment's
/// central body (its origin), in which case samples shifted to the
/// environment origin need no further reference-body offset.
fn reference_body_is_environment_origin<E: BodyQuery + ?Sized>(
    environment: &E,
    reference_body: &BodyRegistryKey,
) -> bool {
    environment
        .central_body_id()
        .is_some_and(|body_id| body_id == reference_body)
}

/// Shift one trajectory sample into reference-body-relative coordinates.
///
/// Adds the frame-origin body's ephemeris components (when `origin_body` is
/// set) and then, when `subtract_reference` is set, subtracts the reference
/// body's components. This is the single per-point origin-offset computation
/// shared by the coverage-grid path (6-component state) and the ground-track
/// path (3-component position), so the offset numerics cannot diverge
/// between them.
///
/// Provider states are sampled in the scenario's inertial frame. When the
/// caller's working axes differ (the coverage-grid path works in J2000),
/// `offset_rotation` rotates the accumulated offset into the working axes
/// before it is applied; pass `None` when the caller already works in the
/// scenario frame.
fn apply_reference_body_offset<E: ProviderQuery + ?Sized, const N: usize>(
    environment: &E,
    origin_body: Option<&BodyRegistryKey>,
    reference_body: &BodyRegistryKey,
    subtract_reference: bool,
    sample_time: f64,
    offset_rotation: Option<&[[f64; 3]; 3]>,
    components: &mut [f64; N],
) -> LeibnizResult<()> {
    let mut offset = [0.0_f64; 6];

    if let Some(origin_body) = origin_body {
        let origin_provider = environment
            .body_provider(origin_body)
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "coverage trajectory origin '{origin_body}' is missing a resolved ephemeris provider"
                ))
            })?;
        let origin_state = origin_provider.try_state_at(sample_time)?;
        for (slot, origin_value) in offset.iter_mut().zip(origin_state) {
            *slot += origin_value;
        }
    }

    if subtract_reference {
        let reference_provider = environment
            .body_provider(reference_body)
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "coverage reference body '{reference_body}' is missing a resolved ephemeris provider"
                ))
            })?;
        let reference_state = reference_provider.try_state_at(sample_time)?;
        for (slot, reference_value) in offset.iter_mut().zip(reference_state) {
            *slot -= reference_value;
        }
    }

    if let Some(rotation) = offset_rotation {
        let rotate = |v: [f64; 3]| {
            [
                rotation[0][0] * v[0] + rotation[0][1] * v[1] + rotation[0][2] * v[2],
                rotation[1][0] * v[0] + rotation[1][1] * v[1] + rotation[1][2] * v[2],
                rotation[2][0] * v[0] + rotation[2][1] * v[1] + rotation[2][2] * v[2],
            ]
        };
        let position = rotate([offset[0], offset[1], offset[2]]);
        let velocity = rotate([offset[3], offset[4], offset[5]]);
        offset = [
            position[0],
            position[1],
            position[2],
            velocity[0],
            velocity[1],
            velocity[2],
        ];
    }

    for (component, offset_value) in components.iter_mut().zip(offset) {
        *component += offset_value;
    }

    Ok(())
}

/// Inertial axes of the scenario frame.
///
/// Resolved-environment body vectors and rotations are sampled in the
/// scenario's inertial frame, so coverage arithmetic that mixes trajectory
/// states with provider outputs must know those axes.
fn scenario_inertial_axes(
    scenario: &crate::mission::scenario::ScenarioSpec,
) -> LeibnizResult<InertialAxes> {
    match FrameAxes::from_spice_name(scenario.frame()) {
        Ok(FrameAxes::Inertial(axes)) => Ok(axes),
        _ => Err(LeibnizError::validation(format!(
            "coverage requires an inertial scenario frame (e.g. J2000), got '{}'",
            scenario.frame()
        ))),
    }
}

fn ground_track_environment_requirements(
    trajectory: &Trajectory,
    reference_body: &BodyRegistryKey,
) -> LeibnizResult<EnvironmentResolutionRequirements> {
    let mut requirements =
        EnvironmentResolutionRequirements::default().with_rotation_body(reference_body);
    match &trajectory.frame().origin {
        FrameOrigin::CentralBody(name) => {
            requirements = requirements.with_vector_body(name);
        }
        FrameOrigin::Sun => {
            let sun = BodyRegistryKey::from_static("sun");
            requirements = requirements.with_vector_body(&sun);
        }
        FrameOrigin::Opaque(_) | FrameOrigin::SystemBarycenter { .. } => {}
    }
    Ok(requirements)
}

fn trajectory_body_fixed_states<E: BodyQuery + ProviderQuery + ?Sized>(
    trajectory: &Trajectory,
    reference_body: &BodyRegistryKey,
    environment: &E,
    scenario_epoch: f64,
    trajectory_epoch: f64,
    scenario_axes: InertialAxes,
) -> LeibnizResult<Vec<Vec<f64>>> {
    // Provider vectors and rotations are sampled in the scenario frame; the
    // trajectory must ride the same axes for the offset/rotation arithmetic
    // below to be frame-consistent.
    let axes_match = matches!(
        &trajectory.frame().axes,
        FrameAxes::Inertial(axes) if axes.spice_name() == scenario_axes.spice_name()
    );
    if !axes_match {
        return Err(LeibnizError::validation(
            "coverage ground track requires scenario-frame inertial trajectory axes after service normalization",
        ));
    }

    let rotation_provider = environment
        .rotation_provider(reference_body)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "coverage reference body '{}' is missing a resolved rotation provider",
                reference_body
            ))
        })?;

    let sun_key = BodyRegistryKey::from_static("sun");
    let reference_origin = match &trajectory.frame().origin {
        FrameOrigin::CentralBody(name) if name == reference_body => None,
        FrameOrigin::CentralBody(name) => Some(name),
        FrameOrigin::Sun => Some(&sun_key),
        FrameOrigin::Opaque(_) => {
            return Err(LeibnizError::validation(
                "coverage ground track does not support opaque trajectory origins",
            ));
        }
        FrameOrigin::SystemBarycenter { .. } => {
            return Err(LeibnizError::validation(
                "coverage ground track does not support barycentric trajectory origins",
            ));
        }
    };

    // Match the coverage-grid path: only subtract the reference body when the
    // trajectory origin still needs an origin shift. SameAsReference trajectories
    // are already reference-relative, so subtracting again would double-count
    // the reference ephemeris (e.g. lunar orbiter tracks under an Earth-central
    // scenario).
    let subtract_reference = reference_origin.is_some()
        && !reference_body_is_environment_origin(environment, reference_body);

    (0..trajectory.n_points())
        .map(|index| {
            let relative_time = trajectory.times()[index];
            let absolute_epoch = trajectory_epoch + relative_time;
            let sample_time = absolute_epoch - scenario_epoch;
            let state = trajectory.state_at(relative_time)?;
            let (position, _) = state.translational_components()?;
            let mut inertial_position = [position[0], position[1], position[2]];

            // No offset rotation: the trajectory has been normalized to the
            // scenario frame, matching the provider sampling axes.
            apply_reference_body_offset(
                environment,
                reference_origin,
                reference_body,
                subtract_reference,
                sample_time,
                None,
                &mut inertial_position,
            )?;

            let body_fixed =
                rotation_provider.inertial_to_fixed(sample_time, &inertial_position)?;
            Ok(vec![body_fixed[0], body_fixed[1], body_fixed[2]])
        })
        .collect()
}

fn require_body_in_scenario(
    body: &BodyRegistryKey,
    scenario: &crate::mission::scenario::ScenarioSpec,
) -> LeibnizResult<()> {
    if scenario
        .body_ids()
        .iter()
        .any(|candidate| candidate == body)
    {
        return Ok(());
    }
    Err(LeibnizError::validation(format!(
        "coverage reference body '{}' must appear in scenario body_ids",
        body.as_str()
    )))
}

#[cfg(test)]
mod tests {
    use crate::{
        analysis::{
            budget::AnalysisBudget,
            coverage::{
                CoverageGridRequest, CoverageGridSpec, CoverageService, GroundTrackRequest,
                SensorSpec,
            },
        },
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::{bodies::BodyRegistry, frames::Frame, spice::SpiceBackend},
        mission::scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            validation::Validatable,
        },
    };

    struct ForbiddenBudgetProbeSpice;

    impl SpiceBackend for ForbiddenBudgetProbeSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            panic!("coverage budget rejection reached environment resolution")
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            panic!("coverage budget rejection reached environment resolution")
        }

        fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
            panic!("coverage budget rejection reached environment resolution")
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            panic!("coverage budget rejection reached environment resolution")
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            panic!("coverage budget rejection reached environment resolution")
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            panic!("coverage budget rejection reached environment resolution")
        }
    }

    #[test]
    fn coverage_service_charges_both_builtin_leaves_before_environment_work() {
        let request = CoverageGridRequest {
            scenario: two_body_scenario(),
            trajectory: y_axis_trajectory(),
            sensor: SensorSpec::circular("cam", 10.0_f64.to_radians())
                .validate()
                .unwrap(),
            reference_body: Some(body("earth")),
            grid: CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0),
            time_span: Some((0.0, 60.0)),
            sample_step_s: 60.0,
        };
        let defaults = AnalysisBudget::default();
        let budget = AnalysisBudget::new(
            defaults.max_samples(),
            defaults.max_cells(),
            3,
            defaults.max_refinement_iterations(),
        )
        .unwrap();
        let ctx = Context::new(
            &ForbiddenBudgetProbeSpice,
            crate::environment::bodies::global_body_registry(),
        );

        let error = CoverageService::coverage_grid_with_budget(&request, budget, ctx)
            .expect_err("two samples x one cell x two built-in leaves must exceed cap three");
        assert!(error.to_string().contains("analysis total work 4"));
    }

    #[test]
    fn all_public_coverage_entrypoints_delegate_to_one_kernel_and_metric_reducer() {
        fn production(source: &str) -> &str {
            source
                .split("\n#[cfg(test)]\nmod tests")
                .next()
                .unwrap_or(source)
        }

        let service = production(include_str!("service.rs"));
        let access_kernel = production(include_str!("../access/grid.rs"));
        let grid_types = production(include_str!("grid.rs"));
        let scan = production(include_str!("scan.rs"));
        let batch = production(include_str!("batch.rs"));
        let scenario_binding = production(include_str!(
            "../../../../bindings/src/modules/analysis/coverage.rs"
        ));
        let provider_binding = production(include_str!(
            "../../../../bindings/src/modules/analysis/access.rs"
        ));

        assert_eq!(
            service
                .matches("access::compute_coverage_grid_with_budget(")
                .count(),
            1,
            "CoverageService must delegate exactly once to the access kernel"
        );
        assert_eq!(
            access_kernel
                .matches("pub fn compute_coverage_grid_with_budget(")
                .count(),
            1,
            "there must be one configurable public native coverage kernel"
        );
        assert_eq!(
            access_kernel.matches("find_switching_windows(").count(),
            1,
            "the kernel must own one pass-construction call site"
        );
        assert_eq!(
            access_kernel.matches("scan::cell_from_windows(").count(),
            1,
            "the kernel must use the shared per-cell metric reducer"
        );
        assert_eq!(
            scan.matches("fn cell_from_windows(").count(),
            1,
            "there must be one per-cell metric reducer"
        );
        assert_eq!(
            scan.matches("fn build_summary(").count(),
            1,
            "there must be one grid-summary reducer"
        );

        for removed_engine_symbol in [
            "struct CellScan",
            "fn scan_sample(",
            "pub fn compute_coverage_grid(",
            "pub fn compute_coverage_grid_multi(",
        ] {
            assert!(
                !grid_types.contains(removed_engine_symbol),
                "legacy grid engine symbol remains: {removed_engine_symbol}"
            );
        }
        for removed_batch_capability in ["grid_spec", "CoverageResult", "compute_coverage_grid("] {
            assert!(
                !batch.contains(removed_batch_capability),
                "raw batch still owns coverage-grid capability: {removed_batch_capability}"
            );
        }

        assert_eq!(
            scenario_binding
                .matches("CoverageService::coverage_grid_with_budget(")
                .count(),
            1,
            "the scenario binding must enter through CoverageService"
        );
        assert_eq!(
            provider_binding
                .matches("access::compute_coverage_grid_with_budget(")
                .count(),
            1,
            "the provider binding must enter the same access kernel"
        );
        assert!(
            scenario_binding.contains("reject_legacy_batch_grid(dict)?"),
            "the raw batch boundary must reject its retired grid capability"
        );
    }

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
    struct CentralBodyOnlyBatchSpice;

    #[derive(Clone, Copy)]
    struct TiltedAxesSpice;

    #[derive(Clone, Copy)]
    struct OffsetMoonSpice;

    impl SpiceBackend for CentralBodyOnlyBatchSpice {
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
                "coverage should consume prepared rotation providers instead of direct pxform calls",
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
                "coverage should not fall back to direct spkezr calls",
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
            if observer != "399" {
                return Err(LeibnizError::validation(format!(
                    "prepared coverage runtime should stay central-body-relative, got observer {observer}"
                )));
            }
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

    impl SpiceBackend for TiltedAxesSpice {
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
            from_frame: &str,
            to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            let rot_x_pos_90 = [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];
            let rot_x_neg_90 = [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]];
            let rotation = match (from_frame, to_frame) {
                ("J2000", "ECLIPJ2000") => rot_x_pos_90,
                ("ECLIPJ2000", "J2000") => rot_x_neg_90,
                _ => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            };
            Ok([
                [
                    rotation[0][0],
                    rotation[0][1],
                    rotation[0][2],
                    0.0,
                    0.0,
                    0.0,
                ],
                [
                    rotation[1][0],
                    rotation[1][1],
                    rotation[1][2],
                    0.0,
                    0.0,
                    0.0,
                ],
                [
                    rotation[2][0],
                    rotation[2][1],
                    rotation[2][2],
                    0.0,
                    0.0,
                    0.0,
                ],
                [
                    0.0,
                    0.0,
                    0.0,
                    rotation[0][0],
                    rotation[0][1],
                    rotation[0][2],
                ],
                [
                    0.0,
                    0.0,
                    0.0,
                    rotation[1][0],
                    rotation[1][1],
                    rotation[1][2],
                ],
                [
                    0.0,
                    0.0,
                    0.0,
                    rotation[2][0],
                    rotation[2][1],
                    rotation[2][2],
                ],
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
            Ok([0.0; 6])
        }
    }

    impl SpiceBackend for OffsetMoonSpice {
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
            target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            match (target, observer) {
                ("301", "399") => Ok([100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                ("399", "301") => Ok([-100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                _ if target == observer => Ok([0.0; 6]),
                _ => Ok([0.0; 6]),
            }
        }

        fn spkezr_batch(
            &self,
            target: &str,
            ets: &[f64],
            frame: &str,
            abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<Vec<[f64; 6]>> {
            ets.iter()
                .map(|&et| self.spkezr(target, et, frame, abcorr, observer))
                .collect()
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

    fn central_body_batch_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(CentralBodyOnlyBatchSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn tilted_axes_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(TiltedAxesSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn offset_moon_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(OffsetMoonSpice));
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
            vec![body("earth"), body("moon"), body("sun")],
            Vec::new(),
        )
        .expect("scenario should build")
    }

    fn sample_trajectory() -> Trajectory {
        Trajectory::new(
            vec![0.0, 60.0, 120.0],
            vec![
                7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 6990.0, 450.0, 0.0, -0.5, 7.4, 0.0, 6960.0, 900.0,
                0.0, -1.0, 7.3, 0.0,
            ],
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .expect("trajectory should build")
    }

    fn moon_centered_trajectory() -> Trajectory {
        Trajectory::new(
            vec![0.0, 60.0, 120.0],
            vec![
                7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 6990.0, 450.0, 0.0, -0.5, 7.4, 0.0, 6960.0, 900.0,
                0.0, -1.0, 7.3, 0.0,
            ],
            6,
            Frame::body_j2000("moon"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .expect("trajectory should build")
    }

    fn moon_centered_visible_earth_trajectory() -> Trajectory {
        let earth_radius = 6378.137;
        let altitude = 500.0;
        let moon_x = 100_000.0;
        let moon_relative_x = earth_radius + altitude - moon_x;

        Trajectory::new(
            vec![0.0, 60.0],
            vec![
                moon_relative_x,
                0.0,
                0.0,
                0.0,
                7.5,
                0.0,
                moon_relative_x,
                0.0,
                0.0,
                0.0,
                7.5,
                0.0,
            ],
            6,
            Frame::body_j2000("moon"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .expect("trajectory should build")
    }

    fn y_axis_trajectory() -> Trajectory {
        Trajectory::new(
            vec![0.0, 60.0],
            vec![
                0.0, 7000.0, 0.0, 0.0, 0.0, 0.0, 0.0, 7000.0, 0.0, 0.0, 0.0, 0.0,
            ],
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .expect("trajectory should build")
    }

    #[test]
    fn coverage_service_uses_scenario_central_body_by_default() {
        let ctx = test_context();
        let request = GroundTrackRequest {
            scenario: two_body_scenario(),
            trajectory: sample_trajectory(),
            reference_body: None,
        };

        let track = CoverageService::ground_track(&request, ctx)
            .expect("scenario-backed ground track should compute");

        assert_eq!(track.sc_lat.len(), request.trajectory.n_points());
        assert_eq!(track.sc_lon.len(), request.trajectory.n_points());
        assert_eq!(track.sc_r.len(), request.trajectory.n_points());
    }

    #[test]
    fn explicit_ground_track_budget_rejects_before_environment_and_accepts_exact_limit() {
        let defaults = AnalysisBudget::default();
        let low = AnalysisBudget::new(
            2,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();
        let request = GroundTrackRequest {
            scenario: two_body_scenario(),
            trajectory: sample_trajectory(),
            reference_body: None,
        };
        let forbidden = Context::new(
            &ForbiddenBudgetProbeSpice,
            crate::environment::bodies::global_body_registry(),
        );
        CoverageService::ground_track_with_budget(&request, low, forbidden)
            .expect_err("a two-sample ceiling must reject three trajectory rows");

        let exact = AnalysisBudget::new(
            3,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();
        let track = CoverageService::ground_track_with_budget(&request, exact, test_context())
            .expect("the exact custom ground-track sample ceiling must run");
        assert_eq!(track.sc_lat.len(), 3);
    }

    #[test]
    fn coverage_service_uses_resolved_environment_body_handles() {
        let ctx = central_body_batch_context();
        let request = GroundTrackRequest {
            scenario: two_body_scenario(),
            trajectory: sample_trajectory(),
            reference_body: None,
        };

        let track = CoverageService::ground_track(&request, ctx).expect(
            "ground track should resolve once and consume prepared body providers relative to the scenario central body",
        );

        assert_eq!(track.sc_lat.len(), request.trajectory.n_points());
        assert_eq!(track.sc_lon.len(), request.trajectory.n_points());
        assert_eq!(track.sc_r.len(), request.trajectory.n_points());
    }

    #[test]
    fn coverage_service_resolves_trajectory_origin_bodies_before_runtime() {
        let ctx = test_context();
        let request = GroundTrackRequest {
            scenario: ScenarioSpec::new(
                DynamicsSpec::TwoBody,
                "J2000",
                Some(0.0),
                Some(body("earth")),
                vec![body("earth")],
                Vec::new(),
            )
            .expect("scenario should build"),
            trajectory: moon_centered_trajectory(),
            reference_body: Some(body("earth")),
        };

        let track = CoverageService::ground_track(&request, ctx)
            .expect("ground track should pre-resolve trajectory-origin bodies");

        assert_eq!(track.sc_lat.len(), request.trajectory.n_points());
        assert_eq!(track.sc_lon.len(), request.trajectory.n_points());
        assert_eq!(track.sc_r.len(), request.trajectory.n_points());
    }

    #[test]
    fn coverage_service_allows_reference_body_outside_scenario_body_ids_when_requirements_resolve_it()
     {
        let ctx = test_context();
        let request = GroundTrackRequest {
            scenario: two_body_scenario(),
            trajectory: sample_trajectory(),
            reference_body: Some(body("mars")),
        };

        let track = CoverageService::ground_track(&request, ctx).expect(
            "ground track should resolve a non-scenario reference body from runtime requirements",
        );

        assert_eq!(track.sc_lat.len(), request.trajectory.n_points());
        assert_eq!(track.sc_lon.len(), request.trajectory.n_points());
        assert_eq!(track.sc_r.len(), request.trajectory.n_points());
    }

    #[test]
    fn coverage_service_normalizes_inertial_axes_before_body_fixed_projection() {
        // The trajectory rides J2000 while the scenario frame is ECLIPJ2000:
        // the service must normalize the trajectory to the SCENARIO frame
        // (the axes environment providers are sampled in) before the
        // body-fixed projection. The mock rotates +90 deg about X, so the
        // y-axis point lands on the z-axis (latitude 90 deg).
        let ctx = tilted_axes_context();
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "ECLIPJ2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth"), body("moon"), body("sun")],
            Vec::new(),
        )
        .expect("scenario should build");
        let request = GroundTrackRequest {
            scenario,
            trajectory: y_axis_trajectory(),
            reference_body: None,
        };

        let track = CoverageService::ground_track(&request, ctx)
            .expect("ground track should normalize inertial axes before body-fixed projection");

        assert_eq!(track.sc_lat.len(), 2);
        assert!(
            (track.sc_lat[0] - 90.0).abs() < 1.0e-6,
            "expected rotated ecliptic latitude, got {}",
            track.sc_lat[0]
        );
    }

    #[test]
    fn coverage_service_does_not_tilt_j2000_trajectories_in_j2000_scenarios() {
        // Frame-consistency regression: with a J2000 scenario and a J2000
        // trajectory no inertial normalization may occur — the historical
        // bug rotated every ground track into ECLIPJ2000 (a 23.44 deg
        // latitude error for real kernels). The mock body-fixed rotation is
        // the identity, so the y-axis point must stay on the equator.
        let ctx = tilted_axes_context();
        let request = GroundTrackRequest {
            scenario: two_body_scenario(),
            trajectory: y_axis_trajectory(),
            reference_body: None,
        };

        let track = CoverageService::ground_track(&request, ctx)
            .expect("ground track should compute without axis normalization");

        assert_eq!(track.sc_lat.len(), 2);
        assert!(
            track.sc_lat[0].abs() < 1.0e-6,
            "expected untilted equatorial latitude, got {}",
            track.sc_lat[0]
        );
    }

    #[test]
    fn coverage_service_normalizes_trajectory_origin_before_surface_horizon() {
        let ctx = offset_moon_context();
        let request = CoverageGridRequest {
            scenario: two_body_scenario(),
            trajectory: moon_centered_visible_earth_trajectory(),
            sensor: SensorSpec::circular("cam", 10.0_f64.to_radians())
                .validate()
                .unwrap(),
            reference_body: Some(body("earth")),
            grid: CoverageGridSpec::region(-10.0, 10.0, -10.0, 10.0, 20.0),
            time_span: Some((0.0, 60.0)),
            sample_step_s: 60.0,
        };

        let grid = CoverageService::coverage_grid(&request, ctx)
            .expect("coverage grid should normalize trajectory origin before access");

        assert_eq!(grid.cells.len(), 1);
        assert_eq!(grid.cells[0].num_passes, 1);
    }

    #[test]
    fn ground_track_skips_reference_subtraction_for_same_as_reference_trajectories() {
        // Earth-central scenario + moon-centered trajectory + moon reference:
        // the states are already moon-relative. Subtracting the lunar ephemeris
        // again would shift a 7000 km equatorial point by ~100_000 km.
        let ctx = offset_moon_context();
        let request = GroundTrackRequest {
            scenario: two_body_scenario(),
            trajectory: moon_centered_trajectory(),
            reference_body: Some(body("moon")),
        };

        let track = CoverageService::ground_track(&request, ctx).expect(
            "moon-centered ground track under an Earth-central scenario should compute",
        );

        assert_eq!(track.sc_lat.len(), request.trajectory.n_points());
        assert!(
            track.sc_lat[0].abs() < 1.0e-6,
            "expected equatorial latitude for a moon-relative +X state, got {}",
            track.sc_lat[0]
        );
        assert!(
            (track.sc_r[0] - 7000.0).abs() < 1.0e-6,
            "expected moon-relative radius 7000 km, got {} (double-subtracted ephemeris?)",
            track.sc_r[0]
        );
    }

    #[test]
    fn production_surface_uses_body_and_provider_facets_without_resolved_environment_signatures() {
        let source = include_str!("service.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("BodyQuery + ProviderQuery + ?Sized"),
            "coverage service should narrow body-fixed conversion to body/provider facets",
        );
        assert!(
            !production_surface.contains("ResolvedEnvironment"),
            "coverage service production surface should not depend on ResolvedEnvironment",
        );
    }
}
