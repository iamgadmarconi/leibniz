use crate::{
    access::{
        AccessConstraint, AccessEndpointSpec, AccessWindow, ScenarioAccessRequest, StateProvider,
        compute_access,
    },
    bodies::CelestialBody,
    context::Context,
    coverage::station::GroundStationSpec,
    errors::{LeibnizError, LeibnizResult},
    scenario::{BodyId, ScenarioSpec},
};

pub struct AccessService;

impl AccessService {
    pub fn compute(
        request: &ScenarioAccessRequest,
        constraints: &[&dyn AccessConstraint],
        ctx: Context<'_>,
    ) -> LeibnizResult<Vec<AccessWindow>> {
        let observer = resolve_endpoint(&request.observer, request.scenario.as_ref(), ctx)?;
        let target = resolve_endpoint(&request.target, request.scenario.as_ref(), ctx)?;
        compute_access(
            observer.as_ref(),
            target.as_ref(),
            constraints,
            request.time_span,
            request.sample_step_s,
            &request.config,
            &ctx,
        )
    }
}

fn resolve_endpoint(
    spec: &AccessEndpointSpec,
    scenario: &ScenarioSpec,
    ctx: Context<'_>,
) -> LeibnizResult<Box<dyn StateProvider>> {
    match spec {
        AccessEndpointSpec::Body(body) => {
            require_body_in_scenario(body, scenario)?;
            let resolved = resolve_body(body, ctx)?;
            Ok(Box::new(resolved))
        }
        AccessEndpointSpec::Trajectory(trajectory) => Ok(Box::new(trajectory.clone())),
        AccessEndpointSpec::SurfacePoint {
            body,
            lat_deg,
            lon_deg,
            alt_km,
        } => {
            require_body_in_scenario(body, scenario)?;
            let resolved = resolve_body(body, ctx)?;
            let station = GroundStationSpec::new(
                format!(
                    "surface:{}:{lat_deg:.6}:{lon_deg:.6}:{alt_km:.3}",
                    body.as_str()
                ),
                *lat_deg,
                *lon_deg,
            )
            .with_altitude(*alt_km)
            .with_body(resolved.key, resolved.radius_km);
            Ok(Box::new(station))
        }
    }
}

fn require_body_in_scenario(body: &BodyId, scenario: &ScenarioSpec) -> LeibnizResult<()> {
    if scenario.body_ids.iter().any(|candidate| candidate == body) {
        return Ok(());
    }
    Err(LeibnizError::validation(format!(
        "access endpoint body '{}' must appear in scenario body_ids",
        body.as_str()
    )))
}

fn resolve_body(body: &BodyId, ctx: Context<'_>) -> LeibnizResult<CelestialBody> {
    ctx.bodies()
        .get(body.as_str())
        .cloned()
        .ok_or_else(|| LeibnizError::validation(format!("unknown body '{}'", body.as_str())))
}

#[cfg(test)]
mod tests {
    use crate::{
        access::{
            AccessConfig, AccessEndpointSpec, AccessService, RangeConstraint, ScenarioAccessRequest,
        },
        bodies::BodyRegistry,
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spice::SpiceBackend,
        units::GravParam,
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

    impl SpiceBackend for MockSpice {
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

    fn body(id: &str) -> BodyId {
        BodyId::new(id).expect("body id should build")
    }

    fn test_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn two_body_scenario() -> crate::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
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
        let range = RangeConstraint::new(1.0e9);

        let windows = AccessService::compute(&request, &[&range], ctx)
            .expect("scenario-backed access should compute");

        assert!(!windows.is_empty());
    }
}
