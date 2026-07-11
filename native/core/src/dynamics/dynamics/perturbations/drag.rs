use super::{
    Perturbation, PerturbationEvaluation, PerturbationProviders, PerturbationStateRequirement,
    PerturbationStepContext,
    atmospheric_flow::AtmosphericRelativeFlowEvaluator,
    config::{DragPerturbationConfig, PerturbationKind},
    registry::PerturbationDescriptor,
};
use crate::{
    dynamics::dynamics::DynamicsState,
    environment::atmosphere::{AtmosphereModel, build_atmosphere},
    math::numerics::math::{is_finite_vec3, scale3},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        units::{AreaM2, BodyRadiusKm},
    },
};

/// Atmospheric drag perturbation backed by a pluggable atmosphere model.
///
/// Works in km / km/s.  Density is converted from kg/m^3 to kg/km^3 and
/// reference area from m^2 to km^2 so the resulting acceleration comes
/// out in km/s^2.
#[derive(Debug, Clone, Copy)]
pub struct DragConfig {
    pub cd: f64,
    pub area_m2: AreaM2,
    pub body_radius_km: BodyRadiusKm,
    /// Atmosphere-body angular velocity expressed in the same inertial axes
    /// as the propagated position and velocity supplied to this perturbation.
    pub omega: [f64; 3],
}

/// Compute the angular velocity vector from pole orientation and rotation rate.
///
/// Returns `rate * [cos(dec)*cos(ra), cos(dec)*sin(ra), sin(dec)]`
/// where `ra` and `dec` are converted from degrees to radians internally. The
/// returned components use the axes in which `ra` and `dec` were declared, so
/// direct callers must reframe them to match their propagated state. Resolved
/// scenarios obtain spin from the body-fixed SPICE state transform instead.
pub fn omega_from_pole(pole_ra_deg: f64, pole_dec_deg: f64, rate: f64) -> [f64; 3] {
    let ra = pole_ra_deg.to_radians();
    let dec = pole_dec_deg.to_radians();
    [
        rate * dec.cos() * ra.cos(),
        rate * dec.cos() * ra.sin(),
        rate * dec.sin(),
    ]
}

pub struct DragWithAtmosphereModel {
    cd: f64,
    area_m2: f64,
    flow: AtmosphericRelativeFlowEvaluator,
}

pub(crate) const fn descriptor() -> PerturbationDescriptor {
    PerturbationDescriptor {
        kind: PerturbationKind::Drag,
        id: "drag",
    }
}

pub(crate) fn build_drag(
    config: DragPerturbationConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn Perturbation>> {
    Ok(Box::new(DragWithAtmosphereModel::new(
        config.drag,
        providers,
        build_atmosphere(config.atmosphere)
            .map_err(|error| LeibnizError::config(error.to_string()))?,
    )?))
}

impl DragWithAtmosphereModel {
    pub(crate) fn new(
        params: DragConfig,
        providers: &PerturbationProviders,
        atmosphere: Box<dyn AtmosphereModel>,
    ) -> LeibnizResult<Self> {
        if !params.cd.is_finite() || params.cd <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "drag coefficient must be finite and positive, got {}",
                params.cd
            )));
        }
        if !params.area_m2.raw().is_finite() || params.area_m2.raw() <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "drag area must be finite and positive, got {} m^2",
                params.area_m2.raw()
            )));
        }
        Ok(Self {
            cd: params.cd,
            area_m2: params.area_m2.raw(),
            flow: AtmosphericRelativeFlowEvaluator::from_providers(
                params.body_radius_km.raw(),
                params.omega,
                providers,
                atmosphere,
            )?,
        })
    }

    fn dynamic_mass_kg(&self, state: &[f64]) -> LeibnizResult<f64> {
        let state =
            crate::dynamics::dynamics::TranslationalMassState7::decode(state).map_err(|_| {
                LeibnizError::validation(format!(
                    "drag requires a translational-mass 7-state, got {} values",
                    state.len()
                ))
            })?;
        if !state.mass_kg.is_finite() || state.mass_kg <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "drag requires finite runtime mass > 0 kg, got {}",
                state.mass_kg
            )));
        }
        Ok(state.mass_kg)
    }

    fn acceleration_impl(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        current_mass_kg: f64,
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        if !current_mass_kg.is_finite() || current_mass_kg <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "drag requires finite runtime mass > 0 kg, got {current_mass_kg}"
            )));
        }

        let flow = self.flow.sample(t, *r, *v, step)?;
        let force_i_n = flow.drag_force_i_n(self.cd, self.area_m2)?;
        // N / kg gives m/s^2; divide by 1000 for the kernel's km/s^2.
        let a_drag = scale3(force_i_n, 1.0 / (current_mass_kg * 1.0e3));
        if !is_finite_vec3(a_drag) {
            return Err(LeibnizError::runtime(
                "drag evaluation produced non-finite acceleration",
            ));
        }
        let candidate = [
            a_out[0] + a_drag[0],
            a_out[1] + a_drag[1],
            a_out[2] + a_drag[2],
        ];
        if !is_finite_vec3(candidate) {
            return Err(LeibnizError::runtime(
                "drag acceleration accumulation became non-finite",
            ));
        }
        *a_out = candidate;
        Ok(PerturbationEvaluation {
            density_provenance: Some(flow.density().provenance().clone()),
        })
    }

    fn acceleration_for_state_impl(
        &self,
        t: f64,
        state: &[f64],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        let mass_kg = self.dynamic_mass_kg(state)?;
        let position = &state[0..3];
        let velocity = &state[3..6];
        self.acceleration_impl(
            t,
            &[position[0], position[1], position[2]],
            &[velocity[0], velocity[1], velocity[2]],
            mass_kg,
            step,
            a_out,
        )
    }
}

impl Perturbation for DragWithAtmosphereModel {
    fn term_id(&self) -> &'static str {
        "drag"
    }

    fn required_state_layout(&self) -> PerturbationStateRequirement {
        PerturbationStateRequirement::TranslationalMass
    }

    fn acceleration(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        let _ = (t, r, v, a_out);
        Err(LeibnizError::validation(
            "drag acceleration requires a translational-mass 7-state",
        ))
    }

    fn acceleration_for_state(
        &self,
        t: f64,
        state: &[f64],
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        let mut step = PerturbationStepContext::default();
        self.acceleration_for_state_impl(t, state, &mut step, a_out)
    }

    fn acceleration_with_context(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        let _ = (t, r, v, step, a_out);
        Err(LeibnizError::validation(
            "drag acceleration requires a translational-mass 7-state",
        ))
    }

    fn acceleration_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) -> LeibnizResult<PerturbationEvaluation> {
        self.acceleration_for_state_impl(t, state, step, a_out)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{DragConfig, DragWithAtmosphereModel};
    use crate::{
        dynamics::dynamics::{
            DynamicsState, TranslationalMassState7, TranslationalState6,
            perturbations::{
                Perturbation, PerturbationProviders, config::DragPerturbationConfig,
                rotation::RotationProvider,
            },
        },
        environment::{
            atmosphere::{
                AtmosphereConfig, AtmosphereError, AtmosphereModel, DensitySample, DensitySource,
                ExponentialAtmosphereConfig,
            },
            frames::ecliptic::j2000_to_eclipj2000_matrix,
        },
        math::numerics::math::mul_mat3_vec3,
        runtime::units::{AreaM2, BodyRadiusKm},
    };

    struct FixedAtmosphere(f64);

    struct FailingAtmosphere;

    impl AtmosphereModel for FixedAtmosphere {
        fn source(&self) -> DensitySource {
            DensitySource::Other("fixed-test")
        }

        fn density_sample(
            &self,
            _t: f64,
            _altitude_km: f64,
            _lat_rad: f64,
            _lon_rad: f64,
        ) -> Result<DensitySample, AtmosphereError> {
            DensitySample::primary(self.0, self.source())
        }
    }

    impl AtmosphereModel for FailingAtmosphere {
        fn source(&self) -> DensitySource {
            DensitySource::Other("failing-drag-test")
        }

        fn density_sample(
            &self,
            _t: f64,
            _altitude_km: f64,
            _lat_rad: f64,
            _lon_rad: f64,
        ) -> Result<DensitySample, AtmosphereError> {
            Err(AtmosphereError::model_failure(
                self.source(),
                "drag density provider failed",
            ))
        }
    }

    #[test]
    fn omega_from_pole_north_pole() {
        let omega = super::omega_from_pole(0.0, 90.0, 7.292e-5);
        assert!(omega[0].abs() < 1e-20);
        assert!(omega[1].abs() < 1e-20);
        assert!((omega[2] - 7.292e-5).abs() < 1e-20);
    }

    #[test]
    fn omega_from_pole_equator_prime_meridian() {
        let omega = super::omega_from_pole(0.0, 0.0, 1.0);
        assert!((omega[0] - 1.0).abs() < 1e-15);
        assert!(omega[1].abs() < 1e-15);
        assert!(omega[2].abs() < 1e-15);
    }

    #[test]
    fn omega_from_pole_equator_90_deg() {
        let omega = super::omega_from_pole(90.0, 0.0, 1.0);
        assert!(omega[0].abs() < 1e-15);
        assert!((omega[1] - 1.0).abs() < 1e-15);
        assert!(omega[2].abs() < 1e-15);
    }

    #[test]
    fn drag_uses_injected_atmosphere_model() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");

        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let mut accel = [0.0; 3];
        drag.acceleration_for_state(0.0, &state.encode(), &mut accel)
            .expect("drag should evaluate");

        assert!(accel[1] < 0.0);
    }

    #[test]
    fn resolved_rotation_provider_is_the_atmospheric_spin_authority() {
        let omega = 7.292_115_9e-5;
        let rotation = Arc::new(
            RotationProvider::new_sampled_kinematics(
                Arc::from(vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
                Arc::from(vec![0.0, 0.0, omega]),
                Arc::from(vec![0.0]),
            )
            .expect("rotation kinematics should build"),
        );
        let providers = PerturbationProviders {
            rotation: Some(rotation),
            ..PerturbationProviders::default()
        };
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6_378.0),
                // Deliberately disagree with the provider: production
                // resolved kinematics must be authoritative.
                omega: [0.0; 3],
            },
            &providers,
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");
        let radius_km = 6_878.0;
        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [radius_km, 0.0, 0.0],
                velocity: [0.0, omega * radius_km, 0.0],
            },
            mass_kg: 4.0,
        };
        let mut acceleration = [0.0; 3];

        drag.acceleration_for_state(0.0, &state.encode(), &mut acceleration)
            .expect("co-rotating atmosphere sample should evaluate");

        assert_eq!(acceleration, [0.0; 3]);
    }

    #[test]
    fn orientation_only_provider_does_not_fall_back_to_catalog_spin() {
        let rotation = Arc::new(
            RotationProvider::new_sampled(
                Arc::from(vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
                Arc::from(vec![0.0]),
            )
            .expect("orientation-only provider should build"),
        );
        let providers = PerturbationProviders {
            rotation: Some(rotation),
            ..PerturbationProviders::default()
        };
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6_378.0),
                omega: [0.0, 0.0, 7.292_115_9e-5],
            },
            &providers,
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");
        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6_878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let mut acceleration = [0.0; 3];

        let error = drag
            .acceleration_for_state(0.0, &state.encode(), &mut acceleration)
            .expect_err("resolved orientation without spin kinematics must fail closed");

        assert!(
            error
                .to_string()
                .contains("does not supply angular-velocity")
        );
        assert_eq!(acceleration, [0.0; 3]);
    }

    #[test]
    fn drag_vacuum_is_an_exact_successful_zero() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0; 3],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(0.0)),
        )
        .expect("vacuum drag model should build");
        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let mut acceleration = [0.0; 3];

        drag.acceleration_for_state(0.0, &state.encode(), &mut acceleration)
            .expect("physical vacuum must remain a successful drag sample");

        assert_eq!(acceleration, [0.0; 3]);
    }

    #[test]
    fn drag_rejects_invalid_runtime_mass_without_output() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0; 3],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");

        for invalid_mass in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let state = [6878.0, 0.0, 0.0, 0.0, 7.5, 0.0, invalid_mass];
            let mut acceleration = [0.0; 3];
            drag.acceleration_for_state(0.0, &state, &mut acceleration)
                .expect_err("invalid runtime mass must fail explicitly");
            assert_eq!(acceleration, [0.0; 3]);
        }
    }

    #[test]
    fn drag_propagates_atmosphere_failure() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0; 3],
            },
            &super::PerturbationProviders::default(),
            Box::new(FailingAtmosphere),
        )
        .expect("drag model should build");
        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let mut accel = [0.0; 3];

        let error = drag
            .acceleration_for_state(0.0, &state.encode(), &mut accel)
            .expect_err("atmosphere failure must escape the drag force path");

        assert!(error.to_string().contains("drag density provider failed"));
        assert_eq!(accel, [0.0; 3]);
    }

    #[test]
    fn drag_propagates_rotation_coverage_failure_without_output() {
        let rotation = Arc::new(
            RotationProvider::new_sampled(
                Arc::from(vec![
                    1.0, 0.0, 0.0, // t = 0 row 1
                    0.0, 1.0, 0.0, // t = 0 row 2
                    0.0, 0.0, 1.0, // t = 0 row 3
                    1.0, 0.0, 0.0, // t = 1 row 1
                    0.0, 1.0, 0.0, // t = 1 row 2
                    0.0, 0.0, 1.0, // t = 1 row 3
                ]),
                Arc::from(vec![0.0, 1.0]),
            )
            .expect("sampled identity rotation should build"),
        );
        let providers = PerturbationProviders {
            rotation: Some(rotation),
            ..PerturbationProviders::default()
        };
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6_378.0),
                omega: [0.0; 3],
            },
            &providers,
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");
        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6_878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let mut acceleration = [0.0; 3];

        let error = drag
            .acceleration_for_state(2.0, &state.encode(), &mut acceleration)
            .expect_err("drag must reject a rotation query beyond prepared coverage");

        assert!(
            error
                .to_string()
                .contains("outside closed sampled interval")
        );
        assert_eq!(acceleration, [0.0; 3]);
    }

    #[test]
    fn drag_acceleration_for_state_uses_live_mass_from_mass_extended_state() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");

        let state_mass_4 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let state_mass_2 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 2.0,
        };

        let mut accel_mass_4 = [0.0; 3];
        drag.acceleration_for_state(0.0, &state_mass_4.encode(), &mut accel_mass_4)
            .expect("drag should evaluate");

        let mut accel_mass_2 = [0.0; 3];
        drag.acceleration_for_state(0.0, &state_mass_2.encode(), &mut accel_mass_2)
            .expect("drag should evaluate");

        assert!((accel_mass_2[1] - 2.0 * accel_mass_4[1]).abs() < 1.0e-18);
    }

    #[test]
    fn drag_acceleration_for_state_with_context_uses_live_mass_from_mass_extended_state() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");

        let state_mass_4 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let state_mass_2 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 2.0,
        };

        let mut accel_mass_4 = [0.0; 3];
        let mut accel_mass_2 = [0.0; 3];
        let mut step = super::PerturbationStepContext::default();

        drag.acceleration_for_state_with_context(
            0.0,
            &state_mass_4.encode(),
            &mut step,
            &mut accel_mass_4,
        )
        .expect("drag should evaluate");
        drag.acceleration_for_state_with_context(
            0.0,
            &state_mass_2.encode(),
            &mut step,
            &mut accel_mass_2,
        )
        .expect("drag should evaluate");

        assert!((accel_mass_2[1] - 2.0 * accel_mass_4[1]).abs() < 1.0e-18);
    }

    #[test]
    fn drag_acceleration_trait_path_rejects_missing_runtime_mass() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");

        let translational = TranslationalState6 {
            position: [6878.0, 0.0, 0.0],
            velocity: [0.0, 7.5, 0.0],
        };
        let mut accel = [0.0; 3];
        drag.acceleration(
            0.0,
            &translational.position,
            &translational.velocity,
            &mut accel,
        )
        .expect_err("massless drag trait path must fail explicitly");

        assert_eq!(accel, [0.0; 3]);
    }

    #[test]
    fn drag_acceleration_with_context_trait_path_rejects_missing_runtime_mass() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");

        let translational = TranslationalState6 {
            position: [6878.0, 0.0, 0.0],
            velocity: [0.0, 7.5, 0.0],
        };
        let mut accel = [0.0; 3];
        let mut step = super::PerturbationStepContext::default();
        drag.acceleration_with_context(
            0.0,
            &translational.position,
            &translational.velocity,
            &mut step,
            &mut accel,
        )
        .expect_err("massless drag trait path must fail explicitly");

        assert_eq!(accel, [0.0; 3]);
    }

    #[test]
    fn drag_state_path_rejects_non_mass_extended_state() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        )
        .expect("drag model should build");

        let translational = TranslationalState6 {
            position: [6878.0, 0.0, 0.0],
            velocity: [0.0, 7.5, 0.0],
        };
        let mut accel = [0.0; 3];
        drag.acceleration_for_state(0.0, &translational.encode(), &mut accel)
            .expect_err("non-mass drag state must fail explicitly");

        assert_eq!(accel, [0.0; 3]);
    }

    #[test]
    fn drag_magnitude_matches_si_formula_at_400km() {
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(10.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(2.36e-12)),
        )
        .expect("drag model should build");

        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6778.0, 0.0, 0.0],
                velocity: [0.0, 7.67, 0.0],
            },
            mass_kg: 1000.0,
        };
        let mut accel = [0.0; 3];
        drag.acceleration_for_state(0.0, &state.encode(), &mut accel)
            .expect("drag should evaluate");

        // Reference SI calculation:
        //   a_si = 0.5 * Cd * (A/m) * rho * v^2
        //        = 0.5 * 2.2 * (10/1000) * 2.36e-12 * 7670^2 m/s^2
        //        = 1.527e-6 m/s^2 = 1.527e-9 km/s^2
        let a_mag = (accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]).sqrt();
        let expected_km_s2 = 1.527e-9;
        let rel_err = (a_mag - expected_km_s2).abs() / expected_km_s2;
        assert!(
            rel_err < 1.0e-3,
            "drag magnitude {a_mag} km/s^2 should match SI formula {expected_km_s2} km/s^2"
        );
    }

    #[test]
    fn drag_acceleration_is_transform_equivalent_between_j2000_and_eclipj2000() {
        let j2000_to_eclipj2000 = j2000_to_eclipj2000_matrix();
        let omega_j2000 = [1.5e-5, -2.0e-5, 7.0e-5];
        let omega_eclipj2000 = mul_mat3_vec3(j2000_to_eclipj2000, omega_j2000);
        let position_j2000 = [6_900.0, 250.0, -125.0];
        let velocity_j2000 = [1.25, 7.4, 0.8];
        let mass_kg = 500.0;

        let build = |omega| {
            DragWithAtmosphereModel::new(
                DragConfig {
                    cd: 2.2,
                    area_m2: AreaM2::new(10.0),
                    body_radius_km: BodyRadiusKm::new(6378.0),
                    omega,
                },
                &super::PerturbationProviders::default(),
                Box::new(FixedAtmosphere(2.36e-12)),
            )
            .expect("drag model should build")
        };
        let j2000 = build(omega_j2000);
        let eclipj2000 = build(omega_eclipj2000);
        let j2000_state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: position_j2000,
                velocity: velocity_j2000,
            },
            mass_kg,
        };
        let eclipj2000_state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: mul_mat3_vec3(j2000_to_eclipj2000, position_j2000),
                velocity: mul_mat3_vec3(j2000_to_eclipj2000, velocity_j2000),
            },
            mass_kg,
        };

        let mut j2000_acceleration = [0.0; 3];
        j2000
            .acceleration_for_state(0.0, &j2000_state.encode(), &mut j2000_acceleration)
            .expect("J2000 drag should evaluate");
        let mut eclipj2000_acceleration = [0.0; 3];
        eclipj2000
            .acceleration_for_state(
                0.0,
                &eclipj2000_state.encode(),
                &mut eclipj2000_acceleration,
            )
            .expect("ECLIPJ2000 drag should evaluate");

        let expected_eclipj2000 = mul_mat3_vec3(j2000_to_eclipj2000, j2000_acceleration);
        for (actual, expected) in eclipj2000_acceleration.into_iter().zip(expected_eclipj2000) {
            assert!((actual - expected).abs() <= 1.0e-21);
        }
    }

    #[test]
    fn build_drag_accepts_typed_drag_config() {
        let perturbation = super::build_drag(
            DragPerturbationConfig {
                drag: DragConfig {
                    cd: 2.2,
                    area_m2: AreaM2::new(2.0),
                    body_radius_km: BodyRadiusKm::new(6378.0),
                    omega: [0.0, 0.0, 0.0],
                },
                atmosphere: AtmosphereConfig::Exponential(ExponentialAtmosphereConfig {
                    rho0: 1.225,
                    h0: 0.0,
                    scale_height: 8.5,
                }),
            },
            &super::PerturbationProviders::default(),
        )
        .expect("typed drag config should build a perturbation");

        assert_eq!(perturbation.term_id(), "drag");
    }
}
