use crate::{
    dynamics::{
        attitude::{
            reference_orbit::ReferenceOrbit,
            rigid_body::RigidBodyDynamics,
            torques::{TorqueModelConfig, build_torque_models},
        },
        dynamics::{PropagationDynamics, providers::EnvironmentQuery},
    },
    mission::attitude::MassProperties,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
    },
};

/// Validated rigid-body composition input (`*Spec` naming per rules.md).
#[derive(Debug, Clone)]
pub struct RigidBodySpec {
    pub mass_properties: MassProperties,
    pub layout: RigidBodyLayout,
    pub torques: Vec<TorqueModelConfig>,
    /// Some(_) selects attitude-only mode (layout.coupled() must be false).
    pub reference_orbit: Option<ReferenceOrbit>,
}

impl RigidBodySpec {
    /// Structural validation of the spec shape:
    /// - mass properties and every torque config validate,
    /// - `layout.coupled()` must equal `reference_orbit.is_none()` (coupled
    ///   layouts read r,v from the translational base; attitude-only layouts
    ///   need a reference orbit),
    /// - M1 layouts carry no wheel/gimbal dynamic states,
    /// - a present reference orbit validates.
    pub fn validate(&self) -> LeibnizResult<()> {
        self.mass_properties.validate()?;
        for torque in &self.torques {
            torque.validate()?;
        }
        if self.layout.coupled() && self.reference_orbit.is_some() {
            return Err(LeibnizError::validation(
                "coupled rigid-body specs must not carry a reference orbit \
                 (the coupled translational base supplies r, v to torque models)",
            ));
        }
        if !self.layout.coupled() && self.reference_orbit.is_none() {
            return Err(LeibnizError::validation(
                "attitude-only rigid-body specs require a reference orbit \
                 (no translational base supplies r, v to torque models)",
            ));
        }
        // Message kept identical to RigidBodyDynamics::validate_m1_actuator_free.
        if self.layout.wheel_count() > 0 || self.layout.gimbal_count() > 0 {
            return Err(LeibnizError::validation(
                "rigid-body reaction-wheel/CMG dynamic states arrive with actuator support \
                 (M3); M1 layouts require wheel_count == 0 and gimbal_count == 0",
            ));
        }
        if let Some(reference_orbit) = &self.reference_orbit {
            reference_orbit.validate()?;
        }
        Ok(())
    }
}

/// Wrap a composed translational stack in coupled rigid-body dynamics.
///
/// Ordering is frozen: translational perturbations compose INSIDE (on
/// `base`), the rigid-body decorator wraps OUTSIDE.
///
/// `environment` is required only when the spec carries an `Srp` torque
/// config (sun ephemeris); every other torque model builds with `None`.
pub(crate) fn compose_rigid_body(
    base: Box<dyn PropagationDynamics>,
    spec: &RigidBodySpec,
    environment: Option<&dyn EnvironmentQuery>,
) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    spec.validate()?;
    if !spec.layout.coupled() {
        return Err(LeibnizError::validation(
            "compose_rigid_body requires a coupled rigid-body layout \
             (attitude-only specs use build_attitude_only)",
        ));
    }
    let torques = build_torque_models(&spec.torques, &spec.mass_properties, environment)?;
    Ok(Box::new(RigidBodyDynamics::coupled(
        base,
        &spec.mass_properties,
        spec.layout,
        torques,
    )?))
}

/// Build attitude-only rigid-body dynamics (no translational base; the
/// reference orbit supplies r, v to torque models).
///
/// `environment` is required only when the spec carries an `Srp` torque
/// config (sun ephemeris); every other torque model builds with `None`.
pub(crate) fn build_attitude_only(
    spec: &RigidBodySpec,
    environment: Option<&dyn EnvironmentQuery>,
) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    spec.validate()?;
    if spec.layout.coupled() {
        return Err(LeibnizError::validation(
            "build_attitude_only requires a non-coupled rigid-body layout \
             (coupled specs use compose_rigid_body)",
        ));
    }
    let torques = build_torque_models(&spec.torques, &spec.mass_properties, environment)?;
    // Unreachable by validate() above; kept as a defensive guard.
    let reference_orbit = spec.reference_orbit.clone().ok_or_else(|| {
        LeibnizError::validation(
            "attitude-only rigid-body specs require a reference orbit \
             (no translational base supplies r, v to torque models)",
        )
    })?;
    Ok(Box::new(RigidBodyDynamics::attitude_only(
        &spec.mass_properties,
        spec.layout,
        torques,
        reference_orbit,
    )?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::dynamics::{ModelFactory, ModelSpec},
        runtime::units::GravParam,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    fn mass_properties() -> MassProperties {
        MassProperties::new(diag(120.0, 100.0, 80.0), [0.0; 3]).expect("SPD inertia should build")
    }

    fn layout(coupled: bool, wheels: u8, gimbals: u8) -> RigidBodyLayout {
        RigidBodyLayout::new(coupled, false, wheels, gimbals).expect("layout should build")
    }

    fn kepler() -> ReferenceOrbit {
        ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
        }
    }

    fn spec(layout: RigidBodyLayout, reference_orbit: Option<ReferenceOrbit>) -> RigidBodySpec {
        RigidBodySpec {
            mass_properties: mass_properties(),
            layout,
            torques: vec![TorqueModelConfig::GravityGradient {
                mu_km3_s2: MU_EARTH_KM3_S2,
            }],
            reference_orbit,
        }
    }

    fn unwrap_err<T>(result: LeibnizResult<T>, what: &str) -> LeibnizError {
        match result {
            Ok(_) => panic!("{what} must be rejected"),
            Err(err) => err,
        }
    }

    #[test]
    fn rigid_body_spec_validation_rejects_inconsistent_shapes() {
        // Consistent shapes pass.
        spec(layout(true, 0, 0), None)
            .validate()
            .expect("coupled spec without a reference orbit should validate");
        spec(layout(false, 0, 0), Some(kepler()))
            .validate()
            .expect("attitude-only spec with a reference orbit should validate");

        // Coupled layout carrying a reference orbit.
        let err = unwrap_err(
            spec(layout(true, 0, 0), Some(kepler())).validate(),
            "coupled layout with a reference orbit",
        );
        assert!(
            err.to_string().contains("must not carry a reference orbit"),
            "unexpected error: {err}",
        );

        // Attitude-only layout without a reference orbit.
        let err = unwrap_err(
            spec(layout(false, 0, 0), None).validate(),
            "attitude-only layout without a reference orbit",
        );
        assert!(
            err.to_string().contains("require a reference orbit"),
            "unexpected error: {err}",
        );

        // Wheel states are an M3 feature.
        let err = unwrap_err(
            spec(layout(false, 2, 0), Some(kepler())).validate(),
            "wheel_count 2 in M1",
        );
        assert!(err.to_string().contains("M3"), "unexpected error: {err}",);

        // Invalid torque configs propagate.
        let mut bad_torque = spec(layout(true, 0, 0), None);
        bad_torque.torques = vec![TorqueModelConfig::GravityGradient { mu_km3_s2: -1.0 }];
        assert!(bad_torque.validate().is_err(), "invalid torque config");

        // Invalid reference orbits propagate.
        let bad_orbit = spec(
            layout(false, 0, 0),
            Some(ReferenceOrbit::Kepler {
                mu_km3_s2: MU_EARTH_KM3_S2,
                r0_km: [0.0; 3],
                v0_km_s: [0.0, 7.5, 0.0],
            }),
        );
        assert!(bad_orbit.validate().is_err(), "invalid reference orbit");
    }

    #[test]
    fn compose_entry_points_enforce_layout_mode() {
        let base = ModelFactory::build(&ModelSpec::TwoBody {
            mu: GravParam::new(MU_EARTH_KM3_S2),
        })
        .expect("two-body base should build");

        // Happy path: coupled composition yields the 13-dim decorator.
        let composed = compose_rigid_body(base, &spec(layout(true, 0, 0), None), None)
            .expect("coupled composition should succeed");
        assert_eq!(composed.dim(), 13);

        // compose_rigid_body demands a coupled layout.
        let base = ModelFactory::build(&ModelSpec::TwoBody {
            mu: GravParam::new(MU_EARTH_KM3_S2),
        })
        .expect("two-body base should build");
        let err = unwrap_err(
            compose_rigid_body(base, &spec(layout(false, 0, 0), Some(kepler())), None),
            "attitude-only spec through compose_rigid_body",
        );
        assert!(
            err.to_string().contains("coupled rigid-body layout"),
            "unexpected error: {err}",
        );

        // Happy path: attitude-only build yields the 7-dim model.
        let attitude_only = build_attitude_only(&spec(layout(false, 0, 0), Some(kepler())), None)
            .expect("attitude-only build should succeed");
        assert_eq!(attitude_only.dim(), 7);

        // build_attitude_only demands a non-coupled layout.
        let err = unwrap_err(
            build_attitude_only(&spec(layout(true, 0, 0), None), None),
            "coupled spec through build_attitude_only",
        );
        assert!(
            err.to_string().contains("non-coupled rigid-body layout"),
            "unexpected error: {err}",
        );
    }
}
