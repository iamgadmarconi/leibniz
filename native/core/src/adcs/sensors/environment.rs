//! AOCS environment facade (M5, owned by m5-environment).
//!
//! The [`AocsEnvironment`] trait adapts sun/eclipse/magnetic-field models
//! for FSW consumption (plan Part 2). The M5 closed-loop truth is
//! attitude-only (a `ReferenceOrbit` around a central body at the inertial
//! origin), so the M5 environment is fully analytic: a fixed inertial sun
//! direction, the shared eclipse shadow functions
//! (`crate::environment::eclipse`), and the M2 dipole magnetic field
//! (`crate::environment::magnetics`). A SPICE-backed implementation arrives
//! in a later milestone behind the same trait.
//!
//! FROZEN conventions: J2000 inertial axes; translational km, km/s;
//! magnetic field tesla; time seconds; shadow factor 1.0 = fully sunlit,
//! 0.0 = full umbra.

use std::sync::Arc;

use crate::{
    environment::{
        eclipse::{EclipseModel, shadow_fraction},
        magnetics::{MagneticFieldConfig, MagneticFieldModel, build_magnetic_field},
    },
    math::numerics::math::{is_finite_vec3, norm3, normalize3, scale3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Environmental references consumed by the M5 sensor models (FROZEN trait).
///
/// All vectors are on J2000 inertial axes; positions km; fields tesla;
/// times seconds.
pub trait AocsEnvironment: Send + Sync {
    /// Unit sun direction (spacecraft-to-sun) on J2000 inertial axes at
    /// `t_s` seconds, or `None` when no sun model is configured.
    fn sun_direction_i(&self, t_s: f64) -> Option<[f64; 3]>;

    /// Visible-sun shadow factor in [0, 1] at inertial position `r_i_km`
    /// (km) and time `t_s` (seconds): 1.0 = fully sunlit, 0.0 = full
    /// umbra, intermediate = penumbra. Without an eclipse model the
    /// environment reports fully sunlit (1.0).
    fn shadow_factor(&self, t_s: f64, r_i_km: [f64; 3]) -> LeibnizResult<f64>;

    /// Magnetic-field vector in tesla on J2000 inertial axes at inertial
    /// position `r_i_km` (km) and time `t_s` (seconds), or `None` when no
    /// magnetic-field model is configured.
    fn b_field_i_t(&self, t_s: f64, r_i_km: [f64; 3]) -> LeibnizResult<Option<[f64; 3]>>;
}

/// Environment with no configured models: no sun direction, always fully
/// sunlit, no magnetic field. The M4-equivalent default.
#[derive(Debug, Default)]
pub struct NullAocsEnvironment;

impl AocsEnvironment for NullAocsEnvironment {
    fn sun_direction_i(&self, _t_s: f64) -> Option<[f64; 3]> {
        None
    }

    fn shadow_factor(&self, _t_s: f64, _r_i_km: [f64; 3]) -> LeibnizResult<f64> {
        Ok(1.0)
    }

    fn b_field_i_t(&self, _t_s: f64, _r_i_km: [f64; 3]) -> LeibnizResult<Option<[f64; 3]>> {
        Ok(None)
    }
}

/// Minimum accepted sun-direction norm (guards degenerate normalization).
const MIN_SUN_DIRECTION_NORM: f64 = 1.0e-12;

/// Minimum accepted sun distance, km (anything closer is a config error
/// for the eclipse geometry, not a physical sun).
const MIN_SUN_DISTANCE_KM: f64 = 1000.0;

/// Fixed analytic sun model: constant inertial direction and distance.
#[derive(Debug, Clone)]
pub struct SunModelSpec {
    /// Unit spacecraft-to-sun direction on J2000 inertial axes.
    pub direction_i: [f64; 3],
    /// Sun distance, km (used by the conical eclipse geometry).
    pub distance_km: f64,
}

impl SunModelSpec {
    /// Structural validation: finite direction with norm above
    /// [`MIN_SUN_DIRECTION_NORM`] (it need not be pre-normalized; the
    /// builder normalizes), finite distance of at least
    /// [`MIN_SUN_DISTANCE_KM`].
    pub fn validate(&self) -> LeibnizResult<()> {
        if !is_finite_vec3(self.direction_i) || norm3(self.direction_i) <= MIN_SUN_DIRECTION_NORM {
            return Err(LeibnizError::validation(format!(
                "sun model: direction_i must be finite with norm above \
                 {MIN_SUN_DIRECTION_NORM:e} (got {:?})",
                self.direction_i,
            )));
        }
        if !self.distance_km.is_finite() || self.distance_km < MIN_SUN_DISTANCE_KM {
            return Err(LeibnizError::validation(format!(
                "sun model: distance_km must be finite and at least \
                 {MIN_SUN_DISTANCE_KM} km (got {})",
                self.distance_km,
            )));
        }
        Ok(())
    }
}

/// Eclipse geometry specification (shared shadow functions,
/// `crate::environment::eclipse`).
#[derive(Debug, Clone)]
pub struct EclipseSpec {
    /// Shadow-geometry model (cylindrical or conical).
    pub model: EclipseModel,
    /// Occulting-body radius, km (central body at the inertial origin).
    pub occulting_body_radius_km: f64,
    /// Sun radius, km.
    pub sun_radius_km: f64,
}

impl EclipseSpec {
    /// Structural validation: both radii positive finite.
    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.occulting_body_radius_km.is_finite() || self.occulting_body_radius_km <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "eclipse spec: occulting_body_radius_km must be positive \
                 finite (got {})",
                self.occulting_body_radius_km,
            )));
        }
        if !self.sun_radius_km.is_finite() || self.sun_radius_km <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "eclipse spec: sun_radius_km must be positive finite (got {})",
                self.sun_radius_km,
            )));
        }
        Ok(())
    }
}

/// Declarative AOCS environment specification. All-`None` (the `Default`)
/// builds the [`NullAocsEnvironment`], the M4-equivalent behavior.
#[derive(Debug, Clone, Default)]
pub struct AocsEnvironmentSpec {
    /// Fixed analytic sun model, or `None` for no sun.
    pub sun: Option<SunModelSpec>,
    /// Magnetic-field model configuration, or `None` for no field.
    pub magnetic_field: Option<MagneticFieldConfig>,
    /// Eclipse geometry, or `None` for always fully sunlit.
    pub eclipse: Option<EclipseSpec>,
}

impl AocsEnvironmentSpec {
    /// Structural validation of the environment specification: each
    /// configured part validates itself, and an eclipse model requires a
    /// sun model (the shadow geometry needs a sun position).
    pub fn validate(&self) -> LeibnizResult<()> {
        if let Some(sun) = &self.sun {
            sun.validate()?;
        }
        if let Some(field) = &self.magnetic_field {
            field.validate()?;
        }
        if let Some(eclipse) = &self.eclipse {
            eclipse.validate()?;
            if self.sun.is_none() {
                return Err(LeibnizError::validation(
                    "aocs environment: an eclipse model requires a sun model \
                     (shadow geometry needs a sun position)",
                ));
            }
        }
        Ok(())
    }
}

/// Analytic AOCS environment (M5): fixed inertial sun, the shared eclipse
/// shadow geometry (`crate::environment::eclipse`), and the M2 dipole
/// magnetic field (`crate::environment::magnetics`).
///
/// The fixed-sun approximation (constant inertial direction and distance)
/// is sanctioned for M5 closed-loop spans of minutes to hours, over which
/// the true sun direction moves by well under a degree. The occulting body
/// sits at the inertial origin, matching the attitude-only
/// `ReferenceOrbit` convention (central body at the origin).
pub struct AnalyticAocsEnvironment {
    /// Normalized inertial sun direction and sun distance (km), or `None`
    /// when no sun is modeled.
    sun: Option<([f64; 3], f64)>,
    /// Magnetic-field model, or `None` when no field is modeled.
    field: Option<Box<dyn MagneticFieldModel>>,
    /// Eclipse geometry `(model, occulting_body_radius_km, sun_radius_km)`,
    /// or `None` when no eclipse is modeled.
    eclipse: Option<(EclipseModel, f64, f64)>,
}

impl std::fmt::Debug for AnalyticAocsEnvironment {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AnalyticAocsEnvironment")
            .field("sun", &self.sun)
            .field("field", &self.field.as_ref().map(|model| model.model_id()))
            .field("eclipse", &self.eclipse)
            .finish()
    }
}

impl AnalyticAocsEnvironment {
    /// Build an analytic environment from a spec (re-validates the spec).
    pub fn new(spec: &AocsEnvironmentSpec) -> LeibnizResult<Self> {
        spec.validate()?;

        let sun = match &spec.sun {
            Some(sun_spec) => {
                let direction_i = normalize3(sun_spec.direction_i).ok_or_else(|| {
                    // Unreachable after validate() (which rejects norms at or
                    // below 1e-12, stricter than normalize3's 1e-15 floor);
                    // kept as a defensive guard.
                    LeibnizError::validation(format!(
                        "sun model: direction_i is not normalizable (got {:?})",
                        sun_spec.direction_i,
                    ))
                })?;
                Some((direction_i, sun_spec.distance_km))
            }
            None => None,
        };

        let field = match &spec.magnetic_field {
            Some(config) => Some(build_magnetic_field(config)?),
            None => None,
        };

        let eclipse = spec.eclipse.as_ref().map(|eclipse_spec| {
            (
                eclipse_spec.model,
                eclipse_spec.occulting_body_radius_km,
                eclipse_spec.sun_radius_km,
            )
        });

        Ok(Self {
            sun,
            field,
            eclipse,
        })
    }
}

impl AocsEnvironment for AnalyticAocsEnvironment {
    /// Time-independent fixed inertial sun direction (the fixed-sun
    /// approximation is sanctioned for M5 spans of minutes to hours).
    fn sun_direction_i(&self, _t_s: f64) -> Option<[f64; 3]> {
        self.sun.map(|(direction_i, _)| direction_i)
    }

    /// Shared eclipse shadow geometry with the sun at
    /// `direction * distance` and the occulting body at the inertial
    /// origin. Without both a sun and an eclipse model this reports fully
    /// sunlit (1.0). Invalid configured geometry propagates as an error.
    fn shadow_factor(&self, _t_s: f64, r_i_km: [f64; 3]) -> LeibnizResult<f64> {
        match (&self.sun, &self.eclipse) {
            (
                Some((direction_i, distance_km)),
                Some((model, occulting_body_radius_km, sun_radius_km)),
            ) => {
                let sun_pos_km = scale3(*direction_i, *distance_km);
                shadow_fraction(
                    *model,
                    r_i_km,
                    sun_pos_km,
                    [0.0; 3],
                    *sun_radius_km,
                    *occulting_body_radius_km,
                )
            }
            _ => Ok(1.0),
        }
    }

    fn b_field_i_t(&self, t_s: f64, r_i_km: [f64; 3]) -> LeibnizResult<Option<[f64; 3]>> {
        match &self.field {
            Some(model) => Ok(Some(model.b_field_i_t(t_s, r_i_km)?)),
            None => Ok(None),
        }
    }
}

/// Build the AOCS environment for a spec: the all-`None` default yields the
/// [`NullAocsEnvironment`]; any configured model builds the
/// [`AnalyticAocsEnvironment`].
pub fn build_aocs_environment(
    spec: &AocsEnvironmentSpec,
) -> LeibnizResult<Arc<dyn AocsEnvironment>> {
    spec.validate()?;
    if spec.sun.is_none() && spec.magnetic_field.is_none() && spec.eclipse.is_none() {
        return Ok(Arc::new(NullAocsEnvironment));
    }
    Ok(Arc::new(AnalyticAocsEnvironment::new(spec)?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::magnetics::DipoleFieldModel;

    const AU_KM: f64 = 1.495978707e8;
    const SUN_RADIUS_KM: f64 = 696_340.0;
    const EARTH_RADIUS_KM: f64 = 6378.0;

    #[test]
    fn null_environment_is_inert() {
        let env = NullAocsEnvironment;
        assert!(env.sun_direction_i(0.0).is_none());
        assert_eq!(
            env.shadow_factor(0.0, [7000.0, 0.0, 0.0])
                .expect("null shadow evaluation")
                .to_bits(),
            1.0f64.to_bits(),
            "null environment must report exactly fully sunlit",
        );
        assert!(
            env.b_field_i_t(0.0, [7000.0, 0.0, 0.0])
                .expect("null field evaluation")
                .is_none()
        );
    }

    #[test]
    fn default_spec_builds_null_like_environment() {
        let spec = AocsEnvironmentSpec::default();
        spec.validate().expect("default spec validates");
        let env = build_aocs_environment(&spec).expect("default spec builds");
        assert!(env.sun_direction_i(0.0).is_none());
        assert_eq!(
            env.shadow_factor(0.0, [7000.0, 0.0, 0.0])
                .expect("default shadow evaluation")
                .to_bits(),
            1.0f64.to_bits(),
            "default environment must report exactly fully sunlit",
        );
        assert!(
            env.b_field_i_t(0.0, [7000.0, 0.0, 0.0])
                .expect("default field evaluation")
                .is_none()
        );
    }

    #[test]
    fn sun_direction_is_normalized() {
        let spec = AocsEnvironmentSpec {
            sun: Some(SunModelSpec {
                direction_i: [3.0, 0.0, 4.0],
                distance_km: AU_KM,
            }),
            ..Default::default()
        };
        let env = build_aocs_environment(&spec).expect("sun-only spec builds");

        let direction = env.sun_direction_i(0.0).expect("sun direction present");
        let expected = [0.6, 0.0, 0.8];
        for i in 0..3 {
            assert!(
                (direction[i] - expected[i]).abs() <= 1.0e-15,
                "component {i}: got {:e}, expected {:e}",
                direction[i],
                expected[i],
            );
        }

        // Fixed-sun approximation: identical direction at t = 0 and 1e6 s.
        let later = env.sun_direction_i(1.0e6).expect("sun direction present");
        for i in 0..3 {
            assert_eq!(
                direction[i].to_bits(),
                later[i].to_bits(),
                "component {i}: sun direction must be time-independent",
            );
        }
    }

    #[test]
    fn shadow_factor_matches_shared_shadow_function() {
        let spec = AocsEnvironmentSpec {
            sun: Some(SunModelSpec {
                direction_i: [1.0, 0.0, 0.0],
                distance_km: AU_KM,
            }),
            eclipse: Some(EclipseSpec {
                model: EclipseModel::Cylindrical,
                occulting_body_radius_km: EARTH_RADIUS_KM,
                sun_radius_km: SUN_RADIUS_KM,
            }),
            ..Default::default()
        };
        let env = build_aocs_environment(&spec).expect("sun+eclipse spec builds");

        // Sun side of the central body: exactly fully sunlit.
        assert_eq!(
            env.shadow_factor(0.0, [7000.0, 0.0, 0.0])
                .expect("sun-side shadow evaluation")
                .to_bits(),
            1.0f64.to_bits(),
            "sun-side point must be exactly fully lit",
        );
        // Anti-sun axis, inside the shadow cylinder: exact umbra.
        assert_eq!(
            env.shadow_factor(0.0, [-7000.0, 0.0, 0.0])
                .expect("umbra shadow evaluation")
                .to_bits(),
            0.0f64.to_bits(),
            "anti-sun axis point must be exactly eclipsed",
        );

        // One shared shadow implementation: the facade value at a
        // penumbra-free point matches a direct call to shadow_fraction with
        // the same arguments bit-for-bit.
        let r_i_km = [-7000.0, 6379.0, 0.0];
        let direct = shadow_fraction(
            EclipseModel::Cylindrical,
            r_i_km,
            [AU_KM, 0.0, 0.0],
            [0.0; 3],
            SUN_RADIUS_KM,
            EARTH_RADIUS_KM,
        )
        .expect("direct shadow evaluation");
        assert_eq!(
            env.shadow_factor(0.0, r_i_km)
                .expect("facade shadow evaluation")
                .to_bits(),
            direct.to_bits(),
            "facade shadow factor must be bit-identical to shadow_fraction",
        );
    }

    #[test]
    fn b_field_delegates_to_dipole_bit_for_bit() {
        let spec = AocsEnvironmentSpec {
            magnetic_field: Some(MagneticFieldConfig::Dipole {
                epoch_decimal_year: 2025.0,
                gmst0_rad: 0.0,
            }),
            ..Default::default()
        };
        let env = build_aocs_environment(&spec).expect("field-only spec builds");

        let t_s = 500.0;
        let r_i_km = [7000.0, -1500.0, 2500.0];
        let facade = env
            .b_field_i_t(t_s, r_i_km)
            .expect("field evaluation succeeds")
            .expect("field configured");
        let oracle = DipoleFieldModel::new(2025.0, 0.0)
            .expect("dipole oracle builds")
            .b_field_i_t(t_s, r_i_km)
            .expect("oracle field evaluates");
        for i in 0..3 {
            assert_eq!(
                facade[i].to_bits(),
                oracle[i].to_bits(),
                "component {i}: facade field must delegate bit-for-bit",
            );
        }
    }

    #[test]
    fn validation_rejections() {
        let valid_sun = SunModelSpec {
            direction_i: [1.0, 0.0, 0.0],
            distance_km: AU_KM,
        };
        let valid_eclipse = EclipseSpec {
            model: EclipseModel::Cylindrical,
            occulting_body_radius_km: EARTH_RADIUS_KM,
            sun_radius_km: SUN_RADIUS_KM,
        };

        // Zero-norm sun direction.
        let spec = AocsEnvironmentSpec {
            sun: Some(SunModelSpec {
                direction_i: [0.0, 0.0, 0.0],
                distance_km: AU_KM,
            }),
            ..Default::default()
        };
        assert!(matches!(spec.validate(), Err(LeibnizError::Validation(_))));

        // Sun distance below the 1000 km floor.
        let spec = AocsEnvironmentSpec {
            sun: Some(SunModelSpec {
                direction_i: [1.0, 0.0, 0.0],
                distance_km: 500.0,
            }),
            ..Default::default()
        };
        assert!(matches!(spec.validate(), Err(LeibnizError::Validation(_))));

        // Eclipse without a sun model.
        let spec = AocsEnvironmentSpec {
            eclipse: Some(valid_eclipse.clone()),
            ..Default::default()
        };
        assert!(matches!(spec.validate(), Err(LeibnizError::Validation(_))));

        // Non-positive occulting-body radius.
        let spec = AocsEnvironmentSpec {
            sun: Some(valid_sun.clone()),
            eclipse: Some(EclipseSpec {
                occulting_body_radius_km: 0.0,
                ..valid_eclipse
            }),
            ..Default::default()
        };
        assert!(matches!(spec.validate(), Err(LeibnizError::Validation(_))));

        // Non-positive sun radius.
        let spec = AocsEnvironmentSpec {
            sun: Some(valid_sun),
            eclipse: Some(EclipseSpec {
                sun_radius_km: -1.0,
                ..valid_eclipse
            }),
            ..Default::default()
        };
        assert!(matches!(spec.validate(), Err(LeibnizError::Validation(_))));
    }
}
