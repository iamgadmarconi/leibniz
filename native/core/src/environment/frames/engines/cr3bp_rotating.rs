use super::{FrameEngine, default_basis};
use crate::{
    dynamics::cr3bp::systems::canonical_mass_ratio,
    environment::frames::{
        FrameContext,
        frame::{Frame, FrameAxes, FrameOrigin},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        units::{Cr3bpMassRatio, GravitationalParameterKm3S2},
    },
};

pub(super) struct Cr3bpRotatingEngine;

impl FrameEngine for Cr3bpRotatingEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        matches!(
            (&frame.origin, &frame.axes),
            (
                FrameOrigin::SystemBarycenter { .. },
                FrameAxes::Synodic { .. }
            )
        )
    }

    fn basis(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<Vec<super::Basis3>> {
        prepare_ephemeris_cr3bp_mass_ratio(ctx, frame)?;
        default_basis(ctx, frame, frame_ctx)
    }
}

/// Resolve and validate the physical mass pair for a real-ephemeris CR3BP frame.
///
/// This preparation is intentionally separate from ephemeris sampling so an
/// invalid registry cannot trigger SPICE work or produce a numeric fallback.
pub(crate) fn prepare_ephemeris_cr3bp_mass_ratio(
    ctx: &Context<'_>,
    frame: &Frame,
) -> LeibnizResult<Option<Cr3bpMassRatio>> {
    let (
        FrameOrigin::SystemBarycenter { primary, secondary },
        FrameAxes::Synodic {
            primary: axes_primary,
            secondary: axes_secondary,
        },
    ) = (&frame.origin, &frame.axes)
    else {
        return Ok(None);
    };

    if primary != axes_primary || secondary != axes_secondary {
        return Err(LeibnizError::validation(
            "CR3BP frame origin and synodic axes must name the same primary and secondary bodies",
        ));
    }

    let primary_body = ctx.bodies().get_by_key(primary).ok_or_else(|| {
        LeibnizError::validation(format!("CR3BP primary body '{primary}' is not registered"))
    })?;
    let secondary_body = ctx.bodies().get_by_key(secondary).ok_or_else(|| {
        LeibnizError::validation(format!(
            "CR3BP secondary body '{secondary}' is not registered"
        ))
    })?;

    let primary_gm = GravitationalParameterKm3S2::new(primary_body.mu_km3_s2).map_err(|error| {
        LeibnizError::validation(format!(
            "invalid registered CR3BP primary GM for '{primary}': {error}"
        ))
    })?;
    let secondary_gm =
        GravitationalParameterKm3S2::new(secondary_body.mu_km3_s2).map_err(|error| {
            LeibnizError::validation(format!(
                "invalid registered CR3BP secondary GM for '{secondary}': {error}"
            ))
        })?;

    canonical_mass_ratio(primary, secondary, primary_gm, secondary_gm)
        .map(Some)
        .map_err(|error| {
            LeibnizError::validation(format!(
                "invalid registered CR3BP mass pair '{primary}-{secondary}': {error}"
            ))
        })
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicUsize, Ordering};

    use super::*;
    use crate::{
        environment::{
            bodies::{BodyRegistry, CustomBody, EphemerisSource, RegistrationPolicy},
            frames::{FrameTransformService, frame::InertialAxes},
            spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
        },
        runtime::errors::LeibnizError,
    };

    struct MassRatioSpice {
        calls: AtomicUsize,
    }

    impl MassRatioSpice {
        fn new() -> Self {
            Self {
                calls: AtomicUsize::new(0),
            }
        }

        fn reset(&self) {
            self.calls.store(0, Ordering::SeqCst);
        }

        fn absolute_state(target: &str) -> LeibnizResult<[f64; 6]> {
            match target {
                "ALPHA" => Ok([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                "BETA" => Ok([10.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
                "SUN" | "SSB" => Ok([0.0; 6]),
                other => Err(LeibnizError::runtime(format!(
                    "unexpected mock ephemeris target '{other}'"
                ))),
            }
        }
    }

    impl SpiceBackend for MassRatioSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            SpiceCapabilities::only(SpiceCapability::EphemerisStates)
                .with(SpiceCapability::FrameTransforms)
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
            Ok(std::array::from_fn(|row| {
                std::array::from_fn(|column| if row == column { 1.0 } else { 0.0 })
            }))
        }

        fn spkezr(
            &self,
            target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            self.calls.fetch_add(1, Ordering::SeqCst);
            let target = Self::absolute_state(target)?;
            let observer = Self::absolute_state(observer)?;
            Ok(std::array::from_fn(|index| target[index] - observer[index]))
        }
    }

    fn register_body(
        registry: &mut BodyRegistry,
        name: &'static str,
        naif_id: i32,
        gm: f64,
    ) -> LeibnizResult<()> {
        let body = CustomBody::new(name, Some(naif_id), gm, 1.0, EphemerisSource::Spice)?;
        registry.register_custom_body(body, RegistrationPolicy::RejectExisting)?;
        Ok(())
    }

    fn frame(primary: &'static str, secondary: &'static str) -> Frame {
        Frame::cr3bp_synodic(primary, secondary)
    }

    fn transform_error(
        spice: &MassRatioSpice,
        registry: &BodyRegistry,
        target: &Frame,
    ) -> LeibnizError {
        spice.reset();
        let ctx = Context::new(spice, registry);
        FrameTransformService::new(&ctx)
            .compute(
                &Frame::new(FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000)),
                target,
                0.0,
                None,
            )
            .expect_err("invalid registered GM data must fail before transformation")
    }

    #[test]
    fn ephemeris_cr3bp_requires_registered_body_gms_and_never_assumes_equal_masses() {
        let spice = MassRatioSpice::new();
        let mut valid = BodyRegistry::new();
        register_body(&mut valid, "alpha", 1_000_001, 9.0).unwrap();
        register_body(&mut valid, "beta", 1_000_002, 1.0).unwrap();

        let valid_frame = frame("alpha", "beta");
        let valid_ctx = Context::new(&spice, &valid);
        let ratio = prepare_ephemeris_cr3bp_mass_ratio(&valid_ctx, &valid_frame)
            .unwrap()
            .expect("a CR3BP frame must prepare a mass ratio");
        assert_eq!(ratio.raw().to_bits(), 0.1f64.to_bits());

        let transform = FrameTransformService::new(&valid_ctx)
            .compute(&Frame::sun_j2000(), &valid_frame, 0.0, None)
            .expect("the valid ephemeris-backed CR3BP transform must execute");
        let translated_x = transform
            .translation
            .expect("distinct origins must produce a translation")[0];
        assert!((translated_x - 1.0).abs() <= f64::EPSILON);
        assert!((translated_x - 5.0).abs() > 1.0);

        let mut missing = BodyRegistry::new();
        register_body(&mut missing, "alpha", 1_000_001, 9.0).unwrap();
        let error = transform_error(&spice, &missing, &valid_frame);
        assert!(matches!(error, LeibnizError::Validation(_)));
        assert_eq!(spice.calls.load(Ordering::SeqCst), 0);

        let mut zero = BodyRegistry::new();
        register_body(&mut zero, "alpha", 1_000_001, 9.0).unwrap();
        register_body(&mut zero, "beta", 1_000_002, 0.0).unwrap();
        let error = transform_error(&spice, &zero, &valid_frame);
        assert!(matches!(error, LeibnizError::Validation(_)));
        assert_eq!(spice.calls.load(Ordering::SeqCst), 0);

        let mut nonfinite = BodyRegistry::new();
        register_body(&mut nonfinite, "alpha", 1_000_001, 9.0).unwrap();
        spice.reset();
        let error = register_body(&mut nonfinite, "beta", 1_000_002, f64::NAN)
            .expect_err("non-finite GM must be rejected at the registry boundary");
        assert!(matches!(error, LeibnizError::Validation(_)));
        assert_eq!(spice.calls.load(Ordering::SeqCst), 0);

        let error = transform_error(&spice, &valid, &frame("beta", "alpha"));
        assert!(matches!(error, LeibnizError::Validation(_)));
        assert_eq!(spice.calls.load(Ordering::SeqCst), 0);

        let mut overflowing = BodyRegistry::new();
        register_body(&mut overflowing, "alpha", 1_000_001, f64::MAX).unwrap();
        register_body(&mut overflowing, "beta", 1_000_002, f64::MAX / 2.0).unwrap();
        let error = transform_error(&spice, &overflowing, &valid_frame);
        assert!(matches!(error, LeibnizError::Validation(_)));
        assert_eq!(spice.calls.load(Ordering::SeqCst), 0);
    }
}
