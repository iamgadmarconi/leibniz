use std::collections::HashMap;

use super::{Frame, FrameParamValue, request::FrameRequest};
use crate::runtime::{context::Context, errors::LeibnizResult, observability::run_observed};

pub struct FrameService;

impl FrameService {
    pub fn reframe_accel_diagnostics(
        ctx: &Context<'_>,
        frame_type: &str,
        reference_body: &str,
        frame_params: &HashMap<String, FrameParamValue>,
        sample_times: &[f64],
        diagnostics_list: &[Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics>],
        reference_states: Option<&[Vec<f64>]>,
        reference_times: Option<&[f64]>,
    ) -> LeibnizResult<Vec<Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics>>>
    {
        run_observed("frames.reframe_accel_diagnostics", || {
            super::validate_len_limit(
                "sample_times",
                sample_times.len(),
                super::MAX_FRAME_TIME_SAMPLES,
            )?;
            super::validate_frame_epochs("sample_times", sample_times, sample_times.len())?;
            super::request::validate_optional_state_series(
                "reference",
                reference_states,
                reference_times,
            )?;
            let frame = Frame::parse(frame_type, reference_body, frame_params)?;
            let request = FrameRequest::from_frame(
                &frame,
                sample_times,
                None,
                None,
                reference_states.map(ToOwned::to_owned),
                reference_times.map(|times| times.to_vec()),
                ctx,
            )?;
            let frame_ctx = request.context();
            let ephemeris_times = frame_ctx.trajectory.sample_times.ok_or_else(|| {
                crate::runtime::errors::LeibnizError::runtime(
                    "validated frame request lost its explicit sample_times",
                )
            })?;
            let batch_request = super::accel_reframe::BatchAccelReframeRequest {
                frame: &frame,
                body_ephemeris: frame_ctx.body_ephemeris,
                ephemeris_times,
                diagnostics_list,
                reference_states: frame_ctx.reference.reference_states,
                reference_times: frame_ctx.reference.reference_times,
            };

            super::accel_reframe::batch_reframe_accel_diagnostics(ctx, &batch_request)
        })
    }

    pub fn reframe_constant_accel_diagnostics(
        ctx: &Context<'_>,
        diagnostics: &crate::dynamics::dynamics::perturbations::AccelDiagnostics,
        from_frame: &str,
        to_frame: &str,
        epoch_et: f64,
    ) -> LeibnizResult<crate::dynamics::dynamics::perturbations::AccelDiagnostics> {
        run_observed("frames.reframe_constant_accel_diagnostics", || {
            let from_axes = super::FrameAxes::from_spice_name(from_frame)?;
            let to_axes = super::FrameAxes::from_spice_name(to_frame)?;
            super::accel_reframe::reframe_accel_constant(
                ctx,
                diagnostics,
                &from_axes,
                &to_axes,
                epoch_et,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::FrameService;
    use crate::{
        dynamics::dynamics::perturbations::AccelDiagnostics,
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::{context::Context, errors::LeibnizResult},
    };

    struct MockSpice;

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
            Ok(format!("{}_fixed", body_name))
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
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn domain_context() -> Context<'static> {
        let spice: &'static MockSpice = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    #[test]
    fn reframe_accel_diagnostics_builds_frame_context_inside_service() {
        let domain_ctx = domain_context();
        let diagnostics = AccelDiagnostics::try_new(
            vec![0.0],
            vec!["total".to_string()],
            vec![1.0, 2.0, 3.0],
            Vec::new(),
        )
        .expect("diagnostics fixture should validate");

        let results = FrameService::reframe_accel_diagnostics(
            &domain_ctx,
            "sun_inertial",
            "sun",
            &HashMap::new(),
            &[0.0],
            &[Some(diagnostics.clone())],
            None,
            None,
        )
        .expect("service boundary should reframe diagnostics");

        let reframed = results[0].as_ref().expect("diagnostics should be present");
        assert_eq!(reframed.sample_times(), diagnostics.sample_times());
        assert_eq!(reframed.term_ids(), diagnostics.term_ids());
        assert_eq!(reframed.values_flat(), diagnostics.values_flat());
    }

    #[test]
    fn reframe_constant_accel_diagnostics_parses_spice_axes_inside_service() {
        let domain_ctx = domain_context();
        let diagnostics = AccelDiagnostics::try_new(
            vec![0.0],
            vec!["total".to_string()],
            vec![1.0, 0.0, 0.0],
            Vec::new(),
        )
        .expect("diagnostics fixture should validate");

        let reframed = FrameService::reframe_constant_accel_diagnostics(
            &domain_ctx,
            &diagnostics,
            "J2000",
            "ECLIPJ2000",
            0.0,
        )
        .expect("constant service boundary should reframe diagnostics");

        assert_eq!(reframed.sample_times(), diagnostics.sample_times());
        assert_eq!(reframed.term_ids(), diagnostics.term_ids());
        assert_eq!(reframed.values_flat(), diagnostics.values_flat());
    }
}
