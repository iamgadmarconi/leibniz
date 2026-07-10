use crate::{
    dynamics::{
        events::{SectionHit, StateProjection2, SurfaceEvent},
        integrators::{EventFn, RhsCallback, dop853::integrate_dop853},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone, Copy)]
pub struct SingleHitSearchSpec {
    pub projection: [usize; 2],
    pub rtol: f64,
    pub atol: f64,
    pub max_step: f64,
    pub min_step: f64,
    pub max_steps: usize,
    pub xtol: f64,
    pub gtol: f64,
    /// Absolute nondimensional time skipped before the fallback search begins.
    pub t0_offset: f64,
}

impl Default for SingleHitSearchSpec {
    fn default() -> Self {
        Self {
            projection: [0, 1],
            rtol: 1.0e-12,
            atol: 1.0e-12,
            max_step: f64::INFINITY,
            min_step: 1.0e-12,
            max_steps: 1_000_000,
            xtol: 1.0e-12,
            gtol: 1.0e-12,
            // Preserve the established half-period branch while storing the
            // actual absolute skip instead of an offset relative to PI/2.
            t0_offset: std::f64::consts::FRAC_PI_2 - 0.15,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct ValidatedSingleHitSearchSpec {
    pub(crate) projection: StateProjection2,
    pub(crate) rtol: f64,
    pub(crate) atol: f64,
    pub(crate) max_step: f64,
    pub(crate) min_step: f64,
    pub(crate) max_steps: usize,
    pub(crate) xtol: f64,
    pub(crate) gtol: f64,
    pub(crate) t0_offset: f64,
}

impl SingleHitSearchSpec {
    pub(crate) fn validate_for_dim(
        self,
        state_dim: usize,
    ) -> LeibnizResult<ValidatedSingleHitSearchSpec> {
        let projection = StateProjection2::new(state_dim, self.projection)?;
        for (name, value) in [
            ("rtol", self.rtol),
            ("atol", self.atol),
            ("min_step", self.min_step),
            ("xtol", self.xtol),
            ("gtol", self.gtol),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "single-hit {name} must be finite and positive, got {value}"
                )));
            }
        }
        if (self.max_step != f64::INFINITY && !self.max_step.is_finite()) || self.max_step <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "single-hit max_step must be positive finite or +infinity, got {}",
                self.max_step
            )));
        }
        if self.min_step > self.max_step {
            return Err(LeibnizError::validation(format!(
                "single-hit min_step {} exceeds max_step {}",
                self.min_step, self.max_step
            )));
        }
        if self.max_steps == 0 {
            return Err(LeibnizError::validation(
                "single-hit max_steps must be positive",
            ));
        }
        if !self.t0_offset.is_finite() || self.t0_offset < 0.0 {
            return Err(LeibnizError::validation(format!(
                "single-hit t0_offset must be finite and non-negative, got {}",
                self.t0_offset
            )));
        }
        Ok(ValidatedSingleHitSearchSpec {
            projection,
            rtol: self.rtol,
            atol: self.atol,
            max_step: self.max_step,
            min_step: self.min_step,
            max_steps: self.max_steps,
            xtol: self.xtol,
            gtol: self.gtol,
            t0_offset: self.t0_offset,
        })
    }
}

fn validate_search_inputs(y0: &[f64], surface: &SurfaceEvent) -> LeibnizResult<()> {
    if y0.is_empty() {
        return Err(LeibnizError::validation(
            "single-hit initial state must not be empty",
        ));
    }
    if let Some((index, value)) = y0
        .iter()
        .copied()
        .enumerate()
        .find(|(_, value)| !value.is_finite())
    {
        return Err(LeibnizError::validation(format!(
            "single-hit initial state component {index} must be finite, got {value}"
        )));
    }
    if surface.expected_dim() != y0.len() {
        return Err(LeibnizError::dimension_mismatch(
            "single-hit surface state dimension",
            surface.expected_dim(),
            y0.len(),
        ));
    }
    Ok(())
}

pub fn find_crossing_in_window(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    surface: SurfaceEvent,
    t0: f64,
    tf: f64,
    spec: SingleHitSearchSpec,
) -> LeibnizResult<Option<SectionHit>> {
    validate_search_inputs(y0, &surface)?;
    let spec = spec.validate_for_dim(y0.len())?;
    find_crossing_in_window_validated(rhs, y0, surface, t0, tf, spec)
}

fn find_crossing_in_window_validated(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    surface: SurfaceEvent,
    t0: f64,
    tf: f64,
    spec: ValidatedSingleHitSearchSpec,
) -> LeibnizResult<Option<SectionHit>> {
    if !t0.is_finite() || !tf.is_finite() || t0 < 0.0 || tf <= t0 {
        return Err(LeibnizError::validation(format!(
            "single-hit search window must be finite, non-negative, and increasing, got [{t0}, {tf}]"
        )));
    }
    let t_start = if t0 == 0.0 {
        1.0e-12_f64.min(0.5 * tf)
    } else {
        t0
    };
    let span = tf - t_start;

    let y_start = if t_start > 0.0 {
        let align = integrate_dop853(
            rhs,
            y0,
            &[0.0, t_start],
            spec.rtol,
            spec.atol,
            spec.max_step,
            spec.min_step,
            spec.max_steps,
            false,
            None,
            0,
            true,
            spec.xtol,
            spec.gtol,
        )?;
        let n = align.states_flat.len();
        let expected = y0.len().checked_mul(2).ok_or_else(|| {
            LeibnizError::integration("single-hit alignment state cardinality overflow")
        })?;
        if n != expected {
            return Err(LeibnizError::integration(format!(
                "single-hit alignment returned {n} state values, expected exactly {expected} for two rows of dimension {}",
                y0.len(),
            )));
        }
        let start = n.checked_sub(y0.len()).ok_or_else(|| {
            LeibnizError::integration(format!(
                "single-hit alignment returned {n} state values for dimension {}",
                y0.len()
            ))
        })?;
        align
            .states_flat
            .get(start..n)
            .ok_or_else(|| {
                LeibnizError::integration(
                    "single-hit alignment omitted its final exact-dimension state",
                )
            })?
            .to_vec()
    } else {
        y0.to_vec()
    };

    let direction = surface.direction().as_i32();
    let mut event = EventFn::Surface(surface);
    let result = integrate_dop853(
        rhs,
        &y_start,
        &[0.0, span],
        spec.rtol,
        spec.atol,
        spec.max_step,
        spec.min_step,
        spec.max_steps,
        false,
        Some(&mut event),
        direction,
        true,
        spec.xtol,
        spec.gtol,
    )?;

    let Some(event) = result.event() else {
        return Ok(None);
    };
    Ok(Some(SectionHit {
        time: t_start + event.epoch(),
        point2d: spec.projection.project(event.state())?,
        trajectory_index: 0,
        state: event.state().to_vec(),
    }))
}

pub fn find_crossing_with_guess(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    surface: SurfaceEvent,
    t_guess: Option<f64>,
    t_window: Option<f64>,
    spec: SingleHitSearchSpec,
) -> LeibnizResult<Option<SectionHit>> {
    validate_search_inputs(y0, &surface)?;
    let spec = spec.validate_for_dim(y0.len())?;
    if let Some(guess) = t_guess
        && (!guess.is_finite() || guess < 0.0)
    {
        return Err(LeibnizError::validation(format!(
            "single-hit time guess must be finite and non-negative, got {guess}"
        )));
    }
    if let Some(window) = t_window
        && (!window.is_finite() || window <= 0.0)
    {
        return Err(LeibnizError::validation(format!(
            "single-hit time window must be finite and positive, got {window}"
        )));
    }

    if let Some(guess) = t_guess {
        if let Some(window) = t_window {
            let t0 = (guess - 0.5 * window).max(0.0);
            let tf = t0 + window;
            if let Some(hit) =
                find_crossing_in_window_validated(rhs, y0, surface.clone(), t0, tf, spec)?
            {
                return Ok(Some(hit));
            }
        }

        let mut span = t_window.unwrap_or(0.1).max(0.1);
        while span < std::f64::consts::PI {
            span *= 2.0;
            let t0 = (guess - 0.5 * span).max(0.0);
            let tf = t0 + span;
            if let Some(hit) =
                find_crossing_in_window_validated(rhs, y0, surface.clone(), t0, tf, spec)?
            {
                return Ok(Some(hit));
            }
        }
    }

    let t_start = t_guess.unwrap_or(spec.t0_offset);
    find_crossing_in_window_validated(
        rhs,
        y0,
        surface,
        t_start,
        t_start + std::f64::consts::PI,
        spec,
    )
}

#[cfg(test)]
mod tests {
    use std::{cell::Cell, panic::AssertUnwindSafe};

    use super::*;
    use crate::dynamics::events::CrossingDirection;

    #[test]
    fn finds_simple_plane_crossing() {
        let mut rhs = |_: f64, y: &[f64], out: &mut [f64]| {
            out.fill(0.0);
            out[0] = 1.0;
            out[1] = y[0];
            Ok(())
        };
        let y0 = [-1.0, 0.0];
        let hit = find_crossing_in_window(
            &mut rhs,
            &y0,
            SurfaceEvent::plane(2, 0, 0.0)
                .unwrap()
                .with_direction(crate::dynamics::events::CrossingDirection::Ascending),
            0.0,
            2.0,
            SingleHitSearchSpec::default(),
        )
        .unwrap()
        .unwrap();

        assert!(
            (hit.time - 1.0).abs() < 1.0e-9,
            "expected t=1, got {}",
            hit.time
        );
        assert!(hit.state[0].abs() < 1.0e-9);
    }

    #[test]
    fn malformed_surface_or_projection_is_rejected_before_event_evaluation_and_cannot_panic() {
        let constructor_checks = std::panic::catch_unwind(|| {
            assert!(SurfaceEvent::plane(0, 0, 0.0).is_err());
            assert!(SurfaceEvent::plane(2, 2, 0.0).is_err());
            assert!(SurfaceEvent::plane(2, 0, f64::NAN).is_err());
            assert!(SurfaceEvent::affine_plane(2, vec![1.0], 0.0).is_err());
            assert!(SurfaceEvent::affine_plane(2, vec![0.0, 0.0], 0.0).is_err());
            assert!(SurfaceEvent::affine_plane(2, vec![1.0, 0.0], f64::NAN).is_err());
            assert!(SurfaceEvent::sphere(2, 1.0).is_err());
            assert!(SurfaceEvent::sphere(3, 0.0).is_err());
            assert!(SurfaceEvent::sphere(3, f64::NAN).is_err());
            assert!(CrossingDirection::try_from(2_i32).is_err());
            assert!(StateProjection2::new(2, [0, 2]).is_err());

            let surface = SurfaceEvent::plane(2, 0, 0.0).unwrap();
            assert!(surface.eval(f64::NAN, &[-1.0, 0.0]).is_err());
            assert!(surface.eval(0.0, &[-1.0]).is_err());
            assert!(surface.eval(0.0, &[-1.0, f64::INFINITY]).is_err());
        });
        assert!(constructor_checks.is_ok());

        let rhs_calls = Cell::new(0_u32);
        let mut rhs = |_: f64, _: &[f64], out: &mut [f64]| {
            rhs_calls.set(rhs_calls.get() + 1);
            out.fill(0.0);
            Ok(())
        };
        let mut invalid_projection = SingleHitSearchSpec::default();
        invalid_projection.projection = [0, 2];
        let projection_result = std::panic::catch_unwind(AssertUnwindSafe(|| {
            find_crossing_in_window(
                &mut rhs,
                &[-1.0, 0.0],
                SurfaceEvent::plane(2, 0, 0.0).unwrap(),
                0.0,
                2.0,
                invalid_projection,
            )
        }));
        assert!(projection_result.is_ok());
        assert!(projection_result.unwrap().is_err());
        assert_eq!(rhs_calls.get(), 0);

        for invalid_offset in [f64::NAN, -1.0] {
            let mut invalid_search = SingleHitSearchSpec::default();
            invalid_search.t0_offset = invalid_offset;
            let result = std::panic::catch_unwind(AssertUnwindSafe(|| {
                find_crossing_with_guess(
                    &mut rhs,
                    &[-1.0, 0.0],
                    SurfaceEvent::plane(2, 0, 0.0).unwrap(),
                    None,
                    None,
                    invalid_search,
                )
            }));
            assert!(result.is_ok());
            assert!(result.unwrap().is_err());
            assert_eq!(rhs_calls.get(), 0);
        }
    }
}
