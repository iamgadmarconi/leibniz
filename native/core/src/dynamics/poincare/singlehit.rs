use crate::{
    dynamics::{
        events::{SectionHit, SurfaceEvent},
        integrators::{EventFn, RhsCallback, dop853::integrate_dop853},
    },
    runtime::errors::LeibnizResult,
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
            t0_offset: 0.15,
        }
    }
}

fn direction_code(event: &SurfaceEvent) -> i32 {
    match event.direction() {
        Some(v) => i32::from(v),
        None => 0,
    }
}

fn project_point(state: &[f64], projection: [usize; 2]) -> [f64; 2] {
    [state[projection[0]], state[projection[1]]]
}

pub fn find_crossing_in_window(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    surface: SurfaceEvent,
    t0: f64,
    tf: f64,
    spec: SingleHitSearchSpec,
) -> LeibnizResult<Option<SectionHit>> {
    let t_start = if t0 <= 0.0 { 1.0e-12 } else { t0 };
    let span = (tf - t_start).max(0.0);
    if span <= 0.0 {
        return Ok(None);
    }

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
        align.states_flat[n - y0.len()..n].to_vec()
    } else {
        y0.to_vec()
    };

    let direction = direction_code(&surface);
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

    Ok(
        match (result.event_hit, result.event_time, result.event_state) {
            (true, Some(time), Some(state)) => Some(SectionHit {
                time: t_start + time,
                point2d: project_point(&state, spec.projection),
                trajectory_index: 0,
                state,
            }),
            _ => None,
        },
    )
}

pub fn find_crossing_with_guess(
    rhs: &mut RhsCallback<'_>,
    y0: &[f64],
    surface: SurfaceEvent,
    t_guess: Option<f64>,
    t_window: Option<f64>,
    spec: SingleHitSearchSpec,
) -> LeibnizResult<Option<SectionHit>> {
    if let Some(guess) = t_guess {
        if let Some(window) = t_window.filter(|window| *window > 0.0) {
            let t0 = (guess - 0.5 * window).max(0.0);
            let tf = t0 + window;
            if let Some(hit) = find_crossing_in_window(rhs, y0, surface.clone(), t0, tf, spec)? {
                return Ok(Some(hit));
            }
        }

        let mut span = t_window.unwrap_or(0.1).max(0.1);
        while span < std::f64::consts::PI {
            span *= 2.0;
            let t0 = (guess - 0.5 * span).max(0.0);
            let tf = t0 + span;
            if let Some(hit) = find_crossing_in_window(rhs, y0, surface.clone(), t0, tf, spec)? {
                return Ok(Some(hit));
            }
        }
    }

    let t_start = t_guess
        .unwrap_or(std::f64::consts::PI / 2.0 - spec.t0_offset)
        .max(0.0);
    find_crossing_in_window(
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
    use super::*;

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
            SurfaceEvent::Plane {
                component: 0,
                value: 0.0,
                direction: Some(1),
            },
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
}
