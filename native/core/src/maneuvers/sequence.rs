/// Segment-based trajectory propagation with impulsive burns.
///
/// Propagates a trajectory by splitting it into segments at each burn epoch,
/// calling the integrator for each segment, and applying the delta-V
/// discontinuity between segments.
use crate::dynamics::DynamicsModel;
use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::{self, EventFn, IntegratorConfig};
use crate::propagation::EventOptions;

use super::types::{ImpulsiveBurnSpec, ManeuverLeg, ManeuverTrajectory};

/// Propagate a trajectory with impulsive burns applied at specified epochs.
///
/// The state vector layout is assumed to be `[x, y, z, vx, vy, vz, ...]`
/// with velocity in indices 3..6 for a model of dimension >= 6.
///
/// `model`: dynamics model (must have dim >= 6)
/// `y0`: initial state vector
/// `burns`: impulsive burns to apply (filtered and sorted internally)
/// `t_span`: `[t_start, t_end]` integration interval
/// `integrator`: integrator configuration
/// `steps_per_segment`: number of output points per segment (minimum 2)
/// `event`: optional event function for zero-crossing detection
/// `event_options`: direction, terminal flag, and tolerances for events
pub fn propagate_with_maneuvers(
    model: &dyn DynamicsModel,
    y0: &[f64],
    burns: &[ImpulsiveBurnSpec],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    mut event: Option<EventFn<'_>>,
    event_options: EventOptions,
) -> LeibnizResult<ManeuverTrajectory> {
    let dim = model.dim();
    if y0.len() != dim {
        return Err(LeibnizError::validation(format!(
            "initial state length ({}) does not match model dimension ({dim})",
            y0.len()
        )));
    }
    if dim < 6 {
        return Err(LeibnizError::validation(
            "model dimension must be >= 6 for maneuver propagation",
        ));
    }

    let t_start = t_span[0];
    let t_end = t_span[1];
    if t_end <= t_start {
        return Err(LeibnizError::validation(
            "t_span[1] must be greater than t_span[0]",
        ));
    }

    // Sort burns by epoch and filter to [t_start, t_end]
    let mut sorted_burns: Vec<ImpulsiveBurnSpec> = burns
        .iter()
        .filter(|b| b.epoch >= t_start - 1.0e-12 && b.epoch <= t_end + 1.0e-12)
        .cloned()
        .collect();
    sorted_burns.sort_by(|a, b| {
        a.epoch
            .partial_cmp(&b.epoch)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let mut current_state = y0.to_vec();
    let mut legs = Vec::new();
    let mut hit_event = false;
    let mut hit_event_time: Option<f64> = None;
    let mut hit_event_state: Option<Vec<f64>> = None;

    // Apply burns at t_start immediately (before any propagation)
    for burn in &sorted_burns {
        if (burn.epoch - t_start).abs() < 1.0e-12 {
            apply_dv(&mut current_state, &burn.delta_v);
        }
    }

    // Collect interior burn epochs (strictly between t_start and t_end)
    let mut interior_epochs: Vec<f64> = Vec::new();
    for burn in &sorted_burns {
        if burn.epoch > t_start + 1.0e-12 && burn.epoch < t_end - 1.0e-12 {
            if interior_epochs.is_empty() || burn.epoch > *interior_epochs.last().unwrap() + 1.0e-12
            {
                interior_epochs.push(burn.epoch);
            }
        }
    }

    // Build segment boundaries
    let mut seg_bounds = vec![t_start];
    seg_bounds.extend_from_slice(&interior_epochs);
    seg_bounds.push(t_end);

    let steps = steps_per_segment.max(2);

    for seg_idx in 0..seg_bounds.len() - 1 {
        let seg_start = seg_bounds[seg_idx];
        let seg_end = seg_bounds[seg_idx + 1];

        if seg_end - seg_start < 1.0e-14 {
            continue;
        }

        let t_eval = linspace(seg_start, seg_end, steps);

        let mut rhs_cb = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
        let result = integrators::dispatch(
            integrator,
            &mut rhs_cb,
            &current_state,
            &t_eval,
            false,
            event.as_mut(),
            event_options.direction,
            event_options.terminal,
            event_options.xtol,
            event_options.gtol,
        )?;

        if result.event_hit {
            if let Some(ref es) = result.event_state {
                current_state = es.clone();
            } else {
                let n_states = result.times.len();
                current_state = result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec();
            }
            hit_event = true;
            hit_event_time = result.event_time;
            hit_event_state = result.event_state.clone();

            legs.push(ManeuverLeg {
                times: result.times,
                states_flat: result.states_flat,
            });

            if event_options.terminal {
                break;
            }
        } else {
            let n_states = result.times.len();
            current_state = result.states_flat[(n_states - 1) * dim..n_states * dim].to_vec();

            legs.push(ManeuverLeg {
                times: result.times,
                states_flat: result.states_flat,
            });
        }

        // Apply burns at this segment boundary (skip if we just broke on a terminal event)
        for burn in &sorted_burns {
            if (burn.epoch - seg_end).abs() < 1.0e-12 && (burn.epoch - t_start).abs() > 1.0e-12 {
                apply_dv(&mut current_state, &burn.delta_v);
            }
        }
    }

    let total_delta_v = sorted_burns.iter().map(|b| b.magnitude()).sum();

    Ok(ManeuverTrajectory {
        legs,
        burns: sorted_burns,
        total_delta_v,
        final_state: current_state,
        event_hit: hit_event,
        event_time: hit_event_time,
        event_state: hit_event_state,
    })
}

fn apply_dv(state: &mut [f64], dv: &[f64; 3]) {
    state[3] += dv[0];
    state[4] += dv[1];
    state[5] += dv[2];
}

fn linspace(start: f64, end: f64, n: usize) -> Vec<f64> {
    let n = n.max(2);
    let step = (end - start) / (n - 1) as f64;
    (0..n).map(|i| start + i as f64 * step).collect()
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::two_body::TwoBody;
    use crate::events::SurfaceEvent;
    use crate::integrators::{IntegratorConfig, IntegratorMethod};

    const MU_EARTH: f64 = 398_600.4418;

    fn test_integrator() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 0,
            rtol: 1.0e-12,
            atol: 1.0e-14,
            max_step: f64::INFINITY,
            min_step: 1.0e-15,
            max_steps: 100_000,
        }
    }

    #[test]
    fn propagate_no_burns_preserves_orbit() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];
        let period = 2.0 * std::f64::consts::PI * (r.powi(3) / MU_EARTH).sqrt();

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &[],
            [0.0, period],
            test_integrator(),
            100,
            None,
            EventOptions::default(),
        )
        .unwrap();

        assert_eq!(traj.legs.len(), 1);
        assert_eq!(traj.burns.len(), 0);
        assert!(!traj.event_hit);

        let fs = &traj.final_state;
        let r_final = (fs[0] * fs[0] + fs[1] * fs[1] + fs[2] * fs[2]).sqrt();
        assert!(
            (r_final - r).abs() < 0.01,
            "radius after full period: expected {r}, got {r_final}"
        );
    }

    #[test]
    fn propagate_hohmann_reaches_target_radius() {
        let r1 = 6578.0;
        let r2 = 42164.0;
        let model = TwoBody::new(MU_EARTH);
        let v_c1 = (MU_EARTH / r1).sqrt();
        let y0 = [r1, 0.0, 0.0, 0.0, v_c1, 0.0];

        let plan = super::super::impulsive::hohmann_transfer(r1, r2, MU_EARTH).unwrap();
        let t_end = plan.burns.last().unwrap().epoch;

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &plan.burns,
            [0.0, t_end],
            test_integrator(),
            200,
            None,
            EventOptions::default(),
        )
        .unwrap();

        let fs = &traj.final_state;
        let r_final = (fs[0] * fs[0] + fs[1] * fs[1] + fs[2] * fs[2]).sqrt();
        assert!(
            (r_final - r2).abs() < 1.0,
            "final radius: expected {r2}, got {r_final}"
        );
    }

    #[test]
    fn segments_match_burn_count() {
        let r1 = 7000.0;
        let model = TwoBody::new(MU_EARTH);
        let v_c = (MU_EARTH / r1).sqrt();
        let y0 = [r1, 0.0, 0.0, 0.0, v_c, 0.0];

        let burns = vec![
            ImpulsiveBurnSpec::new(100.0, [0.0, 0.1, 0.0]),
            ImpulsiveBurnSpec::new(200.0, [0.0, -0.05, 0.0]),
        ];

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &burns,
            [0.0, 300.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();

        assert_eq!(traj.legs.len(), 3);
        assert_eq!(traj.burns.len(), 2);
    }

    #[test]
    fn terminal_event_stops_propagation() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let period = 2.0 * std::f64::consts::PI * (r.powi(3) / MU_EARTH).sqrt();

        // Start at [0, -r, 0] with velocity [v, 0, 0] (CCW circular orbit).
        // y begins at -r, well below the y=0 event surface, so the ascending
        // crossing at y=0 happens at approximately period/4.
        let y0 = [0.0, -r, 0.0, v, 0.0, 0.0];

        let event = EventFn::Surface(SurfaceEvent::Plane {
            component: 1,
            value: 0.0,
            direction: Some(1),
        });

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &[],
            [0.0, 2.0 * period],
            test_integrator(),
            200,
            Some(event),
            EventOptions {
                direction: 1,
                terminal: true,
                ..EventOptions::default()
            },
        )
        .unwrap();

        assert!(traj.event_hit, "should have detected a y=0 crossing");
        assert!(traj.event_time.is_some());
        let et = traj.event_time.unwrap();
        let expected = period / 4.0;
        assert!(
            (et - expected).abs() < 1.0,
            "event time {et} should be near period/4 ({expected})"
        );
    }

    #[test]
    fn sphere_event_detects_radius_crossing() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        // Boost velocity to create an eccentric orbit
        let y0 = [r, 0.0, 0.0, 0.0, v * 1.2, 0.0];

        let target_r = 8000.0;
        let event = EventFn::Surface(SurfaceEvent::Sphere {
            radius: target_r,
            direction: Some(1),
        });

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &[],
            [0.0, 10000.0],
            test_integrator(),
            200,
            Some(event),
            EventOptions {
                direction: 1,
                terminal: true,
                ..EventOptions::default()
            },
        )
        .unwrap();

        assert!(traj.event_hit);
        if let Some(ref es) = traj.event_state {
            let r_event = (es[0] * es[0] + es[1] * es[1] + es[2] * es[2]).sqrt();
            assert!(
                (r_event - target_r).abs() < 0.1,
                "event radius: expected {target_r}, got {r_event}"
            );
        }
    }
}
