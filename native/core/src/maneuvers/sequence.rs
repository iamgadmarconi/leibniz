use super::{
    event_conditions::EventContext,
    types::{BurnTrigger, ImpulsiveBurnSpec, ManeuverTrajectory},
};
/// Segment-based trajectory propagation with impulsive burns.
///
/// Supports both epoch-triggered and event-triggered burns. Epoch-triggered burns
/// use the original segment-partitioning approach. Event-triggered burns are resolved
/// via forward-marching propagation: propagate → detect Nth event → apply burn → repeat.
use crate::dynamics::DynamicsModel;
use crate::{
    errors::{LeibnizError, LeibnizResult},
    integrators::{EventFn, IntegratorConfig},
    propagation::EventOptions,
};

/// Propagate a trajectory with impulsive burns applied at specified epochs or events.
///
/// The state vector layout is assumed to be `[x, y, z, vx, vy, vz, ...]`
/// with velocity in indices 3..6 for a model of dimension >= 6.
///
/// `model`: dynamics model (must have dim >= 6)
/// `y0`: initial state vector
/// `burns`: impulsive burns to apply (epoch or event triggered)
/// `t_span`: `[t_start, t_end]` integration interval
/// `integrator`: integrator configuration
/// `steps_per_segment`: number of output points per segment (minimum 2)
/// `event`: optional event function for user-level zero-crossing detection
/// `event_options`: direction, terminal flag, and tolerances for user events
pub fn propagate_with_maneuvers(
    model: &dyn DynamicsModel,
    y0: &[f64],
    burns: &[ImpulsiveBurnSpec],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    event: Option<EventFn<'_>>,
    event_options: EventOptions,
) -> LeibnizResult<ManeuverTrajectory> {
    propagate_with_maneuvers_ctx(
        model,
        y0,
        burns,
        t_span,
        integrator,
        steps_per_segment,
        event,
        event_options,
        &EventContext::default(),
    )
}

/// Propagate with maneuvers, with an explicit `EventContext` for event-triggered burns.
pub fn propagate_with_maneuvers_ctx(
    model: &dyn DynamicsModel,
    y0: &[f64],
    burns: &[ImpulsiveBurnSpec],
    t_span: [f64; 2],
    integrator: IntegratorConfig,
    steps_per_segment: usize,
    user_event: Option<EventFn<'_>>,
    user_event_options: EventOptions,
    event_ctx: &EventContext,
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

    // Separate epoch-triggered and event-triggered burns
    let mut epoch_burns: Vec<ImpulsiveBurnSpec> = Vec::new();
    let mut event_burns: Vec<(usize, ImpulsiveBurnSpec)> = Vec::new(); // (original_index, burn)

    for (i, burn) in burns.iter().enumerate() {
        match &burn.trigger {
            BurnTrigger::Epoch(epoch) => {
                if *epoch >= t_start - 1.0e-12 && *epoch <= t_end + 1.0e-12 {
                    epoch_burns.push(burn.clone());
                }
            }
            BurnTrigger::Event(_) => {
                event_burns.push((i, burn.clone()));
            }
        }
    }

    // Sort epoch burns by epoch
    epoch_burns.sort_by(|a, b| {
        a.epoch()
            .unwrap_or(f64::NAN)
            .partial_cmp(&b.epoch().unwrap_or(f64::NAN))
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    // If no event-triggered burns, use the fast epoch-only path
    if event_burns.is_empty() {
        return super::epoch::propagate_epoch_only(
            model,
            y0,
            &epoch_burns,
            t_span,
            integrator,
            steps_per_segment,
            user_event,
            user_event_options,
            event_ctx,
        );
    }

    // Forward-marching resolution for mixed epoch/event burns
    super::event::propagate_with_events(
        model,
        y0,
        epoch_burns,
        event_burns,
        t_span,
        integrator,
        steps_per_segment,
        user_event,
        user_event_options,
        event_ctx,
    )
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::two_body::TwoBody,
        events::SurfaceEvent,
        integrators::{IntegratorConfig, IntegratorMethod},
        maneuvers::types::{BurnFrame, BurnTrigger, EventCondition, EventTrigger},
        numerics::math::norm3,
    };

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
        let r_final = norm3([fs[0], fs[1], fs[2]]);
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
        let burns = plan.impulsive_burns().cloned().collect::<Vec<_>>();
        let t_end = burns.last().unwrap().epoch().unwrap();

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &burns,
            [0.0, t_end],
            test_integrator(),
            200,
            None,
            EventOptions::default(),
        )
        .unwrap();

        let fs = &traj.final_state;
        let r_final = norm3([fs[0], fs[1], fs[2]]);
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
    fn lvlh_prograde_burn_increases_speed() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];

        let burns = vec![ImpulsiveBurnSpec::with_frame(
            0.0,
            [0.0, 0.1, 0.0],
            BurnFrame::Lvlh,
        )];

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &burns,
            [0.0, 100.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();

        let fs = &traj.final_state;
        let v_final = norm3([fs[3], fs[4], fs[5]]);
        assert!(
            v_final > v,
            "prograde LVLH burn should increase speed: {v_final} vs {v}"
        );
    }

    #[test]
    fn vnb_velocity_burn_increases_speed() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];

        let burns = vec![ImpulsiveBurnSpec::with_frame(
            0.0,
            [0.1, 0.0, 0.0],
            BurnFrame::Vnb,
        )];

        let traj = propagate_with_maneuvers(
            &model,
            &y0,
            &burns,
            [0.0, 100.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();

        let fs = &traj.final_state;
        let v_final = norm3([fs[3], fs[4], fs[5]]);
        assert!(
            v_final > v,
            "VNB velocity burn should increase speed: {v_final} vs {v}"
        );
    }

    #[test]
    fn inertial_frame_unchanged() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];

        let burns_old = vec![ImpulsiveBurnSpec::new(100.0, [0.0, 0.1, 0.0])];
        let burns_new = vec![ImpulsiveBurnSpec::with_frame(
            100.0,
            [0.0, 0.1, 0.0],
            BurnFrame::Inertial,
        )];

        let traj_old = propagate_with_maneuvers(
            &model,
            &y0,
            &burns_old,
            [0.0, 300.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();
        let traj_new = propagate_with_maneuvers(
            &model,
            &y0,
            &burns_new,
            [0.0, 300.0],
            test_integrator(),
            50,
            None,
            EventOptions::default(),
        )
        .unwrap();

        for i in 0..6 {
            assert!(
                (traj_old.final_state[i] - traj_new.final_state[i]).abs() < 1.0e-12,
                "component {i} differs"
            );
        }
    }

    #[test]
    fn sphere_event_detects_radius_crossing() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);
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
            let r_event = norm3([es[0], es[1], es[2]]);
            assert!(
                (r_event - target_r).abs() < 0.1,
                "event radius: expected {target_r}, got {r_event}"
            );
        }
    }

    // -----------------------------------------------------------------
    // Event-triggered burn tests
    // -----------------------------------------------------------------

    #[test]
    fn burn_at_apoapsis_event() {
        // Eccentric orbit: periapsis at r=7000, boosted velocity
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt() * 1.3; // eccentric
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];
        let period = 2.0
            * std::f64::consts::PI
            * ((r / (2.0 - r * v * v / MU_EARTH)).powi(3) / MU_EARTH).sqrt();

        // Burn 0.1 km/s prograde at first apoapsis
        let burn = ImpulsiveBurnSpec::event_triggered(
            EventTrigger {
                condition: EventCondition::Apoapsis,
                occurrence: 1,
                window: None,
                offset: 0.0,
            },
            [0.0, 0.1, 0.0],
            BurnFrame::Inertial,
        );

        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };

        let traj = propagate_with_maneuvers_ctx(
            &model,
            &y0,
            &[burn],
            [0.0, 2.0 * period],
            test_integrator(),
            200,
            None,
            EventOptions::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(traj.burns.len(), 1, "one burn should have been applied");
        assert!(
            traj.burns[0].resolved_epoch.is_some(),
            "burn should have a resolved epoch"
        );
        let burn_time = traj.burns[0].resolved_epoch.unwrap();
        // Apoapsis should be roughly at half-period
        assert!(
            burn_time > period * 0.3 && burn_time < period * 0.7,
            "burn at apoapsis should be near half-period: burn_time={burn_time}, period={period}"
        );
        assert!(traj.unresolved_burns.is_empty());
    }

    #[test]
    fn burn_at_periapsis_event() {
        // Start at apoapsis of an eccentric orbit
        let r_apo = 12000.0;
        let a = 9500.0; // semi-major axis
        let v_apo = (MU_EARTH * (2.0 / r_apo - 1.0 / a)).sqrt();
        let model = TwoBody::new(MU_EARTH);
        let y0 = [-r_apo, 0.0, 0.0, 0.0, -v_apo, 0.0]; // at apoapsis

        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / MU_EARTH).sqrt();

        let burn = ImpulsiveBurnSpec::event_triggered(
            EventTrigger {
                condition: EventCondition::Periapsis,
                occurrence: 1,
                window: None,
                offset: 0.0,
            },
            [0.0, 0.5, 0.0],
            BurnFrame::Inertial,
        );

        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };

        let traj = propagate_with_maneuvers_ctx(
            &model,
            &y0,
            &[burn],
            [0.0, 2.0 * period],
            test_integrator(),
            300,
            None,
            EventOptions::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(traj.burns.len(), 1);
        let burn_time = traj.burns[0].resolved_epoch.unwrap();
        // Periapsis should be near half-period from apoapsis
        assert!(
            burn_time > period * 0.3 && burn_time < period * 0.7,
            "periapsis should be near half-period: t={burn_time}, P={period}"
        );
    }

    #[test]
    fn burn_at_second_apoapsis() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt() * 1.3;
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];
        let a = r / (2.0 - r * v * v / MU_EARTH);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / MU_EARTH).sqrt();

        // Burn at 2nd apoapsis
        let burn = ImpulsiveBurnSpec::event_triggered(
            EventTrigger {
                condition: EventCondition::Apoapsis,
                occurrence: 2,
                window: None,
                offset: 0.0,
            },
            [0.0, 0.05, 0.0],
            BurnFrame::Inertial,
        );

        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };

        let traj = propagate_with_maneuvers_ctx(
            &model,
            &y0,
            &[burn],
            [0.0, 3.0 * period],
            test_integrator(),
            300,
            None,
            EventOptions::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(traj.burns.len(), 1);
        let burn_time = traj.burns[0].resolved_epoch.unwrap();
        // 2nd apoapsis should be near 1.5 * period
        assert!(
            burn_time > period * 1.2 && burn_time < period * 1.8,
            "2nd apoapsis should be near 1.5*P: t={burn_time}, P={period}"
        );
    }

    #[test]
    fn mixed_epoch_and_event_burns() {
        let r = 7000.0;
        let v = (MU_EARTH / r).sqrt() * 1.3;
        let model = TwoBody::new(MU_EARTH);
        let y0 = [r, 0.0, 0.0, 0.0, v, 0.0];
        let a = r / (2.0 - r * v * v / MU_EARTH);
        let period = 2.0 * std::f64::consts::PI * (a.powi(3) / MU_EARTH).sqrt();

        let burns = vec![
            // Epoch burn at t=100
            ImpulsiveBurnSpec::new(100.0, [0.0, 0.01, 0.0]),
            // Event burn at first apoapsis
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::Apoapsis,
                    occurrence: 1,
                    window: None,
                    offset: 0.0,
                },
                [0.0, 0.05, 0.0],
                BurnFrame::Inertial,
            ),
        ];

        let ctx = EventContext {
            mu: MU_EARTH,
            ..Default::default()
        };

        let traj = propagate_with_maneuvers_ctx(
            &model,
            &y0,
            &burns,
            [0.0, 2.0 * period],
            test_integrator(),
            200,
            None,
            EventOptions::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(traj.burns.len(), 2, "both burns should have been applied");
        assert!(traj.unresolved_burns.is_empty());
    }
}
