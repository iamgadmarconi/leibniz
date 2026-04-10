use std::sync::Arc;

use crate::{
    context::Context,
    errors::{LeibnizError, LeibnizResult},
    objectives::types::TimeWindow,
    scenario::ScenarioSpec,
    transfers::mga::BodyEphemerisTable,
};

const PLANNING_EPHEMERIS_SAMPLES: usize = 200;
const MIN_PLANNING_EPHEMERIS_SPAN_S: f64 = 1.0;

pub fn scenario_body_ephemerides(
    scenario: &ScenarioSpec,
    planning_window: TimeWindow,
    ctx: Context<'_>,
) -> LeibnizResult<Arc<Vec<BodyEphemerisTable>>> {
    let observer = scenario
        .central_body
        .as_ref()
        .map(|body| body.as_str())
        .ok_or_else(|| LeibnizError::validation("scenario central_body is required"))?;
    let body_names: Vec<&str> = scenario.body_ids.iter().map(|body| body.as_str()).collect();
    let sample_times = planning_sample_times(planning_window);
    let tables = ctx.bodies().build_ephemeris_tables(
        &body_names,
        &sample_times,
        observer,
        &scenario.frame,
        &ctx,
    )?;
    Ok(Arc::new(tables))
}

fn planning_sample_times(planning_window: TimeWindow) -> Vec<f64> {
    let start = planning_window.earliest;
    let end = planning_window
        .latest
        .max(planning_window.earliest + MIN_PLANNING_EPHEMERIS_SPAN_S);

    if PLANNING_EPHEMERIS_SAMPLES <= 1 {
        return vec![start];
    }

    (0..PLANNING_EPHEMERIS_SAMPLES)
        .map(|index| {
            start + (end - start) * (index as f64) / ((PLANNING_EPHEMERIS_SAMPLES - 1) as f64)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::scenario_body_ephemerides;
    use crate::{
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

    #[test]
    fn scenario_body_ephemerides_uses_scenario_membership_and_central_body() {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        let ctx = Context::new(spice, bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth"), body("moon"), body("sun")],
            Vec::new(),
        )
        .expect("scenario should build");

        let tables = scenario_body_ephemerides(
            &scenario,
            crate::objectives::types::TimeWindow {
                earliest: 0.0,
                latest: 86_400.0,
            },
            ctx,
        )
        .expect("scenario ephemerides should resolve");

        assert!(tables.iter().any(|table| table.body_id == "earth"));
        assert!(tables.iter().any(|table| table.body_id == "moon"));
        assert!(tables.iter().any(|table| table.body_id == "sun"));
        assert_eq!(tables[0].times.first().copied(), Some(0.0));
        assert!(tables[0].times.len() > 1);
        assert!(tables[0].times.last().copied().unwrap_or_default() >= 86_400.0);
    }
}
