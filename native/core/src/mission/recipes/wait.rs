use super::types::{CoastUntil, Recipe, RecipeStep, StepConstraints, StepKind};
/// Recipe for WaitFor objectives: produces a Coast step.
use crate::runtime::errors::LeibnizResult;
use crate::mission::objectives::types::{ManeuverObjective, PlanningContext, WaitCondition};

pub struct WaitForRecipe;

impl Recipe for WaitForRecipe {
    fn name(&self) -> &'static str {
        "Wait for condition"
    }
    fn description(&self) -> &'static str {
        "Coast until a condition is met (event, duration, or epoch)"
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::WaitFor { .. })
    }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        1.0
    }
    fn decompose(
        &self,
        obj: &ManeuverObjective,
        _ctx: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>> {
        let ManeuverObjective::WaitFor { condition } = obj else {
            unreachable!()
        };

        let (coast_until, label) = match condition {
            WaitCondition::Event { event, occurrence } => {
                let occ = *occurrence;
                let label = if occ > 1 {
                    format!("Wait for {event:?} (occurrence #{occ})")
                } else {
                    format!("Wait for {event:?}")
                };
                (CoastUntil::Event(event.clone(), occ), label)
            }
            WaitCondition::Duration(dt) => (CoastUntil::Duration(*dt), format!("Wait {dt:.1} s")),
            WaitCondition::Epoch(t) => {
                (CoastUntil::Epoch(*t), format!("Wait until epoch {t:.1} s"))
            }
        };

        Ok(vec![RecipeStep {
            kind: StepKind::Coast { until: coast_until },
            label,
            constraints: StepConstraints::default(),
        }])
    }
}
