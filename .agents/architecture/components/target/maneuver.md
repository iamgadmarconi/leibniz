# Maneuver Plan — Target State

Cross-doc refs:
- [../current/maneuver.md](../current/maneuver.md) — current surface
- [recipes.md](recipes.md) — recipe registry reform
- [cleanup.md](cleanup.md) — EventCondition match extraction

## Industry Precedent

- **Orekit `Maneuver`**: Decomposes into three Strategy interfaces:
  `ManeuverTriggers` (when to fire — date or event), `PropulsionModel`
  (thrust/Isp), `AttitudeProvider` (direction override). Each is
  independently pluggable. Our `BurnTrigger` + `ImpulsiveBurnSpec` /
  `FiniteBurnSpec` follow the same decomposition principle.
- **Orekit `ImpulseManeuver`**: Wraps a trigger `EventDetector` and applies
  delta-V via `RESET_STATE` action. Maps directly to our
  `BurnTrigger::Event(EventTrigger)` + impulsive execution in the
  propagation event pipeline.
- **GMAT Command Pattern**: `Maneuver`, `BeginFiniteBurn`, `EndFiniteBurn`
  are `GmatCommand` nodes in a mission sequence. Targeting uses
  `SolverBranchCommand` → `Target` with `Vary`/`Achieve` children. Our
  recipe decomposition into `RecipeStep` sequences follows the same
  compositional approach.
- **Basilisk**: Thruster commands arrive as `THRArrayOnTimeCmdMsgPayload`
  via typed messages. Command-driven effector with ramp profiles. Validates
  our `ManeuverCommand::Finite(FiniteBurnSpec)` approach.

## Current Assessment

The maneuver model (`ManeuverPlan`, `ManeuverCommand`, `ImpulsiveBurnSpec`,
`FiniteBurnSpec`, triggers, frames) is well-structured. No changes to the
public surface.

## New Targets

### EventCondition Match Extraction

`prepare_event_condition()` (11 arms) and `build_event_fn()` (11 arms) in
`native/core/src/dynamics/maneuvers/event_conditions.rs` must move their
dispatch logic into `impl EventCondition` methods:

```rust
impl EventCondition {
    pub(crate) fn prepare(
        &self,
        env: &(impl BodyQuery + ProviderQuery),
    ) -> LeibnizResult<PreparedEventCondition>;

    pub(crate) fn build_fn(
        &self,
        prepared: &PreparedEventCondition,
    ) -> Box<dyn Fn(f64, &[f64]) -> f64 + Send>;
}
```

The service layer calls `condition.prepare(env)` and
`condition.build_fn(prepared)` instead of matching externally.

**Option removal:** The current `prepare_event_condition()` takes
`Option<&ResolvedEnvironment>`, but all 11 variants call
`require_environment()` and error if `None`. The `Option` wrapper is
misleading — every variant requires an environment. The target signature
drops `Option`, making the requirement explicit at the type level. Callers
that currently pass `Some(env)` simply pass `env` directly.

Note: `env` uses the `BodyQuery + ProviderQuery` facets from
[trait-contracts.md section 3](trait-contracts.md), not the full
`EnvironmentQuery` supertrait (event conditions do not need dynamics data
or perturbation configs).

### Recipe Registry Reform

See [recipes.md](recipes.md) for:
- Self-registration pattern (eliminate `register_builtins()`)
- `define_recipe!` macro for boilerplate reduction
- Ensuring `decompose()` is on the `Recipe` trait

### Acceptance

- `prepare_event_condition()` body < 15 lines (delegates to
  `EventCondition::prepare()`).
- `build_event_fn()` body < 15 lines (delegates to
  `EventCondition::build_fn()`).
- Recipe registry reform acceptance criteria from [recipes.md](recipes.md).
