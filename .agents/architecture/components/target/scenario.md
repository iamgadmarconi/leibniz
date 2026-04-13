# Scenario Architecture — Target State

Cross-doc refs:
- [../current/scenario.md](../current/scenario.md) — current surface

## Design Rules

- The source of truth for scenario types and validation is `native/core`,
  not Python or the bindings layer.
- The bindings layer (`native/bindings`) is a typed transport boundary
  only — it must not own domain logic or validation.
- Python provides an ergonomic facade over the native spec; it must not
  duplicate native world metadata on its dynamics objects.
- Scenario inputs feed native services through `ScenarioSpec` and `Context`,
  not through Python-owned world reconstruction.
- Scenario perturbation declarations stay declarative in `ScenarioSpec`;
  force-model parameters are merged later at resolution time against
  `Spacecraft`, not at declaration time.

## Current Assessment

The scenario model is stable and well-validated. No structural changes
needed. The `ScenarioSpec::new(...) -> Validated<ScenarioSpec>` pattern
is correct.

The only downstream target is that scenario consumers (propagation,
planning, access, coverage, transfers) adopt `EnvironmentQuery` for
resolved environment access instead of depending on `ResolvedEnvironment`
directly. See [trait-contracts.md section 3](trait-contracts.md).

## Acceptance

- `ScenarioSpec` struct and `ScenarioSpec::new(...)` are unchanged.
- `Validated<ScenarioSpec>` pattern preserved.
- All 22 downstream consumer files adopt facet traits per
  [trait-contracts.md section 3](trait-contracts.md) for resolved
  environment access after scenario resolution.
- No `ScenarioSpec` field is added, removed, or renamed.
- All scenario validation tests pass.
