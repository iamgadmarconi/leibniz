# Target: Mission Objectives / Planning

Owns the facet-trait migration for `mission/objectives/`.

Cross-references:
- [../current/maneuver.md](../current/maneuver.md) — current maneuver/planning surface
- [trait-contracts.md](trait-contracts.md) — facet trait definitions
- [environment.md](environment.md) — canonical contract (section 1)
- [recipes.md](recipes.md) — recipe registry reform

---

## 1. Planning Service: Facet Adoption

### Current

`native/core/src/mission/objectives/service.rs` line 131:
```rust
fn planning_dynamics_mode(
    scenario_dynamics: &DynamicsSpec,
    environment: &ResolvedEnvironment,
) -> LeibnizResult<(f64, DynamicsMode)>
```

### Target

```rust
fn planning_dynamics_mode(
    scenario_dynamics: &DynamicsSpec,
    environment: &impl DynamicsQuery,
) -> LeibnizResult<(f64, DynamicsMode)>
```

`planning_dynamics_mode()` only reads dynamics data (mu, mass ratio). It
does not need body lookups, providers, or perturbation configs. The
`DynamicsQuery` facet is the narrowest fit.

`planning_dynamics_mode()` is the only private helper in `service.rs`
that takes `&ResolvedEnvironment` directly. The public
`PlanningService::prepare()` (line 77) calls
`Context::resolve_environment()` and passes the result onward — it
adopts `&impl EnvironmentQuery` for downstream calls.

`planner.rs` does NOT take `&ResolvedEnvironment` in any function
signature. It receives the environment through `PreparedPlanningContext`
(see §2 below). After the field-type migration, planner.rs accesses
the environment via `&dyn EnvironmentQuery`.

`problems/transfer/mod.rs` similarly reads from
`PreparedPlanningContext.environment` — no signature changes needed
beyond the §2 field type change.

### Acceptance

- Zero `ResolvedEnvironment` in `mission/objectives/service.rs` function
  signatures.
- `planner.rs` and `problems/transfer/mod.rs` access environment through
  `Arc<dyn EnvironmentQuery>` on `PreparedPlanningContext`.
- All planning tests pass.

---

## 2. Planning Types: Field Type Migration

### Current

`native/core/src/mission/objectives/types.rs` line 377:
```rust
pub(crate) environment: ResolvedEnvironment,
```

This stores the resolved environment as a concrete struct field on the
prepared planning context.

### Target

```rust
pub(crate) environment: Arc<dyn EnvironmentQuery>,
```

`PreparedPlanningContext` (defined at `mission/objectives/types.rs:377`) stores
`Arc<dyn EnvironmentQuery>` instead of the concrete struct. The `Arc`
is obtained from `Context::resolve_environment()` and erased at storage
time.

Methods on this type that only need a facet can downcast-free access
through the supertrait (which inherits all facets).

### Migration

1. Change the field type from `ResolvedEnvironment` to
   `Arc<dyn EnvironmentQuery>`.
2. Update all construction sites to pass `Arc<dyn EnvironmentQuery>`.
3. Update all access sites to use trait methods.

### Acceptance

- Zero `ResolvedEnvironment` in `mission/objectives/types.rs`.
- Zero `ResolvedEnvironment` in `mission/objectives/planner.rs` and
  `mission/objectives/problems/transfer/mod.rs` function signatures.
- All planning and objective tests pass.
