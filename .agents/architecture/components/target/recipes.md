# Target: Recipe Registry Reform

Addresses the Open/Closed violation where adding a recipe requires editing
`register_builtins()` in the registry, and the boilerplate in 25 Recipe
implementations.

## Industry Precedent

- **GMAT Command Pattern**: Mission sequences are a doubly-linked list of
  `GmatCommand` objects, each with `Initialize()` / `Execute()`. Targeting
  uses `SolverBranchCommand` → `Target` orchestrating `Vary`/`Achieve`
  children. Strength: composable command chains. Weakness: mutable linked
  list is fragile. Our recipe decomposition into `RecipeStep` sequences
  follows the same decomposition principle without the linked-list overhead.
- **Orekit `ManeuverTriggers`**: Strategy triplet decomposition — trigger
  (when), propulsion (how much), attitude (which direction). Each is a
  separate interface. This validates our recipe approach of decomposing
  maneuver objectives into independent steps.
- **Orekit Event-based maneuvers**: `ImpulseManeuver` wraps an
  `EventDetector` trigger and applies delta-V via `RESET_STATE`. This is
  the same pattern as our `BurnTrigger::Event(EventTrigger)`.

Cross-references:
- [../current/maneuver.md](../current/maneuver.md) — objective planning and recipe system

---

## 1. Self-Registration Pattern

### Current

`RecipeRegistry::register_builtins()` in
`native/core/src/mission/recipes/registry.rs` hard-wires all 25 recipe
types:

```rust
fn register_builtins(&mut self) {
    self.recipes.push(Box::new(SetApoapsisRecipe));
    self.recipes.push(Box::new(SetPeriapsisRecipe));
    // ... 16 more lines
}
```

Adding a recipe requires editing this function.

### Target

Each recipe module registers itself via a public function. The registry
collects registrations:

```rust
// native/core/src/mission/recipes/registry.rs

pub(crate) struct RecipeRegistry {
    recipes: Vec<Box<dyn Recipe>>,
}

impl RecipeRegistry {
    pub(crate) fn new() -> Self {
        let mut reg = Self { recipes: Vec::new() };
        // Each domain module registers its recipes.
        // Module names match native/core/src/mission/recipes/mod.rs
        element::register(&mut reg);
        transfer::register(&mut reg);
        body::register(&mut reg);
        escape_capture::register(&mut reg);
        wait::register(&mut reg);
        composite::register(&mut reg);
        reg
    }

    pub(crate) fn register(&mut self, recipe: Box<dyn Recipe>) {
        self.recipes.push(recipe);
    }

    // resolve() and list_applicable() unchanged
}
```

Each recipe module file exports a `register` function:

```rust
// native/core/src/mission/recipes/element.rs

pub(super) fn register(registry: &mut RecipeRegistry) {
    registry.register(Box::new(SetApoapsisRecipe));
    registry.register(Box::new(SetPeriapsisRecipe));
    registry.register(Box::new(SetSmaRecipe));
    registry.register(Box::new(SetEccentricityRecipe));
    registry.register(Box::new(SetInclinationRecipe));
    registry.register(Box::new(SetRaanRecipe));
    registry.register(Box::new(SetAopRecipe));
    registry.register(Box::new(SetPeriodRecipe));
    registry.register(Box::new(CircularizeRecipe));
    registry.register(Box::new(TargetOrbitRecipe));
}
```

### Migration

1. Add `pub(crate) fn register(&mut self, recipe: Box<dyn Recipe>)` to
   `RecipeRegistry`.
2. Group existing recipes by domain into registration functions within
   their source files.
3. Replace `register_builtins()` body with calls to domain registration
   functions.
4. Adding a new recipe now requires: (1) implement `Recipe`, (2) add one
   `registry.register()` call in the domain's `register()` function.
   The registry source file is untouched.

### Acceptance

- `register_builtins()` does not exist or contains zero direct
  `Box::new(SomeRecipe)` lines.
- Each recipe domain module has a `register()` function.
- Adding a new recipe to an existing domain requires zero edits to
  `registry.rs`. Adding an entirely new domain module still requires
  one `domain::register(&mut reg);` line in `RecipeRegistry::new()`.
- All planning tests pass.

---

## 2. Recipe Trait Default Implementations

### Current

25 recipe structs each implement `name()` and `description()` as one-line
string returns, and `score()` often returns a constant. This is ~6 lines
of pure boilerplate per recipe.

### Target

Use a declarative macro (not a base trait). A macro is simpler, produces
zero runtime cost, and does not require changing the `Recipe` trait:

```rust
// native/core/src/mission/recipes/types.rs

/// Generates a recipe struct + constants. The 3 trivial Recipe methods
/// (name, description, score) are constant-returning one-liners that
/// each recipe writes against the generated constants. Only matches()
/// and decompose() carry unique domain logic.
macro_rules! define_recipe {
    ($name:ident, $display:expr, $desc:expr, $score:expr) => {
        pub(crate) struct $name;

        impl $name {
            pub(crate) const NAME: &'static str = $display;
            pub(crate) const DESCRIPTION: &'static str = $desc;
            pub(crate) const BASE_SCORE: f64 = $score;
        }
    };
}

// Usage — macro provides constants, impl uses them:
define_recipe!(
    SetApoapsisRecipe,
    "set_apoapsis",
    "Set apoapsis altitude via tangential burn at periapsis",
    1.0
);

impl Recipe for SetApoapsisRecipe {
    fn name(&self) -> &str { Self::NAME }
    fn description(&self) -> &str { Self::DESCRIPTION }
    fn score(&self, _obj: &ManeuverObjective, _ctx: &PlanningContext) -> f64 {
        Self::BASE_SCORE
    }
    fn matches(&self, obj: &ManeuverObjective, _ctx: &PlanningContext) -> bool {
        matches!(obj, ManeuverObjective::SetApoapsis { .. })
    }
    fn decompose(&self, obj: &ManeuverObjective, ctx: &PlanningContext)
        -> LeibnizResult<Vec<RecipeStep>> { ... }
}
```

The macro centralizes metadata as constants. The name/description/score
impls delegate to those constants (trivial one-liners). The boilerplate
reduction comes from the struct definition + constant generation, not
from generating the trait impl itself.

### Migration

1. Create or extend `native/core/src/mission/recipes/types.rs` with
   `define_recipe!` macro.
2. Apply to all 25 recipe structs.
3. Remove hand-written `name()`, `description()`, and constant `score()`
   impls where the macro covers them.

### Acceptance

- Each recipe struct definition is <= 3 lines (macro invocation).
- Each recipe struct is defined via `define_recipe!` macro.
- `name()` returns `Self::NAME`, `description()` returns
  `Self::DESCRIPTION`, `score()` returns `Self::BASE_SCORE` — all
  one-liner delegations to macro-generated constants.
- All planning tests pass.

---

## 3. Recipe Trait: Require `decompose()`

### Current

The `Recipe` trait visible in the registry only shows `matches()`,
`score()`, `name()`, `description()`. The decomposition method exists
but was not shown in the registry audit.

### Target

The canonical `Recipe` trait must include `decompose`:

```rust
pub(crate) trait Recipe: Send + Sync {
    fn name(&self) -> &str;
    fn description(&self) -> &str;
    fn matches(&self, objective: &ManeuverObjective, context: &PlanningContext) -> bool;
    fn score(&self, objective: &ManeuverObjective, context: &PlanningContext) -> f64;
    fn decompose(
        &self,
        objective: &ManeuverObjective,
        context: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>>;
}
```

This is a documentation/enforcement rule. If `decompose()` is already on
the trait, this section is satisfied. If it lives on a separate trait or
is called through a different path, consolidate it onto `Recipe`.

### Acceptance

- `Recipe` trait has exactly 5 required methods: `name`, `description`,
  `matches`, `score`, `decompose`.
- The planner calls `recipe.decompose()` directly, not through a separate
  abstraction.
