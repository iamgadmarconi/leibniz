# Session 00 - TimeTag and Logical State Contract

## Goal

Finish the non-Hamiltonian half of the typed state/time contract so
`TimeTag` keeps its variant semantics at validation time and core logical-state
construction matches the full `SpacecraftState` shape. This session implements
the `TimeTag` and logical-state portions of
[definitions.md Definition 5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes the non-Hamiltonian portion of
[migration.md G5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- Request validation still compares raw numeric time payloads across distinct
  `TimeTag` variants.
- Core `SpacecraftState` carries richer logical fields than the core arbitrary
  constructor can currently build.
- Binding/Python transport state can express fields that the core constructor
  path does not yet own.

## Scope

### 1. Preserve `TimeTag` semantics at the native request boundary

- Update `native/core/src/propagation/request.rs` so only
  `TimeTag::EphemerisTime` compares directly to `ScenarioSpec.epoch_et`.
- Require explicit coherence rules or explicit rejection for
  `TimeTag::RelativeSeconds` and `TimeTag::Nondimensional`.
- Remove validation logic that flattens all `TimeTag` variants onto one raw
  scalar meaning.

### 2. Make core logical-state constructors match the full `SpacecraftState`
surface

- Expand `native/core/src/spacecraft.rs` so the core arbitrary/logical state
  constructor covers position, velocity, optional mass, optional attitude,
  optional angular rate, and additional state.
- Keep that constructor, or its direct replacement, as the authoritative core
  logical-state entry rather than leaving extra fields adapter-only.
- Reject unsupported combinations explicitly instead of silently truncating
  fields.

### 3. Align binding and Python transport state with the core logical
constructor

- Update `native/python/src/types/spacecraft.rs` so transport conversion mirrors
  the full core logical-state surface and failure behavior.
- Do not preserve binding/Python-only state richness beyond what core logical
  construction supports.
- Keep adapter code transport-oriented rather than recreating state semantics
  outside native core.

### 4. Add regression coverage for time and logical-state semantics

- Add native-core tests proving `RelativeSeconds` and `Nondimensional` do not
  compare to scenario epoch by raw numeric equality alone.
- Add native-core tests constructing arbitrary/logical states with attitude,
  angular rate, and additional state.
- Add native-python tests proving transport state cannot express logical fields
  unsupported by core construction.

## Constraints

- Do not reclassify Hamiltonian layout semantics in this session.
- Do not redesign trajectory result/history ownership here.
- Do not introduce new fixed state-layout families beyond those frozen in
  [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md).

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- Native-core tests prove `TimeTag::RelativeSeconds` and
  `TimeTag::Nondimensional` are not validated by raw-value equality with
  `ScenarioSpec.epoch_et`.
- Native-core tests prove logical-state construction covers attitude, angular
  rate, and additional-state fields carried by `SpacecraftState`.
- Native-python tests prove transport conversion is no richer than the core
  logical-state constructor it wraps.

## Out of scope

- Hamiltonian opaque-history semantics.
- Canonical maneuver runtime unification.
- Python result-envelope cleanup.
