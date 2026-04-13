# Session 03 - Python Thin Facade Alignment

## Goal

Align PyO3 and high-level Python wrappers with the canonical native request,
maneuver, and result models after the core 04-10 sessions land. This session
addresses the remaining wrapper drift called out in
[migration.md G8](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md)
without redefining core ownership.

## Preconditions

- Sessions 02:
  - [02-propagation-maneuver-outcome-report.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/02-propagation-maneuver-outcome-report.md)
  - [02-prior-plan-replay-parity.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/02-prior-plan-replay-parity.md)
  - [02-maneuver-aware-state-contracts.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/02-maneuver-aware-state-contracts.md)
  are complete.

## Current-Branch State

- High-level Python wrappers still flatten part of the native result model.
- Some context-dependent maneuver preparation still lives in PyO3 constructors.
- The bindings are much thinner than before, but not yet a complete thin facade
  over the canonical native shapes.

## Scope

### 1. Expose the canonical maneuver grammar

- Ensure binding and Python surfaces expose the same maneuver grammar as native
  core.
- Remove or narrow any wrapper-only maneuver shape that diverges from native
  command/result types.

### 2. Remove context-dependent binding preparation

- Remove any binding constructors that still require `PyContext` to bake in
  runtime maneuver facts such as SOI radius or body lookup.
- Bindings perform typed extraction and error translation only.

### 3. Surface the canonical maneuver report

- Expose the native maneuver execution report through bindings and high-level
  Python result wrappers.
- Do not create a second Python-only result schema that becomes more canonical
  than native `PropagationResponse`.

### 4. Preserve typed point-query and layout semantics

- Keep high-level trajectory/state wrappers aligned with native typed
  `SpacecraftState` and `StateLayout` semantics.
- Remove wrapper-level flattening where the native typed model is already
  exposed.

## Constraints

- Do not redesign core propagation or planning contracts in this session.
- Do not add new Python-only canonical domain types.
- High-level Python ergonomics may remain, but they must be wrappers over the
  native canonical model.

## Acceptance criteria

- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "PyContext" -- native/python/src/types` returns no
  context-dependent maneuver-constructor preparation path.
- Python-facing propagation/planning result wrappers can expose the canonical
  native maneuver report without inventing a second result model.

## Out of scope

- New user-facing planning DSLs.
- New visualization/reporting APIs unrelated to canonical native results.
