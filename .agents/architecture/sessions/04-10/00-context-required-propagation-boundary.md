# Session 00 - Context-Required Propagation Boundary

## Goal

Make `Context` mandatory at the public scenario-backed propagation service
edge, so propagation and Hamiltonian execution no longer preserve a second
context-free or helper-only preparation story. This session implements
[definitions.md Definition 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and the propagation-entry part of
[Definition 7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
and closes
[migration.md G1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- `PropagationService` still exposes a public request-only preparation path
beside `prepare_with_context(...)`.
- Public custom-model preparation still survives as a helper boundary for
supported runtime families, including Hamiltonian.
- Context-free maneuver/event preparation still falls back to fixed-origin or
default-`mu` behavior instead of failing at the boundary.

## Scope

### 1. Make `prepare_with_context(...)` the only public scenario-backed

preparation boundary

- Tighten `native/core/src/propagation/service.rs` so scenario-backed two-body,
N-body, CR3BP, and Hamiltonian requests enter native preparation only
through `PropagationRequest + Context -> PropagationService::prepare_with_context(...)`.
- Delete any public scenario-backed `prepare(request)` or public helper surface
that exists only to defer `Context` failure until deeper preparation.
- If a context-free helper must survive briefly during migration, keep it
private and explicitly limited to fully explicit numeric custom-model work.

### 2. Make environment-dependent maneuver/event semantics fail without prepared context

- Remove fallback behavior in `native/core/src/maneuvers/event_conditions.rs`
and related maneuver preparation code that invents a fixed frame origin or a
default gravitational parameter when no prepared environment is available.
- Reject body-origin frames, central-body frames, named-body event conditions,
SOI conditions, eclipse conditions, and equivalent trigger semantics that
require prepared environment data when no `Context` is present.
- Keep failure at the service or private-helper edge, not after partial runtime
materialization has already started.

### 3. Keep runtime materialization below the native propagation service

- Keep detector preparation, frame/body lookup, symbolic constant binding, and
runtime helper construction inside native preparation.
- Do not allow bindings or outer transport code to compensate for the deleted
public seam by prebuilding scenario-backed runtime helpers.
- Treat Hamiltonian as a first-class shared-propagation runtime family at the
service boundary rather than leaving it in the `custom-model helper` bucket.

### 4. Add regression coverage for the boundary

- Add tests proving scenario-backed propagation without `Context` fails before
runtime environment or trigger materialization begins.
- Add tests proving typed Hamiltonian requests use the shared propagation
boundary rather than a public helper-only preparation path.
- Add tests proving any surviving private explicit-model seam rejects
environment-dependent maneuver/event semantics instead of fabricating
defaults.

## Constraints

- Do not remove legitimate explicit numeric custom-model internals whose
semantics are fully contained in the provided model input.
- Do not redesign planning ownership in this session.
- Do not preserve a second public Hamiltonian execution stack.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "398600\\.4418" -- native/core/src/maneuvers/event_conditions.rs`
returns no matches.
- A native-core regression test proves scenario-backed propagation without
`Context` fails before runtime environment or trigger materialization begins.
- A native-core regression test proves typed Hamiltonian propagation enters
through `prepare_with_context(...)`.
- Any surviving context-free custom-model helper is private and rejects
environment-dependent maneuver/event semantics.

## Out of scope

- Planning-side prepared context ownership.
- Declarative scenario input cleanup.
- Maneuver runtime unification after `PreparedPropagation` exists.

