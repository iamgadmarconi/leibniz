# Session 00 - Context-Required Scenario Preparation

## Goal

Make `Context` the only public scenario-backed preparation input for
propagation, and reduce any surviving context-free path to a narrow private
custom-model helper with explicit semantic limits. This session implements
[definitions.md Definition 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and
[Definition 1A](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
and closes the propagation-side service-boundary drift in
[migration.md G1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- `PropagationService::prepare(request)` still coexists beside the canonical
context-backed path for scenario-backed work.
- Scenario-backed validation still rejects missing `Context` only after
preparation has already entered the runtime-materialization flow.
- Context-free custom-model maneuver preparation still admits trigger semantics
that silently fall back to fixed-origin or default-`mu` behavior.

## Scope

### 1. Make `Context` mandatory at the scenario-backed propagation boundary

- Tighten the public `PropagationService` surface so scenario-backed two-body,
CR3BP, and N-body requests reach `PreparedPropagation` only through a
`Context`-requiring entrypoint.
- If a public no-context `prepare(...)` remains at all, its supported request
set must be explicitly limited to custom-model or already-resolved flows that
do not require runtime world lookup.
- Remove any public service path that allows scenario-backed preparation to
start without `Context` and fail only after entering deeper preparation.

### 2. Restrict context-free maneuver preparation to a private model-local seam

- Move any surviving no-context maneuver preparation behind a private helper
that is not a public or cross-service compatibility surface.
- Reject body-origin frames, central-body frames, named-body event conditions,
SOI conditions, eclipse conditions, and any trigger semantics that require
prepared environment data when no `Context` is available.
- Remove fallback behavior that invents fixed origins or default gravitational
parameters for unsupported context-free semantics.

### 3. Keep scenario-backed runtime materialization inside native preparation

- Keep detector/trigger preparation, environment-backed frame resolution, and
event-condition materialization below `PropagationService::prepare_with_context(...)`.
- Do not allow request constructors or outer transport seams to pre-bake
scenario-backed runtime helpers just to compensate for a missing `Context`.

### 4. Add regression coverage for the new boundary

- Add tests that prove scenario-backed `prepare(request)` without `Context`
fails at the service edge rather than drifting into partial runtime setup.
- Add tests that prove the remaining context-free custom-model seam rejects
environment-dependent trigger semantics instead of fabricating defaults.

## Constraints

- Do not remove legitimate no-context preparation for custom-model requests
whose semantics are fully model-local.
- Do not redesign planning ownership in this session; the planning-side
prepared boundary is covered separately.
- Do not introduce a new public scenario helper seam to replace the old one.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- A native-core regression test proves scenario-backed `PropagationService`
preparation without `Context` fails before runtime environment or trigger
materialization begins.
- A native-core regression test proves context-free custom-model maneuver
preparation rejects environment-dependent trigger semantics.
- The public scenario-backed propagation surface no longer offers a request-only
preparation path; `Context` is required at the service edge for
scenario-backed execution.

## Out of scope

- Planning-side prepared context ownership.
- Declarative scenario/request field cleanup.
- Maneuver runtime unification after `PreparedPropagation` exists.

