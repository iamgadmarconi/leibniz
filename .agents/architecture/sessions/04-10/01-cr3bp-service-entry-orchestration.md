# Session 01 - CR3BP Service Entry and Orchestration

## Goal

Move supported CR3BP public workflows onto native CR3BP services and the shared
propagation boundary, so bindings stop owning orchestration for seeds,
corrections, and propagation. This session implements the service-entry and
native-workflow parts of
[definitions.md Definition 7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes the orchestration half of
[migration.md G8](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-context-required-propagation-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-context-required-propagation-boundary.md)
  - [00-declarative-scenario-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-declarative-scenario-boundary.md)
  are complete.

## Current-Branch State

- CR3BP bindings still call deep helper graphs directly for seeds, manifold
  generation, and correction runtimes.
- Supported CR3BP propagation still uses `prepare_custom_model(...)` rather
  than the shared propagation boundary.
- The dedicated CR3BP architecture doc is already specific, but the public flow
  still bypasses it.

## Scope

### 1. Route supported CR3BP propagation through the shared propagation
boundary

- Replace binding-side CR3BP propagation entrypoints that call
  `prepare_custom_model(...)` with typed `PropagationRequest + Context`
  construction and shared propagation service execution.
- Keep scenario-backed CR3BP execution subject to the same boundary rules as
  other runtime families.
- Do not preserve a CR3BP-only propagation stack beside the shared service.

### 2. Introduce or finish native CR3BP workflow services for analysis work

- Move seed generation, periodic-orbit correction, continuation, center
  manifold mapping, and similar supported CR3BP workflows behind typed native
  CR3BP request/result boundaries in core.
- Keep specialized CR3BP domain results where they are not propagated-history
  envelopes.
- Remove binding orchestration graphs that directly wire deep helper functions
  together as the supported public path.

### 3. Keep bindings transport-only

- Update `native/python/src/bindings/cr3bp.rs` so bindings only parse inputs,
  call canonical native services, and convert results.
- Do not leave binding-owned preparation of runtime helpers or service-like
  orchestration as a permanent compatibility layer.
- Keep any migration-only adapter narrow, one-way, and deletion-oriented.

### 4. Add regression coverage for CR3BP service entry

- Add tests proving supported CR3BP propagation uses the shared propagation
  service boundary.
- Add tests proving at least one supported analysis workflow enters through a
  native CR3BP service/request/result path.
- Add tests proving binding code is transport-only for supported CR3BP
  workflows.

## Constraints

- Do not finish canonical CR3BP history-carrier convergence in this session.
- Do not preserve `prepare_custom_model(...)` as a supported CR3BP public
  boundary.
- Do not redesign non-CR3BP transfer workflows here.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "prepare_custom_model" -- native/python/src/bindings/cr3bp.rs`
  returns no matches.
- `git grep -n "generate_manifold\\|prepare_center_manifold_runtime" -- native/python/src/bindings/cr3bp.rs`
  returns no matches.
- Native-core and native-python tests prove one supported CR3BP propagation
  path uses the shared propagation boundary.
- Native-core and native-python tests prove one supported CR3BP analysis path
  uses a typed native CR3BP service boundary rather than binding-owned
  orchestration.

## Out of scope

- CR3BP bounded-history convergence onto canonical `Trajectory`.
- CR3BP overlay scaling cleanup.
- General Python result-wrapper deletion.
