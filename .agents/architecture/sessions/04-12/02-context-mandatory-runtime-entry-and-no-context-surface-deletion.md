# Session 02 - Context Mandatory Runtime Entry And No-Context Surface Deletion

## Goal

Close `context` to green by making `Context` the mandatory explicit runtime
dependency for every public service-backed workflow that resolves symbolic
world data, and by deleting all no-context public execution surfaces.

This session implements
[definitions.md Definition 4](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
and addresses
[migration.md G2](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the context-specific findings from the component audit.

## Preconditions

- [00-scenario-declarative-boundary-and-typed-transport-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/00-scenario-declarative-boundary-and-typed-transport-closure.md)
  is complete.
- [01-environment-unified-runtime-world-and-no-unresolved-seams.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/01-environment-unified-runtime-world-and-no-unresolved-seams.md)
  is complete.

## Current-Branch State

- Propagation is context-backed, but transfer service still exposes public
  no-context preparation/execution surfaces.
- Some symbolic runtime lookup and inference still happen in Python or in
  service-layer code outside the canonical context-owned boundary.
- Public Python/binding access, coverage, and ground-track helpers still keep
  hidden context creation or binding-side runtime preparation paths alive.
- Binding-side vector/frame helpers still assemble frame bundles directly on
  supported symbolic workflow paths instead of entering through the canonical
  native context/resolution boundary.
- The public architecture is still inconsistent about which workflows require
  `Context`.

## Scope

### 1. Delete public no-context service entrypoints

- Remove public no-context `prepare` / `run` APIs for symbolic transfer
  workflows and any equivalent service-backed symbolic entrypoints.
- Migrate all in-repo callers to context-taking boundaries or to explicit
  numeric utilities when the workflow is truly fully explicit.
- Remove public Python helpers for symbolic access/coverage/ground-track
  workflows that manufacture their own runtime context instead of requiring the
  caller to supply one.
- Treat `python/leibniz/api/coverage.py`,
  `native/python/src/bindings/groundtrack.rs`, and
  `native/python/src/bindings/vectors.rs` as part of the context-closure
  surface for supported symbolic coverage/ground-track/frame workflows.
- Do not preserve deprecated wrappers or pass-through stubs.

### 2. Make `Context` the universal public runtime boundary

- Require public service-backed propagation, planning, transfers, access, and
  coverage workflows that resolve symbolic world data to enter through
  context-backed APIs.
- Require public Python/PyO3 access, coverage, and ground-track facades to
  accept and forward caller-owned `Context` whenever they enter symbolic
  runtime lookup or service-backed execution.
- Keep body lookup, central-body inference, frame lookup, and shared runtime
  preparation behind `Context -> ResolvedEnvironment`.

### 3. Remove adapter- and service-layer runtime inference

- Delete Python transfer central-body inference and any equivalent adapter-owned
  runtime lookup logic.
- Remove service-layer direct registry/body-resolution paths that duplicate the
  context-owned execution boundary.
- Remove binding-side frame-bundle, ephemeris, or equivalent runtime-world
  assembly on supported access/coverage/ground-track workflow paths when those
  workflows should instead enter the canonical native context/resolution
  boundary.
- Keep fully explicit numeric utilities separate and obviously non-service.

### 4. Add regression coverage

- Add tests proving symbolic transfer/service workflows require `Context`.
- Add tests proving Python no longer owns central-body inference for service-
  backed symbolic workflows.
- Add native-python/Python tests proving supported coverage and ground-track
  helpers require caller-supplied `Context` and no longer create hidden runtime
  context instances.
- Add tests proving explicit numeric utilities remain usable without `Context`.

## Constraints

- Do not preserve deprecated no-context wrappers or compatibility shims.
- Do not force fully explicit numeric utilities through `Context`.
- Do not reintroduce Python- or binding-owned runtime lookup helpers to replace
  the deleted service surfaces.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "pub fn prepare(request: TransferRequest)" -- native/core/src/transfers/service.rs`
  returns no matches.
- `git grep -n "pub fn run(request: TransferRequest)" -- native/core/src/transfers/service.rs`
  returns no matches.
- `git grep -n "_resolve_central_body" -- python/leibniz/api/transfers.py`
  returns no matches.
- No public no-context entrypoint survives on access or coverage service
  boundaries for symbolic workflows. Verify with:
  `git grep -n "pub fn compute\b" -- native/core/src/access/service.rs` and
  `git grep -n "pub fn ground_track\b" -- native/core/src/coverage/service.rs`
  confirming every public symbolic entrypoint takes `&Context` or an equivalent
  context-backed parameter.
- `git grep -n "self\\._ctx = Context\\(\\)" -- python/leibniz/api/coverage.py`
  returns no matches on supported symbolic workflow paths.
- `git grep -n "build_frame_bundle" -- native/python/src/bindings/groundtrack.rs native/python/src/bindings/vectors.rs`
  returns no matches on supported public symbolic workflow paths.
- Native-core or native-python tests prove public symbolic service workflows now
  require `Context`.

## Out Of Scope

- Transfer result typing and visualization cleanup beyond deletion of runtime
  lookup ownership.
- Unrelated Python convenience helpers that do not participate in execution.
