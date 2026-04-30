# Session 06 - Transfers Canonical Service Boundary Closure

## Goal

Close `transfers` to green by converging every service-backed transfer workflow
on the one canonical native transfer boundary and deleting all no-context,
binding-owned, Python-owned, CR3BP-flattened, and result-shape compatibility
paths.

This session implements
[definitions.md Definition 11](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
and addresses
[migration.md G5](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the transfer-specific findings from the component audit.

## Preconditions

- [00-scenario-declarative-boundary-and-typed-transport-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/00-scenario-declarative-boundary-and-typed-transport-closure.md)
  is complete.
- [02-context-mandatory-runtime-entry-and-no-context-surface-deletion.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/02-context-mandatory-runtime-entry-and-no-context-surface-deletion.md)
  is complete.
- [02-trajectory-layout-contract-and-consumer-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/02-trajectory-layout-contract-and-consumer-closure.md)
  is complete.
- [03-propagation-single-pipeline-and-response-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/03-propagation-single-pipeline-and-response-closure.md)
  is complete.

## Current-Branch State

- `TransferService` still exposes or depends on legacy no-context and
  raw named-body/epoch service request shapes.
- Python and bindings still infer central bodies, assemble ephemerides, and
  keep parts of Lambert, porkchop, MGA, sequence search, and reporting outside
  native core.
- Transfer-local manifold/trajectory adapters still unpack canonical
  `Trajectory` with raw flat-buffer semantics, and ownership of that cleanup is
  currently ambiguous across the pack.
- Service-backed transfer results are not yet fully closed over canonical
  `Trajectory` / `SpacecraftState` / typed strategy result ownership.

## Scope

### 1. Collapse all service-backed transfer entry onto the canonical native boundary

- Make `TransferService::prepare_with_context(request, ctx) -> PreparedTransfer
  -> TransferService::run(prepared)` the only public application-service
  boundary for transfer work.
- Remove public no-context `TransferService` prepare/run entrypoints and
  migrate all in-scope callers.
- Route every supported named-body-, epoch-, scenario-, history-, and
  CR3BP-backed transfer workflow through the canonical boundary.
- Own heteroclinic connection execution and final connection result shape on
  `TransferService` whenever the workflow is transfer execution.

### 2. Canonicalize transfer request inputs and delete raw strategy bags

- Replace public service-backed request shapes that are still raw
  named-body/epoch/central-body fragments with validated typed inputs over
  canonical `ScenarioSpec`, `Context`, `SpacecraftState`, `Trajectory`, and
  typed CR3BP products.
- Delete Python/binding-owned central-body inference, body-state lookup,
  ephemeris-table assembly, and emergency fallback state-provider behavior for
  supported transfer workflows.
- Keep direct explicit numeric domain utilities only where every runtime fact is
  already numeric and explicit.

### 3. Close result ownership

- Make service-backed `TransferResult` fully discriminated and typed so
  adapters never probe optional payload bags to discover strategy or artifact
  shape.
- Ensure any bounded propagated history in service-backed transfer results is
  owned by canonical `Trajectory`, and any point state is owned by canonical
  `SpacecraftState`.
- Migrate transfer-local trajectory consumers, including manifold-connection
  adapters and validators, onto layout-aware typed queries or explicit native
  projection helpers so supported transfer boundaries do not read
  `Trajectory.states_flat()` or raw knot prefixes directly.
- Remove raw vector/sample/point-bag public result seams for service-backed
  workflows.
- Make heteroclinic final results `TransferResult` only; CR3BP may provide
  typed manifold/system inputs, but not a parallel final connection result
  contract.

### 4. Delete parallel wrapper/orchestration surfaces and prove closure

- Remove binding-layer deep-module orchestration, explicit-MGA application
  helpers, Python transfer-side ephemeris reconstruction, and any parallel
  reporting surface that survives only because native results are incomplete.
- Remove transfer-local helper seams that keep a parallel trajectory schema or
  raw-history adapter alive beside canonical `Trajectory`.
- Update native, binding, and Python tests so the supported transfer surface is
  only the canonical service boundary plus fully explicit numeric domain
  utilities.
- Add regression coverage proving no supported transfer workflow re-enters
  Python/runtime lookup once native execution begins.

## Constraints

- Do not preserve no-context transfer service entrypoints, raw named-body/epoch
  service request bags, result option bags, raw state/sample/point public
  result shapes, or binding-owned orchestration under new names.
- Do not weaken scenario, context, trajectory, or CR3BP canonical contracts to
  keep transfer legacy callers alive.
- Do not keep public compatibility wrappers for explicit MGA or plotting paths
  if they still depend on runtime world lookup or adapter-owned result
  reconstruction.

## Acceptance Criteria

- `cargo test -p native-core --lib` passes.
- `cargo test -p native-python --lib` passes.
- `pytest python/tests/api/test_transfers.py -q` passes.
- Native-core/native-python tests prove every supported transfer API that names
  bodies, epochs, histories, scenarios, or CR3BP products routes through
  `TransferService::prepare_with_context(...)` and `TransferService::run(...)`.
- No public no-context `TransferService` path remains.
- No supported Python/binding transfer path performs central-body inference,
  body-state lookup, ephemeris-table assembly, or transfer orchestration
  outside native core.
- Service-backed transfer results are fully typed, and canonical history/state
  artifacts are exposed as `Trajectory` / `SpacecraftState` rather than raw
  vector/sample/point bags.
- `git grep -n "states_flat\\(" -- native/core/src/transfers native/python/src/bindings/transfers.rs python/leibniz/api/transfers.py`
  returns no matches in production code that consumes canonical transfer
  histories on supported service-backed paths.
- `git grep -nE "body_states_batch|get_body_state|ephemeris_table|_resolve_central_body|body_state\\(" -- python/leibniz/api/transfers.py native/python/src/bindings/transfers.rs native/python/src/bindings/cr3bp.rs`
  returns no matches on supported transfer paths. Pure-numeric explicit
  Lambert / flyby / Tisserand / MGA utilities that never touch symbolic world
  data are not in scope.
- `git grep -nE "import .*transfers\\.(lambert|mga|porkchop|flyby|tisserand|manifold)" -- python/leibniz/api/transfers.py native/python/src/bindings/transfers.rs`
  returns no matches for binding-owned deep-module orchestration; the Python
  façade and PyO3 bindings dispatch to one `TransferService` boundary or to
  the explicit-numeric utility surface, not to internal native helper graphs.

## Out Of Scope

- Pure explicit numeric Lambert, flyby, Tisserand, or MGA utilities when every
  runtime fact is already numeric and explicit.
- New low-thrust or optimal-control architecture.
