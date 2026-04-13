# Session 01 - Transfer Prepared Service Boundary

## Goal

Make `TransferService` the real application boundary for any transfer workflow
that depends on bodies, epochs, `ScenarioSpec`, `Context`, histories, planning
products, or CR3BP-produced products. This session implements the transfer
rules in
[definitions.md Definition 7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes
[migration.md G7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-context-required-propagation-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-context-required-propagation-boundary.md)
  - [00-declarative-scenario-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-declarative-scenario-boundary.md)
  are complete.

## Current-Branch State

- `TransferRequest`, `PreparedTransfer`, and `TransferService` exist, but most
  body-name-, epoch-, context-, and history-backed workflows still bypass them.
- Transfer bindings still assemble runtime state directly, including Python
  `get_body_state()` fallback and binding-side provider objects.
- Explicit numeric solver utilities already exist, which sharpens the missing
  split between domain utilities and application-service work.

## Scope

### 1. Turn `TransferRequest -> PreparedTransfer -> TransferService ->
TransferResult` into the canonical application boundary

- Expand `native/core/src/transfers/request.rs`,
  `native/core/src/transfers/service.rs`, and
  `native/core/src/transfers/registry.rs` so supported body-name-, epoch-,
  context-, history-, planning-, and CR3BP-backed workflows have typed native
  request variants and prepared runtime assembly below the service edge.
- Keep explicit numeric Lambert, porkchop, flyby, and Tisserand solver calls as
  direct domain utilities only when every runtime fact is already numeric and
  explicit.
- Do not preserve pass-through request wrappers as the accepted steady state.

### 2. Move transfer runtime assembly out of bindings

- Update `native/python/src/bindings/transfers.rs` so bindings transport typed
  inputs into the transfer service instead of constructing runtime providers,
  ephemeris tables, or history-backed workflow state themselves.
- Remove binding-owned central-body inference, `get_body_state()` fallback, and
  equivalent history/body lookup from supported transfer paths.
- Keep bindings responsible only for DTO extraction, error translation, and
  result wrapping.

### 3. Keep explicit numeric utilities direct and clearly separated

- Preserve direct-domain solver paths only where all inputs are already
  explicit numeric values and no scenario/context/history lookup is required.
- Do not route explicit numeric utilities through `TransferService` merely for
  consistency if that would blur the frozen domain-vs-application split.
- Make the split obvious in code structure and public entrypoints so session
  authors do not recreate binding-owned application logic.

### 4. Add regression coverage for the canonical transfer boundary

- Add native-core and native-python tests for at least one named-body or
  history-backed workflow going through `TransferService`.
- Add tests proving explicit numeric Lambert or porkchop utilities remain
  direct domain calls when all inputs are already numeric.
- Add tests proving binding fallback state lookup does not survive on canonical
  transfer paths.

## Constraints

- Do not redesign explicit numeric solver internals.
- Do not invent a transfer-specific wrapper family that excuses binding-owned
  orchestration.
- Do not move CR3BP history-carrier cleanup into this session beyond what is
  required for the transfer request boundary.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "get_body_state" -- native/python/src/bindings/transfers.rs`
  returns no matches.
- `git grep -n "BodyEphemerisTable\\|SharedStateProvider\\|MgaStateProvider" -- native/python/src/bindings/transfers.rs`
  returns no matches.
- Native-core and native-python tests prove a context- or history-backed
  transfer workflow enters through `TransferService`.
- Native-core and native-python tests prove explicit numeric solver utilities
  remain direct domain calls when all inputs are explicit.

## Out of scope

- CR3BP manifold history-carrier convergence.
- Python result-envelope cleanup outside transfer-specific surfaces.
- General transport-helper naming cleanup.
