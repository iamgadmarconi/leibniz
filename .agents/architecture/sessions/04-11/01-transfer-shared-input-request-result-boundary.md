# Session 01 - Transfer Shared-Input Request And Result Boundary

## Goal

Refactor transfer orchestration away from raw named-body/epoch strategy bags
toward canonical shared inputs and typed per-strategy results. This session
implements
[definitions.md Definition 5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
and addresses
[migration.md G5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md).

## Preconditions

- Sessions 00 are complete.

## Current-Branch State

- `TransferService` is real, but canonical request shapes are still dominated
  by named-body/epoch strategy payloads.
- There is still no first-class transfer request path over shared
  `ScenarioSpec` / `SpacecraftState` / `Trajectory` inputs apart from manifold
  connections.
- `TransferResult` is still an option bag.

## Scope

### 1. Introduce canonical shared-input transfer requests

- Start with Lambert and MGA.
- Define transfer request shapes that can consume canonical shared inputs
  instead of only raw body-name/epoch bags where context/history is required.
- Preserve direct explicit numeric solver calls only when every runtime fact is
  already numeric and explicit.

### 2. Tighten `TransferResult`

- Replace optional-artifact bag semantics with typed per-strategy result
  surfaces or equivalent typed result discrimination.
- Remove the need for adapters to probe result `Option`s to discover which
  strategy ran.

### 3. Keep explicit numeric utilities direct

- Do not force direct Lambert/porkchop/flyby/Tisserand numeric utilities
  through the application boundary when all inputs are already explicit.
- Make the split between explicit numeric utilities and application-service
  orchestration obvious by code shape.

### 4. Add regression coverage

- Add tests for a context/history-backed Lambert or MGA workflow entering
  through `TransferService`.
- Add tests proving explicit numeric Lambert still remains a direct utility.
- Add tests proving result typing no longer depends on optional payload bags.

## Constraints

- Do not preserve raw named-body/epoch request bags as the accepted canonical
  shape for context-/history-backed workflows.
- Do not redesign CR3BP service entry in this session.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- Native-core tests prove at least one shared-input transfer workflow goes
  through `TransferService`.
- Native-core or native-python tests prove explicit numeric Lambert remains a
  direct utility path.
- Bindings no longer need to inspect optional result payload bags to discover
  which transfer strategy produced the result.

## Out Of Scope

- Payload/instrument transport.
- Flyby-specific `py.detach` cleanup except where required by the new transfer
  boundary.
