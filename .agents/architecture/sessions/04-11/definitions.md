# 04-11 Missing Architecture Definitions

This document freezes the remaining contracts that are still too
underspecified to hand off the next execution-only round safely after the
04-10 implementation wave.

The goal is not to restate the whole architecture. The goal is to lock the
remaining ownership and boundary rules that the latest component audits still
show as porous in code.

04-11 remains deletion-biased. Compatibility seams, facade-owned execution
policy, and alternate public contracts are migration debt, not accepted steady
state.

## Scope

- This file is derived from the current branch code and the component specs in
  [context.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/context.md),
  [cr3bp.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/cr3bp.md),
  [dynamics.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/dynamics.md),
  [environment.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/environment.md),
  [hamiltonian.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/hamiltonian.md),
  [maneuver.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/maneuver.md),
  [propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/propagation.md),
  [scenario.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/scenario.md),
  [spacecraft.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/spacecraft.md),
  [trajectory.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/trajectory.md),
  [transfers.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/transfers.md),
  and
  [rules.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/rules.md).
- The motivating current-state gaps are the deduplicated findings in
  [migration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md).
- This file defines only the missing contracts still needed for 04-11 session
  authoring.

## Local Gap Inventory

The current branch already has the broad target architecture:

- native core owns `Context`, `ResolvedEnvironment`, `PreparedPropagation`,
  `Trajectory`, and the main scenario-backed propagation path
- native core owns first-class CR3BP, transfer, and Hamiltonian domain/service
  packages
- the typed maneuver model is canonical in core
- typed state/history materialization is real for supported fixed layouts

The remaining unresolved areas are narrower:

1. validated value-object and canonical request boundaries are still porous
2. environment completeness and common scenario-preparation guarantees are not
   fully enforced
3. Hamiltonian is first-class in core but still missing typed transport and a
   fully aligned request/state contract
4. CR3BP public service entry and system transport are still fragmented
5. transfer service boundaries still operate on raw strategy-shaped inputs
   instead of canonical shared inputs/results
6. Python/binding adapter layers still lose or invent semantics for spacecraft,
   maneuvers, trajectories, and propagation policy

## Naming Decisions

These names are canonical for 04-11 session authoring:

- `ScenarioSpec`
- `Context`
- `ResolvedEnvironment`
- `PreparedPlanningContext`
- `PropagationRequest`
- `PreparedPropagation`
- `PropagationResponse`
- `BatchPropagationResponse`
- `Spacecraft`
- `SpacecraftState`
- `TimeTag`
- `FrameSpec`
- `Trajectory`
- `ManeuverPlan`
- `ManeuverExecutionReport`
- `TransferRequest`
- `PreparedTransfer`
- `TransferService`
- `TransferResult`
- `Cr3bpService`
- `Cr3bpSystemId`
- `Cr3bpSystemDescriptor`
- `Cr3bpDynamicSystem`
- `Cr3bpSystemRegistry`
- `PolynomialSystem`

These names or shapes are legacy or non-target seams:

- public nullable canonical request fields
- raw body-name/epoch strategy bags as the canonical transfer request surface
- binding-side deep CR3BP helper entrypoints as supported public boundaries
- wrapper-owned schemas for `Trajectory` or `PropagationResponse`
- Python-only payload/instrument ownership on `Spacecraft`

## Definition 1: Validated Value Objects And Non-Nullable Canonical Requests

### Definition

The canonical architecture-facing value objects and request objects are closed
over validated construction. Public callers should not be able to bypass
invariants by mutating raw fields or by relying on `Option<_>` placeholders in
the steady-state contract.

For 04-11, that rule applies at minimum to:

- `ScenarioSpec`
- `Spacecraft`
- `SpacecraftState`
- canonical `PropagationRequest`

### Required Rules

- `ScenarioSpec` is a real validated value object, not a bag of publicly
  writable fields
- the canonical scenario-backed `PropagationRequest` shape is non-nullable for
  `spacecraft`, `initial_state`, `scenario`, and `options`
- any internal migration glue may keep nullable or helper-only shapes only
  behind private boundaries that do not survive 04-11 as accepted steady state

### Disallowed Shapes

- publicly writable `ScenarioSpec` fields that bypass validation
- public `PropagationRequest` contracts that preserve nullable core fields as
  the accepted architecture
- facade-level APIs that rely on partially populated request objects to defer
  construction discipline

## Definition 2: Environment Completeness Is A Resolution-Time Invariant

### Definition

`Context::resolve_environment(...)` does not merely best-effort sample whatever
it can. Once it returns a `ResolvedEnvironment`, any body or resource that is
addressable by downstream canonical consumers must already be complete enough
for those consumers to use or resolution must fail immediately.

### Required Rules

- if a body appears in `body_order` or can be addressed by event/planning/core
  lookup paths, its required metadata/provider state must exist or resolution
  fails
- planning does not get a second reduced environment contract; it consumes
  `ResolvedEnvironment` directly
- common `ScenarioSpec + Context + span -> prepared runtime data` logic should
  converge on one internal preparation path reused across propagation,
  planning, transfers, access, and coverage where applicable

### Disallowed Shapes

- partially resolved environments that fail later only because a body was
  enumerable but not actually materialized
- planning-side duplicate full-environment resolution for the same scenario/span
- silent fallback from missing resolved metadata to `0.0` or other fabricated
  values in canonical runtime logic

## Definition 3: Hamiltonian Is First-Class In Core And Opaque At Shared State Boundaries

### Definition

Hamiltonian is a first-class native dynamics family, not a sibling of
`custom`-model convenience escape hatches. Its domain math stays in
`native/core::hamiltonian`, its runtime model stays in
`native/core::dynamics::hamiltonian`, and public runtime execution still enters
through the shared propagation service boundary.

Until Leibniz defines a dedicated Hamiltonian state family, Hamiltonian history
remains opaque at the shared state/history boundary.

### Required Rules

- typed Python/PyO3 transport must be able to express Hamiltonian dynamics
- scenario-backed Hamiltonian requests use the same public propagation boundary
  discipline as other first-class families
- Hamiltonian history is `Arbitrary` and generic typed point-query/frame
  helpers must reject it rather than translationalizing it
- Hamiltonian request validation must not depend on body-centric origin
  assumptions that are meaningless for canonical `[q,p]` state

### Disallowed Shapes

- a public helper execution path standing in for supported Hamiltonian runtime
  execution
- capability discovery that advertises Hamiltonian while the typed transport
  path cannot express it
- translational or body-centered semantics implied by default for Hamiltonian
  state/history

## Definition 4: CR3BP Public Entry Must Use Typed Native Service Boundaries

### Definition

CR3BP is a first-class domain and dynamics family, but its supported public
entrypoints still go through typed native service boundaries rather than
binding-owned orchestration.

### Required Rules

- public CR3BP initial-condition, family, manifold, and related analysis
  entrypoints go through native `Cr3bpService` or equivalent typed native
  workflow boundaries
- public CR3BP system transport converges on explicit native system DTOs/value
  objects rather than mixed `system_id` / raw `mu` / descriptor fragments
- CR3BP-specific conversion helpers may exist only as thin presentation helpers
  over canonical native results, not as parallel execution/state contracts

### Disallowed Shapes

- bindings calling deep helper graphs directly as supported public CR3BP entry
  boundaries
- fragmented public CR3BP request shapes that force adapters to infer system
  semantics/scales
- public CR3BP state/history contracts outside canonical `Trajectory` and
  `SpacecraftState`

## Definition 5: TransferService Must Consume Canonical Shared Inputs

### Definition

Explicit numeric transfer utilities may remain direct domain calls when every
runtime fact is already numeric and explicit. Everything else is application
service work and must converge on canonical shared inputs and typed
service-prepared boundaries.

### Required Rules

- context-/history-/scenario-/CR3BP-backed transfer workflows converge on
  `TransferRequest -> PreparedTransfer -> TransferService -> TransferResult`
- transfer request shapes should progressively move from raw body-name/epoch
  strategy bags toward canonical shared inputs such as `ScenarioSpec`,
  `SpacecraftState`, `Trajectory`, and CR3BP-native products
- `TransferResult` becomes typed enough that adapters are not forced to probe
  `Option` bags and guess which payload is present

### Disallowed Shapes

- adapter-owned transfer runtime assembly as accepted architecture
- canonical transfer requests shaped only as raw named-body/epoch field bags
- result surfaces that require wrapper logic to determine which strategy ran
  by checking optional payload bags

## Definition 6: Python/Binding Layers Must Preserve Native Semantics

### Definition

Python facades and bindings may remain ergonomic, but they do not get to own
execution policy, lose native semantics, or redefine canonical schemas.

### Required Rules

- `Spacecraft` transport carries payload/instrument specs end to end
- Python maneuver/report layers must not lose finite commands or fabricate
  vector semantics not present in core
- `Trajectory` serialization/schema should delegate to canonical native schema
  rather than a wrapper-owned parallel contract
- propagation facade policy such as diagnostics clamping and error
  reclassification belongs in core if it is part of canonical runtime behavior
- canonical typed knot-query surfaces exposed by core should be surfaced
  consistently at the binding layer

### Disallowed Shapes

- Python-only payload ownership
- wrapper-owned `Trajectory` schemas that rename or reshape canonical native
  fields without being explicitly secondary/presentation-only
- facade-owned execution policy that changes runtime behavior before the request
  reaches native services
- lossy maneuver report shaping that treats native `ManeuverPlan` or native
  reports as advisory rather than canonical

## Explicit Non-Goals

These definitions do not authorize:

- a second public propagation stack for CR3BP or Hamiltonian
- a public transfer wrapper family beside `TransferService`
- keeping public nullable request shapes as accepted architecture
- keeping environment completeness as a late-failure concern
- wrapper-owned schema contracts as peers to native `Trajectory` or
  `PropagationResponse`

## Session Authoring Implications

04-11 session files should treat these definitions as frozen.

That means:

- foundational sessions should harden value-object/request/environment
  invariants before adapter cleanup sessions depend on them
- domain-specific sessions for Hamiltonian, CR3BP, and transfers should align
  with the frozen native service boundaries above
- adapter/schema/parity sessions should remove semantics drift rather than
  invent new wrapper contracts

Session files may not redefine:

- who owns validated scenario/request construction
- what counts as a complete resolved environment
- who owns Hamiltonian, CR3BP, and transfer public boundaries
- where canonical history/result/schema ownership lives

## Net

04-11 is not another broad redesign round.

It is the value-object, service-boundary, and adapter-parity round:

- harden `ScenarioSpec` and `PropagationRequest`
- make environment completeness explicit
- expose Hamiltonian on the typed transport path
- unify CR3BP public entry around native services
- reshape transfers around canonical shared inputs/results
- remove the remaining Python/binding semantic drift in spacecraft, maneuver,
  trajectory, and propagation facades
