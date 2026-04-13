# 04-12 Final Architecture Definitions

This document freezes the final closure rules for the architecture pack that
must take every component from `yellow` to `green`.

04-12 is not a redesign round. The target architecture already exists in the
branch. 04-12 is the deletion-biased convergence round that removes the last
legacy paths, alternate seams, and adapter-owned semantics.

## Scope

- This file is derived from the current branch, the latest component audits,
  the component docs under
  [components](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/components),
  and
  [rules.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/rules.md).
- The motivating current-state gaps are summarized in
  [migration.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md).
- 04-12 is green-only. If a session touches a legacy path, parallel runtime,
  wrapper-owned schema, compatibility field, or helper seam, it must migrate
  callers and delete that path in the same change.

## Remaining Green Blockers

The current branch is still blocked from full green for seven broad reasons:

1. canonical native contracts are still structurally porous
2. `Context + ResolvedEnvironment` is not yet the only runtime-world boundary
3. alternate execution/preparation seams still survive
4. canonical history and maneuver fidelity are still not universal
5. transfer and CR3BP service boundaries are still fragmented
6. Python/PyO3 still own semantics that belong to native core
7. repo-level auxiliary modules and facades are not yet fully attributed to
   component ownership and closure evidence

## Definition 1: Canonical Native Contracts Are Closed Over Validated Construction

The architecture-facing native contracts are closed value objects or validated
requests. Public callers do not mutate raw fields, rely on canonical
`Option<_>` placeholders, or depend on adapter-side inference to complete the
object.

This applies at minimum to:

- `ScenarioSpec`
- `Spacecraft`
- `SpacecraftState`
- `PropagationRequest`
- `Trajectory`
- canonical service-backed `TransferRequest`

### Required Rules

- no public mutable field bags for the canonical objects above
- no public post-construction mutation paths that bypass revalidation
- no canonical request shape with nullable placeholders for required inputs
- Python/PyO3 transport must carry explicit semantics instead of inferring
  missing layout, time, frame, or family meaning

### Disallowed Shapes

- public field mutation as the accepted invariant path
- canonical public `Option<_>` placeholders for required request members
- adapter-owned default inference of canonical semantics

## Definition 2: `ScenarioSpec` Is Purely Declarative And Fully Typed

`ScenarioSpec` is the only canonical declarative world model for symbolic
service-backed workflows.

### Required Rules

- scenario perturbation transport is fully typed end to end
- scenario transport does not use `PyAny`, alias fields, or compatibility-era
  shape guessing
- scenario perturbation declarations carry shared world-model choices only
- runtime sourcing, provider policy, central-body inference, and backend
  defaults live below native preparation, not on `ScenarioSpec`
- service-backed symbolic workflows that need a world model consume
  `ScenarioSpec` or a canonical request embedding it

### Disallowed Shapes

- `PyAny` perturbation transport
- `nbody_epoch` aliasing or equivalent compatibility field bags
- raw body/epoch fragments as the canonical replacement for a scenario-backed
  world model
- runtime-bearing atmosphere/weather/provider policy on scenario declarations

## Definition 3: `ResolvedEnvironment` Is The Only Complete Runtime World

`ResolvedEnvironment` is the only accepted runtime materialization of symbolic
world data.

### Required Rules

- any scenario-backed symbolic workflow that needs runtime world facts consumes
  `ResolvedEnvironment` or a private projection derived directly from it
- resolution returns only complete environments
- if a body, frame, provider, or constant is addressable by canonical runtime
  code, it is already materialized or resolution fails immediately
- planning, access, coverage, transfers, and propagation do not keep parallel
  reduced world models once symbolic resolution is involved

### Disallowed Shapes

- `ResolvedEnvironment::unresolved()`
- synthetic, partial, or side-car runtime-world carriers
- late completeness failures in downstream consumers
- fabricated defaults such as `0.0` standing in for missing resolved data

## Definition 4: `Context` Is Mandatory For Public Symbolic Service Boundaries

`Context` is the explicit runtime dependency for every public service-backed
workflow that resolves symbolic bodies, frames, ephemerides, or central-body
semantics.

### Required Rules

- public symbolic propagation, planning, transfers, access, coverage, and any
  runtime-resolving CR3BP surface take `Context`
- runtime lookup and inference happen through `Context -> ResolvedEnvironment`
  in native core
- fully explicit numeric utilities remain separate and obviously non-service

### Disallowed Shapes

- public no-context service execution for symbolic workflows
- Python/binding-owned central-body inference, body-state lookup, or runtime
  ephemeris assembly for supported service behavior

## Definition 5: There Is One Typed Dynamics And Propagation Pipeline

Every supported dynamics family executes through one typed, registry-owned,
context-backed preparation pipeline.

### Required Rules

- supported families are first-class only through canonical typed dynamics
  preparation
- all first-class families are authored through `TypedDynamics` and erased
  through the canonical typed-to-erased runtime path
- supported scenario-backed propagation enters through
  `PropagationRequest + Context -> prepare_with_context(...) -> run(...)`
- batch and single-item propagation use the same canonical preparation and
  result pipeline
- maneuver-compatible families lower maneuvers only through canonical prepared
  propagation

### Disallowed Shapes

- `ModelSpec::Custom` as a first-class supported public family
- `prepare_custom_model(...)`
- `propagate_stm(...)`, `compute_stm(...)`, or equivalent parallel helper
  execution seams
- direct `DynamicsModel` authoring for first-class families
- family carve-outs that survive only because alternate seams still exist
- tuple-shaped canonical request transport

## Definition 6: `Trajectory` Is The Only Canonical Propagated History

`Trajectory` is the validated, layout-governed propagated history object.
`StateLayout` governs semantics for all canonical consumers.

### Required Rules

- `Trajectory` construction enforces its semantic invariants
- canonical public queries are typed point queries or explicit projection
  helpers
- all canonical consumers branch on layout-aware semantics, not raw prefixes or
  `dim` guessing
- canonical history/result ownership stays on `Trajectory`, not wrapper-owned
  schema bags

### Disallowed Shapes

- public `interpolate_at(...)`
- raw-row or raw-prefix consumption as accepted cross-component behavior
- direct `states_flat`/knot prefix slicing outside trajectory-owning code
- wrapper-owned canonical history schema

## Definition 7: Hamiltonian Uses A Dedicated Canonical State Family

Hamiltonian is a first-class dynamics family, but it does not reuse
translational point-state semantics.

### Required Rules

- public Hamiltonian authoring and transport use an explicit dedicated state
  family with ordered coordinates `q1`, `q2`, `q3`, `p1`, `p2`, `p3`
- the shared state and trajectory taxonomy includes a dedicated Hamiltonian
  layout identifier for this family
- typed point-state materialization preserves Hamiltonian coordinates as
  Hamiltonian coordinates, not translational aliases
- translational projection, frame-conversion, dimensionalization, and
  perturbation helpers reject the Hamiltonian family unless they are explicitly
  Hamiltonian-aware
- Hamiltonian request/result metadata are truthful and do not fabricate
  physical body-origin semantics where Leibniz does not have them
- Hamiltonian participates in the same canonical context-backed propagation and
  batch boundary as other first-class families

### Disallowed Shapes

- `[q,p]` entering the public boundary through translational
  `position` / `velocity` aliasing
- fabricated `Sun`, `"unknown"`, or equivalent physical-origin fallbacks on
  Hamiltonian requests or histories
- Hamiltonian-only helper execution seams

## Definition 8: CR3BP Uses Typed Native Service Boundaries End To End

CR3BP is a first-class native service/domain family with one typed public
boundary.

### Required Rules

- `Cr3bpDynamicSystem` is first-class end to end
- public CR3BP system meaning is not split across raw `mu`, body-name pairs, or
  adapter inference
- corrected initial conditions, families, manifolds, and heteroclinic
  workflows use typed native request/result boundaries
- CR3BP owns system, family, manifold, and other CR3BP-native products
- any heteroclinic or connection execution that is transfer execution is owned
  by `TransferService`, and its final result shape is `TransferResult`
- propagated arcs and point-state artifacts are carried by canonical
  `Trajectory`, `SpacecraftState`, `TransferResult`, or typed CR3BP-native
  pre-transfer products

### Disallowed Shapes

- deep helper orchestration as a supported public boundary
- collapsing distinct source/target manifold requests into one config
- raw sample bags as canonical public CR3BP results

## Definition 9: Planning And Objectives Use Resolved Runtime State And Canonical Propagation

Planning and objective services are native-owned application boundaries that
run on resolved runtime world data and canonical propagation semantics.

### Required Rules

- `PlanningService` and objective problems consume `ResolvedEnvironment` for
  runtime world facts
- planning does not degrade supported model families to narrower fallback
  dynamics during canonical execution
- planning preparation does not replay or re-enter propagation to reconstruct
  canonical runtime state when the same information should already be available
  through resolved preparation
- Python `Planner` is a thin facade over native planning requests and results

### Disallowed Shapes

- direct planning-side body or constant lookup outside resolved environment
- family downgrades such as CR3BP or N-body planning executing through
  `TwoBody` fallback behavior
- canonical planning behavior recreated through propagation replay loops
- Python-owned planning semantics beyond thin request/result adaptation

## Definition 10: `ManeuverPlan` And Native Reports Are Command-Centric And Canonical

`ManeuverPlan`, `PlanningResult`, and `ManeuverExecutionReport` are the only
canonical maneuver execution/report surfaces.

### Required Rules

- command-centric plan/report semantics are preserved end to end
- supported public maneuver execution lowers only through canonical prepared
  propagation
- unsupported family+plan combinations fail at the canonical request boundary
- any surviving maneuver summaries are explicitly secondary derived views

### Disallowed Shapes

- burn-centric compatibility fields driving canonical semantics
- `resolved_maneuver_epochs` as a canonical public result contract
- partial helper runtimes that support only subsets of command kinds, triggers,
  or frame origins

## Definition 11: `TransferService` Consumes Canonical Shared Inputs And Returns Typed Results

`TransferService` is the only public application boundary for any transfer
workflow that depends on symbolic world data, context, histories, or CR3BP
products.

### Required Rules

- service-backed transfer requests are validated typed inputs over canonical
  shared contracts such as `ScenarioSpec`, `Context`, `SpacecraftState`,
  `Trajectory`, and typed CR3BP products
- `PreparedTransfer` is the only prepared transfer runtime boundary
- service-backed `TransferResult` is discriminated and typed
- any bounded propagated history in transfer results is `Trajectory`
- any point-state artifact in transfer results is `SpacecraftState`

### Disallowed Shapes

- public no-context transfer service execution
- raw named-body/epoch/central-body bags as canonical service contracts
- adapter-owned central-body inference or ephemeris assembly
- option-bag result discovery
- raw vector/sample/point bags as canonical public service results

## Definition 12: Python And PyO3 Are Transport And Presentation Layers Only

Python and PyO3 remain ergonomic, but they do not own runtime policy,
canonical schema, request completion, or result meaning.

### Required Rules

- wrappers delegate canonical schema and result ownership to native core
- bindings transport typed values into native contracts
- convenience builders remain thin and do not change native meaning
- any presentation-only derived view is clearly secondary to the canonical
  native surface

### Disallowed Shapes

- wrapper-owned canonical request/result/history schema
- runtime policy such as clamping, error reclassification, or semantic
  reconstruction before or after native execution
- adapter-owned request completion or workflow orchestration once native
  contracts already exist

## Definition 13: Component Architecture Docs Must Match The Final Code

The component docs under `.agents/architecture/components/` are part of the
final architecture artifact for 04-12.

### Required Rules

- once code closure lands, each component doc's current-state and target-state
  prose reflects the final code accurately
- deleted seams and legacy public paths are not described as live current
  architecture
- cross-file contracts in the component docs match the final native ownership
  boundaries

### Disallowed Shapes

- stale current-branch prose that still describes deleted seams as active
- component docs that preserve compatibility-era architecture after code closure

## Definition 14: Auxiliary Modules And Facades Must Have Explicit Component Ownership

The 11 component docs are the architecture index, but the live closure surface
also includes auxiliary modules, bindings, facades, result wrappers, and tests
outside those filenames. 04-12 is only complete when every architecture-owned
auxiliary file is explicitly attributed to a component closure surface and to
the session(s) that closed it.

### Required Rules

- any architecture-facing auxiliary module outside
  `.agents/architecture/components/*.md` is either assigned to one of the 11
  components or explicitly recorded as a fully numeric utility outside the
  service-backed closure set
- code-bearing sessions treat owned public facades, binding DTOs, result
  wrappers, helper modules, and regression tests as part of the closure surface
  when those files still carry canonical semantics or legacy seams
- session text and acceptance criteria name non-obvious auxiliary files when
  those files are part of the live closure set
- the final audit records a module-to-component closure matrix or equivalent
  appendix so repo-level closure is evidenced, not assumed

### Disallowed Shapes

- orphan public facades or bindings that escape closure because they live in
  helper or API files instead of component-named modules
- discovering closure-relevant auxiliary modules only during the final doc pass
- leaving adapter-owned runtime creation, lookup, or schema seams in auxiliary
  files while the owning component is declared `green`

## Explicit Non-Goals

04-12 does not authorize:

- a second public propagation stack
- a second public transfer stack
- preserving legacy seams under new names
- wrapper-owned canonical peers to `Trajectory`, `ManeuverPlan`,
  `PropagationResponse`, or `TransferResult`

## Session Authoring Implications

04-12 session files must treat these definitions as frozen.

That means:

- foundational sessions close native contracts before later sessions depend on
  them
- later sessions migrate callers and delete seams in the same change
- code-bearing sessions name the auxiliary modules and facades that belong to
  their closure surface whenever those files still carry live public semantics
- no session may preserve a touched legacy path as accepted architecture
- Session 08 verifies repo-level ownership completeness; it does not discover
  the closure set for the first time

## Net

04-12 is complete only when:

- every component audit is `green`
- no public legacy path survives
- no alternate runtime pipeline survives
- no adapter-owned canonical semantics survive
- no architecture-owned auxiliary module or facade remains unassigned to a
  component closure surface
- component docs describe the final code truthfully
