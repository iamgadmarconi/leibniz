# 04-10 Architecture Migration Findings

This document consolidates the 2026-04-10 audit set into one
current-branch delta for the 04-10 session pack.

It is not a replacement for the component specs. It is the deduplicated
gap inventory after rechecking the audit claims against the current branch,
the architecture source docs under
[components](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components),
and
[rules.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/rules.md).

For 04-10, this inventory is deletion-oriented. Legacy, compatibility,
fallback, and parallel seams should be migrated off and removed aggressively,
not normalized into a permanent dual-path architecture.

## Scope

- Static source inspection only.
- No numerical scenarios, benchmark runs, or end-to-end mission scripts were
executed for this synthesis.
- Audit wording was treated as input, not authority. Where audit prose and
current code disagreed, code/spec evidence won.
- This document focuses on current-branch architectural drift, not speculative
future redesigns.

## Executive Summary

- The branch is materially closer to target than the raw 9-audit stack implies.
`Context::resolve_environment(...)`, `ResolvedEnvironment`,
`PreparedPlanningContext`, `PropagationResponse`, typed trajectory point
queries, and command-indexed maneuver reporting are already landed.
- The remaining drift now splits into a smaller set of concrete themes:
service-boundary cleanup, planning-side environment duplication, maneuver
runtime bifurcation, declarative-vs-runtime leakage in scenario handling,
typed state/time/Hamiltonian conformance gaps, Python result-envelope drift,
shallow transfer service boundaries, CR3BP boundary/history drift, and a
smaller residual layer of frame-helper/naming cleanup.
- The new
[cr3bp.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/cr3bp.md),
[transfers.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/transfers.md),
and
[hamiltonian.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/hamiltonian.md)
docs sharpen those themes into explicit native service-boundary work rather
than generic helper cleanup.
- Several audit claims did not survive verification on this branch:
planning ephemerides are time-varying rather than single-epoch snapshots,
planning request construction happens inside `py.detach(...)`,
trajectory windowing now delegates to native `window(...)`, and
`propagate_batch()` preserves the batch envelope instead of throwing away
partial failures.
- 04-10 should treat the surviving parallel seams as removal targets. The goal
is to route callers onto the canonical path, then delete the alternates.

## Confirmed Alignment

The following areas are aligned enough that they should not be restated as
open 04-10 migration gaps:

- Native core resolves scenario runtime state through
[context.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/context.rs#L28)
and
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1202).
- Planning already has a real prepared boundary in
[objectives/types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/types.rs#L280),
and the current tests confirm time-varying planning tables in
[objectives/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/request.rs#L555),
[objectives/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/request.rs#L574),
[objectives/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/request.rs#L615),
and
[objectives/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/request.rs#L652).
- The objectives binding builds typed Rust inputs first, then enters core
planning inside `py.detach(...)` in
[objectives.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/objectives.rs#L36).
- Propagation already returns a canonical command-indexed maneuver report on
`PropagationResponse` in
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L81),
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L290),
and
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L2736).
- Native trajectory windowing and typed state materialization are already the
live behavior in
[trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L200),
[trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L258),
and
[results.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/results.py#L244).
- Batch propagation preserves the canonical batch envelope through bindings and
the top-level batch facade in
[propagation.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/propagation.rs#L140),
[result.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/result.rs#L471),
and
[propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py#L290).
- The Python `Scenario` facade no longer resolves symbolic two-body `mu`
itself; it forwards the symbolic case to the native DTO layer in
[scenario.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/scenario.py#L109)
through
[scenario.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/scenario.py#L138).
- Native core already owns substantial CR3BP system and analysis packages in
[systems.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/systems.rs#L7),
[continuation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/continuation/service.rs#L6),
and
[center_manifold/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/center_manifold/service.rs#L12).
- Native core already owns a distinct Hamiltonian domain layer and runtime
dynamics layer in
[mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/hamiltonian/mod.rs#L1)
and
[hamiltonian.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/hamiltonian.rs#L16).
- Named transfer boundary types already exist in
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/request.rs#L8),
[service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/service.rs#L8),
and
[registry.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/registry.rs#L21),
even though the current service boundary is still too shallow.

## Consolidated Findings

### G1. Context-backed preparation is still not the only service boundary

**Severity:** High

Scenario-backed propagation is canonical, but the public service surface still
permits context-free and helper-specific entry points that keep a second
preparation story alive.

**Key evidence**

- [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L393)
still exposes public `prepare(request)` beside
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L398),
and the scenario-backed rejection only happens after entering native prepare
in
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1227).
- Public custom-model preparation remains active in
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L406),
while custom-model maneuver preparation still allows environment-free
impulse lowering in
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1597).
- Hamiltonian is already a first-class `DynamicsSpec` / `ModelSpec`, but it is
still routed through the same unresolved helper path in
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1245)
and
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1279),
rather than behaving like a first-class family on the public service
boundary.
- Event-condition preparation still contains environment-free fallback policy:
[event_conditions.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/maneuvers/event_conditions.rs#L448)
defaults frame resolution to a fixed origin and
[event_conditions.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/maneuvers/event_conditions.rs#L486)
defaults `mu` to `398600.4418` when no prepared environment is available.

**Impact**

- There is still more than one active service shape for preparation.
- Context-free maneuver/event handling can silently degrade body/frame/`mu`
semantics instead of failing at the boundary.
- Hamiltonian still behaves like a helper-bucket family at the public
preparation edge instead of cleanly following the shared service-boundary
rules its dedicated doc now defines.
- The branch still exposes legacy entry points that should be private or
deleted, not preserved as supported alternates.

### G2. Planning still owns a side environment projection outside the canonical runtime world

**Severity:** High

`PreparedPlanningContext` exists, but planning still builds and owns a
separate runtime world-view instead of consuming one canonical environment
projection end to end.

**Key evidence**

- Planning preparation still computes seed dynamics data outside resolved
environment ownership in
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L156)
through
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L184).
- Planning then resolves a `ResolvedEnvironment` but separately stores
planning-only world data on `PreparedPlanningContext` in
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L77)
through
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L105).
- `prepare_planning_body_access(...)` still re-samples SPICE directly instead
of consuming prepared runtime providers in
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L194)
through
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L256).
- Downstream planning code still depends on that side projection in
[objectives/coast.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/coast.rs#L140),
[objectives/planner.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/planner.rs#L351),
and
[objectives/planner.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/planner.rs#L406).

**Impact**

- Propagation and planning still prepare overlapping runtime facts through
different seams.
- The surviving problem is ownership duplication, not static sampling.
- Some architecture prose still points at missing files for this seam; the
live implementation site is `objectives/service.rs`, which is doc drift that
04-10 session authors should not repeat.

### G3. Maneuvered propagation still runs a second execution path, and planning still works in burn-centric intermediates

**Severity:** High

The canonical `ManeuverPlan` exists, but maneuvered execution and planning
still diverge from a single prepared runtime and a single plan-native working
model.

**Key evidence**

- `run(prepared)` still branches into a separate maneuver execution path in
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L521)
through
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L563).
- That runtime still owns cross-kind command ordering and skipping policy by
queue bucket rather than by one plan-owned sequencing contract in
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L612)
through
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L670).
- Maneuver-only helper seams are still active in
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L443),
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L464),
and
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1153).
- Objective prior-plan replay still consumes `ManeuverTrajectory` rather than
canonical propagation outputs in
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L344)
and
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L424).
- Planning report internals are still burn-centric:
[objectives/types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/types.rs#L425)
stores `Vec<ImpulsiveBurnSpec>`, and
[objectives/planner.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/planner.rs#L435)
rebuilds the canonical `ManeuverPlan` only at merge time.
- The Python planner facade still projects the canonical plan back onto burn
counts and burn lists in
[planner.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/planner.py#L53)
through
[planner.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/planner.py#L120).

**Impact**

- Maneuver execution semantics still depend on which internal service edge a
caller uses.
- Prior-plan replay remains coupled to a legacy maneuver result type.
- Planning still treats the canonical command program as a late wrapper around
impulsive burn lists instead of its native working model.

### G4. Declarative scenario boundaries still carry runtime/provider choices

**Severity:** High

The architecture wants `ScenarioSpec` to stay declarative, but current
scenario-side inputs still embed resolved constants, source-selection policy,
and adapter-layer symbolic resolution.

**Key evidence**

- Native scenario perturbation declarations still carry resolved physical
constants in
[scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/scenario.rs#L423),
[scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/scenario.rs#L442),
and
[scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/scenario.rs#L461).
- Environment resolution still selects coefficient files and default runtime
values below those declarations in
[resolution.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/providers/resolution.rs#L520)
through
[resolution.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/providers/resolution.rs#L601).
- Symbolic two-body `mu` is still resolved in the binding DTO layer through a
default body registry in
[scenario_spec.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/scenario_spec.rs#L595)
through
[scenario_spec.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/scenario_spec.rs#L662).

**Impact**

- Public scenario inputs still carry more runtime meaning than the target
architecture allows.
- Binding code still owns some physical lookup policy that should live in core
context-backed preparation.
- The remaining drift is in runtime-bearing declarative data, not in raw Python
dict perturbation schemas; that older audit language is stale on this branch.

### G5. Typed state, time, and Hamiltonian semantics remain incomplete

**Severity:** High

The branch has real typed state objects, but several important semantics are
still flattened or only partially constructible.

**Key evidence**

- Request validation erases `TimeTag` meaning by comparing raw numeric payloads
across all variants in
[propagation/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/request.rs#L234)
through
[propagation/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/request.rs#L245).
- Core `SpacecraftState` carries `attitude` and `angular_rate`, but the
`arbitrary(...)` constructor cannot build them in
[spacecraft.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/spacecraft.rs#L365)
through
[spacecraft.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/spacecraft.rs#L442).
- The Python transport state can carry richer fields than that core arbitrary
constructor exposes in
[spacecraft.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/spacecraft.rs#L267)
through
[spacecraft.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/spacecraft.rs#L416).
- Built-in Hamiltonian dynamics still advertise translational layout semantics
in
[hamiltonian.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/hamiltonian.rs#L161)
through
[hamiltonian.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/hamiltonian.rs#L169).
- Generic typed trajectory/state helpers still key off fixed-layout semantics,
so Hamiltonian's `Translational6` metadata keeps sending shared history/state
code down the wrong path in
[trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L217),
[trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L531),
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L2020),
and
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L2045).

**Impact**

- Time-tagged state semantics can still be validated incorrectly at the native
request boundary.
- Core state construction does not yet match the full logical state shape that
the type itself advertises.
- Hamiltonian remains semantically misclassified at the typed-state boundary,
which now blocks conformance with its dedicated architecture doc rather than
being a generic state-layout cleanup item only.

### G6. The native history/result model exists, but Python still preserves parallel wrapper and field-bag surfaces

**Severity:** Medium

Native core already has the right `Trajectory` and `PropagationResponse`
ownership split, but the binding/high-level Python surfaces still keep a
partial envelope and a wrapper-first history model.

**Key evidence**

- Native `PropagationResponse` owns trajectory, event outcome,
`maneuver_report`, `resolved_maneuver_epochs`, and cache stats in
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L83)
through
[propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L88).
- The binding `PropagationResult` flattens event fields and omits response-level
metadata such as maneuver epochs and cache stats in
[result.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/result.rs#L163)
through
[result.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/result.rs#L271).
- The high-level Python `PropagationResult` continues that field-bag shape in
[propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py#L80)
through
[propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py#L120).
- `TrajectoryResult` duplicates native trajectory accessors and
`SimulationResult` still promotes it as the primary user-facing history
surface in
[results.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/results.py#L48)
through
[results.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/results.py#L155),
and
[simulation.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/simulation.py#L31)
through
[simulation.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/simulation.py#L55).

**Impact**

- Python still presents a partial propagation envelope instead of a faithful
adapter over the native result.
- Wrapper history objects are still easy to treat as peers of the canonical
native trajectory rather than analysis sugar layered on top of it.
- The underlying native history model is no longer the problem; result-envelope
parity and wrapper demotion are.

### G7. TransferService is still too shallow, and bindings still own transfer runtime assembly

**Severity:** High

Transfers now have explicit native request/service/result types, but the real
application boundary is still missing for the workflows that depend on bodies,
epochs, context, histories, or CR3BP-produced products.

**Key evidence**

- Named native transfer boundary types already exist in
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/request.rs#L8),
[service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/service.rs#L8),
and
[registry.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/registry.rs#L21),
but `TransferRequest` / `PreparedTransfer` are still pass-through wrappers and
only `ManifoldConnections` is wired end-to-end in
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/request.rs#L13),
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/request.rs#L21),
[service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/service.rs#L16),
[service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/service.rs#L27),
and
[registry.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/registry.rs#L24).
- Transfer bindings still import deep transfer modules directly, keep a Python
`get_body_state()` fallback, and infer central bodies in bindings in
[transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs#L3),
[transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs#L271),
[transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs#L514),
[transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs#L611),
and
[transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs#L1516).
- Explicit numeric Lambert/porkchop utilities already exist as direct solver
calls in
[transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs#L457),
[transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs#L469),
[transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs#L645),
and
[transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs#L657),
which sharpens the missing split between explicit numeric utilities and
context-/history-backed application-service work.

**Impact**

- Transfer application work still lives partly in bindings instead of under
`TransferService`.
- The codebase already has named transfer boundary objects, so 04-10 should
stop treating transfers as generic binding-bypass cleanup only.
- Body-name/epoch/history-backed transfer helpers cannot align with the new
transfer doc until `TransferService` becomes a real prepared application
boundary.

### G8. CR3BP still exposes binding-owned orchestration and noncanonical history carriers

**Severity:** High

CR3BP now has explicit native domain and system-model architecture, but the
public-facing flow still bypasses those native boundaries and still owns
history in noncanonical carriers.

**Key evidence**

- CR3BP bindings still call deep helper graphs directly for seeds and
corrections in
[cr3bp.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/cr3bp.rs#L257)
and
[cr3bp.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/cr3bp.rs#L281).
- Periodic-orbit and related CR3BP propagation still routes through
`prepare_custom_model(...)` in
[cr3bp.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/cr3bp.rs#L923)
instead of the shared public propagation boundary.
- Native CR3BP manifold history still rides on `GeneratedTrajectory` and
`TrajectoryStateSamples` in
[manifolds.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/manifolds.rs#L69),
[manifolds.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/manifolds.rs#L76),
[manifolds.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/manifolds.rs#L246),
and
[types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/manifold/types.rs#L20).
- The binding-side `trajectory_overlay()` path is not only off-boundary but
dimensionally wrong: it scales all six state components with
`distance_scale_km` in
[cr3bp.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/cr3bp.rs#L964)
through
[cr3bp.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/cr3bp.rs#L984),
even though the native CR3BP system model already exposes a distinct
velocity scale in
[systems.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/systems.rs#L102)
and
[systems.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/systems.rs#L196).

**Impact**

- CR3BP public workflows still bypass the shared propagation/service boundary
model its dedicated doc now freezes.
- CR3BP bounded history still has not converged on canonical `Trajectory`
ownership.
- One binding-owned CR3BP history/presentation path is a concrete dimensional
correctness bug, not just architectural drift.

### G9. Remaining transport-adjacent helper and naming drift is real but secondary

**Severity:** Low-Medium

After splitting out transfers and CR3BP explicitly, the residual rules-level
drift is smaller and mostly concentrated in frame helpers and naming.

**Key evidence**

- Acceleration reframe bindings still parse frames and call inner helper APIs
directly in
[accel_reframe.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/accel_reframe.rs#L115)
through
[accel_reframe.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/accel_reframe.rs#L165).
- `DynamicsBuilder` still violates the reserved `*Builder` naming rule in
[dynamics/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/service.rs#L17)
and
[rules.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/rules.md#L24).

**Impact**

- Some bindings still act as application logic instead of staying transport-only.
- The naming/rules cleanup is smaller than the runtime/service-boundary work
above, but it still matters because it keeps future session authors pointed
at the wrong seams.

## 04-10 Migration Priorities

1. Make context-backed preparation the only supported scenario-backed service
  boundary.
   Delete public context-free scenario helpers. Privatization is only an
   intra-session refactor step, not an acceptable 04-10 end state. Make
   environment-dependent maneuver/event semantics fail instead of falling back.
2. Collapse planning onto one runtime-environment story.
  Keep `PreparedPlanningContext`, but make it a projection derived from the
   same canonical environment path rather than a side-car SPICE/body lookup
   pipeline.
3. Eliminate the second maneuver runtime and the burn-centric planning core.
  Move replay/materialization onto canonical propagation outputs, keep
   declaration order authoritative, and stop treating `Vec<ImpulsiveBurnSpec>`
   as the planner's native maneuver model.
4. Tighten the declarative scenario boundary.
  Remove runtime constants and source-selection policy from public
   scenario-side inputs, and move symbolic two-body resolution into core
   context-backed preparation.
5. Finish the typed state/time contract.
  Preserve `TimeTag` variant semantics at validation time, align core
   constructors with the full logical `SpacecraftState`, stop advertising
   Hamiltonian as translational Cartesian state, and remove public Hamiltonian
   helper-boundary behavior that conflicts with the dedicated Hamiltonian doc.
6. Mirror the native result envelope in bindings and demote wrapper history
  objects.
   Keep `Trajectory` and `PropagationResponse` authoritative, then collapse
   higher layers onto thin adapters over those canonical objects. Delete
   wrapper-first history classes and field-bag result carriers rather than
   preserving them as parallel analysis surfaces.
7. Make `TransferService` real and route context-/history-/CR3BP-backed
  transfer work through it.
   Keep explicit numeric Lambert/porkchop/flyby/Tisserand solver calls as
   direct domain utilities only, but delete binding-owned runtime assembly,
   central-body inference, and Python fallback state lookup from supported
   transfer workflows.
8. Align CR3BP with its dedicated architecture doc.
  Move supported CR3BP propagation/orchestration onto native service
   boundaries, converge bounded history on canonical `Trajectory`, and delete
   or rewrite noncanonical sample/overlay carriers, including the incorrect
   overlay scaling path.
9. Clean up the remaining frame-helper and naming drift after the larger
  service-boundary fixes land.

## 04-10 Completion Gates

04-10 should not be considered architecturally complete while any of the
following remain true:

- public scenario-backed `PropagationService::prepare(request)` still exists
without `Context`
- `ManeuverTrajectory` remains a supported planning, replay, or service result
boundary
- binding-side symbolic `mu` resolution or central-body inference remains part
of scenario-backed canonical flows
- `TrajectoryResult`, `SimulationResult`, or other wrapper-first history types
remain supported peers of native `Trajectory`
- field-bag `PropagationResult` surfaces remain the supported propagation
envelope instead of a faithful adapter over native `PropagationResponse`
- body-name/epoch/history-backed transfer workflows still skip
`TransferRequest -> PreparedTransfer -> TransferService -> TransferResult`
- CR3BP public workflows still depend on binding-owned orchestration or keep
bounded history in `GeneratedTrajectory`, `TrajectoryStateSamples`, or
`Cr3bpTrajectoryOverlay`
- Hamiltonian still has a public helper execution path or still advertises
canonical `[q,p]` history as `Translational6`
- transport-layer frame-helper bypasses still skip the canonical native
service boundary

## Relation to 04-09 Notes

Relative to the 04-09 session reference docs in
[definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/definitions.md)
and
[migration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/migration.md),
the branch delta is narrower but sharper:

- Planning already has `PreparedPlanningContext`, and its ephemeris tables are
time-varying. 04-10 should focus on ownership consolidation, not inventing a
planning prepared boundary from scratch.
- `ManeuverExecutionReport` is already canonical on `PropagationResponse`.
04-10 should focus on deleting helper runtimes and response wrappers, not on
inventing a new report object.
- Trajectory windowing and batch envelopes are already better than several
audits assumed. The live problems are now around boundary discipline, not
raw result mechanics.
- The new CR3BP, transfers, and Hamiltonian docs do not require another broad
redesign. They make the remaining work more specific: native service
boundaries already exist conceptually, but the branch still has to delete the
binding-owned orchestration and noncanonical history carriers that contradict
them.

## Net

The 04-10 current-branch delta is smaller and more concrete than the combined
audits first suggested.

The live migration work is:

- make context-backed preparation canonical everywhere
- stop planning from owning a side environment world
- collapse maneuvered propagation onto one prepared runtime and one native
maneuver representation
- remove runtime/provider policy from declarative scenario inputs
- finish typed state/time semantics and Hamiltonian metadata truthfulness
- mirror the native result envelope and demote wrapper-first history APIs
- make `TransferService` a real prepared application boundary
- align CR3BP public workflows and history ownership with the new CR3BP doc
- route remaining frame-helper drift through canonical native service
boundaries, then delete the bypass paths

