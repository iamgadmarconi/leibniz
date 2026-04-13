# 04-11 Architecture Migration Findings

This document consolidates the latest component-audit round into one
current-branch delta for the 04-11 session pack.

It is not a replacement for the component specs. It is the deduplicated
inventory of what still prevents the current implementation from fully
matching the architecture docs after the 04-10 implementation wave.

## Scope

- Static source inspection only.
- The source of truth is the current branch code plus the component docs under
[components](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components)
and
[rules.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/rules.md).
- Findings are code-backed deltas, not speculative redesign notes.

## Executive Summary

- The branch is still broadly on the target architecture. Every component audit
came back `mostly aligned`.
- The remaining gaps are now concentrated in nine workstreams:
validated value-object/request hardening, environment completeness,
Hamiltonian typed transport, CR3BP public entry/service transport, transfer
canonical request/result boundaries, spacecraft payload transport,
maneuver/report adapter parity, trajectory schema/compatibility cleanup, and
propagation facade policy cleanup.
- The main remaining risk is not missing core architecture. It is that
compatibility-era request shapes and Python/binding convenience layers still
distort or bypass the native contracts the component docs now define.

## Confirmed Alignment

The following points are already strong enough that 04-11 should preserve them
rather than redesign them:

- `Context` and `ResolvedEnvironment` are the center of runtime world access.
- Shared propagation still runs through native `PropagationService` and batch
grouping still reuses resolved environments.
- Native core owns first-class CR3BP, transfer, and Hamiltonian packages.
- `ManeuverPlan`, `Trajectory`, and `PropagationResponse` are canonical native
types already in place.
- Typed state materialization exists for the supported fixed layouts.

## Consolidated Findings

### G1. Canonical value objects and requests are still structurally porous

**Severity:** High

Some of the main architecture-facing types are still easier to bypass than the
docs intend.

**Key evidence**

- `ScenarioSpec` still exposes public fields, weakening the validated value
object boundary in
[scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/scenario.rs#L422),
[scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/scenario.rs#L450),
and
[scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/scenario.rs#L582).
- `PropagationRequest` still stores canonical fields as `Option<_>` in
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/request.rs#L69),
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/request.rs#L106),
and
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/request.rs#L208).

**Impact**

- The “validated value object / concrete request” boundary is not fully
enforced by shape.
- Compatibility-era nullability and field mutability still survive inside
native core.

### G2. Environment completeness and planning preparation still leak late-failure behavior

**Severity:** High

Environment ownership is largely correct, but completeness and reuse are still
too soft in some paths.

**Key evidence**

- `PlanningService::prepare` still resolves the scenario twice in
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L72)
and
[objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L84).
- `ResolvedEnvironment.body_order` can enumerate bodies that do not yet have
matching provider/materialization state in
[resolution.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/providers/resolution.rs#L607),
[resolution.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/providers/resolution.rs#L645),
[event_conditions.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/maneuvers/event_conditions.rs#L590),
and
[types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/types.rs#L408).
- `resolve_environment` can still return nominally resolved environments with
empty provider maps in
[resolution.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/providers/resolution.rs#L893),
[resolution.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/providers/resolution.rs#L899),
and
[resolution.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/providers/resolution.rs#L510).

**Impact**

- Late failures still exist where completeness should already have been
guaranteed by resolution.
- Planning still pays duplicate environment-preparation cost.

### G3. Hamiltonian is first-class in core but still missing typed transport and a fully aligned request contract

**Severity:** High

Hamiltonian core ownership is solid, but the public typed transport and request
story is still incomplete.

**Key evidence**

- Python/PyO3 transport still cannot express Hamiltonian in
[scenario_spec.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/scenario_spec.rs#L270),
[scenario_spec.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/scenario_spec.rs#L292),
[scenario_spec.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/scenario_spec.rs#L586),
[scenario.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/scenario.py#L15),
and
[scenario.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/scenario.py#L104).
- Scenario/request validation still leans on body-centric origin semantics for
opaque Hamiltonian state in
[scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/scenario.rs#L545)
and
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/request.rs#L307).
- Hamiltonian is correctly opaque in core metadata, but still not surfaced
end-to-end through typed transport.

**Impact**

- The code advertises a first-class Hamiltonian family in native core without a
matching typed public transport path.
- The remaining Hamiltonian work is transport and boundary conformance, not
core-domain redesign.

### G4. CR3BP public entry is still fragmented

**Severity:** High

CR3BP core services are strong, but some public binding entrypoints still skip
the intended typed native service boundary.

**Key evidence**

- Public initial-condition paths still call deep helpers directly in
[cr3bp.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/cr3bp.rs#L223),
[families.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/families.rs#L260),
and
[families.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/families.rs#L361).
- Public CR3BP system transport is still fragmented across raw `system_id`,
descriptors, and raw `mu` in
[systems.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/systems.rs#L110),
[systems.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/systems.rs#L145),
[service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/service.rs#L43),
[manifolds.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/manifolds.rs#L49),
and
[cr3bp.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/cr3bp.rs#L291).
- `convert_cr3bp_output(...)` still exists as a parallel public conversion
contract in
[cr3bp.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/cr3bp.rs#L109).

**Impact**

- CR3BP public analysis entry is not yet uniformly service-owned.
- Dynamic-system support is not expressed cleanly end to end.

### G5. Transfer service boundaries still use raw strategy-shaped inputs and weak result typing

**Severity:** High

Transfers are centralized more than before, but the canonical request/result
surface still does not match the transfer architecture goals.

**Key evidence**

- Transfer request contracts are still raw named-body/epoch/strategy payloads
in
[types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/types.rs#L25),
[types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/types.rs#L112),
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/request.rs#L31),
and
[request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/request.rs#L72).
- There is still no first-class transfer request path over canonical
`ScenarioSpec` / `SpacecraftState` / `Trajectory` shared inputs except the
CR3BP manifold connection case in
[service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/service.rs#L61),
[service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/service.rs#L235),
[service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/service.rs#L388),
and
[cr3bp/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/cr3bp/service.rs#L293).
- `TransferResult` is still an optional-artifact bag in
[types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/types.rs#L203)
and
[types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/types.rs#L219).

**Impact**

- `TransferService` exists, but it is not yet the canonical shared-input
service boundary the doc wants.
- Result typing remains weaker than the architecture goals.

### G6. Spacecraft payload transport and facade/request hardening are still incomplete

**Severity:** High

Core spacecraft/state ownership is strong, but payload transport and facade
convergence still lag.

**Key evidence**

- Payload/instrument ownership is still split across Python and native transport
in
[spacecraft.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/spacecraft.py#L267),
[spacecraft.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/spacecraft.py#L282),
[spacecraft.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/spacecraft.rs#L186),
and
[spacecraft.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/spacecraft.rs#L250).
- The public Python propagation contract is still convenience-first over
`time_span` / `num_points` in
[propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py#L138),
[propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py#L200),
[propagation.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/propagation.rs#L32),
and
[propagation.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/propagation.rs#L40).
- Python binding exposure of typed knot-query surfaces still appears incomplete
relative to core in
[trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L184)
and
[trajectory.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/trajectory.rs#L336).

**Impact**

- Spacecraft/payload reuse is still not end-to-end.
- Some facade shapes are still more convenience-oriented than the target docs
imply.

### G7. Maneuver, trajectory, and propagation adapters still lose or invent semantics

**Severity:** Medium

The remaining adapter-layer drift is now mostly about parity rather than core
ownership.

**Key evidence**

- Python maneuver/report shaping is still lossy or invented in
[burn.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/burn.rs#L479),
[objectives.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/objectives.rs#L230),
[planner.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/planner.py#L293),
and
[planner.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/planner.py#L311).
- Public `interpolate_at(...)` and wrapper-owned trajectory schema still exist
in
[trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L219),
[trajectory.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/trajectory.rs#L592),
[results.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/results.py#L13),
and
[results.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/results.py#L197).
- Propagation facade policy still reclassifies errors and clamps diagnostics in
[propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py#L160),
[propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py#L165),
and
[propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py#L192).

**Impact**

- Adapter/facade layers still redefine some canonical semantics instead of only
transporting them.
- The remaining work is cross-layer parity cleanup, not core ownership redesign.

## Cross-Component Summary

The dominant gaps after implementation are:

- canonical contracts are present, but not always enforced by type shape
- environment resolution is central but not yet strict enough about completeness
- domain-specific native services exist for CR3BP, transfers, and Hamiltonian,
but public typed transport still lags those services
- Python/binding layers still own the last meaningful slices of execution
policy, schema definition, or report shaping

The next round should therefore focus on:

1. value-object/request hardening
2. environment completeness invariants
3. typed transport parity for Hamiltonian/CR3BP/transfers
4. payload/report/schema/policy cleanup in adapters and facades"}}

