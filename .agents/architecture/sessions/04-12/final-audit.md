# 04-12 Final Audit

This artifact records the final 04-12 architecture audit against the current
branch/worktree state on 2026-04-11.

`green` means:

- the component doc matches the audited code path
- no deleted seam remains described as supported live architecture
- auxiliary modules touching that component are attributed in the closure
  matrix below

## Component Verdicts

| Component | Verdict | Closing session(s) | Final evidence |
| --- | --- | --- | --- |
| `context` | `green` | `02-context-mandatory-runtime-entry-and-no-context-surface-deletion`, `08-component-doc-reconciliation` | Docs now align on `Context -> ResolvedEnvironment` as the runtime-world entry for public symbolic workflows, with explicit numeric helpers kept separate. |
| `cr3bp` | `green` | `07-cr3bp-dynamic-system-and-heteroclinic-boundary-closure`, `08-component-doc-reconciliation` | Docs now describe the native CR3BP service family, shared `Trajectory`/`SpacecraftState` ownership, and transfer integration through `TransferService`. |
| `dynamics` | `green` | `01-dynamics-family-unification-and-alternate-seam-deletion`, `08-component-doc-reconciliation` | Docs now describe one typed preparation pipeline, `Hamiltonian6` as first-class, and `Arbitrary` as internal-only. |
| `environment` | `green` | `01-environment-unified-runtime-world-and-no-unresolved-seams`, `08-component-doc-reconciliation` | Docs now treat `ResolvedEnvironment` as the only complete runtime world and align consumers across propagation, planning, access, coverage, and transfers. |
| `hamiltonian` | `green` | `04-hamiltonian-explicit-state-contract-and-helper-seam-deletion`, `08-component-doc-reconciliation` | Docs now use `Hamiltonian6` and the canonical coordinate ordering `q1,q2,q3,p1,p2,p3` throughout. |
| `maneuver` | `green` | `05-maneuver-command-centric-runtime-and-report-closure`, `08-component-doc-reconciliation` | Docs now treat `ManeuverExecutionReport` as the canonical command-centric execution record and describe unsupported family+plan combinations as request-boundary rejections. |
| `propagation` | `green` | `03-propagation-single-pipeline-and-response-closure`, `08-component-doc-reconciliation` | Docs now describe `PyPropagationRequest`, `propagate_typed`, `propagate_batch_typed`, one canonical response envelope, and internal-only helper factoring. |
| `scenario` | `green` | `00-scenario-declarative-boundary-and-typed-transport-closure`, `08-component-doc-reconciliation` | Docs now describe typed `PyScenarioSpec` transport, typed perturbation declarations, and native-owned context-backed preparation. |
| `spacecraft` | `green` | `00-spacecraft-and-shared-state-contract-closure`, `04-hamiltonian-explicit-state-contract-and-helper-seam-deletion`, `08-component-doc-reconciliation` | Docs now align the public layout taxonomy to `Translational6`, `TranslationalMass7`, `Variational42`, and `Hamiltonian6`, with `Arbitrary` restricted to internal escape-hatch status. |
| `trajectory` | `green` | `02-trajectory-layout-contract-and-consumer-closure`, `04-hamiltonian-explicit-state-contract-and-helper-seam-deletion`, `08-component-doc-reconciliation` | Docs now describe `Trajectory::new(...)` invariants, typed point queries, `Hamiltonian6`, and no public raw-vector point-query seam. |
| `transfers` | `green` | `06-transfers-canonical-service-boundary-closure`, `08-component-doc-reconciliation` | Docs now treat `TransferService::prepare_with_context`/`run` as the only service-backed boundary and keep explicit numeric solvers separate. |

No component remains `yellow`. No open closure finding remains on the audited
surface.

## Repo-Level Deleted-Seam Sweep

### Command 1

```text
git grep -n "prepare_custom_model\|ResolvedEnvironment::unresolved\|nbody_epoch\|resolved_maneuver_epochs\|interpolate_at\|trajectory_overlay" -- native/core/src native/python/src python/leibniz/api .agents/architecture/components
```

Result:

- no live component doc matches remain
- the only repo match is the regression assertion in
  `native/python/src/bindings/propagation.rs:969-991` verifying that
  `resolved_maneuver_epochs` does not survive the canonical propagation
  envelope

### Command 2

```text
git grep -n "Py<PyAny>\|ModelSpec::Custom\|q0,q1,q2,p0,p1,p2" -- native/core/src native/python/src python/leibniz/api .agents/architecture/components
```

Result:

- no component doc matches remain
- no scenario/propagation/transfer transport matches remain
- remaining `Py<PyAny>` matches are unrelated generic return types in
  bodies/objectives/frame/coverage/result helpers, not scenario transport or
  service-boundary compatibility seams

### Command 3

```text
git grep -n "LambertTransferResult\|LambertPorkchopResult" -- native/core/src native/python/src python/leibniz/api .agents/architecture/components
```

Result:

- matches remain only in `python/leibniz/api/results.py`
- those classes are presentation wrappers over native transfer results and are
  no longer described as canonical architecture in the component docs

### Command 4

```text
git grep -n "StateLayout::Arbitrary" -- .agents/architecture/components native/core/src native/python/src python/leibniz/api
```

Result:

- zero component-doc matches remain
- code matches remain only in internal/test/helper sites plus explicit public
  rejection guards in trajectory/state transport, which is consistent with the
  final internal-only disposition

Net:

- deleted seams are gone from supported public architecture prose
- remaining code references are either regression assertions, internal helpers,
  or explicitly secondary presentation utilities

## Auxiliary Module Closure Matrix

### Python Facades

| Module | Owner | Closing session(s) | Final status |
| --- | --- | --- | --- |
| `python/leibniz/api/context.py` | `context` | `02-context`, `08-component-doc-reconciliation` | Thin facade over native `Context`; no Python-owned runtime-world policy. |
| `python/leibniz/api/scenario.py` | `scenario` | `00-scenario`, `08-component-doc-reconciliation` | Fluent builder over typed `PyScenarioSpec`; canonical schema remains native-owned. |
| `python/leibniz/api/spacecraft.py` | `spacecraft` | `00-spacecraft`, `04-hamiltonian`, `08-component-doc-reconciliation` | Thin facade over canonical spacecraft/state transport, including Hamiltonian-aware state layout handling. |
| `python/leibniz/api/propagator.py` | `propagation` | `03-propagation`, `08-component-doc-reconciliation` | Normalizes public calls to `PyPropagationRequest`, `propagate_typed`, and `propagate_batch_typed`. |
| `python/leibniz/api/planner.py` | `maneuver` | `04-planning-objectives`, `05-maneuver`, `08-component-doc-reconciliation` | Thin facade over native planning requests/results and canonical maneuver plans. |
| `python/leibniz/api/transfers.py` | `transfers` | `06-transfers`, `08-component-doc-reconciliation` | Service-backed helpers route through `TransferService`; explicit numeric helpers remain separate utilities. |
| `python/leibniz/api/coverage.py` | `environment` | `01-environment`, `02-context`, `08-component-doc-reconciliation` | Coverage facade delegates runtime-world work to native access/coverage services; no Python provider assembly. |
| `python/leibniz/api/frames.py` | `trajectory` | `02-trajectory`, `08-component-doc-reconciliation` | Projection/transform facade over native trajectory/frame utilities; no alternate history model. |
| `python/leibniz/api/cr3bp.py` | `cr3bp` | `07-cr3bp`, `08-component-doc-reconciliation` | Thin facade over native CR3BP services and shared transfer/propagation boundaries. |
| `python/leibniz/api/simulation.py` | `propagation` | `03-propagation`, `08-component-doc-reconciliation` | Batch orchestration facade over canonical `Propagator` and `PropagationResponse`. |
| `python/leibniz/api/results.py` | `transfers` | `06-transfers`, `08-component-doc-reconciliation` | Secondary transfer presentation wrappers; native `TransferResult` remains canonical. |

### Native Python Types And Bindings

| Module | Owner | Closing session(s) | Final status |
| --- | --- | --- | --- |
| `native/python/src/types/scenario_spec.rs` | `scenario` | `00-scenario`, `08-component-doc-reconciliation` | Typed scenario transport mirrors native `ScenarioSpec` and typed perturbation declarations. |
| `native/python/src/types/spacecraft.rs` | `spacecraft` | `00-spacecraft`, `04-hamiltonian`, `08-component-doc-reconciliation` | Typed state transport preserves fixed layouts, including `Hamiltonian6`, and rejects unsupported translational projections. |
| `native/python/src/types/trajectory.rs` | `trajectory` | `02-trajectory`, `04-hamiltonian`, `08-component-doc-reconciliation` | Typed trajectory transport preserves canonical history ownership and layout-aware queries. |
| `native/python/src/types/propagation_request.rs` | `propagation` | `03-propagation`, `08-component-doc-reconciliation` | Canonical PyO3 request transport for scenario-backed propagation. |
| `native/python/src/types/result.rs` | `propagation` | `03-propagation`, `05-maneuver`, `08-component-doc-reconciliation` | PyO3 transport for `PropagationResponse`, `ManeuverExecutionReport`, diagnostics, and batch results. |
| `native/python/src/types/transfer.rs` | `transfers` | `06-transfers`, `08-component-doc-reconciliation` | PyO3 transfer result transport over native `TransferResult` and direct numeric solver outputs. |
| `native/python/src/types/cr3bp.rs` | `cr3bp` | `07-cr3bp`, `08-component-doc-reconciliation` | Typed CR3BP request/result transport. |
| `native/python/src/types/cr3bp_results.rs` | `cr3bp` | `07-cr3bp`, `08-component-doc-reconciliation` | Secondary CR3BP presentation/result transport over native CR3BP services. |
| `native/python/src/bindings/propagation.rs` | `propagation` | `03-propagation`, `05-maneuver`, `08-component-doc-reconciliation` | Exposes `propagate_typed` and `propagate_batch_typed`; includes regression assertions proving deleted response seams stay absent. |
| `native/python/src/bindings/transfers.rs` | `transfers` | `06-transfers`, `08-component-doc-reconciliation` | Routes service-backed transfer helpers through `TransferService::prepare_with_context`/`run`. |
| `native/python/src/bindings/cr3bp.rs` | `cr3bp` | `07-cr3bp`, `08-component-doc-reconciliation` | Thin adapter over native CR3BP services and typed CR3BP/transfer outputs. |

### Explicit Numeric / Presentation Exemptions

| Module | Status | Reason |
| --- | --- | --- |
| `python/leibniz/api/constellation.py` | `exempt` | Explicit numeric constellation sizing/J2 utilities over body constants; not a service-backed symbolic boundary. |
| `native/python/src/bindings/vectors.rs` | `exempt` | Frame/vector basis numeric utility over explicit arrays and context-backed basis computation; not a canonical service boundary. |
| `native/python/src/bindings/groundtrack.rs` | `exempt` | Ground-track/terminator numeric utility over explicit trajectories and sample times; not the canonical access/coverage service boundary. |

No auxiliary module named in Session 08 remains unowned or unexplained.
