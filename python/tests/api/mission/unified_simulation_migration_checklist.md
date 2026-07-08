# Unified Simulation Migration Checklist

## Current Contract (K8)

- `Simulation.run()` / `run_simulation()` are the ONLY execution surface for propagation-only, propagation plus maneuvers, ADCS, and RPO/guidance runs.
- `SimulationRun` is the ONLY consumer surface, keyed by spacecraft id: per-spacecraft `time_grid_s`, `trajectory`, the authoritative object-state trace (`object_state_samples` typed records, `object_state_times_s`, the `(N, dim)` `object_state_array` plus its `object_state_layout` descriptor), generic `state_records`, and component telemetry. A run's full render inputs (positions, attitudes, events, commands) are constructible from the `SimulationRun` object alone.
- The `Attitude` and `RelativeMotion` state channels carry FSW-derived telemetry only (estimates, references, commands, relative nav) — never authoritative absolute state.
- `AdcsResult.final_attitude` (renamed from `final_state`, no back-compat alias) is an attitude-only terminal convenience block `[q(4), omega(3), h_wheels(N), delta_gimbals(M)]`; the translational r/v (and mass) prefix was deleted at K6.
- `RpoResult`'s LVLH relative-state series is DERIVED NAV TELEMETRY (frozen DECIDED) — kept as the FSW view of the encounter, not authoritative truth.
- No component payload carries authoritative absolute state. Enforced by `native/core/tests/unified_engine_refactor.rs` and `python/tests/api/mission/test_visualization_contract.py`.
- `AdcsComponentSpec` and `RpoComponentSpec` are spec builders only; they do not execute independent simulations. Truth dynamics are lane properties (`add_spacecraft(dynamics=...)`), never component config.
- `CommsAnalyzer` remains an analysis layer over completed trajectory or network inputs. It does not define a second spacecraft simulation engine.
- The deprecated boolean lane flag was deleted at K8; `add_spacecraft(dynamics=...)` is the ONLY lane-truth surface (component-only via `dynamics=None`, auto trajectory via the default).

## Locked Tests

- `native/core/tests/unified_simulation_migration.rs` locks the native runtime contract: one `SimulationKernel::run()` returns per-spacecraft outputs addressable by id.
- `python/tests/api/mission/test_unified_simulation_migration.py` locks the Python facade: `Simulation.run()` outputs are keyed by spacecraft id and can be passed directly into comms analysis without re-propagating.
- `python/tests/api/dynamics/test_propagator.py` verifies the old direct propagation bindings and public `Propagator` facade stay retired.
- `python/tests/api/mission/test_visualization_contract.py` locks the K6 trace contract: render inputs are constructible from `SimulationRun` alone, and example sources contain no analytic-reconstruction or deleted-payload-truth patterns.
