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
- The deprecated boolean lane flag was deleted at K8; `add_spacecraft(dynamics=...)` is the ONLY lane-truth surface. Every lane requires one truth writer: omission selects scenario dynamics, while explicit `None` is rejected.
- Python checks `LEIBNIZ_NATIVE_ABI_VERSION == 2` plus the required `simulation_run_v3` and `spacecraft_transport_v1` capabilities when the simulation facade imports. A stale extension fails with `ImportError`; mandatory run fields are never fabricated as empty values.
- Config/CLI and Python share the complete v1 spacecraft transport: physical properties, optional attitude, optional propulsion, and payload names. Both accept the `output_sampling` vocabulary; unified simulation deliberately permits only `requested_grid` because its shared schedule cannot be defined by per-lane accepted steps.
- Native execution failures from both `Simulation.run()` and `run_simulation()` cross one narrow adapter into `NativeError`. Python validation/programmer errors raised before the native call keep their original types.

## Locked Tests

- `native/core/tests/unified_simulation_migration.rs` locks the native runtime contract: one `SimulationKernel::run()` returns per-spacecraft outputs addressable by id.
- `python/tests/api/mission/test_unified_simulation_migration.py` locks the Python facade: `Simulation.run()` outputs are keyed by spacecraft id and can be passed directly into comms analysis without re-propagating.
- `python/tests/api/dynamics/test_propagator.py` verifies the old direct propagation bindings and public `Propagator` facade stay retired.
- `python/tests/api/mission/test_visualization_contract.py` locks the K6 trace contract: render inputs are constructible from `SimulationRun` alone, and example sources contain no analytic-reconstruction or deleted-payload-truth patterns.
- `python/tests/api/mission/test_simulation_preflight.py` locks the ABI handshake and output-sampling profile; `native/config/tests/spacecraft_transport_parity.rs` locks propulsion/payload parity.
