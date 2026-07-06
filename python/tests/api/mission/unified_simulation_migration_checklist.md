# Unified Simulation Migration Checklist

## Current Contract

- `Simulation.run()` / `run_simulation()` are the Python execution surface for propagation-only, propagation plus maneuvers, ADCS, and RPO/guidance runs.
- Each `SimulationRun` is keyed by spacecraft id. Per-spacecraft results carry trajectory, propagation event metadata, maneuver reports, diagnostics/cache metadata, ADCS telemetry, and RPO telemetry when those lanes/components are requested. Component-only lanes do not force an extra trajectory.
- `AdcsComponentSpec` and `RpoComponentSpec` are spec builders only; they do not execute independent simulations.
- `CommsAnalyzer` remains an analysis layer over completed trajectory or network inputs. It does not define a second spacecraft simulation engine.

## Locked Tests

- `native/core/tests/unified_simulation_migration.rs` locks the native runtime contract: one `SimulationService::run()` returns per-spacecraft outputs addressable by id.
- `python/tests/api/mission/test_unified_simulation_migration.py` locks the Python facade: `Simulation.run()` outputs are keyed by spacecraft id and can be passed directly into comms analysis without re-propagating.
- `python/tests/api/dynamics/test_propagator.py` verifies the old direct propagation bindings and public `Propagator` facade stay retired.
