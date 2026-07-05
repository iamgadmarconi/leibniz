# Unified Simulation Migration Checklist

## Existing Separate Surfaces

- Propagation API: `Simulation.run()` and `Propagator.propagate()` return trajectory-bearing propagation responses keyed by spacecraft name in `python/tests/api/mission/test_simulation.py`, `python/tests/api/dynamics/test_propagator.py`, and `examples/python/05_mission_simulation.py`.
- ADCS/AOCS API: `AdcsSimulation.run()` and `run_sweep()` remain separate in `python/tests/api/test_adcs.py`, `examples/python/11_adcs_pointing.py`, and `examples/rust/examples/11_adcs_pointing.rs`.
- RPO/guidance API: `RpoSimulation.run()` remains separate in `python/tests/api/test_rpo.py` and `examples/python/11_rpo_vbar_approach.py`.
- Comms API: `CommsAnalyzer` consumes raw trajectories or raw transport propagation fragments in `python/tests/api/comms/test_simulation.py`, `python/tests/api/comms/test_network.py`, and `examples/python/14_constellation_downlink.py`.

## Migration Contracts Added Here

- `native/core/tests/unified_simulation_migration.rs` locks the native public runtime contract: one `SimulationService::run()` returns per-spacecraft outputs addressable by id, and a mixed propagation+ADCS request returns trajectory and ADCS telemetry under the same id.
- `python/tests/api/mission/test_unified_simulation_migration.py` locks the current Python facade bridge: `Simulation.run()` outputs are keyed by spacecraft id and can be passed directly into comms analysis without re-propagating.

## Remaining Work

- Expose the native unified mixed propagation+ADCS contract through the Python `Simulation` facade; retire examples that teach `AdcsSimulation` as a separate top-level simulation API once the bridge exists.
- Fold RPO/guidance into the same spacecraft-centric run contract, preserving explicit chaser/target ids and phase telemetry in per-spacecraft outputs.
- Keep comms as post-run analysis: `CommsAnalyzer` should accept `SimulationRun` or per-spacecraft run handles, while comms scheduling/network APIs should stop embedding independent propagation fragments.
- Update Python and Rust examples so propagation-only, propagation+ADCS, RPO/guidance, and comms-after-run all start from the same spacecraft-centric simulation setup.
- Keep backwards-compatible examples only as migration notes, not as the primary API contract.
