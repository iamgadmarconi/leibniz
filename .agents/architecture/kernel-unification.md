# Unified Simulation Kernel — Frozen Conventions

Status: adopted 2026-07-06. These conventions are frozen for the K0–K8 kernel-unification
refactor (branch `kernel-unification-leibniz`). Do not re-litigate items marked DECIDED.

The goal is a single unified simulation kernel: one authoritative object-state evolution per lane,
domain components (ADCS, RPO) demoted to strategies over shared state channels, and all legacy
fallback-authority machinery deleted by the end of the sequence.

## 1. Single writer of truth
Every lane has exactly one DynamicsComponent (kind `Trajectory`), synthesized by the compiler when
not explicit. It is the ONLY writer of `StateChannel::ObjectState` and `StateChannel::Trajectory`.
Zero or ambiguous truth writers is a compile error. `InternalFallback` ceases to exist.

## 2. Tick semantics
Tick k covers `[t_k, t_{k+1}]`. FSW phases at tick k read the authoritative state at `t_k`
committed by tick k-1's integration (tick 0 reads the kernel-seeded initial state). Commands staged
during tick k are ZOH over `[t_k, t_{k+1}]`. A new `Integrate` phase is ALWAYS LAST (before
`Trace`); it advances truth exactly once and publishes `ObjectStateSample(t_{k+1})` plus a dense
`TrajectoryInterval([t_k, t_{k+1}])`. The `Trajectory` and `AttitudeTruth` phases are deleted.

## 3. Sub-tick sensing
Sensors sample the latest-available dense interval (tick k reads the `[t_{k-1}, t_k]` interval) on a
declared interior sub-cadence — the existing `interior_multiplicity` gyro sub-grid becomes a
ClockPlan declaration folded into the dynamics interval `t_eval`.

## 4. Commands are the only upward channel
ADCS writes `ActuatorCommandSample`; RPO writes `TranslationalCommandSample` (+ resolved inertial
delta-v) and `ActuatorCommandSample`. Dynamics declares same-tick reads on `Actuation`. The compiler
enforces per-lane writer uniqueness per (channel, quantity).

## 5. Truth models are lane properties, not component properties
Coupled two-body base, analytic Kepler reference orbit (attitude-only mode), truth magnetic field
(dipole/IGRF, needed for MTQ torque realization), rigid-body layout, and torque sources all live in
a lane dynamics spec. `AdcsComponentSpec`/`RpoComponentSpec` carry FSW, sensors, and guidance only.

## 6. Events are located by dynamics
RPO's armed-safety sub-tick bisection moves into the propagation `EventDispatcher`; components
observe located events and react at the next tick boundary.

## 7. The trace is the only consumer surface
Visualization and analysis consume `SimulationRun` (`time_grid_s`, `trajectory`,
`object_state_samples`, `state_records`, component telemetry). No component payload may carry
authoritative absolute state. Enforced by a contract test.

## 8. Re-baselining policy
ADCS/RPO truth now steps through the propagation runtime instead of `step_event_free_segment` —
outputs WILL differ within integrator tolerance. Validation baselines (M12) are re-derived against
physical references (Orekit/analytic), never against previous run outputs; per-case tolerances
documented.

## DECIDED (was open)
- `SimulationEngine` is renamed `SimulationKernel` (K0).
- `RpoResult` LVLH telemetry is KEPT, labeled derived nav telemetry.
- `AdcsResult` keeps an attitude-only terminal convenience block; the translational r/v block is
  deleted.

## Design-pattern framing
- The kernel is the Service Layer (one public entry `SimulationKernel::run`).
- Components are Strategy implementations over declared state channels.
- `StateUnitOfWork` is the Unit of Work; `SimulationRun`/DTOs are the transfer boundary.
- No "God component" — no domain component secretly owns whole-object truth.
