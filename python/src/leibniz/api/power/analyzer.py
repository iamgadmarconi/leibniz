"""PowerAnalyzer: the power simulation orchestrator.

A thin, stateless method delegating to the ``leibniz._native`` power
compute function (the ``CommsAnalyzer`` shape): every spec dataclass is
lowered via ``to_native()``, the runtime context via ``ctx.native``, and
the result comes back as the native ``PowerSimulationResult`` with numpy
channels already attached. Trajectories should come from
``Simulation.run()`` / ``run_simulation()`` and must carry a
central-body frame origin (the occulting body sits at the frame origin).

FROZEN conventions: power W, battery energy Wh, voltage V, current A;
SoC in [0,1] over FULL capacity; battery current positive = CHARGING;
``time_span`` is absolute TDB ``et`` seconds past J2000; incidence is
attitude-first via the shared ``AttitudeSource`` seam (analytic
sun-tracking / body-fixed-LVLH fallback when ``attitude`` is ``None``);
the ``EnergyBalance`` tier is the bit-frozen C7 math and its result
carries ``None`` electrical channels; ``Electrical`` is the default tier
for specs carrying an electrical block; gate/shed decisions are
evaluated at step START (ZOH, grid-quantized events); the march is fully
deterministic — identical calls replay bit-identically.
"""

from __future__ import annotations

import leibniz._native as _native

from ..runtime.context import Context
from .specs import AttitudeTelemetry, PanelArray, PowerSubsystem


class PowerAnalyzer:
    """Orchestrates power simulation over the native bindings.

    Usage::

        analyzer = PowerAnalyzer()

        result = analyzer.simulate(traj, power, ctx=ctx)
    """

    def simulate(
        self,
        trajectory,
        power: PowerSubsystem,
        *,
        ctx: Context,
        attitude: AttitudeTelemetry | None = None,
        panels: PanelArray | None = None,
        eclipse_model: str = "cylindrical",
        loads=None,
        time_span: tuple[float, float] | None = None,
        sample_step_s: float = 10.0,
    ):
        """Simulate the power subsystem over a propagated trajectory.

        The P6 deterministic ZOH march: per-sample solar flux (eclipse
        via the single-home shadow math, incidence attitude-first),
        the P5 load timeline, and the tier-selected battery/EPS solve.

        Args:
            trajectory: Native ``Trajectory`` (must carry ``epoch_et``
                metadata for absolute spans and a central-body frame
                origin).
            power: The :class:`~leibniz.api.power.specs.PowerSubsystem`
                spec; attaching an electrical block selects the
                ``electrical`` tier (``energy_balance`` stays the
                bit-frozen C7 math).
            ctx: Runtime context with a loaded SPICE backend (the
                central body and the sun must be in the body registry).
            attitude: Optional
                :class:`~leibniz.api.power.specs.AttitudeTelemetry`
                driving attitude-first incidence via the shared
                ``AttitudeSource`` seam; ``None`` selects the analytic
                pointing fallback. Electrical tier only; requires
                ``panels``.
            panels: Optional
                :class:`~leibniz.api.power.specs.PanelArray` multi-panel
                geometry (electrical tier only); ``None`` uses the
                default single panel from the solar-array area.
            eclipse_model: ``"cylindrical"`` (the frozen v1 default,
                binary umbra) or ``"conical"`` (penumbra).
            loads: Optional load-source list (``BaseLoad`` /
                ``ModeScheduleLoad`` / ``CommsTransmitLoad`` /
                ``PayloadDutyLoad``); ``None`` composes the subsystem
                base load only.
            time_span: Absolute ``(start_et_s, end_et_s)`` window, TDB
                ``et`` seconds past J2000; defaults to the trajectory
                span.
            sample_step_s: March step, seconds (ZOH; decisions at step
                START).

        Returns:
            The native ``PowerSimulationResult`` (numpy channels plus
            the P6 summary metrics; the ``EnergyBalance`` tier carries
            ``None`` electrical channels).
        """
        return _native.compute_power_simulation(
            trajectory,
            power.to_native(),
            ctx.native,
            attitude=None if attitude is None else attitude.to_native(),
            panels=None if panels is None else panels.to_native(),
            eclipse_model=eclipse_model,
            loads=None if loads is None else [load.to_native() for load in loads],
            time_span=time_span,
            sample_step_s=sample_step_s,
        )
