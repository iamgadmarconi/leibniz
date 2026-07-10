"""CommsAnalyzer: the comms analysis orchestrator.

Thin, stateless methods delegating to the ``leibniz._native`` comms
compute functions (the ``CoverageAnalyzer`` shape): every spec dataclass
is lowered via ``to_native()``, the runtime context via ``ctx.native``,
and results come back as the native result classes with numpy channels already
attached. Trajectories should come from ``Simulation.run()`` /
``run_simulation()``.

FROZEN conventions: ``margin_db = achieved - required`` (a link closes
iff ``margin_db >= closure_threshold_db``; the access switching function
is ``g = closure_threshold_db - margin_db``, g below zero = access);
uplink = ground to space, downlink = space to ground; Doppler
``f_rx = f_tx * (1 - range_rate/c)`` with positive range rate = opening;
time spans are absolute TDB ``et`` seconds past J2000; degrees at the
python boundary; the scheduler is deterministic.
"""

from __future__ import annotations

import leibniz._native as _native

from ..runtime.context import Context
from .specs import (
    AttitudeTelemetry,
    CommsSubsystem,
    GroundTerminal,
    LinkSelection,
    Modem,
    RfPropagation,
    ScheduleSpacecraft,
    TrackingLimits,
)


def _preflight_contact_batch(spacecraft_count: int, terminal_count: int) -> None:
    if spacecraft_count <= 0:
        raise ValueError("contact batch requires at least one spacecraft")
    if terminal_count <= 0:
        raise ValueError("contact batch requires at least one ground terminal")
    item_count = spacecraft_count * terminal_count
    limit = int(_native.MAX_CONTACT_BATCH_SIZE)
    if item_count > limit:
        raise ValueError(
            "contact batch size "
            f"({spacecraft_count} spacecraft x {terminal_count} ground terminals = "
            f"{item_count} contact searches) exceeds the supported limit of {limit}"
        )


class CommsAnalyzer:
    """Orchestrates comms analysis operations over the native bindings.

    Usage::

        analyzer = CommsAnalyzer()

        budget   = analyzer.link_budget(traj, terminal, comms, link, ctx=ctx)
        contacts = analyzer.contacts(traj, [terminal], comms, link, ctx=ctx)
        schedule = analyzer.schedule(spacecraft, [terminal], link, ctx=ctx)
    """

    # -- Static link budget (C1/C3/C4) --------------------------------------

    def link_budget(
        self,
        trajectory,
        terminal: GroundTerminal,
        comms: CommsSubsystem,
        link: LinkSelection,
        *,
        ctx: Context,
        rf_propagation: RfPropagation | None = None,
        modem: Modem | None = None,
        central_mu_km3_s2: float | None = None,
        time_span: tuple[float, float] | None = None,
        sample_step_s: float = 10.0,
    ):
        """Evaluate a static link budget over one pass.

        The C1/C3/C4 chain: EIRP, FSPL, atmospheric and polarization
        losses, G/T, C/N0, Eb/N0, ``margin_db = achieved - required``.

        Args:
            trajectory: Native ``Trajectory`` (must carry ``epoch_et``
                metadata for absolute spans).
            terminal: The ground terminal (station plus RF chain).
            comms: The spacecraft RF chain.
            link: Unidirectional link selection.
            ctx: Runtime context with a loaded SPICE backend.
            rf_propagation: Atmospheric model; ``None`` = free space only
                (atmospheric term exactly 0.0 dB).
            modem: Optional C4 modem layer (MODCOD ladder plus ACM); when
                absent the modem channels are ``None`` on the result.
            central_mu_km3_s2: Two-body mu for the analytic Doppler-rate
                spacecraft acceleration. ``None`` (default) resolves the
                trajectory central body's mu, matching the CLI; ``0.0`` =
                force-free.
            time_span: Absolute ``(start_et_s, end_et_s)`` window;
                defaults to the trajectory span.
            sample_step_s: Sample step, seconds.

        Returns:
            The native ``CommsLinkBudgetResult`` (numpy channels).
        """
        return _native.compute_comms_link_budget(
            trajectory,
            terminal.to_native(),
            comms.to_native(),
            link.to_native(),
            ctx.native,
            rf_propagation=None
            if rf_propagation is None
            else rf_propagation.to_native(),
            modem=None if modem is None else modem.to_native(),
            central_mu_km3_s2=central_mu_km3_s2,
            time_span=time_span,
            sample_step_s=sample_step_s,
        )

    # -- RF-feasible contact windows (C2/C4/C9) ------------------------------

    def contacts(
        self,
        trajectory,
        terminals: list[GroundTerminal],
        comms: CommsSubsystem,
        link: LinkSelection,
        *,
        ctx: Context,
        closure_threshold_db: float = 0.0,
        rf_propagation: RfPropagation | None = None,
        modem: Modem | None = None,
        tracking_limits: TrackingLimits | None = None,
        central_mu_km3_s2: float | None = None,
        attitude: AttitudeTelemetry | None = None,
        time_span: tuple[float, float] | None = None,
        sample_step_s: float = 10.0,
        config=None,
    ):
        """Search RF-feasible contact windows against ground terminals.

        Constraint stack (AND): elevation mask AND link closure AND —
        when ``tracking_limits`` is given — Doppler trackability.

        Args:
            trajectory: Native ``Trajectory``.
            terminals: Ground terminals (one result per terminal, input
                order).
            comms: The spacecraft RF chain.
            link: Unidirectional link selection.
            ctx: Runtime context with a loaded SPICE backend.
            closure_threshold_db: The link closes iff
                ``margin_db >= closure_threshold_db``.
            rf_propagation: Atmospheric model; ``None`` = free space only.
            modem: Optional C4 modem layer.
            tracking_limits: Optional Doppler trackability gate.
            central_mu_km3_s2: Two-body mu for the Doppler-rate term.
                ``None`` (default) resolves the trajectory central body's mu,
                matching the CLI; ``0.0`` = force-free.
            attitude: Optional C9 attitude telemetry driving spacecraft
                antenna pointing; ``None`` = ideal pointing.
            time_span: Absolute ``(start_et_s, end_et_s)`` window;
                defaults to the trajectory span.
            sample_step_s: Coarse search step, seconds.
            config: Optional native ``AccessConfig`` root-finder tuning.

        Returns:
            List of native ``CommsContactsResult``, one per terminal.
        """
        _preflight_contact_batch(1, len(terminals))
        return _native.compute_comms_contacts(
            trajectory,
            [terminal.to_native() for terminal in terminals],
            comms.to_native(),
            link.to_native(),
            ctx.native,
            closure_threshold_db=closure_threshold_db,
            rf_propagation=None
            if rf_propagation is None
            else rf_propagation.to_native(),
            modem=None if modem is None else modem.to_native(),
            tracking_limits=None
            if tracking_limits is None
            else tracking_limits.to_native(),
            central_mu_km3_s2=central_mu_km3_s2,
            attitude=None if attitude is None else attitude.to_native(),
            time_span=time_span,
            sample_step_s=sample_step_s,
            config=config,
        )

    # -- Constellation scheduling (C8) ----------------------------------------

    def schedule(
        self,
        spacecraft: list[ScheduleSpacecraft],
        terminals: list[GroundTerminal],
        link: LinkSelection,
        *,
        ctx: Context,
        closure_threshold_db: float = 0.0,
        rf_propagation: RfPropagation | None = None,
        modem: Modem | None = None,
        central_mu_km3_s2: float | None = None,
        trim_min_contact_s: float | None = None,
        time_span: tuple[float, float] | None = None,
        sample_step_s: float = 10.0,
        config=None,
        max_threads: int | None = None,
    ):
        """Schedule constellation contacts against station capacity.

        The C8 deterministic greedy-priority scheduler over per-station
        antenna counts with setup/teardown gaps; opportunities derive
        from RF-feasible windows per (spacecraft, terminal) pair.

        Args:
            spacecraft: Constellation entries (id, trajectory, comms,
                priority).
            terminals: Ground terminals with scheduling capacity
                (``antenna_count``, ``setup_s``, ``teardown_s``).
            link: The shared unidirectional link selection.
            ctx: Runtime context with a loaded SPICE backend.
            closure_threshold_db: The link closes iff
                ``margin_db >= closure_threshold_db``.
            rf_propagation: Atmospheric model; ``None`` = free space only.
            modem: Optional C4 modem layer.
            central_mu_km3_s2: Two-body mu for the Doppler-rate term.
                ``None`` (default) resolves the trajectory central body's mu,
                matching the CLI; ``0.0`` = force-free.
            trim_min_contact_s: When set, opportunities may be trimmed to
                fit free capacity, down to this floor (seconds).
            time_span: Absolute ``(start_et_s, end_et_s)`` horizon;
                defaults to the INTERSECTION of the trajectory spans.
            sample_step_s: Contact-search sample step, seconds.
            config: Optional native ``AccessConfig`` root-finder tuning.
            max_threads: Thread cap for the rayon contact batch; ``None``
                uses the global pool.

        Returns:
            The native ``CommsScheduleResult`` (scheduled, rejected,
            utilization, metrics).
        """
        _preflight_contact_batch(len(spacecraft), len(terminals))
        return _native.compute_comms_schedule(
            [entry.to_native() for entry in spacecraft],
            [terminal.to_native() for terminal in terminals],
            link.to_native(),
            ctx.native,
            closure_threshold_db=closure_threshold_db,
            rf_propagation=None
            if rf_propagation is None
            else rf_propagation.to_native(),
            modem=None if modem is None else modem.to_native(),
            central_mu_km3_s2=central_mu_km3_s2,
            trim_min_contact_s=trim_min_contact_s,
            time_span=time_span,
            sample_step_s=sample_step_s,
            config=config,
            max_threads=max_threads,
        )
