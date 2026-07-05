"""CommsAnalyzer: the comms analysis orchestrator (C10 + N4).

Thin, stateless methods delegating to the ``leibniz._native`` comms
compute functions (the ``CoverageAnalyzer`` shape): every spec dataclass
is lowered via ``to_native()``, the runtime context via ``ctx.native``,
and results come back as the native result classes with numpy channels
already attached. The N4 ``simulate_network`` method is the exception:
it marshals the request as JSON through the SINGLE frozen
``simulate-comms-network`` transport schema shared with the CLI (spec
dataclasses lower via ``to_payload()``) and returns the parsed response
dict — python-vs-CLI parity is bitwise by construction.

FROZEN conventions: ``margin_db = achieved - required`` (a link closes
iff ``margin_db >= closure_threshold_db``; the access switching function
is ``g = closure_threshold_db - margin_db``, g below zero = access);
uplink = ground to space, downlink = space to ground; Doppler
``f_rx = f_tx * (1 - range_rate/c)`` with positive range rate = opening;
time spans are absolute TDB ``et`` seconds past J2000; degrees at the
python boundary; the scheduler and data-flow sim are fully deterministic
(bit-identical replay is a test invariant).
"""

from __future__ import annotations

import json

import leibniz._native as _native

from ..runtime.context import Context
from .specs import (
    AttitudeTelemetry,
    CommsSubsystem,
    DataGeneration,
    GroundTerminal,
    LinkSelection,
    Modem,
    NetworkContentionSpec,
    NetworkDemandSpec,
    NetworkEdgeSpec,
    NetworkNodeSpec,
    PowerSubsystem,
    Recorder,
    RfPropagation,
    ScheduleSpacecraft,
    TrackingLimits,
    _finite,
)

_NETWORK_POLICIES = ("greedy", "min_cost_max_flow", "contact_graph_routing")


class CommsAnalyzer:
    """Orchestrates the five comms operations over the native bindings.

    Usage::

        analyzer = CommsAnalyzer()

        budget   = analyzer.link_budget(traj, terminal, comms, link, ctx=ctx)
        contacts = analyzer.contacts(traj, [terminal], comms, link, ctx=ctx)
        sim      = analyzer.simulate(traj, terminal, comms, link,
                                     recorder, generation, ctx=ctx)
        schedule = analyzer.schedule(spacecraft, [terminal], link, ctx=ctx)
        network  = analyzer.simulate_network(nodes, edges, demands, ctx=ctx,
                                             time_span_et_s=(0.0, 5400.0),
                                             sample_step_s=60.0)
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
            rf_propagation=None if rf_propagation is None else rf_propagation.to_native(),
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
        return _native.compute_comms_contacts(
            trajectory,
            [terminal.to_native() for terminal in terminals],
            comms.to_native(),
            link.to_native(),
            ctx.native,
            closure_threshold_db=closure_threshold_db,
            rf_propagation=None if rf_propagation is None else rf_propagation.to_native(),
            modem=None if modem is None else modem.to_native(),
            tracking_limits=None if tracking_limits is None else tracking_limits.to_native(),
            central_mu_km3_s2=central_mu_km3_s2,
            attitude=None if attitude is None else attitude.to_native(),
            time_span=time_span,
            sample_step_s=sample_step_s,
            config=config,
        )

    # -- Data-flow simulation (C6/C7/C8) -------------------------------------

    def simulate(
        self,
        trajectory,
        terminal: GroundTerminal,
        comms: CommsSubsystem,
        link: LinkSelection,
        recorder: Recorder,
        generation: DataGeneration,
        *,
        ctx: Context,
        closure_threshold_db: float = 0.0,
        rf_propagation: RfPropagation | None = None,
        modem: Modem | None = None,
        central_mu_km3_s2: float | None = None,
        sim_step_s: float | None = None,
        overhead_efficiency: float = 1.0,
        power: PowerSubsystem | None = None,
        schedule: list[tuple[float, float]] | None = None,
        attitude: AttitudeTelemetry | None = None,
        time_span: tuple[float, float] | None = None,
        sample_step_s: float = 10.0,
        config=None,
    ):
        """Run the comms data-flow simulation against ONE ground terminal.

        Recorder fill/drain over RF-feasible contact windows, with the
        FROZEN throughput convention: achieved bits integrate
        ``rate * (1 - FER)`` over scheduled INTERSECT link-closed
        intervals; ``overhead_efficiency`` in (0, 1] scales the drained
        volume only. Fully deterministic.

        Args:
            trajectory: Native ``Trajectory``.
            terminal: The ground terminal.
            comms: The spacecraft RF chain.
            link: Unidirectional link selection.
            recorder: Onboard recorder spec (bits).
            generation: Data-generation profile (bit/s).
            ctx: Runtime context with a loaded SPICE backend.
            closure_threshold_db: The link closes iff
                ``margin_db >= closure_threshold_db``.
            rf_propagation: Atmospheric model; ``None`` = free space only.
            modem: Optional C4 modem layer.
            central_mu_km3_s2: Two-body mu for the Doppler-rate term.
                ``None`` (default) resolves the trajectory central body's mu,
                matching the CLI; ``0.0`` = force-free.
            sim_step_s: Simulation march step, seconds; ``None`` marches
                on the contact sample grid.
            overhead_efficiency: Protocol overhead as a single efficiency
                factor in (0, 1].
            power: Optional C7 power subsystem (transmit gating); the
                power channels are ``None`` on the result when absent.
            schedule: Optional absolute ``(start_et_s, end_et_s)``
                scheduled intervals (C8 gate); an empty list means the
                drain is never scheduled.
            attitude: Optional C9 attitude telemetry; ``None`` = ideal
                pointing.
            time_span: Absolute ``(start_et_s, end_et_s)`` window;
                defaults to the trajectory span.
            sample_step_s: Contact-search sample step, seconds.
            config: Optional native ``AccessConfig`` root-finder tuning.

        Returns:
            The native ``CommsSimulationResult`` (numpy channels).
        """
        return _native.simulate_comms(
            trajectory,
            terminal.to_native(),
            comms.to_native(),
            link.to_native(),
            recorder.to_native(),
            generation.to_native(),
            ctx.native,
            closure_threshold_db=closure_threshold_db,
            rf_propagation=None if rf_propagation is None else rf_propagation.to_native(),
            modem=None if modem is None else modem.to_native(),
            central_mu_km3_s2=central_mu_km3_s2,
            sim_step_s=sim_step_s,
            overhead_efficiency=overhead_efficiency,
            power=None if power is None else power.to_native(),
            schedule=None if schedule is None else [(float(s), float(e)) for s, e in schedule],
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
        return _native.compute_comms_schedule(
            [entry.to_native() for entry in spacecraft],
            [terminal.to_native() for terminal in terminals],
            link.to_native(),
            ctx.native,
            closure_threshold_db=closure_threshold_db,
            rf_propagation=None if rf_propagation is None else rf_propagation.to_native(),
            modem=None if modem is None else modem.to_native(),
            central_mu_km3_s2=central_mu_km3_s2,
            trim_min_contact_s=trim_min_contact_s,
            time_span=time_span,
            sample_step_s=sample_step_s,
            config=config,
            max_threads=max_threads,
        )

    # -- Store-and-forward network simulation (N4) -----------------------------

    def simulate_network(
        self,
        nodes: list[NetworkNodeSpec],
        edges: list[NetworkEdgeSpec],
        demands: list[NetworkDemandSpec],
        *,
        ctx: Context,
        time_span_et_s: tuple[float, float],
        sample_step_s: float,
        policy: str = "greedy",
        contention: NetworkContentionSpec | None = None,
        sim_step_s: float | None = None,
        overhead_efficiency: float = 1.0,
    ) -> dict:
        """Run the multi-node store-and-forward network simulation (N4).

        Marshals the request through the SINGLE frozen
        ``simulate-comms-network`` transport schema shared with the CLI
        (``leibniz_config::dto::comms::CommsNetworkDto``) and returns the
        parsed response dict. FROZEN conventions: INTEGER-BIT accounting
        (the conservation identity ``generated == delivered +
        in_transit_end + dropped`` holds EXACTLY on zero initial fills);
        per-destination buffers (ground = effectively infinite
        source/sink, spacecraft = finite recorders); uplink = ground to
        space, downlink = space to ground, crosslink = space to space;
        ``margin_db = achieved - required`` with closure iff
        ``margin_db >= closure_threshold_db``; times are absolute TDB
        ``et`` seconds; fully deterministic (bit-identical replay is a
        test invariant).

        Args:
            nodes: :class:`NetworkNodeSpec` entries (unique ids; the
                spacecraft nodes may carry C7 power blocks — ground Tx
                is UNGATED by the frozen convention).
            edges: :class:`NetworkEdgeSpec` entries, each embedding
                exactly one ground-contact or crosslink engine-spec
                fragment plus the N4 duplex flag and contention
                priority.
            demands: :class:`NetworkDemandSpec` entries (origin,
                final destination, C6 generation profile).
            ctx: Runtime context with a loaded SPICE backend.
            time_span_et_s: Shared absolute ``(start_et_s, end_et_s)``
                span copied into EVERY embedded engine request (the
                FROZEN one-shared-sim-grid rule).
            sample_step_s: Shared contact-search sample step, seconds.
            policy: ``"greedy"``, ``"min_cost_max_flow"``, or
                ``"contact_graph_routing"``.
            contention: Optional :class:`NetworkContentionSpec` putting
                receiving nodes under (Tx node x Rx antenna) contention.
            sim_step_s: Optional data-flow march step, seconds; ``None``
                marches on the contact sample grid.
            overhead_efficiency: Protocol overhead as a single
                efficiency factor in (0, 1].

        Returns:
            The response dict: ``times_et_s``, per-edge reports
            (windows, ``rate_bps``, ``closed``,
            ``transferred_bits_step`` whole bits, duplex echo),
            ``buffers`` fill series, ``latency`` rows, ``power``
            reports, the optional ``schedule`` report, and the exact
            integer-bit ``summary`` (numpy-friendly lists throughout).
        """
        if policy not in _NETWORK_POLICIES:
            raise ValueError(
                f"unknown routing policy '{policy}'; expected one of "
                f"{list(_NETWORK_POLICIES)}"
            )
        payload: dict = {
            "nodes": [node.to_payload() for node in nodes],
            "edges": [edge.to_payload() for edge in edges],
            "demands": [demand.to_payload() for demand in demands],
            "policy": policy,
            "time_span_et_s": [
                _finite(time_span_et_s[0], "time_span_et_s[0]"),
                _finite(time_span_et_s[1], "time_span_et_s[1]"),
            ],
            "sample_step_s": _finite(sample_step_s, "sample_step_s"),
            "overhead_efficiency": _finite(overhead_efficiency, "overhead_efficiency"),
        }
        if contention is not None:
            payload["contention"] = contention.to_payload()
        if sim_step_s is not None:
            payload["sim_step_s"] = _finite(sim_step_s, "sim_step_s")
        try:
            # allow_nan=False is the transport backstop: the spec
            # scalars are already checked field-by-field above, but the
            # raw ground/crosslink engine fragments stay unvalidated
            # dicts — a NaN/inf there would otherwise serialize as the
            # non-standard `NaN`/`Infinity` JSON tokens and die deep in
            # serde with a useless `/spec` parse error.
            request = json.dumps(payload, allow_nan=False)
        except ValueError as error:
            raise ValueError(
                "the network request contains a non-finite float (NaN/Infinity "
                "is not valid JSON); check the raw ground/crosslink engine-spec "
                "fragments"
            ) from error
        return json.loads(_native.simulate_comms_network(request, ctx.native))
