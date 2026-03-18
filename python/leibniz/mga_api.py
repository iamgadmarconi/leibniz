"""MGA sub-object for the Leibniz composable API.

Stateless — all dependencies come from singletons, so this can be used
at module level without a ``Leibniz`` instance::

    import leibniz
    seqs = leibniz.mga.enumerate("earth", "jupiter")
    result = leibniz.mga.optimize(["earth", "venus", "earth", "jupiter"],
                                   ("2025-01-01", "2026-01-01"))
"""

from __future__ import annotations

from typing import Any

import numpy as np

from .results import (
    MGAEnumerateResult,
    MGAOptimizeResult,
    Trajectory,
)


class MGAAPI:
    """MGA/MGADSM enumeration, optimization, and propagation."""

    def enumerate(
        self,
        departure_body: str = "earth",
        arrival_body: str = "jupiter",
        *,
        flyby_candidates: list[str] | None = None,
        max_flybys: int = 2,
        allow_resonant: bool = False,
    ) -> MGAEnumerateResult:
        """Enumerate candidate MGA flyby sequences."""
        from .transfers.mga import enumerate_mgadsm_sequences
        from .types import MGAEnumerateRequest

        req = MGAEnumerateRequest(
            departure_body=departure_body,
            arrival_body=arrival_body,
            flyby_candidates=flyby_candidates or ["venus", "earth", "mars"],
            max_flybys=max_flybys,
            allow_resonant=allow_resonant,
        )
        raw = enumerate_mgadsm_sequences(req)
        return MGAEnumerateResult._from_raw(raw)

    def optimize(
        self,
        sequence: list[str],
        launch_window: tuple[str, str],
        *,
        trajectory_model: str = "mgadsm",
        mission_mode: str = "total_dv_orbit_insertion",
        **kwargs: Any,
    ) -> MGAOptimizeResult:
        """Optimize an MGA/MGADSM trajectory."""
        from .transfers.mga import optimize_mgadsm_sequence
        from .types import MGADSMOptimizeRequest

        req = MGADSMOptimizeRequest(
            sequence=sequence,
            launch_window=list(launch_window),
            trajectory_model=trajectory_model,
            mission_mode=mission_mode,
            **kwargs,
        )
        raw = optimize_mgadsm_sequence(req)
        return MGAOptimizeResult._from_raw(raw)

    def propagate(
        self,
        solution: dict[str, Any],
        *,
        samples_per_leg: int = 300,
    ) -> Trajectory:
        """Propagate an optimized MGA solution as heliocentric arcs."""
        from .transfers.mga import propagate_mga_solution
        from .types import MGAPropagateRequest

        req = MGAPropagateRequest(**solution, samples_per_leg=samples_per_leg)
        raw = propagate_mga_solution(req)
        times = np.asarray(raw["times"], dtype=np.float64)
        states = np.asarray(raw["states"], dtype=np.float64)
        body_eph = None
        if raw.get("body_ephemeris"):
            body_eph = {
                k: np.asarray(v) for k, v in raw["body_ephemeris"].items()
            }
        return Trajectory(
            times=times,
            states=states,
            derivatives=np.zeros_like(states),
            accepted_steps=0,
            rejected_steps=0,
            body_ephemeris=body_eph,
        )
