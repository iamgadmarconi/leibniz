from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(slots=True)
class SimulationResult:
    times: list[float]
    states: list[list[float]]
    derivatives: list[list[float]]
    accepted_steps: int
    rejected_steps: int
    body_ephemeris: dict[str, list[list[float]]] | None = None
    acceleration_diagnostics: dict[str, Any] | None = None
    resolved_maneuver_epochs: list[float] | None = None
