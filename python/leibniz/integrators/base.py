"""Abstract interfaces for numerical time integration."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Callable, Optional

import numpy as np

from leibniz.integrators.types import EventConfig, EventOptions, _Solution


class _Integrator(ABC):
    """Define the minimal interface every concrete integrator must satisfy."""

    def __init__(self, name: str, **options):
        self.name = name
        self.options = options

    @property
    @abstractmethod
    def order(self) -> Optional[int]:
        pass

    @abstractmethod
    def integrate(
        self,
        system,
        y0: np.ndarray,
        t_vals: np.ndarray,
        *,
        event_fn: "Callable[[float, np.ndarray], float] | None" = None,
        event_cfg: "EventConfig | None" = None,
        event_options: "EventOptions | None" = None,
        **kwargs,
    ) -> _Solution:
        pass

    def validate_system(self, system) -> None:
        if not hasattr(system, "rhs"):
            raise ValueError(f"System must implement 'rhs' method for {self.name}")
        if not callable(system.rhs):
            raise ValueError(f"System.rhs must be callable for {self.name}")
        if not hasattr(system, "dim"):
            raise ValueError(f"System must define integer 'dim' for {self.name}")

    def validate_inputs(self, system, y0: np.ndarray, t_vals: np.ndarray) -> None:
        self.validate_system(system)

        y0 = np.asarray(y0)
        t_vals = np.asarray(t_vals)

        if y0.ndim != 1:
            raise ValueError("Initial state y0 must be a one-dimensional array")
        if len(y0) != int(system.dim):
            raise ValueError(f"Initial state dimension {len(y0)} != system dimension {system.dim}")
        if t_vals.ndim != 1:
            raise ValueError("t_vals must be one-dimensional")
        if len(t_vals) < 2:
            raise ValueError("Must provide at least 2 time points")
        if not np.all(np.isfinite(t_vals)):
            raise ValueError("Time values must be finite")

        dt = np.diff(t_vals)
        if np.all(dt == 0.0):
            return
        if not (np.all(dt > 0.0) or np.all(dt < 0.0)):
            raise ValueError("Time values must be strictly monotonic (either increasing or decreasing)")

    def __str__(self) -> str:
        return f"LEIBNIZ-{self.name}"

    def __repr__(self) -> str:
        return f"{self.__class__.__name__}(name='{self.name}', options={self.options})"

    def _maybe_constant_solution(self, system, y0: np.ndarray, t_vals: np.ndarray) -> "_Solution | None":
        if t_vals.size >= 2 and np.isclose(t_vals[0], t_vals[-1]):
            f = system.rhs
            deriv0 = np.asarray(f(float(t_vals[0]), np.asarray(y0, dtype=np.float64)), dtype=np.float64)
            states = np.repeat(np.asarray(y0, dtype=np.float64)[None, :], repeats=t_vals.size, axis=0)
            derivs = np.repeat(deriv0[None, :], repeats=t_vals.size, axis=0)
            return _Solution(times=np.asarray(t_vals, dtype=np.float64).copy(), states=states, derivatives=derivs)
        return None

    def _compile_event_function(
        self, event_fn: "Callable[[float, np.ndarray], float] | None"
    ) -> "Callable[[float, np.ndarray], float] | None":
        # Native backend executes Python callbacks directly.
        return event_fn
