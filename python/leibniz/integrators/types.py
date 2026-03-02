from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Union

import numpy as np


@dataclass(frozen=True)
class EventConfig:
    """Event detection behavior."""

    direction: int = 0
    terminal: bool = True

    def __post_init__(self) -> None:
        if self.direction not in (-1, 0, 1):
            raise ValueError(
                f"event direction must be -1, 0, or 1; got {self.direction!r}"
            )


@dataclass(frozen=True)
class EventOptions:
    """Event refinement tolerances."""

    xtol: float = 1.0e-12
    gtol: float = 1.0e-12

    def __post_init__(self) -> None:
        if not np.isfinite(self.xtol) or self.xtol <= 0.0:
            raise ValueError(f"xtol must be finite and > 0; got {self.xtol!r}")
        if not np.isfinite(self.gtol) or self.gtol <= 0.0:
            raise ValueError(f"gtol must be finite and > 0; got {self.gtol!r}")


@dataclass
class _Solution:
    """Discrete integrator output with optional dense interpolation support."""

    times: np.ndarray
    states: np.ndarray
    derivatives: Optional[np.ndarray] = None

    def __post_init__(self) -> None:
        self.times = np.asarray(self.times, dtype=np.float64)
        self.states = np.asarray(self.states, dtype=np.float64)
        if self.derivatives is not None:
            self.derivatives = np.asarray(self.derivatives, dtype=np.float64)

        if self.times.ndim != 1:
            raise ValueError(f"times must be 1D, got shape {self.times.shape}")
        if self.states.ndim != 2:
            raise ValueError(f"states must be 2D, got shape {self.states.shape}")
        if self.times.size != self.states.shape[0]:
            raise ValueError(
                "times and states must have the same length; "
                f"got {self.times.size} and {self.states.shape[0]}"
            )
        if not np.all(np.isfinite(self.times)):
            raise ValueError("times must contain only finite values")
        if not np.all(np.isfinite(self.states)):
            raise ValueError("states must contain only finite values")

        if self.derivatives is not None:
            if self.derivatives.ndim != 2:
                raise ValueError(
                    "derivatives must be 2D when provided, "
                    f"got shape {self.derivatives.shape}"
                )
            if self.derivatives.shape != self.states.shape:
                raise ValueError(
                    "derivatives shape must match states shape; "
                    f"got {self.derivatives.shape} and {self.states.shape}"
                )
            if not np.all(np.isfinite(self.derivatives)):
                raise ValueError("derivatives must contain only finite values")

    def interpolate(self, t: Union[np.ndarray, float]) -> np.ndarray:
        """Interpolate states at intermediate times.

        Uses cubic Hermite interpolation when derivatives are available,
        otherwise falls back to linear interpolation.
        """

        t_arr = np.atleast_1d(np.asarray(t, dtype=np.float64))

        if self.times.size == 0:
            raise ValueError("cannot interpolate an empty solution")

        # Handle constant-time short-circuit results robustly.
        if np.allclose(self.times, self.times[0]):
            if np.any(np.abs(t_arr - self.times[0]) > 0.0):
                raise ValueError("interpolation times must lie within the solution interval")
            y_const = np.repeat(self.states[[0]], repeats=t_arr.size, axis=0)
            return y_const[0] if np.isscalar(t) else y_const

        ascending = self.times[0] <= self.times[-1]
        t_min = self.times[0] if ascending else self.times[-1]
        t_max = self.times[-1] if ascending else self.times[0]

        if np.any(t_arr < t_min) or np.any(t_arr > t_max):
            raise ValueError("interpolation times must lie within the solution interval")

        n_dim = self.states.shape[1]
        y_out = np.empty((t_arr.size, n_dim), dtype=self.states.dtype)

        if ascending:
            idxs = np.searchsorted(self.times, t_arr, side="right") - 1
        else:
            idxs = np.searchsorted(-self.times, -t_arr, side="right") - 1
        idxs = np.clip(idxs, 0, self.times.size - 2)

        t0 = self.times[idxs]
        t1 = self.times[idxs + 1]
        y0 = self.states[idxs]
        y1 = self.states[idxs + 1]
        h = t1 - t0
        s = (t_arr - t0) / h

        if self.derivatives is None:
            y_out[:] = y0 + ((y1 - y0).T * s).T
        else:
            f0 = self.derivatives[idxs]
            f1 = self.derivatives[idxs + 1]

            s2 = s * s
            s3 = s2 * s
            h00 = 2.0 * s3 - 3.0 * s2 + 1.0
            h10 = s3 - 2.0 * s2 + s
            h01 = -2.0 * s3 + 3.0 * s2
            h11 = s3 - s2

            y_out[:] = (
                (h00[:, None] * y0)
                + (h10[:, None] * (h[:, None] * f0))
                + (h01[:, None] * y1)
                + (h11[:, None] * (h[:, None] * f1))
            )

        return y_out[0] if np.isscalar(t) else y_out


# Backward-compatible public alias.
Solution = _Solution
