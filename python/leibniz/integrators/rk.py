"""Runge-Kutta integrator wrappers backed by `leibniz._native_integrators`."""

from __future__ import annotations

import inspect
from typing import Callable, Optional

import numpy as np

from leibniz.integrators.base import _Integrator
from leibniz.integrators.types import EventConfig, EventOptions, _Solution

try:
    from leibniz import _native_integrators as _native
except Exception as _exc:  # pragma: no cover - import error path
    try:
        # Backward compatibility for environments still exposing top-level module.
        import _native_integrators as _native # type: ignore
    except Exception as _exc2:  # pragma: no cover - import error path
        _native = None
        _NATIVE_IMPORT_ERROR = _exc2
    else:
        _NATIVE_IMPORT_ERROR = None
else:
    _NATIVE_IMPORT_ERROR = None


def _require_native() -> None:
    if _native is None:  # pragma: no cover - environment-dependent
        raise ImportError(
            "Failed to import `leibniz._native_integrators`. Build/install the extension with maturin first."
        ) from _NATIVE_IMPORT_ERROR


def _as_float64_1d(name: str, value: np.ndarray) -> np.ndarray:
    arr = np.asarray(value, dtype=np.float64)
    if arr.ndim != 1:
        raise ValueError(f"{name} must be one-dimensional")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} must contain only finite values")
    return arr


def _event_params(
    event_cfg: EventConfig | None, event_options: EventOptions | None
) -> tuple[int, bool, float, float]:
    direction = 0 if event_cfg is None else int(event_cfg.direction)
    terminal = True if event_cfg is None else bool(event_cfg.terminal)
    xtol = float(1.0e-12 if event_options is None else event_options.xtol)
    gtol = float(1.0e-12 if event_options is None else event_options.gtol)
    return direction, terminal, xtol, gtol


def _prepare_directional_callbacks(
    rhs: Callable[[float, np.ndarray], np.ndarray],
    t_vals: np.ndarray,
    event_fn: "Callable[[float, np.ndarray], float] | None",
    direction: int,
) -> tuple[int, np.ndarray, Callable[[float, np.ndarray], np.ndarray], Optional[Callable[[float, np.ndarray], float]], int]:
    fwd = 1 if t_vals[-1] >= t_vals[0] else -1
    t_vals_int = t_vals if fwd == 1 else -t_vals
    direction_int = direction * fwd

    if fwd == 1:
        return fwd, t_vals_int, rhs, event_fn, direction_int

    def rhs_int(t_int: float, y: np.ndarray) -> np.ndarray:
        y_arr = np.asarray(y, dtype=np.float64)
        return -np.asarray(rhs(-float(t_int), y_arr), dtype=np.float64)

    if event_fn is None:
        return fwd, t_vals_int, rhs_int, None, direction_int

    def event_int(t_int: float, y: np.ndarray) -> float:
        y_arr = np.asarray(y, dtype=np.float64)
        return float(event_fn(-float(t_int), y_arr))

    return fwd, t_vals_int, rhs_int, event_int, direction_int


def _parse_native_result(
    result_tuple,
    fwd: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, int, int, bool, float | None, np.ndarray | None]:
    times, states, derivs, accepted, rejected, event_hit, event_time, event_state = result_tuple
    times_arr = np.asarray(times, dtype=np.float64)
    states_arr = np.asarray(states, dtype=np.float64)
    derivs_arr = np.asarray(derivs, dtype=np.float64)
    event_state_arr = None if event_state is None else np.asarray(event_state, dtype=np.float64)
    event_time_val = None if event_time is None else float(event_time)

    if fwd < 0:
        times_arr = -times_arr
        derivs_arr = -derivs_arr
        if event_time_val is not None:
            event_time_val = -event_time_val

    return (
        times_arr,
        states_arr,
        derivs_arr,
        int(accepted),
        int(rejected),
        bool(event_hit),
        event_time_val,
        event_state_arr,
    )


def _resample_adaptive_result_to_eval_grid(
    times_native: np.ndarray,
    states_native: np.ndarray,
    derivs_native: np.ndarray,
    t_eval: np.ndarray,
    rhs: Callable[[float, np.ndarray], np.ndarray],
    *,
    terminal: bool,
    event_hit: bool,
    event_time: float | None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project native adaptive traces onto API-facing evaluation times."""

    trace = _Solution(times=times_native, states=states_native, derivatives=derivs_native)
    t_out = np.asarray(t_eval, dtype=np.float64)

    if terminal and event_hit and event_time is not None:
        if t_out[0] <= t_out[-1]:
            keep_mask = t_out <= event_time
        else:
            keep_mask = t_out >= event_time
        t_out = t_out[keep_mask]

        if t_out.size == 0:
            t_out = np.array([event_time], dtype=np.float64)
        elif np.isclose(t_out[-1], event_time, rtol=0.0, atol=1.0e-12):
            t_out = t_out.copy()
            t_out[-1] = event_time
        else:
            t_out = np.concatenate((t_out, np.array([event_time], dtype=np.float64)))

    states_out = np.asarray(trace.interpolate(t_out), dtype=np.float64)
    if states_out.ndim == 1:
        states_out = states_out[None, :]

    derivs_out = np.asarray(
        [np.asarray(rhs(float(ti), yi), dtype=np.float64) for ti, yi in zip(t_out, states_out)],
        dtype=np.float64,
    )
    return t_out, states_out, derivs_out


class _RungeKuttaBase(_Integrator):
    _p: int = 0

    @property
    def order(self) -> int:
        return self._p

    def _build_rhs_wrapper(self, system) -> Callable[[float, np.ndarray], np.ndarray]:
        rhs_func = system.rhs
        sig = inspect.signature(rhs_func)
        if len(sig.parameters) < 2:
            raise ValueError("System.rhs must have signature (t, y)")
        return rhs_func


class _FixedStepRK(_RungeKuttaBase):
    def __init__(self, name: str, order: int, **options):
        self._p = order
        super().__init__(name, **options)

    def integrate(
        self,
        system,
        y0: np.ndarray,
        t_vals: np.ndarray,
        *,
        event_fn=None,
        event_cfg: EventConfig | None = None,
        event_options: EventOptions | None = None,
        **kwargs,
    ) -> _Solution:
        _require_native()
        y0_arr = _as_float64_1d("y0", y0)
        t_vals_arr = _as_float64_1d("t_vals", t_vals)
        self.validate_inputs(system, y0_arr, t_vals_arr)

        constant_sol = self._maybe_constant_solution(system, y0_arr, t_vals_arr)
        if constant_sol is not None:
            return constant_sol

        rhs = self._build_rhs_wrapper(system)
        direction, terminal, xtol, gtol = _event_params(event_cfg, event_options)
        event_cb = self._compile_event_function(event_fn) if event_fn is not None else None
        fwd, t_vals_int, rhs_int, event_int, direction_int = _prepare_directional_callbacks(
            rhs, t_vals_arr, event_cb, direction
        )

        native_result = _native.integrate_fixed(
            rhs=rhs_int,
            y0=y0_arr,
            t_vals=t_vals_int,
            order=int(self._p),
            event_fn=event_int,
            direction=int(direction_int),
            terminal=bool(terminal),
            xtol=float(xtol),
            gtol=float(gtol),
        )
        (
            times_native,
            states_native,
            derivs_native,
            _accepted,
            _rejected,
            _event_hit,
            _event_time,
            _event_state,
        ) = _parse_native_result(native_result, fwd)
        return _Solution(times=times_native, states=states_native, derivatives=derivs_native)


class _RK4(_FixedStepRK):
    def __init__(self, **opts):
        super().__init__("_RK4", 4, **opts)


class _RK6(_FixedStepRK):
    def __init__(self, **opts):
        super().__init__("_RK6", 6, **opts)


class _RK8(_FixedStepRK):
    def __init__(self, **opts):
        super().__init__("_RK8", 8, **opts)


class _AdaptiveStepRK(_RungeKuttaBase):
    SAFETY = 0.9
    MIN_FACTOR = 0.2
    MAX_FACTOR = 10.0

    def __init__(
        self,
        name: str = "AdaptiveRK",
        rtol: float = 1.0e-9,
        atol: float = 1.0e-9,
        max_step: float = np.inf,
        min_step: Optional[float] = None,
        **options,
    ):
        super().__init__(name, **options)
        self._rtol = float(rtol)
        self._atol = float(atol)
        self._max_step = float(max_step)
        self._min_step = float(10.0 * np.finfo(float).eps if min_step is None else min_step)


class _RK45(_AdaptiveStepRK):
    _p = 5

    def __init__(self, **opts):
        super().__init__("_RK45", **opts)

    def integrate(
        self,
        system,
        y0: np.ndarray,
        t_vals: np.ndarray,
        *,
        event_fn=None,
        event_cfg: EventConfig | None = None,
        event_options: EventOptions | None = None,
        **kwargs,
    ) -> _Solution:
        _require_native()
        y0_arr = _as_float64_1d("y0", y0)
        t_vals_arr = _as_float64_1d("t_vals", t_vals)
        self.validate_inputs(system, y0_arr, t_vals_arr)

        constant_sol = self._maybe_constant_solution(system, y0_arr, t_vals_arr)
        if constant_sol is not None:
            return constant_sol

        rhs = self._build_rhs_wrapper(system)
        direction, terminal, xtol, gtol = _event_params(event_cfg, event_options)
        event_cb = self._compile_event_function(event_fn) if event_fn is not None else None
        fwd, t_vals_int, rhs_int, event_int, direction_int = _prepare_directional_callbacks(
            rhs, t_vals_arr, event_cb, direction
        )

        native_result = _native.integrate_rk45(
            rhs=rhs_int,
            y0=y0_arr,
            t_eval=t_vals_int,
            rtol=float(self._rtol),
            atol=float(self._atol),
            max_step=float(self._max_step),
            min_step=float(self._min_step),
            max_steps=int(kwargs.get("max_steps", 1_000_000)),
            event_fn=event_int,
            direction=int(direction_int),
            terminal=bool(terminal),
            xtol=float(xtol),
            gtol=float(gtol),
        )
        (
            times_native,
            states_native,
            derivs_native,
            _accepted,
            _rejected,
            event_hit,
            event_time,
            _event_state,
        ) = _parse_native_result(native_result, fwd)
        if event_fn is not None:
            times_native, states_native, derivs_native = _resample_adaptive_result_to_eval_grid(
                times_native,
                states_native,
                derivs_native,
                t_vals_arr,
                rhs,
                terminal=bool(terminal),
                event_hit=event_hit,
                event_time=event_time,
            )
        return _Solution(times=times_native, states=states_native, derivatives=derivs_native)


class _DOP853(_AdaptiveStepRK):
    _p = 8

    def __init__(self, **opts):
        super().__init__("_DOP853", **opts)

    def integrate(
        self,
        system,
        y0: np.ndarray,
        t_vals: np.ndarray,
        *,
        event_fn=None,
        event_cfg: EventConfig | None = None,
        event_options: EventOptions | None = None,
        **kwargs,
    ) -> _Solution:
        _require_native()
        y0_arr = _as_float64_1d("y0", y0)
        t_vals_arr = _as_float64_1d("t_vals", t_vals)
        self.validate_inputs(system, y0_arr, t_vals_arr)

        constant_sol = self._maybe_constant_solution(system, y0_arr, t_vals_arr)
        if constant_sol is not None:
            return constant_sol

        rhs = self._build_rhs_wrapper(system)
        direction, terminal, xtol, gtol = _event_params(event_cfg, event_options)
        event_cb = self._compile_event_function(event_fn) if event_fn is not None else None
        fwd, t_vals_int, rhs_int, event_int, direction_int = _prepare_directional_callbacks(
            rhs, t_vals_arr, event_cb, direction
        )

        native_result = _native.integrate_dop853(
            rhs=rhs_int,
            y0=y0_arr,
            t_eval=t_vals_int,
            rtol=float(self._rtol),
            atol=float(self._atol),
            max_step=float(self._max_step),
            min_step=float(self._min_step),
            max_steps=int(kwargs.get("max_steps", 1_000_000)),
            event_fn=event_int,
            direction=int(direction_int),
            terminal=bool(terminal),
            xtol=float(xtol),
            gtol=float(gtol),
        )
        (
            times_native,
            states_native,
            derivs_native,
            _accepted,
            _rejected,
            event_hit,
            event_time,
            _event_state,
        ) = _parse_native_result(native_result, fwd)
        if event_fn is not None:
            times_native, states_native, derivs_native = _resample_adaptive_result_to_eval_grid(
                times_native,
                states_native,
                derivs_native,
                t_vals_arr,
                rhs,
                terminal=bool(terminal),
                event_hit=event_hit,
                event_time=event_time,
            )
        return _Solution(times=times_native, states=states_native, derivatives=derivs_native)


class FixedRK:
    _map = {4: _RK4, 6: _RK6, 8: _RK8}

    def __new__(cls, order=4, **opts):
        if order not in cls._map:
            raise ValueError("RK order must be 4, 6, or 8")
        return cls._map[order](**opts)


class AdaptiveRK:
    _map = {5: _RK45, 8: _DOP853}

    def __new__(cls, order=5, **opts):
        if order not in cls._map:
            raise ValueError("Adaptive RK order not supported")
        return cls._map[order](**opts)


class RungeKutta:
    _map = {4: FixedRK, 45: AdaptiveRK, 6: FixedRK, 8: FixedRK, 853: AdaptiveRK}

    def __new__(cls, order=4, **opts):
        if order not in cls._map:
            raise ValueError("Runge-Kutta order not supported")

        factory_class = cls._map[order]
        if order in (45, 853):
            _order = 5 if order == 45 else 8
        else:
            _order = order
        return factory_class(order=_order, **opts)
