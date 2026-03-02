"""Symplectic integrator wrappers backed by `leibniz._native_integrators`."""

from __future__ import annotations

from typing import Callable, Optional

import numpy as np

from leibniz.integrators.base import _Integrator
from leibniz.integrators.types import EventConfig, EventOptions, _Solution

try:
    from leibniz import _native_integrators as _native
except Exception as _exc:  # pragma: no cover - import error path
    try:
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
            "Failed to import `leibniz._native_integrators`. "
            "Build/install the extension with maturin first."
        ) from _NATIVE_IMPORT_ERROR


def _typed_list_to_python(typed_list) -> list:
    """Convert a Numba typed list (possibly nested) to plain Python lists of numpy arrays."""
    result = []
    for item in typed_list:
        if hasattr(item, "__iter__") and not isinstance(item, np.ndarray):
            result.append(_typed_list_to_python(item))
        else:
            result.append(np.asarray(item))
    return result


class _ExtendedSymplectic(_Integrator):
    """High-order explicit symplectic integrator wrapper."""

    def __init__(self, order: int = 6, c_omega_heuristic: float = 20.0, **options):
        if order < 2 or order % 2 != 0:
            raise ValueError(f"Symplectic integrator order must be even and >= 2, got {order}")
        super().__init__(f"Symplectic{order}", **options)
        self._order = int(order)
        self.c_omega_heuristic = float(c_omega_heuristic)

    @property
    def order(self) -> int:
        return self._order

    def validate_system(self, system) -> None:
        super().validate_system(system)
        required_attrs = ["jac_H", "clmo_H", "n_dof"]
        missing_attrs = [attr for attr in required_attrs if not hasattr(system, attr)]
        if missing_attrs:
            raise ValueError(
                "System must provide Hamiltonian structure for symplectic integration. "
                f"Missing attributes: {missing_attrs}"
            )
        if hasattr(system, "dim") and int(system.dim) != 2 * int(system.n_dof):
            raise ValueError(f"System dimension {system.dim} must equal 2 * n_dof = {2 * system.n_dof}")

    def integrate(
        self,
        system,
        y0: np.ndarray,
        t_vals: np.ndarray,
        *,
        event_fn: "Callable[[float, np.ndarray], float] | None" = None,
        event_cfg: EventConfig | None = None,
        event_options: EventOptions | None = None,
        **kwargs,
    ) -> _Solution:
        _require_native()
        y0_arr = np.asarray(y0, dtype=np.float64).ravel()
        t_vals_arr = np.asarray(t_vals, dtype=np.float64).ravel()
        self.validate_inputs(system, y0_arr, t_vals_arr)

        expected_dim = 2 * int(system.n_dof)
        if y0_arr.size != expected_dim:
            raise ValueError(f"Initial state dimension {y0_arr.size} != expected {expected_dim} (2*n_dof)")

        # Event parameters
        direction = 0 if event_cfg is None else int(event_cfg.direction)
        terminal = True if event_cfg is None else bool(event_cfg.terminal)
        xtol = float(event_options.xtol if event_options is not None else 1.0e-12)
        gtol = float(event_options.gtol if event_options is not None else 1.0e-12)

        # Convert Numba typed lists to plain Python lists for FFI
        jac_h_py = _typed_list_to_python(system.jac_H)
        clmo_h_py = [np.asarray(c, dtype=np.uint32) for c in system.clmo_H]

        # Symplectic splitting operators naturally reverse when given negative
        # dt, so we pass the user's time array directly -- no negation needed
        # for backward integration (unlike RK where we must negate the RHS).
        native_result = _native.integrate_symplectic(
            jac_h=jac_h_py,
            clmo_h=clmo_h_py,
            y0=y0_arr,
            t_vals=t_vals_arr,
            order=self._order,
            c_omega_heuristic=self.c_omega_heuristic,
            event_fn=event_fn,
            direction=direction,
            terminal=terminal,
            xtol=xtol,
            gtol=gtol,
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
        ) = native_result

        times_out = np.asarray(times_native, dtype=np.float64)
        states_out = np.asarray(states_native, dtype=np.float64)
        derivs_out = np.asarray(derivs_native, dtype=np.float64)

        return _Solution(times=times_out, states=states_out, derivatives=derivs_out)


class ExtendedSymplectic:
    """Factory for extended symplectic integrators."""

    _map = {2: _ExtendedSymplectic, 4: _ExtendedSymplectic, 6: _ExtendedSymplectic, 8: _ExtendedSymplectic}

    def __new__(cls, order=6, **opts):
        if order not in cls._map:
            raise ValueError("Extended symplectic order not supported")
        return cls._map[order](order=order, **opts)
