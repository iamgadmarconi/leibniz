"""Numerical integrators for dynamical systems."""

from importlib import import_module
from typing import Any

__all__ = ["RungeKutta", "AdaptiveRK", "ExtendedSymplectic"]


def __getattr__(name: str) -> Any:
    if name in ("RungeKutta", "AdaptiveRK"):
        module = import_module("leibniz.integrators.rk")
        return getattr(module, name)
    if name == "ExtendedSymplectic":
        module = import_module("leibniz.integrators.symplectic")
        return getattr(module, name)
    raise AttributeError(f"module 'leibniz.integrators' has no attribute {name!r}")


def __dir__() -> list[str]:
    return sorted(list(globals().keys()) + __all__)
