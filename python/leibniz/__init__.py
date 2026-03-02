"""Python wrappers for native Leibniz integrators."""

from importlib import import_module
from typing import Any

__version__ = "0.1.0"

__all__ = ["RungeKutta", "AdaptiveRK", "ExtendedSymplectic", "integrators", "__version__"]


def __getattr__(name: str) -> Any:
    if name == "integrators":
        return import_module("leibniz.integrators")
    if name in ("RungeKutta", "AdaptiveRK"):
        module = import_module("leibniz.integrators.rk")
        return getattr(module, name)
    if name == "ExtendedSymplectic":
        module = import_module("leibniz.integrators.symplectic")
        return getattr(module, name)
    raise AttributeError(f"module 'leibniz' has no attribute {name!r}")


def __dir__() -> list[str]:
    return sorted(list(globals().keys()) + __all__)
