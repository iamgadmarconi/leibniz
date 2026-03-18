"""Leibniz Astrodynamics Toolkit."""

from importlib import import_module
from typing import Any

from leibniz.errors import EphemerisError, EphemerisUnavailableError, LeibnizError, NativeError, ValidationError
from leibniz.native import NativeBackend
from leibniz.ephemeris import EphemerisService
from leibniz.dynamics.types import SimulationResult
from leibniz.types import SimulationRequest

# Re-export perturbation factories
from leibniz.perturbation import (
    Perturbation,
    J2Perturbation,
    EGM2008Perturbation,
    DragPerturbation,
    SRPPerturbation,
    j2,
    egm2008,
    drag,
    srp,
)

# Re-export trigger and burn factories
from leibniz.maneuver import (
    Trigger,
    Burn,
    AtPeriapsis,
    AtApoapsis,
    AtEpoch,
    AtTrueAnomaly,
    AtAscendingNode,
    AtDescendingNode,
    OnSoiEntry,
    OnSoiExit,
    OnEclipseEntry,
    OnEclipseExit,
    AtClosestApproach,
    burn,
    at_periapsis,
    at_apoapsis,
    at_epoch,
    at_true_anomaly,
    at_ascending_node,
    at_descending_node,
    on_soi_entry,
    on_soi_exit,
    on_eclipse_entry,
    on_eclipse_exit,
    at_closest_approach,
)

__version__ = "0.1.0"

__all__ = [
    # Core classes
    "Leibniz",
    "NativeBackend",
    "EphemerisService",
    # Errors
    "LeibnizError",
    "NativeError",
    "EphemerisError",
    "EphemerisUnavailableError",
    "ValidationError",
    # Types
    "SimulationRequest",
    "SimulationResult",
    # Result types
    "Trajectory",
    "LambertResult",
    "PorkchopResult",
    "FlybyResult",
    "TisserandResult",
    "MGAEnumerateResult",
    "MGAOptimizeResult",
    "ManeuverPlan",
    "Cr3bpOrbit",
    "Cr3bpSystem",
    # Builders & sub-objects
    "Simulation",
    "NBodySimulation",
    "TransferAPI",
    "MGAAPI",
    # Perturbation factories
    "Perturbation",
    "J2Perturbation",
    "EGM2008Perturbation",
    "DragPerturbation",
    "SRPPerturbation",
    "j2",
    "egm2008",
    "drag",
    "srp",
    # Trigger & burn factories
    "Trigger",
    "Burn",
    "burn",
    "at_periapsis",
    "at_apoapsis",
    "at_epoch",
    "at_true_anomaly",
    "at_ascending_node",
    "at_descending_node",
    "on_soi_entry",
    "on_soi_exit",
    "on_eclipse_entry",
    "on_eclipse_exit",
    "at_closest_approach",
    # Integrators (lazy)
    "RungeKutta",
    "AdaptiveRK",
    "ExtendedSymplectic",
    "integrators",
    # Module-level API
    "simulation",
    "nbody",
    "transfers",
    "mga",
    "propagate_custom",
    "cr3bp",
    "plan_maneuver",
    "body_state",
    "body",
    "bodies",
    # Version
    "__version__",
]


# ---------------------------------------------------------------------------
# Lazy singleton for module-level convenience
# ---------------------------------------------------------------------------

_default: Any = None


def _get_default() -> Any:
    global _default
    if _default is None:
        from leibniz.api import Leibniz as _Leibniz
        _default = _Leibniz()
    return _default


# Builder factories (module-level)
def simulation(*args: Any, **kwargs: Any) -> Any:
    """Module-level shortcut for ``Leibniz().simulation(...)``."""
    return _get_default().simulation(*args, **kwargs)


def nbody(*args: Any, **kwargs: Any) -> Any:
    """Module-level shortcut for ``Leibniz().nbody(...)``."""
    return _get_default().nbody(*args, **kwargs)


def propagate_custom(*args: Any, **kwargs: Any) -> Any:
    """Module-level shortcut for ``Leibniz().propagate_custom(...)``."""
    return _get_default().propagate_custom(*args, **kwargs)


def cr3bp(*args: Any, **kwargs: Any) -> Any:
    """Module-level shortcut for ``Leibniz().cr3bp(...)``."""
    return _get_default().cr3bp(*args, **kwargs)


def plan_maneuver(*args: Any, **kwargs: Any) -> Any:
    """Module-level shortcut for ``Leibniz().plan_maneuver(...)``."""
    return _get_default().plan_maneuver(*args, **kwargs)


def body_state(*args: Any, **kwargs: Any) -> Any:
    """Module-level shortcut for ``Leibniz().body_state(...)``."""
    return _get_default().body_state(*args, **kwargs)


def body(*args: Any, **kwargs: Any) -> Any:
    """Module-level shortcut for ``Leibniz().body(...)``."""
    return _get_default().body(*args, **kwargs)


def bodies(*args: Any, **kwargs: Any) -> Any:
    """Module-level shortcut for ``Leibniz().bodies(...)``."""
    return _get_default().bodies(*args, **kwargs)


# Sub-object accessors (module-level, lazily created)
_transfers_singleton: Any = None
_mga_singleton: Any = None


def _get_transfers() -> Any:
    global _transfers_singleton
    if _transfers_singleton is None:
        from leibniz.transfer_api import TransferAPI
        _transfers_singleton = TransferAPI()
    return _transfers_singleton


def _get_mga() -> Any:
    global _mga_singleton
    if _mga_singleton is None:
        from leibniz.mga_api import MGAAPI
        _mga_singleton = MGAAPI()
    return _mga_singleton


# ---------------------------------------------------------------------------
# Lazy attribute loading
# ---------------------------------------------------------------------------

def __getattr__(name: str) -> Any:
    # Lazy Leibniz class import
    if name == "Leibniz":
        from leibniz.api import Leibniz
        return Leibniz
    if name == "Cr3bpSystem":
        from leibniz.api import Cr3bpSystem
        return Cr3bpSystem
    # Builder / sub-object classes
    if name == "Simulation":
        from leibniz.simulation import Simulation
        return Simulation
    if name == "NBodySimulation":
        from leibniz.simulation import NBodySimulation
        return NBodySimulation
    if name == "TransferAPI":
        from leibniz.transfer_api import TransferAPI
        return TransferAPI
    if name == "MGAAPI":
        from leibniz.mga_api import MGAAPI
        return MGAAPI
    # Module-level sub-object instances
    if name == "transfers":
        return _get_transfers()
    if name == "mga":
        return _get_mga()
    # Result types
    _result_types = {
        "Trajectory", "LambertResult", "PorkchopResult", "FlybyResult",
        "TisserandResult", "MGAEnumerateResult", "MGAOptimizeResult",
        "ManeuverPlan", "Cr3bpOrbit",
    }
    if name in _result_types:
        module = import_module("leibniz.results")
        return getattr(module, name)
    # Integrators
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
