from __future__ import annotations

from importlib import import_module
from pathlib import Path
from typing import Any, Mapping

_native = None
_NATIVE_IMPORT_ERROR: Exception | None = None
for _module_name in ("leibniz._native_dev", "leibniz._native", "_native_dev", "_native"):
    try:
        _native = import_module(_module_name)
    except Exception as _exc:  # pragma: no cover - import error path
        _NATIVE_IMPORT_ERROR = _exc
    else:
        _NATIVE_IMPORT_ERROR = None
        break


def _init_spice_backend() -> None:
    """Initialize the native SPICE backend by discovering the CSPICE DLL."""
    if _native is None:
        return
    try:
        import spiceypy
        dll_path = Path(spiceypy.__file__).parent / "utils" / "cspice.dll"
        if dll_path.exists():
            _native.init_spice_backend(str(dll_path))
    except ImportError:
        pass
    except Exception:
        pass


_init_spice_backend()


def require_native() -> None:
    if _native is None:  # pragma: no cover - environment-dependent
        raise ImportError(
            "Failed to import `leibniz._native`. "
            "Build/install the extension with maturin first."
        ) from _NATIVE_IMPORT_ERROR


def list_models() -> list[dict[str, Any]]:
    require_native()
    return _native.list_models()


def validate_equations(equations: list[str], constants: Mapping[str, float] | None = None) -> None:
    require_native()
    _native.validate_equations(list(equations), dict(constants or {}))


def integrate_native(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.integrate_native(*args, **kwargs)


def integrate_jit(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.integrate_jit(*args, **kwargs)


def integrate_nbody(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.integrate_nbody(*args, **kwargs)


def cr3bp_mu_for_system(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.cr3bp_mu_for_system(*args, **kwargs)


def cr3bp_system_info(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.cr3bp_system_info(*args, **kwargs)


def cr3bp_state_geometry(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.cr3bp_state_geometry(*args, **kwargs)


def convert_cr3bp_output(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.convert_cr3bp_output(*args, **kwargs)


def generate_cr3bp_libration_points(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.generate_cr3bp_libration_points(*args, **kwargs)


def generate_cr3bp_initial_condition(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.generate_cr3bp_initial_condition(*args, **kwargs)


def generate_cr3bp_orbit_family(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.generate_cr3bp_orbit_family(*args, **kwargs)


def generate_cr3bp_manifold(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.generate_cr3bp_manifold(*args, **kwargs)


def generate_cr3bp_center_manifold(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.generate_cr3bp_center_manifold(*args, **kwargs)


def generate_cr3bp_center_manifold_map(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.generate_cr3bp_center_manifold_map(*args, **kwargs)


def lift_cr3bp_center_manifold_map_point(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.lift_cr3bp_center_manifold_map_point(*args, **kwargs)


def generate_cr3bp_heteroclinic_connections(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.generate_cr3bp_heteroclinic_connections(*args, **kwargs)


def solve_lambert(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.solve_lambert(*args, **kwargs)


def solve_lambert_porkchop(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.solve_lambert_porkchop(*args, **kwargs)


def solve_mgadsm_global(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.solve_mga_global(*args, **kwargs)


def enumerate_mga_sequences_native(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.enumerate_mga_sequences_native(*args, **kwargs)


def solve_mgadsm(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.solve_mga(*args, **kwargs)


def solve_mga_transfer(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.solve_mga(*args, **kwargs)


def propagate_mga(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.propagate_mga(*args, **kwargs)


def integrate_native_with_maneuvers(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.integrate_native_with_maneuvers(*args, **kwargs)


def integrate_nbody_with_maneuvers(*args: Any, **kwargs: Any) -> Any:
    require_native()
    return _native.integrate_nbody_with_maneuvers(*args, **kwargs)
