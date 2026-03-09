from __future__ import annotations

from typing import Any, Mapping

try:
    from leibniz import _native
except Exception as _exc:  # pragma: no cover - import error path
    try:
        import _native  # type: ignore
    except Exception as _exc2:  # pragma: no cover - import error path
        _native = None
        _NATIVE_IMPORT_ERROR = _exc2
    else:
        _NATIVE_IMPORT_ERROR = None
else:
    _NATIVE_IMPORT_ERROR = None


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
