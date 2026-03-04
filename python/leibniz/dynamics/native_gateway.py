from __future__ import annotations

from typing import Any, Mapping

try:
    from leibniz import _native_integrators as _native
except Exception as _exc:  # pragma: no cover - import error path
    try:
        import _native_integrators as _native  # type: ignore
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
            "Failed to import `leibniz._native_integrators`. "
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
