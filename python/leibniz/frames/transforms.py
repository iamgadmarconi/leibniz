from __future__ import annotations

from typing import Any

import numpy as np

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

FRAME_SUN_INERTIAL = "sun_inertial"
FRAME_BODY_INERTIAL = "body_inertial"
FRAME_BODY_ORBITAL_ROTATING = "body_orbital_rotating"
FRAME_BODY_FIXED_ROTATING = "body_fixed_rotating"
FRAME_CR3BP_ROTATING = "cr3bp_rotating"
FRAME_CR3BP_CENTER = "cr3bp_center"
FRAME_CR3BP_MODAL = "cr3bp_modal"
FRAME_CR3BP_CENTER_MODAL = "cr3bp_center_modal"

# Backward compatibility for older clients/UI.
_FRAME_ALIASES = {
    "body_rotating": FRAME_BODY_ORBITAL_ROTATING,
}


def _native_frame_backend_available() -> bool:
    return _native is not None and hasattr(_native, "transform_frame_bundle")


def normalize_frame_type(frame_type: str) -> str:
    ft = frame_type.strip().lower()
    return _FRAME_ALIASES.get(ft, ft)


def apply_frame(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None,
    frame_type: str,
    reference_body: str,
    sample_times_et: list[float] | None = None,
    trajectory_times_et: list[float] | None = None,
    frame_params: dict[str, Any] | None = None,
) -> dict:
    normalized_frame = normalize_frame_type(frame_type)
    ref_body = reference_body.lower()
    if _native is None or not hasattr(_native, "transform_frame_bundle"):
        raise ImportError(
            "Failed to import `leibniz._native_integrators`. "
            "Build/install the extension with maturin first."
        ) from _NATIVE_IMPORT_ERROR

    sample_times_arr = (
        np.asarray(sample_times_et, dtype=np.float64)
        if sample_times_et is not None
        else None
    )
    trajectory_times_arr = (
        np.asarray(trajectory_times_et, dtype=np.float64)
        if trajectory_times_et is not None
        else None
    )
    try:
        out = _native.transform_frame_bundle(
            body_ephemeris,
            trajectory_states,
            normalized_frame,
            ref_body,
            sample_times_arr,
            trajectory_times_arr,
            dict(frame_params or {}),
            181,
        )
    except Exception as exc:  # pragma: no cover - native exception passthrough
        raise ValueError(str(exc)) from exc
    return {
        "body_ephemeris": out["body_ephemeris"],
        "trajectory_states": out["trajectory_states"],
        "ground_track_terminator": out.get("ground_track_terminator"),
    }


def compute_ground_track_terminator(
    body_ephemeris: dict[str, list[list[float]]] | None,
    reference_body: str,
    frame_type: str,
    n_times: int,
    n_curve_points: int = 181,
) -> dict[str, list[list[float]]] | None:
    if not body_ephemeris or n_times <= 0:
        return None
    normalized_frame = normalize_frame_type(frame_type)
    ref_body = (reference_body or "").lower()
    if _native is None or not hasattr(_native, "compute_ground_track_terminator_native"):
        raise ImportError(
            "Failed to import `leibniz._native_integrators`. "
            "Build/install the extension with maturin first."
        ) from _NATIVE_IMPORT_ERROR
    try:
        return _native.compute_ground_track_terminator_native(
            body_ephemeris,
            ref_body,
            normalized_frame,
            int(n_times),
            int(n_curve_points),
        )
    except Exception as exc:  # pragma: no cover - native exception passthrough
        raise ValueError(str(exc)) from exc
