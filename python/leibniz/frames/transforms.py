from __future__ import annotations

from typing import Any

import numpy as np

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

FRAME_SUN_INERTIAL = "sun_inertial"
FRAME_BODY_INERTIAL = "body_inertial"
FRAME_BODY_ORBITAL_ROTATING = "body_orbital_rotating"
FRAME_BODY_FIXED_ROTATING = "body_fixed_rotating"
FRAME_CR3BP_ROTATING = "cr3bp_rotating"


def _native_frame_backend_available() -> bool:
    return _native is not None and hasattr(_native, "transform_frame_bundle")


def _native_array_frame_backend_available() -> bool:
    return (
        _native is not None
        and hasattr(_native, "transform_frame_bundle_arrays")
        and hasattr(_native, "NativeFrameBundle")
    )


NativeFrameBundle = getattr(_native, "NativeFrameBundle", None) if _native is not None else None


def normalize_frame_type(frame_type: str) -> str:
    return frame_type.strip().lower()


def _require_native_feature(feature: str) -> None:
    if _native is None:
        raise ImportError(
            "Failed to import `leibniz._native`. "
            "Build/install the extension with maturin first."
        ) from _NATIVE_IMPORT_ERROR
    if not hasattr(_native, feature):
        raise ImportError(
            f"The native extension is missing `{feature}`. "
            "Rebuild/install the extension with maturin first."
        )


def _as_f64_vector(name: str, values: list[float] | np.ndarray) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float64)
    if arr.ndim != 1:
        raise ValueError(f"{name} must be a 1D array-like of float64 values")
    return np.ascontiguousarray(arr, dtype=np.float64)


def _as_f64_matrix(name: str, values: list[list[float]] | np.ndarray) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float64)
    if arr.size == 0:
        return np.empty((0, 0), dtype=np.float64)
    if arr.ndim != 2:
        raise ValueError(f"{name} must be a 2D array-like of float64 values")
    return np.ascontiguousarray(arr, dtype=np.float64)


def _pack_body_ephemeris_arrays(
    body_ephemeris: dict[str, list[list[float]]],
) -> tuple[list[str], np.ndarray]:
    body_names = list(body_ephemeris.keys())
    if not body_names:
        return [], np.empty((0, 0, 3), dtype=np.float64)

    body_arrays: list[np.ndarray] = []
    n_times: int | None = None
    for name in body_names:
        arr = _as_f64_matrix(f"body_ephemeris['{name}']", body_ephemeris[name])
        if arr.shape[1] < 3:
            raise ValueError(f"body_ephemeris['{name}'] must have at least 3 columns")
        if n_times is None:
            n_times = arr.shape[0]
        elif arr.shape[0] != n_times:
            raise ValueError(
                f"body_ephemeris['{name}'] length {arr.shape[0]} does not match expected {n_times}"
            )
        cols = min(arr.shape[1], 6)
        body_arrays.append(np.ascontiguousarray(arr[:, :cols], dtype=np.float64))

    return body_names, np.stack(body_arrays, axis=0)


def _prepare_bundle_arrays(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None,
    sample_times_et: list[float] | None,
    trajectory_times_et: list[float] | None,
) -> tuple[list[str], np.ndarray, np.ndarray | None, np.ndarray | None, np.ndarray | None]:
    body_names, body_ephemeris_arr = _pack_body_ephemeris_arrays(body_ephemeris)
    trajectory_states_arr = (
        _as_f64_matrix("trajectory_states", trajectory_states)
        if trajectory_states is not None
        else None
    )
    sample_times_arr = (
        _as_f64_vector("sample_times_et", sample_times_et)
        if sample_times_et is not None
        else None
    )
    trajectory_times_arr = (
        _as_f64_vector("trajectory_times_et", trajectory_times_et)
        if trajectory_times_et is not None
        else None
    )
    return (
        body_names,
        body_ephemeris_arr,
        trajectory_states_arr,
        sample_times_arr,
        trajectory_times_arr,
    )


def _normalize_native_frame_output(out: dict[str, Any]) -> dict[str, Any]:
    gt = out.get("ground_track_terminator")
    normalized_gt = None
    if gt is not None:
        normalized_gt = {
            "lon": np.asarray(gt["lon"], dtype=np.float64),
            "lat": np.asarray(gt["lat"], dtype=np.float64),
            "subsolar_lon": np.asarray(gt["subsolar_lon"], dtype=np.float64),
            "subsolar_lat": np.asarray(gt["subsolar_lat"], dtype=np.float64),
        }

    trajectory_states = out["trajectory_states"]
    return {
        "body_names": list(out["body_names"]),
        "body_ephemeris": np.asarray(out["body_ephemeris"], dtype=np.float64),
        "trajectory_states": (
            None
            if trajectory_states is None
            else np.asarray(trajectory_states, dtype=np.float64)
        ),
        "ground_track_terminator": normalized_gt,
    }


def _unpack_body_ephemeris_arrays(
    body_names: list[str],
    body_ephemeris: np.ndarray,
) -> dict[str, list[list[float]]]:
    arr = np.asarray(body_ephemeris, dtype=np.float64)
    if arr.ndim != 3 or arr.shape[0] != len(body_names) or arr.shape[2] != 3:
        raise ValueError("body_ephemeris must have shape (n_bodies, n_times, 3)")
    return {name: arr[idx].tolist() for idx, name in enumerate(body_names)}


def _groundtrack_to_lists(gt: dict[str, Any] | None) -> dict[str, list[list[float]]] | None:
    if gt is None:
        return None
    return {
        "lon": np.asarray(gt["lon"], dtype=np.float64).tolist(),
        "lat": np.asarray(gt["lat"], dtype=np.float64).tolist(),
        "subsolar_lon": np.asarray(gt["subsolar_lon"], dtype=np.float64).tolist(),
        "subsolar_lat": np.asarray(gt["subsolar_lat"], dtype=np.float64).tolist(),
    }


def apply_frame_arrays(
    body_names: list[str],
    body_ephemeris: np.ndarray,
    trajectory_states: np.ndarray | None,
    frame_type: str,
    reference_body: str,
    sample_times_et: list[float] | np.ndarray | None = None,
    trajectory_times_et: list[float] | np.ndarray | None = None,
    frame_params: dict[str, Any] | None = None,
    n_curve_points: int = 181,
) -> dict[str, Any]:
    _require_native_feature("transform_frame_bundle_arrays")

    normalized_frame = normalize_frame_type(frame_type)
    ref_body = reference_body.lower()
    body_names_out = [str(name) for name in body_names]
    body_ephemeris_arr = np.asarray(body_ephemeris, dtype=np.float64)
    if body_ephemeris_arr.ndim != 3:
        raise ValueError("body_ephemeris must be a 3D float64 array")
    if body_ephemeris_arr.shape[0] != len(body_names_out):
        raise ValueError(
            "body_ephemeris first dimension must match body_names length"
        )
    if body_ephemeris_arr.shape[2] != 3:
        raise ValueError("body_ephemeris last dimension must be 3")

    trajectory_states_arr = (
        None
        if trajectory_states is None
        else _as_f64_matrix("trajectory_states", trajectory_states)
    )
    sample_times_arr = (
        None
        if sample_times_et is None
        else _as_f64_vector("sample_times_et", sample_times_et)
    )
    trajectory_times_arr = (
        None
        if trajectory_times_et is None
        else _as_f64_vector("trajectory_times_et", trajectory_times_et)
    )

    try:
        out = _native.transform_frame_bundle_arrays(
            body_names_out,
            np.ascontiguousarray(body_ephemeris_arr, dtype=np.float64),
            normalized_frame,
            ref_body,
            trajectory_states_arr,
            sample_times_arr,
            trajectory_times_arr,
            dict(frame_params or {}),
            int(n_curve_points),
        )
    except Exception as exc:  # pragma: no cover - native exception passthrough
        raise ValueError(str(exc)) from exc
    return _normalize_native_frame_output(out)


def create_native_frame_bundle(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None = None,
    sample_times_et: list[float] | None = None,
    trajectory_times_et: list[float] | None = None,
) -> Any:
    _require_native_feature("NativeFrameBundle")
    (
        body_names,
        body_ephemeris_arr,
        trajectory_states_arr,
        sample_times_arr,
        trajectory_times_arr,
    ) = _prepare_bundle_arrays(
        body_ephemeris,
        trajectory_states,
        sample_times_et,
        trajectory_times_et,
    )
    try:
        return _native.NativeFrameBundle(
            body_names,
            body_ephemeris_arr,
            trajectory_states_arr,
            sample_times_arr,
            trajectory_times_arr,
        )
    except Exception as exc:  # pragma: no cover - native exception passthrough
        raise ValueError(str(exc)) from exc


def apply_frame(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None,
    frame_type: str,
    reference_body: str,
    sample_times_et: list[float] | None = None,
    trajectory_times_et: list[float] | None = None,
    frame_params: dict[str, Any] | None = None,
    native_bundle: Any | None = None,
) -> dict:
    normalized_frame = normalize_frame_type(frame_type)
    ref_body = reference_body.lower()
    try:
        if native_bundle is not None and hasattr(native_bundle, "transform"):
            out = _normalize_native_frame_output(
                native_bundle.transform(
                    normalized_frame,
                    ref_body,
                    dict(frame_params or {}),
                    181,
                )
            )
        elif _native_array_frame_backend_available():
            (
                body_names,
                body_ephemeris_arr,
                trajectory_states_arr,
                sample_times_arr,
                trajectory_times_arr,
            ) = _prepare_bundle_arrays(
                body_ephemeris,
                trajectory_states,
                sample_times_et,
                trajectory_times_et,
            )
            out = apply_frame_arrays(
                body_names,
                body_ephemeris_arr,
                trajectory_states_arr,
                normalized_frame,
                ref_body,
                sample_times_et=sample_times_arr,
                trajectory_times_et=trajectory_times_arr,
                frame_params=frame_params,
                n_curve_points=181,
            )
        else:
            if _native is None or not hasattr(_native, "transform_frame_bundle"):
                raise ImportError(
                    "Failed to import `leibniz._native`. "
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
        "body_ephemeris": _unpack_body_ephemeris_arrays(
            out["body_names"],
            out["body_ephemeris"],
        )
        if "body_names" in out
        else out["body_ephemeris"],
        "trajectory_states": (
            None
            if out["trajectory_states"] is None
            else np.asarray(out["trajectory_states"], dtype=np.float64).tolist()
        ),
        "ground_track_terminator": (
            _groundtrack_to_lists(out.get("ground_track_terminator"))
            if "body_names" in out
            else out.get("ground_track_terminator")
        ),
    }


def compute_ground_track_terminator(
    body_ephemeris: dict[str, list[list[float]]] | None,
    reference_body: str,
    frame_type: str,
    n_times: int,
    frame_params: dict[str, Any] | None = None,
    n_curve_points: int = 181,
) -> dict[str, list[list[float]]] | None:
    if not body_ephemeris or n_times <= 0:
        return None
    normalized_frame = normalize_frame_type(frame_type)
    ref_body = (reference_body or "").lower()
    if _native is None or not (
        hasattr(_native, "compute_ground_track_terminator")
        or hasattr(_native, "compute_ground_track_terminator_native")
    ):
        raise ImportError(
            "Failed to import `leibniz._native`. "
            "Build/install the extension with maturin first."
        ) from _NATIVE_IMPORT_ERROR
    try:
        compute_ground_track = getattr(
            _native,
            "compute_ground_track_terminator",
            getattr(_native, "compute_ground_track_terminator_native"),
        )
        return compute_ground_track(
            body_ephemeris=body_ephemeris,
            reference_body=ref_body,
            frame_type=normalized_frame,
            n_times=int(n_times),
            frame_params=dict(frame_params or {}),
            n_curve_points=int(n_curve_points),
        )
    except Exception as exc:  # pragma: no cover - native exception passthrough
        raise ValueError(str(exc)) from exc
