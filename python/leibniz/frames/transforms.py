from __future__ import annotations

import os
from typing import Any

import numpy as np
import spiceypy

from leibniz.astro import load_kernels, validate_body_fixed_frame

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
FRAME_CR3BP_CENTER = "cr3bp_center"
FRAME_CR3BP_MODAL = "cr3bp_modal"
FRAME_CR3BP_CENTER_MODAL = "cr3bp_center_modal"

# Backward compatibility for older clients/UI.
_FRAME_ALIASES = {
    "body_rotating": FRAME_BODY_ORBITAL_ROTATING,
}


def _native_frame_backend_available() -> bool:
    return _native is not None and hasattr(_native, "transform_frame_bundle")


def _use_python_frame_fallback() -> bool:
    return os.getenv("LEIBNIZ_FRAME_PY_FALLBACK", "").strip().lower() in {"1", "true", "yes"}


def normalize_frame_type(frame_type: str) -> str:
    ft = frame_type.strip().lower()
    return _FRAME_ALIASES.get(ft, ft)


def _native_frame_key(normalized_frame: str) -> str:
    return (
        "body_rotating"
        if normalized_frame == FRAME_BODY_ORBITAL_ROTATING
        else normalized_frame
    )


def interpolate_ref_positions(
    ref_positions: list[list[float]], n_ref: int, n_traj: int
) -> np.ndarray:
    """Linearly interpolate reference body positions to match trajectory length."""
    ref_arr = np.array(ref_positions, dtype=np.float64)
    out = np.empty((n_traj, 3), dtype=np.float64)
    for i in range(n_traj):
        frac = i * (n_ref - 1) / max(n_traj - 1, 1)
        lo = min(int(frac), n_ref - 2)
        f = frac - lo
        out[i] = ref_arr[lo] * (1 - f) + ref_arr[lo + 1] * f
    return out.ravel()


def _finite_difference_velocity(positions: np.ndarray, times_et: np.ndarray) -> np.ndarray:
    n = positions.shape[0]
    out = np.zeros_like(positions)
    for i in range(n):
        i0 = max(i - 1, 0)
        i1 = min(i + 1, n - 1)
        dt = times_et[i1] - times_et[i0]
        if dt != 0:
            out[i] = (positions[i1] - positions[i0]) / dt
    return out


def _interp_vectors(
    values: np.ndarray, source_times_et: np.ndarray, target_times_et: np.ndarray
) -> np.ndarray:
    return np.column_stack(
        [
            np.interp(target_times_et, source_times_et, values[:, 0]),
            np.interp(target_times_et, source_times_et, values[:, 1]),
            np.interp(target_times_et, source_times_et, values[:, 2]),
        ]
    )


def _resolve_trajectory_times_et(
    n_points: int,
    n_traj: int,
    sample_times_et: np.ndarray,
    trajectory_times_et: list[float] | None,
) -> np.ndarray:
    if trajectory_times_et is not None:
        if len(trajectory_times_et) != n_traj:
            raise ValueError(
                f"trajectory_times_et length {len(trajectory_times_et)} does not match trajectory_states length {n_traj}"
            )
        return np.array(trajectory_times_et, dtype=np.float64)
    if n_traj == n_points:
        return sample_times_et
    if n_traj <= 1:
        return np.array([sample_times_et[0]], dtype=np.float64)
    return np.linspace(sample_times_et[0], sample_times_et[-1], n_traj, dtype=np.float64)


def _apply_orbital_rotating_or_inertial(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None,
    normalized_frame: str,
    ref_positions: list[list[float]],
    transform_frame_fn,
) -> dict:
    n_points = len(ref_positions)
    ref_flat = np.array([c for p in ref_positions for c in p], dtype=np.float64)
    native_frame = _native_frame_key(normalized_frame)

    transformed_ephem: dict[str, list[list[float]]] = {}
    for name, positions in body_ephemeris.items():
        pos_flat = np.array([c for p in positions for c in p], dtype=np.float64)
        out_flat = transform_frame_fn(pos_flat, ref_flat, n_points, native_frame)
        out_arr = out_flat.reshape(-1, 3)
        transformed_ephem[name] = out_arr.tolist()

    transformed_states = None
    if trajectory_states is not None:
        n_traj = len(trajectory_states)
        if n_traj == n_points:
            traj_ref_flat = ref_flat
        else:
            traj_ref_flat = interpolate_ref_positions(ref_positions, n_points, n_traj)
        traj_pos_flat = np.array(
            [s[i] for s in trajectory_states for i in range(3)], dtype=np.float64
        )
        out_pos = transform_frame_fn(traj_pos_flat, traj_ref_flat, n_traj, native_frame)
        out_pos = out_pos.reshape(-1, 3)
        transformed_states = []
        for i, s in enumerate(trajectory_states):
            new_s = list(s)
            new_s[0] = float(out_pos[i, 0])
            new_s[1] = float(out_pos[i, 1])
            new_s[2] = float(out_pos[i, 2])
            transformed_states.append(new_s)

    return {
        "body_ephemeris": transformed_ephem,
        "trajectory_states": transformed_states,
    }


def _apply_body_fixed(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None,
    ref_body: str,
    sample_times_et: list[float] | None,
    trajectory_times_et: list[float] | None,
) -> dict:
    if sample_times_et is None:
        raise ValueError(
            "body_fixed_rotating requires cached sample_times_et; rerun simulation/ephemeris with time-context cache"
        )

    load_kernels()
    fixed_frame = validate_body_fixed_frame(ref_body)

    ref_positions = body_ephemeris[ref_body]
    n_points = len(ref_positions)
    if len(sample_times_et) != n_points:
        raise ValueError(
            f"sample_times_et length {len(sample_times_et)} does not match ephemeris length {n_points}"
        )

    sample_times_arr = np.array(sample_times_et, dtype=np.float64)
    ref_arr = np.array(ref_positions, dtype=np.float64)
    ref_vel_arr = _finite_difference_velocity(ref_arr, sample_times_arr)

    transformed_ephem: dict[str, list[list[float]]] = {}
    for name, positions in body_ephemeris.items():
        pos_arr = np.array(positions, dtype=np.float64)
        if len(pos_arr) != n_points:
            raise ValueError(
                f"ephemeris body '{name}' length {len(pos_arr)} does not match reference body length {n_points}"
            )
        out = np.empty_like(pos_arr)
        for i in range(n_points):
            rel = pos_arr[i] - ref_arr[i]
            rot = spiceypy.pxform("ECLIPJ2000", fixed_frame, float(sample_times_arr[i]))
            out[i] = rot @ rel
        transformed_ephem[name] = out.tolist()

    transformed_states = None
    if trajectory_states is not None:
        n_traj = len(trajectory_states)
        traj_times_arr = _resolve_trajectory_times_et(
            n_points, n_traj, sample_times_arr, trajectory_times_et
        )
        ref_pos_traj = _interp_vectors(ref_arr, sample_times_arr, traj_times_arr)
        ref_vel_traj = _interp_vectors(ref_vel_arr, sample_times_arr, traj_times_arr)

        transformed_states = []
        for i, s in enumerate(trajectory_states):
            new_s = list(s)
            rel_pos = np.array(
                [
                    float(s[0] - ref_pos_traj[i, 0]),
                    float(s[1] - ref_pos_traj[i, 1]),
                    float(s[2] - ref_pos_traj[i, 2]),
                ],
                dtype=np.float64,
            )

            if len(s) >= 6:
                rel_vel = np.array(
                    [
                        float(s[3] - ref_vel_traj[i, 0]),
                        float(s[4] - ref_vel_traj[i, 1]),
                        float(s[5] - ref_vel_traj[i, 2]),
                    ],
                    dtype=np.float64,
                )
                rel_state = np.concatenate((rel_pos, rel_vel))
                xform = spiceypy.sxform("ECLIPJ2000", fixed_frame, float(traj_times_arr[i]))
                out_state = xform @ rel_state
                new_s[0] = float(out_state[0])
                new_s[1] = float(out_state[1])
                new_s[2] = float(out_state[2])
                new_s[3] = float(out_state[3])
                new_s[4] = float(out_state[4])
                new_s[5] = float(out_state[5])
            else:
                rot = spiceypy.pxform("ECLIPJ2000", fixed_frame, float(traj_times_arr[i]))
                out_pos = rot @ rel_pos
                new_s[0] = float(out_pos[0])
                new_s[1] = float(out_pos[1])
                new_s[2] = float(out_pos[2])

            transformed_states.append(new_s)

    return {
        "body_ephemeris": transformed_ephem,
        "trajectory_states": transformed_states,
    }


def apply_frame(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None,
    frame_type: str,
    reference_body: str,
    transform_frame_fn=None,
    sample_times_et: list[float] | None = None,
    trajectory_times_et: list[float] | None = None,
    frame_params: dict[str, Any] | None = None,
) -> dict:
    normalized_frame = normalize_frame_type(frame_type)
    ref_body = reference_body.lower()
    native_enabled = (
        transform_frame_fn is None
        and not _use_python_frame_fallback()
        and _native_frame_backend_available()
    )
    if native_enabled:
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

    return _apply_frame_python_legacy(
        body_ephemeris,
        trajectory_states,
        normalized_frame,
        ref_body,
        transform_frame_fn,
        sample_times_et,
        trajectory_times_et,
    )


def _apply_frame_python_legacy(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None,
    normalized_frame: str,
    ref_body: str,
    transform_frame_fn,
    sample_times_et: list[float] | None,
    trajectory_times_et: list[float] | None,
) -> dict:
    if transform_frame_fn is None:
        if _native is None:
            raise ImportError(
                "Failed to import `leibniz._native_integrators`. "
                "Build/install the extension with maturin first."
            ) from _NATIVE_IMPORT_ERROR

        transform_frame_fn = _native.transform_frame

    if normalized_frame == FRAME_SUN_INERTIAL:
        return {
            "body_ephemeris": body_ephemeris,
            "trajectory_states": trajectory_states,
        }

    if ref_body not in body_ephemeris:
        raise ValueError(f"reference body '{ref_body}' not in cached data")

    if normalized_frame in (
        FRAME_BODY_INERTIAL,
        FRAME_BODY_ORBITAL_ROTATING,
    ):
        return _apply_orbital_rotating_or_inertial(
            body_ephemeris,
            trajectory_states,
            normalized_frame,
            body_ephemeris[ref_body],
            transform_frame_fn,
        )
    if normalized_frame == FRAME_BODY_FIXED_ROTATING:
        return _apply_body_fixed(
            body_ephemeris,
            trajectory_states,
            ref_body,
            sample_times_et,
            trajectory_times_et,
        )
    raise ValueError(
        f"unknown frame_type '{normalized_frame}', expected sun_inertial|body_inertial|body_orbital_rotating|body_fixed_rotating"
    )


def _resample_positions(positions: np.ndarray, out_len: int) -> np.ndarray:
    in_len = positions.shape[0]
    if out_len <= 0:
        return np.empty((0, 3), dtype=np.float64)
    if in_len == out_len:
        return positions
    if in_len == 0:
        return np.zeros((out_len, 3), dtype=np.float64)
    if in_len == 1:
        return np.repeat(positions, out_len, axis=0)
    src_idx = np.linspace(0.0, float(in_len - 1), in_len, dtype=np.float64)
    dst_idx = np.linspace(0.0, float(in_len - 1), out_len, dtype=np.float64)
    return np.column_stack(
        [
            np.interp(dst_idx, src_idx, positions[:, 0]),
            np.interp(dst_idx, src_idx, positions[:, 1]),
            np.interp(dst_idx, src_idx, positions[:, 2]),
        ]
    )


def _build_terminator_curve_from_sun_vector(
    sun_vec: np.ndarray, n_curve_points: int
) -> tuple[list[float], list[float]]:
    norm = float(np.linalg.norm(sun_vec))
    if norm <= 0.0 or not np.isfinite(norm):
        return [], []
    n = sun_vec / norm

    ref = np.array([0.0, 1.0, 0.0], dtype=np.float64) if abs(n[2]) > 0.95 else np.array(
        [0.0, 0.0, 1.0], dtype=np.float64
    )
    e1 = np.cross(n, ref)
    e1_norm = float(np.linalg.norm(e1))
    if e1_norm <= 0.0 or not np.isfinite(e1_norm):
        return [], []
    e1 /= e1_norm
    e2 = np.cross(n, e1)

    theta = np.linspace(0.0, 2.0 * np.pi, n_curve_points, dtype=np.float64)
    pts = np.outer(np.cos(theta), e1) + np.outer(np.sin(theta), e2)
    lon = np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))
    lat = np.degrees(np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1])))
    lon = ((lon + 180.0) % 360.0) - 180.0
    return lon.tolist(), lat.tolist()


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
    native_enabled = not _use_python_frame_fallback() and (
        _native is not None and hasattr(_native, "compute_ground_track_terminator_native")
    )
    if native_enabled:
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
    return _compute_ground_track_terminator_python_legacy(
        body_ephemeris,
        ref_body,
        normalized_frame,
        n_times,
        n_curve_points,
    )


def _compute_ground_track_terminator_python_legacy(
    body_ephemeris: dict[str, list[list[float]]],
    ref_body: str,
    normalized_frame: str,
    n_times: int,
    n_curve_points: int,
) -> dict[str, list[list[float]]] | None:
    if not body_ephemeris or n_times <= 0:
        return None
    if "sun" not in body_ephemeris:
        return None

    sun_arr = np.array(body_ephemeris["sun"], dtype=np.float64)
    if sun_arr.ndim != 2 or sun_arr.shape[1] < 3:
        return None
    sun_arr = _resample_positions(sun_arr[:, :3], n_times)

    if normalized_frame == FRAME_SUN_INERTIAL:
        if ref_body not in body_ephemeris:
            return None
        ref_arr = np.array(body_ephemeris[ref_body], dtype=np.float64)
        if ref_arr.ndim != 2 or ref_arr.shape[1] < 3:
            return None
        ref_arr = _resample_positions(ref_arr[:, :3], n_times)
        sun_rel = sun_arr - ref_arr
    else:
        # Body-centered frames are already in the requested frame; Sun should be relative.
        sun_rel = sun_arr

    lon_series: list[list[float]] = []
    lat_series: list[list[float]] = []
    subsolar_lon: list[float] = []
    subsolar_lat: list[float] = []
    for i in range(n_times):
        vec = sun_rel[i]
        vec_norm = float(np.linalg.norm(vec))
        if vec_norm > 0.0 and np.isfinite(vec_norm):
            ux, uy, uz = vec / vec_norm
            subsolar_lon.append(float(((np.degrees(np.arctan2(uy, ux)) + 180.0) % 360.0) - 180.0))
            subsolar_lat.append(float(np.degrees(np.arctan2(uz, np.hypot(ux, uy)))))
        else:
            subsolar_lon.append(0.0)
            subsolar_lat.append(0.0)

        lon, lat = _build_terminator_curve_from_sun_vector(vec, n_curve_points)
        lon_series.append(lon)
        lat_series.append(lat)

    return {
        "lon": lon_series,
        "lat": lat_series,
        "subsolar_lon": subsolar_lon,
        "subsolar_lat": subsolar_lat,
    }
