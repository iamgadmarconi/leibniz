from __future__ import annotations

import math
import time
from collections import OrderedDict
from copy import deepcopy
from typing import Any

import numpy as np

from .common import _field
from .native_gateway import (
    cr3bp_mu_for_system as _native_cr3bp_mu_for_system,
    cr3bp_system_info as _native_cr3bp_system_info,
    cr3bp_state_geometry as _native_cr3bp_state_geometry,
    convert_cr3bp_output as _native_convert_cr3bp_output,
    generate_cr3bp_center_manifold as _native_generate_cr3bp_center_manifold,
    generate_cr3bp_center_manifold_map as _native_generate_cr3bp_center_manifold_map,
    generate_cr3bp_heteroclinic_connections as _native_generate_cr3bp_heteroclinic_connections,
    generate_cr3bp_initial_condition as _native_generate_cr3bp_initial_condition,
    generate_cr3bp_libration_points as _native_generate_cr3bp_libration_points,
    generate_cr3bp_manifold as _native_generate_cr3bp_manifold,
    generate_cr3bp_orbit_family as _native_generate_cr3bp_orbit_family,
    lift_cr3bp_center_manifold_map_point as _native_lift_cr3bp_center_manifold_map_point,
)


_ARTIFACT_CACHE_MAX_ITEMS = 256
_ARTIFACT_CACHE_TTL_S = 60.0 * 60.0
_artifact_cache: OrderedDict[tuple[Any, ...], tuple[float, dict[str, Any]]] = OrderedDict()


def _normalize_cache_value(value: Any) -> Any:
    if isinstance(value, float):
        if math.isfinite(value):
            return round(value, 14)
        return str(value)
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    if isinstance(value, (list, tuple)):
        return tuple(_normalize_cache_value(v) for v in value)
    if isinstance(value, dict):
        return tuple((str(k), _normalize_cache_value(v)) for k, v in sorted(value.items(), key=lambda item: str(item[0])))
    return str(value)


def _session_id(req: Any) -> str:
    sid = str(_field(req, "session_id", "default")).strip()
    return sid if sid else "default"


def _cache_key(req: Any, artifact: str, fields: tuple[str, ...]) -> tuple[Any, ...]:
    key_parts: list[Any] = ["sid", _session_id(req), "artifact", artifact]
    for field in fields:
        key_parts.append(field)
        key_parts.append(_normalize_cache_value(_field(req, field, None)))
    return tuple(key_parts)


def _cache_key_from_payload(req: Any, artifact: str, payload: Any) -> tuple[Any, ...]:
    return ("sid", _session_id(req), "artifact", artifact, "payload", _normalize_cache_value(payload))


def _cache_get(key: tuple[Any, ...]) -> dict[str, Any] | None:
    now = time.time()
    # purge expired entries
    expired_keys = [k for k, (ts, _) in _artifact_cache.items() if now - ts > _ARTIFACT_CACHE_TTL_S]
    for k in expired_keys:
        _artifact_cache.pop(k, None)
    cached = _artifact_cache.get(key)
    if cached is None:
        return None
    ts, value = cached
    if now - ts > _ARTIFACT_CACHE_TTL_S:
        _artifact_cache.pop(key, None)
        return None
    _artifact_cache.move_to_end(key)
    return deepcopy(value)


def _cache_set(key: tuple[Any, ...], value: dict[str, Any]) -> None:
    _artifact_cache[key] = (time.time(), deepcopy(value))
    _artifact_cache.move_to_end(key)
    while len(_artifact_cache) > _ARTIFACT_CACHE_MAX_ITEMS:
        _artifact_cache.popitem(last=False)


def _cr3bp_system_info(system_id: str) -> dict[str, str | float]:
    return dict(_native_cr3bp_system_info(str(system_id)))


def _cr3bp_mu_for_system(system_id: str) -> float:
    return float(_native_cr3bp_mu_for_system(str(system_id)))


def cr3bp_mu_for_system(system_id: str) -> float:
    return _cr3bp_mu_for_system(system_id)


def _cr3bp_state_geometry(system_id: str, state: np.ndarray) -> dict[str, float | bool]:
    return dict(_native_cr3bp_state_geometry(str(system_id), np.asarray(state, dtype=np.float64).reshape(-1)))


def cr3bp_state_geometry(system_id: str, state: np.ndarray) -> dict[str, float | bool]:
    return _cr3bp_state_geometry(system_id, state)

def generate_cr3bp_initial_condition(req: Any) -> dict[str, Any]:
    key = _cache_key(
        req,
        "initial_condition",
        (
            "system",
            "family",
            "libration_point",
            "amplitude_x",
            "amplitude_y",
            "amplitude_z",
            "zenith",
            "target_jacobi",
            "phi",
            "psi",
        ),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    system_id = str(_field(req, "system", "earth_moon")).lower()
    family = str(_field(req, "family", "halo")).lower()
    libration_point = int(_field(req, "libration_point", 1))
    payload = dict(
        _native_generate_cr3bp_initial_condition(
            system_id,
            family,
            libration_point,
            _field(req, "amplitude_x", None),
            _field(req, "amplitude_y", None),
            _field(req, "amplitude_z", None),
            str(_field(req, "zenith", "northern")).lower(),
            _field(req, "target_jacobi", None),
            float(_field(req, "phi", 0.0)),
            float(_field(req, "psi", 0.0)),
        )
    )
    _cache_set(key, payload)
    return payload


def generate_cr3bp_orbit_family(req: Any) -> dict[str, Any]:
    key = _cache_key(
        req,
        "orbit_family",
        (
            "system",
            "family",
            "libration_point",
            "amplitude_x",
            "amplitude_z",
            "zenith",
            "target_jacobi",
            "target_axis",
            "target_parameter",
            "step_size",
            "max_members",
            "propagation_steps",
        ),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    system_id = str(_field(req, "system", "earth_moon")).lower()
    family = str(_field(req, "family", "halo")).lower()
    libration_point = int(_field(req, "libration_point", 1))
    payload = dict(
        _native_generate_cr3bp_orbit_family(
            system_id,
            family,
            libration_point,
            _field(req, "amplitude_x", None),
            _field(req, "amplitude_z", None),
            str(_field(req, "zenith", "northern")).lower(),
            _field(req, "target_jacobi", None),
            _field(req, "target_axis", "auto"),
            _field(req, "target_parameter", None),
            _field(req, "step_size", 0.01),
            int(_field(req, "max_members", 30)),
            int(_field(req, "propagation_steps", 1000)),
        )
    )
    _cache_set(key, payload)
    return payload


def generate_cr3bp_manifold(req: Any) -> dict[str, Any]:
    key = _cache_key(
        req,
        "manifold",
        (
            "system",
            "family",
            "libration_point",
            "amplitude_x",
            "amplitude_z",
            "zenith",
            "target_jacobi",
            "stable",
            "direction",
            "step",
            "integration_fraction",
            "eigenvector_index",
            "displacement",
            "dt",
            "method",
            "order",
            "propagation_steps",
        ),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    system_id = str(_field(req, "system", "earth_moon")).lower()
    family = str(_field(req, "family", "halo")).lower()
    libration_point = int(_field(req, "libration_point", 1))
    payload = dict(
        _native_generate_cr3bp_manifold(
            system_id,
            family,
            libration_point,
            _field(req, "amplitude_x", None),
            _field(req, "amplitude_z", None),
            str(_field(req, "zenith", "northern")).lower(),
            _field(req, "target_jacobi", None),
            bool(_field(req, "stable", True)),
            str(_field(req, "direction", "positive")).lower(),
            float(_field(req, "step", 0.02)),
            float(_field(req, "integration_fraction", 0.75)),
            int(_field(req, "eigenvector_index", 1)),
            float(_field(req, "displacement", 1e-6)),
            float(_field(req, "dt", 1e-3)),
            str(_field(req, "method", "adaptive")).lower(),
            int(_field(req, "order", 8)),
            int(_field(req, "propagation_steps", 1000)),
        )
    )
    _cache_set(key, payload)
    return payload


def _connection_seed_payload(seed_cfg: Any) -> dict[str, Any]:
    return {
        "family": str(_field(seed_cfg, "family", "halo")).lower(),
        "libration_point": int(_field(seed_cfg, "libration_point", 1)),
        "amplitude_x": _field(seed_cfg, "amplitude_x", None),
        "amplitude_z": _field(seed_cfg, "amplitude_z", None),
        "zenith": str(_field(seed_cfg, "zenith", "northern")).lower(),
        "target_jacobi": _field(seed_cfg, "target_jacobi", None),
    }


def _connection_manifold_payload(manifold_cfg: Any) -> dict[str, Any]:
    return {
        "stable": bool(_field(manifold_cfg, "stable", True)),
        "direction": str(_field(manifold_cfg, "direction", "positive")).lower(),
        "step": float(_field(manifold_cfg, "step", 0.02)),
        "integration_fraction": float(_field(manifold_cfg, "integration_fraction", 0.75)),
        "eigenvector_index": int(_field(manifold_cfg, "eigenvector_index", 1)),
        "displacement": float(_field(manifold_cfg, "displacement", 1e-6)),
        "dt": float(_field(manifold_cfg, "dt", 1e-3)),
        "method": str(_field(manifold_cfg, "method", "adaptive")).lower(),
        "order": int(_field(manifold_cfg, "order", 8)),
        "propagation_steps": int(_field(manifold_cfg, "propagation_steps", 1000)),
    }




def generate_cr3bp_heteroclinic_connections(req: Any) -> dict[str, Any]:
    section_cfg = _field(req, "section", {})
    search_cfg = _field(req, "search", {})
    key_payload = {
        "system": str(_field(req, "system", "earth_moon")).lower(),
        "source_seed": _connection_seed_payload(_field(req, "source_seed", {})),
        "target_seed": _connection_seed_payload(_field(req, "target_seed", {})),
        "source_manifold": _connection_manifold_payload(_field(req, "source_manifold", {})),
        "target_manifold": _connection_manifold_payload(_field(req, "target_manifold", {})),
        "section_axis": str(_field(section_cfg, "section_axis", "x")).lower(),
        "section_offset": _field(section_cfg, "section_offset", None),
        "plane_coords": tuple(_field(section_cfg, "plane_coords", ("y", "z"))),
        "direction": _field(section_cfg, "direction", None),
        "delta_v_tol": float(_field(search_cfg, "delta_v_tol", 1.0)),
        "ballistic_tol": float(_field(search_cfg, "ballistic_tol", 1e-8)),
        "eps2d": float(_field(search_cfg, "eps2d", 0.1)),
        "n_workers": _field(search_cfg, "n_workers", 1),
    }
    key = _cache_key_from_payload(req, "heteroclinic_connections", key_payload)
    cached = _cache_get(key)
    if cached is not None:
        return cached

    system_id = str(_field(req, "system", "earth_moon")).lower()
    source_seed = _field(req, "source_seed", {})
    target_seed = _field(req, "target_seed", {})
    source_manifold = _field(req, "source_manifold", {})
    target_manifold = _field(req, "target_manifold", {})
    plane_coords_raw = _field(section_cfg, "plane_coords", ("y", "z"))
    if not isinstance(plane_coords_raw, (list, tuple)) or len(plane_coords_raw) != 2:
        raise ValueError("plane_coords must contain exactly two entries")
    payload = dict(
        _native_generate_cr3bp_heteroclinic_connections(
            system_id,
            str(_field(source_seed, "family", "halo")).lower(),
            int(_field(source_seed, "libration_point", 1)),
            _field(source_seed, "amplitude_x", None),
            _field(source_seed, "amplitude_z", None),
            str(_field(source_seed, "zenith", "northern")).lower(),
            _field(source_seed, "target_jacobi", None),
            str(_field(target_seed, "family", "halo")).lower(),
            int(_field(target_seed, "libration_point", 1)),
            _field(target_seed, "amplitude_x", None),
            _field(target_seed, "amplitude_z", None),
            str(_field(target_seed, "zenith", "northern")).lower(),
            _field(target_seed, "target_jacobi", None),
            bool(_field(source_manifold, "stable", True)),
            str(_field(source_manifold, "direction", "positive")).lower(),
            bool(_field(target_manifold, "stable", True)),
            str(_field(target_manifold, "direction", "positive")).lower(),
            str(_field(section_cfg, "section_axis", "x")).lower(),
            _field(section_cfg, "section_offset", None),
            str(plane_coords_raw[0]).lower(),
            str(plane_coords_raw[1]).lower(),
            _field(section_cfg, "direction", None),
            float(_field(source_manifold, "step", 0.02)),
            float(_field(source_manifold, "integration_fraction", 0.75)),
            int(_field(source_manifold, "eigenvector_index", 1)),
            float(_field(source_manifold, "displacement", 1e-6)),
            float(_field(source_manifold, "dt", 1e-3)),
            str(_field(source_manifold, "method", "adaptive")).lower(),
            int(_field(source_manifold, "order", 8)),
            int(_field(source_manifold, "propagation_steps", 1000)),
            float(_field(search_cfg, "delta_v_tol", 1.0)),
            float(_field(search_cfg, "ballistic_tol", 1e-8)),
            float(_field(search_cfg, "eps2d", 0.1)),
        )
    )
    _cache_set(key, payload)
    return payload


def generate_cr3bp_center_manifold(req: Any) -> dict[str, Any]:
    key = _cache_key(
        req,
        "center_manifold",
        ("system", "libration_point", "degree", "energy", "section_coord"),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    payload = dict(
        _native_generate_cr3bp_center_manifold(
            str(_field(req, "system", "earth_moon")).lower(),
            int(_field(req, "libration_point", 1)),
            int(_field(req, "degree", 6)),
            float(_field(req, "energy", 0.7)),
            str(_field(req, "section_coord", "q3")),
        )
    )
    _cache_set(key, payload)
    return payload


def generate_cr3bp_center_manifold_map(req: Any) -> dict[str, Any]:
    key = _cache_key(
        req,
        "center_manifold_map",
        ("system", "libration_point", "degree", "energy", "section_coord", "axis_x", "axis_y", "seeding_strategy", "n_seeds", "iterations"),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    system_id = str(_field(req, "system", "earth_moon")).lower()
    libration_point = int(_field(req, "libration_point", 1))
    degree = int(_field(req, "degree", 6))
    energy = float(_field(req, "energy", 0.7))
    section_coord = str(_field(req, "section_coord", "q3"))
    default_axes = {
        "q2": ("q3", "p3"),
        "p2": ("q3", "p3"),
        "q3": ("q2", "p2"),
        "p3": ("q2", "p2"),
    }
    axis_default = default_axes.get(section_coord.lower(), ("q2", "p2"))
    kwargs = {
        "system_id": system_id,
        "libration_point": libration_point,
        "degree": degree,
        "energy": energy,
        "section_coord": section_coord,
        "axis_x": str(_field(req, "axis_x", axis_default[0])),
        "axis_y": str(_field(req, "axis_y", axis_default[1])),
    }
    seeding = _field(req, "seeding_strategy", "axis_aligned")
    if seeding is not None:
        kwargs["seeding_strategy"] = seeding
    n_seeds = _field(req, "n_seeds", None)
    if n_seeds is not None:
        kwargs["n_seeds"] = int(n_seeds)
    iterations = _field(req, "iterations", None)
    if iterations is not None:
        kwargs["iterations"] = int(iterations)
    payload = dict(_native_generate_cr3bp_center_manifold_map(**kwargs))
    _cache_set(key, payload)
    return payload


def lift_cr3bp_center_manifold_map_point(req: Any) -> dict[str, Any]:
    return dict(
        _native_lift_cr3bp_center_manifold_map_point(
            str(_field(req, "system", "earth_moon")).lower(),
            int(_field(req, "libration_point", 1)),
            int(_field(req, "degree", 6)),
            float(_field(req, "energy", 0.7)),
            str(_field(req, "section_coord", "q3")),
            np.asarray(_field(req, "point", []), dtype=np.float64).reshape(-1),
        )
    )


def generate_cr3bp_libration_points(req: Any) -> dict[str, Any]:
    key = _cache_key(req, "libration_points", ("system",))
    cached = _cache_get(key)
    if cached is not None:
        return cached
    out = dict(_native_generate_cr3bp_libration_points(str(_field(req, "system", "earth_moon")).lower()))
    _cache_set(key, out)
    return out


def convert_cr3bp_output(
    system_id: str,
    output_times: list[float],
    output_states: list[list[float]],
) -> tuple[list[float], list[list[float]], dict[str, list[list[float]]]]:
    converted = dict(
        _native_convert_cr3bp_output(
            str(system_id),
            list(output_times),
            [list(state) for state in output_states],
        )
    )
    return (
        list(converted["times"]),
        list(converted["states"]),
        dict(converted["body_ephem"]),
    )
