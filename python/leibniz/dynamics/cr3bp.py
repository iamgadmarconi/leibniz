from __future__ import annotations

import math
from typing import Any

import numpy as np

from leibniz.cache import ThreadSafeCache
from leibniz.native import NativeBackend
from leibniz.types import (
    Cr3bpInitialConditionRequest,
    Cr3bpLibrationPointsRequest,
    Cr3bpOrbitFamilyRequest,
    Cr3bpManifoldRequest,
    Cr3bpCenterManifoldRequest,
    Cr3bpCenterManifoldMapRequest,
    Cr3bpCenterManifoldMapLiftPointRequest,
    Cr3bpHeteroclinicConnectionsRequest,
    Cr3bpConnectionSeed,
    Cr3bpConnectionManifoldParams,
)


_artifact_cache: ThreadSafeCache[tuple[Any, ...], dict[str, Any]] = ThreadSafeCache(
    max_items=256, ttl_seconds=3600.0, copy_on_read=True, copy_on_write=True,
)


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
    sid = str(req.session_id or "default").strip()
    return sid if sid else "default"


def _cache_key(req: Any, artifact: str, fields: tuple[str, ...]) -> tuple[Any, ...]:
    key_parts: list[Any] = ["sid", _session_id(req), "artifact", artifact]
    for field in fields:
        key_parts.append(field)
        key_parts.append(_normalize_cache_value(getattr(req, field, None)))
    return tuple(key_parts)


def _cache_key_from_payload(req: Any, artifact: str, payload: Any) -> tuple[Any, ...]:
    return ("sid", _session_id(req), "artifact", artifact, "payload", _normalize_cache_value(payload))


def _cache_get(key: tuple[Any, ...]) -> dict[str, Any] | None:
    return _artifact_cache.get(key)


def _cache_set(key: tuple[Any, ...], value: dict[str, Any]) -> None:
    _artifact_cache.set(key, value)


def cr3bp_system_info(system_id: str) -> dict[str, str | float]:
    return dict(NativeBackend.get().cr3bp_system_info(str(system_id)))


def cr3bp_mu_for_system(system_id: str) -> float:
    return float(NativeBackend.get().cr3bp_mu_for_system(str(system_id)))


def cr3bp_state_geometry(system_id: str, state: np.ndarray) -> dict[str, float | bool]:
    return dict(NativeBackend.get().cr3bp_state_geometry(str(system_id), np.asarray(state, dtype=np.float64).reshape(-1)))


def generate_cr3bp_initial_condition(req: Cr3bpInitialConditionRequest) -> dict[str, Any]:
    key = _cache_key(
        req,
        "initial_condition",
        ("system", "family", "libration_point", "amplitude_x", "amplitude_y",
         "amplitude_z", "zenith", "target_jacobi", "phi", "psi"),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    native = NativeBackend.get()
    system_id = str(req.system).lower()
    family = str(req.family).lower()
    libration_point = int(req.libration_point)
    payload = dict(
        native.generate_cr3bp_initial_condition(
            system_id,
            family,
            libration_point,
            req.amplitude_x,
            req.amplitude_y,
            req.amplitude_z,
            str(req.zenith).lower(),
            req.target_jacobi,
            float(req.phi),
            float(req.psi),
        )
    )
    _cache_set(key, payload)
    return payload


def generate_cr3bp_orbit_family(req: Cr3bpOrbitFamilyRequest) -> dict[str, Any]:
    key = _cache_key(
        req,
        "orbit_family",
        ("system", "family", "libration_point", "amplitude_x", "amplitude_z",
         "zenith", "target_jacobi", "target_axis", "target_parameter",
         "step_size", "max_members", "propagation_steps"),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    native = NativeBackend.get()
    system_id = str(req.system).lower()
    family = str(req.family).lower()
    libration_point = int(req.libration_point)
    payload = dict(
        native.generate_cr3bp_orbit_family(
            system_id,
            family,
            libration_point,
            req.amplitude_x,
            req.amplitude_z,
            str(req.zenith).lower(),
            req.target_jacobi,
            req.target_axis,
            req.target_parameter,
            req.step_size,
            int(req.max_members),
            int(req.propagation_steps),
        )
    )
    _cache_set(key, payload)
    return payload


def generate_cr3bp_manifold(req: Cr3bpManifoldRequest) -> dict[str, Any]:
    key = _cache_key(
        req,
        "manifold",
        ("system", "family", "libration_point", "amplitude_x", "amplitude_z",
         "zenith", "target_jacobi", "stable", "direction", "step",
         "integration_fraction", "eigenvector_index", "displacement", "dt",
         "method", "order", "propagation_steps"),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    native = NativeBackend.get()
    system_id = str(req.system).lower()
    family = str(req.family).lower()
    libration_point = int(req.libration_point)
    payload = dict(
        native.generate_cr3bp_manifold(
            system_id,
            family,
            libration_point,
            req.amplitude_x,
            req.amplitude_z,
            str(req.zenith).lower(),
            req.target_jacobi,
            bool(req.stable),
            str(req.direction).lower(),
            float(req.step),
            float(req.integration_fraction),
            int(req.eigenvector_index),
            float(req.displacement),
            float(req.dt),
            str(req.method).lower(),
            int(req.order),
            int(req.propagation_steps),
        )
    )
    _cache_set(key, payload)
    return payload


def _connection_seed_payload(seed_cfg: Cr3bpConnectionSeed) -> dict[str, Any]:
    return {
        "family": str(seed_cfg.family).lower(),
        "libration_point": int(seed_cfg.libration_point),
        "amplitude_x": seed_cfg.amplitude_x,
        "amplitude_z": seed_cfg.amplitude_z,
        "zenith": str(seed_cfg.zenith).lower(),
        "target_jacobi": seed_cfg.target_jacobi,
    }


def _connection_manifold_payload(manifold_cfg: Cr3bpConnectionManifoldParams) -> dict[str, Any]:
    return {
        "stable": bool(manifold_cfg.stable),
        "direction": str(manifold_cfg.direction).lower(),
        "step": float(manifold_cfg.step),
        "integration_fraction": float(manifold_cfg.integration_fraction),
        "eigenvector_index": int(manifold_cfg.eigenvector_index),
        "displacement": float(manifold_cfg.displacement),
        "dt": float(manifold_cfg.dt),
        "method": str(manifold_cfg.method).lower(),
        "order": int(manifold_cfg.order),
        "propagation_steps": int(manifold_cfg.propagation_steps),
    }


def generate_cr3bp_heteroclinic_connections(req: Cr3bpHeteroclinicConnectionsRequest) -> dict[str, Any]:
    section_cfg = req.section
    search_cfg = req.search
    source_seed = req.source_seed
    target_seed = req.target_seed
    source_manifold = req.source_manifold
    target_manifold = req.target_manifold

    key_payload = {
        "system": str(req.system).lower(),
        "source_seed": _connection_seed_payload(source_seed),
        "target_seed": _connection_seed_payload(target_seed),
        "source_manifold": _connection_manifold_payload(source_manifold),
        "target_manifold": _connection_manifold_payload(target_manifold),
        "section_axis": str(section_cfg.section_axis).lower(),
        "section_offset": section_cfg.section_offset,
        "plane_coords": tuple(section_cfg.plane_coords),
        "direction": section_cfg.direction,
        "delta_v_tol": float(search_cfg.delta_v_tol),
        "ballistic_tol": float(search_cfg.ballistic_tol),
        "eps2d": float(search_cfg.eps2d),
        "n_workers": search_cfg.n_workers,
    }
    key = _cache_key_from_payload(req, "heteroclinic_connections", key_payload)
    cached = _cache_get(key)
    if cached is not None:
        return cached

    native = NativeBackend.get()
    system_id = str(req.system).lower()
    plane_coords_raw = section_cfg.plane_coords
    if not isinstance(plane_coords_raw, (list, tuple)) or len(plane_coords_raw) != 2:
        raise ValueError("plane_coords must contain exactly two entries")
    payload = dict(
        native.generate_cr3bp_heteroclinic_connections(
            system_id,
            str(source_seed.family).lower(),
            int(source_seed.libration_point),
            source_seed.amplitude_x,
            source_seed.amplitude_z,
            str(source_seed.zenith).lower(),
            source_seed.target_jacobi,
            str(target_seed.family).lower(),
            int(target_seed.libration_point),
            target_seed.amplitude_x,
            target_seed.amplitude_z,
            str(target_seed.zenith).lower(),
            target_seed.target_jacobi,
            bool(source_manifold.stable),
            str(source_manifold.direction).lower(),
            bool(target_manifold.stable),
            str(target_manifold.direction).lower(),
            str(section_cfg.section_axis).lower(),
            section_cfg.section_offset,
            str(plane_coords_raw[0]).lower(),
            str(plane_coords_raw[1]).lower(),
            section_cfg.direction,
            float(source_manifold.step),
            float(source_manifold.integration_fraction),
            int(source_manifold.eigenvector_index),
            float(source_manifold.displacement),
            float(source_manifold.dt),
            str(source_manifold.method).lower(),
            int(source_manifold.order),
            int(source_manifold.propagation_steps),
            float(search_cfg.delta_v_tol),
            float(search_cfg.ballistic_tol),
            float(search_cfg.eps2d),
        )
    )
    _cache_set(key, payload)
    return payload


def generate_cr3bp_center_manifold(req: Cr3bpCenterManifoldRequest) -> dict[str, Any]:
    key = _cache_key(
        req, "center_manifold",
        ("system", "libration_point", "degree", "energy", "section_coord"),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    native = NativeBackend.get()
    payload = dict(
        native.generate_cr3bp_center_manifold(
            str(req.system).lower(),
            int(req.libration_point),
            int(req.degree),
            float(req.energy),
            str(req.section_coord),
        )
    )
    _cache_set(key, payload)
    return payload


def generate_cr3bp_center_manifold_map(req: Cr3bpCenterManifoldMapRequest) -> dict[str, Any]:
    key = _cache_key(
        req, "center_manifold_map",
        ("system", "libration_point", "degree", "energy", "section_coord",
         "axis_x", "axis_y", "seeding_strategy", "n_seeds", "iterations"),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    native = NativeBackend.get()
    system_id = str(req.system).lower()
    libration_point = int(req.libration_point)
    degree = int(req.degree)
    energy = float(req.energy)
    section_coord = str(req.section_coord)
    kwargs: dict[str, Any] = {
        "system_id": system_id,
        "libration_point": libration_point,
        "degree": degree,
        "energy": energy,
        "section_coord": section_coord,
        "axis_x": str(req.axis_x),
        "axis_y": str(req.axis_y),
    }
    seeding = req.seeding_strategy
    if seeding is not None:
        kwargs["seeding_strategy"] = seeding
    n_seeds = req.n_seeds
    if n_seeds is not None:
        kwargs["n_seeds"] = int(n_seeds)
    iterations = req.iterations
    if iterations is not None:
        kwargs["iterations"] = int(iterations)
    payload = dict(native.generate_cr3bp_center_manifold_map(**kwargs))
    _cache_set(key, payload)
    return payload


def lift_cr3bp_center_manifold_map_point(req: Cr3bpCenterManifoldMapLiftPointRequest) -> dict[str, Any]:
    native = NativeBackend.get()
    return dict(
        native.lift_cr3bp_center_manifold_map_point(
            str(req.system).lower(),
            int(req.libration_point),
            int(req.degree),
            float(req.energy),
            str(req.section_coord),
            np.asarray(req.point, dtype=np.float64).reshape(-1),
        )
    )


def generate_cr3bp_libration_points(req: Cr3bpLibrationPointsRequest) -> dict[str, Any]:
    key = _cache_key(req, "libration_points", ("system",))
    cached = _cache_get(key)
    if cached is not None:
        return cached
    native = NativeBackend.get()
    out = dict(native.generate_cr3bp_libration_points(str(req.system).lower()))
    _cache_set(key, out)
    return out


def convert_cr3bp_output(
    system_id: str,
    output_times: list[float],
    output_states: list[list[float]],
) -> tuple[list[float], list[list[float]], dict[str, list[list[float]]]]:
    native = NativeBackend.get()
    converted = dict(
        native.convert_cr3bp_output(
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
