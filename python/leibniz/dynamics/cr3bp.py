from __future__ import annotations

import math
import time
from collections import OrderedDict
from copy import deepcopy
from functools import lru_cache
from typing import Any

import numpy as np

from leibniz.astro import BODY_CATALOG
from leibniz.astro.catalog import _CR3BP_DISTANCE_SCALE_KM, _CR3BP_SYSTEMS

from .common import _field


_ARTIFACT_CACHE_MAX_ITEMS = 256
_ARTIFACT_CACHE_TTL_S = 60.0 * 60.0
_artifact_cache: OrderedDict[tuple[Any, ...], tuple[float, dict[str, Any]]] = OrderedDict()
_CM_MAP_OBJECT_CACHE_MAX_ITEMS = 64
_cm_map_object_cache: OrderedDict[tuple[Any, ...], tuple[float, Any]] = OrderedDict()
_MANIFOLD_OBJECT_CACHE_MAX_ITEMS = 64
_manifold_object_cache: OrderedDict[tuple[Any, ...], tuple[float, Any]] = OrderedDict()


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


def _cm_map_object_get(key: tuple[Any, ...]) -> Any | None:
    now = time.time()
    expired_keys = [k for k, (ts, _) in _cm_map_object_cache.items() if now - ts > _ARTIFACT_CACHE_TTL_S]
    for k in expired_keys:
        _cm_map_object_cache.pop(k, None)
    cached = _cm_map_object_cache.get(key)
    if cached is None:
        return None
    ts, value = cached
    if now - ts > _ARTIFACT_CACHE_TTL_S:
        _cm_map_object_cache.pop(key, None)
        return None
    _cm_map_object_cache.move_to_end(key)
    return value


def _cm_map_object_set(key: tuple[Any, ...], value: Any) -> None:
    _cm_map_object_cache[key] = (time.time(), value)
    _cm_map_object_cache.move_to_end(key)
    while len(_cm_map_object_cache) > _CM_MAP_OBJECT_CACHE_MAX_ITEMS:
        _cm_map_object_cache.popitem(last=False)


def _manifold_object_get(key: tuple[Any, ...]) -> Any | None:
    now = time.time()
    expired_keys = [k for k, (ts, _) in _manifold_object_cache.items() if now - ts > _ARTIFACT_CACHE_TTL_S]
    for k in expired_keys:
        _manifold_object_cache.pop(k, None)
    cached = _manifold_object_cache.get(key)
    if cached is None:
        return None
    ts, value = cached
    if now - ts > _ARTIFACT_CACHE_TTL_S:
        _manifold_object_cache.pop(key, None)
        return None
    _manifold_object_cache.move_to_end(key)
    return value


def _manifold_object_set(key: tuple[Any, ...], value: Any) -> None:
    _manifold_object_cache[key] = (time.time(), value)
    _manifold_object_cache.move_to_end(key)
    while len(_manifold_object_cache) > _MANIFOLD_OBJECT_CACHE_MAX_ITEMS:
        _manifold_object_cache.popitem(last=False)


@lru_cache(maxsize=16)
def _cr3bp_system_info(system_id: str) -> dict[str, str | float]:
    key = system_id.lower()
    if key not in _CR3BP_SYSTEMS:
        raise ValueError(
            f"unknown CR3BP system '{system_id}', expected one of: {', '.join(_CR3BP_SYSTEMS.keys())}"
        )
    if key not in _CR3BP_DISTANCE_SCALE_KM:
        raise ValueError(f"missing CR3BP distance scale for system '{system_id}'")

    primary, secondary = _CR3BP_SYSTEMS[key]
    mu_primary = BODY_CATALOG[primary].mu
    mu_secondary = BODY_CATALOG[secondary].mu
    mu_total = mu_primary + mu_secondary

    distance_scale_km = _CR3BP_DISTANCE_SCALE_KM[key]
    mean_motion = math.sqrt(mu_total / (distance_scale_km**3))
    time_scale_s = 1.0 / mean_motion
    velocity_scale_km_s = distance_scale_km * mean_motion

    return {
        "key": key,
        "primary": primary,
        "secondary": secondary,
        "mu_primary": float(mu_primary),
        "mu_secondary": float(mu_secondary),
        "mu_total": float(mu_total),
        "mu": float(mu_secondary / mu_total),
        "distance_scale_km": float(distance_scale_km),
        "time_scale_s": float(time_scale_s),
        "velocity_scale_km_s": float(velocity_scale_km_s),
    }


def _cr3bp_mu_for_system(system_id: str) -> float:
    info = _cr3bp_system_info(system_id)
    return float(info["mu"])


def cr3bp_mu_for_system(system_id: str) -> float:
    return _cr3bp_mu_for_system(system_id)


def _cr3bp_state_geometry(system_id: str, state: np.ndarray) -> dict[str, float | bool]:
    info = _cr3bp_system_info(system_id)
    mu = float(info["mu"])
    mu1 = 1.0 - mu
    x = float(state[0])
    y = float(state[1])
    z = float(state[2])

    dx1 = x + mu
    dx2 = x - mu1
    r1 = math.sqrt(dx1 * dx1 + y * y + z * z)
    r2 = math.sqrt(dx2 * dx2 + y * y + z * z)

    out: dict[str, float | bool] = {
        "x": x,
        "y": y,
        "z": z,
        "r1": r1,
        "r2": r2,
        "mu": mu,
    }

    scale_km = float(info["distance_scale_km"])
    primary = str(info["primary"])
    secondary = str(info["secondary"])
    if scale_km > 0.0:
        primary_surface = BODY_CATALOG[primary].radius_km / scale_km
        secondary_surface = BODY_CATALOG[secondary].radius_km / scale_km
        out["primary_surface_radius"] = primary_surface
        out["secondary_surface_radius"] = secondary_surface
        out["inside_primary"] = r1 <= primary_surface
        out["inside_secondary"] = r2 <= secondary_surface

    return out


def cr3bp_state_geometry(system_id: str, state: np.ndarray) -> dict[str, float | bool]:
    return _cr3bp_state_geometry(system_id, state)


def _require_hiten_system():
    try:
        from hiten import System as HitenSystem  # type: ignore
    except Exception as exc:
        raise ImportError(
            "Failed to import `hiten`. Install it in this environment to enable CR3BP IC generation."
        ) from exc
    return HitenSystem


@lru_cache(maxsize=8)
def _hiten_system_from_mu(mu: float) -> Any:
    hiten_system = _require_hiten_system()
    return hiten_system.from_mu(float(mu))


@lru_cache(maxsize=16)
def _hiten_libration_point(mu: float, libration_point: int) -> Any:
    system = _hiten_system_from_mu(float(mu))
    return system.get_libration_point(int(libration_point))


def _finite_positive(value: Any, name: str) -> float:
    v = float(value)
    if not math.isfinite(v) or v <= 0.0:
        raise ValueError(f"{name} must be finite and > 0")
    return v


def _create_cr3bp_orbit(req: Any, *, allow_lissajous: bool = True) -> tuple[dict[str, str | float], Any]:
    system_id = str(_field(req, "system", "earth_moon")).lower()
    info = _cr3bp_system_info(system_id)
    family = str(_field(req, "family", "halo")).lower()
    libration_point = int(_field(req, "libration_point", 1))
    if libration_point not in (1, 2):
        raise ValueError("libration_point must be 1 or 2")
    if not allow_lissajous and family == "lissajous":
        raise ValueError("orbit-family continuation is currently supported for halo, lyapunov, and vertical")

    mu = float(info["mu"])
    point = _hiten_libration_point(mu, libration_point)

    if family == "halo":
        amplitude_z = _finite_positive(_field(req, "amplitude_z", None), "amplitude_z")
        zenith = str(_field(req, "zenith", "northern")).lower()
        orbit = point.create_orbit("halo", amplitude_z=amplitude_z, zenith=zenith)
    elif family == "lyapunov":
        amplitude_x = _finite_positive(_field(req, "amplitude_x", None), "amplitude_x")
        orbit = point.create_orbit("lyapunov", amplitude_x=amplitude_x)
    elif family == "vertical":
        amplitude_z = _finite_positive(_field(req, "amplitude_z", None), "amplitude_z")
        orbit = point.create_orbit("vertical", amplitude_z=amplitude_z)
    elif family == "lissajous":
        amplitude_y = _finite_positive(_field(req, "amplitude_y", None), "amplitude_y")
        amplitude_z = _finite_positive(_field(req, "amplitude_z", None), "amplitude_z")
        phi = float(_field(req, "phi", 0.0))
        psi = float(_field(req, "psi", 0.0))
        orbit = point.create_orbit(
            "lissajous",
            amplitude_y=amplitude_y,
            amplitude_z=amplitude_z,
            phi=phi,
            psi=psi,
        )
    else:
        raise ValueError(
            "unsupported family; expected one of: halo, lyapunov, vertical, lissajous"
        )
    return info, orbit


def _serialize_traj_states_km(traj: Any, distance_scale_km: float) -> list[list[float]]:
    states = np.asarray(getattr(traj, "states", []), dtype=np.float64)
    if states.ndim != 2 or states.shape[1] < 3:
        return []
    states_km = states[:, :3] * float(distance_scale_km)
    return states_km.tolist()


def _parse_coefficients_table(raw_text: str) -> list[dict[str, str]]:
    def _is_float_token(token: str) -> bool:
        try:
            float(token)
            return True
        except Exception:
            return False

    rows: list[dict[str, str]] = []
    for line in (raw_text or "").splitlines():
        txt = line.strip()
        if not txt:
            continue
        if ":" in txt:
            lhs, rhs = txt.split(":", 1)
            rows.append({"term": lhs.strip(), "value": rhs.strip()})
        elif "=" in txt:
            lhs, rhs = txt.split("=", 1)
            rows.append({"term": lhs.strip(), "value": rhs.strip()})
        else:
            parts = txt.split()
            if len(parts) >= 2 and _is_float_token(parts[-1]):
                rows.append({"term": " ".join(parts[:-1]), "value": parts[-1]})
            # Ignore pure header/label lines that do not carry numeric values.
    return rows


def generate_cr3bp_initial_condition(req: Any) -> dict[str, Any]:
    key = _cache_key(
        req,
        "initial_condition",
        ("system", "family", "libration_point", "amplitude_x", "amplitude_y", "amplitude_z", "zenith", "phi", "psi"),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    system_id = str(_field(req, "system", "earth_moon")).lower()
    info, orbit = _create_cr3bp_orbit(req, allow_lissajous=True)
    mu = float(info["mu"])
    family = str(_field(req, "family", "halo")).lower()
    libration_point = int(_field(req, "libration_point", 1))

    try:
        orbit.correct()
    except NotImplementedError as exc:
        if family != "lissajous":
            raise ValueError(
                f"Hiten does not support differential correction for '{family}' orbits in this version."
            ) from exc

    initial_state = np.asarray(orbit.initial_state, dtype=np.float64).reshape(-1)
    if initial_state.size != 6:
        raise ValueError("corrected initial state must have 6 elements")

    period_raw = getattr(orbit, "period", None)
    jacobi_raw = getattr(orbit, "jacobi", None)
    period_nd = (
        float(period_raw)
        if period_raw is not None and math.isfinite(float(period_raw))
        else None
    )
    jacobi = (
        float(jacobi_raw)
        if jacobi_raw is not None and math.isfinite(float(jacobi_raw))
        else None
    )

    payload = {
        "system": system_id,
        "family": family,
        "libration_point": libration_point,
        "mu": mu,
        "initial_state": initial_state.tolist(),
        "period_nd": period_nd,
        "jacobi": jacobi,
    }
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
    info, seed = _create_cr3bp_orbit(req, allow_lissajous=False)
    distance_scale_km = float(info["distance_scale_km"])
    family = str(_field(req, "family", "halo")).lower()
    libration_point = int(_field(req, "libration_point", 1))

    logs = ["Create seed orbit", "Run differential corrector", "Propagate seed orbit"]
    seed.correct()
    seed.propagate(steps=int(_field(req, "propagation_steps", 1000)))

    target_axis = str(_field(req, "target_axis", "auto")).lower()
    if target_axis not in ("auto", "x", "y", "z"):
        raise ValueError("target_axis must be one of: auto, x, y, z")
    allowed_axes = {
        "halo": ("auto", "z"),
        "lyapunov": ("auto", "x", "y"),
        "vertical": ("auto", "x", "y", "z"),
    }.get(family)
    if not allowed_axes:
        raise ValueError("orbit-family continuation is currently supported for halo, lyapunov, and vertical")
    if target_axis not in allowed_axes:
        raise ValueError(f"target_axis='{target_axis}' is not valid for family '{family}' (allowed: {allowed_axes})")

    if target_axis == "auto":
        if family in ("halo", "vertical"):
            seed_param = float(seed.initial_state[2])
            target_axis = "z"
        elif family == "lyapunov":
            seed_param = float(seed.initial_state[0])
            target_axis = "x"
        else:
            raise ValueError("orbit-family continuation is currently supported for halo, lyapunov, and vertical")
    else:
        axis_index = {"x": 0, "y": 1, "z": 2}[target_axis]
        seed_param = float(seed.initial_state[axis_index])

    target_value = float(_field(req, "target_parameter", seed_param + 0.1))
    step_value = _finite_positive(_field(req, "step_size", 0.01), "step_size")
    max_members = int(_field(req, "max_members", 30))
    if max_members <= 1:
        raise ValueError("max_members must be > 1")

    try:
        from hiten.algorithms.continuation.options import OrbitContinuationOptions  # type: ignore
        from hiten.system.family import OrbitFamily  # type: ignore
    except Exception as exc:
        raise ImportError("Failed to import hiten continuation modules for orbit-family generation.") from exc

    options = OrbitContinuationOptions(
        target=([seed_param], [target_value]),
        step=(step_value,),
        max_members=max_members,
    )
    logs.append(f"Run continuation on axis '{target_axis}'")
    continuation = seed.generate(options)
    family_obj = OrbitFamily.from_result(continuation)
    logs.append("Propagate family trajectories")
    family_obj.propagate(steps=int(_field(req, "propagation_steps", 1000)))

    trajectories: list[dict[str, Any]] = []
    for idx, orb in enumerate(family_obj.orbits):
        traj = getattr(orb, "trajectory", None)
        if traj is None:
            continue
        states_rot_km = _serialize_traj_states_km(traj, distance_scale_km)
        if not states_rot_km:
            continue
        trajectories.append(
            {
                "id": f"F{idx + 1}",
                "states_rot_km": states_rot_km,
                "period_nd": float(orb.period) if getattr(orb, "period", None) else None,
                "jacobi": float(orb.jacobi) if getattr(orb, "jacobi", None) else None,
            }
        )

    payload = {
        "system": system_id,
        "family": family,
        "libration_point": libration_point,
        "accepted_count": int(getattr(continuation, "accepted_count", len(trajectories))),
        "rejected_count": int(getattr(continuation, "rejected_count", 0)),
        "success_rate": float(getattr(continuation, "success_rate", 0.0)),
        "iterations": int(getattr(continuation, "iterations", 0)),
        "trajectories": trajectories,
        "logs": logs + [f"Done: {len(trajectories)} trajectories generated."],
    }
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
    info, orbit = _create_cr3bp_orbit(req, allow_lissajous=False)
    distance_scale_km = float(info["distance_scale_km"])
    family = str(_field(req, "family", "halo")).lower()
    libration_point = int(_field(req, "libration_point", 1))

    logs = ["Create seed orbit", "Run differential corrector", "Propagate seed orbit"]
    orbit.correct()
    orbit.propagate(steps=int(_field(req, "propagation_steps", 1000)))

    stable = bool(_field(req, "stable", True))
    direction = str(_field(req, "direction", "positive")).lower()
    if direction not in ("positive", "negative"):
        raise ValueError("direction must be 'positive' or 'negative'")
    manifold = orbit.manifold(stable=stable, direction=direction)
    logs.append("Compute manifold trajectories")
    result = manifold.compute(
        step=float(_field(req, "step", 0.02)),
        integration_fraction=float(_field(req, "integration_fraction", 0.75)),
        NN=int(_field(req, "eigenvector_index", 1)),
        displacement=float(_field(req, "displacement", 1e-6)),
        dt=float(_field(req, "dt", 1e-3)),
        method=str(_field(req, "method", "adaptive")),
        order=int(_field(req, "order", 8)),
    )

    trajectories: list[dict[str, Any]] = []
    for idx, traj in enumerate(getattr(manifold, "trajectories", [])):
        states_rot_km = _serialize_traj_states_km(traj, distance_scale_km)
        if not states_rot_km:
            continue
        trajectories.append(
            {
                "id": f"M{idx + 1}",
                "states_rot_km": states_rot_km,
            }
        )

    payload = {
        "system": system_id,
        "family": family,
        "libration_point": libration_point,
        "stable": stable,
        "direction": direction,
        "success_rate": float(getattr(result, "success_rate", 0.0)),
        "trajectories": trajectories,
        "logs": logs + [f"Done: {len(trajectories)} manifold trajectories computed."],
    }
    _cache_set(key, payload)
    return payload


def _serialize_points2d(points: Any) -> list[list[float]]:
    arr = np.asarray(points, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] < 2:
        return []
    out: list[list[float]] = []
    for row in arr[:, :2]:
        x = float(row[0])
        y = float(row[1])
        if math.isfinite(x) and math.isfinite(y):
            out.append([x, y])
    return out


def _connection_seed_payload(seed_cfg: Any) -> dict[str, Any]:
    return {
        "family": str(_field(seed_cfg, "family", "halo")).lower(),
        "libration_point": int(_field(seed_cfg, "libration_point", 1)),
        "amplitude_x": _field(seed_cfg, "amplitude_x", None),
        "amplitude_z": _field(seed_cfg, "amplitude_z", None),
        "zenith": str(_field(seed_cfg, "zenith", "northern")).lower(),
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


def _get_connection_manifold_object(req: Any, side: str, system_id: str) -> tuple[Any, dict[str, Any]]:
    seed_cfg = _field(req, f"{side}_seed", {})
    manifold_cfg = _field(req, f"{side}_manifold", {})
    seed_payload = _connection_seed_payload(seed_cfg)
    manifold_payload = _connection_manifold_payload(manifold_cfg)
    cache_payload = {
        "system": system_id,
        "side": side,
        "seed": seed_payload,
        "manifold": manifold_payload,
    }
    key = _cache_key_from_payload(req, f"heteroclinic_manifold_object_{side}", cache_payload)
    manifold = _manifold_object_get(key)
    if manifold is not None:
        return manifold, {
            "cached": True,
            "family": str(seed_payload["family"]),
            "libration_point": int(seed_payload["libration_point"]),
            "stable": bool(manifold_payload["stable"]),
            "direction": str(manifold_payload["direction"]),
        }

    orbit_req = {
        "system": system_id,
        "family": seed_payload["family"],
        "libration_point": seed_payload["libration_point"],
        "zenith": seed_payload["zenith"],
    }
    if seed_payload["amplitude_x"] is not None:
        orbit_req["amplitude_x"] = seed_payload["amplitude_x"]
    if seed_payload["amplitude_z"] is not None:
        orbit_req["amplitude_z"] = seed_payload["amplitude_z"]

    _info, orbit = _create_cr3bp_orbit(orbit_req, allow_lissajous=False)
    orbit.correct()
    orbit.propagate(steps=int(manifold_payload["propagation_steps"]))

    direction = str(manifold_payload["direction"]).lower()
    if direction not in ("positive", "negative"):
        raise ValueError("direction must be 'positive' or 'negative'")
    manifold = orbit.manifold(stable=bool(manifold_payload["stable"]), direction=direction)
    manifold.compute(
        step=_finite_positive(manifold_payload["step"], "step"),
        integration_fraction=_finite_positive(manifold_payload["integration_fraction"], "integration_fraction"),
        NN=int(manifold_payload["eigenvector_index"]),
        displacement=_finite_positive(manifold_payload["displacement"], "displacement"),
        dt=_finite_positive(manifold_payload["dt"], "dt"),
        method=str(manifold_payload["method"]),
        order=int(manifold_payload["order"]),
    )
    _manifold_object_set(key, manifold)
    return manifold, {
        "cached": False,
        "family": str(seed_payload["family"]),
        "libration_point": int(seed_payload["libration_point"]),
        "stable": bool(manifold_payload["stable"]),
        "direction": direction,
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
        "eps2d": float(_field(search_cfg, "eps2d", 1e-3)),
        "n_workers": _field(search_cfg, "n_workers", 1),
    }
    key = _cache_key_from_payload(req, "heteroclinic_connections", key_payload)
    cached = _cache_get(key)
    if cached is not None:
        return cached

    system_id = str(_field(req, "system", "earth_moon")).lower()
    info = _cr3bp_system_info(system_id)
    mu = float(info["mu"])
    logs: list[str] = ["Build source and target manifolds"]

    source_manifold, source_meta = _get_connection_manifold_object(req, "source", system_id)
    target_manifold, target_meta = _get_connection_manifold_object(req, "target", system_id)
    if source_meta["cached"]:
        logs.append("Source manifold cache hit")
    if target_meta["cached"]:
        logs.append("Target manifold cache hit")

    section_axis = str(_field(section_cfg, "section_axis", "x")).lower()
    if section_axis not in ("x", "y", "z"):
        raise ValueError("section_axis must be one of: x, y, z")
    section_offset_raw = _field(section_cfg, "section_offset", None)
    section_offset = float(section_offset_raw) if section_offset_raw is not None else (1.0 - mu)
    plane_coords_raw = _field(section_cfg, "plane_coords", ("y", "z"))
    if not isinstance(plane_coords_raw, (list, tuple)) or len(plane_coords_raw) != 2:
        raise ValueError("plane_coords must contain exactly two entries")
    plane_coords = (str(plane_coords_raw[0]).lower(), str(plane_coords_raw[1]).lower())
    for coord in plane_coords:
        if coord not in ("x", "y", "z"):
            raise ValueError("plane_coords entries must be one of: x, y, z")
    if plane_coords[0] == plane_coords[1]:
        raise ValueError("plane_coords must contain two distinct coordinates")
    if section_axis in plane_coords:
        raise ValueError("plane_coords cannot include section_axis")
    direction_raw = _field(section_cfg, "direction", None)
    direction = None if direction_raw is None else int(direction_raw)
    if direction not in (None, 1, -1):
        raise ValueError("direction must be one of: 1, -1, or null")

    delta_v_tol = _finite_positive(_field(search_cfg, "delta_v_tol", 1.0), "delta_v_tol")
    ballistic_tol = _finite_positive(_field(search_cfg, "ballistic_tol", 1e-8), "ballistic_tol")
    eps2d = _finite_positive(_field(search_cfg, "eps2d", 1e-3), "eps2d")
    n_workers_raw = _field(search_cfg, "n_workers", 1)
    n_workers = None if n_workers_raw is None else int(n_workers_raw)
    if n_workers is not None and n_workers <= 0:
        raise ValueError("n_workers must be > 0 or null")

    try:
        from hiten.algorithms.connections import ConnectionPipeline  # type: ignore
        from hiten.algorithms.connections.config import ConnectionConfig  # type: ignore
        from hiten.algorithms.connections.options import ConnectionOptions  # type: ignore
        from hiten.algorithms.poincare import SynodicMapConfig  # type: ignore
    except Exception as exc:
        raise ImportError("Failed to import hiten connection modules.") from exc

    logs.append("Compute manifold intersections on synodic section")
    section = SynodicMapConfig(
        section_axis=section_axis,
        section_offset=section_offset,
        plane_coords=plane_coords,
    )
    config = ConnectionConfig(section=section, direction=direction)
    options = ConnectionOptions(
        delta_v_tol=float(delta_v_tol),
        ballistic_tol=float(ballistic_tol),
        eps2d=float(eps2d),
        n_workers=n_workers,
    )
    pipeline = ConnectionPipeline.with_default_engine(config=config)
    raw_result = pipeline.solve(source_manifold, target_manifold, options=options)
    raw_connections = list(getattr(raw_result, "connections", []) or [])

    interface = pipeline._get_interface()  # noqa: SLF001 - mirrors hiten internal plotting pipeline
    direction_u = interface._apply_direction_correction(source_manifold, config.direction)  # noqa: SLF001
    direction_s = interface._apply_direction_correction(target_manifold, config.direction)  # noqa: SLF001
    sec_u = interface.to_section(manifold=source_manifold, config=config.section, direction=direction_u)
    sec_s = interface.to_section(manifold=target_manifold, config=config.section, direction=direction_s)
    points_src = _serialize_points2d(getattr(sec_u, "points", []))
    points_tgt = _serialize_points2d(getattr(sec_s, "points", []))
    labels = [str(x) for x in getattr(sec_u, "labels", plane_coords)]

    connections: list[dict[str, Any]] = []
    for idx, conn in enumerate(raw_connections):
        point2d = np.asarray(getattr(conn, "point2d", []), dtype=np.float64).reshape(-1)
        state_u = np.asarray(getattr(conn, "state_u", []), dtype=np.float64).reshape(-1)
        state_s = np.asarray(getattr(conn, "state_s", []), dtype=np.float64).reshape(-1)
        if point2d.size < 2 or state_u.size < 6 or state_s.size < 6:
            continue
        kind = str(getattr(conn, "kind", "impulsive")).lower()
        if kind not in ("impulsive", "ballistic"):
            kind = "impulsive"
        connections.append(
            {
                "id": f"C{idx + 1}",
                "kind": kind,
                "delta_v": float(getattr(conn, "delta_v", 0.0)),
                "point2d": [float(point2d[0]), float(point2d[1])],
                "state_u": state_u[:6].astype(float).tolist(),
                "state_s": state_s[:6].astype(float).tolist(),
                "index_u": int(getattr(conn, "index_u", -1)),
                "index_s": int(getattr(conn, "index_s", -1)),
                "trajectory_index_u": int(getattr(conn, "trajectory_index_u", -1)),
                "trajectory_index_s": int(getattr(conn, "trajectory_index_s", -1)),
            }
        )
    connections.sort(key=lambda item: float(item.get("delta_v", math.inf)))

    ballistic_count = sum(1 for item in connections if item["kind"] == "ballistic")
    impulsive_count = max(0, len(connections) - ballistic_count)
    best_delta_v = float(connections[0]["delta_v"]) if connections else None
    logs.append(f"Done: {len(connections)} heteroclinic connection(s) found.")

    payload = {
        "system": system_id,
        "section_axis": section_axis,
        "section_offset": float(section_offset),
        "plane_coords": [str(plane_coords[0]), str(plane_coords[1])],
        "direction": direction,
        "points_src": points_src,
        "points_tgt": points_tgt,
        "labels": labels,
        "connections": connections,
        "connection_count": len(connections),
        "ballistic_count": ballistic_count,
        "impulsive_count": impulsive_count,
        "best_delta_v": best_delta_v,
        "logs": logs,
    }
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
    system_id = str(_field(req, "system", "earth_moon")).lower()
    info = _cr3bp_system_info(system_id)
    mu = float(info["mu"])
    libration_point = int(_field(req, "libration_point", 1))
    if libration_point not in (1, 2):
        raise ValueError("libration_point must be 1 or 2")
    degree = int(_field(req, "degree", 6))
    if degree <= 0:
        raise ValueError("degree must be > 0")
    energy = float(_field(req, "energy", 0.7))
    section_coord = str(_field(req, "section_coord", "q3"))

    logs = ["Build center manifold", "Compute center-manifold normal form", "Convert seed to synodic state"]
    seed = np.asarray(
        _center_manifold_seed(
            mu=mu,
            libration_point=libration_point,
            degree=degree,
            energy=energy,
            section_coord=section_coord,
        ),
        dtype=np.float64,
    ).reshape(-1)
    if seed.size != 6:
        raise ValueError("center manifold seed must have 6 elements")
    coeff_rows = _center_manifold_coefficients(
        mu=mu,
        libration_point=libration_point,
        degree=degree,
    )
    payload = {
        "system": system_id,
        "libration_point": libration_point,
        "degree": degree,
        "energy": energy,
        "section_coord": section_coord,
        "seed_state": seed.tolist(),
        "coefficients": [{"term": term, "value": value} for term, value in coeff_rows],
        "logs": logs + [f"Done: center manifold degree {degree} at L{libration_point}."],
    }
    _cache_set(key, payload)
    return payload


def generate_cr3bp_center_manifold_map(req: Any) -> dict[str, Any]:
    key = _cache_key(
        req,
        "center_manifold_map",
        ("system", "libration_point", "degree", "energy", "section_coord", "axis_x", "axis_y"),
    )
    cached = _cache_get(key)
    if cached is not None:
        return cached
    pm, meta = _get_center_manifold_map_object(req)
    system_id = str(meta["system_id"])
    mu = float(meta["mu"])
    libration_point = int(meta["libration_point"])
    degree = int(meta["degree"])
    energy = float(meta["energy"])
    section_coord = str(meta["section_coord"])
    section = pm.get_section(section_coord)
    valid_axes = [str(x) for x in getattr(section, "labels", ())]
    default_x = valid_axes[0] if valid_axes else "p2"
    default_y = valid_axes[1] if len(valid_axes) > 1 else default_x
    axis_x = str(_field(req, "axis_x", default_x))
    axis_y = str(_field(req, "axis_y", default_y))
    if axis_x not in valid_axes or axis_y not in valid_axes:
        raise ValueError(f"Axis selection must be in {tuple(valid_axes)}")

    logs = ["Build center manifold", "Compute center-manifold normal form", "Compute Poincare map section"]
    points = np.asarray(pm.get_points(section_coord=section_coord, axes=(axis_x, axis_y)), dtype=np.float64)
    if points.ndim != 2 or points.shape[1] < 2:
        point_list: list[list[float]] = []
    else:
        point_list = points[:, :2].tolist()
    coeff_rows = _center_manifold_coefficients(
        mu=mu,
        libration_point=libration_point,
        degree=degree,
    )
    payload = {
        "system": system_id,
        "libration_point": libration_point,
        "degree": degree,
        "energy": energy,
        "section_coord": section_coord,
        "axis_x": axis_x,
        "axis_y": axis_y,
        "valid_axes": list(valid_axes),
        "points": point_list,
        "coefficients": [{"term": term, "value": value} for term, value in coeff_rows],
        "logs": logs + [f"Done: {len(point_list)} section points generated."],
    }
    _cache_set(key, payload)
    return payload


def lift_cr3bp_center_manifold_map_point(req: Any) -> dict[str, Any]:
    pm, meta = _get_center_manifold_map_object(req)
    system_id = str(meta["system_id"])
    libration_point = int(meta["libration_point"])
    degree = int(meta["degree"])
    energy = float(meta["energy"])
    section_coord = str(meta["section_coord"])
    point = np.asarray(_field(req, "point", []), dtype=np.float64).reshape(-1)
    if point.size < 2 or not np.isfinite(point[:2]).all():
        raise ValueError("point must contain two finite values [x, y]")
    xy = point[:2]
    seed = np.asarray(pm.to_synodic(xy, section_coord=section_coord), dtype=np.float64).reshape(-1)
    if seed.size != 6:
        raise ValueError("lifted synodic seed must have 6 elements")
    return {
        "system": system_id,
        "libration_point": libration_point,
        "degree": degree,
        "energy": energy,
        "section_coord": section_coord,
        "point": xy.tolist(),
        "seed_state": seed.tolist(),
        "logs": ["Lift map point to synodic state", "Done: lifted to 6D synodic seed."],
    }


def generate_cr3bp_libration_points(req: Any) -> dict[str, Any]:
    key = _cache_key(req, "libration_points", ("system",))
    cached = _cache_get(key)
    if cached is not None:
        return cached
    system_id = str(_field(req, "system", "earth_moon")).lower()
    payload = _libration_points_payload(system_id)
    out = {
        "system": str(payload["system"]),
        "primary": str(payload["primary"]),
        "secondary": str(payload["secondary"]),
        "mu": float(payload["mu"]),
        "points": [dict(point) for point in payload["points"]],
    }
    _cache_set(key, out)
    return out


@lru_cache(maxsize=64)
def _center_manifold_seed(
    *,
    mu: float,
    libration_point: int,
    degree: int,
    energy: float,
    section_coord: str,
) -> tuple[float, float, float, float, float, float]:
    point = _hiten_libration_point(mu, libration_point)
    cm = point.get_center_manifold(degree=degree)
    cm.compute()
    seed = np.asarray(cm.to_synodic([0.0, 0.0], energy, section_coord), dtype=np.float64).reshape(-1)
    if seed.size != 6:
        raise ValueError("center manifold seed must have 6 elements")
    return tuple(float(v) for v in seed.tolist())


@lru_cache(maxsize=64)
def _center_manifold_map_points(
    *,
    mu: float,
    libration_point: int,
    degree: int,
    energy: float,
    section_coord: str,
    axis_x: str,
    axis_y: str,
) -> tuple[tuple[float, float], ...]:
    point = _hiten_libration_point(mu, libration_point)
    cm = point.get_center_manifold(degree=degree)
    cm.compute()
    pm = cm.poincare_map(energy=energy)
    pm.compute(section_coord=section_coord)
    points = np.asarray(pm.get_points(section_coord=section_coord, axes=(axis_x, axis_y)), dtype=np.float64)
    if points.ndim != 2 or points.shape[1] < 2:
        return tuple()
    return tuple((float(row[0]), float(row[1])) for row in points[:, :2])


@lru_cache(maxsize=64)
def _center_manifold_valid_axes(
    *,
    mu: float,
    libration_point: int,
    degree: int,
    energy: float,
    section_coord: str,
) -> tuple[str, ...]:
    point = _hiten_libration_point(mu, libration_point)
    cm = point.get_center_manifold(degree=degree)
    cm.compute()
    pm = cm.poincare_map(energy=energy)
    pm.compute(section_coord=section_coord)
    section = pm.get_section(section_coord)
    labels = tuple(str(x) for x in getattr(section, "labels", ()))
    return labels


@lru_cache(maxsize=64)
def _center_manifold_coefficients(
    *,
    mu: float,
    libration_point: int,
    degree: int,
) -> tuple[tuple[str, str], ...]:
    point = _hiten_libration_point(mu, libration_point)
    cm = point.get_center_manifold(degree=degree)
    cm.compute()
    try:
        raw = str(cm.coefficients(form="center_manifold_real", degree=degree))
    except Exception:
        return tuple()
    rows = _parse_coefficients_table(raw)
    return tuple((str(r.get("term", "")), str(r.get("value", ""))) for r in rows)


def _get_center_manifold_map_object(req: Any) -> tuple[Any, dict[str, Any]]:
    system_id = str(_field(req, "system", "earth_moon")).lower()
    info = _cr3bp_system_info(system_id)
    mu = float(info["mu"])
    libration_point = int(_field(req, "libration_point", 1))
    if libration_point not in (1, 2):
        raise ValueError("libration_point must be 1 or 2")
    degree = int(_field(req, "degree", 6))
    if degree <= 0:
        raise ValueError("degree must be > 0")
    energy = float(_field(req, "energy", 0.7))
    section_coord = str(_field(req, "section_coord", "q3"))

    key = _cache_key(
        req,
        "center_manifold_map_object",
        ("system", "libration_point", "degree", "energy", "section_coord"),
    )
    pm = _cm_map_object_get(key)
    if pm is None:
        point = _hiten_libration_point(mu, libration_point)
        cm = point.get_center_manifold(degree=degree)
        cm.compute()
        pm = cm.poincare_map(energy=energy)
        pm.compute(section_coord=section_coord)
        _cm_map_object_set(key, pm)

    return pm, {
        "system_id": system_id,
        "mu": mu,
        "libration_point": libration_point,
        "degree": degree,
        "energy": energy,
        "section_coord": section_coord,
    }


@lru_cache(maxsize=16)
def _libration_points_payload(system_id: str) -> dict[str, Any]:
    info = _cr3bp_system_info(system_id)
    mu = float(info["mu"])
    distance_scale_km = float(info["distance_scale_km"])
    primary = str(info["primary"])
    secondary = str(info["secondary"])
    system = _hiten_system_from_mu(mu)

    points: list[dict[str, Any]] = []
    for index in (1, 2, 3, 4, 5):
        point = system.get_libration_point(index)
        pos = np.asarray(point.position, dtype=np.float64).reshape(-1)
        if pos.size != 3:
            raise ValueError(f"libration point L{index} position must have 3 elements")
        jacobi_raw = getattr(point, "jacobi", None)
        jacobi = (
            float(jacobi_raw)
            if jacobi_raw is not None and math.isfinite(float(jacobi_raw))
            else None
        )
        points.append(
            {
                "id": f"L{index}",
                "index": index,
                "position_rot_nd": pos.tolist(),
                "position_rot_km": (pos * distance_scale_km).tolist(),
                "jacobi": jacobi,
            }
        )

    return {
        "system": system_id,
        "primary": primary,
        "secondary": secondary,
        "mu": mu,
        "points": points,
    }


def convert_cr3bp_output(
    system_id: str,
    output_times: list[float],
    output_states: list[list[float]],
) -> tuple[list[float], list[list[float]], dict[str, list[list[float]]]]:
    system_info = _cr3bp_system_info(system_id)
    distance_scale_km = float(system_info["distance_scale_km"])
    time_scale_s = float(system_info["time_scale_s"])
    velocity_scale_km_s = float(system_info["velocity_scale_km_s"])
    mu = float(system_info["mu"])
    primary = str(system_info["primary"])
    secondary = str(system_info["secondary"])

    raw_times_nd = list(output_times)
    for i, state in enumerate(output_states):
        tau = float(raw_times_nd[i])
        c = math.cos(tau)
        s_t = math.sin(tau)

        x_rot = float(state[0])
        y_rot = float(state[1])
        z_rot = float(state[2])

        x_in = c * x_rot - s_t * y_rot
        y_in = s_t * x_rot + c * y_rot
        z_in = z_rot

        state[0] = x_in * distance_scale_km
        state[1] = y_in * distance_scale_km
        state[2] = z_in * distance_scale_km

        if len(state) >= 6:
            vx_rot = float(state[3])
            vy_rot = float(state[4])
            vz_rot = float(state[5])
            vx_in = c * vx_rot - s_t * vy_rot - y_in
            vy_in = s_t * vx_rot + c * vy_rot + x_in
            state[3] = vx_in * velocity_scale_km_s
            state[4] = vy_in * velocity_scale_km_s
            state[5] = vz_rot * velocity_scale_km_s

    primary_positions: list[list[float]] = []
    secondary_positions: list[list[float]] = []
    for tau in raw_times_nd:
        tau_f = float(tau)
        c = math.cos(tau_f)
        s_t = math.sin(tau_f)
        primary_positions.append(
            [-mu * c * distance_scale_km, -mu * s_t * distance_scale_km, 0.0]
        )
        secondary_positions.append(
            [(1.0 - mu) * c * distance_scale_km, (1.0 - mu) * s_t * distance_scale_km, 0.0]
        )

    body_ephem = {
        primary: primary_positions,
        secondary: secondary_positions,
    }
    output_times_s = [float(t_nd) * time_scale_s for t_nd in raw_times_nd]
    return output_times_s, output_states, body_ephem
