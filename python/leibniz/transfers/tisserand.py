"""Tisserand graph computation service."""

from __future__ import annotations

import math
from typing import Any

from leibniz.astro import BODY_CATALOG


MU_SUN = BODY_CATALOG["sun"].mu
AU_KM = 149_597_870.7


def compute_tisserand_graph(req: Any) -> dict[str, Any]:
    """Compute Tisserand contour data for one or more bodies."""
    body_ids = list(getattr(req, "bodies", ["venus", "earth", "mars", "jupiter"]))
    v_inf_min = float(getattr(req, "v_inf_min", 1.0))
    v_inf_max = float(getattr(req, "v_inf_max", 15.0))
    n_contours = int(getattr(req, "n_contours", 10))
    n_points = int(getattr(req, "n_points", 100))

    if v_inf_min >= v_inf_max or v_inf_min < 0:
        raise ValueError("v_inf_min must be non-negative and less than v_inf_max")
    if n_contours < 1 or n_contours > 50:
        raise ValueError("n_contours must be between 1 and 50")

    grids = []
    for body_id in body_ids:
        key = body_id.strip().lower()
        if key not in BODY_CATALOG:
            raise ValueError(f"Unknown body: {body_id}")
        body = BODY_CATALOG[key]
        if body.semi_major_axis_km <= 0:
            continue
        grid = _compute_body_grid(key, body, v_inf_min, v_inf_max, n_contours, n_points)
        grids.append(grid)

    return {"grids": grids}


def _compute_body_grid(
    body_id: str,
    body: Any,
    v_inf_min: float,
    v_inf_max: float,
    n_contours: int,
    n_points: int,
) -> dict[str, Any]:
    a_p = body.semi_major_axis_km
    v_p = math.sqrt(MU_SUN / a_p)

    contours = []
    v_inf_step = (v_inf_max - v_inf_min) / max(n_contours - 1, 1) if n_contours > 1 else 0
    for i in range(n_contours):
        v_inf = v_inf_min + i * v_inf_step
        tisserand = 3.0 - (v_inf / v_p) ** 2
        if tisserand <= 0 or tisserand > 3.0:
            continue
        contour = _compute_contour(a_p, tisserand, v_inf, n_points)
        if contour["r_p_au"]:
            contours.append(contour)

    return {
        "body_id": body_id,
        "color": body.color,
        "contours": contours,
    }


def _compute_contour(
    a_p: float,
    tisserand: float,
    v_inf: float,
    n_points: int,
) -> dict[str, Any]:
    r_p_min = 0.1 * AU_KM
    r_p_max = 3.0 * a_p
    r_p_step = (r_p_max - r_p_min) / max(n_points - 1, 1)

    r_p_au = []
    r_a_au = []

    for j in range(n_points):
        r_p = r_p_min + j * r_p_step
        r_a = _solve_ra(tisserand, a_p, r_p)
        if r_a is not None and r_a >= r_p and r_a < 100 * AU_KM:
            r_p_au.append(r_p / AU_KM)
            r_a_au.append(r_a / AU_KM)

    return {
        "v_inf": v_inf,
        "r_p_au": r_p_au,
        "r_a_au": r_a_au,
    }


def _solve_ra(tisserand: float, a_p: float, r_p: float) -> float | None:
    r_a = max(r_p, a_p)
    for _ in range(50):
        s = r_p + r_a
        if s <= 0:
            return None
        prod = r_p * r_a
        sqrt_arg = 2.0 * prod / (s * a_p)
        if sqrt_arg < 0:
            return None
        sqrt_val = math.sqrt(sqrt_arg)
        f_val = 2.0 * a_p / s + 2.0 * sqrt_val - tisserand

        df_ds = -2.0 * a_p / (s * s)
        if sqrt_arg > 1e-30:
            dsqrt_dra = r_p * r_p / (sqrt_val * s * s * a_p)
        else:
            dsqrt_dra = 0.0
        df_dra = df_ds + 2.0 * dsqrt_dra
        if abs(df_dra) < 1e-30:
            break

        delta = f_val / df_dra
        r_a -= delta
        if r_a < r_p * 0.5:
            r_a = r_p
        if abs(delta) < 1e-6:
            return r_a

    s = r_p + r_a
    sqrt_arg = 2.0 * r_p * r_a / (s * a_p)
    if sqrt_arg < 0:
        return None
    t_check = 2.0 * a_p / s + 2.0 * math.sqrt(sqrt_arg)
    if abs(t_check - tisserand) < 1e-3:
        return r_a
    return None
