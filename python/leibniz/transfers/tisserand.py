"""Tisserand graph computation service."""

from __future__ import annotations

from typing import Any

from leibniz.astro.catalog import BODY_CATALOG
from leibniz.native import NativeBackend
from leibniz.types import TisserandRequest


def compute_tisserand_graph(req: TisserandRequest) -> dict[str, Any]:
    """Compute Tisserand contour data for one or more bodies."""
    body_ids = list(req.bodies)
    v_inf_min = float(req.v_inf_min)
    v_inf_max = float(req.v_inf_max)
    n_contours = int(req.n_contours)
    n_points = int(req.n_points)

    if v_inf_min >= v_inf_max or v_inf_min < 0:
        raise ValueError("v_inf_min must be non-negative and less than v_inf_max")
    if n_contours < 1 or n_contours > 50:
        raise ValueError("n_contours must be between 1 and 50")

    bodies = []
    for body_id in body_ids:
        key = body_id.strip().lower()
        if key not in BODY_CATALOG:
            raise ValueError(f"Unknown body: {body_id}")
        body = BODY_CATALOG[key]
        if body.semi_major_axis_km <= 0:
            continue
        bodies.append({
            "body_id": key,
            "semi_major_axis_km": body.semi_major_axis_km,
            "mu_body": body.mu,
            "radius_km": body.radius_km,
            "color": body.color,
        })

    grids = NativeBackend.get().compute_tisserand_grids(
        bodies,
        [v_inf_min, v_inf_max],
        n_contours,
        n_points,
    )
    return {"grids": grids}
