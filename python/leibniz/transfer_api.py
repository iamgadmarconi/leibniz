"""Transfer design sub-object for the Leibniz composable API.

Stateless — all dependencies come from singletons, so this can be used
at module level without a ``Leibniz`` instance::

    import leibniz
    result = leibniz.transfers.lambert("earth", "mars", "2026-01-01", "2026-09-01")
"""

from __future__ import annotations

from typing import Any, Sequence

from .results import (
    FlybyResult,
    LambertResult,
    PorkchopResult,
    TisserandResult,
)


class TransferAPI:
    """Lambert, flyby, Tisserand, and porkchop methods."""

    def lambert(
        self,
        departure_body: str,
        arrival_body: str,
        departure_epoch: str,
        arrival_epoch: str,
        *,
        central_body: str = "sun",
        prograde: bool = True,
        path: str = "short",
        branch: str = "right",
        revolutions: int = 0,
        n_samples: int = 400,
    ) -> LambertResult:
        """Solve the Lambert problem between two bodies."""
        from .transfers.service import solve_lambert_transfer
        from .types import LambertTransferRequest

        req = LambertTransferRequest(
            departure_body=departure_body,
            arrival_body=arrival_body,
            departure_epoch=departure_epoch,
            arrival_epoch=arrival_epoch,
            central_body=central_body,
            prograde=prograde,
            path=path,
            branch=branch,
            revolutions=revolutions,
            n_samples=n_samples,
        )
        raw = solve_lambert_transfer(req)
        return LambertResult._from_raw(raw)

    def porkchop(
        self,
        departure_body: str,
        arrival_body: str,
        departure_epoch: str,
        arrival_epoch: str,
        *,
        central_body: str = "sun",
        departure_window_days: float = 120.0,
        arrival_window_days: float = 120.0,
        grid_size: int = 31,
        prograde: bool = True,
        path: str = "short",
        branch: str = "right",
        revolutions: int = 0,
    ) -> PorkchopResult:
        """Compute a Lambert porkchop scan over departure/arrival windows."""
        from .transfers.service import solve_lambert_porkchop
        from .types import LambertPorkchopRequest

        req = LambertPorkchopRequest(
            departure_body=departure_body,
            arrival_body=arrival_body,
            departure_epoch=departure_epoch,
            arrival_epoch=arrival_epoch,
            central_body=central_body,
            departure_window_days=departure_window_days,
            arrival_window_days=arrival_window_days,
            grid_size=grid_size,
            prograde=prograde,
            path=path,
            branch=branch,
            revolutions=revolutions,
        )
        raw = solve_lambert_porkchop(req)
        return PorkchopResult._from_raw(raw)

    def flyby(
        self,
        body: str,
        v_inf_in: Sequence[float],
        *,
        periapsis_radius: float | None = None,
        beta: float = 0.0,
    ) -> FlybyResult:
        """Compute a single gravity-assist flyby."""
        from .transfers.flyby import compute_flyby
        from .types import FlybyRequest

        kwargs: dict[str, Any] = {
            "body": body,
            "v_inf_in": list(v_inf_in),
            "beta": beta,
        }
        if periapsis_radius is not None:
            kwargs["periapsis_radius"] = periapsis_radius
        req = FlybyRequest(**kwargs)
        raw = compute_flyby(req)
        return FlybyResult._from_raw(raw)

    def tisserand(
        self,
        bodies: list[str] | None = None,
        *,
        v_inf_range: tuple[float, float] = (1, 15),
        n_contours: int = 10,
        n_points: int = 100,
    ) -> TisserandResult:
        """Compute Tisserand contour data for one or more flyby bodies."""
        from .transfers.tisserand import compute_tisserand_graph
        from .types import TisserandRequest

        req = TisserandRequest(
            bodies=bodies or ["venus", "earth", "mars", "jupiter"],
            v_inf_min=v_inf_range[0],
            v_inf_max=v_inf_range[1],
            n_contours=n_contours,
            n_points=n_points,
        )
        raw = compute_tisserand_graph(req)
        return TisserandResult._from_raw(raw)
