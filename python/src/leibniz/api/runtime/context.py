from __future__ import annotations

from functools import lru_cache
from typing import Mapping, Optional

import leibniz._native as _native


class Context:
    """Public runtime context wrapper."""

    def __init__(self, native_context=None) -> None:
        self._native = _native.Context() if native_context is None else native_context

    @classmethod
    def analytic(cls) -> "Context":
        """Build a SPICE-free context for analytic two-body simulations."""
        return cls(_native.Context.analytic())

    @property
    def native(self) -> _native.Context:
        return self._native

    def bodies(self):
        return self._native.bodies()

    # -- kernels & custom bodies ------------------------------------------

    def load_kernel(self, path: str) -> None:
        """Load a single SPICE kernel file (e.g. a small-body BSP)."""
        self._native.load_kernel(path)

    def add_body(
        self,
        name: str,
        *,
        naif_id: int,
        mu_km3_s2: float = 0.0,
        radius_km: float = 0.0,
        kernel: Optional[str] = None,
    ) -> str:
        """Register a SPICE-backed custom body not present in the catalog.

        When ``kernel`` is given, the BSP is loaded and validated to cover
        ``naif_id`` before the body is registered. Returns the registry key.
        """
        return self._native.add_body(
            name,
            naif_id=naif_id,
            mu_km3_s2=mu_km3_s2,
            radius_km=radius_km,
            kernel=kernel,
        )

    def add_body_from_elements(
        self,
        name: str,
        *,
        elements: Mapping[str, float],
        epoch_et: float,
        center: str = "sun",
        mu_km3_s2: float = 0.0,
        radius_km: float = 0.0,
        naif_id: Optional[int] = None,
    ) -> str:
        """Register a custom body from mean Keplerian elements.

        ``elements`` uses the SBDB/MPC small-body convention (ecliptic J2000
        about ``center``): ``sma_km`` or ``sma_au``, plus ``ecc``,
        ``inc_deg``, ``raan_deg``, ``aop_deg``, ``mean_anomaly_deg``.
        No SPICE kernel is required. Returns the registry key.
        """
        return self._native.add_body_from_elements(
            name,
            elements=dict(elements),
            epoch_et=epoch_et,
            center=center,
            mu_km3_s2=mu_km3_s2,
            radius_km=radius_km,
            naif_id=naif_id,
        )

    def add_body_from_tle(
        self,
        name: str,
        line1: str,
        line2: str,
        *,
        mu_km3_s2: float = 0.0,
        radius_km: float = 0.0,
        naif_id: Optional[int] = None,
    ) -> str:
        """Register a custom Earth-orbiting body from a TLE (SGP4).

        Returns the registry key.
        """
        return self._native.add_body_from_tle(
            name,
            line1,
            line2,
            mu_km3_s2=mu_km3_s2,
            radius_km=radius_km,
            naif_id=naif_id,
        )

    def __repr__(self) -> str:
        return "Context()"


@lru_cache(maxsize=1)
def _catalog_context() -> Context:
    return Context()
