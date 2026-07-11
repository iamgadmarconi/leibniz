from __future__ import annotations

from typing import Literal, Mapping, Optional

import leibniz._native as _native


class Context:
    """Public runtime context wrapper."""

    def __init__(self, native_context=None) -> None:
        self._native = _native.Context() if native_context is None else native_context

    @classmethod
    def analytic(cls) -> "Context":
        """Build a SPICE-free context for analytic two-body simulations."""
        return cls(_native.Context.analytic())

    @classmethod
    def spice(cls, dll_path: Optional[str] = None) -> "Context":
        """Build an explicit native-SPICE context.

        Pass ``dll_path`` to initialize the native backend. When omitted, a
        backend previously initialized by the host environment is required.
        """
        return cls(_native.Context.spice(dll_path))

    @classmethod
    def from_environment(cls) -> "Context":
        """Use the native-SPICE backend initialized by the host environment."""
        return cls.spice()

    @property
    def native(self) -> _native.Context:
        return self._native

    @property
    def capabilities(self) -> frozenset[str]:
        """Runtime operations genuinely provided by this context."""
        return frozenset(self._native.capabilities())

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
        registration_policy: Literal[
            "reject_existing", "replace_explicit"
        ] = "reject_existing",
    ) -> str:
        """Register a SPICE-backed custom body not present in the catalog.

        When ``kernel`` is given, the BSP is loaded and validated to cover
        ``naif_id`` before the body is registered. Existing keys are rejected
        unless ``registration_policy="replace_explicit"`` is supplied. Returns
        the registry key.
        """
        return self._native.add_body(
            name,
            naif_id=naif_id,
            mu_km3_s2=mu_km3_s2,
            radius_km=radius_km,
            kernel=kernel,
            registration_policy=registration_policy,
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
        registration_policy: Literal[
            "reject_existing", "replace_explicit"
        ] = "reject_existing",
    ) -> str:
        """Register a custom body from mean Keplerian elements.

        ``elements`` uses the SBDB/MPC small-body convention (ecliptic J2000
        about ``center``): ``sma_km`` or ``sma_au``, plus ``ecc``,
        ``inc_deg``, ``raan_deg``, ``aop_deg``, ``mean_anomaly_deg``.
        No SPICE kernel is required. Existing keys are rejected unless
        ``registration_policy="replace_explicit"`` is supplied. Returns the
        registry key.
        """
        return self._native.add_body_from_elements(
            name,
            elements=dict(elements),
            epoch_et=epoch_et,
            center=center,
            mu_km3_s2=mu_km3_s2,
            radius_km=radius_km,
            naif_id=naif_id,
            registration_policy=registration_policy,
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
        registration_policy: Literal[
            "reject_existing", "replace_explicit"
        ] = "reject_existing",
    ) -> str:
        """Register a custom Earth-orbiting body from a TLE (SGP4).

        Existing keys are rejected unless
        ``registration_policy="replace_explicit"`` is supplied. Returns the
        registry key.
        """
        return self._native.add_body_from_tle(
            name,
            line1,
            line2,
            mu_km3_s2=mu_km3_s2,
            radius_km=radius_km,
            naif_id=naif_id,
            registration_policy=registration_policy,
        )

    def __repr__(self) -> str:
        return "Context()"
