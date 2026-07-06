from __future__ import annotations

from functools import lru_cache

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

    def __repr__(self) -> str:
        return "Context()"


@lru_cache(maxsize=1)
def _catalog_context() -> Context:
    return Context()
