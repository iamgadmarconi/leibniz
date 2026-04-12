from __future__ import annotations

from functools import lru_cache

import leibniz._native as _native


class Context:
    """Public runtime context wrapper."""

    def __init__(self) -> None:
        self._native = _native.Context()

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
