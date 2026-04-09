from __future__ import annotations

import leibniz._native as _native


class Context:
    """Public runtime context wrapper."""

    def __init__(self) -> None:
        self._native = _native.Context()

    @property
    def native(self) -> _native.Context:
        return self._native

    def __repr__(self) -> str:
        return "Context()"
