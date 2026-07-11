"""Leibniz exception hierarchy."""

from __future__ import annotations


class LeibnizError(Exception):
    """Base exception for all Leibniz errors."""


class NativeError(LeibnizError):
    """Wraps errors from the native Rust extension (including PanicException)."""


class EphemerisError(LeibnizError):
    """Error loading or querying SPICE ephemeris data."""


class EphemerisUnavailableError(EphemerisError):
    """Raised when SPICE has no ephemeris data for a body at the requested time."""

    def __init__(self, body_name: str, detail: str) -> None:
        self.body_name = body_name
        self.detail = detail
        super().__init__(f"Ephemeris unavailable for {body_name}: {detail}")


class ValidationError(LeibnizError):
    """Invalid input parameters."""
