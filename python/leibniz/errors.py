"""Leibniz exception hierarchy."""

from __future__ import annotations


class LeibnizError(Exception):
    """Base exception for all Leibniz errors."""


class NativeError(LeibnizError):
    """Wraps errors from the native Rust extension (including PanicException)."""


class EphemerisError(LeibnizError):
    """Error loading or querying SPICE ephemeris data."""


class ValidationError(LeibnizError):
    """Invalid input parameters."""
