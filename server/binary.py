"""Leibniz Binary Envelope (LBE) — automatic binary serialization.

Wire format::

    [4 bytes]  header_length (uint32, little-endian)
    [N bytes]  JSON header  (UTF-8, exactly header_length bytes)
    [rest]     packed float64 arrays, concatenated

The ``@binary_response`` decorator can be applied to any FastAPI route
handler that returns a dict.  When the client sends
``Accept: application/x-leibniz-binary``, numpy arrays in the response
are automatically extracted and packed as binary.  Otherwise the dict
is returned as-is for FastAPI's JSON encoder.

Usage::

    @router.post("/my-endpoint")
    @handle_error
    @binary_response
    def my_endpoint(req: MyRequest, request: Request):
        return {
            "positions": np.array(...),   # → packed as binary
            "metadata": "hello",          # → stays in JSON header
        }
"""

import json
import struct
from functools import wraps

import numpy as np
from fastapi import Request
from fastapi.responses import Response

LBE_CONTENT_TYPE = "application/x-leibniz-binary"

# Arrays smaller than this stay in the JSON header as lists.
_MIN_ARRAY_BYTES = 256


# ---------------------------------------------------------------------------
# Decorator
# ---------------------------------------------------------------------------

def binary_response(fn):
    """Decorator that auto-packs numpy arrays into LBE binary when the
    client sends ``Accept: application/x-leibniz-binary``.

    The decorated handler must accept a ``request: Request`` parameter
    (FastAPI injects it automatically).  The handler returns a plain dict;
    the decorator decides the wire format based on the Accept header.

    - Binary path: numpy float arrays are extracted and packed as binary.
      Everything else stays in the JSON header.
    - JSON path: numpy arrays are converted to nested Python lists so that
      FastAPI's default encoder can serialize them.

    Decorator order: ``@handle_error`` should wrap **outside** this decorator
    so that exceptions are caught before serialization.
    """
    @wraps(fn)
    def wrapper(*args, **kwargs):
        # Find the Request object from FastAPI's dependency injection.
        request = kwargs.get("request")
        if request is None:
            for arg in args:
                if isinstance(arg, Request):
                    request = arg
                    break

        result = fn(*args, **kwargs)

        # Pass through non-dict results (Response objects, etc.)
        if not isinstance(result, dict):
            return result

        if request and _wants_binary(request.headers.get("accept")):
            header, arrays = _split_arrays(result)
            if arrays:
                payload = pack_binary_envelope(header, arrays)
                return Response(content=payload, media_type=LBE_CONTENT_TYPE)

        # JSON fallback: ensure numpy values are JSON-serialisable.
        return _to_json_safe(result)

    return wrapper


# ---------------------------------------------------------------------------
# Array extraction
# ---------------------------------------------------------------------------

def _split_arrays(data: dict) -> tuple[dict, list[tuple[str, np.ndarray]]]:
    """Walk a response dict, extracting numpy arrays for binary packing.

    Handles these patterns recursively:
    - Top-level numpy array:  ``{"x": np.array(...)}``
    - List of numpy arrays:   ``{"xs": [np.array(...), np.array(...)]}``
    - Dict of numpy arrays:   ``{"bodies": {"sun": np.array(...), ...}}``
    - List of dicts with arrays: ``{"trajs": [{"states": np.array(...)}, ...]}``
    - Plain lists of numbers:  ``{"lat": [1.0, 2.0, ...]}``

    Returns ``(header, arrays)`` where ``header`` is a JSON-safe copy of
    ``data`` with extracted arrays replaced by ``None``, and ``arrays`` is
    a list of ``(name, ndarray)`` ready for ``pack_binary_envelope``.
    """
    header, arrays = _split_dict("", data)
    return header, arrays


def _split_dict(prefix: str, data: dict) -> tuple[dict, list[tuple[str, np.ndarray]]]:
    """Extract arrays from a dict, returning (json_header, arrays)."""
    header: dict = {}
    arrays: list[tuple[str, np.ndarray]] = []

    for key, value in data.items():
        path = f"{prefix}{key}"
        sub_h, sub_a = _split_value(path, value)
        if sub_a is not None:
            # Value was extracted as a single array.
            arrays.append(sub_a)
        elif isinstance(sub_h, _Extracted):
            # Value was recursively split — merge sub-arrays.
            header[key] = sub_h.header
            arrays.extend(sub_h.arrays)
        else:
            header[key] = sub_h

    return header, arrays


class _Extracted:
    """Marker for a recursively-split value that produced arrays."""
    __slots__ = ("header", "arrays")

    def __init__(self, header, arrays):
        self.header = header
        self.arrays = arrays


def _split_value(path: str, value):
    """Classify and split a single value.

    Returns one of:
    - (json_safe_value, None)     — keep in header as-is
    - (None, (path, ndarray))     — extracted as a single binary array
    - (_Extracted, None)          — recursively split, contains sub-arrays
    """
    # Numpy array — extract directly.
    if _is_packable(value):
        return None, (path, np.ascontiguousarray(value, dtype=np.float64))

    # Dict — recurse to find nested arrays.
    if isinstance(value, dict) and len(value) > 0:
        sub_h, sub_a = _split_dict(f"{path}.", value)
        if sub_a:
            return _Extracted(sub_h, sub_a), None
        return sub_h, None

    # List/tuple — several sub-patterns.
    if isinstance(value, (list, tuple)) and len(value) > 0:
        first = value[0]

        # List of numpy arrays (e.g. trajectory_states_list).
        if _is_packable(first):
            json_items = []
            sub_arrays = []
            for i, item in enumerate(value):
                if _is_packable(item):
                    sub_arrays.append(
                        (f"{path}.{i}", np.ascontiguousarray(item, dtype=np.float64))
                    )
                    json_items.append(None)
                else:
                    json_items.append(_to_json_safe(item))
            return _Extracted(json_items, sub_arrays), None

        # List of dicts (e.g. trajectories list with mixed types).
        if isinstance(first, dict):
            json_items = []
            sub_arrays = []
            for i, item in enumerate(value):
                if isinstance(item, dict):
                    sub_h, sub_a = _split_dict(f"{path}.{i}.", item)
                    json_items.append(sub_h)
                    sub_arrays.extend(sub_a)
                else:
                    json_items.append(_to_json_safe(item))
            if sub_arrays:
                return _Extracted(json_items, sub_arrays), None
            return json_items, None

        # Plain list of numbers — try converting to numpy.
        arr = _try_as_array(value)
        if arr is not None:
            return None, (path, arr)

    return _to_json_safe(value), None


def _is_packable(value) -> bool:
    """True if *value* is a numpy float array large enough to pack."""
    return (
        isinstance(value, np.ndarray)
        and value.dtype.kind == "f"
        and value.nbytes >= _MIN_ARRAY_BYTES
    )


def _try_as_array(value) -> np.ndarray | None:
    """Try to convert a Python list to a packable float64 array.

    Returns the array if the list is large enough and numerically
    homogeneous, otherwise None.
    """
    if not isinstance(value, list) or len(value) == 0:
        return None
    try:
        arr = np.asarray(value, dtype=np.float64)
    except (ValueError, TypeError):
        return None
    if arr.ndim == 0 or arr.nbytes < _MIN_ARRAY_BYTES:
        return None
    return np.ascontiguousarray(arr)


# ---------------------------------------------------------------------------
# JSON-safe conversion
# ---------------------------------------------------------------------------

def _to_json_safe(obj):
    """Recursively convert numpy types to JSON-serialisable Python types."""
    if obj is None or isinstance(obj, (str, int, float, bool)):
        return obj
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, (np.floating,)):
        return float(obj)
    if isinstance(obj, (np.bool_,)):
        return bool(obj)
    if isinstance(obj, dict):
        return {k: _to_json_safe(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_to_json_safe(v) for v in obj]
    return obj


# ---------------------------------------------------------------------------
# Low-level packing (still usable directly if needed)
# ---------------------------------------------------------------------------

def pack_binary_envelope(
    header: dict,
    arrays: list[tuple[str, np.ndarray]],
) -> bytes:
    """Pack a JSON header + contiguous float64 arrays into an LBE envelope."""
    descriptors: dict[str, dict] = {}
    chunks: list[bytes] = []
    offset = 0

    for name, arr in arrays:
        arr = np.ascontiguousarray(arr, dtype=np.float64)
        raw = arr.tobytes()
        descriptors[name] = {
            "offset": offset,
            "shape": list(arr.shape),
        }
        chunks.append(raw)
        offset += len(raw)

    header["arrays"] = descriptors
    header_json = json.dumps(header, separators=(",", ":")).encode("utf-8")

    # Pad header so the binary section starts at an 8-byte aligned offset.
    # Total prefix is 4 (length field) + len(header_json) + padding.
    pad_needed = (8 - (4 + len(header_json)) % 8) % 8
    header_json += b" " * pad_needed

    header_len = struct.pack("<I", len(header_json))

    return b"".join([header_len, header_json, *chunks])


def wants_binary(accept_header: str | None) -> bool:
    """Check whether the client prefers the binary envelope format."""
    if not accept_header:
        return False
    return LBE_CONTENT_TYPE in accept_header


# Keep private alias used internally by the decorator.
_wants_binary = wants_binary
