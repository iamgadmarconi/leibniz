"""Thread-safe LRU cache with TTL for Leibniz internal use."""

from __future__ import annotations

import time
from collections import OrderedDict
from copy import deepcopy
from threading import Lock
from typing import Generic, TypeVar

K = TypeVar("K")
V = TypeVar("V")


class ThreadSafeCache(Generic[K, V]):
    """Bounded LRU cache with optional TTL, thread-safe via a Lock.

    Parameters
    ----------
    max_items : int
        Maximum entries before eviction (LRU).
    ttl_seconds : float
        Entries older than this are treated as expired.
        Use 0 to disable TTL expiration (permanent until evicted).
    copy_on_read : bool
        ``deepcopy`` values on read to prevent mutation.
    copy_on_write : bool
        ``deepcopy`` values on write to prevent mutation.
    """

    def __init__(
        self,
        max_items: int = 256,
        ttl_seconds: float = 3600.0,
        copy_on_read: bool = True,
        copy_on_write: bool = True,
    ) -> None:
        self._lock = Lock()
        self._store: OrderedDict[K, tuple[float, V]] = OrderedDict()
        self._max_items = max_items
        self._ttl = ttl_seconds
        self._copy_on_read = copy_on_read
        self._copy_on_write = copy_on_write

    def get(self, key: K) -> V | None:
        with self._lock:
            entry = self._store.get(key)
            if entry is None:
                return None
            ts, value = entry
            if self._ttl > 0 and (time.time() - ts) > self._ttl:
                self._store.pop(key, None)
                return None
            self._store.move_to_end(key)
            return deepcopy(value) if self._copy_on_read else value

    def set(self, key: K, value: V) -> None:
        with self._lock:
            stored = deepcopy(value) if self._copy_on_write else value
            self._store[key] = (time.time(), stored)
            self._store.move_to_end(key)
            while len(self._store) > self._max_items:
                self._store.popitem(last=False)

    def clear(self) -> None:
        with self._lock:
            self._store.clear()

    def __len__(self) -> int:
        with self._lock:
            return len(self._store)

    def evict_expired(self) -> int:
        """Remove all expired entries. Returns the count removed."""
        if self._ttl <= 0:
            return 0
        now = time.time()
        with self._lock:
            expired = [k for k, (ts, _) in self._store.items() if (now - ts) > self._ttl]
            for k in expired:
                self._store.pop(k, None)
            return len(expired)
