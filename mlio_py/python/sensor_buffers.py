"""
sensor_buffers.py
-----------------
Lightweight timestamped ring buffers for sensor streams.

Each buffer holds (timestamp, data) pairs in ascending timestamp order.
The capacity is a soft cap: the buffer drops the oldest entry when it
is exceeded, keeping memory bounded.
"""

from __future__ import annotations

from collections import deque
from typing import Any, Deque, Generic, Iterator, Optional, Tuple, TypeVar

T = TypeVar("T")

# (timestamp_seconds, data)
_Entry = Tuple[float, Any]


class TimestampedBuffer(Generic[T]):
    """
    A deque-backed ring buffer keyed by float timestamp.

    Parameters
    ----------
    maxlen : int
        Maximum number of entries retained (oldest are dropped).
        Pass 0 for unlimited.
    """

    def __init__(self, maxlen: int = 200) -> None:
        self._maxlen: int = maxlen
        self._buf: Deque[Tuple[float, T]] = deque()

    # ------------------------------------------------------------------
    # Mutating methods
    # ------------------------------------------------------------------

    def push(self, timestamp: float, data: T) -> None:
        """Append a new entry.  Drops oldest if over capacity."""
        self._buf.append((timestamp, data))
        if self._maxlen > 0 and len(self._buf) > self._maxlen:
            self._buf.popleft()

    def pop_oldest(self) -> Optional[Tuple[float, T]]:
        """Remove and return the oldest (smallest timestamp) entry, or None."""
        if self._buf:
            return self._buf.popleft()
        return None

    def clear(self) -> None:
        """Remove all entries."""
        self._buf.clear()

    # ------------------------------------------------------------------
    # Query methods
    # ------------------------------------------------------------------

    def __len__(self) -> int:
        return len(self._buf)

    def __bool__(self) -> bool:
        return bool(self._buf)

    def peek_oldest(self) -> Optional[Tuple[float, T]]:
        """Return the oldest entry without removing it."""
        return self._buf[0] if self._buf else None

    def peek_newest(self) -> Optional[Tuple[float, T]]:
        """Return the newest entry without removing it."""
        return self._buf[-1] if self._buf else None

    def pop_before(self, cutoff: float) -> list[Tuple[float, T]]:
        """
        Remove and return all entries with timestamp < cutoff, in order.
        """
        out: list[Tuple[float, T]] = []
        while self._buf and self._buf[0][0] < cutoff:
            out.append(self._buf.popleft())
        return out

    def drain_all(self) -> list[Tuple[float, T]]:
        """Remove and return all entries in ascending timestamp order."""
        out = list(self._buf)
        self._buf.clear()
        return out

    def get_before(self, cutoff: float) -> list[Tuple[float, T]]:
        """Return (without removing) all entries with timestamp <= cutoff."""
        return [(t, d) for t, d in self._buf if t <= cutoff]

    def __iter__(self) -> Iterator[Tuple[float, T]]:
        return iter(self._buf)

    def __repr__(self) -> str:
        return (f"TimestampedBuffer(len={len(self._buf)}, "
                f"maxlen={self._maxlen}, "
                f"t=[{self._buf[0][0]:.3f}..{self._buf[-1][0]:.3f}])"
                if self._buf else f"TimestampedBuffer(empty, maxlen={self._maxlen})")
