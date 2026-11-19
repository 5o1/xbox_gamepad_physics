"""Wall-clock report output with bounded, edge-preserving coalescing.

The scheduler has no clock, threads, or sleeping. Callers of the composed
output must submit or pump it; there is no background sender. Sink failures
propagate to the caller rather than being retried implicitly.
"""

from __future__ import annotations

from collections import deque
import math
import time
from types import MappingProxyType
from typing import Callable, Mapping, Protocol

from ..state import GamepadState
from .report import NEUTRAL_REPORT, Xbox360Report, pack_state, same_output


class ReportSink(Protocol):
    def emit(self, report: Xbox360Report) -> None: ...
    def close(self) -> None: ...


class EdgeQueueOverflow(RuntimeError):
    """The pending queue cannot accept another required digital edge."""


class ReportScheduler:
    """Coalesce the pending tail unless doing so would erase an edge."""

    def __init__(self, *, min_interval_ns: int = 4_000_000, max_pending: int = 64) -> None:
        for name, value in (("min_interval_ns", min_interval_ns), ("max_pending", max_pending)):
            if type(value) is not int or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        self._min_interval_ns = min_interval_ns
        self._max_pending = max_pending
        self._queue: deque[Xbox360Report] = deque()
        self._last_emitted = NEUTRAL_REPORT
        self._last_emit_ns: int | None = None
        self._coalesced = 0

    def push(self, report: Xbox360Report) -> None:
        if not self._queue:
            if not same_output(report, self._last_emitted):
                self._queue.append(report)
            return

        baseline = self._queue[-2] if len(self._queue) >= 2 else self._last_emitted
        previous = self._queue[-1]
        preserves_edge = any(
            b != p and p != n
            for b, p, n in zip(baseline.digital(), previous.digital(), report.digital(), strict=True)
        )
        if preserves_edge:
            if len(self._queue) >= self._max_pending:
                raise EdgeQueueOverflow(
                    f"pending digital edges exceed max_pending={self._max_pending}"
                )
            self._queue.append(report)
        else:
            self._queue[-1] = report
            self._coalesced += 1
            if same_output(report, baseline):
                self._queue.pop()

    def pop_due(self, now_ns: int) -> Xbox360Report | None:
        if not self._queue:
            return None
        if self._last_emit_ns is not None and now_ns - self._last_emit_ns < self._min_interval_ns:
            return None
        report = self._queue.popleft()
        self._last_emitted = report
        self._last_emit_ns = now_ns
        return report

    def next_due_ns(self) -> int | None:
        """Return 0 for the first immediately due frame, or its deadline."""
        if not self._queue:
            return None
        if self._last_emit_ns is None:
            return 0
        return self._last_emit_ns + self._min_interval_ns

    @property
    def pending(self) -> int:
        return len(self._queue)

    @property
    def coalesced(self) -> int:
        """Number of tail replacements, including replacements removed as neutral."""
        return self._coalesced


class VirtualGamepadOutput:
    """Pack and schedule states on a monotonic wall clock, capped at 250 Hz."""

    def __init__(
        self,
        sink: ReportSink,
        *,
        max_rate_hz: float = 250.0,
        max_pending: int = 64,
        clock_ns: Callable[[], int] = time.monotonic_ns,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        if not math.isfinite(max_rate_hz) or max_rate_hz <= 0 or max_rate_hz > 250:
            raise ValueError("max_rate_hz must be finite, positive, and at most 250 Hz")
        self._min_interval_ns = round(1e9 / max_rate_hz)
        self._scheduler = ReportScheduler(
            min_interval_ns=self._min_interval_ns, max_pending=max_pending,
        )
        self._sink = sink
        self._clock_ns = clock_ns
        self._sleep = sleep
        self._closed = False
        self._last_emit_ns: int | None = None
        self._submitted = 0
        self._emitted = 0
        self._dpad_conflicts = 0
        self._max_pending_seen = 0

    def _require_open(self) -> None:
        if self._closed:
            raise RuntimeError("virtual gamepad output is closed")

    def submit(self, state: GamepadState) -> None:
        self._require_open()
        report = pack_state(state)
        self._scheduler.push(report)
        self._submitted += 1
        self._dpad_conflicts += len(report.dpad_conflicts)
        self._max_pending_seen = max(self._max_pending_seen, self._scheduler.pending)
        self.pump()

    def pump(self) -> int:
        self._require_open()
        now_ns = self._clock_ns()
        report = self._scheduler.pop_due(now_ns)
        if report is None:
            return 0
        self._sink.emit(report)
        self._last_emit_ns = now_ns
        self._emitted += 1
        return 1

    def flush(self, timeout_s: float = 1.0) -> None:
        self._require_open()
        if not math.isfinite(timeout_s) or timeout_s < 0:
            raise ValueError("timeout_s must be finite and non-negative")
        deadline = self._clock_ns() + round(timeout_s * 1e9)
        while self._scheduler.pending:
            self.pump()
            due_ns = self._scheduler.next_due_ns()
            if due_ns is None:
                return
            now_ns = self._clock_ns()
            if now_ns >= deadline:
                raise TimeoutError("timed out draining virtual gamepad reports")
            self._sleep(max(0, min(due_ns, deadline) - now_ns) / 1e9)

    def close(self) -> None:
        if self._closed:
            return
        self.flush()
        # Always send a final neutral frame, even if coalescing would suppress it.
        if self._last_emit_ns is not None:
            due_ns = self._last_emit_ns + self._min_interval_ns
            while (remaining_ns := due_ns - self._clock_ns()) > 0:
                self._sleep(remaining_ns / 1e9)
        self._sink.emit(NEUTRAL_REPORT)
        self._last_emit_ns = self._clock_ns()
        self._emitted += 1
        self._sink.close()
        self._closed = True

    def __enter__(self) -> VirtualGamepadOutput:
        self._require_open()
        return self

    def __exit__(self, exc_type: object, exc_value: object, traceback: object) -> None:
        self.close()

    @property
    def stats(self) -> Mapping[str, int]:
        """Return a read-only snapshot; conflicts count axes, not frames.

        Submitted counts accepted states, emitted includes the final neutral,
        and coalesced counts replacements (not identical idle submissions).
        """
        return MappingProxyType({
            "submitted": self._submitted,
            "emitted": self._emitted,
            "coalesced": self._scheduler.coalesced,
            "dpad_conflicts": self._dpad_conflicts,
            "max_pending_seen": self._max_pending_seen,
        })


__all__ = ["ReportSink", "EdgeQueueOverflow", "ReportScheduler", "VirtualGamepadOutput"]
