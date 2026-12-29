"""Simulation-rate guard and GC pause diagnostics extracted from FlightSession."""

from __future__ import annotations

import gc
import time
from collections import deque

from .models import Telemetry

SIMULATION_RATE_MIN = 0.75
SIMULATION_RATE_MAX = 1.25
SIMULATION_RATE_WINDOW_S = 0.75
SIMULATION_RATE_MAX_AGE_S = 2.0
# Every profile evaluates the rate over a longer window once available: a
# 0.3 s stall reads 0.57x over 0.75 s but ~0.9x over 3 s, while sustained
# acceleration or pause still fails.
REFUELING_RATE_WINDOW_S = 3.0


class GarbageCollectionTimer:
    """Longest Python garbage-collection pause, which stops every thread."""

    def __init__(self) -> None:
        self.started_at: float | None = None
        self.longest_s = 0.0

    def __call__(self, phase: str, _info: dict) -> None:
        if phase == "start":
            self.started_at = time.perf_counter()
        elif self.started_at is not None:
            self.longest_s = max(self.longest_s, time.perf_counter() - self.started_at)
            self.started_at = None


GC_TIMER = GarbageCollectionTimer()
gc.callbacks.append(GC_TIMER)


class SimulationRateMonitor:
    """Measure DCS model-time rate against wall time to reject non-1x execution."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.anchor_model_time: float | None = None
        self.anchor_received_at: float | None = None
        self.rate: float | None = None
        self.measured_at: float | None = None
        self.window_s: float | None = None
        self.history: deque[tuple[float, float]] = deque()

    def observe(self, telemetry: Telemetry, received_at: float) -> None:
        """Estimate DCS model-time rate over a window long enough to reject jitter."""
        if self.history and telemetry.model_time < self.history[-1][1]:
            self.history.clear()
        self.history.append((received_at, telemetry.model_time))
        while len(self.history) > 2 and self.history[1][0] <= received_at - REFUELING_RATE_WINDOW_S:
            self.history.popleft()
        if self.anchor_model_time is None or self.anchor_received_at is None:
            self.anchor_model_time = telemetry.model_time
            self.anchor_received_at = received_at
            return
        real_elapsed = received_at - self.anchor_received_at
        if real_elapsed < SIMULATION_RATE_WINDOW_S:
            return
        model_elapsed = telemetry.model_time - self.anchor_model_time
        if model_elapsed < 0.0:
            self.reset()
            self.anchor_model_time = telemetry.model_time
            self.anchor_received_at = received_at
            return
        self.rate = model_elapsed / max(real_elapsed, 1e-6)
        self.measured_at = received_at
        self.window_s = real_elapsed
        self.anchor_model_time = telemetry.model_time
        self.anchor_received_at = received_at

    def failure_reason(self, now: float, *, enabled: bool = True) -> str | None:
        if not enabled:
            return None
        if self.rate is None or self.measured_at is None:
            return "DCS simulation rate is not established; hold 1x until measured"
        measurement_age = max(0.0, now - self.measured_at)
        if measurement_age > SIMULATION_RATE_MAX_AGE_S:
            return "DCS simulation-rate measurement became stale; re-arm at 1x"
        rate = self.rate
        if (
            len(self.history) > 1
            and self.history[-1][0] - self.history[0][0] >= REFUELING_RATE_WINDOW_S * 0.9
        ):
            rate = (self.history[-1][1] - self.history[0][1]) / (
                self.history[-1][0] - self.history[0][0]
            )
        if not SIMULATION_RATE_MIN <= rate <= SIMULATION_RATE_MAX:
            return (
                "DCS simulation rate left the guarded 1x range "
                f"({rate:.2f}x measured; "
                f"required {SIMULATION_RATE_MIN:.2f}-{SIMULATION_RATE_MAX:.2f}x)"
            )
        return None

    def summary(self, now: float, *, enabled: bool = True) -> dict[str, object]:
        return {
            "guard_enabled": enabled,
            "estimated_rate_x": None if self.rate is None else round(self.rate, 3),
            "compatible_with_control": self.failure_reason(now, enabled=enabled) is None,
            "required_rate_x": [SIMULATION_RATE_MIN, SIMULATION_RATE_MAX],
            "measurement_age_s": (
                None
                if self.measured_at is None
                else round(max(0.0, now - self.measured_at), 3)
            ),
            "measurement_window_s": None if self.window_s is None else round(self.window_s, 3),
        }
