"""Reusable PID primitive for the deterministic axis loops.

The derivative acts on the measurement (or a measured rate such as roll rate),
so a new directive does not kick the stick. The integral stores its output
contribution, so gain changes are bumpless, and it is frozen while the output
is saturated in the error's direction: the conditional integration that
refueling_control already applies by hand to its throttle and pitch loops.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .models import clamp


@dataclass(frozen=True, slots=True)
class PIDGains:
    kp: float
    ki: float = 0.0
    kd: float = 0.0
    output_min: float = -1.0
    output_max: float = 1.0
    # Bounds on the integral's output contribution, not on the raw error sum.
    integral_min: float = -1.0
    integral_max: float = 1.0
    # First-order filter on a differentiated measurement; 0 disables it.
    derivative_filter_s: float = 0.25

    def __post_init__(self) -> None:
        values = (
            self.kp, self.ki, self.kd, self.output_min, self.output_max,
            self.integral_min, self.integral_max, self.derivative_filter_s,
        )
        if any(isinstance(v, bool) or not math.isfinite(v) for v in values):
            raise ValueError("PID gains must be finite")
        if min(self.kp, self.ki, self.kd, self.derivative_filter_s) < 0:
            raise ValueError("PID gains and filter time must be non-negative")
        if self.output_min >= self.output_max or self.integral_min > self.integral_max:
            raise ValueError("PID limits must be ordered")


class PID:
    def __init__(self, gains: PIDGains, *, integral: float = 0.0) -> None:
        self.gains = gains
        self.integral = 0.0
        self.output = 0.0
        self.reset(integral)

    def reset(self, integral: float = 0.0) -> None:
        self.integral = clamp(integral, self.gains.integral_min, self.gains.integral_max)
        self.output = 0.0
        self._previous_measurement: float | None = None
        self._rate = 0.0

    def update(
        self,
        error: float,
        *,
        dt: float,
        measurement: float | None = None,
        rate: float | None = None,
        feedforward: float = 0.0,
        integrate: bool = True,
    ) -> float:
        """Return the bounded command for one step.

        ``rate`` is the measured rate of the controlled variable. Without it,
        ``measurement`` is differentiated and filtered. With neither, the
        derivative term is zero.
        """

        g = self.gains
        if not dt > 0 or not math.isfinite(dt):
            raise ValueError("dt must be positive")
        if rate is None and measurement is not None:
            if self._previous_measurement is not None:
                raw = (measurement - self._previous_measurement) / dt
                alpha = 1.0 if g.derivative_filter_s == 0 else (
                    1.0 - math.exp(-dt / g.derivative_filter_s))
                self._rate += alpha * (raw - self._rate)
            self._previous_measurement = measurement
            rate = self._rate
        base = feedforward + g.kp * error - (0.0 if rate is None else g.kd * rate)
        candidate = clamp(self.integral + g.ki * error * dt, g.integral_min, g.integral_max)
        requested = base + candidate
        winding_up = ((requested > g.output_max and error > 0)
                      or (requested < g.output_min and error < 0))
        if integrate and not winding_up:
            self.integral = candidate
        self.output = clamp(base + self.integral, g.output_min, g.output_max)
        return self.output
