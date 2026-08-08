"""Deterministic inner-loop flight controller.

The model chooses bounded flight targets. This controller alone produces the
20 Hz axis commands, so API latency never enters the fast control loop.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .models import (
    METERS_TO_FEET,
    MPS_TO_KNOTS,
    AxisCommand,
    FlightDirective,
    Telemetry,
    clamp,
    wrap_radians,
)
from .safety import SafetyGate


@dataclass(frozen=True, slots=True)
class ControllerConfig:
    max_bank_deg: float = 15.0
    max_roll_command: float = 0.18
    max_climb_mps: float = 10.0
    max_descent_mps: float = 7.0
    roll_gain: float = 0.75
    roll_rate_damping: float = 0.35
    vertical_speed_gain: float = 0.055
    pitch_gain: float = 1.2
    throttle_trim: float = 0.62
    throttle_speed_gain: float = 0.012
    pitch_slew_per_s: float = 0.9
    roll_slew_per_s: float = 0.45
    throttle_slew_per_s: float = 0.35
    bank_pitch_feedforward: float = 0.0


class FlightController:
    def __init__(
        self,
        config: ControllerConfig | None = None,
        safety: SafetyGate | None = None,
    ) -> None:
        self.config = config or ControllerConfig()
        self.safety = safety or SafetyGate()
        self._previous = AxisCommand(throttle=self.config.throttle_trim)

    def reset(self) -> None:
        self._previous = AxisCommand(throttle=self.config.throttle_trim)

    def update(
        self,
        telemetry: Telemetry,
        directive: FlightDirective,
        *,
        dt: float,
        max_bank_deg: float | None = None,
    ) -> AxisCommand:
        if not telemetry.controllable:
            raise ValueError("complete occupied-aircraft telemetry is required")
        directive = self.safety.validate_directive(directive)
        dt = clamp(dt, 0.01, 0.25)

        assert telemetry.heading_rad is not None
        assert telemetry.bank_rad is not None
        assert telemetry.pitch_rad is not None
        assert telemetry.position_m is not None
        assert telemetry.ias_mps is not None
        assert telemetry.vertical_speed_mps is not None

        heading_error = wrap_radians(math.radians(directive.heading_deg) - telemetry.heading_rad)
        bank_limit = self.config.max_bank_deg if max_bank_deg is None else max_bank_deg
        desired_bank = clamp(
            heading_error * 0.8,
            -math.radians(bank_limit),
            math.radians(bank_limit),
        )
        roll_rate = (
            telemetry.angular_velocity_rps.x if telemetry.angular_velocity_rps is not None else 0.0
        )
        roll = clamp(
            (desired_bank - telemetry.bank_rad) * self.config.roll_gain
            - roll_rate * self.config.roll_rate_damping,
            -self.config.max_roll_command,
            self.config.max_roll_command,
        )

        altitude_error_m = directive.altitude_ft / METERS_TO_FEET - telemetry.position_m.y
        desired_vertical_speed = clamp(
            altitude_error_m * 0.025,
            -self.config.max_descent_mps,
            self.config.max_climb_mps,
        )
        speed_for_path = max(50.0, telemetry.tas_mps or telemetry.ias_mps)
        desired_path_angle = math.asin(clamp(desired_vertical_speed / speed_for_path, -0.25, 0.25))
        vertical_speed_error = desired_vertical_speed - telemetry.vertical_speed_mps
        bank_feedforward = self.config.bank_pitch_feedforward * (
            1.0 / max(math.cos(abs(telemetry.bank_rad)), 0.35) - 1.0
        )
        pitch = clamp(
            vertical_speed_error * self.config.vertical_speed_gain
            + (desired_path_angle - telemetry.pitch_rad) * self.config.pitch_gain
            + bank_feedforward,
            -1.0,
            1.0,
        )

        target_speed_mps = directive.airspeed_kts / MPS_TO_KNOTS
        throttle = clamp(
            self.config.throttle_trim
            + (target_speed_mps - telemetry.ias_mps) * self.config.throttle_speed_gain,
            0.0,
            1.0,
        )

        requested = AxisCommand(pitch=pitch, roll=roll, rudder=0.0, throttle=throttle)
        guarded = self.safety.guard_axes(telemetry, requested)
        result = AxisCommand(
            pitch=_slew(
                self._previous.pitch,
                guarded.pitch,
                self.config.pitch_slew_per_s * dt,
            ),
            roll=_slew(
                self._previous.roll,
                guarded.roll,
                self.config.roll_slew_per_s * dt,
            ),
            rudder=_slew(self._previous.rudder, guarded.rudder, 2.0 * dt),
            throttle=_slew(
                self._previous.throttle,
                guarded.throttle,
                self.config.throttle_slew_per_s * dt,
            ),
        ).bounded()
        self._previous = result
        return result


def _slew(previous: float, requested: float, maximum_delta: float) -> float:
    return previous + clamp(requested - previous, -maximum_delta, maximum_delta)
