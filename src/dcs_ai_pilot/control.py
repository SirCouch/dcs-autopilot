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
from .pid import PID, PIDGains
from .safety import SafetyGate


@dataclass(frozen=True, slots=True)
class ControllerConfig:
    max_bank_deg: float = 15.0
    max_roll_command: float = 0.18
    max_climb_mps: float = 10.0
    max_descent_mps: float = 7.0
    heading_bank_gain: float = 0.8
    roll_gain: float = 0.75
    roll_rate_damping: float = 0.35
    vertical_speed_gain: float = 0.055
    pitch_gain: float = 1.2
    # Without damping the vertical loop has about zero phase margin on the
    # live-identified jets: heavy-jet climbs overshoot and porpoise once command
    # latency is present. 3.0 is the value recovery already flies live after
    # its startup pitch oscillation.
    pitch_rate_damping: float = 3.0
    # Learns the pitch trim a turn, weight or loadout needs. It integrates only
    # within 10 m of the target altitude: a wider zone winds against the
    # level-off and slows capture. 0.005 is a quarter of the gain that
    # limit-cycled the heavy jet. Without damping, any gain hunts across the
    # stick dead zone. Values are from .lab/pid/zone_check.py.
    vertical_speed_integral_gain: float = 0.005
    vertical_speed_integral_limit: float = 0.15
    vertical_integral_zone_m: float = 10.0
    # The trim is only the speed integrator's starting point. The integral
    # learns the throttle this jet needs today (weight, loadout, density
    # altitude). With proportional-only control, the identified V6/V11 jets
    # need 0.32/0.48 at 270 KIAS and settled 37/17 kt fast. The 0.03/0.002
    # pair comes from the offline sweep in .lab/pid.
    throttle_trim: float = 0.62
    throttle_speed_gain: float = 0.03
    throttle_speed_integral_gain: float = 0.002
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
        self._previous_pitch_rad: float | None = None
        self._pitch_rate_rps = 0.0
        trim = self.config.throttle_trim
        self._speed_pid = PID(PIDGains(
            kp=self.config.throttle_speed_gain,
            ki=self.config.throttle_speed_integral_gain,
            output_min=0.0,
            output_max=1.0,
            integral_min=-trim,
            integral_max=1.0 - trim,
        ))
        # Integral term only: the proportional, path and damping terms enter
        # as feedforward, so a zero integral gain reproduces the plain law.
        limit = self.config.vertical_speed_integral_limit
        self._vertical_pid = PID(PIDGains(
            kp=0.0,
            ki=self.config.vertical_speed_integral_gain,
            integral_min=-limit,
            integral_max=limit,
        ))

    def reset(self) -> None:
        self._previous = AxisCommand(throttle=self.config.throttle_trim)
        self._previous_pitch_rad = None
        self._pitch_rate_rps = 0.0
        self._speed_pid.reset()
        self._vertical_pid.reset()

    @property
    def pitch_rate_rps(self) -> float:
        """Filtered pitch-attitude rate from the last update, damped or not."""
        return self._pitch_rate_rps

    def update(
        self,
        telemetry: Telemetry,
        directive: FlightDirective,
        *,
        dt: float,
        max_bank_deg: float | None = None,
        heading_bank_gain: float | None = None,
    ) -> AxisCommand:
        if not telemetry.controllable:
            raise ValueError("complete occupied-aircraft telemetry is required")
        directive = self.safety.validate_directive(directive)
        dt = clamp(dt, 0.01, 0.25)

        if (
            telemetry.heading_rad is None
            or telemetry.bank_rad is None
            or telemetry.pitch_rad is None
            or telemetry.position_m is None
            or telemetry.ias_mps is None
            or telemetry.vertical_speed_mps is None
        ):
            raise ValueError("complete occupied-aircraft telemetry is required")

        if self._previous_pitch_rad is not None:
            pitch_rate = wrap_radians(telemetry.pitch_rad - self._previous_pitch_rad) / dt
            self._pitch_rate_rps += dt / (0.25 + dt) * (pitch_rate - self._pitch_rate_rps)
        self._previous_pitch_rad = telemetry.pitch_rad

        heading_error = wrap_radians(math.radians(directive.heading_deg) - telemetry.heading_rad)
        bank_limit = self.config.max_bank_deg if max_bank_deg is None else max_bank_deg
        bank_gain = self.config.heading_bank_gain
        if heading_bank_gain is not None:
            bank_gain = heading_bank_gain
        desired_bank = clamp(
            heading_error * bank_gain,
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
        if telemetry.velocity_mps is not None:
            horizontal_speed = math.hypot(
                telemetry.velocity_mps.x,
                telemetry.velocity_mps.z,
            )
        else:
            horizontal_speed = math.sqrt(
                max(speed_for_path * speed_for_path - telemetry.vertical_speed_mps**2, 1.0)
            )
        actual_path_angle = math.atan2(
            telemetry.vertical_speed_mps,
            max(horizontal_speed, 1.0),
        )
        bank_feedforward = self.config.bank_pitch_feedforward * (
            1.0 / max(math.cos(abs(telemetry.bank_rad)), 0.35) - 1.0
        )
        pitch = self._vertical_pid.update(
            vertical_speed_error,
            dt=dt,
            feedforward=vertical_speed_error * self.config.vertical_speed_gain
            # Pitch attitude is not flight-path angle.  On the gear-down F-16
            # the live pass held roughly 6.4 degrees nose-up at only +42 fpm;
            # treating that attitude as a climb cancelled the correction for
            # a 300-ft altitude deficit.  Close the altitude loop around the
            # inertial flight path and leave AoA/attitude to the aircraft FLCS.
            + (desired_path_angle - actual_path_angle) * self.config.pitch_gain
            - self._pitch_rate_rps * self.config.pitch_rate_damping
            + bank_feedforward,
            integrate=abs(altitude_error_m) < self.config.vertical_integral_zone_m,
        )

        target_speed_mps = directive.airspeed_kts / MPS_TO_KNOTS
        throttle = self._speed_pid.update(
            target_speed_mps - telemetry.ias_mps,
            dt=dt,
            feedforward=self.config.throttle_trim,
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
