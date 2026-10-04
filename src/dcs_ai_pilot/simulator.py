"""Small deterministic point-mass simulator for controller smoke tests."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .control import FlightController
from .models import AxisCommand, FlightDirective, Telemetry, Vec3, clamp, wrap_radians


@dataclass(slots=True)
class SimState:
    time_s: float = 0.0
    heading_rad: float = 0.0
    pitch_rad: float = 0.0
    bank_rad: float = 0.0
    altitude_m: float = 3_000.0
    speed_mps: float = 150.0
    vertical_speed_mps: float = 0.0
    roll_rate_rps: float = 0.0
    pitch_rate_rps: float = 0.0
    north_m: float = 0.0
    east_m: float = 0.0

    def telemetry(self, sequence: int) -> Telemetry:
        return Telemetry(
            sequence=sequence,
            model_time=self.time_s,
            aircraft="F-16C_50 (simulated)",
            # Match DCS exactly: world X is north and world Z is east.
            position_m=Vec3(self.north_m, self.altitude_m, self.east_m),
            velocity_mps=Vec3(
                self.speed_mps * math.cos(self.heading_rad),
                self.vertical_speed_mps,
                self.speed_mps * math.sin(self.heading_rad),
            ),
            angular_velocity_rps=Vec3(self.roll_rate_rps, 0.0, self.pitch_rate_rps),
            heading_rad=self.heading_rad,
            pitch_rad=self.pitch_rad,
            bank_rad=self.bank_rad,
            ias_mps=self.speed_mps,
            tas_mps=self.speed_mps,
            vertical_speed_mps=self.vertical_speed_mps,
            aoa_rad=math.radians(2.5),
            mach=self.speed_mps / 340.0,
            agl_m=self.altitude_m,
        )

    def step(self, command: AxisCommand, dt: float) -> None:
        self.roll_rate_rps = command.roll * math.radians(70.0) - self.bank_rad * 0.55
        self.pitch_rate_rps = command.pitch * math.radians(32.0) - self.pitch_rad * 0.45
        self.bank_rad = clamp(
            self.bank_rad + self.roll_rate_rps * dt,
            math.radians(-80.0),
            math.radians(80.0),
        )
        self.pitch_rad = clamp(
            self.pitch_rad + self.pitch_rate_rps * dt,
            math.radians(-35.0),
            math.radians(35.0),
        )

        acceleration = (
            18.0 * (command.throttle - 0.60)
            - 0.025 * (self.speed_mps - 150.0)
            - 2.0 * abs(math.sin(self.pitch_rad))
        )
        self.speed_mps = clamp(self.speed_mps + acceleration * dt, 45.0, 360.0)
        self.vertical_speed_mps = self.speed_mps * math.sin(self.pitch_rad)
        self.altitude_m = max(0.0, self.altitude_m + self.vertical_speed_mps * dt)

        safe_cos = max(0.2, math.cos(self.pitch_rad))
        heading_rate = 9.80665 * math.tan(self.bank_rad) / (self.speed_mps * safe_cos)
        self.heading_rad = wrap_radians(self.heading_rad + heading_rate * dt)
        horizontal_speed = self.speed_mps * math.cos(self.pitch_rad)
        self.north_m += horizontal_speed * math.cos(self.heading_rad) * dt
        self.east_m += horizontal_speed * math.sin(self.heading_rad) * dt
        self.time_s += dt


def simulate(
    directive: FlightDirective,
    *,
    duration_s: float = 120.0,
    dt: float = 0.05,
    initial: SimState | None = None,
) -> list[Telemetry]:
    controller = FlightController()
    state = initial or SimState()
    trace: list[Telemetry] = []
    sequence = 0
    while state.time_s < duration_s:
        telemetry = state.telemetry(sequence)
        command = controller.update(telemetry, directive, dt=dt)
        state.step(command, dt)
        if sequence % max(1, round(1.0 / dt)) == 0:
            trace.append(telemetry)
        sequence += 1
    trace.append(state.telemetry(sequence))
    return trace
