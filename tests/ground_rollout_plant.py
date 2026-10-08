"""F-16 ground rollout yaw, fitted to the 2026-10-08 live crosswind rollout.

Run 8 (30,450 lb, 7 m/s wind from 32 degrees right of runway 13) after
touchdown: heading rate about 2.4 deg/s per unit of unbalanced rudder at
150 kt, the rudder and crosswind sideslip moments both scaling with speed
squared, and 0.086 rudder balancing each degree of sideslip (the old 0.25
rudder cap held the nose 4 degrees right at 125-131 kt). The wheels carry
the jet along its heading; coasting decelerates 1.1 m/s^2 (live 2026-10-04).
"""

from __future__ import annotations

import math

from dcs_ai_pilot.models import MPS_TO_KNOTS, AxisCommand, Telemetry, Vec3

YAW_RATE_DEG_S_PER_RUDDER = 2.4
REFERENCE_SPEED_MPS = 150.0 / MPS_TO_KNOTS
WEATHERVANE_RUDDER_PER_DEG = 0.086
COAST_DECELERATION_MPS2 = 1.1


class GroundRolloutPlant:
    def __init__(
        self, *, ground_speed_kts: float, wind_mps: float = 0.0,
        wind_from_right_of_runway_deg: float = 0.0, heading_deg: float = 1.0,
        lateral_m: float = 2.0, along_m: float = 50.0,
    ) -> None:
        self.speed_mps = ground_speed_kts / MPS_TO_KNOTS
        from_bearing = math.radians(wind_from_right_of_runway_deg)
        # Runway heading 000: the wind blows toward the opposite bearing.
        self.wind = (-wind_mps * math.cos(from_bearing), -wind_mps * math.sin(from_bearing))
        self.heading_deg = heading_deg
        self.heading_rate = 0.0
        self.lateral_m = lateral_m
        self.along_m = along_m
        self.time_s = 300.0
        self.maximum_lateral_m = abs(lateral_m)

    def sideslip_deg(self) -> float:
        heading = math.radians(self.heading_deg)
        # Air relative to the jet, and its component across the nose.
        air_north = self.speed_mps * math.cos(heading) - self.wind[0]
        air_east = self.speed_mps * math.sin(heading) - self.wind[1]
        across = -air_north * math.sin(heading) + air_east * math.cos(heading)
        along = air_north * math.cos(heading) + air_east * math.sin(heading)
        # Positive when the air comes from the right: the jet moves rightward
        # through it, and the fin swings the nose right, into the wind.
        return math.degrees(math.atan2(across, max(along, 1.0)))

    def telemetry(self, sequence: int) -> Telemetry:
        heading = math.radians(self.heading_deg)
        north = self.speed_mps * math.cos(heading)
        east = self.speed_mps * math.sin(heading)
        return Telemetry(
            sequence=sequence, model_time=self.time_s, aircraft="F-16C_50",
            position_m=Vec3(self.along_m, 2.0, self.lateral_m),
            velocity_mps=Vec3(north, 0.0, east),
            angular_velocity_rps=Vec3(0.0, math.radians(self.heading_rate), 0.0),
            heading_rad=heading, pitch_rad=math.radians(1.0), bank_rad=0.0,
            ias_mps=self.speed_mps - self.wind[0], tas_mps=self.speed_mps,
            vertical_speed_mps=0.0, aoa_rad=0.0, agl_m=2.0,
            gear_nose=1.0, gear_left=1.0, gear_right=1.0,
            wind_mps=Vec3(self.wind[0], 0.0, self.wind[1]),
        )

    def step(self, command: AxisCommand, dt: float) -> None:
        authority = (self.speed_mps / REFERENCE_SPEED_MPS) ** 2
        target_rate = YAW_RATE_DEG_S_PER_RUDDER * authority * (
            command.rudder + WEATHERVANE_RUDDER_PER_DEG * self.sideslip_deg()
        )
        self.heading_rate += dt / (0.5 + dt) * (target_rate - self.heading_rate)
        self.heading_deg += self.heading_rate * dt
        heading = math.radians(self.heading_deg)
        self.along_m += self.speed_mps * math.cos(heading) * dt
        self.lateral_m += self.speed_mps * math.sin(heading) * dt
        self.speed_mps = max(0.0, self.speed_mps - COAST_DECELERATION_MPS2 * dt)
        self.time_s += dt
        self.maximum_lateral_m = max(self.maximum_lateral_m, abs(self.lateral_m))
