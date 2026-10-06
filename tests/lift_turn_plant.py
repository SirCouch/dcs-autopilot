"""Gear-down F-16 turn plant whose lift follows weight, CAS and AoA.

Calibrated to the 2026-10-06 live final turn (30,600 lb measured, wind from
160 at 15 m/s at pattern height, Al Dhafra 13):
- 1-g CAS at an AoA is F16LT's (145 - 5 (AoA - 11)) kt at 20,000 lb, scaled
  by sqrt(weight) and the measured 1.045 lift ratio;
- the FLCS answers stick with a load demand (0.914 + 1.050 x stick g, the
  2026-09-05 fit) until the AoA limiter (14.7 degrees, the trace's peak);
- induced drag 0.35 (n^2 - 1) m/s^2 and the existing throttle response
  reproduce the trace's slow 196 -> 192 KCAS decay at 0.19 throttle;
- roll as the 01:14 UTC fit: 39 deg/s per unit stick, 1.4 s response.
"""

from __future__ import annotations

import math

from dcs_ai_pilot.airframe import F16_EMPTY_MASS_KG, KG_TO_LB
from dcs_ai_pilot.models import MPS_TO_KNOTS, AxisCommand, Telemetry, Vec3, clamp, wrap_radians

G = 9.80665
LIVE_LIFT_RATIO = 1.045
AOA_LIMIT_DEG = 14.7


def one_g_cas_kts(weight_lb: float, aoa_deg: float, lift_ratio: float = LIVE_LIFT_RATIO) -> float:
    return lift_ratio * (145.0 - 5.0 * (aoa_deg - 11.0)) * math.sqrt(weight_lb / 20_000.0)


class LiftLimitedTurnPlant:
    # FLCS load demand n0 + gain x stick, reached through a first-order lag.
    flcs_offset = 0.914
    flcs_gain = 1.050
    flcs_lag_s = 0.75
    def __init__(
        self, *, weight_lb: float, along_m: float, lateral_m: float, heading_deg: float,
        agl_ft: float, ias_kts: float, wind_north_mps: float = 0.0, wind_east_mps: float = 0.0,
        sigma: float = 0.93, bank_deg: float = 0.0, vertical_speed_fpm: float = 0.0,
        lift_ratio: float = LIVE_LIFT_RATIO, report_weight: bool = True,
    ) -> None:
        self.report_weight = report_weight
        self.weight_lb = weight_lb
        self.lift_ratio = lift_ratio
        self.sigma = sigma
        self.wind = (wind_north_mps, wind_east_mps)
        self.north_m = along_m
        self.east_m = lateral_m
        self.height_m = agl_ft * 0.3048
        self.ias_mps = ias_kts / MPS_TO_KNOTS
        self.heading = math.radians(heading_deg)
        self.bank = math.radians(bank_deg)
        self.roll_rate = 0.0
        self.gamma = math.asin(clamp(
            vertical_speed_fpm * 0.3048 / 60.0 / self.tas_mps, -0.5, 0.5,
        ))
        self.aoa_deg = self.aoa_for_load(1.0)
        self.load = 1.0
        self.time_s = 0.0
        self.minimum_vertical_speed_fpm = 0.0
        self.maximum_aoa_deg = self.aoa_deg

    @property
    def tas_mps(self) -> float:
        return self.ias_mps / math.sqrt(self.sigma)

    def aoa_for_load(self, load: float) -> float:
        reference = self.ias_mps * MPS_TO_KNOTS / (
            self.lift_ratio * math.sqrt(self.weight_lb * max(load, 0.1) / 20_000.0)
        )
        return 11.0 + (145.0 - reference) / 5.0

    def load_at(self, aoa_deg: float) -> float:
        return (self.ias_mps * MPS_TO_KNOTS / one_g_cas_kts(
            self.weight_lb, aoa_deg, self.lift_ratio,
        )) ** 2

    def ground_velocity(self) -> tuple[float, float, float]:
        horizontal = self.tas_mps * math.cos(self.gamma)
        return (
            horizontal * math.cos(self.heading) + self.wind[0],
            self.tas_mps * math.sin(self.gamma),
            horizontal * math.sin(self.heading) + self.wind[1],
        )

    def telemetry(self, sequence: int) -> Telemetry:
        north, up, east = self.ground_velocity()
        mass_kg = self.weight_lb / KG_TO_LB
        return Telemetry(
            sequence=sequence, model_time=self.time_s, aircraft="F-16C_50",
            position_m=Vec3(self.north_m, self.height_m, self.east_m),
            velocity_mps=Vec3(north, up, east),
            angular_velocity_rps=Vec3(self.roll_rate, 0.0, 0.0),
            heading_rad=self.heading, pitch_rad=self.gamma + math.radians(self.aoa_deg),
            bank_rad=self.bank, ias_mps=self.ias_mps,
            # DCS reports the inertial speed as "TAS".
            tas_mps=math.sqrt(north * north + up * up + east * east),
            vertical_speed_mps=up, aoa_rad=math.radians(self.aoa_deg),
            mach=self.tas_mps / 345.0, agl_m=self.height_m,
            acceleration_g=Vec3(0.0, self.load, 0.0),
            gear_nose=1.0, gear_left=1.0, gear_right=1.0,
            fuel_internal=(
                (mass_kg - F16_EMPTY_MASS_KG) / 3_249.0 if self.report_weight else None
            ),
            fuel_external=0.0, stores=() if self.report_weight else None,
            wind_mps=Vec3(self.wind[0], 0.0, self.wind[1]),
        )

    def step(self, command: AxisCommand, dt: float) -> None:
        self.roll_rate += dt / (1.4 + dt) * (command.roll * math.radians(39.0) - self.roll_rate)
        self.bank = clamp(self.bank + self.roll_rate * dt, math.radians(-80.0), math.radians(80.0))
        demand = max(0.0, self.flcs_offset + self.flcs_gain * command.pitch)
        target_aoa = min(self.aoa_for_load(demand), AOA_LIMIT_DEG)
        self.aoa_deg += dt / (self.flcs_lag_s + dt) * (target_aoa - self.aoa_deg)
        self.load = self.load_at(self.aoa_deg)
        tas = self.tas_mps
        self.gamma += G * (self.load * math.cos(self.bank) - math.cos(self.gamma)) / tas * dt
        self.heading = wrap_radians(
            self.heading + G * self.load * math.sin(self.bank) / (tas * math.cos(self.gamma)) * dt
        )
        trim = 0.30 * self.weight_lb / 26_000.0
        acceleration = (
            8.0 * (command.throttle - trim) - 0.03 * (self.ias_mps - 105.0)
            - G * math.sin(self.gamma) - 0.35 * (self.load ** 2 - 1.0)
        )
        self.ias_mps = clamp(self.ias_mps + acceleration * dt, 50.0, 140.0)
        north, up, east = self.ground_velocity()
        self.north_m += north * dt
        self.east_m += east * dt
        self.height_m += up * dt
        self.time_s += dt
        self.minimum_vertical_speed_fpm = min(
            self.minimum_vertical_speed_fpm, up / 0.3048 * 60.0,
        )
        self.maximum_aoa_deg = max(self.maximum_aoa_deg, self.aoa_deg)
