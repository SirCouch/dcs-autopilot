"""Phase 5.4: final approach across field elevation x wind x weight.

The plant combines the gear-down pitch response fitted to the 2026-10-04
live finals (stick -> pitch rate, 0.82 s FLCS lag; path follows AoA excess,
2.39 s lag) with true airspeed above indicated at altitude, a wind that
drifts the jet (a crosswind needs a crab), and a speed equation whose trim
thrust rises with weight. Its 1-g AoA follows from weight and IAS through
the same on-speed relation the controller uses (11 degrees at on-speed CAS).
"""

from __future__ import annotations

import itertools
import math
import random
import unittest

from dcs_ai_pilot.airframe import F16_EMPTY_MASS_KG, KG_TO_LB
from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.mission import MissionState, Runway, runway_geometry
from dcs_ai_pilot.models import MPS_TO_KNOTS, AxisCommand, Telemetry, Vec3, clamp, wrap_radians

KTS = 1.0 / MPS_TO_KNOTS
G = 9.80665


def mission(phase: str) -> MissionState:
    return MissionState(sequence=1, received_at=1.0, active=True,
                        fields={"phase": phase, "version": "0.3.0"})


def one_g_aoa_deg(weight_lb: float, ias_kts: float) -> float:
    return 11.0 + (145.0 - ias_kts / math.sqrt(weight_lb / 20_000.0)) / 5.0


class ConditionsFinalPlant:
    def __init__(
        self, *, runway: Runway, mass_kg: float, sigma: float,
        wind_north_kts: float, wind_east_kts: float, gust_kts: float, seed: int,
    ) -> None:
        self.runway = runway
        self.mass_kg = mass_kg
        self.weight_lb = mass_kg * KG_TO_LB
        self.sigma = sigma
        self.mean_wind = (wind_north_kts * KTS, wind_east_kts * KTS)
        self.gust_mps = gust_kts * KTS
        self.random = random.Random(seed)
        self.gust = 0.0
        self.time_s = 100.0
        self.ias_mps = 145.0 * math.sqrt(self.weight_lb / 20_000.0) * KTS + 5.0 * KTS
        aimpoint_m = 304.8
        self.along_m = -2_300.0
        self.height_m = (aimpoint_m - self.along_m) * math.tan(math.radians(3.0))
        tas = self.tas_mps
        ground = max(30.0, tas - (-self.mean_wind[0]))
        self.gamma = -math.asin(ground * math.tan(math.radians(3.0)) / tas)
        crab = math.asin(clamp(-self.mean_wind[1] / tas, -0.5, 0.5))
        self.heading = crab
        self.lateral_m = 0.0
        self.bank = 0.0
        self.roll_rate = 0.0
        self.aoa_deg = one_g_aoa_deg(self.weight_lb, self.ias_mps * MPS_TO_KNOTS)
        self.theta = self.gamma + math.radians(self.aoa_deg)
        self.q = 0.0

    @property
    def tas_mps(self) -> float:
        return self.ias_mps / math.sqrt(self.sigma)

    def wind(self) -> tuple[float, float]:
        north, east = self.mean_wind
        if north == 0.0 and east == 0.0:
            return 0.0, 0.0
        scale = 1.0 + self.gust / max(math.hypot(north, east), 1.0)
        return north * scale, east * scale

    def ground_velocity(self) -> tuple[float, float, float]:
        north_wind, east_wind = self.wind()
        horizontal = self.tas_mps * math.cos(self.gamma)
        return (
            horizontal * math.cos(self.heading) + north_wind,
            self.tas_mps * math.sin(self.gamma),
            horizontal * math.sin(self.heading) + east_wind,
        )

    def telemetry(self, sequence: int) -> Telemetry:
        north, up, east = self.ground_velocity()
        north_wind, east_wind = self.wind()
        return Telemetry(
            sequence=sequence, model_time=self.time_s, aircraft="F-16C_50",
            position_m=Vec3(self.along_m, self.runway.threshold_y_m + self.height_m,
                            self.lateral_m),
            velocity_mps=Vec3(north, up, east),
            angular_velocity_rps=Vec3(self.roll_rate, 0.0, self.q),
            heading_rad=self.heading, pitch_rad=self.theta, bank_rad=self.bank,
            ias_mps=self.ias_mps, tas_mps=self.tas_mps, vertical_speed_mps=up,
            aoa_rad=math.radians(self.aoa_deg), mach=self.tas_mps / 335.0,
            agl_m=self.height_m, gear_nose=1.0, gear_left=1.0, gear_right=1.0,
            fuel_internal=(self.mass_kg - F16_EMPTY_MASS_KG) / 3_249.0, fuel_external=0.0,
            stores=(), wind_mps=Vec3(north_wind, 0.0, east_wind),
        )

    def step(self, command: AxisCommand, dt: float) -> None:
        if self.gust_mps > 0.0:
            self.gust += (self.random.uniform(-1.0, 1.0) * self.gust_mps - self.gust) * dt / 1.5
        # Lateral: roll command is a roll rate; coordinated turn on TAS.
        self.roll_rate = command.roll * math.radians(70.0)
        self.bank = clamp(self.bank + self.roll_rate * dt, math.radians(-60), math.radians(60))
        self.heading = wrap_radians(self.heading + G * math.tan(self.bank) / self.tas_mps * dt)
        # Longitudinal (fitted gear-down response); lift needs 1/cos(bank).
        aoa = math.degrees(self.theta - self.gamma)
        q_cmd = math.radians(13.8 * (command.pitch - 0.15 - 0.029 * (aoa - 12.3)))
        self.q += (q_cmd - self.q) * min(1.0, dt / 0.82)
        self.theta += self.q * dt
        aoa_1g = one_g_aoa_deg(self.weight_lb, self.ias_mps * MPS_TO_KNOTS)
        excess = aoa * math.cos(self.bank) - aoa_1g
        self.gamma += math.radians(excess / 2.39) * dt
        self.aoa_deg = aoa
        # Speed: trim thrust grows with weight.
        trim = 0.30 * self.weight_lb / 26_000.0
        acceleration = (8.0 * (command.throttle - trim) - 0.03 * (self.ias_mps - 105.0)
                        - G * math.sin(self.gamma))
        self.ias_mps = clamp(self.ias_mps + acceleration * dt, 40.0, 130.0)
        north, up, east = self.ground_velocity()
        self.along_m += north * dt
        self.lateral_m += east * dt
        self.height_m += up * dt
        self.time_s += dt


ELEVATIONS = {"sea level": (0.0, 1.0), "Kerman 1,751 m": (1_751.0, 0.84)}
WINDS = {
    "calm": (0.0, 0.0, 0.0),
    "20-kt headwind": (-20.0, 0.0, 0.0),
    "5-kt tailwind": (5.0, 0.0, 0.0),
    "15-kt crosswind from the right": (0.0, -15.0, 0.0),
    "15-kt crosswind from the left": (0.0, 15.0, 0.0),
    "15-kt headwind, 8-kt gusts": (-15.0, 0.0, 8.0),
}
MASSES_KG = {"light": 11_000.0, "heavy": 15_500.0}


class ConditionsMatrixTests(unittest.TestCase):
    def fly(self, elevation_m: float, sigma: float, wind: tuple[float, float, float],
            mass_kg: float) -> dict[str, float]:
        runway = Runway(
            airbase="Matrix", designator="36", heading_deg=0.0, width_m=45.0,
            length_m=3_000.0, threshold_x_m=0.0, threshold_y_m=elevation_m,
            threshold_z_m=0.0,
        )
        plant = ConditionsFinalPlant(
            runway=runway, mass_kg=mass_kg, sigma=sigma, wind_north_kts=wind[0],
            wind_east_kts=wind[1], gust_kts=wind[2], seed=7,
        )
        profile = LandingProfileExecutor(runway)
        worst_sink_fpm = 0.0
        lateral_at_100_m = None
        for sequence in range(1_200):
            height_ft = plant.height_m / 0.3048
            if height_ft <= 50.0:
                break
            phase = "SHORT_FINAL" if height_ft <= 150.0 else "FINAL"
            command = profile.update(plant.telemetry(sequence), mission(phase), dt=0.05)
            self.assertIsNone(profile.go_around_reason, f"{profile.go_around_reason}")
            plant.step(command, 0.05)
            worst_sink_fpm = min(worst_sink_fpm, plant.ground_velocity()[1] * 196.85)
            if lateral_at_100_m is None and plant.height_m / 0.3048 <= 100.0:
                lateral_at_100_m = runway_geometry(runway, plant.telemetry(sequence)).lateral_m
        self.assertLessEqual(plant.height_m / 0.3048, 50.0, "never reached the flare")
        return {"worst_sink_fpm": worst_sink_fpm, "lateral_100_m": lateral_at_100_m or 0.0}

    def test_final_approach_across_elevation_wind_and_weight(self) -> None:
        for (elevation, (height_m, sigma)), (wind_name, wind), (load, mass) in itertools.product(
            ELEVATIONS.items(), WINDS.items(), MASSES_KG.items(),
        ):
            with self.subTest(elevation=elevation, wind=wind_name, load=load):
                result = self.fly(height_m, sigma, wind, mass)
                guard_fpm = 2_360.0 / math.sqrt(sigma)
                self.assertGreater(result["worst_sink_fpm"], -guard_fpm)
                # Within a quarter of the runway width (45 m) at 100 ft.
                self.assertLess(abs(result["lateral_100_m"]), 11.0)


class LowFinalRecoveryTests(unittest.TestCase):
    """2026-10-06 run 3 rolled out 80 ft low and touched down 1.2 km short."""

    RUNWAY = Runway(
        airbase="Al Dhafra AFB", designator="13", heading_deg=0.0, width_m=60.0,
        length_m=3_475.8, threshold_x_m=0.0, threshold_y_m=16.0, threshold_z_m=0.0,
    )

    def low_plant(self, mass_kg: float, low_ft: float, fast_kts: float) -> ConditionsFinalPlant:
        plant = ConditionsFinalPlant(
            runway=self.RUNWAY, mass_kg=mass_kg, sigma=0.955, wind_north_kts=-24.0,
            wind_east_kts=0.0, gust_kts=0.0, seed=7,
        )
        plant.along_m = -3_217.0
        plant.height_m = math.tan(math.radians(2.5)) * 3_217.0 - low_ft * 0.3048
        plant.ias_mps += fast_kts * KTS
        plant.gamma = math.radians(-1.6)
        return plant

    def test_a_low_heavy_final_regains_the_path_before_the_flare(self) -> None:
        for mass_kg, low_ft, fast_kts in ((13_830.0, 80.0, 9.0), (15_500.0, 120.0, 5.0),
                                          (13_830.0, 80.0, -3.0)):
            with self.subTest(mass=mass_kg, low=low_ft, fast=fast_kts):
                plant = self.low_plant(mass_kg, low_ft, fast_kts)
                profile = LandingProfileExecutor(self.RUNWAY)
                low_at_150_ft = None
                for sequence in range(2_000):
                    height_ft = plant.height_m / 0.3048
                    if height_ft <= 50.0:
                        break
                    phase = "SHORT_FINAL" if height_ft <= 150.0 else "FINAL"
                    command = profile.update(plant.telemetry(sequence), mission(phase), dt=0.05)
                    self.assertIsNone(profile.go_around_reason)
                    if low_at_150_ft is None and height_ft <= 150.0:
                        low_at_150_ft = profile.last_guidance.target_agl_ft - height_ft
                    plant.step(command, 0.05)
                self.assertLess(low_at_150_ft, 40.0)
                # The flare starts where a 2.5-degree path from 50 ft would,
                # not a kilometre short.
                self.assertGreater(plant.along_m, -600.0)

    def test_being_low_adds_power_at_the_same_airspeed(self) -> None:
        def throttle(low_ft: float) -> float:
            # The plant starts 5 kt above on-speed; fly exactly on speed.
            plant = self.low_plant(13_830.0, low_ft, -5.0)
            profile = LandingProfileExecutor(self.RUNWAY)
            command = None
            for sequence in range(40):
                command = profile.update(plant.telemetry(sequence), mission("FINAL"), dt=0.05)
            return command.throttle

        self.assertGreater(throttle(100.0), throttle(0.0) + 0.1)

    def test_fast_at_normal_aoa_slows_down_before_adding_power_for_height(self) -> None:
        """Live 2026-10-08 run 20: 109 ft low and 6 kt fast at AoA 11 sped up to the gate."""
        def throttle(low_ft: float, fast_kts: float) -> float:
            plant = self.low_plant(15_800.0, low_ft, fast_kts)
            profile = LandingProfileExecutor(self.RUNWAY)
            command = None
            for sequence in range(40):
                command = profile.update(plant.telemetry(sequence), mission("FINAL"), dt=0.05)
            return command.throttle

        self.assertLessEqual(throttle(109.0, 6.0), throttle(0.0, 6.0) + 0.01)


if __name__ == "__main__":
    unittest.main()
