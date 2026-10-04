"""Landing behaviour must change with runway length: break, touchdown, rollout.

The ground roll uses the command-driven plant of test_rollout_braking: wheel
brakes decelerate at 2.5 m/s2, otherwise the jet coasts at 0.7 m/s2.
"""

from __future__ import annotations

import math
import unittest

from dcs_ai_pilot.landing import (
    LandingProfileExecutor,
    stopping_distance_m,
    touchdown_aimpoint_ft,
)
from dcs_ai_pilot.mission import MissionState, Runway
from dcs_ai_pilot.models import MPS_TO_KNOTS, Telemetry, Vec3

LENGTHS_M = (2_400.0, 2_800.0, 3_200.0, 3_660.0, 4_200.0)
TOUCHDOWN_KTS = 145.0


def runway(length_m: float) -> Runway:
    return Runway("Length test", "36", 0.0, 45.0, length_m, 0.0, 10.0, 0.0)


def sample(time_s: float, along_m: float, speed_mps: float, height_ft: float) -> Telemetry:
    on_ground = height_ft <= 6.1
    return Telemetry(
        sequence=round(time_s * 10) + 1, model_time=time_s, aircraft="F-16C_50",
        position_m=Vec3(along_m, 10.0 + height_ft * 0.3048, 0.0),
        velocity_mps=Vec3(speed_mps, 0.0, 0.0), heading_rad=0.0,
        pitch_rad=math.radians(1.3 if on_ground else 8.0), bank_rad=0.0,
        ias_mps=speed_mps, tas_mps=speed_mps, vertical_speed_mps=0.0,
        aoa_rad=math.radians(12.0), agl_m=height_ft * 0.3048,
        gear_nose=1.0, gear_left=1.0, gear_right=1.0,
    )


def mission(phase: str) -> MissionState:
    return MissionState(sequence=1, received_at=1.0, active=True,
                        fields={"phase": phase, "version": "0.3.0"})


def rollout(length_m: float) -> dict[str, float]:
    """Touch down at the aim point at 145 kt and roll to a stop."""

    profile = LandingProfileExecutor(runway(length_m))
    along = profile.touchdown_aimpoint_ft * 0.3048
    speed = TOUCHDOWN_KTS / MPS_TO_KNOTS
    first_brake = None
    for step in range(1_200):
        command = profile.update(sample(step * 0.1, along, speed, 6.1), mission("ROLLOUT"),
                                 dt=0.1)
        if command.wheel_brake and first_brake is None:
            first_brake = speed * MPS_TO_KNOTS
        if speed <= 0.3:
            break
        next_speed = max(0.0, speed - (2.5 if command.wheel_brake else 0.7) * 0.1)
        along += (speed + next_speed) * 0.05
        speed = next_speed
    return {"first_brake_kts": first_brake or 0.0, "stop_margin_m": length_m - along}


class RunwayLengthLandingTests(unittest.TestCase):
    def test_break_point_and_aim_point_scale_with_runway_length(self) -> None:
        breaks = [LandingProfileExecutor(runway(length)).break_start_m for length in LENGTHS_M]
        aims = [touchdown_aimpoint_ft(length) for length in LENGTHS_M]
        self.assertEqual(breaks, sorted(breaks))
        self.assertAlmostEqual(breaks[0], 840.0)   # 0.35 x 2,400 m
        self.assertEqual(breaks[-1], 1_200.0)      # capped on long runways
        self.assertEqual(aims, sorted(aims))
        self.assertAlmostEqual(aims[0], 0.12 * 2_400 / 0.3048)  # 945 ft
        self.assertEqual(aims[-1], 1_000.0)
        self.assertEqual(touchdown_aimpoint_ft(1_500.0), 750.0)

    def test_long_landing_limit_moves_with_runway_length(self) -> None:
        speed = TOUCHDOWN_KTS / MPS_TO_KNOTS
        previous_limit = -math.inf
        for length in LENGTHS_M:
            with self.subTest(length=length):
                limit = length - stopping_distance_m(speed, airborne=True)
                self.assertGreater(limit, previous_limit)
                previous_limit = limit
                floating = LandingProfileExecutor(runway(length)).guidance(
                    sample(1.0, limit - 50.0, speed, 20.0), mission("SHORT_FINAL"))
                self.assertIsNone(floating.go_around_reason)
                too_long = LandingProfileExecutor(runway(length)).guidance(
                    sample(1.0, limit + 50.0, speed, 20.0), mission("SHORT_FINAL"))
                self.assertEqual(too_long.control_stage, "GO_AROUND")
                self.assertIn("long landing", too_long.go_around_reason or "")

    def test_braking_starts_earlier_on_shorter_runways_and_always_stops(self) -> None:
        results = [rollout(length) for length in LENGTHS_M]
        brakes = [result["first_brake_kts"] for result in results]
        # Shorter runways brake at higher ground speed; long ones aerobrake to 95 kt.
        self.assertEqual(brakes, sorted(brakes, reverse=True))
        self.assertGreater(brakes[0], 120.0)  # 2,400 m: about 125 kt
        self.assertLessEqual(brakes[-1], 95.0)
        for length, result in zip(LENGTHS_M, results, strict=True):
            with self.subTest(length=length):
                self.assertGreater(result["stop_margin_m"], 150.0)


if __name__ == "__main__":
    unittest.main()
