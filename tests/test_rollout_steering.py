"""Rollout steering holds the centerline in a crosswind (live 2026-10-08 run 8)."""

from __future__ import annotations

import unittest

from ground_rollout_plant import GroundRolloutPlant

from dcs_ai_pilot.landing import LandingProfileExecutor, angle_diff, clamp
from dcs_ai_pilot.mission import MissionState, Runway

RUNWAY = Runway(
    airbase="Al Dhafra AFB", designator="13", heading_deg=0.0, width_m=60.0,
    length_m=3_475.8, threshold_x_m=0.0, threshold_y_m=0.0, threshold_z_m=0.0,
)
ROLLOUT = MissionState(sequence=1, received_at=1.0, active=True,
                       fields={"phase": "ROLLOUT", "version": "0.3.0"})
RUN_8 = dict(ground_speed_kts=153.0, wind_mps=7.0, wind_from_right_of_runway_deg=32.0,
             heading_deg=1.2, lateral_m=1.9)


def roll_out(profile: LandingProfileExecutor, plant: GroundRolloutPlant) -> list[float]:
    rudders = []
    for sequence in range(4_000):
        if plant.speed_mps * 1.9438444924406 < 40.0:
            break
        command = profile.update(plant.telemetry(sequence), ROLLOUT, dt=0.05)
        rudders.append(command.rudder)
        plant.step(command, 0.05)
    return rudders


class RolloutSteeringTests(unittest.TestCase):
    def test_run_8_crosswind_rollout_stays_near_centerline(self) -> None:
        plant = GroundRolloutPlant(**RUN_8)
        rudders = roll_out(LandingProfileExecutor(RUNWAY, traffic_side="left"), plant)
        # The old law (proportional, 0.25 cap) leaves the 60-m runway on this
        # plant as it did live: 60 m off at 114 kt here, 65 m at 112 kt live.
        self.assertLess(plant.maximum_lateral_m, 20.0)
        # Wind from the right needs left rudder against the weathervane.
        self.assertLess(rudders[0], -0.2)

    def test_old_capped_law_reproduces_the_live_excursion(self) -> None:
        def old_steering(self, telemetry, guidance, _ground_speed):
            heading_error = angle_diff(telemetry.heading_deg or 0.0, self.runway.heading_deg)
            widths = guidance.geometry.lateral_m / self.runway.width_m
            return clamp(-heading_error * 0.015 - widths * 0.36, -0.25, 0.25), 0.0

        plant = GroundRolloutPlant(**RUN_8)
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        profile._rollout_steering = old_steering.__get__(profile)
        roll_out(profile, plant)
        self.assertGreater(plant.maximum_lateral_m, 60.0)

    def test_calm_rollout_converges_without_oscillating_off_the_runway(self) -> None:
        plant = GroundRolloutPlant(ground_speed_kts=153.0, heading_deg=1.0, lateral_m=5.0)
        roll_out(LandingProfileExecutor(RUNWAY, traffic_side="left"), plant)
        self.assertLess(plant.maximum_lateral_m, 15.0)
        self.assertLess(abs(plant.lateral_m), 5.0)

    def test_strong_quartering_crosswind_uses_full_rudder_and_stays_on(self) -> None:
        plant = GroundRolloutPlant(ground_speed_kts=150.0, wind_mps=15.0,
                                   wind_from_right_of_runway_deg=60.0)
        rudders = roll_out(LandingProfileExecutor(RUNWAY, traffic_side="left"), plant)
        self.assertLess(plant.maximum_lateral_m, 25.0)
        self.assertLessEqual(min(rudders), -0.9)


if __name__ == "__main__":
    unittest.main()
