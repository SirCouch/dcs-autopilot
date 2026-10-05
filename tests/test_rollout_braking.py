"""Command-driven ground rollout regression for the 2026-09-06 long landing."""

import math
import unittest
from dataclasses import replace

from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.mission import MissionState, Runway
from dcs_ai_pilot.models import MPS_TO_KNOTS, Telemetry, Vec3

RUNWAY = Runway(
    airbase="Ground replay", designator="36", heading_deg=0.0, width_m=60.0,
    length_m=3475.8, threshold_x_m=0.0, threshold_y_m=16.0, threshold_z_m=0.0,
)


def ground_sample(time_s: float, along_m: float, speed_mps: float) -> Telemetry:
    return Telemetry(
        sequence=round(time_s * 10) + 1, model_time=time_s, aircraft="F-16C_50",
        position_m=Vec3(along_m, 16.0 + 6.1 * 0.3048, 0.0),
        velocity_mps=Vec3(speed_mps, 0.0, 0.0),
        heading_rad=0.0, pitch_rad=math.radians(1.3), bank_rad=0.0,
        ias_mps=speed_mps, tas_mps=speed_mps, vertical_speed_mps=0.0,
        agl_m=6.1 * 0.3048, gear_nose=1.0, gear_left=1.0, gear_right=1.0,
    )


def ground_mission(phase: str = "ROLLOUT") -> MissionState:
    return MissionState(
        sequence=1, received_at=1.0, active=True,
        fields={"phase": phase, "version": "0.3.0"},
    )


class RolloutBrakingTests(unittest.TestCase):
    def test_sloping_runway_rollout_stops_with_early_braking(self) -> None:
        # Slot 3 uses Al Minhad 09: its surveyed ends differ by 5.8 m.
        # Test that slope and its reciprocal, including gravity and vertical
        # motion along the pavement, without changing the aircraft's clearance.
        for rise_m in (5.8, -5.8):
            with self.subTest(rise_m=rise_m):
                runway = replace(RUNWAY, length_m=3616.6, end_y_m=16.0 + rise_m)
                profile = LandingProfileExecutor(runway)
                speed = 130.8 / MPS_TO_KNOTS
                along = runway.length_m - 1133.4
                first_brake = None
                for sequence in range(600):
                    sample = ground_sample(sequence * 0.1, along, speed)
                    surface_speed = speed * rise_m / runway.length_m
                    sample = replace(
                        sample,
                        position_m=Vec3(along, runway.surface_elevation_m(along)
                                        + 6.1 * 0.3048, 0.0),
                        velocity_mps=Vec3(speed, surface_speed, 0.0),
                        vertical_speed_mps=surface_speed,
                    )
                    command = profile.update(sample, ground_mission("DEBRIEF"), dt=0.1)
                    if command.wheel_brake:
                        if first_brake is None:
                            first_brake = sample.ground_speed_kts
                        self.assertLessEqual(command.pitch, 0.0)
                    elif first_brake is not None:
                        self.fail("Braking must not release while following the runway slope")
                    if profile.last_guidance.control_stage == "STOPPED":
                        break
                    deceleration = (2.5 if command.wheel_brake else 0.7) + (
                        9.80665 * rise_m / runway.length_m
                    )
                    next_speed = max(0.0, speed - deceleration * 0.1)
                    along += (speed + next_speed) * 0.05
                    speed = next_speed
                self.assertEqual(profile.last_guidance.control_stage, "STOPPED")
                self.assertGreater(first_brake, 125.0)
                self.assertGreater(runway.length_m - along, 150.0)

    def test_slope_does_not_mask_a_clearance_error(self) -> None:
        # Radar AGL is the contact measurement: the surveyed line need not
        # follow DCS pavement (Abu Dhabi 13 sat 17 m off it on 2026-10-04).
        # A position that puts the radar-measured ground outside the runway's
        # surveyed elevation range (16.0-21.8 m, +/-2 m) must still not brake.
        runway = replace(RUNWAY, end_y_m=21.8)
        for clearance_m in (-4.5, 6.0):
            profile = LandingProfileExecutor(runway)
            for sequence in range(12):
                sample = ground_sample(sequence * 0.1, 2400, 130.8 / MPS_TO_KNOTS)
                sample = replace(sample, position_m=Vec3(
                    2400, runway.surface_elevation_m(2400) + clearance_m, 0,
                ))
                self.assertFalse(profile.update(sample, ground_mission(), dt=0.1).wheel_brake)

    def test_long_landing_stops_with_runway_reserve_in_ground_simulator(self) -> None:
        for braking_mps2 in (2.5, 4.0):
            with self.subTest(braking_mps2=braking_mps2):
                profile = LandingProfileExecutor(RUNWAY)
                speed = 130.8 / MPS_TO_KNOTS
                along = RUNWAY.length_m - 1133.4
                first_brake = None
                for sequence in range(600):
                    sample = ground_sample(sequence * 0.1, along, speed)
                    command = profile.update(sample, ground_mission("DEBRIEF"), dt=0.1)
                    self.assertEqual(command.throttle, 0.0)
                    self.assertNotEqual(profile.last_guidance.control_stage, "GO_AROUND")
                    if command.wheel_brake:
                        if first_brake is None:
                            first_brake = sample.ground_speed_kts
                        self.assertLessEqual(command.pitch, 0.0)
                    elif first_brake is not None:
                        self.fail("Settled ground braking must stay applied until stopped")
                    if profile.last_guidance.control_stage == "STOPPED":
                        break
                    # Ground normal force holds height; the command, rather
                    # than a replayed speed schedule, determines deceleration.
                    deceleration = braking_mps2 if command.wheel_brake else 0.7
                    next_speed = max(0.0, speed - deceleration * 0.1)
                    along += (speed + next_speed) * 0.05
                    speed = next_speed
                self.assertEqual(profile.last_guidance.control_stage, "STOPPED")
                self.assertLessEqual(speed * MPS_TO_KNOTS, 1.0)
                self.assertGreater(first_brake, 125.0)
                self.assertGreater(RUNWAY.length_m - along, 150.0)

        # The former 95-kt rule overruns in this same independent ground plant.
        speed = 130.8 / MPS_TO_KNOTS
        remaining = 1133.4
        while remaining > 0:
            speed = max(0.0, speed - (2.5 if speed * MPS_TO_KNOTS <= 95 else 0.7) * 0.1)
            remaining -= speed * 0.1
        self.assertGreater(speed * MPS_TO_KNOTS, 95.0)

    def test_humped_runway_rollout_stops_with_early_braking(self) -> None:
        """Abu Dhabi Intl 13, 2026-10-04: surveyed ends 10.7 m and 28.0 m.

        The pavement rises about 17 m in its first 450 m and is then flat, so
        the straight line between the ends sat 14-59 ft under the wheels and
        early braking never armed. Coasting at the recorded ~1 m/s^2 from
        917 m / 158 kt to the 95-kt trigger uses about 3,030 m of 3,032.
        """

        runway = replace(RUNWAY, length_m=3031.6, threshold_y_m=10.7, end_y_m=28.0)

        def ground_m(along: float) -> float:
            return 10.7 + 17.3 * min(1.0, max(0.0, along) / 450.0)

        profile = LandingProfileExecutor(runway)
        speed = 158.0 / MPS_TO_KNOTS
        along = 917.0
        first_brake_kts = None
        for sequence in range(1200):
            sample = replace(
                ground_sample(sequence * 0.1, along, speed),
                position_m=Vec3(along, ground_m(along) + 6.1 * 0.3048, 0.0),
            )
            command = profile.update(sample, ground_mission(), dt=0.1)
            if command.wheel_brake and first_brake_kts is None:
                first_brake_kts = sample.ground_speed_kts
            next_speed = max(0.0, speed - (2.5 if command.wheel_brake else 1.0) * 0.1)
            along += (speed + next_speed) * 0.05
            speed = next_speed
            if speed == 0.0:
                break
        self.assertIsNotNone(first_brake_kts)
        self.assertGreater(first_brake_kts, 95.0)
        self.assertEqual(speed, 0.0)
        self.assertLess(along, runway.length_m)

    def test_short_runway_brakes_from_touchdown_speed(self) -> None:
        """Lavan Island 11 is 2,510 m; live touchdowns were at 180-183 kt.

        Coasting at the measured ~1 m/s^2 to the former 135-kt early-braking
        cap uses about 1,880 m, leaving 350 m for a stop that needs about
        960 m. The runway-length rule brakes as soon as the remaining runway
        needs it; a long runway keeps braking late.
        """

        runway = replace(RUNWAY, length_m=2510.0)
        profile = LandingProfileExecutor(runway)
        speed = 180.0 / MPS_TO_KNOTS
        along = 280.0
        first_brake_kts = None
        for sequence in range(1200):
            command = profile.update(
                ground_sample(sequence * 0.1, along, speed), ground_mission(), dt=0.1,
            )
            if command.wheel_brake and first_brake_kts is None:
                first_brake_kts = speed * MPS_TO_KNOTS
            next_speed = max(0.0, speed - (2.5 if command.wheel_brake else 1.0) * 0.1)
            along += (speed + next_speed) * 0.05
            speed = next_speed
            if speed == 0.0:
                break
        self.assertIsNotNone(first_brake_kts)
        self.assertGreater(first_brake_kts, 160.0)
        self.assertEqual(speed, 0.0)
        self.assertLess(along, runway.length_m)

    def test_plenty_of_runway_keeps_normal_braking_speed(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        speed = 130.8 / MPS_TO_KNOTS
        along = 100.0
        for sequence in range(600):
            sample = ground_sample(sequence * 0.1, along, speed)
            command = profile.update(sample, ground_mission(), dt=0.1)
            if command.wheel_brake:
                self.assertLessEqual(sample.ground_speed_kts, 95.0)
                return
            next_speed = speed - 0.7 * 0.1
            along += (speed + next_speed) * 0.05
            speed = next_speed
        self.fail("Normal rollout never reached braking speed")

    def test_early_braking_requires_settled_ground_and_current_samples(self) -> None:
        changes = (
            {"agl_m": 9.0 * 0.3048}, {"vertical_speed_mps": 0.5},
            {"pitch_rad": math.radians(8)}, {"bank_rad": math.radians(8)},
            {"gear_nose": 0.0}, {"gear_nose": None}, {"velocity_mps": None},
            {"position_m": Vec3(RUNWAY.length_m + 5, 17.86, 0)},
            {"position_m": Vec3(2400, 17.86, 35)},
            {"position_m": Vec3(2400, 20.0, 0)},
        )
        for change in changes:
            with self.subTest(change=change):
                profile = LandingProfileExecutor(RUNWAY)
                for sequence in range(12):
                    sample = replace(ground_sample(sequence * 0.1, 2400, 130.8 / MPS_TO_KNOTS),
                                     **change)
                    command = profile.update(sample, ground_mission(), dt=0.1)
                    self.assertFalse(command.wheel_brake)

        profile = LandingProfileExecutor(RUNWAY)
        sample = ground_sample(1.0, 2400, 130.8 / MPS_TO_KNOTS)
        for _ in range(20):
            self.assertFalse(profile.update(sample, ground_mission(), dt=0.1).wheel_brake)
        for sequence in range(20):
            preview = replace(sample, model_time=1.0 + sequence * 0.1)
            self.assertFalse(profile.guidance(preview, ground_mission()).wheel_brake)
        self.assertFalse(profile._runway_braking_latched)

    def test_reset_and_contact_loss_clear_early_braking_latch(self) -> None:
        for loss in ("reset", "bounce", "time_gap", "rewind"):
            with self.subTest(loss=loss):
                profile = LandingProfileExecutor(RUNWAY)
                for sequence in range(7):
                    sample = ground_sample(sequence * 0.1, 2400, 130.8 / MPS_TO_KNOTS)
                    command = profile.update(sample, ground_mission(), dt=0.1)
                self.assertTrue(command.wheel_brake)
                if loss == "reset":
                    profile.reset()
                    sample = replace(sample, model_time=0.7)
                elif loss == "bounce":
                    sample = replace(sample, model_time=0.7, vertical_speed_mps=0.5)
                else:
                    sample = replace(sample, model_time=2.0 if loss == "time_gap" else 0.0)
                self.assertFalse(profile.update(sample, ground_mission(), dt=0.1).wheel_brake)
                self.assertFalse(profile._runway_braking_latched)
