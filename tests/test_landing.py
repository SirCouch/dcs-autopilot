from __future__ import annotations

import math
import unittest

from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.mission import NM_M, MissionState, Runway
from dcs_ai_pilot.models import MPS_TO_KNOTS, Telemetry, Vec3
from dcs_ai_pilot.simulator import SimState

RUNWAY = Runway(
    airbase="Test",
    designator="01",
    heading_deg=0.0,
    width_m=45.0,
    length_m=3200.0,
    threshold_x_m=0.0,
    threshold_y_m=10.0,
    threshold_z_m=0.0,
)


def mission(phase: str) -> MissionState:
    return MissionState(
        sequence=1,
        received_at=1.0,
        active=True,
        fields={"phase": phase, "version": "0.3.0"},
    )


def telemetry(
    *,
    along_m: float,
    lateral_m: float,
    heading_deg: float,
    ias_kts: float = 200.0,
    agl_ft: float = 1500.0,
    pitch_deg: float = 0.0,
) -> Telemetry:
    return Telemetry(
        sequence=1,
        model_time=1.0,
        aircraft="F-16C_50",
        position_m=Vec3(along_m, RUNWAY.threshold_y_m + agl_ft * 0.3048, lateral_m),
        velocity_mps=Vec3(ias_kts / MPS_TO_KNOTS, 0.0, 0.0),
        angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
        heading_rad=math.radians(heading_deg),
        pitch_rad=math.radians(pitch_deg),
        bank_rad=0.0,
        ias_mps=ias_kts / MPS_TO_KNOTS,
        tas_mps=ias_kts / MPS_TO_KNOTS,
        vertical_speed_mps=0.0,
        agl_m=agl_ft * 0.3048,
    )


class LandingProfileTests(unittest.TestCase):
    def test_break_controller_is_bounded_in_offline_simulator(self) -> None:
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        state = SimState(altitude_m=10.0 + 1500.0 * 0.3048, speed_mps=330 / MPS_TO_KNOTS)
        maximum_bank = 0.0
        sequence = 0
        while state.time_s < 70.0:
            sample = state.telemetry(sequence)
            command = profile.update(sample, mission("BREAK"), dt=0.05)
            self.assertLessEqual(abs(command.roll), 0.45)
            self.assertLessEqual(abs(command.pitch), 1.0)
            state.step(command, 0.05)
            maximum_bank = max(maximum_bank, abs(math.degrees(state.bank_rad)))
            sequence += 1
        heading_error = abs((math.degrees(state.heading_rad) - 180.0 + 180.0) % 360.0 - 180.0)
        self.assertGreater(maximum_bank, 40.0)
        self.assertLessEqual(maximum_bank, 75.0)
        self.assertLess(heading_error, 12.0)
        self.assertGreater(state.altitude_m, 100.0)

    def test_copies_overhead_pattern_gates(self) -> None:
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")

        initial = profile.guidance(
            telemetry(along_m=-1000, lateral_m=0, heading_deg=0, ias_kts=330),
            mission("ARMING"),
        )
        self.assertEqual(initial.control_stage, "INITIAL_CAPTURE")
        self.assertEqual(initial.target_agl_ft, 1500)
        self.assertEqual(initial.directive.airspeed_kts, 320)

        break_entry = profile.guidance(
            telemetry(along_m=1300, lateral_m=0, heading_deg=0, ias_kts=330),
            mission("INITIAL"),
        )
        self.assertEqual(break_entry.control_stage, "BREAK_ENTRY")
        self.assertEqual(break_entry.max_bank_deg, 65)
        self.assertAlmostEqual(break_entry.directive.heading_deg, 180.1)

        downwind = profile.guidance(
            telemetry(
                along_m=500,
                lateral_m=-1.2 * NM_M,
                heading_deg=180,
                ias_kts=200,
            ),
            mission("DOWNWIND"),
        )
        self.assertAlmostEqual(downwind.directive.heading_deg, 180)
        self.assertEqual(downwind.directive.airspeed_kts, 200)
        self.assertTrue(downwind.gear_down)

        final_turn = profile.guidance(
            telemetry(
                along_m=-1.2 * NM_M,
                lateral_m=-1.2 * NM_M,
                heading_deg=90,
                ias_kts=165,
                agl_ft=800,
            ),
            mission("FINAL_TURN"),
        )
        self.assertEqual(final_turn.max_bank_deg, 45)
        self.assertAlmostEqual(final_turn.target_agl_ft, 800, delta=1)

        final = profile.guidance(
            telemetry(
                along_m=-NM_M,
                lateral_m=0,
                heading_deg=0,
                ias_kts=160,
                agl_ft=230,
            ),
            mission("FINAL"),
        )
        self.assertEqual(final.control_stage, "FINAL")
        self.assertAlmostEqual(final.geometry.glidepath_deg, 2.17, delta=0.1)
        self.assertAlmostEqual(final.target_agl_ft, 265, delta=2)

    def test_flare_and_rollout_add_landing_discretes(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        flare_sample = telemetry(
            along_m=-100,
            lateral_m=0,
            heading_deg=0,
            ias_kts=155,
            agl_ft=35,
            pitch_deg=5,
        )
        flare = profile.update(flare_sample, mission("SHORT_FINAL"), dt=0.05)
        self.assertTrue(flare.gear_down)
        self.assertFalse(flare.wheel_brake)
        self.assertGreater(flare.pitch, 0)

        rollout_sample = telemetry(
            along_m=500,
            lateral_m=0,
            heading_deg=0,
            ias_kts=80,
            agl_ft=0,
            pitch_deg=5,
        )
        rollout = profile.update(rollout_sample, mission("ROLLOUT"), dt=0.05)
        self.assertTrue(rollout.gear_down)
        self.assertTrue(rollout.wheel_brake)
        self.assertEqual(rollout.throttle, 0)


if __name__ == "__main__":
    unittest.main()
