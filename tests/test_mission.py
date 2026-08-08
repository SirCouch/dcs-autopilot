from __future__ import annotations

import math
import unittest

from dcs_ai_pilot.mission import parse_mission_state, runway_geometry
from dcs_ai_pilot.models import Telemetry, Vec3


class MissionStateTests(unittest.TestCase):
    def test_parse_authoritative_trainer_state(self) -> None:
        state = parse_mission_state(
            "F16LTM1|active=1|version=0.3.0|player=Test%7CPilot|phase=FINAL_TURN|"
            "runway_airbase=Al%20Dhafra|runway_name=31L|runway_heading=0|"
            "runway_width=45|runway_length=3200|runway_threshold_x=100|"
            "runway_threshold_z=200|runway_threshold_elevation=10|sequence=7",
            received_at=3.0,
        )
        self.assertTrue(state.active)
        self.assertEqual(state.player, "Test|Pilot")
        self.assertEqual(state.phase, "FINAL_TURN")
        runway = state.runway()
        self.assertIsNotNone(runway)
        assert runway is not None
        self.assertEqual(runway.name, "Al Dhafra RWY 31L")

    def test_runway_local_geometry_matches_mission_convention(self) -> None:
        state = parse_mission_state(
            "F16LTM1|active=1|runway_airbase=Test|runway_name=01|"
            "runway_heading=0|runway_width=45|runway_length=3000|"
            "runway_threshold_x=0|runway_threshold_z=0|"
            "runway_threshold_elevation=0|sequence=1"
        )
        runway = state.runway()
        assert runway is not None
        telemetry = Telemetry(
            sequence=1,
            model_time=1,
            aircraft="F-16C_50",
            position_m=Vec3(-1852, 100, 185.2),
            heading_rad=0,
            pitch_rad=0,
            bank_rad=0,
            ias_mps=80,
            vertical_speed_mps=0,
        )
        geometry = runway_geometry(runway, telemetry)
        self.assertAlmostEqual(geometry.along_nm, -1.0)
        self.assertAlmostEqual(geometry.lateral_nm, 0.1)
        self.assertAlmostEqual(geometry.lineup_deg, math.degrees(math.atan2(0.1, 1.0)))


if __name__ == "__main__":
    unittest.main()
