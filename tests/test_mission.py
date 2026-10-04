from __future__ import annotations

import math
import unittest

from dcs_ai_pilot.mission import parse_mission_state, runway_geometry, runway_situation
from dcs_ai_pilot.models import Telemetry, Vec3


class MissionStateTests(unittest.TestCase):
    def test_optional_live_airborne_observation(self) -> None:
        for encoded, expected in (("1", True), ("0", False), ("unknown", None)):
            state = parse_mission_state(
                f"F16LTM1|active=0|ownship_in_air={encoded}|sequence=1"
            )
            self.assertIs(state.ownship_in_air, expected)
            self.assertIs(state.summary()["ownship_in_air"], expected)
        self.assertIsNone(parse_mission_state("F16LTM1|active=0|sequence=1").ownship_in_air)

    def test_parse_authoritative_trainer_state(self) -> None:
        state = parse_mission_state(
            "F16LTM1|active=1|version=0.3.0|player=Test%7CPilot|phase=FINAL_TURN|"
            "runway_airbase=Al%20Dhafra|runway_name=31L|runway_heading=0|"
            "runway_width=45|runway_length=3200|runway_raw_length=3250|"
            "runway_threshold_offset=50|runway_threshold_x=100|"
            "runway_threshold_z=200|runway_threshold_elevation=10|"
            "runway_end_elevation=12|landing_weight=28750|"
            "landing_weight_source_phase=Downwind|sequence=7",
            received_at=3.0,
        )
        self.assertTrue(state.active)
        self.assertEqual(state.player, "Test|Pilot")
        self.assertEqual(state.phase, "FINAL_TURN")
        runway = state.runway()
        self.assertIsNotNone(runway)
        assert runway is not None
        self.assertEqual(runway.name, "Al Dhafra RWY 31L")
        self.assertEqual(runway.physical_length_m, 3250)
        self.assertEqual(runway.threshold_offset_m, 50)
        self.assertAlmostEqual(runway.departure_end_x_m, 3300)
        summary = state.summary()
        self.assertEqual(summary["landing_weight"]["estimated_lb"], 28750)
        self.assertEqual(summary["runway"]["departure_end_world_m"]["y_elevation"], 12)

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

    def test_parse_no_miz_nearby_runway_catalogue(self) -> None:
        state = parse_mission_state(
            "F16LTM1|active=0|theatre=PersianGulf|nearby_runway_count=2|"
            "nearby_runway_source=DCS_API|nearby_runway_generated_t=44.5|"
            "nearby_runway_1=Al Dhafra%252C AFB,13L,128,60,3475.8,3500,24.2,"
            "-210000,16.2,-173000,17.1,F16LT_API|"
            "nearby_runway_2=malformed,row|sequence=8",
            received_at=3.0,
        )

        entries = state.nearby_runways()
        self.assertEqual(len(entries), 1)
        entry = entries[0]
        self.assertEqual(entry.runway.airbase, "Al Dhafra, AFB")
        self.assertEqual(entry.runway.designator, "13L")
        self.assertEqual(entry.source, "F16LT_API")
        self.assertAlmostEqual(entry.runway.physical_length_m, 3500.0)
        self.assertAlmostEqual(entry.runway.threshold_offset_m, 24.2)
        self.assertAlmostEqual(entry.runway.slope_percent, 0.026, delta=0.001)
        navigation = entry.navigation_summary(-211000.0, -174000.0)
        self.assertAlmostEqual(navigation["distance_to_threshold_nm"], 0.76, delta=0.01)
        summary = state.summary()
        self.assertEqual(summary["theatre"], "PersianGulf")
        self.assertEqual(summary["nearby_runway_catalog"]["count"], 1)
        self.assertEqual(summary["nearby_runway_catalog"]["source"], "DCS_API")

    def test_runway_situation_uses_actual_dimensions_and_touchdown_marks(self) -> None:
        state = parse_mission_state(
            "F16LTM1|active=1|runway_airbase=Test|runway_name=01|"
            "runway_heading=0|runway_width=40|runway_length=3000|"
            "runway_threshold_x=0|runway_threshold_z=0|"
            "runway_threshold_elevation=10|runway_end_elevation=13|sequence=1"
        )
        runway = state.runway()
        assert runway is not None
        telemetry = Telemetry(
            sequence=1,
            model_time=1,
            aircraft="F-16C_50",
            position_m=Vec3(304.8, 16.0, 10.0),
            velocity_mps=Vec3(50.0, -1.0, -2.0),
            heading_rad=0,
            pitch_rad=0,
            bank_rad=0,
            ias_mps=50,
            vertical_speed_mps=-1,
        )
        situation = runway_situation(runway, telemetry)
        self.assertTrue(situation.inside_runway_footprint)
        self.assertEqual(situation.touchdown_zone_relation, "inside_ideal_zone")
        self.assertAlmostEqual(situation.centerline_error_widths, 0.25)
        self.assertAlmostEqual(situation.edge_clearance_m, 10.0)
        self.assertAlmostEqual(situation.runway_progress, 0.1016)
        context = situation.as_dict()
        self.assertEqual(context["runway"]["width_m"], 40.0)
        self.assertAlmostEqual(context["motion"]["lateral_right_kts"], -3.9, delta=0.1)


if __name__ == "__main__":
    unittest.main()
