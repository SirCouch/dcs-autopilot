from __future__ import annotations

import math
import unittest

from dcs_ai_pilot.f16lt import (
    ExportContactDetector,
    F16LTPhaseTracker,
    aerobrake_ideal_nose_down_kts,
    break_reference_bank_deg,
    estimate_landing_weight_lb,
    final_entry_gate_met,
    on_speed_cas_kts,
    perch_gate_met,
)
from dcs_ai_pilot.mission import NM_M, Runway, RunwayGeometry, runway_geometry
from dcs_ai_pilot.models import MPS_TO_KNOTS, Telemetry, Vec3

RUNWAY = Runway(
    airbase="Test",
    designator="01",
    heading_deg=0.0,
    width_m=45.0,
    length_m=3_200.0,
    threshold_x_m=0.0,
    threshold_y_m=10.0,
    threshold_z_m=0.0,
)


def sample(
    model_time: float,
    *,
    along_m: float = -1_000.0,
    lateral_m: float = 0.0,
    heading_deg: float = 0.0,
    track_deg: float = 0.0,
    bank_deg: float = 0.0,
    ias_kts: float = 320.0,
    agl_ft: float = 1_500.0,
    vertical_speed_fpm: float = 0.0,
    gear_down: bool = False,
) -> Telemetry:
    speed_mps = ias_kts / MPS_TO_KNOTS
    track_rad = math.radians(track_deg)
    gear = 1.0 if gear_down else 0.0
    return Telemetry(
        sequence=round(model_time * 100),
        model_time=model_time,
        aircraft="F-16C_50",
        position_m=Vec3(
            along_m,
            RUNWAY.threshold_y_m + agl_ft * 0.3048,
            lateral_m,
        ),
        velocity_mps=Vec3(
            speed_mps * math.cos(track_rad),
            vertical_speed_fpm * 0.3048 / 60.0,
            speed_mps * math.sin(track_rad),
        ),
        angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
        heading_rad=math.radians(heading_deg),
        pitch_rad=0.0,
        bank_rad=math.radians(bank_deg),
        ias_mps=speed_mps,
        tas_mps=speed_mps,
        vertical_speed_mps=vertical_speed_fpm * 0.3048 / 60.0,
        aoa_rad=math.radians(11.0),
        mach=0.5,
        agl_m=agl_ft * 0.3048,
        gear_nose=gear,
        gear_right=gear,
        gear_left=gear,
    )


class F16LTGateTests(unittest.TestCase):
    def test_contact_is_released_on_bounce_and_model_time_reset(self) -> None:
        detector = ExportContactDetector(RUNWAY)
        for model_time in (1.0, 1.1, 1.2, 1.31):
            detector.update(sample(
                model_time, along_m=300.0, agl_ft=7.0, ias_kts=140.0, gear_down=True
            ))
        self.assertFalse(detector.update(sample(
            1.4, along_m=320.0, agl_ft=7.0, ias_kts=130.0, gear_down=True
        )))
        bounce = sample(
            2.0, along_m=400.0, agl_ft=98.0, vertical_speed_fpm=590.0,
            ias_kts=140.0, gear_down=True,
        )
        tracker = F16LTPhaseTracker(RUNWAY)
        tracker.phase = "TOUCHDOWN"
        self.assertTrue(detector.update(bounce))
        self.assertEqual(tracker.update(bounce, in_air=detector.update(bounce)), "UPWIND")
        self.assertTrue(detector.update(sample(0.0, along_m=-1000.0)))

    def test_exact_overhead_phase_sequence(self) -> None:
        tracker = F16LTPhaseTracker(RUNWAY)

        self.assertEqual(tracker.update(sample(0.0), in_air=True), "ARMING")
        for model_time in (1.0, 2.0, 3.0, 4.0):
            self.assertEqual(tracker.update(sample(model_time), in_air=True), "ARMING")
        self.assertEqual(tracker.update(sample(5.0), in_air=True), "INITIAL")

        # Both strict Break predicates must be exceeded, not merely reached.
        self.assertEqual(
            tracker.update(sample(5.1, heading_deg=5.0, bank_deg=-41.0), in_air=True),
            "INITIAL",
        )
        self.assertEqual(
            tracker.update(sample(5.2, heading_deg=5.1, bank_deg=-41.0), in_air=True),
            "BREAK",
        )

        self.assertEqual(
            tracker.update(sample(5.4, heading_deg=180.0, bank_deg=-29.0), in_air=True),
            "BREAK",
        )
        self.assertEqual(
            tracker.update(sample(5.61, heading_deg=180.0, bank_deg=-29.0), in_air=True),
            "DOWNWIND",
        )

        self.assertEqual(
            tracker.update(
                sample(5.7, along_m=-999.0, lateral_m=-1_000.0, heading_deg=180.0),
                in_air=True,
            ),
            "DOWNWIND",
        )
        self.assertEqual(
            tracker.update(
                sample(5.8, along_m=-1_000.1, lateral_m=-1_000.0, heading_deg=180.0),
                in_air=True,
            ),
            "PERCH",
        )

        self.assertEqual(
            tracker.update(
                sample(
                    5.9,
                    along_m=-1_000.0,
                    lateral_m=-1_000.0,
                    heading_deg=175.0,
                    bank_deg=-20.0,
                    vertical_speed_fpm=-100.0,
                ),
                in_air=True,
            ),
            "PERCH",
        )
        self.assertEqual(
            tracker.update(
                sample(
                    6.0,
                    along_m=-1_000.0,
                    lateral_m=-1_000.0,
                    heading_deg=174.0,
                    bank_deg=-20.1,
                    vertical_speed_fpm=-100.0,
                ),
                in_air=True,
            ),
            "FINAL_TURN",
        )

        self.assertEqual(
            tracker.update(
                sample(
                    6.1,
                    along_m=-NM_M,
                    lateral_m=0.0,
                    heading_deg=3.0,
                    bank_deg=-25.0,
                    agl_ft=250.0,
                ),
                in_air=True,
            ),
            "FINAL",
        )
        self.assertEqual(
            tracker.update(
                sample(6.2, along_m=-300.0, agl_ft=150.0, ias_kts=160.0),
                in_air=True,
            ),
            "SHORT_FINAL",
        )
        self.assertEqual(
            tracker.update(
                sample(
                    6.3,
                    along_m=300.0,
                    agl_ft=6.0,
                    ias_kts=145.0,
                    gear_down=True,
                ),
                in_air=False,
            ),
            "TOUCHDOWN",
        )
        self.assertEqual(
            tracker.update(
                sample(7.3, along_m=380.0, agl_ft=6.0, ias_kts=100.0, gear_down=True),
                in_air=False,
            ),
            "TOUCHDOWN",
        )
        self.assertEqual(
            tracker.update(
                sample(7.31, along_m=382.0, agl_ft=6.0, ias_kts=99.0, gear_down=True),
                in_air=False,
            ),
            "ROLLOUT",
        )
        self.assertEqual(
            tracker.update(
                sample(8.0, along_m=500.0, agl_ft=6.0, ias_kts=29.0, gear_down=True),
                in_air=False,
            ),
            "DEBRIEF",
        )

    def test_initial_flythrough_enters_upwind_and_accepts_closed_break(self) -> None:
        tracker = F16LTPhaseTracker(RUNWAY)
        tracker.update(sample(0.0), in_air=True)
        for model_time in (1.0, 2.0, 3.0, 4.0, 5.0):
            tracker.update(sample(model_time), in_air=True)
        self.assertEqual(tracker.phase, "INITIAL")

        phase = tracker.update(
            sample(
                5.1,
                along_m=RUNWAY.length_m + 0.5 * NM_M + 1.0,
                heading_deg=0.0,
                bank_deg=0.0,
                ias_kts=344.2,
                agl_ft=1_363.0,
            ),
            in_air=True,
        )
        self.assertEqual(phase, "UPWIND")
        self.assertIsNone(tracker.fault)
        self.assertEqual(
            tracker.last_transition.reason,
            "No break - flew through the pattern",
        )

        self.assertEqual(
            tracker.update(
                sample(5.2, heading_deg=5.0, bank_deg=-41.0),
                in_air=True,
            ),
            "UPWIND",
        )
        self.assertEqual(
            tracker.update(
                sample(5.3, heading_deg=354.9, bank_deg=-41.0),
                in_air=True,
            ),
            "BREAK",
        )
        self.assertIn("closed-pattern", tracker.last_transition.reason)

    def test_geometry_boundaries_match_embedded_grader(self) -> None:
        before_perch = runway_geometry(
            RUNWAY,
            sample(0.0, along_m=-999.0, lateral_m=-1_000.0),
        )
        at_perch = runway_geometry(
            RUNWAY,
            sample(0.0, along_m=-1_000.1, lateral_m=-1_000.0),
        )
        self.assertFalse(perch_gate_met(before_perch))
        self.assertTrue(perch_gate_met(at_perch))

        exact_level_limit = RunwayGeometry(
            along_m=-NM_M,
            lateral_m=math.tan(math.radians(3.2)) * NM_M,
            lineup_deg=3.2,
            glidepath_deg=None,
        )
        just_inside_level_limit = RunwayGeometry(
            along_m=-NM_M,
            lateral_m=math.tan(math.radians(3.19)) * NM_M,
            lineup_deg=3.19,
            glidepath_deg=None,
        )
        centerline_cross = RunwayGeometry(
            along_m=-NM_M,
            lateral_m=math.tan(math.radians(0.59)) * NM_M,
            lineup_deg=0.59,
            glidepath_deg=None,
        )
        self.assertFalse(final_entry_gate_met(exact_level_limit, 4.9))
        self.assertFalse(final_entry_gate_met(just_inside_level_limit, 5.0))
        self.assertTrue(final_entry_gate_met(just_inside_level_limit, 4.9))
        self.assertTrue(final_entry_gate_met(centerline_cross, 45.0))

    def test_break_reference_is_one_g_per_100_kcas(self) -> None:
        self.assertAlmostEqual(break_reference_bank_deg(200.0), 60.0)
        self.assertAlmostEqual(break_reference_bank_deg(300.0), 70.5288, places=3)

    def test_weight_and_on_speed_schedule_matches_embedded_grader(self) -> None:
        self.assertAlmostEqual(estimate_landing_weight_lb(145.0, 11.0), 20_000.0)
        speed = on_speed_cas_kts(32_000.0, 11.0)
        assert speed is not None
        self.assertAlmostEqual(speed, 145.0 * math.sqrt(1.6))
        self.assertAlmostEqual(estimate_landing_weight_lb(speed, 11.0), 32_000.0)
        self.assertAlmostEqual(aerobrake_ideal_nose_down_kts(32_000.0), 113.25, delta=0.1)
        self.assertIsNone(estimate_landing_weight_lb(145.0, 9.0))
        self.assertIsNone(on_speed_cas_kts(50_000.0, 11.0))

    def test_export_contact_requires_a_sustained_on_runway_signature(self) -> None:
        detector = ExportContactDetector(RUNWAY)
        self.assertTrue(
            detector.update(
                sample(0.0, along_m=-10.0, agl_ft=7.0, ias_kts=145.0, gear_down=True)
            )
        )
        self.assertTrue(
            detector.update(
                sample(0.2, along_m=300.0, agl_ft=7.0, ias_kts=145.0, gear_down=True)
            )
        )
        self.assertFalse(
            detector.update(
                sample(0.51, along_m=320.0, agl_ft=7.0, ias_kts=140.0, gear_down=True)
            )
        )


if __name__ == "__main__":
    unittest.main()
