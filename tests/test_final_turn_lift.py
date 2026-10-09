"""The final turn and downwind follow measured weight, lift, density and wind.

Live 2026-10-06 (Al Dhafra 13, 30,600 lb measured, wind from 160 at 15 m/s at
pattern height): with the measured weight the turn target dropped to the 1-g
on-speed, 179 KCAS; the jet decayed to 192 KCAS, held the 14-14.7-degree AoA
limit at 40-45 degrees bank, sank 2,400 fpm and went around 57 degrees off
heading at 500 ft.
"""

from __future__ import annotations

import math
import unittest
from dataclasses import replace
from unittest import mock

from lift_turn_plant import LiftLimitedTurnPlant, one_g_cas_kts

from dcs_ai_pilot.airframe import AirframeEstimator
from dcs_ai_pilot.f16lt import DOWNWIND_SPACING_NM, final_entry_gate_met, perch_gate_met
from dcs_ai_pilot.landing import (
    FINAL_TURN_LIFT_LIMIT_AOA_DEG,
    LandingProfileExecutor,
)
from dcs_ai_pilot.mission import NM_M, MissionState, Runway, runway_geometry
from dcs_ai_pilot.models import MPS_TO_KNOTS

RUNWAY = Runway(
    airbase="Al Dhafra AFB", designator="13", heading_deg=0.0, width_m=60.0,
    length_m=3_475.8, threshold_x_m=0.0, threshold_y_m=0.0, threshold_z_m=0.0,
)


def mission(phase: str) -> MissionState:
    return MissionState(sequence=1, received_at=1.0, active=True,
                        fields={"phase": phase, "version": "0.3.0"})


def primed(plant: LiftLimitedTurnPlant, traffic_side: str = "left") -> LandingProfileExecutor:
    """A profile that has flown a few seconds of gear-down downwind."""
    profile = LandingProfileExecutor(RUNWAY, traffic_side=traffic_side)
    for sequence in range(40):
        profile.update(plant.telemetry(sequence), mission("DOWNWIND"), dt=0.05)
    return profile


def fly_final_turn(plant: LiftLimitedTurnPlant, profile: LandingProfileExecutor) -> dict:
    phase, outcome = "FINAL_TURN", {"go_around": None, "final_agl_ft": None}
    for sequence in range(40, 40 + 1_400):
        command = profile.update(plant.telemetry(sequence), mission(phase), dt=0.05)
        if profile.last_guidance.go_around_reason:
            outcome["go_around"] = profile.last_guidance.go_around_reason
            break
        plant.step(command, 0.05)
        geometry = runway_geometry(RUNWAY, plant.telemetry(sequence))
        if phase == "FINAL_TURN" and final_entry_gate_met(geometry, math.degrees(plant.bank)):
            phase = "FINAL"
            outcome["final_agl_ft"] = plant.height_m / 0.3048
            outcome["final_lateral_m"] = geometry.lateral_m
            break
    outcome["maximum_aoa_deg"] = plant.maximum_aoa_deg
    return outcome


def live_entry() -> LiftLimitedTurnPlant:
    """The 2026-10-06 FINAL_TURN start, rotated to runway heading 000."""
    return LiftLimitedTurnPlant(
        weight_lb=30_600.0, along_m=-3_472.0, lateral_m=-2_674.0, heading_deg=168.5,
        agl_ft=1_277.0, ias_kts=203.0, wind_north_mps=-12.5, wind_east_mps=-7.76,
        vertical_speed_fpm=500.0,
    )


class LiftCalibrationTests(unittest.TestCase):
    def test_estimator_learns_the_measured_lift_ratio(self) -> None:
        plant = LiftLimitedTurnPlant(
            weight_lb=30_600.0, along_m=0.0, lateral_m=-2_500.0, heading_deg=180.0,
            agl_ft=1_300.0, ias_kts=205.0,
        )
        estimator = AirframeEstimator()
        for sequence in range(200):
            estimator.update(plant.telemetry(sequence))
            plant.time_s += 0.05
        self.assertAlmostEqual(estimator.lift_ratio, 1.045, delta=0.005)
        self.assertAlmostEqual(
            estimator.one_g_cas_kts(30_600.0, 13.0), one_g_cas_kts(30_600.0, 13.0), delta=1.0,
        )

    def test_unknown_weight_learns_nothing(self) -> None:
        plant = LiftLimitedTurnPlant(
            weight_lb=30_600.0, along_m=0.0, lateral_m=-2_500.0, heading_deg=180.0,
            agl_ft=1_300.0, ias_kts=205.0, report_weight=False,
        )
        estimator = AirframeEstimator()
        estimator.update(plant.telemetry(0))
        self.assertIsNone(estimator.lift_ratio)


class MeasuredTurnTests(unittest.TestCase):
    def test_spacing_grows_with_weight_and_follows_crosswind_drift(self) -> None:
        def spacing_nm(weight_lb: float, wind_east_mps: float = 0.0, side: str = "left") -> float:
            plant = LiftLimitedTurnPlant(
                weight_lb=weight_lb, along_m=0.0, lateral_m=-2_500.0, heading_deg=180.0,
                agl_ft=1_300.0, ias_kts=205.0, wind_east_mps=wind_east_mps,
            )
            return primed(plant, side)._downwind_spacing_m() / NM_M

        self.assertAlmostEqual(spacing_nm(22_000.0), DOWNWIND_SPACING_NM)
        heavy = spacing_nm(30_600.0)
        self.assertGreater(heavy, 1.3)
        self.assertLess(heavy, 1.5)
        # Left traffic: a wind toward the west carries the jet away from the
        # runway during the turn, so it needs less spacing; toward the east more.
        self.assertLess(spacing_nm(30_600.0, wind_east_mps=-7.76), heavy - 0.1)
        self.assertGreater(spacing_nm(30_600.0, wind_east_mps=7.76), heavy + 0.1)
        # Right traffic mirrors it.
        self.assertGreater(spacing_nm(30_600.0, wind_east_mps=-7.76, side="right"), heavy + 0.1)

    def test_bank_cap_and_turn_speed_follow_weight(self) -> None:
        plant = live_entry()
        profile = primed(plant)
        telemetry = plant.telemetry(40)
        # At 203 KCAS the 30,600-lb jet holds 1.35 g at the AoA limit: 42 degrees.
        cap = profile._turn_lift_bank_limit_deg(telemetry)
        expected_load = (203.0 / one_g_cas_kts(30_600.0, FINAL_TURN_LIFT_LIMIT_AOA_DEG)) ** 2
        self.assertAlmostEqual(cap, math.degrees(math.acos(1.0 / expected_load)), delta=1.5)
        # The turn flies near the speed that worked live (205-211 KCAS), not
        # the 179-KCAS 1-g on-speed, and tapers to the final target.
        entry = profile._final_turn_speed_kts(179.6, 180.0)
        self.assertGreater(entry, 205.0)
        self.assertLess(entry, 216.0)
        self.assertAlmostEqual(profile._final_turn_speed_kts(179.6, 30.0), 179.6)

    def test_heavy_jet_designs_its_turn_at_a_lower_aoa(self) -> None:
        def design(weight_lb: float) -> float:
            plant = LiftLimitedTurnPlant(
                weight_lb=weight_lb, along_m=0.0, lateral_m=-2_500.0, heading_deg=180.0,
                agl_ft=1_300.0, ias_kts=205.0,
            )
            return primed(plant)._final_turn_design_aoa_deg()

        self.assertEqual(design(30_600.0), 12.5)
        self.assertAlmostEqual(design(33_000.0), 11.75, delta=0.05)
        self.assertEqual(design(36_000.0), 11.0)

    def test_grader_weight_alone_keeps_the_flown_law(self) -> None:
        plant = LiftLimitedTurnPlant(
            weight_lb=30_600.0, along_m=0.0, lateral_m=-2_500.0, heading_deg=180.0,
            agl_ft=1_300.0, ias_kts=205.0, report_weight=False,
        )
        profile = primed(plant)
        self.assertIsNone(profile._turn_lift_bank_limit_deg(plant.telemetry(40)))
        self.assertEqual(profile._downwind_spacing_m(), DOWNWIND_SPACING_NM * NM_M)
        self.assertEqual(profile._final_turn_speed_kts(180.0, 180.0), 180.0)

    def test_heavy_break_bank_follows_lift_as_the_jet_slows(self) -> None:
        """Live 2026-10-08, 35,000 lb: 56 degrees at 228 KCAS sank 2,200 fpm."""
        def break_bank(ias_kts: float) -> float:
            plant = LiftLimitedTurnPlant(
                weight_lb=35_000.0, along_m=2_400.0, lateral_m=-1_000.0, heading_deg=60.0,
                agl_ft=1_300.0, ias_kts=ias_kts, bank_deg=-56.0,
            )
            profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
            for sequence in range(10):
                profile.airframe.update(plant.telemetry(sequence))
                plant.time_s += 0.05
            return profile._break_bank_limit(plant.telemetry(10))

        # Fast: the reference bank stands; slow and heavy: what the wing holds.
        self.assertGreater(break_bank(330.0), 65.0)
        slow = break_bank(228.0)
        self.assertLess(slow, 52.0)
        self.assertGreater(slow, 40.0)

    def test_live_windy_heavy_final_turn_now_captures(self) -> None:
        outcome = fly_final_turn(live_entry(), primed(live_entry()))
        self.assertIsNone(outcome["go_around"])
        self.assertGreater(outcome["final_agl_ft"], 300.0)
        self.assertLess(abs(outcome["final_lateral_m"]), 2.0 * RUNWAY.width_m)

    def test_live_failure_reproduces_without_the_lift_law(self) -> None:
        with mock.patch.object(
            LandingProfileExecutor, "_measured_one_g_cas_kts", lambda self, aoa: None,
        ):
            # Thrust for height at the AoA limit alone already saves the turn,
            # even with the weight unknown.
            rescued = fly_final_turn(live_entry(), primed(live_entry()))
            with mock.patch.object(
                LandingProfileExecutor, "_final_turn_energy_speed_kts",
                lambda self, telemetry, speed_kts, target_agl_ft: speed_kts,
            ):
                outcome = fly_final_turn(live_entry(), primed(live_entry()))
        self.assertIn("heading error", outcome["go_around"] or "")
        self.assertGreater(outcome["maximum_aoa_deg"], 14.0)
        self.assertIsNone(rescued["go_around"])
        self.assertGreater(rescued["final_agl_ft"], 300.0)



def learned_right_traffic(weight_lb: float, lateral_m: float, along_m: float = -1_141.0,
                          heading_deg: float = 172.1) -> tuple[LiftLimitedTurnPlant,
                                                               LandingProfileExecutor]:
    """Live 2026-10-08 19:13 slot 2 at DOWNWIND entry, rotated to runway 000.

    Right traffic, wind toward 340 at 14.9 m/s (here -12.6 north, -7.9 east):
    it pushes the jet toward the runway during the break and the final turn.
    Lift is learned on a gear-down leg first, as live.
    """
    profile = LandingProfileExecutor(RUNWAY, traffic_side="right")
    calibration = LiftLimitedTurnPlant(
        weight_lb=weight_lb, along_m=0.0, lateral_m=3_000.0, heading_deg=180.0,
        agl_ft=1_300.0, ias_kts=205.0, wind_north_mps=-12.6, wind_east_mps=-7.9,
    )
    for sequence in range(200):
        profile.airframe.update(calibration.telemetry(sequence))
        calibration.time_s += 0.05
    plant = LiftLimitedTurnPlant(
        weight_lb=weight_lb, along_m=along_m, lateral_m=lateral_m, heading_deg=heading_deg,
        agl_ft=1_313.0, ias_kts=229.0, wind_north_mps=-12.6, wind_east_mps=-7.9,
        vertical_speed_fpm=363.0,
    )
    plant.time_s = calibration.time_s
    profile._break_committed = True
    profile._break_rollout_complete = True
    return plant, profile


class HeavyRightTrafficTests(unittest.TestCase):
    """Live 2026-10-08, 34,800 lb, right traffic: the break came out 600 m
    inside the downwind schedule, the turn needed more lift than the wing had
    at the 230-kt cap, and the jet sank 300 ft below the turn schedule."""

    def test_capped_heavy_design_turn_banks_less(self) -> None:
        _plant, heavy = learned_right_traffic(34_830.0, 2_906.0)
        speed, bank = heavy._final_turn_design()
        self.assertEqual(speed, 230.0)
        self.assertAlmostEqual(bank, 41.2, delta=1.0)
        _plant, normal = learned_right_traffic(30_600.0, 2_906.0)
        self.assertEqual(normal._final_turn_design()[1], 45.0)

    def test_short_downwind_extends_instead_of_turning(self) -> None:
        plant, profile = learned_right_traffic(34_830.0, 2_906.0)
        spacing = profile._downwind_spacing_m()
        for short_m, stage in ((600.0, "DOWNWIND_CAPTURE"), (100.0, "FINAL_TURN")):
            with self.subTest(short_m=short_m):
                plant, profile = learned_right_traffic(
                    34_830.0, spacing - short_m, along_m=-(spacing - short_m), heading_deg=180.0,
                )
                guidance = profile.guidance(plant.telemetry(200), mission("FINAL_TURN"))
                self.assertEqual(guidance.control_stage, stage)

    def test_downwind_establishes_at_the_capped_target_speed(self) -> None:
        """Live 2026-10-08: 230.4-230.5 kt against a fixed 230-kt gate, never."""
        plant, profile = learned_right_traffic(34_830.0, 2_906.0)
        spacing = profile._downwind_spacing_m()
        plant, profile = learned_right_traffic(
            34_830.0, spacing, along_m=-(spacing + 400.0), heading_deg=180.0,
        )
        sample = replace(plant.telemetry(200), ias_mps=230.5 / MPS_TO_KNOTS)
        self.assertTrue(profile._downwind_capture_ready(sample, runway_geometry(RUNWAY, sample)))

    def test_extension_is_bounded(self) -> None:
        plant, profile = learned_right_traffic(34_830.0, 2_906.0)
        spacing = profile._downwind_spacing_m()
        short = spacing - 600.0
        for past_perch_nm, ready in ((1.0, False), (2.5, True)):
            with self.subTest(past_perch_nm=past_perch_nm):
                plant, profile = learned_right_traffic(
                    34_830.0, short, along_m=-(short + past_perch_nm * NM_M), heading_deg=180.0,
                )
                sample = plant.telemetry(200)
                self.assertEqual(
                    profile._downwind_capture_ready(sample, runway_geometry(RUNWAY, sample)),
                    ready,
                )

    def test_live_heavy_right_traffic_pattern_reaches_final(self) -> None:
        plant, profile = learned_right_traffic(34_830.0, 2_906.0)
        phase, final_state = "DOWNWIND", None
        for sequence in range(200, 3_200):
            command = profile.update(plant.telemetry(sequence), mission(phase), dt=0.05)
            self.assertIsNone(profile.last_guidance.go_around_reason)
            plant.step(command, 0.05)
            geometry = runway_geometry(RUNWAY, plant.telemetry(sequence))
            if phase == "DOWNWIND" and perch_gate_met(geometry):
                phase = "FINAL_TURN"
            elif phase == "FINAL_TURN" and final_entry_gate_met(
                geometry, math.degrees(plant.bank),
            ):
                final_state = (plant.height_m / 0.3048, geometry.lateral_m)
                break
        assert final_state is not None
        self.assertGreater(final_state[0], 450.0)
        self.assertLess(abs(final_state[1]), 120.0)


if __name__ == "__main__":
    unittest.main()
