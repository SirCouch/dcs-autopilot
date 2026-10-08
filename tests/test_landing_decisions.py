"""One test per go-around rule, rule order, and the trainer-optional mirror."""

from __future__ import annotations

import unittest

from dcs_ai_pilot.f16lt import F16LTPhaseTracker
from dcs_ai_pilot.landing_decisions import (
    GO_AROUND_RULES,
    LandingFacts,
    go_around_decision,
    rules_summary,
)
from dcs_ai_pilot.mission import Runway


def facts(phase: str, **changes: object) -> LandingFacts:
    values: dict[str, object] = dict(
        phase=phase, radar_agl_ft=0.0, approach_reached_final=False, unstable_final_reason=None,
    )
    values.update(changes)
    return LandingFacts(**values)  # type: ignore[arg-type]


class GoAroundRuleTests(unittest.TestCase):
    def test_bounce_after_touchdown(self) -> None:
        self.assertIsNone(go_around_decision(facts("ROLLOUT", radar_agl_ft=15.0)))
        self.assertEqual(go_around_decision(facts("TOUCHDOWN", radar_agl_ft=25.0)),
                         ("bounce", "aircraft became airborne after touchdown"))
        # Height in flight is not a bounce.
        self.assertIsNone(go_around_decision(facts("FINAL", radar_agl_ft=500.0)))

    def test_upwind_after_reaching_final_ends_the_pass(self) -> None:
        self.assertIsNone(go_around_decision(facts("UPWIND")))
        self.assertEqual(go_around_decision(facts("UPWIND", approach_reached_final=True))[0],
                         "upwind_after_final")

    def test_unstable_final_applies_only_in_approach_phases(self) -> None:
        reason = "lateral error exceeded 1 runway width below 150 ft"
        for phase in ("PERCH", "FINAL_TURN", "FINAL", "SHORT_FINAL"):
            with self.subTest(phase=phase):
                self.assertEqual(
                    go_around_decision(facts(phase, unstable_final_reason=reason)),
                    ("unstable_final", reason),
                )
        self.assertIsNone(go_around_decision(facts("DOWNWIND", unstable_final_reason=reason)))

    def test_long_landing_goes_around_only_while_airborne_short_of_stopping_room(self) -> None:
        self.assertIsNone(go_around_decision(facts(
            "SHORT_FINAL", remaining_runway_m=2_000.0, stopping_distance_m=1_800.0)))
        rule, reason = go_around_decision(facts(
            "SHORT_FINAL", remaining_runway_m=1_500.0, stopping_distance_m=1_800.0))
        self.assertEqual(rule, "long_landing")
        self.assertIn("1500 m of runway left", reason)
        # Before the threshold there is no remaining-runway fact; on the
        # ground the jet is committed to stopping, so the rule does not apply.
        self.assertIsNone(go_around_decision(facts("FINAL", stopping_distance_m=1_800.0)))
        self.assertIsNone(go_around_decision(facts(
            "ROLLOUT", remaining_runway_m=500.0, stopping_distance_m=1_800.0)))

    def test_undershoot_goes_around_below_the_threshold_angle_floor(self) -> None:
        # 2026-10-06 run 3, which touched down 1.2 km short: 296 ft at 1.65
        # degrees, 140 ft at 1.11 degrees.
        # Its path (-900 fpm at 164 kt) met the runway level 974 m short.
        rule, reason = go_around_decision(facts(
            "FINAL", height_above_runway_ft=296.0, threshold_glidepath_deg=1.65,
            predicted_touchdown_along_m=-974.0))
        self.assertEqual(rule, "undershoot")
        self.assertIn("1.75-degree floor", reason)
        self.assertEqual(go_around_decision(facts(
            "SHORT_FINAL", height_above_runway_ft=140.0, threshold_glidepath_deg=1.11))[0],
            "undershoot")
        # The lowest samples of the live landings pass.
        for height, angle in ((450.0, 2.29), (200.0, 2.19), (90.0, 1.85)):
            with self.subTest(height=height):
                self.assertIsNone(go_around_decision(facts(
                    "FINAL", height_above_runway_ft=height, threshold_glidepath_deg=angle)))
        # Above 150 ft a path that still reaches the runway is a correction:
        # 2026-10-08 run 21 at 300 ft, 1.71 degrees, touching down 30 m past.
        self.assertIsNone(go_around_decision(facts(
            "FINAL", height_above_runway_ft=300.0, threshold_glidepath_deg=1.71,
            predicted_touchdown_along_m=30.0)))
        # Heading 1 km short (run 10) still goes around; below 150 ft the floor
        # decides whatever the path.
        self.assertEqual(go_around_decision(facts(
            "FINAL", height_above_runway_ft=300.0, threshold_glidepath_deg=1.59,
            predicted_touchdown_along_m=-1_010.0))[0], "undershoot")
        self.assertEqual(go_around_decision(facts(
            "SHORT_FINAL", height_above_runway_ft=92.0, threshold_glidepath_deg=1.49,
            predicted_touchdown_along_m=200.0))[0], "undershoot")
        # Not in the turn, the flare (below 50 ft), above 500 ft, or without facts.
        self.assertIsNone(go_around_decision(facts(
            "SHORT_FINAL", height_above_runway_ft=40.0, threshold_glidepath_deg=1.0)))
        self.assertIsNone(go_around_decision(facts(
            "FINAL_TURN", height_above_runway_ft=296.0, threshold_glidepath_deg=1.0)))
        self.assertIsNone(go_around_decision(facts(
            "FINAL", height_above_runway_ft=600.0, threshold_glidepath_deg=1.0)))
        self.assertIsNone(go_around_decision(facts("FINAL", threshold_glidepath_deg=1.0)))

    def test_rules_run_in_table_order_and_are_reported(self) -> None:
        self.assertEqual([rule.rule_id for rule in GO_AROUND_RULES],
                         ["bounce", "upwind_after_final", "long_landing", "undershoot",
                          "unstable_final"])
        summary = rules_summary()
        self.assertEqual(len(summary), len(GO_AROUND_RULES))
        self.assertTrue(all(row["condition"] for row in summary))


class TrainerOptionalMirrorTests(unittest.TestCase):
    def test_mirror_adopts_live_phase_and_ignores_unknown_names(self) -> None:
        tracker = F16LTPhaseTracker(Runway("Any", "09", 90.0, 45.0, 3000.0, 0.0, 10.0, 0.0))
        tracker.synchronize("DOWNWIND", 12.0)
        self.assertEqual(tracker.phase, "DOWNWIND")
        self.assertIsNotNone(tracker.last_transition)
        tracker.synchronize("NOT_A_PHASE", 13.0)
        self.assertEqual(tracker.phase, "DOWNWIND")


if __name__ == "__main__":
    unittest.main()
