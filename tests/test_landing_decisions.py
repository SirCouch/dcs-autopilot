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

    def test_rules_run_in_table_order_and_are_reported(self) -> None:
        self.assertEqual([rule.rule_id for rule in GO_AROUND_RULES],
                         ["bounce", "upwind_after_final", "long_landing", "unstable_final"])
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
