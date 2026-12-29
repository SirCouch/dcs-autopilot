from __future__ import annotations

import copy
import json
import math
import unittest
from dataclasses import FrozenInstanceError, replace

from dcs_ai_pilot.advisory_matrix import MatrixPolicy, compose_decision, rules_decision
from dcs_ai_pilot.approach_facts import build_facts, cloud_state, response_applicability
from dcs_ai_pilot.diagnostic_advisor import diagnostic_questions, parse_diagnostics
from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.landing_policy import LANDING_POLICY_VERSION, final_limits, unstable_final_reason
from dcs_ai_pilot.mission import MissionState, Runway, runway_geometry
from dcs_ai_pilot.models import MPS_TO_KNOTS
from dcs_ai_pilot.simulator import SimState
from dcs_ai_pilot.typesafe_advisor import MODEL

RUNWAY = Runway("Synthetic", "01", 0, 45, 3200, 0, 10, 0)


def row(t: float, *, session: str = "synthetic") -> dict:
    return {
        "time": 1000 + t, "armed": True, "stage": "FINAL",
        "proof": {"session_suffix": session},
        "telemetry": {"model_time_s": t, "aircraft": "F-16C_50", "heading_deg": 0,
                      "bank_deg": 0, "altitude_ft_agl": 400,
                      "altitude_ft_msl": 400 + 10 / 0.3048, "airspeed_kts": 175,
                      "vertical_speed_fpm": 0, "gear_down": True},
        "relative": {"along_nm": -1, "lateral_nm": 0, "lineup_deg": 0, "glidepath_deg": 2.5,
                     "motion": {"runway_track_error_deg": 0, "along_runway_kts": 175,
                                "lateral_right_kts": 0}},
        "target_agl_ft": 400,
        "advisory_context": {
            "profile": "93rd-F16-LT-PG", "policy_version": LANDING_POLICY_VERSION,
            "trainer_phase": "FINAL",
            "runway": {"airbase": "Synthetic", "designator": "01", "heading_deg": 0,
                       "width_m": 45, "length_m": 3200, "threshold_x_m": 0,
                       "threshold_y_m": 10, "threshold_z_m": 0},
            "target": {"airspeed_kts": 175, "source": "codex-mission-profile", "id": "final",
                       "altitude_ft_msl": 400 + 10 / 0.3048, "height_above_threshold_ft": 400},
            "stabilized_reference_kts": 175, "required_gear_down": True,
            "units": {"altitude": "ft", "airspeed": "kt", "angles": "deg"},
            "guard": {"active": False, "reasons": []},
        },
    }


def history(end: float = 1) -> list[dict]:
    return [row(end - 1), row(end - 0.5), row(end)]


def diagnostics(**scores: float) -> dict:
    questions = diagnostic_questions()
    answers = {}
    for dimension in ("alignment", "energy", "descent"):
        score = scores.get(dimension, 0.0)
        probabilities = {"0": 1 - score / 2, "1": 0.0, "2": score / 2}
        answers[f"{dimension}_concern"] = {
            "type": "score", "score": score, "probabilities": probabilities,
            "confidence": 0.9,
            "legend": {str(index): value for index, value in
                       enumerate(questions[f"{dimension}_concern"]["criteria"])},
        }
    return parse_diagnostics(
        {"model": MODEL, "answers": answers,
         "usage": {"input_tokens": 100, "output_tokens": 10}},
        model=MODEL, latency_ms=10,
    ).as_dict()


class FactsTests(unittest.TestCase):
    def test_complete_current_context_produces_computable_evidence(self) -> None:
        facts = build_facts(history())
        self.assertTrue(facts["quality"]["eligible"], facts["quality"])
        self.assertEqual(facts["quality"]["history_duration_s"], 1)
        self.assertEqual(facts["alignment"]["lateral_margin_widths"], 4)
        self.assertEqual(facts["energy"]["upper_margin_kts"], 45)
        self.assertEqual(facts["descent"]["path_error_ft"], 0)
        self.assertAlmostEqual(facts["descent"]["threshold_crossing_s"], 3600 / 175)

    def test_legacy_context_unknown_units_and_nonfinite_measurements_are_unavailable(self) -> None:
        for mutation in ("legacy", "units", "nan", "bool", "gear", "runway", "policy", "profile"):
            rows = history()
            for sample in rows:
                if mutation == "legacy":
                    sample.pop("advisory_context")
                elif mutation == "units":
                    sample["advisory_context"]["units"]["altitude"] = "m"
                elif mutation == "nan":
                    sample["telemetry"]["heading_deg"] = float("nan")
                elif mutation == "bool":
                    sample["telemetry"]["airspeed_kts"] = True
                elif mutation == "gear":
                    sample["telemetry"].pop("gear_down")
                elif mutation == "runway":
                    sample["advisory_context"]["runway"].pop("width_m")
                elif mutation == "policy":
                    sample["advisory_context"]["policy_version"] = "historical-unknown"
                else:
                    sample["advisory_context"]["profile"] = "other-profile"
            with self.subTest(mutation=mutation):
                facts = build_facts(rows)
                self.assertFalse(facts["quality"]["eligible"])
                self.assertEqual(rules_decision(facts)["status"], "UNAVAILABLE")
                if mutation not in {"nan", "bool"}:
                    self.assertFalse(any(facts[key]["evidence_complete"] for key in
                                         ("alignment", "energy", "descent")))

    def test_same_phase_dwell_gaps_resets_sessions_and_future_order(self) -> None:
        for rows in ([], [row(0)], [row(0), row(5)], [row(1), row(0)],
                     [row(0), row(0)], [row(0), row(1, session="new")]):
            with self.subTest(times=[r["time"] for r in rows]):
                self.assertFalse(build_facts(rows)["quality"]["eligible"])
        rows = history()
        rows[-1]["advisory_context"]["trainer_phase"] = "SHORT_FINAL"
        self.assertIn("history_context_changed", build_facts(rows)["quality"]["reasons"])
        rows = [row(-1, session="old")] + history()
        self.assertTrue(build_facts(rows)["quality"]["eligible"])

    def test_crosswind_heading_and_ground_track_remain_distinct(self) -> None:
        rows = history()
        for sample in rows:
            sample["telemetry"]["heading_deg"] = 20
            sample["relative"]["motion"]["runway_track_error_deg"] = -3
        alignment = build_facts(rows)["alignment"]
        self.assertEqual(alignment["heading_error_deg"], 20)
        self.assertEqual(alignment["track_error_deg"], -3)
        self.assertEqual(alignment["heading_margin_deg"], 5)
        self.assertEqual(alignment["track_margin_deg"], 22)
        self.assertEqual(alignment["active_heading_margin_deg"], 22)
        self.assertEqual(alignment["active_alignment_angle_source"], "ground_track")

    def test_crosswind_crab_on_final_matches_controller_policy_without_false_warning(self) -> None:
        rows = history()
        for sample in rows:
            sample["telemetry"]["heading_deg"] = 28
            sample["relative"]["motion"]["runway_track_error_deg"] = -2
        facts = build_facts(rows)
        self.assertEqual(facts["alignment"]["heading_margin_deg"], -3)
        self.assertEqual(facts["alignment"]["active_heading_margin_deg"], 23)
        self.assertTrue(facts["alignment"]["inside_current_limit"])
        self.assertEqual(rules_decision(facts)["status"], "MONITOR")

    def test_turn_band_uses_predicted_rollout_lateral_margin_when_provided(self) -> None:
        rows = history()
        for sample in rows:
            sample["stage"] = "FINAL_TURN"
            sample["advisory_context"]["trainer_phase"] = "FINAL_TURN"
            sample["relative"]["lateral_nm"] = 287.0 / 1852.0
            sample["advisory_context"]["predicted_rollout_lateral_m"] = 90.0
        facts = build_facts(rows)
        self.assertLess(facts["alignment"]["lateral_margin_widths"], 0)
        self.assertAlmostEqual(facts["alignment"]["active_lateral_margin_widths"], 2.0)
        self.assertEqual(facts["alignment"]["active_lateral_source"], "predicted_rollout")
        self.assertTrue(facts["alignment"]["inside_current_limit"])
        self.assertEqual(rules_decision(facts)["status"], "MONITOR")

    def test_legacy_v1_policy_version_is_rejected_after_v2_policy_bump(self) -> None:
        rows = history()
        for sample in rows:
            sample["advisory_context"]["policy_version"] = "f16-stabilized-final-v1"
        facts = build_facts(rows)
        self.assertFalse(facts["quality"]["eligible"])
        self.assertIn("unsupported_policy_version", facts["quality"]["reasons"])
        self.assertEqual(rules_decision(facts)["status"], "UNAVAILABLE")

    def test_circular_heading_does_not_create_a_358_degree_trend(self) -> None:
        rows = history()
        for sample, heading in zip(rows, (359, 0, 1), strict=True):
            sample["telemetry"]["heading_deg"] = heading
        facts = build_facts(rows)
        self.assertEqual(facts["alignment"]["heading_error_deg"], 1)
        self.assertEqual(facts["alignment"]["heading_trend"]["trend"], "steady")

    def test_target_motion_is_separate_from_tracking_error(self) -> None:
        rows = history()
        for sample, speed in zip(rows, (175, 177, 179), strict=True):
            sample["telemetry"]["airspeed_kts"] = speed
            sample["advisory_context"]["target"]["airspeed_kts"] = speed
        energy = build_facts(rows)["energy"]
        self.assertTrue(energy["target_changing"])
        self.assertEqual(energy["error_trend"]["change_per_s"], 0)
        self.assertGreater(energy["target_trend"]["change_per_s"], 0)

    def test_terrain_height_and_runway_height_are_separate(self) -> None:
        rows = history()
        for sample in rows:
            sample["telemetry"]["altitude_ft_agl"] = 250
        descent = build_facts(rows)["descent"]
        self.assertEqual(descent["terrain_agl_ft"], 250)
        self.assertEqual(descent["height_above_threshold_ft"], 400)

    def test_intermediate_oscillation_is_not_hidden_by_equal_endpoints(self) -> None:
        rows = [row(t / 4) for t in range(5)]
        for sample, speed in zip(rows, (175, 185, 175, 185, 175), strict=True):
            sample["telemetry"]["airspeed_kts"] = speed
        facts = build_facts(rows)
        self.assertEqual(facts["energy"]["error_trend"]["trend"], "oscillating")
        self.assertEqual(compose_decision(facts, diagnostics())["status"], "REVIEW")

    def test_cloud_allowlist_preserves_context_and_discards_nested_private_data(self) -> None:
        facts = build_facts(history())
        facts["context"]["private_rationale"] = "SECRET"
        facts["alignment"]["lateral_trend"]["outcome"] = "SECRET"
        facts["axes"] = {"pitch": "SECRET"}
        state = cloud_state(facts)
        self.assertEqual(state["context"]["control_stage"], "FINAL")
        self.assertEqual(state["context"]["policy_version"], LANDING_POLICY_VERSION)
        serialized = json.dumps(state, allow_nan=False)
        for forbidden in ("SECRET", "session_id", "Synthetic", "target_id", "axes", "outcome"):
            self.assertNotIn(forbidden, serialized)

    def test_applicability_checks_freshness_material_evidence_and_context(self) -> None:
        requested = build_facts(history())
        current = build_facts(history(1.2))
        self.assertTrue(response_applicability(requested, current, now=1001.2)["applicable"])
        for mutation in ("bank", "target", "session", "gate", "runway", "disarmed", "trend"):
            candidate = copy.deepcopy(current)
            if mutation == "bank":
                candidate["alignment"]["bank_deg"] = 75
            elif mutation == "target":
                candidate["context"]["target_id"] = "changed"
            elif mutation == "session":
                candidate["provenance"]["session_id"] = "changed"
            elif mutation == "gate":
                candidate["context"]["gate_id"] = "150_to_300_ft"
            elif mutation == "runway":
                candidate["context"]["runway"]["width_m"] = 46
            elif mutation == "disarmed":
                candidate["provenance"]["armed"] = False
            else:
                candidate["energy"]["error_trend"]["trend"] = "diverging"
            with self.subTest(mutation=mutation):
                result = response_applicability(requested, candidate, now=1001.2)
                self.assertFalse(result["applicable"])
        self.assertFalse(response_applicability(requested, current, now=1004)["applicable"])
        self.assertFalse(response_applicability(requested, current, now=999)["applicable"])

    def test_shadow_observations_allow_disarmed_state_but_invalidate_arming_changes(self) -> None:
        requested_rows, current_rows = history(), history(1.2)
        for sample in requested_rows + current_rows:
            sample["armed"] = False
        requested, current = build_facts(requested_rows), build_facts(current_rows)
        self.assertTrue(response_applicability(requested, current, now=1001.2)["applicable"])
        current["provenance"]["armed"] = True
        result = response_applicability(requested, current, now=1001.2)
        self.assertFalse(result["applicable"])
        self.assertIn("arming_state_changed", result["reasons"])

    def test_changed_derived_descent_reference_invalidates_otherwise_similar_evidence(self) -> None:
        requested, current = build_facts(history()), build_facts(history(1.2))
        requested["descent"].update(
            descent_reference_fpm=-600.0, vertical_speed_fpm=-500.0,
            vertical_speed_error_fpm=100.0,
        )
        current["descent"].update(
            target_height_ft=requested["descent"]["target_height_ft"] + 49.0,
            descent_reference_fpm=-2306.63, vertical_speed_fpm=-500.0,
            vertical_speed_error_fpm=1806.63,
        )
        self.assertEqual(rules_decision(requested)["status"], "MONITOR")
        self.assertEqual(rules_decision(current)["status"], "WARN_DESCENT")
        for key in ("path_error_trend", "sink_trend"):
            self.assertEqual(requested["descent"][key], current["descent"][key])
        result = response_applicability(requested, current, now=1001.2)
        self.assertFalse(result["applicable"])
        self.assertIn("descent.descent_reference_fpm_changed_materially", result["reasons"])
        self.assertIn("descent.vertical_speed_error_fpm_changed_materially", result["reasons"])
        self.assertNotIn("descent.target_height_ft_changed_materially", result["reasons"])


class MatrixTests(unittest.TestCase):
    def test_guard_has_priority_over_missing_facts_api_failure_and_reassurance(self) -> None:
        facts = build_facts([])
        facts["guard"] = {"active": True, "reasons": ["aircraft became airborne after touchdown"]}
        result = compose_decision(facts, diagnostics(), failure_reason="API unavailable")
        self.assertEqual(result["status"], "GUARD_ACTIVE")
        self.assertEqual(result["reasons"], facts["guard"]["reasons"])

    def test_partial_or_failed_judgments_cannot_monitor(self) -> None:
        facts = build_facts(history())
        partial = diagnostics()
        partial["scores"].pop("descent")
        for advice, reason in ((None, None), (partial, None), (diagnostics(), "expired")):
            decision = compose_decision(facts, advice, failure_reason=reason)
            self.assertEqual(decision["status"], "UNAVAILABLE")
        facts["descent"]["evidence_complete"] = False
        self.assertEqual(rules_decision(facts)["status"], "UNAVAILABLE")

    def test_finite_fractional_score_and_rounded_distribution_round_trip(self) -> None:
        facts = build_facts(history())
        advice = diagnostics(alignment=1.35, energy=1.0)
        result = compose_decision(facts, advice)
        self.assertEqual(result["status"], "WARN_COMBINED")
        self.assertAlmostEqual(result["levels"]["alignment"], 1.35)
        questions = diagnostic_questions()
        # Exercise the wire parser with sum=.99 and rounded mean=1.34 -> score=1.35.
        answers = {}
        for dimension in ("alignment", "energy", "descent"):
            answers[f"{dimension}_concern"] = {
                "type": "score", "score": 1.35 if dimension == "alignment" else 0,
                "probabilities": {"0": .10, "1": .44, "2": .45}
                if dimension == "alignment" else {"0": 1, "1": 0, "2": 0},
                "confidence": .9,
                "legend": {str(i): text for i, text in
                           enumerate(questions[f"{dimension}_concern"]["criteria"])},
            }
        parsed = parse_diagnostics({"model": MODEL, "answers": answers,
                                    "usage": {"input_tokens": 10, "output_tokens": 2}},
                                   model=MODEL, latency_ms=1).as_dict()
        self.assertNotEqual(compose_decision(facts, parsed)["status"], "UNAVAILABLE")

    def test_low_confidence_retains_severe_concerns_and_multiple_flags(self) -> None:
        advice = diagnostics(alignment=1.8, energy=1.9)
        advice["scores"]["alignment"]["confidence"] = .1
        result = compose_decision(build_facts(history()), advice)
        self.assertEqual(result["status"], "REVIEW")
        self.assertEqual(result["flags"], ["WARN_ALIGNMENT", "WARN_ENERGY"])
        self.assertEqual(result["levels"]["alignment"], 1.8)

    def test_individual_severity_is_not_hidden_by_low_other_scores(self) -> None:
        result = compose_decision(build_facts(history()), diagnostics(energy=1.8))
        self.assertEqual(result["status"], "WARN_ENERGY")
        self.assertEqual(result["flags"], ["WARN_ENERGY"])

    def test_rules_warning_is_never_downgraded_to_review_by_model_reassurance(self) -> None:
        rows = history()
        for sample in rows:
            sample["telemetry"]["airspeed_kts"] = 195
        facts = build_facts(rows)
        self.assertEqual(rules_decision(facts)["status"], "WARN_ENERGY")
        result = compose_decision(facts, diagnostics())
        self.assertEqual(result["status"], "WARN_ENERGY")
        self.assertTrue(result["review_required"])
        self.assertIn("energy.conflicts_with_rules", result["reasons"])
        self.assertIn("WARN_ENERGY", result["flags"])

    def test_policy_is_explicit_frozen_and_rejects_unvalidated_promotion(self) -> None:
        policy = MatrixPolicy()
        self.assertEqual(policy.as_dict()["warning_score"], 1.5)
        with self.assertRaises(FrozenInstanceError):
            policy.minimum_confidence = .1
        with self.assertRaises(ValueError):
            MatrixPolicy(experimental=False)


class LandingPolicyTests(unittest.TestCase):
    def test_exact_gate_boundaries_turn_limits_and_heavy_reference(self) -> None:
        cases = [(150, "FINAL", (1, 10, 15, 185)),
                 (150.001, "FINAL", (2, 15, 20, 200)),
                 (300, "FINAL_TURN", (2, 15, 20, 200)),
                 (300.001, "FINAL_TURN", (4, 35, 55, 220)),
                 (500, "FINAL", (4, 25, 25, 220))]
        for height, phase, expected in cases:
            limits = final_limits(phase, height, 175)
            self.assertEqual((limits.lateral_limit_widths, limits.heading_limit_deg,
                              limits.bank_limit_deg, limits.speed_limit_kts), expected)
        self.assertIsNone(final_limits("FINAL", 500.001, 175))
        self.assertIsNone(final_limits("FLARE", 50, 175))
        self.assertEqual(final_limits("FINAL", 149, 205).speed_limit_kts, 215)
        self.assertEqual(final_limits("FINAL", 149, 500).speed_limit_kts, 220)

    def test_reason_order_and_legacy_missing_heading_bank_fallback(self) -> None:
        inputs = dict(phase="FINAL", agl_ft=150, along_m=-1000, lateral_m=0,
                      runway_width_m=45, heading_error_deg=None, bank_deg=None,
                      ias_kts=None, stabilized_reference_kts=175)
        self.assertIsNone(unstable_final_reason(**inputs))
        inputs.update(lateral_m=90, heading_error_deg=40, bank_deg=50, ias_kts=260)
        self.assertIn("centerline error", unstable_final_reason(**inputs))
        inputs["lateral_m"] = 0
        self.assertIn("heading error", unstable_final_reason(**inputs))
        inputs["heading_error_deg"] = 0
        self.assertIn("bank", unstable_final_reason(**inputs))
        inputs["bank_deg"] = 0
        self.assertIn("IAS", unstable_final_reason(**inputs))
        inputs.update(phase="FINAL_TURN", agl_ft=900, along_m=0, lateral_m=181)
        self.assertIn("missed final intercept", unstable_final_reason(**inputs))

    def test_extracted_policy_matches_executor_and_latches_in_simulator(self) -> None:
        runway = replace(RUNWAY, threshold_y_m=0)
        executor = LandingProfileExecutor(runway)
        state = SimState(altitude_m=400 * .3048, speed_mps=175 / MPS_TO_KNOTS,
                         north_m=-1852, east_m=225, heading_rad=0)
        telemetry = state.telemetry(0)
        geometry = runway_geometry(runway, telemetry)
        expected = unstable_final_reason(
            phase="FINAL", agl_ft=400, along_m=geometry.along_m,
            lateral_m=geometry.lateral_m, runway_width_m=45,
            heading_error_deg=0, bank_deg=0, ias_kts=175, stabilized_reference_kts=175,
        )
        mission = MissionState(1, 1, True, {"phase": "FINAL", "version": "0.3.0"})
        guidance = executor.guidance(telemetry, mission)
        self.assertEqual(guidance.go_around_reason, expected)
        self.assertEqual(guidance.as_dict()["advisory_context"]["guard"]["reasons"], [expected])
        initial = state.altitude_m
        for sequence in range(160):
            state.step(executor.update(state.telemetry(sequence), mission, dt=.05), .05)
        self.assertEqual(executor.last_guidance.control_stage, "GO_AROUND")
        self.assertGreater(state.altitude_m, initial)
        self.assertTrue(math.isfinite(state.altitude_m))


if __name__ == "__main__":
    unittest.main()
