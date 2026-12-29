from __future__ import annotations

import copy
import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch

from dcs_ai_pilot.cli import build_parser, main
from dcs_ai_pilot.diagnostic_advisor import (
    DiagnosticAdvice,
    diagnostic_questions,
    parse_diagnostics,
)
from dcs_ai_pilot.diagnostic_benchmark import benchmark, prepare_cases
from dcs_ai_pilot.diagnostic_watch import watch
from dcs_ai_pilot.landing_policy import LANDING_POLICY_VERSION
from dcs_ai_pilot.typesafe_advisor import MODEL, AdvisorError
from scripts import live_al_dhafra_landing as runner


def complete_row(t: float, session: str = "synthetic-a") -> dict:
    """Explicitly synthetic context, never a reconstruction of a historical flight."""
    return {
        "time": 990 + t, "armed": True, "stage": "FINAL",
        "proof": {"session_suffix": session},
        "telemetry": {
            "model_time_s": t, "aircraft": "F-16C_50", "heading_deg": 0, "bank_deg": 0,
            "altitude_ft_agl": 400, "altitude_ft_msl": 432.8, "airspeed_kts": 175,
            "vertical_speed_fpm": -500, "gear_down": True,
        },
        "relative": {
            "along_nm": -1, "lateral_nm": 0, "lineup_deg": 0, "glidepath_deg": 2.5,
            "motion": {"runway_track_error_deg": 0, "along_runway_kts": 175,
                       "lateral_right_kts": 0},
        },
        "target_agl_ft": 400,
        "advisory_context": {
            "profile": "93rd-F16-LT-PG", "policy_version": LANDING_POLICY_VERSION,
            "trainer_phase": "FINAL",
            "runway": {"airbase": "Synthetic Test", "designator": "01", "heading_deg": 0,
                       "width_m": 45, "length_m": 3200, "threshold_x_m": 0,
                       "threshold_y_m": 10, "threshold_z_m": 0},
            "target": {"airspeed_kts": 175, "source": "codex-mission-profile", "id": "final",
                       "altitude_ft_msl": 432.8, "height_above_threshold_ft": 400},
            "stabilized_reference_kts": 175, "required_gear_down": True,
            "units": {"altitude": "ft", "airspeed": "kt", "angles": "deg"},
            "guard": {"active": False, "reasons": []},
        },
        "outcome": "PRIVATE FUTURE LABEL", "axes": {"pitch": 0.2},
    }


def advice() -> DiagnosticAdvice:
    body = {
        "model": MODEL,
        "answers": {name: {
            "type": "score", "score": 0.0,
            "probabilities": {"0": 1.0, "1": 0.0, "2": 0.0}, "confidence": 1.0,
            "legend": {str(index): value for index, value in enumerate(question["criteria"])},
        } for name, question in diagnostic_questions().items()},
        "usage": {"input_tokens": 50, "output_tokens": 5},
    }
    return parse_diagnostics(body, model=MODEL, latency_ms=10)


def write_trace(path: Path, rows: list[dict]) -> None:
    path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")


class DiagnosticReplayTests(unittest.TestCase):
    def test_default_is_forecast(self) -> None:
        self.assertEqual(build_parser().parse_args(["typesafe", "benchmark"]).mode, "forecast")

    def test_dry_run_preserves_unavailable_legacy_cases_and_freezes_contract(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / "legacy.ndjson"
            rows = [complete_row(t, session) for session in ("a", "b") for t in range(9)]
            for row in rows:
                row.pop("advisory_context")
            write_trace(trace, rows)
            with (
                patch("dcs_ai_pilot.diagnostic_benchmark.DiagnosticAdvisor") as client,
                patch("dcs_ai_pilot.cli.FlightSession") as session,
                redirect_stdout(io.StringIO()),
            ):
                result = main(["typesafe", "benchmark", "--mode", "diagnostics", "--dry-run",
                               "--trace", str(trace), "--output", str(root / "report")])
            self.assertEqual(result, 0)
            client.assert_not_called()
            session.assert_not_called()
            report = json.loads((root / "report/report.json").read_text())
            self.assertEqual(report["metrics"]["api"]["attempted"], 0)
            self.assertGreater(report["metrics"]["all"]["count"], 0)
            self.assertEqual(report["metrics"]["all"]["quality_eligible"], 0)
            self.assertNotIn("MONITOR", report["metrics"]["all"]["jev_matrix_decision_counts"])
            for filename in ("cases.ndjson", "facts.ndjson", "policy.json", "questions.json",
                             "splits.json", "predictions.ndjson"):
                self.assertTrue((root / "report" / filename).is_file())
            self.assertEqual(set(report["artifact_sha256"]), {
                "cases.ndjson", "facts.ndjson", "policy.json", "questions.json", "splits.json",
            })
            with self.assertRaises(FileExistsError):
                benchmark(trace, root / "report", dry_run=True)

    def test_complete_replay_has_usable_rules_and_diagnostics_without_future_leakage(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / "synthetic.ndjson"
            rows = [complete_row(t, session) for session in ("a", "b") for t in range(9)]
            write_trace(trace, rows)
            with patch("dcs_ai_pilot.diagnostic_benchmark.DiagnosticAdvisor") as constructor:
                constructor.return_value.evaluate.return_value = advice()
                report = benchmark(trace, root / "report", interval_s=1)
            self.assertEqual(report["status"], "completed")
            self.assertGreater(report["metrics"]["api"]["successful"], 0)
            self.assertGreater(report["metrics"]["all"]["complete_diagnostic_coverage"], 0)
            self.assertIn("MONITOR", report["metrics"]["all"]["jev_matrix_decision_counts"])
            for call in constructor.return_value.evaluate.call_args_list:
                state = json.dumps(call.args[0])
                for private in ("PRIVATE", "outcome", "axes", "session_id", "trace_line"):
                    self.assertNotIn(private, state)

    def test_resets_of_one_session_stay_in_one_split(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.ndjson"
            write_trace(trace, [complete_row(t, session) for session in ("a", "b", "a")
                                for t in range(9)])
            cases, inventory = prepare_cases(trace, interval_s=1)
            self.assertEqual(inventory["session_groups"], 2)
            self.assertEqual(len({case["split"] for case in cases if case["session_id"] == "a"}), 1)
            segments = {case["segment"] for case in cases if case["session_id"] == "a"}
            self.assertEqual(len(segments), 2)

    def test_authentication_or_three_consecutive_errors_stop_api_requests(self) -> None:
        for error, count in (("HTTP 401", 1), ("HTTP 403", 1), ("timeout", 3)):
            with self.subTest(error=error), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                trace = root / "trace.ndjson"
                write_trace(trace, [complete_row(t) for t in range(12)])
                with patch("dcs_ai_pilot.diagnostic_benchmark.DiagnosticAdvisor") as constructor:
                    constructor.return_value.evaluate.side_effect = AdvisorError(error)
                    report = benchmark(trace, root / "report", interval_s=1)
                self.assertEqual(report["status"], "api_failed")
                self.assertEqual(report["metrics"]["api"]["attempted"], count)
                self.assertEqual(report["metrics"]["api"]["failed"], count)


class DiagnosticObserverTests(unittest.TestCase):
    def observe(self, *, rules_only=False, new_rows=True, mutate=None, error=None,
                duration=4.5, interval=10, stale=False,
                block_second=False) -> tuple[int, list[dict], Mock, Mock]:
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.ndjson"
            output = Path(directory) / "advice.ndjson"
            write_trace(trace, [complete_row(t) for t in (7, 7.5, 8)])
            elapsed = 0.0
            fed = False

            def sleep(_seconds):
                nonlocal elapsed, fed
                elapsed += 0.25
                if not fed and elapsed >= 1 and new_rows:
                    with trace.open("a", encoding="utf-8") as stream:
                        rows = [complete_row(t) for t in (10, 10.5, 11)]
                        if stale:
                            for row in rows:
                                row["time"] -= 10
                        stream.write("".join(json.dumps(row) + "\n" for row in rows))
                    fed = True

            def evaluate(_state):
                nonlocal elapsed
                if block_second and client.evaluate.call_count == 2:
                    records = [json.loads(line) for line in output.read_text().splitlines()]
                    self.assertEqual(records[-1]["event"], "advice_invalidated")
                    self.assertFalse(records[-1]["current"])
                    self.assertIn("replacement_request_pending",
                                  records[-1]["invalidation_reasons"])
                    elapsed += 3
                if mutate is not None:
                    record = complete_row(11.1)
                    mutate(record)
                    with trace.open("a", encoding="utf-8") as stream:
                        stream.write(json.dumps(record) + "\n")
                if error:
                    raise AdvisorError(error)
                return advice()

            client = Mock()
            client.evaluate.side_effect = evaluate
            with (
                patch("dcs_ai_pilot.diagnostic_watch.DiagnosticAdvisor") as constructor,
                patch("dcs_ai_pilot.diagnostic_watch.time.monotonic", side_effect=lambda: elapsed),
                patch("dcs_ai_pilot.diagnostic_watch.time.time",
                      side_effect=lambda: 1000 + elapsed),
                patch("dcs_ai_pilot.diagnostic_watch.time.sleep", side_effect=sleep),
                redirect_stdout(io.StringIO()),
            ):
                result = watch(trace, output, rules_only=rules_only, client=client,
                               duration_s=duration, interval_s=interval)
            records = [json.loads(line) for line in output.read_text().splitlines()]
            return result, records, client, constructor

    def test_rules_only_never_constructs_or_calls_api_and_ignores_old_rows(self) -> None:
        result, records, client, constructor = self.observe(rules_only=True)
        self.assertEqual(result, 0)
        client.evaluate.assert_not_called()
        constructor.assert_not_called()
        self.assertTrue(any(record["event"] == "rules_snapshot" for record in records))
        _, _, client, constructor = self.observe(new_rows=False)
        client.evaluate.assert_not_called()
        constructor.assert_not_called()

    def test_success_is_explicitly_invalidated_when_it_expires_without_a_new_call(self) -> None:
        result, records, client, _ = self.observe()
        self.assertEqual(result, 0)
        client.evaluate.assert_called_once()
        accepted = [row for row in records if row["event"] == "advice"]
        self.assertEqual(len(accepted), 1)
        self.assertTrue(accepted[0]["current"])
        expired = [row for row in records if row["event"] == "advice_invalidated"]
        self.assertEqual(len(expired), 1)
        self.assertFalse(expired[0]["current"])
        self.assertTrue(expired[0]["invalidation_reasons"])
        self.assertNotEqual(expired[0]["decision"]["status"], "MONITOR")
        self.assertEqual(accepted[0]["expires_at_wall_s"], 1003)

    def test_new_blocking_call_revokes_success_before_request_and_has_expiry(self) -> None:
        _, records, client, _ = self.observe(interval=0.25, block_second=True)
        self.assertEqual(client.evaluate.call_count, 2)
        invalidated = [row for row in records if row["event"] == "advice_invalidated"]
        self.assertIn("replacement_request_pending", invalidated[0]["invalidation_reasons"])
        self.assertEqual(invalidated[0]["expires_at_wall_s"], 1003)
        self.assertTrue(any(row["event"] == "discarded_stale_advice" for row in records))

    def test_rules_only_rejects_newly_appended_old_rows_and_expires_without_new_rows(self) -> None:
        for stale in (False, True):
            with self.subTest(stale=stale):
                _, records, client, _ = self.observe(rules_only=True, stale=stale)
                client.evaluate.assert_not_called()
                snapshots = [row for row in records if row["event"] == "rules_snapshot"]
                if stale:
                    self.assertTrue(all(row["decision"]["status"] != "MONITOR"
                                        for row in snapshots))
                else:
                    self.assertTrue(any(row["decision"]["status"] == "MONITOR"
                                        for row in snapshots))
                self.assertEqual(snapshots[-1]["decision"]["status"], "UNAVAILABLE")
                self.assertIn("snapshot_expired_or_time_reset",
                              snapshots[-1]["invalidation_reasons"])

    def test_semantic_change_after_response_discards_advice_and_current_guard_wins(self) -> None:
        def change_target(record):
            record["advisory_context"]["target"]["id"] = "changed-target"

        def activate_guard(record):
            record["advisory_context"]["guard"] = {"active": True, "reasons": ["test_guard"]}

        for mutate in (change_target, activate_guard):
            with self.subTest(mutation=mutate.__name__):
                result, records, client, _ = self.observe(mutate=mutate, duration=2)
                self.assertEqual(result, 0)
                client.evaluate.assert_called_once()
                discarded = [row for row in records if row["event"] == "discarded_stale_advice"]
                self.assertEqual(len(discarded), 1)
                self.assertFalse(discarded[0]["current"])
                self.assertTrue(discarded[0]["invalidation_reasons"])
                if mutate is activate_guard:
                    self.assertEqual(discarded[0]["decision"]["status"], "GUARD_ACTIVE")

    def test_authentication_failure_stops_observer(self) -> None:
        result, records, client, _ = self.observe(error="HTTP 401")
        self.assertEqual(result, 2)
        client.evaluate.assert_called_once()
        self.assertTrue(any(row["event"] == "adviser_error" for row in records))


class DiagnosticRecorderTests(unittest.TestCase):
    def test_trace_preserves_exact_local_advisory_context(self) -> None:
        context = copy.deepcopy(complete_row(10)["advisory_context"])
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.ndjson"
            with (
                patch.object(runner, "TRACE_LOG", trace),
                patch.object(runner.sys, "platform", "linux"),
            ):
                runner.trace_status({"overhead_recovery": {"guidance": {
                    "pattern_guidance": {"advisory_context": context},
                }}})
            record = json.loads(trace.read_text())
            self.assertEqual(record["advisory_context"], context)
