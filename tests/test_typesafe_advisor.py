from __future__ import annotations

import copy
import io
import json
import tempfile
import unittest
import urllib.error
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch

from dcs_ai_pilot.advisor_benchmark import benchmark, make_cases, metrics, read_flights
from dcs_ai_pilot.advisor_watch import advice_is_current, watch
from dcs_ai_pilot.cli import main
from dcs_ai_pilot.typesafe_advisor import (
    CONCERNS,
    ENDPOINT,
    MODEL,
    AdvisorError,
    TypeSafeAdvisor,
    flight_state,
    parse_advice,
)


def row(t: float, suffix: str = "flight-a", stage: str = "FINAL_TURN") -> dict:
    return {
        "time": 1000.0 + t, "armed": True, "stage": stage,
        "proof": {"session_suffix": suffix}, "_trace_line": int(t) + 1,
        "telemetry": {"model_time_s": t, "aircraft": "F-16C_50", "altitude_ft_agl": 600 - t,
                      "airspeed_kts": 200, "vertical_speed_fpm": -600, "pitch_deg": 5,
                      "bank_deg": 20, "aoa_deg": 10, "ground_speed_kts": 203, "gear_down": True},
        "target": {"airspeed_kts": 190, "rationale": "PRIVATE RATIONALE"},
        "target_agl_ft": 500, "relative": {"along_nm": -2, "lateral_nm": 0.1,
                                          "motion": {"runway_track_error_deg": 20}},
        "axes": {"pitch": 0.2}, "outcome": "PRIVATE FUTURE LABEL",
    }


def response() -> dict:
    return {
        "model": MODEL,
        "answers": {
            "go_around_soon": {"type": "noul", "noul": 0.8},
            "main_concern": {
                "type": "choice", "choice": "alignment", "confidence": 1.0,
                "probabilities": {name: float(name == "alignment") for name in CONCERNS},
            },
        },
        "usage": {"input_tokens": 1000, "output_tokens": 40},
    }


def flights() -> dict:
    return {
        "flight-a-001": [row(t, stage="GO_AROUND" if t >= 25 else "FINAL_TURN") for t in range(41)],
        "flight-b-002": [row(t, "flight-b", "STOPPED" if t == 40 else "FINAL") for t in range(41)],
    }


class TypeSafeContractTests(unittest.TestCase):
    def test_state_excludes_ids_axes_outcomes_and_future_samples(self) -> None:
        history = [row(t) for t in range(6)]
        state = flight_state(history)
        encoded = json.dumps(state)
        for private in ("PRIVATE", "flight-a", "axes", "outcome", "rationale"):
            self.assertNotIn(private, encoded)
        self.assertEqual(state["trends"]["altitude_ft_agl_change_per_s"], -1)
        self.assertEqual(state["guidance"]["airspeed_error_kts"], 10)
        self.assertEqual(state["history_duration_s"], 5)
        for invalid in ([row(6), row(5)], [row(5), row(5)], [row(4, "other"), row(5)]):
            with self.subTest(invalid=invalid), self.assertRaises(AdvisorError):
                flight_state(invalid)

    def test_nonfinite_and_missing_measurements_are_explicit(self) -> None:
        record = row(5)
        record["telemetry"]["bank_deg"] = float("nan")
        state = flight_state([record])
        self.assertIsNone(state["current"]["bank_deg"])
        self.assertIn("bank_deg", state["missing_fields"])
        json.dumps(state, allow_nan=False)

    def test_invalid_response_cannot_become_advice(self) -> None:
        advice = parse_advice(response(), model=MODEL, latency_ms=50)
        self.assertEqual(advice.go_around_probability, 0.8)
        corrupt = []
        for value in (True, float("nan"), float("inf"), -0.1, 1.1, "0.8"):
            body = response()
            body["answers"]["go_around_soon"]["noul"] = value
            corrupt.append(body)
        body = response()
        body["model"] = "jev-latest"
        corrupt.append(body)
        body = response()
        body["answers"]["main_concern"]["probabilities"]["alignment"] = 0.4
        corrupt.append(body)
        body = response()
        body["answers"]["main_concern"]["choice"] = "arm"
        corrupt.append(body)
        body = response()
        body["usage"]["input_tokens"] = True
        corrupt.append(body)
        for body in corrupt + [{}, None, []]:
            with self.subTest(body=body), self.assertRaises(AdvisorError):
                parse_advice(body, model=MODEL, latency_ms=1)

    def test_http_contract_and_no_credential_in_result(self) -> None:
        client = TypeSafeAdvisor(api_key="test-secret")
        client._opener = Mock()
        client._opener.open.return_value = io.BytesIO(json.dumps(response()).encode())
        result = client.evaluate(flight_state([row(5)]))
        request = client._opener.open.call_args.args[0]
        self.assertEqual(request.full_url, ENDPOINT)
        self.assertEqual(request.get_method(), "POST")
        self.assertEqual(request.get_header("Authorization"), "Bearer test-secret")
        payload = json.loads(request.data)
        self.assertEqual(set(payload), {"state", "model", "questions"})
        self.assertEqual(payload["model"], MODEL)
        self.assertNotIn("test-secret", json.dumps(result.as_dict()))

    def test_no_retries_and_error_body_is_never_exposed(self) -> None:
        client = TypeSafeAdvisor(api_key="test-secret")
        client._opener = Mock()
        client._opener.open.side_effect = urllib.error.HTTPError(
            ENDPOINT, 401, "test-secret", {}, io.BytesIO(b"test-secret"),
        )
        with self.assertRaisesRegex(AdvisorError, "HTTP 401") as caught:
            client.evaluate(flight_state([row(5)]))
        self.assertNotIn("test-secret", str(caught.exception))
        client._opener.open.assert_called_once()

    def test_model_aliases_and_missing_keys_are_rejected(self) -> None:
        with self.assertRaises(AdvisorError):
            TypeSafeAdvisor(api_key="")
        for model in ("jev-latest", "jev-preview", "jev-invalid", "jev-1.13", "arbitrary"):
            with self.subTest(model=model), self.assertRaises(AdvisorError):
                TypeSafeAdvisor(api_key="test-secret", model=model)

    def test_diagnostic_advisor_uses_composition_rather_than_lsp_breaking_subclass(self) -> None:
        from dcs_ai_pilot.diagnostic_advisor import DiagnosticAdvisor

        self.assertFalse(issubclass(DiagnosticAdvisor, TypeSafeAdvisor))


class ReplayTests(unittest.TestCase):
    def test_labels_use_future_events_and_splits_keep_sessions_together(self) -> None:
        source = flights()
        source["flight-a-003"] = [row(t, stage="FINAL") for t in range(41)]
        cases, inventory = make_cases(source)
        self.assertEqual(inventory["eligible_sessions"], 2)
        self.assertTrue(any(case["label"] for case in cases))
        self.assertTrue(any(not case["label"] for case in cases))
        for case in cases:
            if case["flight"] == "flight-a-001":
                self.assertLess(case["model_time_s"], 25)
                self.assertEqual(case["label"], 0 < 25 - case["model_time_s"] <= 10)
            self.assertNotIn("GO_AROUND", json.dumps(case["state"]))
        splits = {case["split"] for case in cases if case["flight"].startswith("flight-a-")}
        self.assertEqual(len(splits), 1)

    def test_censored_negative_windows_excluded_but_observed_events_retained(self) -> None:
        source = flights()
        source["flight-b-002"] = source["flight-b-002"][:21]
        source["flight-a-001"] = source["flight-a-001"][:26]
        cases, _ = make_cases(source, interval_s=1)
        negatives = [case for case in cases if case["flight"] == "flight-b-002"]
        self.assertTrue(negatives)
        self.assertTrue(all(case["model_time_s"] <= 10 for case in negatives))
        self.assertTrue(any(case["label"] and case["model_time_s"] > 20 for case in cases))

    def test_time_reset_and_gap_start_new_segments(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.ndjson"
            trace.write_text("".join(json.dumps(row(t)) + "\n" for t in (1, 2, 1, 2, 10)))
            self.assertEqual(len(read_flights(trace)), 3)

    def test_metrics_have_known_values_and_handle_single_class(self) -> None:
        result = metrics([(True, 0.9), (False, 0.8), (False, 0.1), (True, 0.2)])
        self.assertEqual([result[k] for k in ("tp", "fp", "tn", "fn")], [1, 1, 1, 1])
        self.assertAlmostEqual(result["brier"], 0.325)
        self.assertAlmostEqual(result["auroc"], 0.75)
        self.assertIsNone(metrics([(False, 0.0)])["auroc"])
        self.assertEqual(metrics([]), {"count": 0})

    def test_dry_run_has_no_api_or_flight_control_side_effects(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / "trace.ndjson"
            trace.write_text(
                "".join(json.dumps(r) + "\n" for rows in flights().values() for r in rows)
            )
            with (
                patch("dcs_ai_pilot.advisor_benchmark.TypeSafeAdvisor") as client,
                patch("dcs_ai_pilot.cli.FlightSession") as session,
                redirect_stdout(io.StringIO()),
            ):
                result = main(["typesafe", "benchmark", "--dry-run", "--trace", str(trace),
                               "--output", str(root / "report")])
            self.assertEqual(result, 0)
            client.assert_not_called()
            session.assert_not_called()
            report = json.loads((root / "report/report.json").read_text())
            self.assertEqual(report["status"], "offline_baselines_only")
            self.assertEqual(report["metrics"]["api"]["attempted"], 0)
            self.assertEqual(report["metrics"]["jev"]["all"]["count"], 0)
            self.assertTrue((root / "report/cases.ndjson").exists())

    def test_api_benchmark_never_transmits_labels_and_preserves_failures(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / "trace.ndjson"
            trace.write_text(
                "".join(json.dumps(r) + "\n" for rows in flights().values() for r in rows)
            )
            with patch("dcs_ai_pilot.advisor_benchmark.TypeSafeAdvisor") as constructor:
                client = constructor.return_value
                client.evaluate.side_effect = [
                    parse_advice(response(), model=MODEL, latency_ms=42),
                    AdvisorError("TypeSafe HTTP 401; no retry of stale telemetry"),
                ]
                with redirect_stdout(io.StringIO()):
                    report = benchmark(trace, root / "run")
            self.assertEqual(report["status"], "api_failed")
            self.assertEqual(report["metrics"]["api"]["attempted"], 2)
            self.assertEqual(report["metrics"]["api"]["successful"], 1)
            for call in client.evaluate.call_args_list:
                self.assertNotIn("label", call.args[0])
                self.assertNotIn("seconds_until_event", call.args[0])


class ObserverFreshnessTests(unittest.TestCase):
    def test_observer_follows_new_rows_and_rechecks_feed_after_api(self) -> None:
        for phase, expected_current in (("FINAL_TURN", True), ("GO_AROUND", False)):
            with self.subTest(phase=phase), tempfile.TemporaryDirectory() as directory:
                trace = Path(directory) / "trace.ndjson"
                output = Path(directory) / "advice.ndjson"
                trace.write_text(json.dumps(row(0)) + "\n", encoding="utf-8")
                appended = False

                def feed(_delay: float, target: Path = trace) -> None:
                    nonlocal appended
                    if not appended:
                        with target.open("a", encoding="utf-8") as stream:
                            stream.write(json.dumps(row(5)) + "\n")
                        appended = True

                def evaluate(_state: dict, target: Path = trace, next_stage: str = phase):
                    with target.open("a", encoding="utf-8") as stream:
                        stream.write(json.dumps(row(6, stage=next_stage)) + "\n")
                    return parse_advice(response(), model=MODEL, latency_ms=50)

                client = Mock()
                client.evaluate.side_effect = evaluate
                with (
                    patch("dcs_ai_pilot.advisor_watch.time.monotonic",
                          side_effect=[0, 0.1, 0.1, 0.2, 0.2, 2]),
                    patch("dcs_ai_pilot.advisor_watch.time.time", return_value=1006.1),
                    patch("dcs_ai_pilot.advisor_watch.time.sleep", side_effect=feed),
                    redirect_stdout(io.StringIO()),
                ):
                    self.assertEqual(watch(trace, output, client=client, duration_s=1), 0)
                client.evaluate.assert_called_once_with(flight_state([row(5)]))
                records = [json.loads(line) for line in output.read_text().splitlines()]
                self.assertEqual(len(records), 1)
                self.assertEqual(records[0]["current"], expected_current)
                event = "advice" if expected_current else "discarded_stale_advice"
                self.assertEqual(records[0]["event"], event)

    def test_expiry_phase_reset_and_session_are_checked_after_response(self) -> None:
        requested, latest = row(5), row(6)
        self.assertTrue(advice_is_current(requested, latest, now=1006.1, max_age_s=2))
        stale = [row(4), row(6, "different"), row(6, stage="GO_AROUND")]
        disarmed = copy.deepcopy(latest)
        disarmed["armed"] = False
        stale.append(disarmed)
        for current in stale:
            with self.subTest(current=current):
                self.assertFalse(advice_is_current(requested, current, now=1006.1, max_age_s=2))
        self.assertFalse(advice_is_current(requested, latest, now=1008, max_age_s=2))
