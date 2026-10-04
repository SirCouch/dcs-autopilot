from __future__ import annotations

import http.client
import io
import json
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest.mock import Mock

from dcs_ai_pilot.diagnostic_advisor import (
    DIMENSIONS,
    MAX_REQUEST_BYTES,
    MAX_RESPONSE_BYTES,
    DiagnosticAdvisor,
    diagnostic_questions,
    parse_diagnostics,
)
from dcs_ai_pilot.typesafe_advisor import ENDPOINT, MODEL, AdvisorError

EXAMPLE = Path(__file__).resolve().parents[1] / "docs/jev-decision-request.example.json"


def example() -> dict:
    return json.loads(EXAMPLE.read_text(encoding="utf-8"))


def response(dimensions: tuple[str, ...] = DIMENSIONS) -> dict:
    distributions = {
        "alignment": {"0": 0.1, "1": 0.2, "2": 0.7},
        "energy": {"0": 0.8, "1": 0.2, "2": 0.0},
        "descent": {"0": 0.2, "1": 0.6, "2": 0.2},
    }
    scores = {"alignment": 1.6, "energy": 0.2, "descent": 1.0}
    questions = example()["questions"]
    return {
        "model": MODEL,
        "answers": {
            f"{name}_concern": {
                "type": "score", "score": scores[name], "confidence": 0.6,
                "probabilities": distributions[name],
                "legend": {str(i): level for i, level in
                           enumerate(questions[f"{name}_concern"]["criteria"])},
            } for name in dimensions
        },
        "usage": {"input_tokens": 100, "output_tokens": 20},
    }


def client_with_body(body: bytes) -> DiagnosticAdvisor:
    client = DiagnosticAdvisor(api_key="test-secret")
    client._opener = Mock()
    client._opener.open.return_value = io.BytesIO(body)
    return client


class DiagnosticQuestionsTests(unittest.TestCase):
    def test_three_independent_scores_match_reviewed_example(self) -> None:
        self.assertEqual(diagnostic_questions(), example()["questions"])
        self.assertEqual(list(diagnostic_questions(("descent", "alignment"))),
                         ["alignment_concern", "descent_concern"])
        questions = diagnostic_questions()
        questions["alignment_concern"]["criteria"][0] = "mutated"
        self.assertEqual(diagnostic_questions(), example()["questions"])

    def test_invalid_dimension_selections_fail_closed(self) -> None:
        for dimensions in ([], "energy", {"energy": True}, ("actuator",),
                           ("energy", "energy"), 1, (["energy"],)):
            with self.subTest(dimensions=dimensions), self.assertRaises(AdvisorError):
                diagnostic_questions(dimensions)


class DiagnosticParsingTests(unittest.TestCase):
    def parse(self, body: object, **kwargs):
        return parse_diagnostics(body, model=MODEL, latency_ms=25, **kwargs)

    def test_score_distribution_confidence_and_legend_are_preserved(self) -> None:
        parsed = self.parse(response()).as_dict()
        self.assertEqual(set(parsed), {"model", "scores", "latency_ms", "usage"})
        self.assertEqual(parsed["model"], MODEL)
        self.assertEqual(parsed["latency_ms"], 25)
        self.assertEqual(parsed["usage"], {"input_tokens": 100, "output_tokens": 20})
        self.assertEqual(parsed["scores"]["alignment"]["score"], 1.6)
        for name in DIMENSIONS:
            expected = response()["answers"][f"{name}_concern"]
            self.assertEqual(parsed["scores"][name],
                             {key: value for key, value in expected.items() if key != "type"})
        parsed["scores"]["alignment"]["legend"]["0"] = "changed copy"
        self.assertNotEqual(self.parse(response()).scores["alignment"]["legend"]["0"],
                            "changed copy")

    def test_only_exact_requested_answer_ids_are_accepted(self) -> None:
        parsed = self.parse(response(("energy",)), dimensions=("energy",))
        self.assertEqual(set(parsed.scores), {"energy"})
        for body, dimensions in (
            (response(("energy",)), None),
            (response(), ("energy",)),
            ({**response(), "answers": []}, None),
        ):
            with self.subTest(dimensions=dimensions), self.assertRaises(AdvisorError):
                self.parse(body, dimensions=dimensions)
        body = response()
        body["answers"]["arm_aircraft"] = body["answers"].pop("energy_concern")
        with self.assertRaisesRegex(AdvisorError, "answer IDs"):
            self.parse(body)

    def test_unknown_top_level_metadata_is_ignored(self) -> None:
        body = response()
        body["request_id"] = "server-metadata"
        body["metadata"] = {"latency": 0.01}
        self.assertEqual(self.parse(body), self.parse(response()))

    def test_invalid_types_ranges_and_nonfinite_numbers_are_rejected(self) -> None:
        for field, invalid in (
            ("score", (True, "1", None, float("nan"), float("inf"), -0.1, 2.1, 10**400)),
            ("confidence", (False, "0.6", None, float("nan"), float("inf"), -0.1, 1.1)),
        ):
            for value in invalid:
                body = response()
                body["answers"]["alignment_concern"][field] = value
                with self.subTest(field=field, value=value), self.assertRaises(AdvisorError):
                    self.parse(body)
        for value in (True, "0.1", None, float("nan"), float("inf"), -0.1, 1.1, 10**400):
            body = response()
            body["answers"]["alignment_concern"]["probabilities"]["0"] = value
            with self.subTest(probability=value), self.assertRaises(AdvisorError):
                self.parse(body)

    def test_distribution_must_sum_to_one_and_match_expected_mean(self) -> None:
        body = response()
        body["answers"]["alignment_concern"]["probabilities"]["2"] = 0.4
        with self.assertRaisesRegex(AdvisorError, "sum to one"):
            self.parse(body)
        body = response()
        body["answers"]["alignment_concern"]["score"] = 0.2
        with self.assertRaisesRegex(AdvisorError, "inconsistent"):
            self.parse(body)
        rounded = response()
        rounded["answers"]["alignment_concern"].update(
            score=1.01, probabilities={"0": 0.33, "1": 0.33, "2": 0.34},
        )
        self.assertEqual(self.parse(rounded).scores["alignment"]["score"], 1.01)
        rounded["answers"]["alignment_concern"].update(
            score=1.0, probabilities={"0": 0.33, "1": 0.33, "2": 0.33},
        )
        self.assertEqual(self.parse(rounded).scores["alignment"]["score"], 1.0)

    def test_exact_levels_type_and_matching_legend_are_required(self) -> None:
        mutations = [
            {"type": "noul"}, {"type": "Score"},
            {"probabilities": {"0": 0.1, "1": 0.2, "3": 0.7}},
            {"probabilities": {0: 0.1, 1: 0.2, 2: 0.7}},
            {"probabilities": []}, {"legend": []},
            {"legend": {"0": "safe", "1": "uncertain", "2": "severe"}},
        ]
        for mutation in mutations:
            body = response()
            body["answers"]["alignment_concern"].update(mutation)
            with self.subTest(mutation=mutation), self.assertRaises(AdvisorError):
                self.parse(body)

    def test_missing_or_malformed_fields_fail_with_sanitized_contract_error(self) -> None:
        malformed = [None, [], {}, {**response(), "answers": None},
                     {**response(), "usage": None}]
        for field in ("score", "confidence", "probabilities", "legend"):
            body = response()
            del body["answers"]["energy_concern"][field]
            malformed.append(body)
        for body in malformed:
            with self.subTest(body=body), self.assertRaises(AdvisorError):
                self.parse(body)

    def test_token_usage_requires_nonnegative_integer_counts(self) -> None:
        for key in ("input_tokens", "output_tokens"):
            for value in (True, -1, 1.0, "100", None, float("nan"), float("inf")):
                body = response()
                body["usage"][key] = value
                with self.subTest(key=key, value=value), self.assertRaises(AdvisorError):
                    self.parse(body)

    def test_pinned_model_and_finite_latency_are_required(self) -> None:
        for model in ("jev-latest", "jev-preview", "jev-1.13", "jev-1.13.0-extra",
                      "jev-arbitrary", "jev-01.13.0", "jev-1.13.0\n", None):
            with self.subTest(model=model), self.assertRaises(AdvisorError):
                parse_diagnostics(response(), model=model, latency_ms=25)
        body = response()
        body["model"] = "jev-1.14.0"
        with self.assertRaisesRegex(AdvisorError, "pinned model"):
            self.parse(body)
        for latency in (True, -1, float("nan"), float("inf"), "25"):
            with self.subTest(latency=latency), self.assertRaises(AdvisorError):
                parse_diagnostics(response(), model=MODEL, latency_ms=latency)


class DiagnosticTransportTests(unittest.TestCase):
    def test_wire_contract_and_no_credentials_in_advice(self) -> None:
        client = client_with_body(json.dumps(response()).encode())
        state = example()["state"]
        result = client.evaluate(state).as_dict()
        call = client._opener.open.call_args
        request = call.args[0]
        self.assertEqual(request.full_url, ENDPOINT)
        self.assertEqual(request.get_method(), "POST")
        self.assertEqual(request.get_header("Authorization"), "Bearer test-secret")
        self.assertEqual(request.get_header("Content-type"), "application/json")
        self.assertEqual(call.kwargs, {"timeout": 5.0})
        self.assertEqual(json.loads(request.data),
                         {"model": MODEL, "state": state, "questions": example()["questions"]})
        self.assertNotIn("test-secret", json.dumps(result))
        self.assertNotIn("test-secret", request.data.decode())
        client._opener.open.assert_called_once()

    def test_evidence_gate_requires_exact_true_for_each_dimension(self) -> None:
        for evidence in (False, None, "true", 1, {}, []):
            state = example()["state"]
            state["alignment"]["evidence_complete"] = evidence
            state["descent"] = None
            client = client_with_body(json.dumps(response(("energy",))).encode())
            with self.subTest(evidence=evidence):
                advice = client.evaluate(state)
                self.assertEqual(set(advice.scores), {"energy"})
                payload = json.loads(client._opener.open.call_args.args[0].data)
                self.assertEqual(set(payload["questions"]), {"energy_concern"})
        for state in ({}, {"alignment": {"evidence_complete": 1}}, [], None):
            client = client_with_body(b"{}")
            with self.subTest(state=state), self.assertRaises(AdvisorError):
                client.evaluate(state)
            client._opener.open.assert_not_called()

    def test_invalid_or_oversized_state_never_reaches_transport(self) -> None:
        states = []
        for value in (float("nan"), float("inf"), object(), "x" * MAX_REQUEST_BYTES):
            state = example()["state"]
            state["extra"] = value
            states.append(state)
        cyclic = example()["state"]
        cyclic["cycle"] = cyclic
        states.append(cyclic)
        for state in states:
            client = client_with_body(b"{}")
            with self.assertRaises(AdvisorError):
                client.evaluate(state)
            client._opener.open.assert_not_called()

    def test_response_read_is_bounded_and_oversized_response_rejected(self) -> None:
        client = client_with_body(b"{}")
        transport_response = Mock()
        transport_response.__enter__ = Mock(return_value=transport_response)
        transport_response.__exit__ = Mock(return_value=False)
        transport_response.read.return_value = b" " * (MAX_RESPONSE_BYTES + 1)
        client._opener.open.return_value = transport_response
        with self.assertRaisesRegex(AdvisorError, "response limit"):
            client.evaluate(example()["state"])
        transport_response.read.assert_called_once_with(MAX_RESPONSE_BYTES + 1)

    def test_duplicate_json_keys_and_non_json_constants_are_rejected(self) -> None:
        body = json.dumps(response())
        invalid = [
            body.replace('"model":', '"model":"test-secret","model":', 1),
            body.replace('"score": 1.6', '"score": 1.6,"score": 1.6', 1),
            body.replace('"0": 0.1', '"0": 0.1,"0": 0.1', 1),
            body[:-1] + ',"metadata":NaN}',
            body[:-1] + ',"metadata":Infinity}',
            "{", '"test-secret"',
        ]
        for raw in [text.encode() for text in invalid] + [b"\xff"]:
            client = client_with_body(raw)
            with self.subTest(raw=raw[:80]), self.assertRaises(AdvisorError) as caught:
                client.evaluate(example()["state"])
            self.assertNotIn("test-secret", str(caught.exception))

    def test_redirect_handler_never_forwards_credentials(self) -> None:
        client = DiagnosticAdvisor(api_key="test-secret")
        handlers = [handler for handler in client._opener.handlers
                    if isinstance(handler, urllib.request.HTTPRedirectHandler)]
        self.assertEqual(len(handlers), 1)
        request = urllib.request.Request(ENDPOINT)
        for code in (301, 302, 303, 307, 308):
            self.assertIsNone(handlers[0].redirect_request(
                request, None, code, "redirect", {}, "https://untrusted.invalid/collect",
            ))

    def test_http_errors_and_timeouts_are_sanitized_without_retries(self) -> None:
        for error in (
            urllib.error.HTTPError(ENDPOINT, 302, "test-secret", {}, io.BytesIO(b"test-secret")),
            urllib.error.HTTPError(ENDPOINT, 401, "test-secret", {}, io.BytesIO(b"test-secret")),
            urllib.error.HTTPError(ENDPOINT, 429, "test-secret", {}, io.BytesIO(b"test-secret")),
            urllib.error.URLError("test-secret"), TimeoutError("test-secret"),
        ):
            client = client_with_body(b"{}")
            client._opener.open.side_effect = error
            with self.subTest(error=type(error)), self.assertRaises(AdvisorError) as caught:
                client.evaluate(example()["state"])
            self.assertNotIn("test-secret", str(caught.exception))
            client._opener.open.assert_called_once()

    def test_bad_status_line_is_sanitized_without_retries(self) -> None:
        client = client_with_body(b"{}")
        client._opener.open.side_effect = http.client.BadStatusLine("status-line-secret-marker")
        with self.assertRaises(AdvisorError) as caught:
            client.evaluate(example()["state"])
        self.assertEqual(str(caught.exception), "TypeSafe request failed (BadStatusLine)")
        self.assertNotIn("status-line-secret-marker", str(caught.exception))
        self.assertTrue(caught.exception.__suppress_context__)
        client._opener.open.assert_called_once()

    def test_incomplete_read_is_sanitized_without_retries(self) -> None:
        client = client_with_body(b"{}")
        transport_response = Mock()
        transport_response.__enter__ = Mock(return_value=transport_response)
        transport_response.__exit__ = Mock(return_value=False)
        transport_response.read.side_effect = http.client.IncompleteRead(
            b"partial-body-secret-marker", 100,
        )
        client._opener.open.return_value = transport_response
        with self.assertRaises(AdvisorError) as caught:
            client.evaluate(example()["state"])
        self.assertEqual(str(caught.exception), "TypeSafe request failed (IncompleteRead)")
        self.assertNotIn("partial-body-secret-marker", str(caught.exception))
        self.assertTrue(caught.exception.__suppress_context__)
        client._opener.open.assert_called_once()
        transport_response.read.assert_called_once_with(MAX_RESPONSE_BYTES + 1)

    def test_constructor_rejects_unpinned_models_keys_and_invalid_timeouts(self) -> None:
        for model in ("jev-latest", "jev-preview", "jev-x", "jev-1.13", "jev-1.13.0-any", None):
            with self.subTest(model=model), self.assertRaises(AdvisorError):
                DiagnosticAdvisor(api_key="test-secret", model=model)
        for key in ("", "has space", "secret\nvalue", "secret\x00value", 123):
            with self.subTest(key=key), self.assertRaises(AdvisorError):
                DiagnosticAdvisor(api_key=key)
        for timeout in (False, 0, -1, "5", float("nan"), float("inf"), 10**400):
            with self.subTest(timeout=timeout), self.assertRaises(AdvisorError):
                DiagnosticAdvisor(api_key="test-secret", timeout_s=timeout)


if __name__ == "__main__":
    unittest.main()
