"""Independently check the adviser against the official SDK, optionally live.

Run with uv run --with typesafe-sdk==0.7.2 [--env-file .env] python ...
The SDK is a validation-only dependency; the flight controller does not use it.
"""

from __future__ import annotations

import argparse
import copy
import io
import json
from datetime import UTC, datetime
from importlib.metadata import version
from pathlib import Path
from unittest.mock import Mock, patch

from dcs_ai_pilot.advisor_benchmark import digest_file
from dcs_ai_pilot.diagnostic_advisor import DiagnosticAdvisor, diagnostic_questions
from dcs_ai_pilot.typesafe_advisor import (
    CONCERNS,
    ENDPOINT,
    MODEL,
    AdvisorError,
    TypeSafeAdvisor,
    questions,
)


def validate_diagnostics() -> dict:
    """Compare diagnostic wire/parsing contracts with SDK 0.7.2 using mocks only."""
    import httpx2
    from typesafe_sdk import RetryPolicy, Score, TypeSafeClient

    example_path = Path(__file__).resolve().parents[1] / "docs/jev-decision-request.example.json"
    example = json.loads(example_path.read_text(encoding="utf-8"))
    original_questions = diagnostic_questions()
    assert original_questions == example["questions"], "Reviewed diagnostic questions changed"
    distributions = {
        "alignment_concern": {"0": 0.1, "1": 0.2, "2": 0.7},
        "energy_concern": {"0": 0.8, "1": 0.2, "2": 0.0},
        "descent_concern": {"0": 0.2, "1": 0.6, "2": 0.2},
    }
    checks = []
    # A partial-evidence request exercises exact question selection as well as
    # the full three-Score schema. Neither path can contact an inference endpoint.
    for dimensions in (("alignment", "energy", "descent"), ("energy",)):
        selected_questions = diagnostic_questions(dimensions)
        typed = {name: Score.model_validate(value) for name, value in selected_questions.items()}
        assert {
            name: question.model_dump(mode="json", exclude_none=True)
            for name, question in typed.items()
        } == selected_questions, "SDK diagnostic question serialization differs"
        state = copy.deepcopy(example["state"])
        for name in ("alignment", "energy", "descent"):
            state[name]["evidence_complete"] = name in dimensions
        fixture = {
            "model": MODEL,
            "answers": {
                question_id: {
                    "type": "score",
                    "score": sum(int(level) * probability for level, probability in
                                 distributions[question_id].items()),
                    "probabilities": distributions[question_id],
                    "confidence": 0.6,
                    "legend": {str(i): level for i, level in enumerate(question["criteria"])},
                } for question_id, question in selected_questions.items()
            },
            "usage": {"input_tokens": 100, "output_tokens": 20},
        }
        local = DiagnosticAdvisor(api_key="contract-test-only")
        local._opener = Mock()
        local._opener.open.return_value = io.BytesIO(json.dumps(fixture).encode())
        local_answer = local.evaluate(state)
        local._opener.open.assert_called_once()
        request = local._opener.open.call_args.args[0]
        our_payload = json.loads(request.data)
        captured = []

        def respond(sdk_request, *, captured=captured, fixture=fixture):
            captured.append({"url": str(sdk_request.url), "method": sdk_request.method,
                             "body": json.loads(sdk_request.content)})
            return httpx2.Response(200, json=fixture)

        with TypeSafeClient(
            api_key="contract-test-only", model=MODEL,
            base_url="https://api.typesafe.ai", retry=RetryPolicy(max_retries=0),
            transport=httpx2.MockTransport(respond),
        ) as sdk:
            official = sdk.system_one(state=state, questions=typed)
        assert len(captured) == 1
        assert captured[0] == {"url": ENDPOINT, "method": "POST", "body": our_payload}
        for name in dimensions:
            sdk_answer = official.answers[f"{name}_concern"]
            # The SDK uses integer level keys in Python; JSON uses string keys.
            sdk_json = sdk_answer.model_dump(mode="json")
            local_score = local_answer.scores[name]
            assert sdk_answer.score == local_score["score"]
            assert sdk_json["probabilities"] == local_score["probabilities"]
            assert sdk_answer.confidence == local_score["confidence"]
            assert sdk_json["legend"] == local_score["legend"]
        assert official.usage.input_tokens == local_answer.usage["input_tokens"]
        assert official.usage.output_tokens == local_answer.usage["output_tokens"]
        checks.append({
            "dimensions": list(dimensions),
            "sdk_question_schema": "passed", "sdk_wire_payload_parity": "passed",
            "sdk_response_parsing_parity": "passed",
            "actual_payload_without_credentials": our_payload,
        })
    return {
        "mode": "mocked_only", "schema": "experimental_independent_scores",
        "reviewed_example_questions_unchanged": True,
        "checks": checks,
        "limits": ["SDK compatibility does not establish diagnostic accuracy or calibration."],
    }


def validate(recording: Path, *, live: bool = False) -> dict:
    import httpx2
    from typesafe_sdk import Choice, Noul, RetryPolicy, TypeSafeClient

    original_questions = questions()
    typed = {
        name: (Noul if value["type"] == "noul" else Choice).model_validate(value)
        for name, value in original_questions.items()
    }
    assert {
        name: question.model_dump(mode="json", exclude_none=True)
        for name, question in typed.items()
    } == original_questions, "SDK question serialization differs"

    with (recording / "cases.ndjson").open(encoding="utf-8") as source:
        state = json.loads(next(source))["state"]
    fixture = {
        "model": MODEL,
        "answers": {
            "go_around_soon": {"type": "noul", "noul": 0.8},
            "main_concern": {
                "type": "choice", "choice": "alignment", "confidence": 1.0,
                "probabilities": {name: float(name == "alignment") for name in CONCERNS},
            },
        },
        "usage": {"input_tokens": 100, "output_tokens": 20},
    }
    local = TypeSafeAdvisor(api_key="contract-test-only")
    local._opener = Mock()
    local._opener.open.return_value = io.BytesIO(json.dumps(fixture).encode())
    local_answer = local.evaluate(state)
    request = local._opener.open.call_args.args[0]
    our_payload = json.loads(request.data)
    captured = []

    def respond(sdk_request):
        captured.append({"url": str(sdk_request.url), "method": sdk_request.method,
                         "body": json.loads(sdk_request.content)})
        return httpx2.Response(200, json=fixture)

    with TypeSafeClient(
        api_key="contract-test-only", model=MODEL,
        base_url="https://api.typesafe.ai", retry=RetryPolicy(max_retries=0),
        transport=httpx2.MockTransport(respond),
    ) as sdk:
        official = sdk.system_one(state=state, questions=typed)
    assert len(captured) == 1
    assert captured[0] == {"url": ENDPOINT, "method": "POST", "body": our_payload}
    assert official.nouls["go_around_soon"].noul == local_answer.go_around_probability
    assert official.choices["main_concern"].choice == local_answer.main_concern
    official_probabilities = dict(official.choices["main_concern"].probabilities)
    assert official_probabilities == local_answer.concern_probabilities

    report = {
        "checked_at_utc": datetime.now(UTC).isoformat(), "model": MODEL,
        "sdk_version": version("typesafe-sdk"), "sdk_question_schema": "passed",
        "sdk_wire_payload_parity": "passed", "sdk_response_parsing_parity": "passed",
        "actual_payload_without_credentials": our_payload,
        "benchmark_questions_sha256": digest_file(recording / "questions.json"),
        "benchmark_questions_unchanged": (
            json.loads((recording / "questions.json").read_text()) == original_questions
        ),
        "canaries": [],
        "limits": [
            "Wire compatibility and synthetic literal decisions do not validate flight prediction.",
            "Original numerical forecasting prompt and alert threshold are unchanged.",
        ],
        "references": ["https://docs.typesafe.ai/api",
                       "https://docs.typesafe.ai/sdk/python/api/types/questions",
                       "https://docs.typesafe.ai/model-jaggedness/jev-1.13"],
        "diagnostics": validate_diagnostics(),
    }
    if live:
        client = TypeSafeAdvisor()
        literal_questions = {
            "go_around_soon": {
                "type": "noul",
                "instructions": "Is `recorded_decision` exactly GO_AROUND?",
                "criteria": {"true": "The recorded decision is GO_AROUND.",
                             "false": "The recorded decision is CONTINUE."},
            },
            "main_concern": {
                "type": "choice",
                "instructions": "Which option matches `recorded_concern` exactly?",
                "criteria": {name: f"The recorded concern is {name}." for name in CONCERNS},
            },
        }
        # Only this diagnostic substitutes literal questions. Production and the
        # frozen benchmark keep their original prompt; canaries carry no flight data.
        with patch("dcs_ai_pilot.typesafe_advisor.questions", return_value=literal_questions):
            for index, concern in enumerate(CONCERNS):
                expected_yes = index % 2 == 0
                canary = {
                    "recorded_decision": "GO_AROUND" if expected_yes else "CONTINUE",
                    "recorded_concern": concern,
                }
                result = {"state": canary}
                try:
                    advice = client.evaluate(canary)
                    result.update(
                        advice=advice.as_dict(),
                        passed=(advice.go_around_probability >= 0.5) == expected_yes
                        and advice.main_concern == concern,
                    )
                except AdvisorError as exc:
                    result.update(error=str(exc), passed=False)
                report["canaries"].append(result)
        report["live_canaries_passed"] = all(row["passed"] for row in report["canaries"])
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", type=Path, default=Path("logs/typesafe_jev_20261001"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--live", action="store_true", help="six synthetic API calls")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("output already exists; choose a new report path")
    report = validate(args.recording, live=args.live)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps({key: value for key, value in report.items()
                      if key not in {"actual_payload_without_credentials", "canaries"}}, indent=2))
    return 0 if report.get("live_canaries_passed", True) else 1


if __name__ == "__main__":
    raise SystemExit(main())
