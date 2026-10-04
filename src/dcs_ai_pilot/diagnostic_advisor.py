"""Experimental read-only Jev Scores over Python-computed approach facts.

The three ordinal judgments are observations, never event probabilities or
flight commands. This adapter has no session, actuator, or DCS dependencies.
The historical forecasting adapter and its questions remain unchanged.

Request/response contract: https://docs.typesafe.ai/api
Score mean and confidence: https://docs.typesafe.ai/primitives/score
"""

from __future__ import annotations

import copy
import http.client
import json
import math
import re
import time
import urllib.error
import urllib.request
from collections.abc import Iterable
from dataclasses import asdict, dataclass
from typing import Any

from .typesafe_advisor import ENDPOINT, MODEL, AdvisorError, TypeSafeAdvisor

DIMENSIONS = ("alignment", "energy", "descent")
MAX_REQUEST_BYTES = 64_000
MAX_RESPONSE_BYTES = 512_000
# Account for probabilities and the returned mean rounded to two decimal places.
PROBABILITY_SUM_TOLERANCE = 0.015
SCORE_MEAN_TOLERANCE = 0.025
_MODEL_PIN = re.compile(r"jev-(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)")
_LEVELS = ("0", "1", "2")
_QUESTIONS = {
    "alignment_concern": {
        "type": "score",
        "instructions": {
            "question": (
                "How concerning is the lateral alignment pattern described in `alignment` "
                "for the supplied approach phase?"
            ),
            "context": (
                "Use `context.control_stage` and the supplied named evidence. "
                "The evidence was computed in Python."
            ),
            "scope": (
                "Judge lateral alignment only. A projection is conditional evidence, not a "
                "guaranteed event. Do not predict controller transitions or recommend "
                "actuator commands."
            ),
        },
        "criteria": [
            "Runway alignment remains established: lateral displacement and ground-track "
            "evidence are stable near the supplied desired path.",
            "Runway alignment is not established, but correction is visible: displacement "
            "remains while the supplied lateral and ground-track trends predominantly "
            "converge toward the desired path.",
            "Runway alignment is not establishing: supplied lateral displacement and "
            "ground-track evidence show sustained divergence or repeated departure "
            "without sustained recovery.",
        ],
    },
    "energy_concern": {
        "type": "score",
        "instructions": {
            "question": "How concerning is the airspeed tracking pattern described in `energy`?",
            "scope": (
                "Judge airspeed relative to the supplied controller target only. Use the "
                "named evidence; do not invent a target, calculate a limit, or judge "
                "lateral alignment."
            ),
        },
        "criteria": [
            "Airspeed remains established near the controller target with stable "
            "target-relative error.",
            "Airspeed is displaced from the controller target, but the supplied "
            "target-relative trend shows sustained recovery toward it.",
            "Airspeed persistently departs from the controller target or repeatedly "
            "departs without sustained recovery.",
        ],
    },
    "descent_concern": {
        "type": "score",
        "instructions": {
            "question": (
                "How concerning is the vertical path tracking pattern described in `descent`?"
            ),
            "scope": (
                "Judge vertical path tracking only, against the supplied guidance and "
                "phase reference. Do not infer a universal sink limit or judge "
                "airspeed tracking."
            ),
        },
        "criteria": [
            "The vertical path remains established near guidance, and the descent "
            "pattern fits its supplied phase reference.",
            "The vertical path is displaced from guidance, but the supplied path-error "
            "and descent evidence show sustained recovery toward it.",
            "The vertical path persistently departs from guidance or repeatedly "
            "departs without sustained recovery.",
        ],
    },
}


def _dimensions(dimensions: Iterable[str] | None) -> tuple[str, ...]:
    if dimensions is None:
        return DIMENSIONS
    if isinstance(dimensions, (str, bytes, dict)):
        raise AdvisorError("diagnostic dimensions must be a nonempty selection")
    try:
        selected = tuple(dimensions)
        if not selected or any(name not in DIMENSIONS for name in selected):
            raise AdvisorError("diagnostic dimensions must be a nonempty supported selection")
        if len(set(selected)) != len(selected):
            raise AdvisorError("diagnostic dimensions must not repeat")
    except TypeError:
        raise AdvisorError("diagnostic dimensions must be a nonempty supported selection") from None
    return tuple(name for name in DIMENSIONS if name in selected)


def diagnostic_questions(dimensions: Iterable[str] | None = None) -> dict[str, Any]:
    """Return independent, descriptive Scores, restricted to eligible dimensions."""
    return copy.deepcopy({f"{name}_concern": _QUESTIONS[f"{name}_concern"]
                          for name in _dimensions(dimensions)})


def _validate_model(model: Any) -> None:
    if not isinstance(model, str) or _MODEL_PIN.fullmatch(model) is None:
        raise AdvisorError("Pin an exact versioned Jev model for diagnostic evaluation")


def _number(value: Any, *, minimum: float, maximum: float, field: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise AdvisorError(f"TypeSafe returned an invalid {field}")
    try:
        number = float(value)
    except OverflowError:
        raise AdvisorError(f"TypeSafe returned an invalid {field}") from None
    if not math.isfinite(number) or not minimum <= number <= maximum:
        raise AdvisorError(f"TypeSafe returned an invalid {field}")
    return number


@dataclass(frozen=True)
class DiagnosticAdvice:
    model: str
    scores: dict[str, dict[str, Any]]
    latency_ms: float
    usage: dict[str, int]

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def parse_diagnostics(
    body: Any, *, model: str, latency_ms: float, dimensions: Iterable[str] | None = None,
) -> DiagnosticAdvice:
    """Validate the exact requested Score contract, tolerating top-level metadata."""
    _validate_model(model)
    selected = _dimensions(dimensions)
    latency = _number(latency_ms, minimum=0, maximum=math.inf, field="latency")
    try:
        if not isinstance(body, dict) or body.get("model") != model:
            raise AdvisorError("TypeSafe response model does not match the pinned model")
        answers = body["answers"]
        expected = {f"{name}_concern" for name in selected}
        if not isinstance(answers, dict) or set(answers) != expected:
            raise AdvisorError("TypeSafe returned unexpected diagnostic answer IDs")
        scores = {}
        for name in selected:
            question_id = f"{name}_concern"
            answer = answers[question_id]
            if not isinstance(answer, dict) or answer.get("type") != "score":
                raise AdvisorError("TypeSafe returned an unexpected diagnostic answer type")
            distribution = answer["probabilities"]
            if not isinstance(distribution, dict) or set(distribution) != set(_LEVELS):
                raise AdvisorError("TypeSafe returned unexpected diagnostic levels")
            probabilities = {
                level: _number(distribution[level], minimum=0, maximum=1, field="probability")
                for level in _LEVELS
            }
            if not math.isclose(sum(probabilities.values()), 1.0,
                                rel_tol=0, abs_tol=PROBABILITY_SUM_TOLERANCE):
                raise AdvisorError("TypeSafe probabilities do not sum to one")
            score = _number(answer["score"], minimum=0, maximum=2, field="score")
            mean = sum(int(level) * value for level, value in probabilities.items())
            if not math.isclose(score, mean, rel_tol=0, abs_tol=SCORE_MEAN_TOLERANCE):
                raise AdvisorError("TypeSafe score is inconsistent with its probabilities")
            legend = {str(level): description for level, description in
                      enumerate(_QUESTIONS[question_id]["criteria"])}
            if not isinstance(answer["legend"], dict) or answer["legend"] != legend:
                raise AdvisorError("TypeSafe returned an unexpected diagnostic legend")
            scores[name] = {
                "score": score, "probabilities": probabilities,
                "confidence": _number(answer["confidence"], minimum=0, maximum=1,
                                      field="confidence"),
                "legend": legend,
            }
        usage = body["usage"]
        if not isinstance(usage, dict):
            raise AdvisorError("TypeSafe returned invalid token usage")
        counts = {name: usage[name] for name in ("input_tokens", "output_tokens")}
        if any(isinstance(n, bool) or not isinstance(n, int) or n < 0 for n in counts.values()):
            raise AdvisorError("TypeSafe returned invalid token usage")
        return DiagnosticAdvice(model, scores, latency, counts)
    except (KeyError, TypeError):
        raise AdvisorError("TypeSafe response does not match the diagnostic contract") from None


def _unique_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result = {}
    for key, value in pairs:
        if key in result:
            raise AdvisorError("TypeSafe returned duplicate JSON keys")
        result[key] = value
    return result


def _reject_json_constant(_value: str) -> None:
    raise AdvisorError("TypeSafe returned invalid JSON")


class DiagnosticAdvisor(TypeSafeAdvisor):
    """Reuse credential lookup and redirect prevention, without changing forecasts."""

    def __init__(
        self, *, api_key: str | None = None, model: str = MODEL, timeout_s: float = 5.0,
    ) -> None:
        _validate_model(model)
        timeout = _number(timeout_s, minimum=0, maximum=math.inf, field="timeout")
        if timeout == 0:
            raise AdvisorError("TypeSafe timeout must be positive and finite")
        if api_key is not None and not isinstance(api_key, str):
            raise AdvisorError("Set TYPESAFE_API_KEY securely in the environment")
        super().__init__(api_key=api_key, model=model, timeout_s=timeout)
        if any(not 33 <= ord(character) <= 126 for character in self._key):
            raise AdvisorError("Set TYPESAFE_API_KEY securely in the environment")

    def evaluate(self, state: dict[str, Any]) -> DiagnosticAdvice:
        if not isinstance(state, dict):
            raise AdvisorError("diagnostic state must be an object")
        selected = tuple(name for name in DIMENSIONS
                         if isinstance(state.get(name), dict)
                         and state[name].get("evidence_complete") is True)
        if not selected:
            raise AdvisorError("diagnostic state has no eligible evidence dimensions")
        try:
            payload = json.dumps(
                {"model": self.model, "state": state,
                 "questions": diagnostic_questions(selected)},
                allow_nan=False, separators=(",", ":"),
            ).encode("utf-8")
        except (TypeError, ValueError, OverflowError, RecursionError):
            raise AdvisorError("diagnostic state is not finite JSON") from None
        if len(payload) > MAX_REQUEST_BYTES:
            raise AdvisorError("diagnostic request exceeds its compact-state limit")
        request = urllib.request.Request(
            ENDPOINT, data=payload,
            headers={"Authorization": f"Bearer {self._key}", "Content-Type": "application/json"},
            method="POST",
        )
        started = time.perf_counter()
        try:
            with self._opener.open(request, timeout=self.timeout_s) as response:
                raw = response.read(MAX_RESPONSE_BYTES + 1)
            if len(raw) > MAX_RESPONSE_BYTES:
                raise AdvisorError("TypeSafe response exceeds the response limit")
            body = json.loads(raw, object_pairs_hook=_unique_object,
                              parse_constant=_reject_json_constant)
        except urllib.error.HTTPError as exc:
            raise AdvisorError(f"TypeSafe HTTP {exc.code}; no retry of stale telemetry") from None
        except (http.client.HTTPException, OSError, urllib.error.URLError) as exc:
            raise AdvisorError(f"TypeSafe request failed ({type(exc).__name__})") from None
        except (UnicodeError, ValueError, RecursionError) as exc:
            if isinstance(exc, AdvisorError):
                raise exc from None
            raise AdvisorError("TypeSafe returned invalid JSON") from None
        return parse_diagnostics(
            body, model=self.model, dimensions=selected,
            latency_ms=round((time.perf_counter() - started) * 1000, 3),
        )
