"""Experimental facts/matrix replay. This module has no flight-control authority."""

from __future__ import annotations

import hashlib
import json
import math
import statistics
import time
from collections import Counter
from pathlib import Path
from typing import Any

from .advisor_benchmark import digest_file, write_json
from .advisory_matrix import MatrixPolicy, compose_decision, rules_decision
from .approach_facts import build_facts, cloud_state
from .diagnostic_advisor import DiagnosticAdvisor, diagnostic_questions
from .typesafe_advisor import APPROACH_STAGES, MODEL, AdvisorError, finite

DIMENSIONS = ("alignment", "energy", "descent")


def facts_hash(facts: dict[str, Any]) -> str:
    return hashlib.sha256(json.dumps(
        facts, sort_keys=True, separators=(",", ":"), allow_nan=False,
    ).encode()).hexdigest()


def prepare_cases(
    trace: Path, *, interval_s: float = 5.0, max_cases: int = 300,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Freeze present/past facts and split whole original sessions, including resets."""
    if finite(interval_s) is None or interval_s <= 0 or max_cases <= 0:
        raise ValueError("sample interval and case limit must be positive")
    grouped: dict[str, list[dict[str, Any]]] = {}
    history: list[dict[str, Any]] = []
    previous_session: str | None = None
    previous_time: float | None = None
    last_sample = -math.inf
    segment = 0
    rows_seen = 0
    with trace.open(encoding="utf-8-sig") as stream:
        for number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise ValueError("record must be an object")
            except ValueError as exc:
                raise ValueError(f"invalid trace record at line {number}") from exc
            rows_seen += 1
            telemetry = row.get("telemetry")
            telemetry = telemetry if isinstance(telemetry, dict) else {}
            proof = row.get("proof")
            proof = proof if isinstance(proof, dict) else {}
            session = proof.get("session_suffix")
            # Unknown sessions stay in one local group; this is not a claimed session ID.
            session = session if isinstance(session, str) and session else None
            group = session or "unidentified-session"
            model_time = finite(telemetry.get("model_time_s"))
            discontinuity = (
                session != previous_session or model_time is None or previous_time is None
                or not 0 < model_time - previous_time <= 1.0
            )
            if discontinuity:
                history = []
                segment += 1
                last_sample = -math.inf
            history.append(row)
            if model_time is not None:
                history = [item for item in history if (
                    finite((item.get("telemetry") or {}).get("model_time_s")) is None
                    or item["telemetry"]["model_time_s"] >= model_time - 5.0
                )]
            previous_session, previous_time = session, model_time
            if row.get("stage") not in APPROACH_STAGES | {"GO_AROUND"}:
                continue
            if model_time is not None and model_time - last_sample < interval_s:
                continue
            facts = build_facts(history)
            case = {
                "id": f"line-{number}", "session_id": session, "session_group": group,
                "segment": segment, "trace_line": number, "model_time_s": model_time,
                "facts": facts, "facts_sha256": facts_hash(facts),
                "historical_control_stage": row.get("stage"),
            }
            grouped.setdefault(group, []).append(case)
            last_sample = model_time if model_time is not None else -math.inf
    if not grouped:
        raise ValueError("trace has no approach or GO_AROUND records")
    sessions = sorted(grouped, key=lambda value: hashlib.sha256(value.encode()).hexdigest())
    if max_cases < len(sessions):
        raise ValueError("case limit must retain at least one sample from every session group")
    test_sessions = set(sessions[:max(1, math.ceil(len(sessions) * 0.3))]) if (
        len(sessions) > 1
    ) else set()
    cases: list[dict[str, Any]] = []
    for index in range(max(map(len, grouped.values()))):
        for session in sessions:
            if index < len(grouped[session]) and len(cases) < max_cases:
                case = grouped[session][index]
                case["split"] = "test" if session in test_sessions else "development"
                cases.append(case)
    return cases, {
        "trace_rows": rows_seen, "session_groups": len(sessions),
        "identified_sessions": len([name for name in sessions if name != "unidentified-session"]),
        "segments": segment, "selected_cases": len(cases),
        "cases_before_limit": sum(map(len, grouped.values())),
        "session_splits": {name: "test" if name in test_sessions else "development"
                           for name in sessions},
        "unknown_session_group_present": "unidentified-session" in sessions,
    }


def eligible_dimensions(facts: dict[str, Any]) -> list[str]:
    if facts.get("quality", {}).get("eligible") is not True:
        return []
    return [name for name in DIMENSIONS if facts.get(name, {}).get("evidence_complete") is True]


def summarize(
    cases: list[dict[str, Any]], predictions: list[dict[str, Any]], policy: MatrixPolicy,
) -> dict[str, Any]:
    by_id = {row["id"]: row for row in predictions}
    summary: dict[str, Any] = {}
    for split in ("development", "test", "all"):
        selected = [case for case in cases if split == "all" or case["split"] == split]
        rule_counts: Counter[str] = Counter()
        matrix_counts: Counter[str] = Counter()
        coverage: Counter[str] = Counter()
        quality_reasons: Counter[str] = Counter()
        for case in selected:
            facts = case["facts"]
            rule_counts[rules_decision(facts, policy)["status"]] += 1
            prediction = by_id.get(case["id"], {})
            decision = prediction.get("decision") or compose_decision(
                facts, policy=policy, failure_reason="diagnostics_not_evaluated",
            )
            matrix_counts[decision["status"]] += 1
            coverage.update(eligible_dimensions(facts))
            quality_reasons.update(facts.get("quality", {}).get("reasons", []))
        summary[split] = {
            "count": len(selected), "rules_only_decision_counts": dict(rule_counts),
            "jev_matrix_decision_counts": dict(matrix_counts),
            "quality_eligible": sum(c["facts"].get("quality", {}).get("eligible") is True
                                    for c in selected),
            "dimension_evidence_coverage": dict(coverage),
            "quality_reason_counts": dict(quality_reasons),
            "complete_diagnostic_coverage": sum(
                set(by_id.get(c["id"], {}).get("advice", {}).get("scores", {}))
                == set(DIMENSIONS) for c in selected
            ),
        }
    attempted = [row for row in predictions if row.get("attempted")]
    successful = [row for row in attempted if "advice" in row]
    latencies = sorted(row["elapsed_ms"] for row in attempted)
    summary["api"] = {
        "attempted": len(attempted), "successful": len(successful),
        "failed": sum("error" in row for row in attempted),
        "skipped": len(cases) - len(attempted),
        "coverage_of_selected_cases": len(successful) / len(cases) if cases else 0,
        "failure_reason_counts": dict(Counter(row["error"] for row in attempted if "error" in row)),
        "latency_ms": {
            "p50": statistics.median(latencies) if latencies else None,
            "p95": latencies[math.ceil(len(latencies) * 0.95) - 1] if latencies else None,
            "max": max(latencies) if latencies else None,
        },
        "usage": {name: sum(row["advice"].get("usage", {}).get(name, 0)
                            for row in successful) for name in ("input_tokens", "output_tokens")},
    }
    return summary


def benchmark(
    trace: Path, output: Path, *, dry_run: bool = False, model: str = MODEL,
    interval_s: float = 5.0, max_cases: int = 300, timeout_s: float = 5.0,
) -> dict[str, Any]:
    before = digest_file(trace)
    cases, inventory = prepare_cases(trace, interval_s=interval_s, max_cases=max_cases)
    if digest_file(trace) != before:
        raise ValueError("trace changed during preparation; use a finished recording")
    policy = MatrixPolicy()
    output.mkdir(parents=True, exist_ok=False)
    for name, rows in (("cases.ndjson", cases), ("facts.ndjson", [
        {"id": c["id"], "facts": c["facts"], "facts_sha256": c["facts_sha256"]} for c in cases
    ])):
        (output / name).write_text("".join(
            json.dumps(row, allow_nan=False) + "\n" for row in rows
        ), encoding="utf-8")
    write_json(output / "questions.json", diagnostic_questions())
    write_json(output / "policy.json", policy.as_dict())
    write_json(output / "splits.json", inventory["session_splits"])
    report: dict[str, Any] = {
        "schema_version": 1, "mode": "diagnostics", "experimental": True,
        "status": "prepared", "model": model, "trace": str(trace.resolve()),
        "trace_sha256": before, "inventory": inventory,
        "artifact_sha256": {name: digest_file(output / name) for name in (
            "cases.ndjson", "facts.ndjson", "questions.json", "policy.json", "splits.json",
        )},
        "source_sha256": {name: digest_file(Path(__file__).with_name(name)) for name in (
            "diagnostic_benchmark.py", "approach_facts.py", "advisory_matrix.py",
            "diagnostic_advisor.py", "landing_policy.py", "typesafe_advisor.py",
        )},
        "protocol": {"sample_interval_s": interval_s, "history_s": 5.0,
                     "split": "Whole session IDs, SHA-256 order, 30% test; resets stay together",
                     "tuning": "No prompt or policy tuning during replay"},
        "limitations": [
            "Experimental ordinal diagnoses are not GO_AROUND probabilities.",
            "Historical controller transitions do not validate the diagnostic rubric.",
            "Missing historical policy, runway and target provenance remain unavailable.",
            "No independent diagnostic labels: no accuracy, Brier or calibration claim.",
            "Correlated replay samples and reused sessions are not a new untouched test set.",
            "Replay cannot establish closed-loop improvement or live observer performance.",
        ],
    }
    predictions: list[dict[str, Any]] = []
    report["metrics"] = summarize(cases, predictions, policy)
    write_json(output / "report.json", report)
    client = None
    if not dry_run and any(eligible_dimensions(c["facts"]) for c in cases):
        try:
            client = DiagnosticAdvisor(model=model, timeout_s=timeout_s)
        except AdvisorError as exc:
            report.update(status="api_not_run", error=str(exc))
    failures = 0
    stopped = False
    interrupted = False
    with (output / "predictions.ndjson").open("x", encoding="utf-8") as sink:
        for case in cases:
            facts = case["facts"]
            prediction: dict[str, Any] = {
                "id": case["id"], "facts_sha256": case["facts_sha256"], "attempted": False,
                "rules_decision": rules_decision(facts, policy),
            }
            reason = ("rules_only" if dry_run else "api_stopped" if stopped
                      else "api_unavailable" if client is None else "ineligible_facts")
            if client is not None and not stopped and eligible_dimensions(facts):
                prediction["attempted"] = True
                started = time.perf_counter()
                try:
                    prediction["advice"] = client.evaluate(cloud_state(facts)).as_dict()
                    failures = 0
                    reason = None
                except AdvisorError as exc:
                    prediction["error"] = str(exc)
                    failures += 1
                    reason = "diagnostic_request_failed"
                    if failures >= 3 or any(code in str(exc) for code in ("HTTP 401", "HTTP 403")):
                        stopped = True
                except KeyboardInterrupt:
                    prediction["error"] = "evaluation_interrupted"
                    reason = "diagnostic_request_interrupted"
                    stopped = interrupted = True
                prediction["elapsed_ms"] = round((time.perf_counter() - started) * 1000, 3)
            else:
                prediction["skipped_reason"] = reason
            prediction["decision"] = compose_decision(
                facts, diagnostics=prediction.get("advice"), policy=policy, failure_reason=reason,
            )
            predictions.append(prediction)
            sink.write(json.dumps(prediction, allow_nan=False) + "\n")
            sink.flush()
    if report["status"] != "api_not_run":
        report["status"] = ("offline_baselines_only" if dry_run
                            else "interrupted" if interrupted else "api_failed" if stopped
                            else "partial" if any("error" in p for p in predictions)
                            else "completed")
    report["metrics"] = summarize(cases, predictions, policy)
    write_json(output / "report.json", report)
    return report
