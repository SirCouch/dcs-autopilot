"""Reproducible, flight-grouped replay evaluation; never opens a DCS socket."""

from __future__ import annotations

import hashlib
import json
import math
import random
import statistics
import time
from collections import Counter
from pathlib import Path
from typing import Any

from .typesafe_advisor import (
    APPROACH_STAGES,
    INPUT_USD_PER_MILLION,
    MODEL,
    AdvisorError,
    TypeSafeAdvisor,
    finite,
    flight_state,
    questions,
)


def digest_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def read_flights(path: Path) -> dict[str, list[dict[str, Any]]]:
    """Keep resets, new sessions and long gaps in separate flight groups."""
    flights: dict[str, list[dict[str, Any]]] = {}
    previous_suffix = None
    previous_t = None
    serial = 0
    key = ""
    with path.open(encoding="utf-8-sig") as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
                telemetry = row.get("telemetry") or {}
                suffix = (row.get("proof") or {}).get("session_suffix")
                model_time = finite(telemetry.get("model_time_s"))
            except (ValueError, AttributeError) as exc:
                raise ValueError(f"invalid trace record at line {line_number}") from exc
            if not isinstance(suffix, str) or not suffix or model_time is None:
                previous_suffix = previous_t = None
                continue
            if (
                suffix != previous_suffix or previous_t is None
                or model_time <= previous_t or model_time - previous_t > 1.0
            ):
                serial += 1
                key = f"{suffix}-{serial:03d}"
                flights[key] = []
            row["_trace_line"] = line_number
            flights[key].append(row)
            previous_suffix, previous_t = suffix, model_time
    return flights


def make_cases(
    flights: dict[str, list[dict[str, Any]]], *, horizon_s: float = 10.0,
    interval_s: float = 5.0, max_cases: int = 300,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    if any(finite(n) is None or n <= 0 for n in (horizon_s, interval_s)) or max_cases <= 0:
        raise ValueError("horizon, sample interval and case limit must be positive")
    grouped: dict[str, list[dict[str, Any]]] = {}
    for flight, rows in flights.items():
        times = [row["telemetry"]["model_time_s"] for row in rows]
        event = next(
            (t for row, t in zip(rows, times, strict=True) if row.get("stage") == "GO_AROUND"),
            None,
        )
        stopped = next(
            (t for row, t in zip(rows, times, strict=True) if row.get("stage") == "STOPPED"),
            None,
        )
        last_sample = -math.inf
        history_start = 0
        for index, (row, now) in enumerate(zip(rows, times, strict=True)):
            if event is not None and now >= event:
                break
            if row.get("stage") not in APPROACH_STAGES or row.get("armed") is not True:
                continue
            if now - last_sample < interval_s:
                continue
            positive = event is not None and 0 < event - now <= horizon_s
            if (
                not positive and times[-1] < now + horizon_s
                and not (stopped is not None and stopped >= now)
            ):
                # An unfinished observation window is not a negative label.
                continue
            while times[history_start] < now - 5.0:
                history_start += 1
            history = rows[history_start:index + 1]
            if now - times[history_start] < 1.0:
                continue
            state = flight_state(history)
            case = {
                "id": f"{flight}:{now:.3f}", "flight": flight,
                "trace_line": row["_trace_line"], "model_time_s": now,
                "label": positive, "label_source": "future recorded GO_AROUND transition",
                "seconds_until_event": round(event - now, 3) if event is not None else None,
                "state": state,
            }
            grouped.setdefault(flight, []).append(case)
            last_sample = now
    ordered = sorted(grouped, key=lambda name: hashlib.sha256(name.encode()).hexdigest())
    if len(ordered) < 2:
        raise ValueError("benchmark needs at least two eligible flight groups")
    if max_cases < len(ordered):
        raise ValueError("case limit must allow at least one sample per eligible flight")
    # Cap without using the labels; retain samples from every flight.
    cases = []
    for index in range(max(map(len, grouped.values()))):
        for flight in ordered:
            if index < len(grouped[flight]) and len(cases) < max_cases:
                cases.append(grouped[flight][index])
    # Group by the original session suffix, so a reset/gap cannot leak across splits.
    sessions = sorted(
        {name.rsplit("-", 1)[0] for name in ordered},
        key=lambda name: hashlib.sha256(name.encode()).hexdigest(),
    )
    if len(sessions) < 2:
        raise ValueError("benchmark needs at least two independent session identifiers")
    test_sessions = set(sessions[:max(1, math.ceil(len(sessions) * 0.3))])
    for case in cases:
        session = case["flight"].rsplit("-", 1)[0]
        case["split"] = "test" if session in test_sessions else "development"
    return cases, {
        "trace_flight_segments": len(flights), "eligible_flight_segments": len(grouped),
        "eligible_sessions": len(sessions),
        "eligible_cases_before_limit": sum(map(len, grouped.values())),
        "selected_cases": len(cases),
        "positive_cases": sum(case["label"] for case in cases),
        "flight_counts_by_split": dict(Counter(
            "test" if session in test_sessions else "development" for session in sessions
        )),
        "session_splits": {session: "test" if session in test_sessions else "development"
                           for session in sessions},
    }


def heuristic(state: dict[str, Any], *, project_s: float = 0.0) -> float:
    """A deliberately small arithmetic comparator, not the full landing controller."""
    values = dict(state["current"])
    for field in ("altitude_ft_agl", "airspeed_kts", "bank_deg"):
        slope = state["trends"].get(f"{field}_change_per_s")
        if values.get(field) is not None and slope is not None:
            values[field] += slope * project_s
    agl = values.get("altitude_ft_agl")
    if agl is None or agl > 500:
        return 0.0
    bank_limit = 15 if agl <= 150 else 20 if agl <= 300 else 25
    track_limit = 10 if agl <= 150 else 15 if agl <= 300 else 25
    speed_limit = 185 if agl <= 150 else 200 if agl <= 300 else 220
    if state["phase"] == "FINAL_TURN" and agl > 300:
        bank_limit = track_limit = 45
    target = state["guidance"].get("target_airspeed_kts")
    if target is not None:
        speed_limit = max(speed_limit, min(220, target + 10))
    speed, bank = values.get("airspeed_kts"), values.get("bank_deg")
    track = state["runway"].get("track_error_deg")
    return float(
        (speed is not None and speed > speed_limit)
        or (bank is not None and abs(bank) > bank_limit)
        or (track is not None and abs(track) > track_limit)
    )


def metrics(rows: list[tuple[bool, float]], *, threshold: float = 0.5) -> dict[str, Any]:
    if not rows:
        return {"count": 0}
    tp = sum(y and p >= threshold for y, p in rows)
    fp = sum(not y and p >= threshold for y, p in rows)
    fn = sum(y and p < threshold for y, p in rows)
    tn = len(rows) - tp - fp - fn
    positives = [p for y, p in rows if y]
    negatives = [p for y, p in rows if not y]
    auc = (
        sum((a > b) + 0.5 * (a == b) for a in positives for b in negatives)
        / (len(positives) * len(negatives)) if positives and negatives else None
    )
    bins = []
    for low in range(5):
        selected = [(y, p) for y, p in rows if min(4, int(p * 5)) == low]
        if selected:
            bins.append({"lower": low / 5, "upper": (low + 1) / 5,
                         "count": len(selected),
                         "predicted": statistics.mean(p for _, p in selected),
                         "observed": statistics.mean(int(y) for y, _ in selected)})
    return {
        "count": len(rows), "positive_count": len(positives),
        "threshold": threshold, "tp": tp, "fp": fp, "tn": tn, "fn": fn,
        "accuracy": (tp + tn) / len(rows),
        "precision": tp / (tp + fp) if tp + fp else None,
        "recall": tp / (tp + fn) if tp + fn else None,
        "false_positive_rate": fp / (fp + tn) if fp + tn else None,
        "brier": statistics.mean((p - int(y)) ** 2 for y, p in rows),
        "auroc": auc, "calibration_bins": bins,
        "ece_5_bins": sum(b["count"] * abs(b["predicted"] - b["observed"])
        for b in bins) / len(rows),
    }


def session_cluster_bootstrap_ci(
    cases: list[dict[str, Any]],
    score_fn: Any,
    *,
    resamples: int = 500,
    seed: int = 20261001,
) -> dict[str, Any]:
    """Session-level cluster bootstrap 95% CIs for correlated within-flight snapshots."""
    by_session: dict[str, list[tuple[bool, float]]] = {}
    for case in cases:
        score = score_fn(case)
        if score is None:
            continue
        session = case["flight"].rsplit("-", 1)[0]
        by_session.setdefault(session, []).append((bool(case["label"]), float(score)))
    sessions = sorted(by_session)
    if len(sessions) < 2:
        return {"sessions": len(sessions), "resamples": 0, "auroc": None, "brier": None}
    rng = random.Random(seed)
    aurocs: list[float] = []
    briers: list[float] = []
    n_sessions = len(sessions)
    for _ in range(resamples):
        sampled: list[tuple[bool, float]] = []
        for _idx in range(n_sessions):
            sampled.extend(by_session[sessions[rng.randrange(n_sessions)]])
        briers.append(statistics.mean((p - int(y)) ** 2 for y, p in sampled))
        positives = [p for y, p in sampled if y]
        negatives = [p for y, p in sampled if not y]
        if positives and negatives:
            aurocs.append(
                sum((a > b) + 0.5 * (a == b) for a in positives for b in negatives)
                / (len(positives) * len(negatives))
            )

    def _ci(values: list[float]) -> list[float] | None:
        if len(values) < 20:
            return None
        ordered = sorted(values)
        low = ordered[int(0.025 * (len(ordered) - 1))]
        high = ordered[int(0.975 * (len(ordered) - 1))]
        return [round(low, 4), round(high, 4)]

    return {
        "sessions": n_sessions,
        "resamples": resamples,
        "auroc": _ci(aurocs),
        "brier": _ci(briers),
    }


def summarize(
    cases: list[dict[str, Any]], predictions: list[dict[str, Any]],
    *, horizon_s: float, threshold: float,
) -> dict[str, Any]:
    by_id = {row["id"]: row for row in predictions}
    scorers = {
        "always_no_event": lambda _case: 0.0,
        "current_envelope_heuristic": lambda case: heuristic(case["state"]),
        "linear_projection_heuristic": lambda case: heuristic(case["state"], project_s=horizon_s),
        "jev": lambda case: by_id.get(case["id"], {}).get("advice", {}).get(
            "go_around_probability"
        ),
    }
    summary = {}
    for name, score in scorers.items():
        result = {}
        for split in ("development", "test", "all"):
            selected = [case for case in cases if split == "all" or case["split"] == split]
            pairs = [(case["label"], score(case)) for case in selected if score(case) is not None]
            split_metrics = metrics(pairs, threshold=threshold)
            if pairs:
                split_metrics["cluster_bootstrap_95ci"] = session_cluster_bootstrap_ci(
                    selected, score,
                )
            result[split] = split_metrics
        warnings: dict[str, float] = {}
        positive_flights = {case["flight"] for case in cases if case["label"]}
        false_alarm_flights = set()
        for case in cases:
            p = score(case)
            if p is None or p < threshold:
                continue
            if case["label"]:
                warnings[case["flight"]] = max(
                    warnings.get(case["flight"], 0), case["seconds_until_event"],
                )
            else:
                false_alarm_flights.add(case["flight"])
        result["event_summary"] = {
            "flights_with_positive_windows": len(positive_flights),
            "flights_warned_within_horizon": len(warnings),
            "flights_with_out_of_horizon_alarms": len(false_alarm_flights),
            "warning_lead_s_by_flight": warnings,
            "median_warning_lead_s": statistics.median(warnings.values()) if warnings else None,
            "note": "Relative to recorded GO_AROUND onset; alarms outside the horizon count false.",
        }
        summary[name] = result
    successful = [row["advice"] for row in predictions if "advice" in row]
    latencies = sorted(row["latency_ms"] for row in successful)
    tokens = sum(row["input_tokens"] for row in successful)
    summary["api"] = {
        "attempted": len(predictions), "successful": len(successful),
        "failed": sum("error" in row for row in predictions),
        "coverage_of_selected_cases": len(successful) / len(cases),
        "latency_ms": {
            "p50": statistics.median(latencies) if latencies else None,
            "p95": latencies[max(0, math.ceil(len(latencies) * 0.95) - 1)] if latencies else None,
            "max": max(latencies) if latencies else None,
            "first_success": successful[0]["latency_ms"] if successful else None,
        },
        "input_tokens": tokens, "output_tokens": sum(row["output_tokens"] for row in successful),
        "estimated_successful_call_cost_usd": tokens / 1_000_000 * INPUT_USD_PER_MILLION,
        "pricing_note": "Published 2026-09-30 input rate; excludes unknown usage on failed calls.",
    }
    return summary


def write_json(path: Path, value: Any) -> None:
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def benchmark(
    trace: Path, output: Path, *, dry_run: bool = False, model: str = MODEL,
    horizon_s: float = 10.0, interval_s: float = 5.0, max_cases: int = 300,
    threshold: float = 0.5, timeout_s: float = 5.0,
) -> dict[str, Any]:
    if finite(threshold) is None or not 0 <= threshold <= 1:
        raise ValueError("probability threshold must be between zero and one")
    before = digest_file(trace)
    flights = read_flights(trace)
    if before != digest_file(trace):
        raise ValueError("trace changed during preparation; use a finished recording")
    cases, inventory = make_cases(
        flights, horizon_s=horizon_s, interval_s=interval_s, max_cases=max_cases,
    )
    output.mkdir(parents=True, exist_ok=False)
    cases_path = output / "cases.ndjson"
    cases_path.write_text(
        "".join(json.dumps(c, allow_nan=False) + "\n" for c in cases), encoding="utf-8"
    )
    request_questions = questions(horizon_s)
    write_json(output / "questions.json", request_questions)
    report = {
        "schema_version": 1, "status": "prepared", "model": model,
        "trace": str(trace.resolve()), "trace_sha256": before,
        "cases_sha256": digest_file(cases_path),
        "questions_sha256": digest_file(output / "questions.json"),
        "source_sha256": {path.name: digest_file(path) for path in (
            Path(__file__), Path(__file__).with_name("typesafe_advisor.py"),
        )},
        "inventory": inventory,
        "protocol": {"horizon_s": horizon_s, "sample_interval_s": interval_s,
                     "history_s": 5.0, "threshold": threshold,
                     "split": "30% of session IDs by SHA-256 order; no session crosses splits",
                     "tuning": "No prompt, model or threshold tuning during this run"},
        "limitations": [
            "Labels predict a recorded controller transition, not the correct piloting decision.",
            "Flights include historical controller versions and similar starting conditions.",
            "Samples within a flight are correlated; the number of flights limits confidence.",
            "Heuristics approximate selected limits, not the complete historical controller.",
            "Main-concern categories have no independent labels and are not accuracy-scored.",
            "This evaluates advice only, not closed-loop improvement or autonomous flight.",
        ],
    }
    predictions: list[dict[str, Any]] = []
    report["metrics"] = summarize(cases, predictions, horizon_s=horizon_s, threshold=threshold)
    write_json(output / "report.json", report)
    if dry_run:
        report["status"] = "offline_baselines_only"
        write_json(output / "report.json", report)
        return report
    try:
        client = TypeSafeAdvisor(model=model, timeout_s=timeout_s)
    except AdvisorError as exc:
        report.update(status="api_not_run", error=str(exc))
        write_json(output / "report.json", report)
        return report
    consecutive_errors = 0
    report["status"] = "running"
    try:
        with (output / "predictions.ndjson").open("x", encoding="utf-8") as stream:
            for index, case in enumerate(cases, 1):
                started = time.perf_counter()
                prediction = {"id": case["id"]}
                try:
                    # Crucially, neither the label nor future event time is sent.
                    prediction["advice"] = client.evaluate(
                        case["state"], horizon_s=horizon_s,
                    ).as_dict()
                    consecutive_errors = 0
                except AdvisorError as exc:
                    prediction.update(error=str(exc),
                                      elapsed_ms=round((time.perf_counter() - started) * 1000, 3))
                    consecutive_errors += 1
                predictions.append(prediction)
                stream.write(json.dumps(prediction, allow_nan=False) + "\n")
                stream.flush()
                if index == 1 or index % 10 == 0 or index == len(cases):
                    print(f"TypeSafe replay: {index}/{len(cases)} cases", flush=True)
                if consecutive_errors >= 3 or "HTTP 401" in prediction.get("error", ""):
                    report["status"] = "api_failed"
                    break
            else:
                has_errors = any("error" in p for p in predictions)
                report["status"] = "partial" if has_errors else "completed"
    except KeyboardInterrupt:
        report["status"] = "interrupted"
    finally:
        report["metrics"] = summarize(cases, predictions, horizon_s=horizon_s, threshold=threshold)
        write_json(output / "report.json", report)
    return report
