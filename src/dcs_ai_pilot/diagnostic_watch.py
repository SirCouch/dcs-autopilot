"""Tail new local trace rows and emit expiring experimental advice; no DCS I/O."""

from __future__ import annotations

import json
import math
import os
import time
from collections import deque
from pathlib import Path
from typing import Any

from .advisory_matrix import MatrixPolicy, compose_decision, rules_decision
from .approach_facts import build_facts, cloud_state, response_applicability
from .diagnostic_advisor import DiagnosticAdvisor
from .diagnostic_benchmark import eligible_dimensions, facts_hash
from .typesafe_advisor import MODEL, AdvisorError, finite


def applicability(
    requested: dict[str, Any], current: dict[str, Any], *, now: float,
    max_age_s: float, same_generation: bool = True,
) -> dict[str, Any]:
    result = response_applicability(requested, current, now=now, max_age_s=max_age_s)
    reasons = list(result["reasons"])
    if not same_generation:
        reasons.append("trace_generation_changed")
    if current.get("guard", {}).get("active") is True:
        reasons.append("current_guard_active")
    return {"applicable": result["applicable"] and not reasons,
            "reasons": list(dict.fromkeys(reasons))}


def watch(
    trace: Path, output: Path, *, rules_only: bool = False,
    client: DiagnosticAdvisor | None = None, model: str = MODEL, timeout_s: float = 5.0,
    duration_s: float = 60.0, interval_s: float = 5.0, max_age_s: float = 2.0,
) -> int:
    if any(finite(n) is None or n <= 0 for n in (
        duration_s, interval_s, max_age_s, timeout_s,
    )):
        raise ValueError("watch durations must be positive and finite")
    output.parent.mkdir(parents=True, exist_ok=True)
    policy = MatrixPolicy()
    history: deque[dict[str, Any]] = deque(maxlen=500)
    generation = 0
    failures = 0
    active: dict[str, Any] | None = None
    last_snapshot: tuple[str, tuple[str, ...]] | None = None
    with trace.open(encoding="utf-8-sig") as source, output.open("x", encoding="utf-8") as sink:
        # Startup must never upload a previous flight or previously recorded rows.
        source.seek(0, 2)

        def emit(record: dict[str, Any]) -> None:
            record.update(
                logged_at_wall_s=time.time(), mode="diagnostics", experimental=True,
                policy_version=policy.policy_version,
            )
            sink.write(json.dumps(record, allow_nan=False) + "\n")
            sink.flush()
            print(json.dumps({key: value for key, value in record.items()
                              if key not in {"facts", "request_facts", "advice"}}), flush=True)

        def drain() -> None:
            nonlocal generation, source
            path_stat, open_stat = trace.stat(), os.fstat(source.fileno())
            if (path_stat.st_dev, path_stat.st_ino) != (open_stat.st_dev, open_stat.st_ino):
                source.close()
                source = trace.open(encoding="utf-8-sig")
                history.clear()
                generation += 1
            elif path_stat.st_size < source.tell():
                source.seek(0)
                history.clear()
                generation += 1
            while True:
                position = source.tell()
                line = source.readline()
                if not line or not line.endswith("\n"):
                    source.seek(position)
                    return
                try:
                    row = json.loads(line)
                    telemetry = row.get("telemetry") or {}
                    model_time = finite(telemetry.get("model_time_s"))
                    suffix = (row.get("proof") or {}).get("session_suffix")
                    if model_time is None or not isinstance(suffix, str) or not suffix:
                        raise ValueError("incomplete trace row")
                except (ValueError, AttributeError, TypeError):
                    history.clear()
                    generation += 1
                    continue
                if history:
                    prior = history[-1]
                    if (
                        suffix != prior["proof"]["session_suffix"]
                        or not 0 < model_time - prior["telemetry"]["model_time_s"] <= 1.0
                    ):
                        history.clear()
                        generation += 1
                history.append(row)
                while history and history[0]["telemetry"]["model_time_s"] < model_time - 5.0:
                    history.popleft()

        started, last_request = time.monotonic(), -math.inf
        print("Diagnostic observer: new trace rows only; experimental advice, no control authority",
              flush=True)
        try:
            while time.monotonic() - started < duration_s:
                drain()
                facts = build_facts(list(history))
                now_wall = time.time()
                state_hash = facts_hash(facts)
                preflight = applicability(facts, facts, now=now_wall, max_age_s=max_age_s)
                snapshot_wall = finite(facts.get("provenance", {}).get("wall_time_s"))
                expires_at = None if snapshot_wall is None else snapshot_wall + max_age_s
                if active is not None:
                    valid = applicability(
                        active["request_facts"], facts, now=now_wall, max_age_s=max_age_s,
                        same_generation=active["generation"] == generation,
                    )
                    if not valid["applicable"]:
                        emit({
                            "event": "advice_invalidated", "current": False,
                            "request_facts_sha256": active["request_facts_sha256"],
                            "current_facts_sha256": state_hash,
                            "requested_at_wall_s": active["requested_at_wall_s"],
                            "expires_at_wall_s": active["expires_at_wall_s"],
                            "invalidation_reasons": valid["reasons"],
                            "decision": compose_decision(
                                facts, policy=policy, failure_reason="advice_invalidated",
                            ),
                        })
                        active = None
                snapshot_key = state_hash, tuple(preflight["reasons"])
                if snapshot_key != last_snapshot:
                    emit({
                        "event": "rules_snapshot", "current": False,
                        "facts": facts, "current_facts_sha256": state_hash,
                        "expires_at_wall_s": expires_at,
                        "invalidation_reasons": preflight["reasons"],
                        "decision": (rules_decision(facts, policy) if preflight["applicable"]
                                     else compose_decision(
                                         facts, policy=policy,
                                         failure_reason="rules_snapshot_invalid",
                                     )),
                    })
                    last_snapshot = snapshot_key
                now = time.monotonic()
                if (
                    not rules_only and now - last_request >= interval_s
                    and eligible_dimensions(facts) and preflight["applicable"]
                ):
                    # Explicitly revoke prior success before a synchronous request can block.
                    if active is not None:
                        emit({
                            "event": "advice_invalidated", "current": False,
                            "request_facts_sha256": active["request_facts_sha256"],
                            "current_facts_sha256": state_hash,
                            "requested_at_wall_s": active["requested_at_wall_s"],
                            "expires_at_wall_s": active["expires_at_wall_s"],
                            "invalidation_reasons": ["replacement_request_pending"],
                            "decision": compose_decision(
                                facts, policy=policy, failure_reason="replacement_request_pending",
                            ),
                        })
                        active = None
                    last_request = now
                    request_generation = generation
                    requested_at = time.time()
                    requested = facts
                    record: dict[str, Any] = {
                        "event": "advice", "request_facts": requested,
                        "request_facts_sha256": state_hash,
                        "requested_at_wall_s": requested_at, "current": False,
                        "expires_at_wall_s": expires_at,
                    }
                    request_started = time.perf_counter()
                    try:
                        if client is None:
                            client = DiagnosticAdvisor(model=model, timeout_s=timeout_s)
                        advice = client.evaluate(cloud_state(requested)).as_dict()
                        completed_at = time.time()
                        drain()
                        facts = build_facts(list(history))
                        validated_at = time.time()
                        valid = applicability(
                            requested, facts, now=validated_at, max_age_s=max_age_s,
                            same_generation=request_generation == generation,
                        )
                        record.update(
                            advice=advice, completed_at_wall_s=completed_at,
                            validated_at_wall_s=validated_at,
                            current_facts_sha256=facts_hash(facts),
                            current=valid["applicable"], invalidation_reasons=valid["reasons"],
                            decision=compose_decision(
                                facts, diagnostics=advice if valid["applicable"] else None,
                                policy=policy,
                                failure_reason=(None if valid["applicable"]
                                                else "inapplicable_response"),
                            ),
                        )
                        if valid["applicable"]:
                            active = {
                                "request_facts": requested, "request_facts_sha256": state_hash,
                                "requested_at_wall_s": requested_at,
                                "expires_at_wall_s": expires_at,
                                "generation": request_generation,
                            }
                        else:
                            active = None
                            record["event"] = "discarded_stale_advice"
                        failures = 0
                    except AdvisorError as exc:
                        # A failed call cannot preserve a previous successful status.
                        active = None
                        failures += 1
                        drain()
                        facts = build_facts(list(history))
                        record.update(
                            event="adviser_error", error=str(exc), completed_at_wall_s=time.time(),
                            current_facts_sha256=facts_hash(facts),
                            invalidation_reasons=["diagnostic_request_failed"],
                            decision=compose_decision(
                                facts, policy=policy, failure_reason="diagnostic_request_failed",
                            ),
                        )
                    record["elapsed_ms"] = round((time.perf_counter() - request_started) * 1000, 3)
                    emit(record)
                    if failures >= 3 or any(code in record.get("error", "")
                                            for code in ("HTTP 401", "HTTP 403")):
                        return 2
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
        finally:
            if active is not None:
                emit({"event": "observer_stopped", "current": False,
                      "request_facts_sha256": active["request_facts_sha256"],
                      "expires_at_wall_s": active["expires_at_wall_s"],
                      "invalidation_reasons": ["observer_stopped"],
                      "decision": compose_decision(
                          build_facts(list(history)), policy=policy,
                          failure_reason="observer_stopped",
                      )})
            source.close()
    return 0
