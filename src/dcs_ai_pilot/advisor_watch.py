"""Observe the existing landing trace in a separate process; emit advice only."""

from __future__ import annotations

import json
import math
import time
from collections import deque
from pathlib import Path
from typing import Any

from .typesafe_advisor import APPROACH_STAGES, AdvisorError, TypeSafeAdvisor, finite, flight_state


def advice_is_current(
    requested: dict[str, Any], current: dict[str, Any], *, now: float, max_age_s: float,
) -> bool:
    """A fresh current feed cannot make an old request or old phase current again."""
    requested_time, current_time = finite(requested.get("time")), finite(current.get("time"))
    request_t = finite((requested.get("telemetry") or {}).get("model_time_s"))
    current_t = finite((current.get("telemetry") or {}).get("model_time_s"))
    if any(value is None for value in (requested_time, current_time, request_t, current_t)):
        return False
    return bool(
        requested.get("armed") is True and current.get("armed") is True
        and (requested.get("proof") or {}).get("session_suffix")
        and (requested.get("proof") or {}).get("session_suffix")
        == (current.get("proof") or {}).get("session_suffix")
        and requested.get("stage") == current.get("stage")
        and current.get("stage") in APPROACH_STAGES
        and 0 <= now - requested_time <= max_age_s
        and 0 <= now - current_time <= max_age_s
        and 0 <= current_t - request_t <= max_age_s
    )


def watch(
    trace: Path, output: Path, *, client: TypeSafeAdvisor, duration_s: float = 60.0,
    interval_s: float = 5.0, max_age_s: float = 2.0,
) -> int:
    if any(finite(n) is None or n <= 0 for n in (duration_s, interval_s, max_age_s)):
        raise ValueError("watch durations must be positive and finite")
    output.parent.mkdir(parents=True, exist_ok=True)
    history: deque[dict[str, Any]] = deque(maxlen=200)
    generation = 0
    failures = 0
    with trace.open(encoding="utf-8") as source, output.open("x", encoding="utf-8") as sink:
        # Do not send an old flight to the cloud when starting a live observer.
        source.seek(0, 2)

        def drain() -> None:
            nonlocal generation
            if trace.stat().st_size < source.tell():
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
                    t = finite((row.get("telemetry") or {}).get("model_time_s"))
                    suffix = (row.get("proof") or {}).get("session_suffix")
                    if t is None or not isinstance(suffix, str) or not suffix:
                        raise ValueError("incomplete trace row")
                except (ValueError, AttributeError):
                    history.clear()
                    generation += 1
                    continue
                if history:
                    prior = history[-1]
                    prior_t = prior["telemetry"]["model_time_s"]
                    if (
                        suffix != prior["proof"]["session_suffix"]
                        or not 0 < t - prior_t <= 1.0
                    ):
                        history.clear()
                        generation += 1
                history.append(row)
                while history and history[0]["telemetry"]["model_time_s"] < t - 5.0:
                    history.popleft()

        started, last_request = time.monotonic(), -math.inf
        print("TypeSafe observer: reading new trace rows only; no control authority", flush=True)
        try:
            while time.monotonic() - started < duration_s:
                drain()
                now = time.monotonic()
                if history and now - last_request >= interval_s:
                    requested = history[-1]
                    if advice_is_current(
                        requested, requested, now=time.time(), max_age_s=max_age_s,
                    ):
                        last_request = now
                        request_generation = generation
                        state = flight_state(list(history))
                        record: dict[str, Any] = {"event": "advice", "state": state}
                        try:
                            advice = client.evaluate(state)
                            drain()
                            valid = bool(
                                history and generation == request_generation
                                and advice_is_current(
                                    requested, history[-1], now=time.time(), max_age_s=max_age_s,
                                )
                            )
                            record.update(advice=advice.as_dict(), current=valid)
                            if not valid:
                                record["event"] = "discarded_stale_advice"
                            failures = 0
                        except AdvisorError as exc:
                            record.update(event="adviser_error", error=str(exc), current=False)
                            failures += 1
                        sink.write(json.dumps(record, allow_nan=False) + "\n")
                        sink.flush()
                        print(
                            json.dumps({k: v for k, v in record.items() if k != "state"}),
                            flush=True,
                        )
                        if failures >= 3 or "HTTP 401" in record.get("error", ""):
                            return 2
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
    return 0
