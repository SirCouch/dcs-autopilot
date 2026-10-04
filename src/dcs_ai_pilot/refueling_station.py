"""Read-only scoring of observed precontact motion during acknowledged control.

Finishing a timer or entering COMPLETE after a breakaway is not station keeping.
Geometry comes from the independent capture, not a controller's success label.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

from .models import Vec3
from .refueling import norm, relative_state, sub
from .refueling_feed import parse_frame
from .refueling_shadow import RELAY_MARKER

PRECONTACT_STATION = Vec3(-65, -12, 0)


def assess_station(capture_lines: list[str], session_rows: list[dict], *,
                   tanker_id: str, target: Vec3 = PRECONTACT_STATION) -> dict:
    """Require three continuous seconds within 2 m and 0.4 m/s, ending stable."""
    acknowledged = [row for row in session_rows if (
        row.get("armed") is True and row.get("control_active") is True
        and row.get("control_proof", {}).get("acknowledged") is True
        and row.get("control_proof", {}).get("session_matches") is True
        and isinstance(row.get("telemetry", {}).get("model_time_s"), (int, float)))]
    stages, interruptions, started, released = [], [], False, False
    for row in session_rows:
        started = started or row.get("armed") is True
        if not started:
            continue  # A disarmed preparation failure precedes the trial's reset.
        if row.get("last_error"):
            interruptions.append({"model_time_s": row.get("telemetry", {}).get("model_time_s"),
                                  "reason": row["last_error"]})
        if row.get("armed") is False and not released:
            released = True
            reason = row.get("last_disarm_reason")
            if reason not in {"refueling trial duration reached; control released",
                              "refueling separation complete; control released"}:
                interruptions.append({
                    "model_time_s": row.get("telemetry", {}).get("model_time_s"),
                    "reason": reason or "control released without a normal refueling completion",
                })
        stage = (row.get("refueling_profile") or {}).get("stage")
        if stage and (not stages or stage != stages[-1]["stage"]):
            stages.append({"stage": stage,
                           "model_time_s": row.get("telemetry", {}).get("model_time_s")})
    samples, errors, seen = [], [], set()
    mission = None
    for line in capture_lines:
        if RELAY_MARKER not in line:
            continue
        try:
            frame = parse_frame(line.split(RELAY_MARKER, 1)[1], 0)
            obs = frame.observation
            if obs.tanker.unit_id != tanker_id:
                continue
            identity = (obs.mission_id, obs.receiver_id)
            if mission is not None and mission != identity:
                raise ValueError("station capture changed mission or receiver")
            mission = identity
            if obs.sequence in seen:
                continue
            seen.add(obs.sequence)
            # Control proof must be near the independent sample and belong to
            # the current session. An old acknowledgement cannot bridge a gap.
            nearby = [row for row in acknowledged
                      if abs(row["telemetry"]["model_time_s"]-obs.model_time) <= .075]
            if not nearby:
                continue
            state = relative_state(frame.ownship, obs.tanker)
            p, v = state.position_m, state.velocity_mps
            error, speed = norm(sub(p, target)), norm(v)
            samples.append({"model_time_s": obs.model_time,
                            "position_m": {"x": p.x, "y": p.y, "z": p.z},
                            "velocity_mps": {"x": v.x, "y": v.y, "z": v.z},
                            "station_error_m": error, "relative_speed_mps": speed,
                            "stable": error < 2 and speed < .4})
        except (ValueError, TypeError, KeyError) as exc:
            errors.append(str(exc))
    dwell, longest, previous = 0.0, 0.0, None
    for sample in samples:
        gap = None if previous is None else sample["model_time_s"]-previous["model_time_s"]
        if gap is not None and gap <= 0:
            errors.append("station capture time did not advance")
        if (sample["stable"] and previous is not None and previous["stable"]
                and gap is not None and 0 < gap <= .15):
            dwell += gap
        else:
            dwell = 0.0
        longest = max(longest, dwell)
        previous = sample
    checks = {
        "acknowledged_independent_samples": bool(samples),
        "capture_valid": not errors,
        "no_breakaway_or_fault": not interruptions and not any(
            s["stage"] in {"BREAKAWAY", "FAULT"} for s in stages),
        "continuous_stable_dwell": longest >= 3.0-1e-6,
        "ends_stable": bool(samples) and samples[-1]["stable"],
    }
    return {"passed": all(checks.values()), "checks": checks,
            "live_refueling_qualified": False,
            "criteria": {"station_error_m_below": 2, "relative_speed_mps_below": .4,
                         "continuous_dwell_s": 3, "max_observation_gap_s": .15},
            "acknowledged_samples": len(samples), "stages": stages, "errors": errors,
            "control_interruptions": interruptions,
            "longest_stable_dwell_s": longest,
            "maximum_station_error_m": max((s["station_error_m"] for s in samples), default=None),
            "maximum_relative_speed_mps": max((s["relative_speed_mps"] for s in samples),
                                               default=None),
            "first_sample": samples[0] if samples else None,
            "last_sample": samples[-1] if samples else None}


def assess_trial(directory: Path) -> dict:
    """Reassess saved evidence without opening any simulator or control socket."""
    setup = json.loads((directory/"setup.json").read_text(encoding="utf-8"))
    capture, session = directory/"attempt-001.ndjson", directory/"attempt-001-session.ndjson"
    result = assess_station(
        capture.read_text(encoding="utf-8").splitlines(),
        [json.loads(line) for line in session.read_text(encoding="utf-8").splitlines()],
        tanker_id=setup["tanker_id"])
    result["source_sha256"] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                               for p in (capture, session, directory/"setup.json")}
    return result
