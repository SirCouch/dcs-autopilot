"""Record and assess one offline qualification flight without activating control."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

from dcs_ai_pilot.practice import PracticeClient

ROOT = Path(__file__).resolve().parents[1]
MISSION_HASH = "D907915904ED7B9903FD974190A12DAAF255877DB3DE5459C806AA905F6B53CE"
BREAK_STAGES = {"BREAK_ENTRY", "CLOSED_BREAK_ENTRY", "BREAK", "BREAK_ROLLOUT"}


def source_signature() -> str:
    digest = hashlib.sha256()
    files = sorted((ROOT / "src/dcs_ai_pilot").glob("*.py"))
    files += sorted((ROOT / "dcs").glob("DCSAIPilot*.lua"))
    for path in files:
        digest.update(path.relative_to(ROOT).as_posix().encode() + b"\0")
        digest.update(path.read_bytes())
    return digest.hexdigest()


def snapshot(log: Path) -> dict:
    state = PracticeClient().request()
    state.pop("ticket", None)
    if not (state["offline"] and state["paused"] and state["aircraft_present"]):
        raise ValueError("qualification snapshot requires a paused offline F-16 cockpit")
    if state["player_unit"] not in {str(n) for n in range(1, 10)}:
        raise ValueError("unexpected playable unit")
    mission_hash = hashlib.sha256(Path(state["mission"]).read_bytes()).hexdigest().upper()
    if mission_hash != MISSION_HASH:
        raise ValueError("mission differs from the nine-slot inventory")
    result = {
        "source_sha256": source_signature(),
        "mission_sha256": mission_hash,
        "practice": state,
    }
    log.with_suffix(".meta.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    return result


def assess(log: Path) -> dict:
    raw = log.read_bytes()
    encoding = "utf-16" if raw.startswith((b"\xff\xfe", b"\xfe\xff")) else "utf-8-sig"
    events = []
    for line in raw.decode(encoding).splitlines():
        try:
            events.append(json.loads(line))
        except ValueError:
            continue
    statuses = [e["payload"] for e in events if isinstance(e.get("payload"), dict)]
    final = next((e["payload"] for e in reversed(events) if e["event"] == "DISARMED"), {})
    suffix = next(
        (
            s["control_proof"]["session_suffix"]
            for s in reversed(statuses)
            if (s.get("control_proof") or {}).get("session_suffix")
        ),
        None,
    )
    rows = []
    if suffix:
        with (ROOT / "logs/live_landing_trace.ndjson").open(encoding="utf-8") as stream:
            for line in stream:
                if suffix not in line:
                    continue
                row = json.loads(line)
                if (row.get("proof") or {}).get("session_suffix") == suffix and row.get(
                    "telemetry"
                ):
                    rows.append(row)
    break_rows = [r for r in rows if r.get("stage") in BREAK_STAGES]
    ground_rows = [r for r in rows if r.get("stage") in {"TOUCHDOWN", "ROLLOUT", "STOPPED"}]
    touchdown = next(
        (
            s["mission"]["touchdown"]
            for s in statuses
            if isinstance(s.get("mission"), dict) and s["mission"].get("touchdown")
        ),
        None,
    )
    groups: list[dict] = []
    for index in range(3, len(break_rows) - 3):
        a, t, b = (break_rows[index + offset]["telemetry"] for offset in (-3, 0, 3))
        dt = b["model_time_s"] - a["model_time_s"]
        if not 0 < dt < 1.5:
            continue
        acceleration = (b["vertical_speed_fpm"] - a["vertical_speed_fpm"]) * 0.3048 / 60 / dt
        load = (1 + acceleration / 9.80665) / max(0.3, math.cos(math.radians(t["bank_deg"])))
        if load <= 2.5:
            continue
        now = t["model_time_s"]
        if not groups or now - groups[-1]["end_s"] > 2:
            groups.append({"start_s": now, "end_s": now, "peak_estimated_g": load})
        else:
            groups[-1]["end_s"] = now
            groups[-1]["peak_estimated_g"] = max(groups[-1]["peak_estimated_g"], load)
    peak_aoa = max((r["telemetry"]["aoa_deg"] for r in break_rows), default=None)
    peak_ground_agl = max((r["telemetry"]["altitude_ft_agl"] for r in ground_rows), default=None)
    position = (final.get("runway_relative") or {}).get("position") or {}
    speed = (final.get("telemetry") or {}).get("ground_speed_kts")
    metadata_path = log.with_suffix(".meta.json")
    metadata = json.loads(metadata_path.read_text()) if metadata_path.exists() else {}
    checks = {
        "completed_and_disarmed": final.get("armed") is False
        and final.get("last_disarm_reason") == "landing profile completed and aircraft stopped"
        and final.get("last_error") is None,
        "stopped_on_runway": speed is not None
        and speed <= 1
        and position.get("inside_runway_footprint") is True,
        "one_break_load_group": len(groups) == 1,
        "break_aoa_below_15_deg": peak_aoa is not None and peak_aoa < 15,
        "touchdown_sink_at_most_250_fpm": touchdown is not None
        and 0 <= touchdown["sink_fpm"] <= 250,
        "no_telemetry_rebound_above_10_ft": peak_ground_agl is not None and peak_ground_agl <= 10,
        "unchanged_controller": metadata.get("source_sha256") == source_signature(),
        "verified_mission": metadata.get("mission_sha256") == MISSION_HASH,
    }
    result = {
        "attempt": str(log),
        "slot": (metadata.get("practice") or {}).get("player_unit"),
        "session_suffix": suffix,
        "source_sha256": metadata.get("source_sha256"),
        "checks": checks,
        "qualified": all(checks.values()),
        "break_peak_aoa_deg": peak_aoa,
        "break_load_groups": groups,
        "touchdown": touchdown,
        "maximum_after_touchdown_agl_ft": peak_ground_agl,
        "final_telemetry": final.get("telemetry"),
        "final_runway_position": position,
        "last_disarm_reason": final.get("last_disarm_reason"),
        "last_error": final.get("last_error"),
        "measurement_note": (
            "Load is inferred from vertical acceleration and bank; "
            "rebound is a telemetry observation."
        ),
    }
    log.with_suffix(".result.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("snapshot", "assess"))
    parser.add_argument("log", type=Path)
    parser.add_argument("--strict", action="store_true")
    args = parser.parse_args()
    result = snapshot(args.log) if args.mode == "snapshot" else assess(args.log)
    print(json.dumps(result, indent=2))
    raise SystemExit(2 if args.strict and not result.get("qualified") else 0)
