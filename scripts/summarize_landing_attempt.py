"""Summarize a live landing attempt log (live_al_dhafra_landing.py output).

Prints stage changes with height, speed and runway-relative position, plus the
runway-length facts the landing used: break point, touchdown aim point, where
the jet broke, touched down, first braked and stopped.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def _get(mapping: object, *path: str) -> object:
    for key in path:
        if not isinstance(mapping, dict):
            return None
        mapping = mapping.get(key)
    return mapping


def rows(path: Path) -> list[dict]:
    result = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if line.startswith("{"):
            try:
                result.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return result


def sample(record: dict) -> dict:
    payload = record.get("payload") or {}
    telemetry = payload.get("telemetry") or {}
    recovery = payload.get("overhead_recovery") or {}
    guidance = recovery.get("guidance") or {}
    pattern = guidance.get("pattern_guidance") or {}
    relative = payload.get("runway_relative") or guidance.get("runway_relative") or {}

    def metres(value: object) -> float | None:
        return value * 1852.0 if isinstance(value, (int, float)) else None

    return {
        "event": record.get("event"),
        "time": record.get("time"),
        "armed": payload.get("armed"),
        "stage": pattern.get("control_stage") or guidance.get("control_stage"),
        "phase": pattern.get("trainer_phase") or guidance.get("trainer_phase"),
        "agl_ft": telemetry.get("altitude_ft_agl"),
        "ias_kts": telemetry.get("airspeed_kts"),
        "ground_speed_kts": telemetry.get("ground_speed_kts"),
        "along_m": metres(relative.get("along_nm")),
        "lateral_m": metres(relative.get("lateral_nm")),
        "wheel_brake": pattern.get("wheel_brake", _get(payload, "last_axes", "wheel_brake")),
        "go_around": pattern.get("go_around_reason") or guidance.get("go_around_reason"),
        "disarm": payload.get("last_disarm_reason"),
        "error": payload.get("last_error"),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--all", action="store_true", help="print every status line")
    args = parser.parse_args()
    records = rows(args.log)
    if not records:
        raise SystemExit("no JSON records")
    start = records[0].get("time") or 0.0
    previous = None
    facts: dict[str, object] = {}
    for record in records:
        s = sample(record)
        key = (s["event"], s["stage"], s["phase"], s["armed"], s["go_around"], s["wheel_brake"])
        if args.all or key != previous or s["event"] != "STATUS":
            def number(value: object, digits: int = 0) -> str:
                return "-" if not isinstance(value, (int, float)) else f"{value:.{digits}f}"
            print(f"{(s['time'] or start) - start:7.1f}s {s['event']:<14} armed={s['armed']!s:<5} "
                  f"stage={s['stage']!s:<18} phase={s['phase']!s:<12} "
                  f"agl={number(s['agl_ft'])}ft ias={number(s['ias_kts'])}kt "
                  f"gs={number(s['ground_speed_kts'])}kt along={number(s['along_m'])}m "
                  f"lat={number(s['lateral_m'])}m brake={s['wheel_brake']}"
                  + (f" GO-AROUND: {s['go_around']}" if s["go_around"] else "")
                  + (f" disarm: {s['disarm']}" if s["event"] != "STATUS" and s["disarm"] else "")
                  + (f" error: {s['error']}" if s["error"] else ""))
            previous = key
        stage = s["stage"]
        if stage == "BREAK" and "break_along_m" not in facts:
            facts["break_along_m"] = s["along_m"]
        if stage == "TOUCHDOWN" and "touchdown_along_m" not in facts:
            facts["touchdown_along_m"] = s["along_m"]
            facts["touchdown_ias_kts"] = s["ias_kts"]
        if s["wheel_brake"] and "first_brake_gs_kts" not in facts:
            facts["first_brake_gs_kts"] = s["ground_speed_kts"]
            facts["first_brake_along_m"] = s["along_m"]
        if stage in {"ROLLOUT", "STOPPED"}:
            facts["last_rollout_along_m"] = s["along_m"]
            facts["last_rollout_gs_kts"] = s["ground_speed_kts"]
    print("facts:", json.dumps(facts))


if __name__ == "__main__":
    main()
