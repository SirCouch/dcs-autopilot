"""Read-only export timing analysis; no control authority or freshness override."""

from __future__ import annotations

import json
import math

TIMING_MARKER = "DCS_AI_PILOT_EXPORT_TIMING|"
CALLBACK_FIELDS = (
    "frame_gap_s", "frame_model_gap_s", "previous_before_s", "pilot_before_s",
    "previous_after_s", "pilot_after_s",
)
DURATION_FIELDS = (*CALLBACK_FIELDS, "frame_work_s", "between_callbacks_s")


def parse_export_timing(packet: str) -> dict:
    """Decode the separate Lua diagnostic record, never a telemetry packet."""
    row = json.loads(packet)
    if (not isinstance(row, dict) or row.get("schema") != "DCSAI_EXPORT_TIMING/1"
            or row.get("clock") != "socket.gettime"):
        raise ValueError("unsupported export timing record")
    for key in ("frame_work_s", "between_callbacks_s"):
        # Early diagnostic records lacked the Before-to-After measurement.
        # Missing evidence is unknown, never a zero-duration native frame.
        if key not in row:
            row[key] = None
    fields = ("wall_time_s", "model_time_s", *CALLBACK_FIELDS,
              *(key for key in ("frame_work_s", "between_callbacks_s") if row[key] is not None))
    for key in fields:
        value = row.get(key)
        if (isinstance(value, bool) or not isinstance(value, (float, int))
                or not 0 <= value <= 1e12 or not math.isfinite(value)):
            raise ValueError(f"invalid export timing {key}")
    if (isinstance(row.get("frames"), bool) or not isinstance(row.get("frames"), int)
            or not 1 <= row["frames"] <= 10_000_000
            or not isinstance(row.get("control_active"), bool)):
        raise ValueError("invalid export timing frame count or active flag")
    return row


def analyze_export_timing(lines: list[str], session_rows: list[dict] | None = None) -> dict:
    """Retain observed stalls without asserting which subsystem caused them."""
    records, errors = [], []
    for line in lines:
        if TIMING_MARKER not in line:
            continue
        try:
            records.append(parse_export_timing(line.split(TIMING_MARKER, 1)[1]))
        except (ValueError, TypeError) as exc:
            if len(errors) < 20:
                errors.append(str(exc))
    rows = session_rows or []
    gaps = []
    previous = None
    for row in rows:
        now = row.get("recorded_monotonic_s")
        if isinstance(now, (float, int)) and not isinstance(now, bool) and math.isfinite(now):
            if previous is not None and now >= previous:
                gaps.append(now-previous)
            previous = now

    def ages(values):
        return [value for value in values if isinstance(value, (float, int))
                and not isinstance(value, bool) and math.isfinite(value) and value >= 0]

    return {
        "mode": "read_only_timing_diagnostics", "authority": False,
        "available": bool(records), "records": len(records), "errors": errors,
        "maxima_s": {key: max((row[key] for row in records if row[key] is not None), default=None)
                     for key in DURATION_FIELDS},
        "largest_frame_gaps": sorted(records, key=lambda row: row["frame_gap_s"],
                                     reverse=True)[:5],
        "longest_frames": sorted(
            (row for row in records if row["frame_work_s"] is not None),
            key=lambda row: row["frame_work_s"], reverse=True)[:5],
        # Session rows are deduplicated status snapshots, not a packet trace.
        "maximum_recorded_status_gap_s": max(gaps, default=None),
        "maximum_recorded_udp_age_s": max(ages(row.get("telemetry_age_s") for row in rows),
                                            default=None),
        "maximum_recorded_feed_age_s": max(ages(
            (row.get("refueling_profile") or {}).get("feed_age_s") for row in rows),
            default=None),
    }
