"""Read-only diagnostics for refueling-hook work, without control authority.

Each duration is an independent maximum within a reporting window. The maxima
need not occur on the same frame, so adding them would not measure total work.
Record timestamps identify the reporting window, not the exact time of a peak.
"""

from __future__ import annotations

import json
import math

TIMING_MARKER = "DCS_AI_PILOT_REFUEL_HOOK_TIMING|"
SCHEMA = "DCSAI_REFUEL_HOOK_TIMING/1"
DURATION_FIELDS = ("work_s", "install_s", "observer_s", "prepare_s", "capture_s")
_TIME_FIELDS = ("wall_time_s", "model_time_s")
_FIELDS = frozenset(("schema", "clock", "frames", *_TIME_FIELDS, *DURATION_FIELDS))


def _unique_fields(pairs: list[tuple[str, object]]) -> dict:
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate hook timing field: {key}")
        result[key] = value
    return result


def parse_hook_timing(packet: bytes | str) -> dict:
    """Validate one complete diagnostic record, without inferring absent work."""
    if not isinstance(packet, (bytes, str)) or len(packet) > 16_384:
        raise ValueError("hook timing record must be JSON text of at most 16384 bytes/characters")
    try:
        record = json.loads(packet, object_pairs_hook=_unique_fields)
    except (ValueError, UnicodeError) as exc:
        raise ValueError(f"invalid hook timing JSON: {exc}") from exc
    if not isinstance(record, dict) or set(record) != _FIELDS:
        raise ValueError("incomplete or unknown hook timing fields")
    if record["schema"] != SCHEMA or record["clock"] != "socket.gettime":
        raise ValueError("unsupported hook timing schema or clock")
    for name in (*_TIME_FIELDS, *DURATION_FIELDS):
        value = record[name]
        try:
            valid = (not isinstance(value, bool) and isinstance(value, (int, float))
                     and value >= 0 and math.isfinite(value))
        except OverflowError:
            valid = False
        if not valid:
            raise ValueError(f"invalid hook timing {name}: expected finite nonnegative number")
    if type(record["frames"]) is not int or record["frames"] <= 0:
        raise ValueError("hook timing frames must be a positive integer")
    return record


def encode_hook_timing(record: dict) -> str:
    """Encode a validated fixture as JSON text, without its log marker."""
    try:
        packet = json.dumps(record, allow_nan=False, separators=(",", ":"))
    except (TypeError, ValueError) as exc:
        raise ValueError(f"invalid hook timing fixture: {exc}") from exc
    parse_hook_timing(packet)
    return packet


def analyze_hook_timing(lines: list[str]) -> dict:
    """Summarize observed window maxima; never grant authority or infer causes.

    No ordering rule is imposed across records: this schema lacks a generation,
    and a mission reset or concatenated log can legitimately restart model time.
    """
    records, errors = [], []
    invalid = 0
    for line in lines:
        if TIMING_MARKER not in line:
            continue
        try:
            records.append(parse_hook_timing(line.split(TIMING_MARKER, 1)[1]))
        except ValueError as exc:
            invalid += 1
            if len(errors) < 20:
                errors.append(str(exc))
    return {
        "mode": "read_only_refueling_hook_timing", "authority": False,
        "status": "invalid" if invalid else "available" if records else "missing",
        "available": bool(records), "valid": bool(records) and not invalid,
        "records": len(records), "invalid_records": invalid, "errors": errors,
        "maxima_s": {name: max((row[name] for row in records), default=None)
                     for name in DURATION_FIELDS},
        "largest_work_windows": sorted(records, key=lambda row: row["work_s"],
                                       reverse=True)[:5],
        "measurement_semantics": (
            "independent window maxima; do not sum durations; report timestamps "
            "do not identify the exact time of each peak"),
        "model_time_ordering_checked": False,
    }
