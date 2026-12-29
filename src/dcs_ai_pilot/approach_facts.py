"""Local, dependency-free approach evidence; no transport or control authority.

Only recorded authoritative context is accepted. Old traces remain useful to
the historical forecast, but cannot be upgraded by guessing runway or policy.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import Any

from .landing_policy import (
    LANDING_POLICY_VERSION,
    effective_alignment_angle_deg,
    effective_lateral_m,
    final_limits,
)

FACTS_SCHEMA_VERSION = "approach-facts-v1"
# The generic overhead profile, plus the name recorded before 2026-10-04.
SUPPORTED_PROFILES = frozenset({"F16-OVERHEAD", "93rd-F16-LT-PG"})
SUPPORTED_STAGES = frozenset({"FINAL_TURN", "FINAL", "SHORT_FINAL", "FLARE"})
SUPPORTED_PHASES = frozenset({"PERCH", "FINAL_TURN", "FINAL", "SHORT_FINAL"})
UNITS = {"altitude": "ft", "airspeed": "kt", "angles": "deg"}
DIMENSIONS = ("alignment", "energy", "descent")
MIN_HISTORY_S = 1.0
MAX_HISTORY_S = 5.0
MAX_GAP_S = 1.0


def _dict(value: Any) -> dict[str, Any]:
    return dict(value) if isinstance(value, Mapping) else {}


def _finite(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        return float(value) if math.isfinite(value) else None
    except (ValueError, OverflowError):
        return None


def _text(value: Any) -> str | None:
    return value if isinstance(value, str) and value.strip() else None


def _angle(value: float) -> float:
    return (value + 180.0) % 360.0 - 180.0


def _session(row: dict[str, Any]) -> str | None:
    return _text(row.get("session_id")) or _text(_dict(row.get("proof")).get("session_suffix"))


def _context(row: dict[str, Any]) -> dict[str, Any]:
    return _dict(row.get("advisory_context"))


def _identity(row: dict[str, Any]) -> tuple[Any, ...]:
    context = _context(row)
    target = _dict(context.get("target"))
    return (
        _session(row), row.get("stage"), context.get("trainer_phase"),
        context.get("policy_version"), context.get("profile"), context.get("runway"),
        target.get("id"), target.get("source"), context.get("units"),
        _dict(row.get("telemetry")).get("aircraft"),
    )


def _values(row: dict[str, Any]) -> dict[str, float | None]:
    telemetry = _dict(row.get("telemetry"))
    context = _context(row)
    runway = _dict(context.get("runway"))
    target = _dict(context.get("target"))
    relative = _dict(row.get("relative"))
    motion = _dict(relative.get("motion"))
    result = {name: _finite(telemetry.get(name)) for name in (
        "model_time_s", "altitude_ft_agl", "altitude_ft_msl", "heading_deg",
        "bank_deg", "airspeed_kts", "vertical_speed_fpm",
    )}
    result["wall_time_s"] = _finite(row.get("time"))
    for name in ("along_nm", "lateral_nm", "lineup_deg", "glidepath_deg"):
        result[name] = _finite(relative.get(name))
    for name in ("runway_track_error_deg", "along_runway_kts", "lateral_right_kts"):
        result[name] = _finite(motion.get(name))
    for name, key in (("target_kts", "airspeed_kts"),
                      ("target_height_ft", "height_above_threshold_ft")):
        result[name] = _finite(target.get(key))
    heading = result["heading_deg"]
    runway_heading = _finite(runway.get("heading_deg"))
    result["heading_error_deg"] = (
        None if heading is None or runway_heading is None else _angle(heading - runway_heading)
    )
    if result["runway_track_error_deg"] is not None:
        result["runway_track_error_deg"] = _angle(result["runway_track_error_deg"])
    speed, target_speed = result["airspeed_kts"], result["target_kts"]
    result["speed_error_kts"] = (
        None if speed is None or target_speed is None else speed - target_speed
    )
    altitude, datum = result["altitude_ft_msl"], _finite(runway.get("threshold_y_m"))
    result["height_above_threshold_ft"] = (
        None if altitude is None or datum is None else altitude - datum / 0.3048
    )
    height, target_height = result["height_above_threshold_ft"], result["target_height_ft"]
    result["path_error_ft"] = (
        None if height is None or target_height is None else height - target_height
    )
    return result


def _trend(values: list[float | None], times: list[float], deadband: float) -> dict[str, Any]:
    """Use every sample; endpoint agreement must not hide intervening oscillation."""
    if len(values) < 2 or any(value is None for value in values) or times[-1] <= times[0]:
        return {"trend": "unknown", "change_per_s": None, "reversals": None,
                "range": None, "evidence_complete": False}
    numbers = [float(value) for value in values if value is not None]
    mean_t = sum(times) / len(times)
    mean_v = sum(numbers) / len(numbers)
    denominator = sum((t - mean_t) ** 2 for t in times)
    slope = sum((t - mean_t) * (v - mean_v)
                for t, v in zip(times, numbers, strict=True)) / denominator
    signs = [1 if b > a else -1 for a, b in zip(numbers, numbers[1:], strict=False)
             if abs(b - a) > deadband * 0.1]
    reversals = sum(a != b for a, b in zip(signs, signs[1:], strict=False))
    span = max(numbers) - min(numbers)
    if reversals >= 2 and span > deadband * 2:
        name = "oscillating"
    elif slope < -deadband:
        name = "converging"
    elif slope > deadband:
        name = "diverging"
    else:
        name = "steady"
    return {"trend": name, "change_per_s": slope, "reversals": reversals,
            "range": span, "evidence_complete": True}


def _absolute(values: list[dict[str, Any]], key: str) -> list[float | None]:
    return [None if row.get(key) is None else abs(row[key]) for row in values]


def build_facts(history: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    """Build facts from the latest contiguous, same-context suffix (at most 5 s)."""
    rows = [_dict(row) for row in history]
    current = rows[-1] if rows else {}
    context = _context(current)
    runway = _dict(context.get("runway"))
    target = _dict(context.get("target"))
    telemetry = _dict(current.get("telemetry"))
    current_values = _values(current)
    model_time = current_values["model_time_s"]
    reasons: list[str] = []
    common: list[str] = []
    if not rows:
        common.append("empty_history")
    if not context:
        common.append("missing_authoritative_context")
    if context.get("profile") not in SUPPORTED_PROFILES:
        common.append("unsupported_profile")
    if context.get("policy_version") != LANDING_POLICY_VERSION:
        common.append("unsupported_policy_version")
    if context.get("units") != UNITS:
        common.append("missing_or_unsupported_units")
    if telemetry.get("aircraft") != "F-16C_50":
        common.append("unsupported_aircraft")
    if _text(current.get("stage")) not in SUPPORTED_STAGES:
        common.append("unsupported_control_stage")
    if _text(context.get("trainer_phase")) not in SUPPORTED_PHASES:
        common.append("unsupported_trainer_phase")
    if _session(current) is None:
        common.append("missing_session_id")
    for key in ("heading_deg", "width_m", "length_m", "threshold_x_m",
                "threshold_y_m", "threshold_z_m"):
        number = _finite(runway.get(key))
        if number is None or (key in {"width_m", "length_m"} and number <= 0):
            common.append(f"missing_or_invalid_runway.{key}")
    for key in ("end_y_m", "raw_length_m", "threshold_offset_m"):
        if runway.get(key) is not None and _finite(runway[key]) is None:
            common.append(f"invalid_runway.{key}")
    if _text(target.get("id")) is None or _text(target.get("source")) is None:
        common.append("missing_target_provenance")
    guard = _dict(context.get("guard"))
    guard_reasons = guard.get("reasons")
    guard_valid = (isinstance(guard.get("active"), bool) and isinstance(guard_reasons, list)
                   and all(isinstance(item, str) and item for item in guard_reasons))
    if not guard_valid:
        common.append("missing_or_invalid_guard_state")
    if guard.get("active") is True and not guard_reasons:
        common.append("missing_guard_reason")
    required_gear = context.get("required_gear_down")
    if not isinstance(required_gear, bool) or not isinstance(telemetry.get("gear_down"), bool):
        common.append("missing_gear_state")
    elif required_gear and telemetry["gear_down"] is not True:
        common.append("required_gear_not_down")

    # Stop at resets, gaps, phase/runway/target changes instead of blending them.
    selected = [current] if rows else []
    boundary = None
    for earlier in reversed(rows[:-1]):
        previous = _values(earlier)
        later = _values(selected[0])
        prev_t = previous["model_time_s"]
        later_t = later["model_time_s"]
        prev_wall = previous["wall_time_s"]
        later_wall = later["wall_time_s"]
        if prev_t is None or later_t is None or prev_wall is None or later_wall is None:
            boundary = "invalid_history_time"
            break
        dt = later_t - prev_t
        wall_dt = later_wall - prev_wall
        if not 0 < dt <= MAX_GAP_S or not 0 < wall_dt <= MAX_GAP_S:
            boundary = "history_gap_or_reset"
            break
        if _identity(earlier) != _identity(current):
            boundary = "history_context_changed"
            break
        if model_time is not None and model_time - prev_t > MAX_HISTORY_S:
            break
        selected.insert(0, earlier)
    values = [_values(row) for row in selected]
    times = [row["model_time_s"] for row in values]
    valid_times: list[float] = [t for t in times if t is not None]
    times_valid = bool(times) and len(valid_times) == len(times)
    duration = valid_times[-1] - valid_times[0] if times_valid else 0.0
    if model_time is None or current_values["wall_time_s"] is None:
        common.append("missing_or_invalid_snapshot_time")
    if duration < MIN_HISTORY_S:
        common.append("history_insufficient")
        if boundary:
            common.append(boundary)
    if any(not isinstance(_dict(row.get("telemetry")).get("gear_down"), bool)
           for row in selected):
        common.append("missing_history_gear_state")
    reference = _finite(context.get("stabilized_reference_kts"))
    agl = current_values["altitude_ft_agl"]
    # Choose the band by height above the runway, as the controller does;
    # terrain AGL is only a fallback and stays reported separately.
    gate_height = current_values["height_above_threshold_ft"]
    if gate_height is None:
        gate_height = agl
    limits = final_limits(_text(context.get("trainer_phase")) or "", gate_height, reference)
    if limits is not None and reference is None:
        common.append("missing_stabilized_reference")
    gate_id = limits.gate_id if limits else (
        "above_500_ft" if gate_height is not None and gate_height > 500 else "not_applicable"
    )
    common.extend(f"missing_or_invalid_{key}" for key in ("altitude_ft_agl",)
                  if any(row.get(key) is None for row in values) or not values)
    reasons.extend(common)

    requirements = {
        "alignment": ("heading_error_deg", "bank_deg", "along_nm", "lateral_nm",
                      "runway_track_error_deg", "along_runway_kts", "lineup_deg"),
        "energy": ("airspeed_kts", "target_kts", "speed_error_kts"),
        "descent": ("vertical_speed_fpm", "path_error_ft", "target_height_ft",
                    "height_above_threshold_ft", "glidepath_deg", "along_runway_kts"),
    }
    complete: dict[str, bool] = {}
    for dimension, keys in requirements.items():
        missing = [f"{dimension}.missing_{key}" for key in keys
                   if not values or any(row.get(key) is None for row in values)]
        reasons.extend(missing)
        complete[dimension] = not common and not missing
    trend_times: list[float] = valid_times if times_valid and duration > 0 else []

    def trend(key: str, deadband: float, *, absolute: bool = True) -> dict[str, Any]:
        data = _absolute(values, key) if absolute else [row.get(key) for row in values]
        return _trend(data, trend_times, deadband) if trend_times else _trend([], [], deadband)

    width = _finite(runway.get("width_m"))
    lateral = current_values["lateral_nm"]
    lateral_m = None if lateral is None else lateral * 1852.0
    widths = None if lateral_m is None or width is None or width <= 0 else lateral_m / width
    rollout_lateral_m = _finite(context.get("predicted_rollout_lateral_m"))
    active_lateral_m, lateral_source = effective_lateral_m(
        gate_id=None if limits is None else limits.gate_id,
        lateral_m=lateral_m,
        rollout_lateral_m=rollout_lateral_m,
    )
    active_widths = (
        None if active_lateral_m is None or width is None or width <= 0
        else active_lateral_m / width
    )
    heading = current_values["heading_error_deg"]
    track = current_values["runway_track_error_deg"]
    active_heading, alignment_angle_source = effective_alignment_angle_deg(
        phase=_text(context.get("trainer_phase")) or "",
        heading_error_deg=heading,
        track_error_deg=track,
    )
    bank = current_values["bank_deg"]

    def margin(limit: float | None, value: float | None) -> float | None:
        return None if limit is None or value is None else limit - abs(value)

    lateral_margin = margin(None if limits is None else limits.lateral_limit_widths, widths)
    active_lateral_margin = margin(
        None if limits is None else limits.lateral_limit_widths, active_widths
    )
    heading_margin = margin(None if limits is None else limits.heading_limit_deg, heading)
    track_margin = margin(None if limits is None else limits.heading_limit_deg, track)
    active_heading_margin = margin(
        None if limits is None else limits.heading_limit_deg, active_heading
    )
    bank_margin = margin(None if limits is None else limits.bank_limit_deg, bank)
    alignment = {
        "evidence_complete": complete["alignment"],
        "lateral_error_m": lateral_m,
        "lateral_error_widths": widths,
        "predicted_rollout_lateral_m": rollout_lateral_m,
        "active_lateral_error_widths": active_widths,
        "active_lateral_source": lateral_source,
        "heading_error_deg": heading,
        "track_error_deg": track,
        "active_alignment_angle_deg": active_heading,
        "active_alignment_angle_source": alignment_angle_source,
        "lineup_deg": current_values["lineup_deg"], "bank_deg": bank,
        "lateral_margin_widths": lateral_margin,
        "active_lateral_margin_widths": active_lateral_margin,
        "heading_margin_deg": heading_margin,
        "track_margin_deg": track_margin,
        "active_heading_margin_deg": active_heading_margin,
        "bank_margin_deg": bank_margin, "limits": None if limits is None else limits.as_dict(),
        "lateral_trend": trend("lateral_nm", 0.001),
        "heading_trend": trend("heading_error_deg", 0.25),
        "track_trend": trend("runway_track_error_deg", 0.25),
        "inside_current_limit": None if (
            limits is None
            or active_lateral_margin is None
            or active_heading_margin is None
            or bank_margin is None
        ) else (
            active_lateral_margin >= 0 and active_heading_margin >= 0 and bank_margin >= 0
        ),
    }
    valid_targets = [v["target_kts"] for v in values if v["target_kts"] is not None]
    energy = {
        "evidence_complete": complete["energy"],
        "airspeed_kts": current_values["airspeed_kts"],
        "target_airspeed_kts": current_values["target_kts"],
        "error_kts": current_values["speed_error_kts"],
        "error_trend": trend("speed_error_kts", 0.25),
        "target_trend": trend("target_kts", 0.25, absolute=False),
        "target_changing": None if not values or len(valid_targets) != len(values)
        else max(valid_targets) - min(valid_targets) > 1.0,
        "stabilized_reference_kts": reference,
        "upper_limit_kts": None if limits is None else limits.speed_limit_kts,
        "upper_margin_kts": None if limits is None or current_values["airspeed_kts"] is None
        else limits.speed_limit_kts - current_values["airspeed_kts"],
    }
    path_trend = trend("path_error_ft", 2.0)
    target_trend = trend("target_height_ft", 1.0, absolute=False)
    target_rate = target_trend["change_per_s"]
    sink = current_values["vertical_speed_fpm"]
    along = current_values["along_nm"]
    along_speed = current_values["along_runway_kts"]
    descent = {
        "evidence_complete": complete["descent"],
        "terrain_agl_ft": agl,
        "height_above_threshold_ft": current_values["height_above_threshold_ft"],
        "target_height_ft": current_values["target_height_ft"],
        "path_error_ft": current_values["path_error_ft"], "path_error_trend": path_trend,
        "vertical_speed_fpm": sink, "sink_trend": trend("vertical_speed_fpm", 30.0),
        "descent_reference_fpm": None if target_rate is None else target_rate * 60,
        "descent_reference_source": "recorded_target_height_history",
        "vertical_speed_error_fpm": None if target_rate is None or sink is None
        else sink - target_rate * 60,
        "glidepath_deg": current_values["glidepath_deg"],
        "threshold_crossing_s": None if along is None or along >= 0 or along_speed is None
        or along_speed <= 0 else -along * 3600 / along_speed,
        "projection_assumption": "constant_along_runway_velocity",
    }
    return {
        "schema_version": FACTS_SCHEMA_VERSION,
        "quality": {"eligible": not reasons, "reasons": list(dict.fromkeys(reasons)),
                    "history_duration_s": duration, "sample_count": len(selected),
                    "history_boundary": boundary},
        "context": {"control_stage": current.get("stage"),
                    "trainer_phase": context.get("trainer_phase"),
                    "policy_version": context.get("policy_version"), "gate_id": gate_id,
                    "runway": runway, "target_id": target.get("id"),
                    "target_source": target.get("source")},
        "alignment": alignment, "energy": energy, "descent": descent,
        "guard": {"active": guard.get("active") is True,
                  "reasons": guard_reasons if guard_valid else []},
        "provenance": {"model_time_s": model_time,
                       "wall_time_s": current_values["wall_time_s"],
                       "armed": current.get("armed"),
                       "session_id": _session(current)},
    }


_CLOUD_FIELDS = {
    "alignment": ("evidence_complete", "lateral_error_widths", "active_lateral_error_widths",
                  "active_lateral_source", "heading_error_deg", "track_error_deg",
                  "active_alignment_angle_deg", "active_alignment_angle_source", "lineup_deg",
                  "bank_deg", "lateral_margin_widths", "active_lateral_margin_widths",
                  "heading_margin_deg", "track_margin_deg", "active_heading_margin_deg",
                  "bank_margin_deg", "inside_current_limit", "lateral_trend",
                  "heading_trend", "track_trend"),
    "energy": ("evidence_complete", "airspeed_kts", "target_airspeed_kts", "error_kts",
               "error_trend", "target_trend", "target_changing", "upper_limit_kts",
               "upper_margin_kts"),
    "descent": ("evidence_complete", "terrain_agl_ft", "height_above_threshold_ft",
                "target_height_ft", "path_error_ft", "path_error_trend", "vertical_speed_fpm",
                "sink_trend", "descent_reference_fpm", "descent_reference_source",
                "vertical_speed_error_fpm", "glidepath_deg", "threshold_crossing_s",
                "projection_assumption"),
}
_TREND_FIELDS = ("trend", "change_per_s", "reversals", "range", "evidence_complete")


def cloud_state(facts: Mapping[str, Any]) -> dict[str, Any]:
    """Deep allowlist: local IDs, free text, axes, labels and rationale never pass."""
    context = _dict(facts.get("context"))
    gates = {"at_or_below_150_ft", "150_to_300_ft", "300_to_500_ft",
             "turn_300_to_500_ft", "above_500_ft", "not_applicable"}
    allowed = {"control_stage": SUPPORTED_STAGES, "trainer_phase": SUPPORTED_PHASES,
               "gate_id": gates, "policy_version": {LANDING_POLICY_VERSION}}
    result: dict[str, Any] = {
        "schema_version": FACTS_SCHEMA_VERSION,
        "context": {key: value if isinstance(value, str) and value in allowed[key] else None
                    for key in allowed for value in (context.get(key),)},
        "history_duration_s": _finite(_dict(facts.get("quality")).get("history_duration_s")),
    }
    for dimension, names in _CLOUD_FIELDS.items():
        source = _dict(facts.get(dimension))
        section: dict[str, Any] = {}
        for name in names:
            value = source.get(name)
            if isinstance(value, Mapping):
                section[name] = {key: value.get(key) for key in _TREND_FIELDS}
            else:
                section[name] = value
        result[dimension] = section
    return result


def response_applicability(
    request: Mapping[str, Any], current: Mapping[str, Any], *,
    now: float | None = None, max_age_s: float = 2.0,
) -> dict[str, Any]:
    """Reject stale or materially different evidence; telemetry need not be identical."""
    reasons: list[str] = []
    prior_p, current_p = _dict(request.get("provenance")), _dict(current.get("provenance"))
    a, b = _finite(prior_p.get("model_time_s")), _finite(current_p.get("model_time_s"))
    wa, wb = _finite(prior_p.get("wall_time_s")), _finite(current_p.get("wall_time_s"))
    clock = wb if now is None else _finite(now)
    age = _finite(max_age_s)
    if age is None or age <= 0:
        raise ValueError("max_age_s must be positive and finite")
    if a is None or b is None or wa is None or wb is None or clock is None:
        reasons.append("missing_or_invalid_time")
    elif not (0 <= b - a <= age and 0 <= wb - wa <= age
              and 0 <= clock - wa <= age and 0 <= clock - wb <= age):
        reasons.append("snapshot_expired_or_time_reset")
    if not prior_p.get("session_id") or prior_p.get("session_id") != current_p.get("session_id"):
        reasons.append("session_changed_or_missing")
    if prior_p.get("armed") != current_p.get("armed"):
        reasons.append("arming_state_changed")
    for label, facts in (("request", request), ("current", current)):
        if _dict(facts.get("quality")).get("eligible") is not True:
            reasons.append(f"{label}_facts_unavailable")
        if facts.get("schema_version") != FACTS_SCHEMA_VERSION:
            reasons.append(f"{label}_schema_unsupported")
    prior_c, current_c = _dict(request.get("context")), _dict(current.get("context"))
    for key in ("control_stage", "trainer_phase", "policy_version", "gate_id",
                "runway", "target_id", "target_source"):
        if prior_c.get(key) != current_c.get(key):
            reasons.append(f"{key}_changed")
    if _dict(request.get("guard")) != _dict(current.get("guard")):
        reasons.append("guard_changed")
    # Experimental material-change thresholds are validity limits, not event probabilities.
    material = {
        "alignment": {"lateral_error_widths": 0.5, "heading_error_deg": 5.0,
                      "track_error_deg": 5.0, "bank_deg": 10.0},
        "energy": {"error_kts": 5.0, "target_airspeed_kts": 3.0, "upper_margin_kts": 5.0},
        "descent": {"path_error_ft": 50.0, "vertical_speed_fpm": 300.0,
                    "terrain_agl_ft": 100.0, "target_height_ft": 50.0,
                    "descent_reference_fpm": 300.0, "vertical_speed_error_fpm": 300.0},
    }
    for dimension, thresholds in material.items():
        old, new = _dict(request.get(dimension)), _dict(current.get(dimension))
        if old.get("evidence_complete") is not True or new.get("evidence_complete") is not True:
            reasons.append(f"{dimension}_evidence_unavailable")
        for key, threshold in thresholds.items():
            x, y = _finite(old.get(key)), _finite(new.get(key))
            if (x is None) != (y is None):
                reasons.append(f"{dimension}.{key}_validity_changed")
            elif x is not None and y is not None:
                difference = abs(_angle(y - x)) if key in {
                    "heading_error_deg", "track_error_deg"
                } else abs(y - x)
                if difference >= threshold:
                    reasons.append(f"{dimension}.{key}_changed_materially")
        for key in _CLOUD_FIELDS[dimension]:
            if key.endswith("_trend") and _dict(old.get(key)).get("trend") != _dict(
                new.get(key)
            ).get("trend"):
                reasons.append(f"{dimension}.{key}_changed")
        for key in ("inside_current_limit", "target_changing"):
            if old.get(key) != new.get(key):
                reasons.append(f"{dimension}.{key}_changed")
    return {"applicable": not reasons, "reasons": list(dict.fromkeys(reasons))}
