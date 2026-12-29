"""Experimental advisory decisions, composed locally without actuation.

Scores are ordinal diagnostic levels. Confidence routes uncertainty separately;
neither a level nor a weighted level is an event probability.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from typing import Any

from .approach_facts import DIMENSIONS, FACTS_SCHEMA_VERSION
from .landing_policy import LANDING_POLICY_VERSION


@dataclass(frozen=True, slots=True)
class MatrixPolicy:
    """Explicit experimental defaults; no validation claim is attached to them."""

    policy_version: str = "jev-matrix-experimental-v1"
    experimental: bool = True
    minimum_confidence: float = 0.65
    warning_score: float = 1.5
    moderate_score: float = 0.75
    combined_dimensions: int = 2
    alignment_near_limit_fraction: float = 0.80
    energy_moderate_error_kts: float = 7.5
    energy_warning_error_kts: float = 15.0
    descent_moderate_error_ft: float = 75.0
    descent_warning_error_ft: float = 150.0
    descent_moderate_rate_error_fpm: float = 500.0
    descent_warning_rate_error_fpm: float = 1000.0

    def __post_init__(self) -> None:
        for name in (
            "minimum_confidence", "alignment_near_limit_fraction",
            "warning_score", "moderate_score",
            "energy_moderate_error_kts", "energy_warning_error_kts",
            "descent_moderate_error_ft", "descent_warning_error_ft",
            "descent_moderate_rate_error_fpm", "descent_warning_rate_error_fpm",
        ):
            value = getattr(self, name)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value)):
                raise ValueError(f"{name} must be finite")
        if not 0 <= self.minimum_confidence <= 1 or not 0 < self.alignment_near_limit_fraction < 1:
            raise ValueError("confidence and limit fraction are outside their ranges")
        if not 0 < self.moderate_score < self.warning_score <= 2:
            raise ValueError("ordinal thresholds must be ordered inside 0..2")
        if type(self.combined_dimensions) is not int or not 2 <= self.combined_dimensions <= 3:
            raise ValueError("combined_dimensions must be 2 or 3")
        for moderate, severe in (
            (self.energy_moderate_error_kts, self.energy_warning_error_kts),
            (self.descent_moderate_error_ft, self.descent_warning_error_ft),
            (self.descent_moderate_rate_error_fpm, self.descent_warning_rate_error_fpm),
        ):
            if not 0 < moderate < severe:
                raise ValueError("moderate thresholds must be positive and below warnings")
        if self.experimental is not True:
            raise ValueError("this unvalidated policy must remain experimental")
        if not isinstance(self.policy_version, str) or not self.policy_version:
            raise ValueError("policy_version is required")

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        return float(value) if math.isfinite(value) else None
    except (ValueError, OverflowError):
        return None


def _section(value: Any) -> dict[str, Any]:
    return value if isinstance(value, dict) else {}


def _result(
    status: str, flags: list[str], reasons: list[str], policy: MatrixPolicy,
    *, rules_status: str | None = None, levels: Mapping[str, float | None] | None = None,
    review_required: bool = False,
) -> dict[str, Any]:
    return {"status": status, "flags": sorted(set(flags)), "reasons": list(dict.fromkeys(reasons)),
            "rules_status": status if rules_status is None else rules_status,
            "policy_version": policy.policy_version, "experimental": policy.experimental,
            "review_required": review_required,
            "levels": {} if levels is None else dict(levels)}


def _status(levels: Mapping[str, float | None], policy: MatrixPolicy) -> tuple[str, list[str]]:
    severe = [dimension for dimension, level in levels.items()
              if level is not None and level >= policy.warning_score]
    moderate = [dimension for dimension, level in levels.items()
                if level is not None and level >= policy.moderate_score]
    flags = [f"WARN_{dimension.upper()}" for dimension in moderate]
    if severe:
        return (f"WARN_{severe[0].upper()}" if len(severe) == 1 else "WARN_COMBINED"), flags
    if len(moderate) >= policy.combined_dimensions:
        return "WARN_COMBINED", flags
    return "MONITOR", flags


def _fact_levels(
    facts: dict[str, Any], policy: MatrixPolicy,
) -> tuple[dict[str, int | None], list[str]]:
    levels: dict[str, int | None] = dict.fromkeys(DIMENSIONS)
    reasons: list[str] = []
    for dimension in DIMENSIONS:
        evidence = _section(facts.get(dimension))
        if evidence.get("evidence_complete") is not True:
            continue
        level = 0
        if dimension == "alignment":
            limits = _section(evidence.get("limits"))
            for margin_key, fallback_key, limit_key in (
                ("active_lateral_margin_widths", "lateral_margin_widths", "lateral_limit_widths"),
                ("active_heading_margin_deg", "heading_margin_deg", "heading_limit_deg"),
                ("bank_margin_deg", "bank_margin_deg", "bank_limit_deg"),
            ):
                margin = _number(evidence.get(margin_key))
                if margin is None:
                    margin = _number(evidence.get(fallback_key))
                limit = _number(limits.get(limit_key))
                if margin is None or limit is None:
                    continue
                if margin < 0:
                    level = max(level, 2)
                    reasons.append(f"alignment.{fallback_key}_outside_limit")
                elif margin <= limit * (1 - policy.alignment_near_limit_fraction):
                    level = max(level, 1)
                    reasons.append(f"alignment.{fallback_key}_near_limit")
        elif dimension == "energy":
            error = _number(evidence.get("error_kts"))
            upper_margin = _number(evidence.get("upper_margin_kts"))
            if upper_margin is not None and upper_margin < 0:
                level = 2
                reasons.append("energy.outside_upper_airspeed_limit")
            if error is not None:
                if abs(error) >= policy.energy_warning_error_kts:
                    level = 2
                    reasons.append("energy.large_target_error")
                elif abs(error) >= policy.energy_moderate_error_kts:
                    level = max(level, 1)
                    reasons.append("energy.moderate_target_error")
        else:
            for key, moderate, severe in (
                ("path_error_ft", policy.descent_moderate_error_ft,
                 policy.descent_warning_error_ft),
                ("vertical_speed_error_fpm", policy.descent_moderate_rate_error_fpm,
                 policy.descent_warning_rate_error_fpm),
            ):
                error = _number(evidence.get(key))
                if error is None:
                    continue
                if abs(error) >= severe:
                    level = 2
                    reasons.append(f"descent.{key}_large")
                elif abs(error) >= moderate:
                    level = max(level, 1)
                    reasons.append(f"descent.{key}_moderate")
        levels[dimension] = level
    return levels, reasons


def rules_decision(facts: dict[str, Any], policy: MatrixPolicy | None = None) -> dict[str, Any]:
    """Independent facts/rules baseline; partial evidence can never mean MONITOR."""
    policy = MatrixPolicy() if policy is None else policy
    levels, reasons = _fact_levels(facts, policy)
    status, flags = _status(levels, policy)
    guard = _section(facts.get("guard"))
    if guard.get("active") is True:
        return _result("GUARD_ACTIVE", flags, list(guard.get("reasons") or ["guard_active"]),
                       policy, levels=levels)
    quality = _section(facts.get("quality"))
    unsupported = (
        facts.get("schema_version") != FACTS_SCHEMA_VERSION
        or _section(facts.get("context")).get("policy_version") != LANDING_POLICY_VERSION
    )
    if (unsupported or quality.get("eligible") is not True
            or any(v is None for v in levels.values())):
        reasons.extend(str(reason) for reason in quality.get("reasons", []))
        if unsupported:
            reasons.append("unsupported_facts_schema_or_policy")
        if any(v is None for v in levels.values()):
            reasons.append("incomplete_required_dimensions")
        return _result("UNAVAILABLE", flags, reasons, policy, levels=levels)
    return _result(status, flags, reasons, policy, levels=levels)


def _diagnostic_score(answer: Any) -> tuple[float, float] | None:
    answer = _section(answer)
    score, confidence = _number(answer.get("score")), _number(answer.get("confidence"))
    probabilities = _section(answer.get("probabilities"))
    if (score is None or not 0 <= score <= 2 or confidence is None
            or not 0 <= confidence <= 1 or set(probabilities) != {"0", "1", "2"}):
        return None
    raw_values = [_number(probabilities[key]) for key in ("0", "1", "2")]
    values: list[float] = []
    for value in raw_values:
        if value is None or not 0 <= value <= 1:
            return None
        values.append(value)
    # Score is an ordinal weighted mean, not an integer category or event odds:
    # https://docs.typesafe.ai/primitives/score
    # The official contract rounds distributions and their weighted mean.
    # Match the adapter's tolerances, without importing its transport layer.
    if abs(sum(values) - 1.0) > 0.015:
        return None
    if abs(sum(index * value for index, value in enumerate(values)) - score) > 0.025:
        return None
    return score, confidence


def compose_decision(
    facts: dict[str, Any], diagnostics: dict[str, Any] | None = None,
    policy: MatrixPolicy | None = None, failure_reason: str | None = None,
) -> dict[str, Any]:
    """Ordered matrix: observed guards, availability, uncertainty, then warnings."""
    policy = MatrixPolicy() if policy is None else policy
    rules = rules_decision(facts, policy)
    if rules["status"] == "GUARD_ACTIVE":
        return rules
    if rules["status"] == "UNAVAILABLE":
        return rules
    if failure_reason:
        return _result("UNAVAILABLE", rules["flags"], rules["reasons"] + [failure_reason], policy,
                       rules_status=rules["status"], levels=rules["levels"])
    if diagnostics is None:
        return _result(
            "UNAVAILABLE", rules["flags"], rules["reasons"] + ["diagnostics_unavailable"],
            policy, rules_status=rules["status"], levels=rules["levels"],
        )
    scores = _section(diagnostics.get("scores"))
    parsed_raw = {dimension: _diagnostic_score(scores.get(dimension)) for dimension in DIMENSIONS}
    if set(scores) != set(DIMENSIONS) or any(value is None for value in parsed_raw.values()):
        return _result(
            "UNAVAILABLE", rules["flags"], rules["reasons"] + ["invalid_or_partial_diagnostics"],
            policy, rules_status=rules["status"], levels=rules["levels"],
        )
    parsed: dict[str, tuple[float, float]] = {
        dimension: value for dimension, value in parsed_raw.items() if value is not None
    }
    levels: dict[str, float | None] = {
        dimension: max(rules["levels"][dimension], parsed[dimension][0])
        for dimension in DIMENSIONS
    }
    status, flags = _status(levels, policy)
    reasons = list(rules["reasons"])
    uncertain = []
    for dimension in DIMENSIONS:
        score, confidence = parsed[dimension]
        if score >= policy.moderate_score:
            reasons.append(f"{dimension}.diagnostic_level_{score}")
        if confidence < policy.minimum_confidence:
            uncertain.append(f"{dimension}.low_confidence")
        if rules["levels"][dimension] >= policy.warning_score and score < policy.moderate_score:
            uncertain.append(f"{dimension}.conflicts_with_rules")
        evidence = _section(facts.get(dimension))
        if any(_section(value).get("trend") == "oscillating" for value in evidence.values()):
            uncertain.append(f"{dimension}.oscillating_evidence")
    review_required = bool(uncertain)
    if uncertain:
        reasons.extend(uncertain)
        # Never let an unvalidated model downgrade an active deterministic rule
        # warning into REVIEW; preserve the WARN_* status and flag review_required.
        if not rules["status"].startswith("WARN_"):
            status = "REVIEW"
    return _result(
        status, flags, reasons, policy, rules_status=rules["status"],
        levels=levels, review_required=review_required,
    )
