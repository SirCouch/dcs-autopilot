"""Declarative go-around rules for the F-16 overhead landing.

Every rule reads runway-relative facts only: phase, heights above the runway
or ground, and the stabilized-approach verdict from landing_policy. So the
same table applies at any airfield. Rules run in order, and the first match
latches the go-around.

Phase transitions themselves are the grader's gates, mirrored in
f16lt.F16LTPhaseTracker; they are runway-relative in the same way.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from .landing_policy import APPROACH_PHASES

GROUND_PHASES = frozenset({"TOUCHDOWN", "ROLLOUT", "DEBRIEF"})
BOUNCE_RADAR_AGL_FT = 20.0


@dataclass(frozen=True, slots=True)
class LandingFacts:
    phase: str
    # Radar AGL is the right sensor for ground contact; gates elsewhere use
    # height above the runway (mission.gate_height_ft).
    radar_agl_ft: float | None
    approach_reached_final: bool
    unstable_final_reason: str | None
    # Past the threshold only: runway left ahead, and the pavement this
    # controller needs to touch down and stop from the current ground speed.
    remaining_runway_m: float | None = None
    stopping_distance_m: float | None = None


@dataclass(frozen=True, slots=True)
class GoAroundRule:
    rule_id: str
    phases: frozenset[str]
    description: str
    reason: Callable[[LandingFacts], str | None]


def _bounce(facts: LandingFacts) -> str | None:
    if facts.radar_agl_ft is not None and facts.radar_agl_ft > BOUNCE_RADAR_AGL_FT:
        return "aircraft became airborne after touchdown"
    return None


def _upwind_after_final(facts: LandingFacts) -> str | None:
    # UPWIND follows both a pass through the Initial gate and a go-around or
    # touch-and-go. After an approach it must end in a safe climb-out, never a
    # second circuit under the original authorization.
    if facts.approach_reached_final:
        return "trainer entered UPWIND after the approach"
    return None


def _long_landing(facts: LandingFacts) -> str | None:
    if (
        facts.remaining_runway_m is not None
        and facts.stopping_distance_m is not None
        and facts.remaining_runway_m < facts.stopping_distance_m
    ):
        return (
            f"long landing: {facts.remaining_runway_m:.0f} m of runway left, "
            f"{facts.stopping_distance_m:.0f} m needed to touch down and stop"
        )
    return None


def _unstable_final(facts: LandingFacts) -> str | None:
    return facts.unstable_final_reason


GO_AROUND_RULES: tuple[GoAroundRule, ...] = (
    GoAroundRule(
        "bounce", GROUND_PHASES,
        f"airborne more than {BOUNCE_RADAR_AGL_FT:.0f} ft radar AGL after touchdown",
        _bounce,
    ),
    GoAroundRule(
        "upwind_after_final", frozenset({"UPWIND"}),
        "phase returned to UPWIND after the approach reached final",
        _upwind_after_final,
    ),
    GoAroundRule(
        "long_landing", frozenset({"FINAL", "SHORT_FINAL"}),
        "still airborne past the threshold with less runway left than needed to stop",
        _long_landing,
    ),
    GoAroundRule(
        "unstable_final", APPROACH_PHASES,
        "outside the stabilized-approach band (landing_policy.final_limits) or missed intercept",
        _unstable_final,
    ),
)


def go_around_decision(facts: LandingFacts) -> tuple[str, str] | None:
    """Return (rule id, reason) for the first matching rule, or None."""

    for rule in GO_AROUND_RULES:
        if facts.phase in rule.phases:
            reason = rule.reason(facts)
            if reason is not None:
                return rule.rule_id, reason
    return None


def rules_summary() -> list[dict[str, object]]:
    return [
        {"rule": rule.rule_id, "phases": sorted(rule.phases), "condition": rule.description}
        for rule in GO_AROUND_RULES
    ]
