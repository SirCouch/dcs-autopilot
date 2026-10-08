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
# Lowest angle above the threshold (height over horizontal range) for each
# height band above the runway, as (band top ft, floor deg). Every live
# landing, 2026-09-05 to 10-06, stayed at or above 2.29 / 2.19 / 1.85 degrees
# in these bands; the 2026-10-06 approach that touched down 1.2 km short flew
# 1.67-1.82 / 1.16-1.66 / 0.60-1.15. The aim point lies past the threshold, so
# any normal path is steeper than its own angle to the aim point.
# Below the flare height a go-around is too late and the angle degenerates;
# the flare owns that segment, as in landing_policy.final_limits.
UNDERSHOOT_FLOORS_DEG: tuple[tuple[float, float], ...] = (
    (150.0, 1.5), (300.0, 1.75), (500.0, 1.5),
)
UNDERSHOOT_MIN_HEIGHT_FT = 50.0
# Above this height a low jet whose current flight path still reaches the
# runway is correcting, not landing short: live 2026-10-08 run 21 (35,000
# lb) was 1.71 degrees above the threshold at 300 ft, 3 km out, on a path
# that touched down 30 m past it. Runs 3 and 10, which went around rightly,
# were heading 0.97-1.0 km short. Below it the floor alone decides.
UNDERSHOOT_TRAJECTORY_MIN_HEIGHT_FT = 150.0


def undershoot_floor_deg(height_ft: float) -> float | None:
    if height_ft < UNDERSHOOT_MIN_HEIGHT_FT:
        return None
    for band_top_ft, floor_deg in UNDERSHOOT_FLOORS_DEG:
        if height_ft <= band_top_ft:
            return floor_deg
    return None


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
    # Before the threshold only: height above the runway and the angle of
    # the jet above the threshold.
    height_above_runway_ft: float | None = None
    threshold_glidepath_deg: float | None = None
    # Where the current flight path meets the runway elevation (along-runway
    # metres; None when level or climbing).
    predicted_touchdown_along_m: float | None = None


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


def _undershoot(facts: LandingFacts) -> str | None:
    height, angle = facts.height_above_runway_ft, facts.threshold_glidepath_deg
    if height is None or angle is None:
        return None
    floor = undershoot_floor_deg(height)
    if (
        height >= UNDERSHOOT_TRAJECTORY_MIN_HEIGHT_FT
        and (facts.predicted_touchdown_along_m is None
             or facts.predicted_touchdown_along_m >= 0.0)
    ):
        return None
    if floor is not None and angle < floor:
        return (
            f"landing short at {height:.0f} ft: {angle:.2f} degrees above the "
            f"threshold, below the {floor:.2f}-degree floor"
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
        "undershoot", frozenset({"FINAL", "SHORT_FINAL"}),
        "below the threshold-angle floor for the height band (UNDERSHOOT_FLOORS_DEG)",
        _undershoot,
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
