"""Pure, versioned view of the existing stabilized-final guard.

This is the controller's existing policy, not a new advisory threshold. Missing
heading/bank fallback behavior is retained here for controller compatibility;
the facts layer separately refuses incomplete measurements.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

LANDING_POLICY_VERSION = "f16-stabilized-final-v2"
APPROACH_PHASES = frozenset({"PERCH", "FINAL_TURN", "FINAL", "SHORT_FINAL"})
GO_AROUND_GATE_AGL_FT = 500.0
MISSED_FINAL_LATERAL_LIMIT_WIDTHS = 4.0


def effective_alignment_angle_deg(
    *,
    phase: str,
    heading_error_deg: float | None,
    track_error_deg: float | None,
) -> tuple[float | None, str]:
    """Return the signed alignment angle judged by the stabilized gate and its source.

    On FINAL and SHORT_FINAL a crosswind crab is normal flying, so ground track
    is judged whenever available; earlier phases judge nose heading.
    """
    if phase in {"FINAL", "SHORT_FINAL"} and track_error_deg is not None:
        return track_error_deg, "ground_track"
    return heading_error_deg, "heading"


def effective_lateral_m(
    *,
    gate_id: str | None,
    lateral_m: float | None,
    rollout_lateral_m: float | None,
) -> tuple[float | None, str]:
    """Return the signed centerline offset judged by the stabilized gate and its source."""
    if gate_id == "turn_300_to_500_ft" and rollout_lateral_m is not None:
        return rollout_lateral_m, "predicted_rollout"
    return lateral_m, "instantaneous"


@dataclass(frozen=True, slots=True)
class FinalLimits:
    gate_id: str
    lateral_limit_widths: float
    heading_limit_deg: float
    bank_limit_deg: float
    speed_limit_kts: float

    def as_dict(self) -> dict[str, object]:
        return asdict(self)


def final_limits(
    phase: str, agl_ft: float | None, stabilized_reference_kts: float | None,
) -> FinalLimits | None:
    """Return exact applicable limits; FLARE is deliberately outside this rule."""
    if phase not in APPROACH_PHASES or agl_ft is None or agl_ft > GO_AROUND_GATE_AGL_FT:
        return None
    if agl_ft <= 150.0:
        gate, lateral, heading, bank, speed = "at_or_below_150_ft", 1.0, 10.0, 15.0, 185.0
    elif agl_ft <= 300.0:
        gate, lateral, heading, bank, speed = "150_to_300_ft", 2.0, 15.0, 20.0, 200.0
    else:
        gate, lateral, heading, bank, speed = "300_to_500_ft", 4.0, 25.0, 25.0, 220.0
        if phase in {"PERCH", "FINAL_TURN"}:
            gate, heading, bank = "turn_300_to_500_ft", 35.0, 55.0
    if stabilized_reference_kts is not None:
        speed = max(speed, min(220.0, stabilized_reference_kts + 10.0))
    return FinalLimits(gate, lateral, heading, bank, speed)


def missed_intercept_reason(
    *, phase: str, agl_ft: float | None, along_m: float,
    lateral_m: float, runway_width_m: float,
) -> str | None:
    """The original threshold-overshoot check, including its AGL prerequisite."""
    if (phase in {"PERCH", "FINAL_TURN"} and agl_ft is not None and along_m >= 0.0
            and abs(lateral_m) > MISSED_FINAL_LATERAL_LIMIT_WIDTHS * runway_width_m):
        error_widths = abs(lateral_m) / runway_width_m
        return (
            f"missed final intercept: passed threshold {error_widths:.2f} runway "
            f"widths off centerline ({abs(lateral_m):.0f} m on a "
            f"{runway_width_m:.0f}-m runway)"
        )
    return None


def unstable_final_reason(
    *, phase: str, agl_ft: float | None, along_m: float, lateral_m: float,
    runway_width_m: float, heading_error_deg: float | None,
    bank_deg: float | None, ias_kts: float | None,
    stabilized_reference_kts: float | None,
    rollout_lateral_m: float | None = None,
) -> str | None:
    """Evaluate without state changes, preserving original reason precedence.

    In the final turn's 300-500 ft band the jet may still be up to 35 degrees
    from runway heading. An on-time turn is then still r(1 - cos 35) from
    centerline, roughly 200 m at pattern speed, whatever the runway width.
    When ``rollout_lateral_m`` is given, that band judges the predicted
    roll-out offset (current offset less what the current turn will still
    remove) instead of the instantaneous one. The limit itself is unchanged.
    """
    missed = missed_intercept_reason(
        phase=phase, agl_ft=agl_ft, along_m=along_m,
        lateral_m=lateral_m, runway_width_m=runway_width_m,
    )
    if missed is not None:
        return missed
    limits = final_limits(phase, agl_ft, stabilized_reference_kts)
    if limits is None:
        return None
    gate_lateral_m, label = lateral_m, "centerline error"
    if limits.gate_id == "turn_300_to_500_ft" and rollout_lateral_m is not None:
        gate_lateral_m, label = rollout_lateral_m, "predicted roll-out centerline error"
    if abs(gate_lateral_m) > limits.lateral_limit_widths * runway_width_m:
        error_widths = abs(gate_lateral_m) / runway_width_m
        return (
            f"unstable final at {agl_ft:.0f} ft AGL: {label} "
            f"{error_widths:.2f} runway widths exceeds {limits.lateral_limit_widths:.0f} "
            f"({abs(gate_lateral_m):.0f} m on a {runway_width_m:.0f}-m runway)"
        )
    heading_error = abs(heading_error_deg or 0.0)
    if heading_error > limits.heading_limit_deg:
        return (
            f"unstable final at {agl_ft:.0f} ft AGL: heading error "
            f"{heading_error:.1f} degrees exceeds {limits.heading_limit_deg:.0f} degrees"
        )
    bank = abs(bank_deg or 0.0)
    if bank > limits.bank_limit_deg:
        return (
            f"unstable final at {agl_ft:.0f} ft AGL: bank "
            f"{bank:.1f} degrees exceeds {limits.bank_limit_deg:.0f} degrees"
        )
    if ias_kts is not None and ias_kts > limits.speed_limit_kts:
        return (
            f"unstable final at {agl_ft:.0f} ft AGL: IAS "
            f"{ias_kts:.0f} kt exceeds {limits.speed_limit_kts:.0f} kt"
        )
    return None
