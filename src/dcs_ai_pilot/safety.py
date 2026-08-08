"""Target validation and last-line flight-envelope guards."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

from .models import AxisCommand, FlightDirective, MPS_TO_KNOTS, Telemetry, clamp


class SafetyViolation(ValueError):
    """Raised when a requested high-level target is outside configured limits."""


@dataclass(frozen=True, slots=True)
class TargetLimits:
    min_altitude_ft: float = 1_000.0
    max_altitude_ft: float = 50_000.0
    min_airspeed_kts: float = 150.0
    max_airspeed_kts: float = 600.0


class SafetyGate:
    def __init__(self, limits: TargetLimits | None = None) -> None:
        self.limits = limits or TargetLimits()

    def validate_directive(self, directive: FlightDirective) -> FlightDirective:
        result = directive.normalized()
        if not self.limits.min_altitude_ft <= result.altitude_ft <= self.limits.max_altitude_ft:
            raise SafetyViolation(
                f"target altitude must be {self.limits.min_altitude_ft:.0f}-"
                f"{self.limits.max_altitude_ft:.0f} ft"
            )
        if not self.limits.min_airspeed_kts <= result.airspeed_kts <= self.limits.max_airspeed_kts:
            raise SafetyViolation(
                f"target airspeed must be {self.limits.min_airspeed_kts:.0f}-"
                f"{self.limits.max_airspeed_kts:.0f} kt"
            )
        return result

    def guard_axes(self, telemetry: Telemetry, command: AxisCommand) -> AxisCommand:
        """Override obviously unsafe demands, independent of the planner."""

        guarded = command.bounded()
        bank = telemetry.bank_rad
        pitch = telemetry.pitch_rad
        ias_kts = None if telemetry.ias_mps is None else telemetry.ias_mps * MPS_TO_KNOTS

        if bank is not None and abs(math.degrees(bank)) > 55.0:
            guarded = replace(
                guarded,
                roll=-math.copysign(max(0.75, abs(guarded.roll)), bank),
            )
        if pitch is not None and math.degrees(pitch) < -20.0:
            guarded = replace(guarded, pitch=max(0.75, guarded.pitch))
        if pitch is not None and math.degrees(pitch) > 25.0:
            guarded = replace(guarded, pitch=min(-0.35, guarded.pitch))

        if ias_kts is not None and ias_kts < 140.0:
            guarded = replace(guarded, throttle=1.0, roll=clamp(guarded.roll, -0.3, 0.3))
            if pitch is not None and math.degrees(pitch) > 8.0:
                guarded = replace(guarded, pitch=min(guarded.pitch, -0.15))
        elif ias_kts is not None and ias_kts > 650.0:
            guarded = replace(guarded, throttle=0.0, pitch=max(guarded.pitch, 0.1))

        if (
            telemetry.agl_m is not None
            and telemetry.agl_m < 300.0
            and telemetry.vertical_speed_mps is not None
            and telemetry.vertical_speed_mps < -2.0
        ):
            guarded = replace(
                guarded,
                pitch=max(0.6, guarded.pitch),
                roll=clamp(guarded.roll, -0.2, 0.2),
                throttle=1.0,
            )
        return guarded.bounded()
