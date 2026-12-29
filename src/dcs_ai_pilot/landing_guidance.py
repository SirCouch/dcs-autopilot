"""Pure landing guidance value object and runway-performance helpers.

Extracted from ``landing.py`` so pure guidance contracts, stopping-distance
physics, and aimpoint schedules remain decoupled from the stateful executor.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

from .airframe import braking_deceleration_mps2
from .f16lt import TOUCHDOWN_AIMPOINT_FT
from .landing_policy import LANDING_POLICY_VERSION
from .mission import FEET_TO_METERS, RunwayGeometry, RunwaySituation
from .models import FlightDirective, Telemetry, clamp

# Generic overhead profile; the 93rd F16LT trainer is an optional enrichment.
PROFILE_NAME = "F16-OVERHEAD"
FINAL_APPROACH_HEADING_BANK_GAIN = 3.5
COURSE_HOLD_TIME_CONSTANT_S = 6.0
ROLLOUT_BRAKE_RESERVE_M = 200.0
ROLLOUT_BRAKE_RESPONSE_S = 1.0
SHORT_RUNWAY_AIMPOINT_FRACTION = 0.12
SHORT_RUNWAY_MIN_AIMPOINT_FT = 750.0
LONG_LANDING_TOUCHDOWN_ALLOWANCE_S = 2.0


def course_hold_bank_gain(telemetry: Telemetry, minimum: float) -> float:
    """Heading-to-bank gain for a COURSE_HOLD_TIME_CONSTANT_S heading response."""
    speed = telemetry.true_airspeed_mps or telemetry.tas_mps or telemetry.ias_mps or 0.0
    return clamp(
        speed / (9.80665 * COURSE_HOLD_TIME_CONSTANT_S),
        minimum,
        max(minimum, FINAL_APPROACH_HEADING_BANK_GAIN),
    )


def touchdown_aimpoint_ft(runway_length_m: float) -> float:
    return clamp(
        SHORT_RUNWAY_AIMPOINT_FRACTION * runway_length_m / FEET_TO_METERS,
        SHORT_RUNWAY_MIN_AIMPOINT_FT,
        TOUCHDOWN_AIMPOINT_FT,
    )


def stopping_distance_m(
    ground_speed_mps: float,
    *,
    airborne: bool = False,
    mass_kg: float | None = None,
    slope_percent: float = 0.0,
) -> float:
    """Pavement this controller needs to stop from ``ground_speed_mps``.

    Ground speed already carries wind and air density. Braking is
    brake-torque limited, so a heavier jet decelerates less
    (``airframe.braking_deceleration_mps2``; 2.5 m/s^2 at 30,000 lb).
    """

    speed = max(0.0, ground_speed_mps)
    float_m = speed * LONG_LANDING_TOUCHDOWN_ALLOWANCE_S if airborne else 0.0
    # Uphill (positive slope in the landing direction) helps; downhill hurts.
    deceleration = max(1.0, braking_deceleration_mps2(mass_kg) + 9.80665 * slope_percent / 100.0)
    return (
        float_m
        + speed * speed / (2.0 * deceleration)
        + speed * ROLLOUT_BRAKE_RESPONSE_S
        + ROLLOUT_BRAKE_RESERVE_M
    )


@dataclass(frozen=True, slots=True)
class LandingGuidance:
    trainer_phase: str
    control_stage: str
    directive: FlightDirective
    max_bank_deg: float
    gear_down: bool | None
    wheel_brake: bool
    geometry: RunwayGeometry
    situation: RunwaySituation
    target_agl_ft: float
    target_aoa_deg: float | None = None
    landing_weight_lb: float | None = None
    landing_weight_source: str | None = None
    go_around_reason: str | None = None
    stabilized_reference_kts: float | None = None
    predicted_rollout_lateral_m: float | None = None
    airframe: dict[str, object] | None = None

    def as_dict(self) -> dict[str, object]:
        return {
            "name": PROFILE_NAME,
            "trainer_phase": self.trainer_phase,
            "control_stage": self.control_stage,
            "target": self.directive.as_dict(),
            "maximum_bank_deg": self.max_bank_deg,
            "gear_down": self.gear_down,
            "wheel_brake": self.wheel_brake,
            "runway_relative": self.situation.as_dict(),
            "energy_reference": {
                "target_aoa_deg": None
                if self.target_aoa_deg is None
                else round(self.target_aoa_deg, 1),
                "estimated_landing_weight_lb": None
                if self.landing_weight_lb is None
                else round(self.landing_weight_lb),
                "landing_weight_source": self.landing_weight_source,
            },
            "target_agl_ft": round(self.target_agl_ft),
            "go_around_reason": self.go_around_reason,
            "airframe": self.airframe,
            "advisory_context": {
                "policy_version": LANDING_POLICY_VERSION,
                "profile": PROFILE_NAME,
                "trainer_phase": self.trainer_phase,
                "runway": asdict(self.situation.runway),
                "target": {
                    "airspeed_kts": self.directive.airspeed_kts,
                    "source": self.directive.source,
                    "id": f"{LANDING_POLICY_VERSION}:{self.control_stage}",
                    "altitude_ft_msl": self.directive.altitude_ft,
                    "height_above_threshold_ft": self.target_agl_ft,
                },
                "stabilized_reference_kts": self.stabilized_reference_kts,
                "predicted_rollout_lateral_m": self.predicted_rollout_lateral_m,
                "guard": {
                    "active": self.go_around_reason is not None,
                    "reasons": [] if self.go_around_reason is None else [self.go_around_reason],
                },
                "required_gear_down": self.gear_down,
                "units": {"altitude": "ft", "airspeed": "kt", "angles": "deg"},
            },
        }
