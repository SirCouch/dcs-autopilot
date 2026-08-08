"""Guarded executor for the 93rd F-16 overhead landing trainer."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .control import ControllerConfig, FlightController
from .mission import FEET_TO_METERS, NM_M, MissionState, Runway, RunwayGeometry, runway_geometry
from .models import AxisCommand, FlightDirective, Telemetry, clamp
from .safety import SafetyGate, TargetLimits

PROFILE_NAME = "93rd-F16-LT-PG"


def angle_diff(a_deg: float, b_deg: float) -> float:
    return (a_deg - b_deg + 180.0) % 360.0 - 180.0


@dataclass(frozen=True, slots=True)
class LandingGuidance:
    trainer_phase: str
    control_stage: str
    directive: FlightDirective
    max_bank_deg: float
    gear_down: bool | None
    wheel_brake: bool
    geometry: RunwayGeometry
    target_agl_ft: float

    def as_dict(self) -> dict[str, object]:
        return {
            "name": PROFILE_NAME,
            "trainer_phase": self.trainer_phase,
            "control_stage": self.control_stage,
            "target": self.directive.as_dict(),
            "maximum_bank_deg": self.max_bank_deg,
            "gear_down": self.gear_down,
            "wheel_brake": self.wheel_brake,
            "runway_relative": {
                "along_nm": round(self.geometry.along_nm, 3),
                "lateral_nm": round(self.geometry.lateral_nm, 3),
                "lineup_deg": None
                if self.geometry.lineup_deg is None
                else round(self.geometry.lineup_deg, 2),
                "glidepath_deg": None
                if self.geometry.glidepath_deg is None
                else round(self.geometry.glidepath_deg, 2),
            },
            "target_agl_ft": round(self.target_agl_ft),
        }


class LandingProfileExecutor:
    """Translate the trainer's authoritative phase into bounded flight commands.

    The normal MCP controller remains untouched. This executor owns a dedicated
    landing controller and is usable only after the exact F16LT mission feed has
    supplied a runway.
    """

    def __init__(self, runway: Runway, *, traffic_side: str = "left") -> None:
        if traffic_side not in {"left", "right"}:
            raise ValueError("traffic_side must be 'left' or 'right'")
        self.runway = runway
        self.traffic_side = traffic_side
        self.side = -1.0 if traffic_side == "left" else 1.0
        self._break_committed = False
        self._final_speed_kts: float | None = None
        self._last_guidance: LandingGuidance | None = None
        landing_safety = SafetyGate(
            TargetLimits(
                min_altitude_ft=-100.0,
                max_altitude_ft=50_000.0,
                min_airspeed_kts=0.0,
                max_airspeed_kts=600.0,
            ),
            landing_mode=True,
        )
        self.controller = FlightController(
            ControllerConfig(
                max_bank_deg=65.0,
                max_roll_command=0.45,
                max_climb_mps=10.0,
                max_descent_mps=12.0,
                roll_gain=0.95,
                roll_rate_damping=0.42,
                vertical_speed_gain=0.06,
                pitch_gain=1.1,
                throttle_trim=0.57,
                throttle_speed_gain=0.014,
                pitch_slew_per_s=1.1,
                roll_slew_per_s=0.8,
                throttle_slew_per_s=0.65,
                bank_pitch_feedforward=0.09,
            ),
            safety=landing_safety,
        )

    @property
    def last_guidance(self) -> LandingGuidance | None:
        return self._last_guidance

    def reset(self) -> None:
        self.controller.reset()
        self._break_committed = False
        self._final_speed_kts = None
        self._last_guidance = None

    def update(
        self,
        telemetry: Telemetry,
        mission: MissionState,
        *,
        dt: float,
    ) -> AxisCommand:
        guidance = self.guidance(telemetry, mission)
        self._last_guidance = guidance
        command = self.controller.update(
            telemetry,
            guidance.directive,
            dt=dt,
            max_bank_deg=guidance.max_bank_deg,
        )
        command = AxisCommand(
            pitch=command.pitch,
            roll=command.roll,
            rudder=command.rudder,
            throttle=command.throttle,
            gear_down=guidance.gear_down,
            wheel_brake=guidance.wheel_brake,
        )
        if guidance.control_stage == "FLARE":
            command = self._flare_command(telemetry, command, guidance)
        elif guidance.control_stage in {"TOUCHDOWN", "ROLLOUT", "STOPPED"}:
            command = self._rollout_command(telemetry, guidance)
        return command.bounded()

    def guidance(self, telemetry: Telemetry, mission: MissionState) -> LandingGuidance:
        geometry = runway_geometry(self.runway, telemetry)
        phase = mission.phase
        target_agl = 1500.0
        heading = self.runway.heading_deg
        speed = 320.0
        max_bank = 15.0
        gear_down: bool | None = None
        wheel_brake = False
        stage = phase

        if phase in {"SEARCH", "ARMING"}:
            stage = "INITIAL_CAPTURE"
        elif phase == "INITIAL":
            break_start_m = min(1200.0, self.runway.length_m * 0.35)
            if geometry.along_m >= break_start_m:
                self._break_committed = True
            if self._break_committed:
                stage = "BREAK_ENTRY"
                heading = (self.runway.reciprocal_deg - self.side * 0.1) % 360.0
                speed = 220.0
                max_bank = 65.0
        elif phase == "BREAK":
            stage = "BREAK"
            heading = self.runway.reciprocal_deg
            speed = 220.0
            max_bank = 65.0
            if telemetry.ias_kts is not None and telemetry.ias_kts <= 280.0:
                gear_down = True
        elif phase == "DOWNWIND":
            stage = "DOWNWIND"
            target_lateral_m = self.side * 1.2 * NM_M
            lateral_error_m = target_lateral_m - geometry.lateral_m
            intercept = clamp(-lateral_error_m / NM_M * 12.0, -18.0, 18.0)
            heading = (self.runway.reciprocal_deg + intercept) % 360.0
            speed = 200.0
            max_bank = 25.0
            if telemetry.ias_kts is not None and telemetry.ias_kts <= 280.0:
                gear_down = True
        elif phase in {"PERCH", "FINAL_TURN"}:
            stage = "FINAL_TURN"
            heading = (self.runway.heading_deg - self.side * 0.1) % 360.0
            if telemetry.ias_kts is not None and telemetry.aoa_rad is not None:
                aoa_deg = math.degrees(telemetry.aoa_rad)
                speed = clamp(telemetry.ias_kts + (aoa_deg - 11.0) * 4.0, 145.0, 185.0)
            else:
                speed = 165.0
            max_bank = 45.0
            gear_down = True
            heading_offset = abs(
                angle_diff(telemetry.heading_deg or heading, self.runway.heading_deg)
            )
            if heading_offset >= 90.0:
                target_agl = 800.0 + (heading_offset - 90.0) / 90.0 * 700.0
            else:
                range_m = math.hypot(geometry.along_m, geometry.lateral_m)
                glidepath_agl = math.tan(math.radians(2.5)) * range_m / FEET_TO_METERS
                turn_agl = 250.0 + heading_offset / 90.0 * 550.0
                target_agl = max(glidepath_agl, turn_agl)
        elif phase in {"FINAL", "SHORT_FINAL"}:
            stage = "FINAL"
            lateral_error_m = -geometry.lateral_m
            intercept = clamp(lateral_error_m / NM_M * 14.0, -15.0, 15.0)
            heading = (self.runway.heading_deg + intercept) % 360.0
            if self._final_speed_kts is None:
                self._final_speed_kts = clamp(telemetry.ias_kts or 160.0, 145.0, 175.0)
            speed = self._final_speed_kts
            max_bank = 15.0
            gear_down = True
            range_m = math.hypot(geometry.along_m, geometry.lateral_m)
            target_agl = max(35.0, math.tan(math.radians(2.5)) * range_m / FEET_TO_METERS)
            agl_ft = None if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS
            if phase == "SHORT_FINAL" or (agl_ft is not None and agl_ft <= 50.0):
                stage = "FLARE"
                aiming_point_m = 1000.0 * FEET_TO_METERS
                remaining_m = max(0.0, aiming_point_m - geometry.along_m)
                target_agl = math.tan(math.radians(1.3)) * remaining_m / FEET_TO_METERS
        elif phase == "TOUCHDOWN":
            stage = "TOUCHDOWN"
            heading = self.runway.heading_deg
            speed = 100.0
            max_bank = 5.0
            gear_down = True
        elif phase == "ROLLOUT":
            stage = "ROLLOUT"
            heading = self.runway.heading_deg
            speed = 20.0
            max_bank = 5.0
            gear_down = True
            ground_speed = telemetry.ground_speed_kts or telemetry.ias_kts or 0.0
            wheel_brake = ground_speed <= 95.0
        elif phase == "DEBRIEF":
            stage = "STOPPED"
            heading = self.runway.heading_deg
            speed = 0.0
            max_bank = 5.0
            gear_down = True
            wheel_brake = True

        altitude_ft = self.runway.threshold_y_m / FEET_TO_METERS + target_agl
        directive = FlightDirective(
            heading_deg=heading,
            altitude_ft=altitude_ft,
            airspeed_kts=speed,
            rationale=f"{PROFILE_NAME}: {stage}",
            source="codex-mission-profile",
        )
        return LandingGuidance(
            trainer_phase=phase,
            control_stage=stage,
            directive=directive,
            max_bank_deg=max_bank,
            gear_down=gear_down,
            wheel_brake=wheel_brake,
            geometry=geometry,
            target_agl_ft=target_agl,
        )

    def _flare_command(
        self,
        telemetry: Telemetry,
        base: AxisCommand,
        guidance: LandingGuidance,
    ) -> AxisCommand:
        pitch_deg = math.degrees(telemetry.pitch_rad or 0.0)
        agl_ft = 0.0 if telemetry.agl_m is None else telemetry.agl_m / FEET_TO_METERS
        flare_progress = clamp((50.0 - agl_ft) / 40.0, 0.0, 1.0)
        target_pitch_deg = 7.0 + 4.0 * flare_progress
        descent = telemetry.vertical_speed_mps or 0.0
        height_error_m = (guidance.target_agl_ft - agl_ft) * FEET_TO_METERS
        ground_speed_mps = (telemetry.ground_speed_kts or 155.0) / 1.9438444924406
        target_descent_mps = clamp(
            height_error_m * 0.12 - ground_speed_mps * math.tan(math.radians(1.3)),
            -3.0,
            -0.2,
        )
        if agl_ft <= 8.0:
            target_descent_mps = -0.2
        pitch = clamp(
            0.12 + (target_pitch_deg - pitch_deg) * 0.045 + (target_descent_mps - descent) * 0.06,
            -0.15,
            0.55,
        )
        return AxisCommand(
            pitch=max(base.pitch, pitch),
            roll=base.roll,
            rudder=base.rudder,
            throttle=min(base.throttle, 0.25),
            gear_down=True,
            wheel_brake=False,
        )

    def _rollout_command(
        self,
        telemetry: Telemetry,
        guidance: LandingGuidance,
    ) -> AxisCommand:
        pitch_deg = math.degrees(telemetry.pitch_rad or 0.0)
        bank_deg = math.degrees(telemetry.bank_rad or 0.0)
        ground_speed = telemetry.ground_speed_kts or telemetry.ias_kts or 0.0
        hold_aerobrake = ground_speed > 100.0
        if hold_aerobrake:
            pitch = clamp(0.25 + (11.0 - pitch_deg) * 0.05, -0.1, 0.65)
        else:
            pitch = clamp(-0.12 + (0.5 - pitch_deg) * 0.04, -0.35, 0.15)
        heading_error = angle_diff(telemetry.heading_deg or 0.0, self.runway.heading_deg)
        lateral = guidance.geometry.lateral_m
        rudder = clamp(-heading_error * 0.015 - lateral * 0.008, -0.25, 0.25)
        roll = clamp(-math.radians(bank_deg) * 0.5, -0.1, 0.1)
        return AxisCommand(
            pitch=pitch,
            roll=roll,
            rudder=rudder,
            throttle=0.0,
            gear_down=True,
            wheel_brake=guidance.wheel_brake,
        )
