"""Universal weight-, density-, and crosswind-adaptive F-16C takeoff controller.

Works on any runway on any DCS map: spools on brakes, tracks centerline with
NWS below 60 KCAS and aerodynamic rudder above, disengages NWS cleanly on the
roll, rotates at weight- and density-adjusted VR, retracts gear on positive
rate before 240 KCAS, and climbs clear of departure terrain to cruise altitude.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .airframe import AirframeEstimator
from .control import ControllerConfig, FlightController
from .f16lt import angle_diff
from .mission import FEET_TO_METERS, Runway, runway_geometry
from .models import (
    MPS_TO_KNOTS,
    AxisCommand,
    CockpitAction,
    CockpitState,
    EngineState,
    FlightDirective,
    Telemetry,
    Vec3,
    clamp,
)
from .runway_suitability import isa_density_ratio
from .startup import CMD_HOTAS_NWS, DEV_HOTAS

REFERENCE_TAKEOFF_WEIGHT_LB = 24_000.0
REFERENCE_VR_KTS = 148.0


def takeoff_rotate_speed_kts(weight_lb: float | None) -> float:
    """F-16C rotation CAS scaled by sqrt(gross weight / reference weight)."""
    effective_lb = clamp(weight_lb or REFERENCE_TAKEOFF_WEIGHT_LB, 20_000.0, 42_000.0)
    return clamp(
        REFERENCE_VR_KTS * math.sqrt(effective_lb / REFERENCE_TAKEOFF_WEIGHT_LB), 140.0, 185.0
    )


@dataclass(frozen=True, slots=True)
class TakeoffConfig:
    cruise_altitude_ft: float = 15_000.0
    climb_airspeed_kts: float = 300.0
    handoff_agl_ft: float = 1_500.0
    handoff_min_ias_kts: float = 230.0
    spool_hold_s: float = 2.0
    nws_disengage_kts: float = 60.0
    rotation_pitch_deg: float = 10.5
    rotation_pitch_gain: float = 0.095
    rotation_max_pitch: float = 0.85
    gear_retract_agl_ft: float = 35.0
    gear_retract_min_vs_fpm: float = 200.0
    gear_retract_max_throttle: float = 0.80
    afterburner_weight_threshold_lb: float = 28_000.0
    afterburner_runway_length_m: float = 2_400.0


@dataclass(frozen=True, slots=True)
class TakeoffGuidance:
    stage: str
    reason: str
    v_rotate_kts: float
    ias_kts: float
    agl_ft: float
    lateral_m: float
    target_throttle: float
    gear_down: bool
    complete: bool

    def as_dict(self) -> dict[str, object]:
        return {
            "stage": self.stage,
            "reason": self.reason,
            "v_rotate_kts": round(self.v_rotate_kts, 1),
            "ias_kts": round(self.ias_kts, 1),
            "agl_ft": round(self.agl_ft, 1),
            "lateral_m": round(self.lateral_m, 1),
            "target_throttle": round(self.target_throttle, 2),
            "gear_down": self.gear_down,
            "complete": self.complete,
        }


class TakeoffExecutor:
    """Closed-loop F-16C runway takeoff and initial terrain-cleared climb."""

    def __init__(
        self,
        runway: Runway,
        *,
        config: TakeoffConfig | None = None,
        departure_terrain_m: float | None = None,
    ) -> None:
        self.runway = runway
        self.config = config or TakeoffConfig()
        self.departure_terrain_m = (
            departure_terrain_m
            if departure_terrain_m is not None and math.isfinite(departure_terrain_m)
            else None
        )
        self.climb_controller = FlightController(
            ControllerConfig(
                max_bank_deg=20.0,
                max_roll_command=0.25,
                max_climb_mps=25.0,
                max_descent_mps=8.0,
                pitch_gain=1.1,
                pitch_rate_damping=2.2,
                throttle_trim=0.85,
                throttle_speed_gain=0.015,
                throttle_speed_integral_gain=0.002,
            )
        )
        self.airframe = AirframeEstimator()
        self.reset()

    def reset(self) -> None:
        self.stage = "SPOOL"
        self.reason = "spooling engine on brakes"
        self._entered_t: float | None = None
        self._prev_pitch = 0.0
        self._prev_roll = 0.0
        self._prev_rudder = 0.0
        self._prev_throttle = 0.0
        self._nws_disengage_sent = False
        self._nws_release_pending = False
        self._gear_retracted = False
        self.climb_controller.reset()
        self.last_guidance: TakeoffGuidance | None = None

    @property
    def complete(self) -> bool:
        return self.stage == "COMPLETE"

    def _takeoff_throttle(self) -> float:
        weight = self.airframe.weight_lb or REFERENCE_TAKEOFF_WEIGHT_LB
        sigma = isa_density_ratio(max(0.0, self.runway.threshold_y_m))
        need_ab = (
            weight >= self.config.afterburner_weight_threshold_lb
            or self.runway.length_m <= self.config.afterburner_runway_length_m
            or sigma < 0.88
        )
        return 1.0 if need_ab else 0.85

    def arming_failure(self, telemetry: Telemetry) -> str | None:
        if telemetry.aircraft != "F-16C_50":
            return "takeoff supports only the F-16C_50"
        if telemetry.position_m is None or telemetry.heading_deg is None:
            return "takeoff requires ownship position and heading"
        if telemetry.agl_m is not None and telemetry.agl_m > 15.0:
            return "takeoff requires the aircraft to be on the runway"
        geom = runway_geometry(self.runway, telemetry)
        if abs(geom.lateral_m) > max(20.0, self.runway.width_m * 0.6):
            return f"aircraft is {abs(geom.lateral_m):.0f} m off runway centerline"
        hdg_err = abs(angle_diff(telemetry.heading_deg, self.runway.heading_deg))
        if hdg_err > 18.0:
            return f"aircraft heading is {hdg_err:.1f} deg off runway {self.runway.designator}"
        return None

    def envelope_failure(self, telemetry: Telemetry) -> str | None:
        if telemetry.aircraft != "F-16C_50":
            return "aircraft changed during takeoff"
        geom = runway_geometry(self.runway, telemetry)
        if self.stage in {"SPOOL", "GROUND_ROLL", "ROTATION"}:
            if abs(geom.lateral_m) > max(28.0, self.runway.width_m * 0.75):
                return f"runway lateral excursion ({geom.lateral_m:.0f} m) during {self.stage}"
            if geom.along_m > self.runway.length_m + 50.0 and (telemetry.agl_m or 0.0) < 5.0:
                return "aircraft ran off departure end of runway"
        if telemetry.pitch_rad is not None and math.degrees(telemetry.pitch_rad) > 25.0:
            return "excessive pitch attitude during takeoff"
        if telemetry.bank_rad is not None and abs(math.degrees(telemetry.bank_rad)) > 35.0:
            return "excessive bank angle during takeoff"
        return None

    def _slew(self, prev: float, target: float, rate: float, dt: float) -> float:
        delta = rate * dt
        return clamp(target, prev - delta, prev + delta)

    def update(self, telemetry: Telemetry, *, dt: float) -> AxisCommand:
        if telemetry.position_m is None or telemetry.heading_deg is None:
            raise ValueError("takeoff requires position and heading telemetry")
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("takeoff dt must be positive and finite")

        self.airframe.update(telemetry)
        now = telemetry.model_time
        if self._entered_t is None:
            self._entered_t = now

        geom = runway_geometry(self.runway, telemetry)
        ias_kts = telemetry.ias_kts or 0.0
        agl_ft = (telemetry.agl_m or 0.0) / FEET_TO_METERS
        vs_fpm = (telemetry.vertical_speed_mps or 0.0) / FEET_TO_METERS * 60.0
        pitch_deg = 0.0 if telemetry.pitch_rad is None else math.degrees(telemetry.pitch_rad)
        bank_deg = 0.0 if telemetry.bank_rad is None else math.degrees(telemetry.bank_rad)
        v_rotate = takeoff_rotate_speed_kts(self.airframe.weight_lb)
        target_throttle = self._takeoff_throttle()

        action: CockpitAction | None = None
        if self._nws_release_pending:
            action = CockpitAction(DEV_HOTAS, CMD_HOTAS_NWS, 0.0)
            self._nws_release_pending = False

        # Runway centerline tracking law (heading + lateral offset).
        heading_err = angle_diff(self.runway.heading_deg, telemetry.heading_deg)
        centerline_corr = clamp(-geom.lateral_m * 0.45, -10.0, 10.0)
        steer_err = heading_err + centerline_corr
        rudder_gain = 0.030 if ias_kts < self.config.nws_disengage_kts else 0.045
        raw_rudder = clamp(steer_err * rudder_gain, -0.75, 0.75)

        if self.stage == "SPOOL":
            elapsed = now - self._entered_t
            rpm = None if telemetry.engine is None else telemetry.engine.rpm_pct
            if elapsed >= self.config.spool_hold_s and (rpm is None or rpm >= 72.0):
                self.stage = "GROUND_ROLL"
                self.reason = f"accelerating to VR ({v_rotate:.0f} KCAS)"
            pitch = 0.0
            roll = 0.0
            rudder = 0.0
            throttle = self._slew(self._prev_throttle, 0.65, 0.6, dt)
            wheel_brake = True
            gear_down = True

        elif self.stage == "GROUND_ROLL":
            # Disengage NWS cleanly at ~60 KCAS so aerodynamic rudder takes over.
            if (
                ias_kts >= self.config.nws_disengage_kts
                and not self._nws_disengage_sent
                and telemetry.cockpit is not None
                and telemetry.cockpit.nws_engaged is not None
                and telemetry.cockpit.nws_engaged >= 0.5
            ):
                action = CockpitAction(DEV_HOTAS, CMD_HOTAS_NWS, 1.0)
                self._nws_disengage_sent = True
                self._nws_release_pending = True

            if ias_kts >= v_rotate:
                self.stage = "ROTATION"
                self.reason = (
                    f"rotating at {ias_kts:.0f} KCAS to "
                    f"{self.config.rotation_pitch_deg:.0f} deg pitch"
                )
            pitch = self._slew(self._prev_pitch, 0.0, 0.6, dt)
            # Keep wings level in crosswinds on the roll.
            roll = self._slew(self._prev_roll, clamp(-bank_deg * 0.04, -0.25, 0.25), 0.8, dt)
            rudder = self._slew(self._prev_rudder, raw_rudder, 1.5, dt)
            throttle = self._slew(self._prev_throttle, target_throttle, 0.7, dt)
            wheel_brake = False
            gear_down = True

        elif self.stage == "ROTATION":
            pitch_err = self.config.rotation_pitch_deg - pitch_deg
            pitch = self._slew(
                self._prev_pitch,
                clamp(
                    pitch_err * self.config.rotation_pitch_gain,
                    -0.1,
                    self.config.rotation_max_pitch,
                ),
                1.2,
                dt,
            )
            roll = self._slew(self._prev_roll, clamp(-bank_deg * 0.05, -0.25, 0.25), 0.8, dt)
            rudder = self._slew(self._prev_rudder, raw_rudder * 0.5, 1.2, dt)
            throttle = self._slew(self._prev_throttle, target_throttle, 0.7, dt)
            wheel_brake = False
            gear_down = True
            if (
                agl_ft >= self.config.gear_retract_agl_ft
                and vs_fpm >= self.config.gear_retract_min_vs_fpm
            ):
                self.stage = "INITIAL_CLIMB"
                self.reason = "positive rate; gear up and climbing to cruise"
                self._gear_retracted = True

        else:  # INITIAL_CLIMB or COMPLETE
            gear_down = False
            wheel_brake = False
            self._gear_retracted = True
            dep_floor_ft = self.config.cruise_altitude_ft
            if self.departure_terrain_m is not None:
                dep_floor_ft = max(
                    dep_floor_ft, self.departure_terrain_m / FEET_TO_METERS + 2_000.0
                )
            if telemetry.agl_m is not None:
                local_ground_ft = (telemetry.position_m.y - telemetry.agl_m) / FEET_TO_METERS
                dep_floor_ft = max(dep_floor_ft, local_ground_ft + 2_000.0)
            climb_alt_ft = clamp(dep_floor_ft, 2_000.0, 50_000.0)
            directive = FlightDirective(
                heading_deg=self.runway.heading_deg,
                altitude_ft=climb_alt_ft,
                airspeed_kts=self.config.climb_airspeed_kts,
                rationale="takeoff initial climb",
                source="takeoff",
            )
            cmd = self.climb_controller.update(telemetry, directive, dt=dt)
            climb_thr = (
                max(cmd.throttle, 0.70)
                if ias_kts < self.config.climb_airspeed_kts - 20.0
                else cmd.throttle
            )
            if telemetry.gear_down is not False and ias_kts > 215.0:
                climb_thr = min(climb_thr, self.config.gear_retract_max_throttle)
            pitch, roll, rudder, throttle = cmd.pitch, cmd.roll, 0.0, climb_thr
            if (
                self.stage == "INITIAL_CLIMB"
                and agl_ft >= self.config.handoff_agl_ft
                and ias_kts >= self.config.handoff_min_ias_kts
                and telemetry.gear_down is False
            ):
                self.stage = "COMPLETE"
                self.reason = "takeoff and initial climb complete; ready for en-route navigation"

        self._prev_pitch = pitch
        self._prev_roll = roll
        self._prev_rudder = rudder
        self._prev_throttle = throttle

        self.last_guidance = TakeoffGuidance(
            stage=self.stage,
            reason=self.reason,
            v_rotate_kts=v_rotate,
            ias_kts=ias_kts,
            agl_ft=agl_ft,
            lateral_m=geom.lateral_m,
            target_throttle=target_throttle,
            gear_down=gear_down,
            complete=self.complete,
        )
        return AxisCommand(
            pitch=pitch,
            roll=roll,
            rudder=rudder,
            throttle=throttle,
            gear_down=gear_down,
            wheel_brake=wheel_brake,
            cockpit_action=action,
        ).bounded()


class TakeoffSimPlant:
    """Offline runway-roll + rotation + gear-retraction + climb simulator."""

    def __init__(
        self,
        runway: Runway,
        *,
        weight_lb: float = 24_000.0,
        crosswind_kts: float = 0.0,
        initial_lateral_m: float = 0.0,
        nws_engaged: bool = True,
    ) -> None:
        self.runway = runway
        self.weight_lb = weight_lb
        self.crosswind_mps = crosswind_kts / MPS_TO_KNOTS
        self.time_s = 0.0
        hdg = runway.heading_rad
        self.north_m = (
            runway.threshold_x_m + 35.0 * math.cos(hdg) - initial_lateral_m * math.sin(hdg)
        )
        self.east_m = (
            runway.threshold_z_m + 35.0 * math.sin(hdg) + initial_lateral_m * math.cos(hdg)
        )
        self.altitude_m = runway.threshold_y_m + 2.0
        self.heading_rad = hdg
        self.pitch_rad = 0.0
        self.bank_rad = 0.0
        self.speed_mps = 0.0
        self.vertical_speed_mps = 0.0
        self.gear_val = 1.0
        self.nws_engaged = nws_engaged
        self.rpm_pct = 68.0
        self.airborne = False

    def step(self, command: AxisCommand, dt: float) -> None:
        if (
            command.cockpit_action is not None
            and command.cockpit_action.device == DEV_HOTAS
            and command.cockpit_action.command == CMD_HOTAS_NWS
            and command.cockpit_action.value > 0.5
        ):
            self.nws_engaged = not self.nws_engaged

        sigma = isa_density_ratio(max(0.0, self.altitude_m))
        target_rpm = 65.0 + 38.0 * command.throttle
        self.rpm_pct += (target_rpm - self.rpm_pct) * min(1.0, dt * 1.8)
        weight_ratio = REFERENCE_TAKEOFF_WEIGHT_LB / max(self.weight_lb, 18_000.0)
        thrust_accel = (command.throttle * 9.5) * weight_ratio * (0.65 + 0.35 * sigma)
        brake_accel = 4.0 if (command.wheel_brake and not self.airborne) else 0.0
        drag_accel = 0.00018 * self.speed_mps * self.speed_mps + (
            0.08 if not self.airborne else 0.0
        )
        gravity_term = 9.80665 * math.sin(self.pitch_rad) if self.airborne else 0.0
        self.speed_mps = max(
            0.0, self.speed_mps + (thrust_accel - brake_accel - drag_accel - gravity_term) * dt
        )

        ias_mps = self.speed_mps * math.sqrt(sigma)
        v_lo_mps = (takeoff_rotate_speed_kts(self.weight_lb) - 5.0) / MPS_TO_KNOTS
        if not self.airborne:
            if ias_mps > 50.0:
                self.pitch_rad = clamp(
                    self.pitch_rad + command.pitch * 0.35 * dt, 0.0, math.radians(15.0)
                )
            steer_auth = 0.22 if self.nws_engaged else 0.08
            yaw_rate = command.rudder * steer_auth * min(1.0, self.speed_mps / 35.0)
            self.heading_rad = (self.heading_rad + yaw_rate * dt) % (2.0 * math.pi)
            if ias_mps >= v_lo_mps and math.degrees(self.pitch_rad) >= 6.0:
                self.airborne = True
        else:
            self.pitch_rad = clamp(
                self.pitch_rad + command.pitch * 0.45 * dt, math.radians(-10.0), math.radians(22.0)
            )
            self.bank_rad = clamp(
                self.bank_rad + command.roll * 0.8 * dt, math.radians(-30.0), math.radians(30.0)
            )
            turn_rate = 9.80665 * math.tan(self.bank_rad) / max(self.speed_mps, 60.0)
            self.heading_rad = (self.heading_rad + turn_rate * dt) % (2.0 * math.pi)

        if command.gear_down is False:
            self.gear_val = max(0.0, self.gear_val - 0.35 * dt)
        elif command.gear_down is True:
            self.gear_val = min(1.0, self.gear_val + 0.35 * dt)

        self.vertical_speed_mps = (
            self.speed_mps * math.sin(self.pitch_rad) if self.airborne else 0.0
        )
        horiz = self.speed_mps * math.cos(self.pitch_rad)
        # Crosswind pushes laterally when airborne (or slightly during ground roll).
        hdg_rwy = self.runway.heading_rad
        wx = -self.crosswind_mps * math.sin(hdg_rwy)
        wz = self.crosswind_mps * math.cos(hdg_rwy)
        wind_factor = 1.0 if self.airborne else 0.12
        self.north_m += (horiz * math.cos(self.heading_rad) + wx * wind_factor) * dt
        self.east_m += (horiz * math.sin(self.heading_rad) + wz * wind_factor) * dt
        self.altitude_m = max(
            self.runway.threshold_y_m + 2.0, self.altitude_m + self.vertical_speed_mps * dt
        )
        self.time_s += dt

    def telemetry(self, sequence: int) -> Telemetry:
        sigma = isa_density_ratio(max(0.0, self.altitude_m))
        ias_mps = self.speed_mps * math.sqrt(sigma)
        horiz = self.speed_mps * math.cos(self.pitch_rad)
        hdg_rwy = self.runway.heading_rad
        wx = -self.crosswind_mps * math.sin(hdg_rwy)
        wz = self.crosswind_mps * math.cos(hdg_rwy)
        fuel_kg = max(500.0, (self.weight_lb / 2.20462262) - 9_026.0)
        return Telemetry(
            sequence=sequence,
            model_time=self.time_s,
            aircraft="F-16C_50",
            position_m=Vec3(self.north_m, self.altitude_m, self.east_m),
            velocity_mps=Vec3(
                horiz * math.cos(self.heading_rad) + wx,
                self.vertical_speed_mps,
                horiz * math.sin(self.heading_rad) + wz,
            ),
            angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
            heading_rad=self.heading_rad,
            pitch_rad=self.pitch_rad,
            bank_rad=self.bank_rad,
            ias_mps=ias_mps,
            tas_mps=self.speed_mps,
            vertical_speed_mps=self.vertical_speed_mps,
            aoa_rad=max(0.0, self.pitch_rad * 0.5),
            mach=self.speed_mps / 340.0,
            agl_m=max(2.0, self.altitude_m - self.runway.threshold_y_m),
            gear_nose=self.gear_val,
            gear_right=self.gear_val,
            gear_left=self.gear_val,
            fuel_internal=fuel_kg / 3_249.0,
            fuel_external=0.0,
            wind_mps=Vec3(wx, 0.0, wz),
            engine=EngineState(rpm_pct=self.rpm_pct, ftit_c=720.0, oil_pct=85.0),
            cockpit=CockpitState(nws_engaged=1.0 if self.nws_engaged else 0.0),
        )


__all__ = [
    "TakeoffConfig",
    "TakeoffExecutor",
    "TakeoffGuidance",
    "TakeoffSimPlant",
    "takeoff_rotate_speed_kts",
]
