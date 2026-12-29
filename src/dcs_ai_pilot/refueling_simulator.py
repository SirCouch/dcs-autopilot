"""Independent kinematic receiver/tanker plant and reproducible AAR benchmark.

This validates sequencing, geometry and control signs, not DCS aerodynamics,
boom capture mechanics, wake turbulence, or an aircraft-pair calibration.
"""

from __future__ import annotations

import json
import math
import random
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

from .models import AxisCommand, StoreItem, Telemetry, Vec3, clamp
from .refueling import RefuelingObservation, TankerState, add, cross, norm, scale, sub
from .refueling_control import RefuelingConfig, RefuelingController


def frame(heading: float, bank: float) -> tuple[Vec3, Vec3, Vec3]:
    c, s, cb, sb = math.cos(heading), math.sin(heading), math.cos(bank), math.sin(bank)
    return Vec3(c, 0, s), Vec3(-s * sb, cb, c * sb), Vec3(-s * cb, -sb, c * cb)


@dataclass(slots=True)
class RefuelingPlant:
    heading: float = 0.0
    altitude: float = 4000.0
    north: float = 0.0
    east: float = 0.0
    wind: Vec3 = Vec3(0, 0, 0)
    turn_bank_deg: float = 0.0
    tanker_roll_rate_dps: float = 1.0
    initial_lateral_m: float = 0.0
    trim_bias: float = 0.0
    initial_forward_offset_m: float = 0.0
    initial_vertical_offset_m: float = 0.0
    pitch_effectiveness: float = 1.0
    thrust_effectiveness: float = 1.0
    roll_response_s: float = 0.20
    roll_effectiveness: float = 1.0
    pitch_response_s: float = 0.0
    thrust_response_s: float = 0.0
    initial_speed_error_mps: float = 0.0
    initial_vertical_speed_mps: float = 0.0
    initial_forward_acceleration_mps2: float = 0.0
    initial_vertical_acceleration_mps2: float = 0.0
    # Alternative control-law stress model. These are deliberately explicit
    # hypotheses, not an identified or aerodynamically qualified DCS F-16.
    pitch_model: str = "acceleration"
    pitch_rate_gain_dps: float = 10.0
    negative_pitch_effectiveness: float = 1.0
    pitch_deadband: float = 0.0
    trim_alpha_deg: float = 4.0
    flight_path_response_s: float = 1.5
    initial_pitch_deg: float | None = None
    tanker_speed_mps: float = 150.0
    ias_ratio: float = 1.0
    # Where the simulated boom actually connects (receiver unit origin in the
    # tanker frame). Independent of the controller's configured contact_m, so
    # miscalibration can be exercised.
    boom_contact_m: Vec3 = Vec3(-25, -8, 0)
    # Capture envelope of the simulated boom; widen to model an articulated
    # boom that reaches a stabilized receptacle. Contact breaks beyond limit.
    boom_capture_radius_m: float = 1.0
    boom_capture_speed_mps: float = 0.4
    boom_limit_m: float = 3.5
    # Optional crosswind, racetrack-orbit, and weight-and-balance stress options.
    orbit_profile: str = "single"
    mass_kg: float = 13_600.0
    fuel_mass_effect: bool = False
    cg_pitch_trim_bias: float = 0.0
    asymmetric_roll_trim_bias: float = 0.0
    emit_wind_sensor: bool = False
    dcs_inertial_tas: bool = False
    emit_load_sensor: bool = False

    def __post_init__(self) -> None:
        if self.pitch_model not in {"acceleration", "rate"}:
            raise ValueError("unknown pitch response model")
        if self.orbit_profile not in {"single", "racetrack"}:
            raise ValueError("unknown tanker orbit profile")
        bounds = (
            (self.pitch_rate_gain_dps, 2, 30),
            (self.negative_pitch_effectiveness, .2, 1.5),
            (self.pitch_deadband, 0, .06), (self.trim_alpha_deg, 1, 6),
            (self.flight_path_response_s, .25, 3),
            (self.tanker_speed_mps, 100, 250), (self.ias_ratio, .5, 1),
            (self.boom_capture_radius_m, .2, 4), (self.boom_capture_speed_mps, .1, 1.5),
            (self.boom_limit_m, 1, 6),
            (self.mass_kg, 9_500.0, 19_500.0),
            (self.cg_pitch_trim_bias, -0.08, 0.08),
            (self.asymmetric_roll_trim_bias, -0.08, 0.08),
        )
        if any(isinstance(value, bool) or not math.isfinite(value) or not low <= value <= high
               for value, low, high in bounds):
            raise ValueError("invalid independent response-model parameters")
        if self.initial_pitch_deg is not None and (
            isinstance(self.initial_pitch_deg, bool) or not math.isfinite(self.initial_pitch_deg)
            or not -15 <= self.initial_pitch_deg <= 15
        ):
            raise ValueError("invalid initial pitch")
        self.time = 0.0
        self.tanker_heading = self.heading
        self.tanker_bank = 0.0
        self.tanker_position = Vec3(self.north, self.altitude, self.east)
        self.tanker_omega = Vec3(0, 0, 0)
        self.bank = self.roll_rate = 0.0
        self.vertical_speed = self.initial_vertical_speed_mps
        self.speed = self.tanker_speed_mps + self.initial_speed_error_mps
        self.pitch_angle = (math.atan2(self.vertical_speed, self.speed)
                            + math.radians(self.trim_alpha_deg)
                            if self.initial_pitch_deg is None
                            else math.radians(self.initial_pitch_deg))
        self.pitch_rate = 0.0
        self.forward_acceleration = self.initial_forward_acceleration_mps2
        self.vertical_acceleration = self.initial_vertical_acceleration_mps2
        tanker = self.tanker()
        self.position = add(
            tanker.position_m,
            tanker.to_world(Vec3(-65 + self.initial_forward_offset_m,
                                -12 + self.initial_vertical_offset_m, self.initial_lateral_m)),
        )
        self.fuel = 0.60
        self.contact = False
        self.capture_dwell = 0.0
        self.contact_time = None
        self.disconnected = False
        self.min_distance = float("inf")
        self.max_contact_error = 0.0
        self.max_bank = 0.0

    # These fields are declared for slots; initialized above from scenario inputs.
    time: float = 0.0
    tanker_heading: float = 0.0
    tanker_bank: float = 0.0
    tanker_position: Vec3 = Vec3(0, 0, 0)
    tanker_omega: Vec3 = Vec3(0, 0, 0)
    bank: float = 0.0
    roll_rate: float = 0.0
    vertical_speed: float = 0.0
    speed: float = 150.0
    position: Vec3 = Vec3(0, 0, 0)
    fuel: float = 0.6
    contact: bool = False
    capture_dwell: float = 0.0
    contact_time: float | None = None
    disconnected: bool = False
    min_distance: float = float("inf")
    max_contact_error: float = 0.0
    max_bank: float = 0.0
    forward_acceleration: float = 0.0
    vertical_acceleration: float = 0.0
    pitch_angle: float = 0.0
    pitch_rate: float = 0.0

    def tanker(self) -> TankerState:
        f, u, r = frame(self.tanker_heading, self.tanker_bank)
        return TankerState(
            "Texaco-1",
            "KC-135",
            self.tanker_position,
            add(scale(f, self.tanker_speed_mps), self.wind),
            f,
            u,
            r,
            self.tanker_omega,
        )

    def current_mass_kg(self) -> float:
        if not self.fuel_mass_effect:
            return self.mass_kg
        return clamp(self.mass_kg + max(0.0, self.fuel - 0.60) * 3_249.0, 9_500.0, 19_500.0)

    def telemetry(self, sequence: int) -> Telemetry:
        velocity = add(
            Vec3(
                self.speed * math.cos(self.heading),
                self.vertical_speed,
                self.speed * math.sin(self.heading),
            ),
            self.wind,
        )
        # In DCS export v3, LoGetTrueAirSpeed reports inertial speed |velocity|
        # while LoGetVectorWindVelocity supplies wind_mps directly.
        tas_value = norm(velocity) if self.dcs_inertial_tas else self.speed
        wind_value = self.wind if (self.emit_wind_sensor or self.dcs_inertial_tas) else None
        fuel_internal = None
        stores = None
        if self.emit_load_sensor:
            fuel_internal = self.fuel
            extra_mass = max(0.0, self.mass_kg - (9_026.0 + 0.60 * 3_249.0))
            tank_count = int(round(extra_mass / 250.0))
            if tank_count > 0:
                stores = (StoreItem(station=4, name="UNKNOWN_LOAD", count=tank_count),)
            else:
                stores = ()
        return Telemetry(
            sequence,
            self.time,
            "F-16C_50",
            self.position,
            velocity,
            angular_velocity_rps=Vec3(self.roll_rate, 0, self.pitch_rate),
            heading_rad=self.heading,
            pitch_rad=(self.pitch_angle if self.pitch_model == "rate"
                       else math.atan2(self.vertical_speed, self.speed) + math.radians(2)),
            bank_rad=self.bank,
            ias_mps=self.speed * self.ias_ratio,
            tas_mps=tas_value,
            vertical_speed_mps=velocity.y,
            aoa_rad=(self.pitch_angle-math.atan2(self.vertical_speed, self.speed)
                     if self.pitch_model == "rate" else math.radians(2)),
            mach=self.speed / 340,
            agl_m=self.position.y + 100,
            gear_nose=0,
            gear_left=0,
            gear_right=0,
            fuel_internal=fuel_internal,
            wind_mps=wind_value,
            stores=stores,
        )

    def observation(self, sequence: int, *, clearance: str = "cleared") -> RefuelingObservation:
        return RefuelingObservation(
            sequence,
            self.time,
            "synthetic-aar",
            "Viper-1",
            "F-16C_50",
            self.tanker(),
            self.fuel,
            True,
            self.contact,
            True,
            clearance,
            min(8.0, self.time) if clearance != "unknown" else None,
            True,
            "synthetic",
        )

    def step(
        self,
        command: AxisCommand,
        dt: float,
        *,
        disconnect_requested: bool = False,
        fuel_flow: bool = True,
    ) -> None:
        # Receiver actuator and inertial dynamics are independent of the controller.
        mass_ratio = self.current_mass_kg() / 13_600.0 if self.fuel_mass_effect else 1.0
        inertia_scale = 1.0 / mass_ratio
        weight_trim_drag = 0.04 * (mass_ratio - 1.0) if self.fuel_mass_effect else 0.0
        effective_roll_cmd = command.roll + self.asymmetric_roll_trim_bias
        effective_pitch_cmd = command.pitch + self.cg_pitch_trim_bias
        self.roll_rate += (
            (effective_roll_cmd * math.radians(70) * self.roll_effectiveness * inertia_scale
             - self.roll_rate)
            * dt / self.roll_response_s
        )
        self.bank += self.roll_rate * dt
        self.max_bank = max(self.max_bank, abs(math.degrees(self.bank)))
        self.heading += 9.80665 * math.tan(self.bank) / self.speed * dt
        requested_vertical_acceleration = (
            effective_pitch_cmd * 18 * self.pitch_effectiveness * inertia_scale
            - 0.04 * self.vertical_speed
        )
        requested_forward_acceleration = (
            18 * self.thrust_effectiveness * inertia_scale
            * (command.throttle - 0.60 - self.trim_bias - weight_trim_drag)
            - 0.01 * (self.speed - self.tanker_speed_mps)
            - 0.2 * abs(self.bank)
        )
        # Optional inertial lag and untrimmed startup states expose a limitation
        # of the original instantaneous-acceleration fixture. These are stress
        # models, not fitted DCS dynamics or a substitute for live calibration.
        if self.pitch_model == "rate":
            # A fixed stick deflection changes attitude; releasing the stick
            # stops rotation, not climb. The flight path follows with inertia.
            # Deadband and unequal push/pull authority expose assumptions the
            # acceleration plant cannot. No controller target enters this law.
            stick = math.copysign(
                max(0, abs(effective_pitch_cmd) - self.pitch_deadband),
                effective_pitch_cmd,
            )
            effectiveness = self.negative_pitch_effectiveness if stick < 0 else 1.0
            requested_rate = math.radians(self.pitch_rate_gain_dps) * stick \
                * effectiveness * self.pitch_effectiveness * inertia_scale
            self.pitch_rate += (requested_rate-self.pitch_rate) * (
                1 if self.pitch_response_s == 0 else 1-math.exp(-dt/self.pitch_response_s))
            self.pitch_angle += self.pitch_rate * dt
            equilibrium_alpha = (
                math.radians(self.trim_alpha_deg) * mass_ratio / max(.5, math.cos(self.bank))
            )
            equilibrium_vs = self.speed * math.tan(self.pitch_angle-equilibrium_alpha)
            self.vertical_acceleration = (equilibrium_vs-self.vertical_speed) \
                / self.flight_path_response_s
        else:
            self.vertical_acceleration += (
                requested_vertical_acceleration-self.vertical_acceleration
            ) * (1 if self.pitch_response_s == 0 else 1-math.exp(-dt/self.pitch_response_s))
        self.forward_acceleration += (requested_forward_acceleration-self.forward_acceleration) \
            * (1 if self.thrust_response_s == 0 else 1-math.exp(-dt/self.thrust_response_s))
        self.vertical_speed += self.vertical_acceleration * dt
        self.speed += self.forward_acceleration * dt
        self.position = add(self.position, scale(self.telemetry(0).velocity_mps, dt))
        # Orbit turn schedule: single sustained orbit or racetrack roll-in/hold/roll-out/reverse.
        if self.orbit_profile == "racetrack":
            if 55.0 < self.time <= 105.0:
                requested_bank = math.radians(self.turn_bank_deg)
            elif 130.0 < self.time <= 180.0:
                requested_bank = math.radians(-self.turn_bank_deg)
            else:
                requested_bank = 0.0
        else:
            requested_bank = math.radians(self.turn_bank_deg if self.time > 85 else 0)
        roll_delta = clamp(
            requested_bank - self.tanker_bank, -math.radians(self.tanker_roll_rate_dps) * dt,
            math.radians(self.tanker_roll_rate_dps) * dt,
        )
        self.tanker_bank += roll_delta
        yaw_rate = 9.80665 * math.tan(self.tanker_bank) / self.tanker_speed_mps
        self.tanker_heading += yaw_rate * dt
        f, _, _ = frame(self.tanker_heading, self.tanker_bank)
        self.tanker_omega = add(scale(f, roll_delta / dt), Vec3(0, -yaw_rate, 0))
        self.tanker_position = add(
            self.tanker_position, scale(add(scale(f, self.tanker_speed_mps), self.wind), dt))
        self.time += dt
        tanker = self.tanker()
        position = tanker.to_local(sub(self.position, tanker.position_m))
        velocity = tanker.to_local(
            sub(
                sub(self.telemetry(0).velocity_mps, tanker.velocity_mps),
                cross(tanker.angular_velocity_rps, sub(self.position, tanker.position_m)),
            )
        )
        error = norm(sub(position, self.boom_contact_m))
        self.min_distance = min(self.min_distance, norm(position))
        if disconnect_requested:
            self.contact, self.disconnected = False, True
        if self.contact:
            self.max_contact_error = max(self.max_contact_error, error)
            if error > self.boom_limit_m:
                self.contact, self.disconnected = False, True
            elif fuel_flow:
                self.fuel = min(1.0, self.fuel + 0.003 * dt)
        elif not self.disconnected:
            capture = (error < self.boom_capture_radius_m
                       and norm(velocity) < self.boom_capture_speed_mps)
            self.capture_dwell = self.capture_dwell + dt if capture else 0
            if self.capture_dwell >= 0.5:
                self.contact, self.contact_time = True, self.time


def run_scenario(
    *,
    heading_deg: float = 0,
    altitude_m: float = 4000,
    turn_bank_deg: float = 0,
    tanker_roll_rate_dps: float = 1.0,
    wind_mps: float = 0,
    initial_lateral_m: float = 0,
    trim_bias: float = 0,
    clearance: str = "cleared",
    fault: str | None = None,
    duration_s: float = 250,
    config: RefuelingConfig | None = None,
    initial_forward_offset_m: float = 0,
    initial_vertical_offset_m: float = 0,
    pitch_effectiveness: float = 1,
    thrust_effectiveness: float = 1,
    roll_response_s: float = .20,
    roll_effectiveness: float = 1.0,
    pitch_response_s: float = 0.0,
    thrust_response_s: float = 0.0,
    fuel_noise_fraction: float = 0,
    noise_seed: int = 0,
    pitch_model: str = "acceleration",
    pitch_rate_gain_dps: float = 10,
    negative_pitch_effectiveness: float = 1,
    pitch_deadband: float = 0,
    trim_alpha_deg: float = 4,
    flight_path_response_s: float = 1.5,
    tanker_speed_mps: float = 150,
    ias_ratio: float = 1,
    boom_contact_m: tuple[float, float, float] = (-25, -8, 0),
    clearance_delay_s: float = 4.0,
    boom_capture_radius_m: float = 1.0,
    boom_capture_speed_mps: float = 0.4,
    command_delay_s: float = 0.0,
    crosswind_mps: float = 0.0,
    orbit_profile: str = "single",
    mass_kg: float = 13_600.0,
    fuel_mass_effect: bool = False,
    cg_pitch_trim_bias: float = 0.0,
    asymmetric_roll_trim_bias: float = 0.0,
    emit_wind_sensor: bool = False,
    dcs_inertial_tas: bool = False,
    emit_load_sensor: bool = False,
) -> dict:
    for value in (duration_s, initial_forward_offset_m, initial_vertical_offset_m,
                  pitch_effectiveness, thrust_effectiveness, roll_response_s, fuel_noise_fraction,
                  tanker_roll_rate_dps, roll_effectiveness, pitch_response_s, thrust_response_s,
                  crosswind_mps, mass_kg, cg_pitch_trim_bias, asymmetric_roll_trim_bias):
        if not math.isfinite(value):
            raise ValueError("scenario parameters must be finite")
    if (not 0 < duration_s <= 600 or not .5 <= pitch_effectiveness <= 1.5
            or not .1 <= thrust_effectiveness <= 1.5 or not .1 <= roll_response_s <= .5
            or not .5 <= roll_effectiveness <= 1.5 or not 0 <= fuel_noise_fraction <= .001
            or not 0 <= pitch_response_s <= 3 or not 0 <= thrust_response_s <= 3
            or not 0 < tanker_roll_rate_dps <= 10
            or not math.isfinite(command_delay_s) or not 0 <= command_delay_s <= 1):
        raise ValueError("invalid scenario dynamics, noise or duration")
    if fault not in {None, "stale", "tanker_change", "breakaway", "contact_loss", "no_flow",
                     "disconnect_failure"}:
        raise ValueError("unknown fault injection")
    if (len(boom_contact_m) != 3 or not all(math.isfinite(v) for v in boom_contact_m)
            or not math.isfinite(clearance_delay_s) or not 0 <= clearance_delay_s <= 60):
        raise ValueError("invalid boom contact point or clearance delay")
    heading_rad = math.radians(heading_deg)
    wind_vec = Vec3(
        wind_mps + crosswind_mps * math.sin(heading_rad),
        0.0,
        -wind_mps * 0.7 - crosswind_mps * math.cos(heading_rad),
    )
    plant = RefuelingPlant(
        heading=heading_rad,
        altitude=altitude_m,
        north=-230_000,
        east=610_000,
        turn_bank_deg=turn_bank_deg,
        tanker_roll_rate_dps=tanker_roll_rate_dps,
        wind=wind_vec,
        initial_lateral_m=initial_lateral_m,
        trim_bias=trim_bias,
        initial_forward_offset_m=initial_forward_offset_m,
        initial_vertical_offset_m=initial_vertical_offset_m,
        pitch_effectiveness=pitch_effectiveness,
        thrust_effectiveness=thrust_effectiveness,
        roll_response_s=roll_response_s,
        roll_effectiveness=roll_effectiveness,
        pitch_response_s=pitch_response_s,
        thrust_response_s=thrust_response_s,
        pitch_model=pitch_model, pitch_rate_gain_dps=pitch_rate_gain_dps,
        negative_pitch_effectiveness=negative_pitch_effectiveness, pitch_deadband=pitch_deadband,
        trim_alpha_deg=trim_alpha_deg, flight_path_response_s=flight_path_response_s,
        tanker_speed_mps=tanker_speed_mps, ias_ratio=ias_ratio,
        boom_contact_m=Vec3(*boom_contact_m), boom_capture_radius_m=boom_capture_radius_m,
        boom_capture_speed_mps=boom_capture_speed_mps,
        orbit_profile=orbit_profile,
        mass_kg=mass_kg,
        fuel_mass_effect=fuel_mass_effect,
        cg_pitch_trim_bias=cg_pitch_trim_bias,
        asymmetric_roll_trim_bias=asymmetric_roll_trim_bias,
        emit_wind_sensor=emit_wind_sensor,
        dcs_inertial_tas=dcs_inertial_tas,
        emit_load_sensor=emit_load_sensor,
    )
    controller = RefuelingController(config)
    # Live control acts on paired data 50-150 ms old and DCS applies it on the
    # next frame. With the heavier three-tank jet, ~0.2 s of this transport
    # delay reproduced the live station-keeping oscillation the instant plant
    # did not. Commands (and disconnect requests) take effect this much later.
    pending: deque[tuple[AxisCommand, bool]] = deque(
        [(AxisCommand(throttle=controller.config.throttle_trim), False)]
        * round(command_delay_s / 0.05))
    # The tanker clears contact only after the receiver holds precontact and
    # the radio exchange completes; a fixed early timestamp would make the
    # 120 s clearance validity an artificial deadline on slow acquisitions.
    cleared_at: float | None = None
    rng = random.Random(noise_seed)
    stages: list[dict] = []
    fault_message = None
    control_effort, contact_duration = 0.0, 0.0
    # Continuous tracking quality for ranking candidates that all pass.
    tracking_sq, tracking_n = 0.0, 0
    dt = 0.05
    sequence = 0
    while plant.time < duration_s:
        own, obs = plant.telemetry(sequence), plant.observation(sequence, clearance=clearance)
        if clearance == "cleared":
            obs = (replace(obs, clearance="unknown", clearance_time=None)
                   if cleared_at is None or plant.time < cleared_at
                   else replace(obs, clearance_time=cleared_at))
        if fuel_noise_fraction:
            obs = replace(obs, fuel_fraction=obs.fuel_fraction + rng.uniform(
                -fuel_noise_fraction, fuel_noise_fraction))
        if fault == "stale" and plant.time > 20:
            obs = replace(obs, model_time=obs.model_time - 0.3)
        if fault == "tanker_change" and plant.time > 20:
            obs = replace(obs, tanker=replace(obs.tanker, unit_id="Other-tanker"))
        if fault == "breakaway" and plant.time > 95:
            obs = replace(obs, clearance="breakaway", clearance_time=plant.time)
        if fault == "contact_loss" and plant.time > 95:
            plant.contact, plant.disconnected = False, True
            obs = replace(obs, contact=False)
        try:
            guidance = controller.update(own, obs, dt=dt)
        except ValueError as exc:
            fault_message = str(exc)
            stages.append({"time_s": round(plant.time, 2), "stage": "FAULT"})
            break
        if cleared_at is None and guidance.stage == "WAIT_CLEARANCE":
            cleared_at = plant.time + clearance_delay_s
        if not stages or stages[-1]["stage"] != guidance.stage:
            stages.append({"time_s": round(plant.time, 2), "stage": guidance.stage,
                           "reason": guidance.reason})
        if guidance.stage == "COMPLETE":
            break
        # Station-keeping quality where the target is stationary. Tracking the
        # moving CLOSURE target would reward slower approaches, which cost time
        # a bounded live trial does not have.
        if guidance.stage in {"WAIT_CLEARANCE", "CONTACT", "TRANSFER"}:
            tracking_sq += norm(sub(guidance.relative.position_m, guidance.target_m))**2
            tracking_n += 1
        control_effort += (guidance.command.pitch**2 + guidance.command.roll**2
                           + (guidance.command.throttle-.6)**2) * dt
        contact_duration += dt if plant.contact else 0
        pending.append((guidance.command,
                        guidance.disconnect_requested and fault != "disconnect_failure"))
        applied, disconnect = pending.popleft()
        plant.step(
            applied,
            dt,
            disconnect_requested=disconnect,
            fuel_flow=fault != "no_flow",
        )
        sequence += 1
    return {
        "heading_deg": heading_deg,
        "altitude_m": altitude_m,
        "turn_bank_deg": turn_bank_deg,
        "tanker_roll_rate_dps": tanker_roll_rate_dps,
        "roll_effectiveness": roll_effectiveness,
        "pitch_response_s": pitch_response_s,
        "thrust_response_s": thrust_response_s,
        "pitch_model": pitch_model, "pitch_rate_gain_dps": pitch_rate_gain_dps,
        "negative_pitch_effectiveness": negative_pitch_effectiveness,
        "pitch_deadband": pitch_deadband, "trim_alpha_deg": trim_alpha_deg,
        "flight_path_response_s": flight_path_response_s,
        "tanker_speed_mps": tanker_speed_mps, "ias_ratio": ias_ratio,
        "boom_contact_m": list(boom_contact_m), "clearance_time_s": cleared_at,
        "command_delay_s": command_delay_s,
        "wind_mps": wind_mps,
        "trim_bias": trim_bias,
        "fault_injection": fault,
        "final_stage": controller.stage,
        "fault": fault_message,
        "reason": controller.reason,
        "fuel_transfer_observed": controller.fuel_transfer_observed,
        "target_fuel_fraction": controller.config.target_fuel_fraction,
        "contact_duration_s": round(contact_duration, 2),
        "control_effort": round(control_effort, 6),
        "station_rms_m": round(math.sqrt(tracking_sq/tracking_n), 4) if tracking_n else None,
        "stages": stages,
        "time_s": round(plant.time, 2),
        "contact_time_s": plant.contact_time,
        "fuel_fraction": round(plant.fuel, 5),
        "max_contact_error_m": round(plant.max_contact_error, 4),
        "min_origin_distance_m": round(plant.min_distance, 4),
        "max_receiver_bank_deg": round(plant.max_bank, 3),
    }


def benchmark_refueling(output: Path) -> dict:
    cases = [
        run_scenario(
            heading_deg=heading,
            altitude_m=altitude,
            turn_bank_deg=bank,
            wind_mps=wind,
            trim_bias=0.015,
            initial_lateral_m=2,
        )
        for heading in (0, 90, 179, 270)
        for altitude in (3000, 6000)
        for bank in (-20, 0, 20)
        for wind in (0, 8)
    ]
    failures = [
        case
        for case in cases
        if case["final_stage"] != "COMPLETE"
        or case["fuel_fraction"] < 0.85
        or case["max_contact_error_m"] > 3.5
    ]
    faults = [
        run_scenario(fault=fault)
        for fault in ("stale", "tanker_change", "breakaway", "contact_loss", "no_flow",
                      "disconnect_failure")
    ]
    report = {
        "kind": "synthetic_refueling_benchmark",
        "live_dcs_qualified": False,
        "limitations": [
            "Synthetic geometry and kinematic plant; no DCS aerodynamic qualification",
            "Boom capture and disconnect are simulated",
            "Wake turbulence, live radio clearance and cockpit actions unverified",
        ],
        "case_count": len(cases),
        "passed": len(cases) - len(failures),
        "failed": len(failures),
        "cases": cases,
        "fault_cases": faults,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report
