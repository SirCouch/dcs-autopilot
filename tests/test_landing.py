from __future__ import annotations

import math
import statistics
import unittest
from dataclasses import replace
from unittest.mock import patch

import dcs_ai_pilot.landing as landing_module
from dcs_ai_pilot.f16lt import (
    F16LTPhaseTracker,
    angle_diff,
    final_entry_gate_met,
    on_speed_cas_kts,
)
from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.mission import NM_M, MissionState, Runway, runway_geometry
from dcs_ai_pilot.models import MPS_TO_KNOTS, AxisCommand, Telemetry, Vec3, clamp, wrap_radians
from dcs_ai_pilot.simulator import SimState

RUNWAY = Runway(
    airbase="Test",
    designator="01",
    heading_deg=0.0,
    width_m=45.0,
    length_m=3200.0,
    threshold_x_m=0.0,
    threshold_y_m=10.0,
    threshold_z_m=0.0,
)


def mission(phase: str, **extra_fields: object) -> MissionState:
    fields = {"phase": phase, "version": "0.3.0"}
    fields.update({name: str(value) for name, value in extra_fields.items()})
    return MissionState(
        sequence=1,
        received_at=1.0,
        active=True,
        fields=fields,
    )


def telemetry(
    *,
    along_m: float,
    lateral_m: float,
    heading_deg: float,
    ias_kts: float = 200.0,
    agl_ft: float = 1500.0,
    pitch_deg: float = 0.0,
    bank_deg: float = 0.0,
    aoa_deg: float | None = None,
    vertical_speed_fpm: float = 0.0,
    track_deg: float | None = None,
) -> Telemetry:
    course_rad = math.radians(heading_deg if track_deg is None else track_deg)
    return Telemetry(
        sequence=1,
        model_time=1.0,
        aircraft="F-16C_50",
        position_m=Vec3(along_m, RUNWAY.threshold_y_m + agl_ft * 0.3048, lateral_m),
        velocity_mps=Vec3(
            ias_kts / MPS_TO_KNOTS * math.cos(course_rad),
            vertical_speed_fpm * 0.3048 / 60.0,
            ias_kts / MPS_TO_KNOTS * math.sin(course_rad),
        ),
        angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
        heading_rad=math.radians(heading_deg),
        pitch_rad=math.radians(pitch_deg),
        bank_rad=math.radians(bank_deg),
        ias_mps=ias_kts / MPS_TO_KNOTS,
        tas_mps=ias_kts / MPS_TO_KNOTS,
        vertical_speed_mps=vertical_speed_fpm / (3.2808398950131 * 60.0),
        aoa_rad=None if aoa_deg is None else math.radians(aoa_deg),
        agl_m=agl_ft * 0.3048,
    )


class FinalTurnSimState:
    """Small DCS-calibrated bank/descent model for landing regressions.

    The generic smoke simulator maps pitch attitude directly to vertical
    velocity and omits lift loss in bank.  The live F-16 trace instead showed
    roughly 4 m/s² of worsening sink while forward stick and 45-degree bank
    combined.  This model reproduces that response and keeps AoA distinct from
    inertial flight path.
    """

    def __init__(
        self,
        *,
        heading_deg: float,
        bank_deg: float,
        agl_ft: float,
        speed_kts: float,
        along_m: float,
        lateral_m: float,
        vertical_speed_fpm: float = 0.0,
        aoa_deg: float = 7.5,
    ) -> None:
        self.time_s = 0.0
        self.heading_rad = math.radians(heading_deg)
        self.bank_rad = math.radians(bank_deg)
        self.altitude_m = agl_ft * 0.3048
        self.speed_mps = speed_kts / MPS_TO_KNOTS
        self.north_m = along_m
        self.east_m = lateral_m
        self.vertical_speed_mps = vertical_speed_fpm * 0.3048 / 60.0
        self.aoa_rad = math.radians(aoa_deg)
        self.pitch_rad = math.atan2(self.vertical_speed_mps, self.speed_mps) + self.aoa_rad
        self.roll_rate_rps = 0.0
        self.gear_down = False

    def telemetry(self, sequence: int) -> Telemetry:
        return Telemetry(
            sequence=sequence,
            model_time=self.time_s,
            aircraft="F-16C_50 (final-turn replay)",
            position_m=Vec3(self.north_m, self.altitude_m, self.east_m),
            velocity_mps=Vec3(
                self.speed_mps * math.cos(self.heading_rad),
                self.vertical_speed_mps,
                self.speed_mps * math.sin(self.heading_rad),
            ),
            angular_velocity_rps=Vec3(self.roll_rate_rps, 0.0, 0.0),
            heading_rad=self.heading_rad,
            pitch_rad=self.pitch_rad,
            bank_rad=self.bank_rad,
            ias_mps=self.speed_mps,
            tas_mps=self.speed_mps,
            vertical_speed_mps=self.vertical_speed_mps,
            aoa_rad=self.aoa_rad,
            mach=self.speed_mps / 340.0,
            agl_m=self.altitude_m,
            gear_nose=1.0 if self.gear_down else 0.0,
            gear_right=1.0 if self.gear_down else 0.0,
            gear_left=1.0 if self.gear_down else 0.0,
        )

    def step(self, command: AxisCommand, dt: float) -> None:
        if command.gear_down is not None:
            self.gear_down = command.gear_down
        self.roll_rate_rps = command.roll * math.radians(70.0)
        self.bank_rad = clamp(
            self.bank_rad + self.roll_rate_rps * dt,
            math.radians(-80.0),
            math.radians(80.0),
        )

        speed_acceleration = 8.0 * (command.throttle - 0.30) - 0.03 * (
            self.speed_mps - 105.0
        )
        if command.wheel_brake:
            speed_acceleration -= 8.0
        self.speed_mps = clamp(self.speed_mps + speed_acceleration * dt, 0.0, 130.0)
        # Stick-to-flight-path authority falls with dynamic pressure in the
        # flare; pitch input increasingly changes attitude/AoA instead of
        # producing the same acceleration seen at 200 KCAS in the turn.
        flare_authority = clamp(self.altitude_m / (50.0 * 0.3048), 0.60, 1.0)
        vertical_acceleration = (
            10.0 * flare_authority * command.pitch
            - 9.80665 * (1.0 - math.cos(self.bank_rad))
            - 0.20 * self.vertical_speed_mps
        )
        self.vertical_speed_mps += vertical_acceleration * dt
        self.altitude_m = max(0.0, self.altitude_m + self.vertical_speed_mps * dt)

        target_aoa_deg = clamp(7.5 + command.pitch * 30.0, 4.0, 14.0)
        # The live 23:33 trace changed AoA by roughly four degrees inside
        # 1.5 seconds, so a 0.32-second first-order response remains bounded.
        aoa_response = clamp(dt / 0.32, 0.0, 1.0)
        self.aoa_rad += (
            math.radians(target_aoa_deg) - self.aoa_rad
        ) * aoa_response
        flight_path_rad = math.atan2(self.vertical_speed_mps, self.speed_mps)
        self.pitch_rad = flight_path_rad + self.aoa_rad

        heading_rate = 9.80665 * math.tan(self.bank_rad) / max(self.speed_mps, 30.0)
        self.heading_rad = wrap_radians(self.heading_rad + heading_rate * dt)
        self.north_m += self.speed_mps * math.cos(self.heading_rad) * dt
        self.east_m += self.speed_mps * math.sin(self.heading_rad) * dt
        self.time_s += dt


class MeasuredTurnLiftSimState(FinalTurnSimState):
    """Local lift fit from the 2026-09-05 23:28 UTC 10-Hz DCS trace.

    The fit covers the gear-down turn near 201 KCAS: load factor is
    0.342 + 0.0796 * AoA, with 0.013-g residual. A 0.75-second AoA
    response has 0.60-degree residual. Speed is held at the observed
    plateau, so this regression does not model throttle or touchdown.
    """

    held_speed_kts = 201.0

    def step(self, command: AxisCommand, dt: float) -> None:
        old_aoa = self.aoa_rad
        old_vs = self.vertical_speed_mps
        old_altitude = self.altitude_m
        super().step(command, dt)
        self.speed_mps = self.held_speed_kts / MPS_TO_KNOTS
        # FLCS response is approximately a load demand: the second DCS trace
        # at 210 KCAS produced lower AoA at the same stick input.
        target_load = (0.342 + 0.0796 * (7.1865 + 13.1931 * command.pitch)) * (201.0 / 200.0)**2
        target_aoa = math.radians(
            (target_load / (self.held_speed_kts / 200.0)**2 - 0.342) / 0.0796
        )
        self.aoa_rad = old_aoa + dt / (0.75 + dt) * (target_aoa - old_aoa)
        load_factor = (
            (0.342 + 0.0796 * math.degrees(self.aoa_rad)) * (self.held_speed_kts / 200.0)**2
        )
        acceleration = 9.80665 * (load_factor * math.cos(self.bank_rad) - 1.0)
        self.vertical_speed_mps = old_vs + acceleration * dt
        self.altitude_m = old_altitude + self.vertical_speed_mps * dt
        self.pitch_rad = (
            math.atan2(self.vertical_speed_mps, self.speed_mps)
            + self.aoa_rad * math.cos(self.bank_rad)
        )


class TrackAwareTurnSimState(MeasuredTurnLiftSimState):
    """Short turn replay with distinct nose heading and inertial track.

    The 00:50 UTC pass showed an 8--11 degree track lag in a 46--52 degree
    bank. Resolve the fitted lift into vertical and lateral acceleration,
    and project the measured AoA/bank offset into heading. This remains a
    local turn regression, with held speed and no touchdown model.
    """

    def __init__(self, **kwargs: float) -> None:
        super().__init__(**kwargs)
        self.track_rad = self.heading_rad - math.atan(
            math.tan(self.aoa_rad) * math.sin(self.bank_rad),
        )

    def telemetry(self, sequence: int) -> Telemetry:
        return replace(super().telemetry(sequence), velocity_mps=Vec3(
            self.speed_mps * math.cos(self.track_rad),
            self.vertical_speed_mps,
            self.speed_mps * math.sin(self.track_rad),
        ))

    def step(self, command: AxisCommand, dt: float) -> None:
        old_north, old_east = self.north_m, self.east_m
        # The 01:14 UTC rollout fit measured 39 deg/s per unit roll command
        # with a 1.4-second response, 1.57-degree bank RMS over 123 samples.
        # The old instantaneous 70-deg/s plant rolled out too optimistically.
        roll_rate = self.roll_rate_rps + dt / (1.4 + dt) * (
            command.roll * math.radians(39.0) - self.roll_rate_rps
        )
        self.bank_rad += roll_rate * dt
        super().step(replace(command, roll=0.0), dt)
        self.roll_rate_rps = roll_rate
        load_factor = (
            (0.342 + 0.0796 * math.degrees(self.aoa_rad))
            * (self.held_speed_kts / 200.0)**2
        )
        self.track_rad += (
            9.80665 * load_factor * math.sin(self.bank_rad) / self.speed_mps * dt
        )
        self.heading_rad = wrap_radians(self.track_rad + math.atan(
            math.tan(self.aoa_rad) * math.sin(self.bank_rad),
        ))
        self.north_m = old_north + self.speed_mps * math.cos(self.track_rad) * dt
        self.east_m = old_east + self.speed_mps * math.sin(self.track_rad) * dt


class FinalApproachEnergySimState(FinalTurnSimState):
    """Isolated throttle/AoA response on an established 2.5-degree path.

    Uses the measured lift slope and the existing throttle response, with
    speed-squared lift and three representative aircraft weights. The path
    is prescribed here: this assertion does not prove pitch or landing behavior.
    """

    def __init__(self, on_speed_kts: float) -> None:
        super().__init__(
            heading_deg=0.0, bank_deg=0.0, speed_kts=210.0,
            along_m=-10_000.0, lateral_m=0.0,
            agl_ft=10_000.0 * math.tan(math.radians(2.5)) / 0.3048,
        )
        self.on_speed_kts = on_speed_kts
        self.gear_down = True
        self.aoa_rad = math.radians(self.equilibrium_aoa_deg())

    def equilibrium_aoa_deg(self) -> float:
        lift_at_eleven_deg = 0.342 + 0.0796 * 11.0
        return (
            lift_at_eleven_deg * (self.on_speed_kts / (self.speed_mps * MPS_TO_KNOTS))**2
            - 0.342
        ) / 0.0796

    def step(self, command: AxisCommand, dt: float) -> None:
        path = math.radians(2.5)
        acceleration = (
            8.0 * (command.throttle - 0.30)
            - 0.03 * (self.speed_mps - 105.0)
            + 9.80665 * math.sin(path)
        )
        self.speed_mps += acceleration * dt
        self.vertical_speed_mps = -self.speed_mps * math.tan(path)
        self.altitude_m += self.vertical_speed_mps * dt
        self.north_m += self.speed_mps * dt
        self.aoa_rad += dt / (0.75 + dt) * (
            math.radians(self.equilibrium_aoa_deg()) - self.aoa_rad
        )
        self.pitch_rad = self.aoa_rad - path
        self.time_s += dt


class LandingProfileTests(unittest.TestCase):
    def test_local_weight_rejects_measured_pullup_then_accepts_settled_glide(self) -> None:
        runway = replace(RUNWAY, threshold_y_m=0.0)
        profile = LandingProfileExecutor(runway)
        pullup = MeasuredTurnLiftSimState(
            heading_deg=0.0, bank_deg=0.0, agl_ft=267.2,
            speed_kts=194.5, along_m=-NM_M, lateral_m=0.0,
            vertical_speed_fpm=-783.2, aoa_deg=11.2,
        )
        pullup.held_speed_kts = 194.5
        pullup.gear_down = True
        for sequence in range(40):
            command = profile.update(pullup.telemetry(sequence), mission("FINAL"), dt=0.05)
            self.assertEqual(profile.last_guidance.control_stage, "FINAL")
            self.assertIsNone(profile.last_guidance.landing_weight_lb)
            pullup.step(command, 0.05)

        profile.reset()
        self.assertIsNone(profile._last_weight_kinematics)
        self.assertIsNone(profile._weight_stable_since_s)
        glide = FinalApproachEnergySimState(180.0)
        glide.speed_mps = 180.0 / MPS_TO_KNOTS
        glide.aoa_rad = math.radians(11.0)
        glide.altitude_m = 450.0 * 0.3048
        glide.north_m = -glide.altitude_m / math.tan(math.radians(2.5))
        glide.vertical_speed_mps = -glide.speed_mps * math.tan(math.radians(2.5))
        # A trimmed, constant-speed aircraft provides a separate valid
        # observation after the measured pull-up has been rejected.
        trim = 0.30 + (
            0.03 * (glide.speed_mps - 105.0) - 9.80665 * math.sin(math.radians(2.5))
        ) / 8.0
        for sequence in range(60):
            sample = glide.telemetry(sequence)
            guidance = profile.guidance(sample, mission("FINAL"))
            for _ in range(3):
                profile.guidance(sample, mission("FINAL"))
            if glide.time_s < 2.0:
                self.assertIsNone(guidance.landing_weight_lb)
            glide.step(AxisCommand(pitch=0.0, roll=0.0, rudder=0.0, throttle=trim), 0.05)
        self.assertIsNotNone(guidance.landing_weight_lb)
        self.assertAlmostEqual(guidance.directive.airspeed_kts, 180.0, delta=0.1)

    def test_measured_touchdown_rebound_settles_below_airborne_guard(self) -> None:
        runway = replace(RUNWAY, threshold_y_m=0.0)
        for speed, agl, aoa, upward_rate in (
            (205.1, 6.9, 9.2, 133.7),
            (184.9, 9.3, 8.7, 181.2),
        ):
            with self.subTest(speed_kts=speed):
                profile = LandingProfileExecutor(runway)
                state = MeasuredTurnLiftSimState(
                    heading_deg=0.0, bank_deg=0.0, agl_ft=agl,
                    speed_kts=speed, along_m=800.0, lateral_m=0.0,
                    vertical_speed_fpm=upward_rate, aoa_deg=aoa,
                )
                state.held_speed_kts = speed
                state.gear_down = True
                peak_agl = agl
                settled = False
                for sequence in range(160):
                    sample = state.telemetry(sequence)
                    command = profile.update(sample, mission("ROLLOUT"), dt=0.05)
                    self.assertEqual(profile.last_guidance.control_stage, "ROLLOUT")
                    if state.vertical_speed_mps > 0.3 or state.altitude_m > 10.0 * 0.3048:
                        self.assertLessEqual(command.pitch, 0.0)
                    state.step(command, 0.05)
                    peak_agl = max(peak_agl, state.altitude_m / 0.3048)
                    if state.altitude_m <= 6.9 * 0.3048 and state.vertical_speed_mps < 0.0:
                        settled = True
                        break
                self.assertLess(peak_agl, 20.0)
                self.assertTrue(settled, f"rebound did not return to contact height: {peak_agl}")
                profile.reset()
                self.assertFalse(profile._rollout_rebound_unloading)

        ground = telemetry(
            along_m=800, lateral_m=0, heading_deg=0, ias_kts=150,
            agl_ft=7, pitch_deg=8, vertical_speed_fpm=0,
        )
        command = LandingProfileExecutor(RUNWAY).update(ground, mission("ROLLOUT"), dt=0.05)
        self.assertGreater(command.pitch, 0.0)

    def test_unknown_weight_final_decelerates_to_on_speed_in_energy_simulator(self) -> None:
        runway = replace(RUNWAY, threshold_y_m=0.0)
        for on_speed_kts in (165.0, 180.0, 200.0):
            with self.subTest(on_speed_kts=on_speed_kts):
                profile = LandingProfileExecutor(runway)
                state = FinalApproachEnergySimState(on_speed_kts)
                peak_aoa = 0.0
                previous_target = None
                for sequence in range(1_000):
                    command = profile.update(state.telemetry(sequence), mission("FINAL"), dt=0.05)
                    guidance = profile.last_guidance
                    self.assertEqual(guidance.control_stage, "FINAL")
                    self.assertIsNone(guidance.landing_weight_lb)
                    if previous_target is not None:
                        self.assertLessEqual(
                            abs(guidance.directive.airspeed_kts - previous_target), 0.100001,
                        )
                    previous_target = guidance.directive.airspeed_kts
                    state.step(command, 0.05)
                    peak_aoa = max(peak_aoa, math.degrees(state.aoa_rad))
                self.assertAlmostEqual(state.speed_mps * MPS_TO_KNOTS, on_speed_kts, delta=3.0)
                self.assertAlmostEqual(math.degrees(state.aoa_rad), 11.0, delta=0.6)
                self.assertLess(peak_aoa, 14.0)

    def test_measured_weight_final_holds_on_speed_with_learned_throttle_trim(self) -> None:
        """Fuel and stores give the weight; PI throttle removes the offset.

        A proportional-only throttle on a fixed target settles several knots
        fast in this plant; the integral learns the trim the weight needs.
        """

        runway = replace(RUNWAY, threshold_y_m=0.0)
        for on_speed_kts in (165.0, 185.0):
            with self.subTest(on_speed_kts=on_speed_kts):
                weight_lb = 20_000.0 * (on_speed_kts / 145.0) ** 2
                fuel_kg = weight_lb / 2.2046226218 - 9_026.0
                profile = LandingProfileExecutor(runway)
                state = FinalApproachEnergySimState(on_speed_kts)
                for sequence in range(1_200):
                    sample = replace(
                        state.telemetry(sequence), aircraft="F-16C_50",
                        fuel_internal=fuel_kg / 3_249.0, fuel_external=0.0, stores=(),
                    )
                    command = profile.update(sample, mission("FINAL"), dt=0.05)
                    state.step(command, 0.05)
                guidance = profile.last_guidance
                self.assertEqual(
                    guidance.landing_weight_source, "measured fuel and stores (export v3)",
                )
                self.assertAlmostEqual(guidance.landing_weight_lb, weight_lb, delta=1.0)
                self.assertAlmostEqual(state.speed_mps * MPS_TO_KNOTS, on_speed_kts, delta=1.5)
                self.assertAlmostEqual(math.degrees(state.aoa_rad), 11.0, delta=0.3)
                self.assertNotEqual(guidance.airframe["final_throttle_trim"], 0.35)

    def test_final_speed_adaptation_ignores_banked_flare_and_repeated_samples(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        sample = telemetry(
            along_m=-4_000, lateral_m=0, heading_deg=0, agl_ft=700,
            ias_kts=200, bank_deg=0, aoa_deg=8.0,
        )
        initial = profile.guidance(sample, mission("FINAL")).directive.airspeed_kts
        for _ in range(50):
            duplicate = profile.guidance(sample, mission("FINAL"))
            self.assertEqual(duplicate.directive.airspeed_kts, initial)
        banked = replace(sample, model_time=2.0, bank_rad=math.radians(20.0))
        self.assertEqual(profile.guidance(banked, mission("FINAL")).directive.airspeed_kts, initial)
        fresh = replace(sample, model_time=2.05)
        # Fresh data alone cannot move the target farther outside its allowed
        # tracking margin. Resume adaptation after airspeed has caught up.
        self.assertEqual(profile.guidance(fresh, mission("FINAL")).directive.airspeed_kts, initial)
        captured = replace(fresh, model_time=2.10, ias_mps=(initial + 5.0) / MPS_TO_KNOTS)
        adapted = profile.guidance(captured, mission("FINAL")).directive.airspeed_kts
        self.assertLess(adapted, initial)
        flare_sample = replace(telemetry(
            along_m=-100, lateral_m=0, heading_deg=0, ias_kts=180,
            agl_ft=35, bank_deg=0, aoa_deg=12.0,
        ), model_time=2.15)
        self.assertEqual(
            profile.guidance(flare_sample, mission("SHORT_FINAL")).directive.airspeed_kts,
            adapted,
        )
        profile.reset()
        self.assertIsNone(profile._last_final_speed_time_s)
        self.assertIsNone(profile._final_speed_aoa_deg)

    def test_final_speed_target_tracks_deceleration_through_150_ft_gate(self) -> None:
        """Exercise the recorded low-AoA entry in the command-driven energy plant."""
        profile = LandingProfileExecutor(replace(RUNWAY, threshold_y_m=0.0))
        profile._final_speed_kts = 190.0  # Target already established on this final.
        state = FinalApproachEnergySimState(175.0)
        state.speed_mps = 194.1 / MPS_TO_KNOTS
        state.aoa_rad = math.radians(7.7)
        state.altitude_m = 240.0 * 0.3048
        state.north_m = -0.944 * NM_M
        state.vertical_speed_mps = -519.5 * 0.3048 / 60.0
        crossed_gate = False
        for sequence in range(400):
            sample = state.telemetry(sequence)
            command = profile.update(sample, mission("FINAL"), dt=0.05)
            self.assertEqual(profile.last_guidance.control_stage, "FINAL")
            self.assertIsNone(profile.go_around_reason)
            target = profile.last_guidance.directive.airspeed_kts
            self.assertLessEqual(sample.ias_kts - target, 9.000001)
            crossed_gate |= sample.agl_m < 150.0 * 0.3048
            if sample.agl_m < 80.0 * 0.3048:
                break
            state.step(command, 0.05)
        self.assertTrue(crossed_gate)
        self.assertLess(sample.ias_kts, 189.0)
        # A new overspeed cannot raise the reference to hide itself.
        excessive = replace(
            sample, sequence=sequence + 1, model_time=sample.model_time + 0.05,
            ias_mps=(max(185.0, target + 10.0) + 1.0) / MPS_TO_KNOTS,
        )
        command = profile.update(excessive, mission("FINAL"), dt=0.05)
        self.assertEqual(profile.last_guidance.control_stage, "GO_AROUND")
        self.assertIn("IAS", profile.go_around_reason or "")
        self.assertEqual(command.throttle, 1.0)

    def test_runway_elevation_keeps_the_same_airborne_path_over_different_terrain(self) -> None:
        runway = replace(RUNWAY, width_m=60.0, threshold_y_m=100.0)
        for phase in ("DOWNWIND", "FINAL_TURN"):
            paths = []
            for terrain_elevation_m in (0.0, 100.0):
                profile = LandingProfileExecutor(runway)
                profile._downwind_established = True
                turning = phase == "FINAL_TURN"
                state = TrackAwareTurnSimState(
                    heading_deg=100.0 if turning else 180.0,
                    bank_deg=-45.0 if turning else 0.0,
                    agl_ft=900.0 if turning else 1387.4,
                    speed_kts=208.0,
                    along_m=(-1.8 if turning else 0.14) * NM_M,
                    lateral_m=(-0.75 if turning else -1.286) * NM_M,
                    aoa_deg=12.0 if turning else 6.5,
                    vertical_speed_fpm=-1800.0 if turning else -16.5,
                )
                state.held_speed_kts = 208.0
                for sequence in range(80):
                    sample = state.telemetry(sequence)
                    position = sample.position_m
                    world_altitude = runway.threshold_y_m + position.y
                    sample = replace(sample,
                        position_m=Vec3(position.x, world_altitude, position.z),
                        agl_m=world_altitude - terrain_elevation_m,
                    )
                    command = profile.update(sample, mission(phase), dt=0.05)
                    self.assertIsNone(profile.go_around_reason)
                    state.step(command, 0.05)
                paths.append((state.altitude_m, state.vertical_speed_mps, state.heading_rad))
            for above_low_terrain, above_high_terrain in zip(*paths, strict=True):
                self.assertAlmostEqual(above_low_terrain, above_high_terrain, places=6, msg=phase)

    def test_measured_preturn_lift_trim_preserves_entry_height(self) -> None:
        runway = replace(RUNWAY, width_m=60.0, threshold_y_m=0.0)
        profile = LandingProfileExecutor(runway)
        profile._downwind_established = True
        state = TrackAwareTurnSimState(
            heading_deg=179.86, bank_deg=-3.5, agl_ft=1387.4, speed_kts=208.0,
            along_m=0.14 * NM_M, lateral_m=-1.286 * NM_M,
            aoa_deg=6.5, vertical_speed_fpm=-16.5,
        )
        state.held_speed_kts = 208.0
        maximum_sink_fpm = 0.0
        for sequence in range(700):
            command = profile.update(state.telemetry(sequence), mission("DOWNWIND"), dt=0.05)
            state.step(command, 0.05)
            maximum_sink_fpm = max(
                maximum_sink_fpm, -state.vertical_speed_mps / 0.3048 * 60.0,
            )
            if -state.north_m >= abs(state.east_m):
                break
        self.assertGreaterEqual(-state.north_m, abs(state.east_m))
        self.assertGreater(state.altitude_m / 0.3048, 1230.0)
        self.assertLess(abs(state.vertical_speed_mps / 0.3048 * 60.0), 400.0)
        self.assertLess(maximum_sink_fpm, 900.0)
        profile.reset()
        self.assertEqual(profile._preturn_rate_integral, 0.0)

    def test_measured_rollout_levels_before_final_and_does_not_rebank_past_gate(self) -> None:
        runway = replace(RUNWAY, width_m=60.0, threshold_y_m=0.0)
        profile = LandingProfileExecutor(runway)
        profile._downwind_established = True
        state = TrackAwareTurnSimState(
            heading_deg=20.45, bank_deg=-44.6, agl_ft=467.5, speed_kts=211.9,
            along_m=-1.886 * NM_M, lateral_m=-0.080 * NM_M,
            aoa_deg=13.1, vertical_speed_fpm=-1998.1,
        )
        state.held_speed_kts = 211.9
        phase = "FINAL_TURN"
        entered_final = False
        for sequence in range(160):
            command = profile.update(state.telemetry(sequence), mission(phase), dt=0.05)
            self.assertIsNone(profile.go_around_reason)
            if phase == "FINAL":
                self.assertLessEqual(profile.last_guidance.max_bank_deg, 20.0)
                self.assertLess(abs(math.degrees(state.bank_rad)), 25.0)
            state.step(command, 0.05)
            geometry = runway_geometry(runway, state.telemetry(sequence))
            if phase == "FINAL_TURN" and final_entry_gate_met(
                geometry, math.degrees(state.bank_rad),
            ):
                self.assertLess(abs(math.degrees(state.bank_rad)), 25.0)
                self.assertGreater(state.altitude_m / 0.3048, 300.0)
                phase = "FINAL"
                entered_final = True
        self.assertTrue(entered_final)
        self.assertLess(abs(math.degrees(state.heading_rad)), 10.0)
        self.assertLess(abs(state.east_m), 2.0 * runway.width_m)
        self.assertGreater(state.altitude_m / 0.3048, 300.0)

    def test_measured_track_lag_does_not_prematurely_advance_the_turn(self) -> None:
        runway = replace(RUNWAY, width_m=60.0, threshold_y_m=0.0)
        results = []
        for use_nose_as_track in (True, False):
            profile = LandingProfileExecutor(runway)
            profile._downwind_established = True
            state = TrackAwareTurnSimState(
                heading_deg=84.35, bank_deg=-46.2, agl_ft=805.7, speed_kts=210.0,
                along_m=-2.1 * NM_M, lateral_m=-0.562 * NM_M,
                aoa_deg=11.1, vertical_speed_fpm=-2084.8,
            )
            state.held_speed_kts = 210.0
            maximum_sink_fpm = 0.0
            for sequence in range(80):
                sample = state.telemetry(sequence)
                if use_nose_as_track:
                    # Reproduce the old assumption while the plant continues
                    # moving along its independently integrated ground track.
                    sample = replace(sample, velocity_mps=Vec3(
                        state.speed_mps * math.cos(state.heading_rad),
                        state.vertical_speed_mps,
                        state.speed_mps * math.sin(state.heading_rad),
                    ))
                command = profile.update(sample, mission("FINAL_TURN"), dt=0.05)
                self.assertEqual(profile.last_guidance.control_stage, "FINAL_TURN")
                state.step(command, 0.05)
                maximum_sink_fpm = max(
                    maximum_sink_fpm, -state.vertical_speed_mps / 0.3048 * 60.0,
                )
            self.assertGreater(state.altitude_m / 0.3048, 600.0)
            self.assertLess(maximum_sink_fpm, 2600.0)
            results.append(math.degrees(state.track_rad))
        self.assertLess(results[1], results[0] - 0.5)

    def test_low_aoa_during_shallow_descent_keeps_turn_capture_authority(self) -> None:
        runway = replace(RUNWAY, width_m=60.0, threshold_y_m=0.0)
        profile = LandingProfileExecutor(runway)
        profile.guidance(telemetry(
            along_m=-0.5 * NM_M, lateral_m=-1.23 * NM_M,
            heading_deg=180.0, ias_kts=205.0,
        ), mission("DOWNWIND"))
        state = MeasuredTurnLiftSimState(
            heading_deg=159.86, bank_deg=-39.2, agl_ft=1248.3, speed_kts=204.9,
            along_m=-1.627 * NM_M, lateral_m=-1.215 * NM_M,
            aoa_deg=8.9, vertical_speed_fpm=358.1,
        )
        # The 23:54 UTC trace unloaded from 39 degrees bank here although
        # the jet was still climbing. It later crossed centerline 45 degrees
        # short of runway heading. Replay that measured state for four seconds.
        state.held_speed_kts = 204.9
        profile._final_turn_vertical_acceleration_mps2 = -1.0
        maximum_sink_fpm = 0.0
        for sequence in range(80):
            command = profile.update(state.telemetry(sequence), mission("FINAL_TURN"), dt=0.05)
            self.assertEqual(profile.last_guidance.control_stage, "FINAL_TURN")
            self.assertLessEqual(profile.last_guidance.directive.airspeed_kts, 205.0)
            if sequence == 0:
                self.assertGreater(profile.last_guidance.max_bank_deg, 40.0)
                self.assertLess(command.roll, 0.0)
            state.step(command, 0.05)
            maximum_sink_fpm = max(
                maximum_sink_fpm, -state.vertical_speed_mps / 0.3048 * 60.0,
            )
        self.assertLess(math.degrees(state.heading_rad), 145.0)
        self.assertGreater(state.altitude_m / 0.3048, 1100.0)
        self.assertLess(maximum_sink_fpm, 2100.0)

    def test_measured_turn_lift_trim_reduces_the_live_altitude_deficit(self) -> None:
        runway = replace(RUNWAY, width_m=60.0, threshold_y_m=0.0)
        profile = LandingProfileExecutor(runway)
        profile.guidance(telemetry(
            along_m=-0.5 * NM_M, lateral_m=-1.23 * NM_M,
            heading_deg=180.0, ias_kts=201.0,
        ), mission("DOWNWIND"))
        state = MeasuredTurnLiftSimState(
            heading_deg=178.4, bank_deg=0.0, agl_ft=1213.2, speed_kts=201.0,
            along_m=-1.23 * NM_M, lateral_m=-1.23 * NM_M,
            aoa_deg=7.9, vertical_speed_fpm=-116.0,
        )
        maximum_deficit_ft = 0.0
        maximum_sink_fpm = 0.0
        for sequence in range(1200):
            command = profile.update(state.telemetry(sequence), mission("FINAL_TURN"), dt=0.05)
            guidance = profile.last_guidance
            if guidance.control_stage == "GO_AROUND":
                break
            maximum_deficit_ft = max(
                maximum_deficit_ft, guidance.target_agl_ft - state.altitude_m / 0.3048,
            )
            maximum_sink_fpm = max(
                maximum_sink_fpm, -state.vertical_speed_mps / 0.3048 * 60.0,
            )
            state.step(command, 0.05)
        # Without rate trim the same measured plant loses 120 ft below its
        # schedule. Preserve the missed-approach gate while reducing that loss.
        self.assertLess(maximum_deficit_ft, 90.0)
        self.assertLess(maximum_sink_fpm, 2800.0)
        self.assertEqual(profile.last_guidance.control_stage, "GO_AROUND")
        # The in-turn lateral check judges the predicted roll-out, so this
        # plant's early 500-ft arrival is now caught by the heading criterion.
        self.assertIn("unstable final at", profile.go_around_reason)

    def test_in_turn_gate_judges_the_predicted_rollout_not_the_turn_itself(self) -> None:
        """Live 2026-10-04 Al Dhafra: 287 m mid-turn at 499 ft, yet rolling out near centerline."""

        runway = replace(RUNWAY, width_m=60.0, threshold_y_m=0.0)
        for spacing_nm in (1.20, 1.31, 1.40):
            with self.subTest(spacing_nm=spacing_nm):
                profile = LandingProfileExecutor(runway)
                profile._downwind_established = True
                state = TrackAwareTurnSimState(
                    heading_deg=180.0, bank_deg=0.0, agl_ft=1300.0, speed_kts=207.0,
                    along_m=-1500, lateral_m=-spacing_nm * NM_M, aoa_deg=7.4,
                    vertical_speed_fpm=0.0,
                )
                # Geometry only: hold the final-turn speed target (205 kt for an
                # unknown weight); final deceleration is not modelled here.
                state.held_speed_kts = 205.0
                tracker = F16LTPhaseTracker(runway)
                tracker.synchronize("DOWNWIND", 0.0)
                near_300 = None
                for sequence in range(2400):
                    sample = state.telemetry(sequence)
                    phase = tracker.update(sample, in_air=True)
                    command = profile.update(sample, mission(phase), dt=0.05)
                    self.assertIsNone(profile.go_around_reason)
                    state.step(command, 0.05)
                    if state.altitude_m / 0.3048 <= 320.0:
                        near_300 = runway_geometry(runway, state.telemetry(sequence))
                        break
                assert near_300 is not None
                # Through the 500-ft gate and lined up inside the 2-width limit
                # that applies from 300 ft.
                self.assertLess(abs(near_300.lateral_m), 2 * runway.width_m)

    def test_bounce_commands_go_around_in_offline_simulator(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        state = SimState(
            altitude_m=RUNWAY.threshold_y_m + 98.0 * 0.3048,
            speed_mps=145.0 / MPS_TO_KNOTS, pitch_rad=math.radians(5), north_m=400,
        )
        sample = replace(
            state.telemetry(1), agl_m=98.0 * 0.3048, vertical_speed_mps=3.0
        )
        command = profile.update(sample, mission("ROLLOUT"), dt=0.05)
        self.assertEqual(profile.last_guidance.control_stage, "GO_AROUND")
        self.assertEqual(command.throttle, 1.0)
        self.assertFalse(command.wheel_brake)
        initial_altitude = state.altitude_m
        for sequence in range(40):
            sample = replace(
                state.telemetry(sequence), agl_m=state.altitude_m - RUNWAY.threshold_y_m
            )
            state.step(profile.update(sample, mission("ROLLOUT"), dt=0.05), 0.05)
        self.assertGreater(state.altitude_m, initial_altitude)
        self.assertGreater(state.vertical_speed_mps, 0.0)

    def test_grader_debrief_keeps_braking_until_stopped(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        speed_mps = 80.0 / MPS_TO_KNOTS
        along_m = 1200.0
        for sequence in range(200):
            sample = replace(
                telemetry(along_m=along_m, lateral_m=0, heading_deg=0, agl_ft=7,
                          ias_kts=speed_mps * MPS_TO_KNOTS),
                model_time=sequence * 0.1,
                velocity_mps=Vec3(speed_mps, 0, 0),
            )
            command = profile.update(sample, mission("DEBRIEF"), dt=0.1)
            if profile.last_guidance.control_stage == "STOPPED":
                break
            self.assertEqual(command.throttle, 0.0)
            self.assertTrue(command.wheel_brake)
            # Ground normal force holds altitude; rolling friction and wheel
            # brakes dissipate speed independently of pitch/aerobrake attitude.
            speed_mps = max(0.0, speed_mps - (1.0 + 5.0 * command.wheel_brake) * 0.1)
            along_m += speed_mps * 0.1
        self.assertEqual(profile.last_guidance.control_stage, "STOPPED")
        self.assertLessEqual(speed_mps * MPS_TO_KNOTS, 1.0)
        self.assertLess(along_m, RUNWAY.length_m)

    def test_break_controller_is_bounded_in_offline_simulator(self) -> None:
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        state = SimState(altitude_m=10.0 + 1500.0 * 0.3048, speed_mps=330 / MPS_TO_KNOTS)
        maximum_bank = 0.0
        sequence = 0
        while state.time_s < 70.0:
            sample = state.telemetry(sequence)
            command = profile.update(sample, mission("BREAK"), dt=0.05)
            self.assertLessEqual(abs(command.roll), 0.45)
            self.assertLessEqual(abs(command.pitch), 1.0)
            state.step(command, 0.05)
            maximum_bank = max(maximum_bank, abs(math.degrees(state.bank_rad)))
            sequence += 1
        heading_error = abs((math.degrees(state.heading_rad) - 190.0 + 180.0) % 360.0 - 180.0)
        self.assertGreater(maximum_bank, 40.0)
        self.assertLessEqual(maximum_bank, 75.0)
        self.assertLess(heading_error, 12.0)
        self.assertGreater(state.altitude_m, 100.0)

    def test_live_upwind_flythrough_commands_closed_left_break_in_simulator(self) -> None:
        """The fifth live pass must not extend runway heading indefinitely."""

        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        recorded = telemetry(
            along_m=4.225 * NM_M,
            lateral_m=-0.125 * NM_M,
            heading_deg=0.0,
            ias_kts=344.2,
            agl_ft=1_363.0,
            bank_deg=1.3,
            vertical_speed_fpm=-62.0,
        )
        guidance = profile.guidance(recorded, mission("UPWIND"))
        command = profile.update(recorded, mission("UPWIND"), dt=0.05)

        self.assertEqual(guidance.control_stage, "CLOSED_BREAK_ENTRY")
        self.assertAlmostEqual(guidance.directive.heading_deg, 190.0)
        self.assertEqual(guidance.directive.airspeed_kts, 220.0)
        self.assertGreater(guidance.max_bank_deg, 70.0)
        self.assertLess(command.roll, 0.0)

        state = SimState(
            heading_rad=0.0,
            bank_rad=math.radians(1.3),
            altitude_m=RUNWAY.threshold_y_m + 1_363.0 * 0.3048,
            speed_mps=344.2 / MPS_TO_KNOTS,
            north_m=4.225 * NM_M,
            east_m=-0.125 * NM_M,
        )
        maximum_bank_deg = 0.0
        initial_speed = state.speed_mps
        for sequence in range(100):
            command = profile.update(state.telemetry(sequence), mission("UPWIND"), dt=0.05)
            state.step(command, 0.05)
            maximum_bank_deg = max(maximum_bank_deg, abs(math.degrees(state.bank_rad)))

        heading_change = abs(
            (math.degrees(state.heading_rad) + 180.0) % 360.0 - 180.0
        )
        self.assertGreater(maximum_bank_deg, 40.0)
        self.assertLessEqual(maximum_bank_deg, 75.0)
        self.assertGreater(heading_change, 5.0)
        self.assertLess(state.speed_mps, initial_speed)
        self.assertGreater(state.altitude_m, 250.0)

    def test_upwind_after_final_remains_latched_go_around(self) -> None:
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-2.0 * NM_M,
                lateral_m=0.0,
                heading_deg=0.0,
                ias_kts=180.0,
                agl_ft=600.0,
            ),
            mission("FINAL"),
        )
        climb_out = telemetry(
            along_m=0.5 * NM_M,
            lateral_m=0.0,
            heading_deg=0.0,
            ias_kts=190.0,
            agl_ft=900.0,
            vertical_speed_fpm=700.0,
        )
        guidance = profile.guidance(climb_out, mission("UPWIND"))
        command = profile.update(climb_out, mission("UPWIND"), dt=0.05)

        self.assertEqual(guidance.control_stage, "GO_AROUND")
        self.assertIn("UPWIND after the approach", guidance.go_around_reason or "")
        self.assertEqual(command.throttle, 1.0)
        self.assertGreater(command.pitch, 0.0)

    def test_copies_overhead_pattern_gates(self) -> None:
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")

        initial = profile.guidance(
            telemetry(along_m=-1000, lateral_m=0, heading_deg=0, ias_kts=330),
            mission("ARMING"),
        )
        self.assertEqual(initial.control_stage, "INITIAL_CAPTURE")
        self.assertEqual(initial.target_agl_ft, 1500)
        self.assertEqual(initial.directive.airspeed_kts, 320)

        break_entry = profile.guidance(
            telemetry(along_m=1300, lateral_m=0, heading_deg=0, ias_kts=330),
            mission("INITIAL"),
        )
        self.assertEqual(break_entry.control_stage, "BREAK_ENTRY")
        self.assertAlmostEqual(break_entry.max_bank_deg, 72.36, delta=0.1)
        self.assertAlmostEqual(break_entry.directive.heading_deg, 190.0)

        break_turn = profile.guidance(
            telemetry(along_m=1_500, lateral_m=-300, heading_deg=45, ias_kts=300),
            mission("BREAK"),
        )
        # 45 degrees the wrong way: the shorter way to 190 is right, onto the
        # wrong side of the runway; the break keeps turning left.
        self.assertAlmostEqual(break_turn.directive.heading_deg, 285.0)
        on_way = profile.guidance(
            telemetry(along_m=1_500, lateral_m=-300, heading_deg=315, ias_kts=300),
            mission("BREAK"),
        )
        self.assertAlmostEqual(on_way.directive.heading_deg, 190.0)
        self.assertAlmostEqual(break_turn.max_bank_deg, 70.53, delta=0.1)

        downwind = profile.guidance(
            telemetry(
                along_m=500,
                lateral_m=-1.2 * NM_M,
                heading_deg=180,
                ias_kts=200,
            ),
            mission("DOWNWIND"),
        )
        self.assertAlmostEqual(downwind.directive.heading_deg, 180)
        self.assertEqual(downwind.directive.airspeed_kts, 200)
        self.assertTrue(downwind.gear_down)

        final_turn = profile.guidance(
            telemetry(
                along_m=-1.2 * NM_M,
                lateral_m=-1.2 * NM_M,
                heading_deg=90,
                ias_kts=165,
                agl_ft=800,
            ),
            mission("FINAL_TURN"),
        )
        self.assertGreaterEqual(final_turn.max_bank_deg, 15)
        self.assertLessEqual(final_turn.max_bank_deg, 52)
        # The non-WAZE qualified median (860 ft) lies inside the overlay's
        # authoritative 700-900 ft ideal band and is used as a bounded target.
        self.assertAlmostEqual(final_turn.target_agl_ft, 860, delta=1)
        self.assertEqual(final_turn.target_aoa_deg, 11.0)
        self.assertGreater(final_turn.directive.heading_deg, RUNWAY.heading_deg)

        final = profile.guidance(
            telemetry(
                along_m=-NM_M,
                lateral_m=0,
                heading_deg=0,
                ias_kts=160,
                agl_ft=230,
            ),
            mission("FINAL"),
        )
        self.assertEqual(final.control_stage, "FINAL")
        self.assertAlmostEqual(final.geometry.glidepath_deg, 2.17, delta=0.1)
        self.assertAlmostEqual(final.target_agl_ft, 265, delta=2)

        # Past the aim point but with room to stop, the target clamps to 35 ft.
        past_threshold = profile.guidance(
            telemetry(
                along_m=1_000,
                lateral_m=0,
                heading_deg=0,
                ias_kts=160,
                agl_ft=500,
            ),
            mission("FINAL"),
        )
        self.assertEqual(past_threshold.target_agl_ft, 35)
        self.assertIsNone(past_threshold.go_around_reason)

        # Still airborne beyond the runway end is a long landing: go around.
        overflown = LandingProfileExecutor(RUNWAY).guidance(
            telemetry(
                along_m=10 * NM_M,
                lateral_m=0,
                heading_deg=0,
                ias_kts=160,
                agl_ft=500,
            ),
            mission("FINAL"),
        )
        self.assertEqual(overflown.control_stage, "GO_AROUND")
        self.assertIn("long landing", overflown.go_around_reason or "")

    def test_break_direction_survives_small_initial_heading_error(self) -> None:
        """A requested left break must not reverse near the 180-degree wrap."""

        sample = telemetry(
            along_m=1_500,
            lateral_m=0,
            heading_deg=0.4,
            ias_kts=330,
        )
        left = LandingProfileExecutor(RUNWAY, traffic_side="left")
        left_guidance = left.guidance(sample, mission("BREAK"))
        left_command = left.update(sample, mission("BREAK"), dt=0.05)
        self.assertAlmostEqual(left_guidance.directive.heading_deg, 190.0)
        self.assertLess(left_command.roll, 0.0)

        right = LandingProfileExecutor(RUNWAY, traffic_side="right")
        right_guidance = right.guidance(sample, mission("BREAK"))
        right_command = right.update(sample, mission("BREAK"), dt=0.05)
        self.assertAlmostEqual(right_guidance.directive.heading_deg, 170.0)
        self.assertGreater(right_command.roll, 0.0)

    def test_weight_schedule_and_dimension_context_are_exposed(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        guidance = profile.guidance(
            telemetry(
                along_m=-NM_M,
                lateral_m=22.5,
                heading_deg=0,
                ias_kts=190,
                agl_ft=265,
                aoa_deg=11.0,
            ),
            mission(
                "FINAL",
                landing_weight=32_000,
                landing_weight_source_phase="Downwind",
            ),
        )
        self.assertAlmostEqual(
            guidance.directive.airspeed_kts,
            145.0 * math.sqrt(1.6),
            delta=0.1,
        )
        context = guidance.as_dict()
        self.assertEqual(context["runway_relative"]["runway"]["usable_length_m"], 3200.0)
        self.assertAlmostEqual(
            context["runway_relative"]["centerline"]["error_runway_widths"],
            0.5,
        )
        self.assertEqual(context["energy_reference"]["estimated_landing_weight_lb"], 32000)
        reference = profile.reference_context()
        self.assertEqual(reference["human_reference"]["excluded_identity_markers"], ["WAZE"])
        self.assertEqual(reference["human_reference"]["qualified_non_excluded_passes"], 13)
        self.assertIn(
            "qualified non-WAZE",
            reference["controller_refinements"]["break_rollout_control"],
        )
        self.assertIn(
            "reverses correction",
            reference["controller_refinements"]["final_turn_lineup_control"],
        )

    def test_stability_gate_respects_heavy_weight_on_speed_schedule(self) -> None:
        heavy = mission("FINAL", landing_weight=40_000)
        profile = LandingProfileExecutor(RUNWAY)
        stable = profile.guidance(
            telemetry(
                along_m=-500,
                lateral_m=0,
                heading_deg=0,
                ias_kts=204,
                agl_ft=100,
                aoa_deg=11.0,
            ),
            heavy,
        )
        self.assertEqual(stable.control_stage, "FINAL")
        self.assertIsNone(stable.go_around_reason)

        too_fast = LandingProfileExecutor(RUNWAY).guidance(
            telemetry(
                along_m=-500,
                lateral_m=0,
                heading_deg=0,
                ias_kts=218,
                agl_ft=100,
                aoa_deg=11.0,
            ),
            heavy,
        )
        self.assertEqual(too_fast.control_stage, "GO_AROUND")
        self.assertIn("IAS", too_fast.go_around_reason or "")

    def test_known_heavy_weight_raises_the_human_final_speed_ceiling(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        human_maximum = profile._human_final_speed.maximum
        self.assertEqual(profile._final_speed_ceiling_kts(11.0), human_maximum)
        profile._landing_weight_lb = 20_000.0
        self.assertEqual(profile._final_speed_ceiling_kts(11.0), human_maximum)
        profile._landing_weight_lb = 44_000.0
        heavy_on_speed = on_speed_cas_kts(44_000.0, 11.0)
        assert heavy_on_speed is not None
        self.assertGreater(heavy_on_speed, human_maximum)
        self.assertAlmostEqual(profile._final_speed_ceiling_kts(11.0), heavy_on_speed)

    def test_approach_gates_use_height_above_the_runway_not_terrain(self) -> None:
        """A ridge under final must not flare the jet; a valley must not hide short final."""

        # 350 ft above the runway, 2 km out, over a ridge that leaves 40 ft of radar AGL.
        over_ridge = replace(
            telemetry(along_m=-2_000, lateral_m=0, heading_deg=0, ias_kts=160,
                      agl_ft=350, aoa_deg=13.0),
            agl_m=40.0 * 0.3048,
        )
        guidance = LandingProfileExecutor(RUNWAY).guidance(over_ridge, mission("FINAL"))
        self.assertEqual(guidance.control_stage, "FINAL")
        self.assertIsNone(guidance.go_around_reason)

        tracker = F16LTPhaseTracker(RUNWAY)
        tracker.phase = "FINAL"
        self.assertEqual(tracker.update(over_ridge, in_air=True), "FINAL")

        # 100 ft above the runway over a valley that shows 600 ft of radar AGL.
        over_valley = replace(
            telemetry(along_m=-300, lateral_m=0, heading_deg=0, ias_kts=150,
                      agl_ft=100, aoa_deg=13.0),
            agl_m=600.0 * 0.3048,
        )
        self.assertEqual(tracker.update(over_valley, in_air=True), "SHORT_FINAL")

    def test_final_uses_glidepath_feedforward_and_stronger_lineup(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        high_and_fast = telemetry(
            along_m=-NM_M,
            lateral_m=0.2 * NM_M,
            heading_deg=0,
            ias_kts=220,
            agl_ft=600,
            vertical_speed_fpm=-300,
        )
        guidance = profile.guidance(high_and_fast, mission("FINAL"))
        self.assertAlmostEqual(guidance.directive.heading_deg, 348.0, delta=0.1)
        command = profile.update(high_and_fast, mission("FINAL"), dt=0.25)
        self.assertLess(command.pitch, 0.0)
        self.assertLess(command.throttle, 0.3)

        profile.reset()
        low = telemetry(
            along_m=-4 * NM_M,
            lateral_m=0,
            heading_deg=0,
            ias_kts=175,
            agl_ft=500,
            vertical_speed_fpm=-500,
        )
        command = profile.update(low, mission("FINAL"), dt=0.25)
        self.assertGreater(command.pitch, 0.0)

    def test_final_capture_cannot_step_to_an_envelope_busting_dive(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        capture = telemetry(
            along_m=-1.966 * NM_M,
            lateral_m=-0.014 * NM_M,
            heading_deg=31.7,
            ias_kts=224.0,
            agl_ft=653.0,
            pitch_deg=3.8,
            bank_deg=-26.8,
            aoa_deg=6.7,
            vertical_speed_fpm=-872.0,
        )
        commands = [profile.update(capture, mission("FINAL"), dt=0.05) for _ in range(20)]
        self.assertGreater(min(command.pitch for command in commands), -0.25)
        self.assertLessEqual(
            profile.last_guidance.max_bank_deg,
            45.0,
        )

    def test_logged_centerline_miss_commands_go_around_in_simulator(self) -> None:
        """The 2026-08-08 live miss must climb instead of landing off pavement."""

        diagonal_runway = Runway(
            airbase="Sim",
            designator="05",
            heading_deg=45.0,
            width_m=46.0,
            length_m=3_660.0,
            threshold_x_m=0.0,
            threshold_y_m=0.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(diagonal_runway)
        along_m = -1.548 * NM_M
        lateral_m = 0.214 * NM_M
        heading = math.radians(45.0)
        right = heading + math.pi / 2.0
        state = SimState(
            heading_rad=math.radians(45.0 + 19.8),
            pitch_rad=math.radians(5.9),
            bank_rad=math.radians(-15.7),
            altitude_m=475.4 * 0.3048,
            speed_mps=204.6 / MPS_TO_KNOTS,
            vertical_speed_mps=-1279.2 * 0.3048 / 60.0,
            north_m=along_m * math.cos(heading) + lateral_m * math.cos(right),
            east_m=along_m * math.sin(heading) + lateral_m * math.sin(right),
        )
        initial_altitude = state.altitude_m
        initial_vertical_speed = state.vertical_speed_mps
        for sequence in range(160):
            command = profile.update(state.telemetry(sequence), mission("FINAL"), dt=0.05)
            self.assertEqual(profile.last_guidance.control_stage, "GO_AROUND")
            self.assertGreaterEqual(command.throttle, 0.40)
            state.step(command, 0.05)

        self.assertIsNotNone(profile.go_around_reason)
        self.assertGreater(state.altitude_m, initial_altitude)
        self.assertGreater(state.vertical_speed_mps, initial_vertical_speed)

    def test_eleventh_go_around_arrests_zoom_before_handoff(self) -> None:
        """A 5,963-fpm climb at 707 ft must not retain full power and aft stick."""

        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        zoom = telemetry(
            along_m=-1.914 * NM_M,
            lateral_m=0.077 * NM_M,
            heading_deg=44.56,
            ias_kts=277.9,
            agl_ft=706.9,
            pitch_deg=16.9,
            bank_deg=-16.1,
            aoa_deg=4.9,
            vertical_speed_fpm=5_963.2,
        )
        command = profile._go_around_command(
            zoom,
            AxisCommand(
                pitch=0.05,
                roll=0.05,
                rudder=0.0,
                throttle=0.55,
                gear_down=True,
                wheel_brake=False,
            ),
        )

        self.assertLess(command.pitch, 0.0)
        self.assertLess(command.throttle, 0.50)
        self.assertFalse(command.gear_down)

    def test_go_around_levels_off_even_while_climb_rate_limiter_is_active(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        profile._go_around_reason = "offline regression of the 4,800-fpm circuit exit"
        state = SimState(
            altitude_m=1400 * 0.3048, pitch_rad=math.radians(11.3),
            speed_mps=300 / MPS_TO_KNOTS, vertical_speed_mps=4800 * 0.3048 / 60,
            north_m=-3000,
        )
        maximum_altitude_ft = 0.0
        for sequence in range(800):
            command = profile.update(state.telemetry(sequence), mission("UPWIND"), dt=0.05)
            self.assertEqual(profile.last_guidance.control_stage, "GO_AROUND")
            state.step(command, 0.05)
            maximum_altitude_ft = max(maximum_altitude_ft, state.altitude_m / 0.3048)
        self.assertLess(maximum_altitude_ft, 1800)
        self.assertLess(abs(state.altitude_m / 0.3048 - 1500), 100)
        self.assertLess(abs(state.vertical_speed_mps / 0.3048 * 60), 1200)

    def test_converging_final_turn_uses_transition_gate_above_300_ft(self) -> None:
        """Do not reject a valid F16LT rollout before its exact final gate."""

        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-NM_M,
                lateral_m=-1.2 * NM_M,
                heading_deg=180.0,
                ias_kts=204.0,
            ),
            mission("DOWNWIND", landing_weight=40_000),
        )
        transition = profile.guidance(
            telemetry(
                along_m=-0.25 * NM_M,
                lateral_m=-2.0 * RUNWAY.width_m,
                heading_deg=28.4,
                ias_kts=190.0,
                agl_ft=499.0,
                bank_deg=-44.0,
                aoa_deg=11.0,
            ),
            mission("FINAL_TURN", landing_weight=40_000),
        )

        self.assertEqual(transition.control_stage, "FINAL_TURN")
        self.assertIsNone(transition.go_around_reason)

        low_and_unstable = LandingProfileExecutor(RUNWAY, traffic_side="left").guidance(
            telemetry(
                along_m=-0.15 * NM_M,
                lateral_m=-RUNWAY.width_m,
                heading_deg=28.4,
                ias_kts=190.0,
                agl_ft=299.0,
                bank_deg=-44.0,
                aoa_deg=11.0,
            ),
            mission("FINAL_TURN", landing_weight=40_000),
        )
        self.assertEqual(low_and_unstable.control_stage, "GO_AROUND")
        self.assertIn("heading error", low_and_unstable.go_around_reason or "")

    def test_final_turn_uses_rollout_lead_not_crossing_intercept(self) -> None:
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-NM_M,
                lateral_m=-1.2 * NM_M,
                heading_deg=180.0,
                ias_kts=200.0,
                bank_deg=0.0,
            ),
            mission("DOWNWIND"),
        )
        sample = telemetry(
            along_m=-2.4 * NM_M,
            lateral_m=-0.9 * NM_M,
            heading_deg=92.5,
            ias_kts=220.0,
            agl_ft=900.0,
            bank_deg=-45.0,
            vertical_speed_fpm=-1_000.0,
        )
        guidance = profile.guidance(sample, mission("FINAL_TURN"))
        self.assertGreater(guidance.directive.heading_deg, 0.0)
        self.assertLess(guidance.directive.heading_deg, 8.0)
        self.assertGreater(guidance.max_bank_deg, 35.0)
        self.assertLessEqual(guidance.max_bank_deg, 52.0)

        crossed = telemetry(
            along_m=-1.75 * NM_M,
            lateral_m=0.01 * NM_M,
            heading_deg=28.0,
            ias_kts=220.0,
            agl_ft=640.0,
            bank_deg=-26.5,
            vertical_speed_fpm=-1_000.0,
        )
        correction = profile.guidance(crossed, mission("FINAL_TURN"))
        self.assertGreater(correction.directive.heading_deg, 350.0)

    def test_break_unloads_after_peak_when_altitude_and_aoa_deteriorate(self) -> None:
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        degraded = telemetry(
            along_m=1.18 * NM_M,
            lateral_m=-0.09 * NM_M,
            heading_deg=79.0,
            ias_kts=306.0,
            agl_ft=1_348.0,
            bank_deg=-70.0,
            aoa_deg=16.9,
            vertical_speed_fpm=-590.0,
        )

        guidance = profile.guidance(degraded, mission("BREAK"))

        self.assertEqual(guidance.max_bank_deg, 55.0)

    def test_live_break_rollout_stays_inside_qualified_human_spacing(self) -> None:
        """Keep turning after BREAK so the jet does not drift out to 1.53 NM."""

        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=4.60 * NM_M,
                lateral_m=-0.53 * NM_M,
                heading_deg=249.9,
                ias_kts=227.0,
                agl_ft=1_335.0,
                bank_deg=-58.3,
            ),
            mission("BREAK"),
        )
        state = SimState(
            heading_rad=math.radians(220.65),
            bank_rad=math.radians(-29.3),
            altitude_m=RUNWAY.threshold_y_m + 1_274.0 * 0.3048,
            speed_mps=228.0 / MPS_TO_KNOTS,
            north_m=4.33 * NM_M,
            east_m=-0.99 * NM_M,
        )

        first = profile.guidance(state.telemetry(0), mission("DOWNWIND"))
        self.assertEqual(first.control_stage, "BREAK_ROLLOUT")
        self.assertEqual(first.max_bank_deg, 45.0)

        maximum_spacing_nm = abs(state.east_m) / NM_M
        for sequence in range(round(20.0 / 0.05)):
            command = profile.update(
                state.telemetry(sequence),
                mission("DOWNWIND"),
                dt=0.05,
            )
            state.step(command, 0.05)
            maximum_spacing_nm = max(maximum_spacing_nm, abs(state.east_m) / NM_M)

        # 1.33 NM is the widest qualified non-WAZE human rollout in Test_data.
        self.assertLessEqual(maximum_spacing_nm, 1.33)
        heading_error = abs((math.degrees(state.heading_rad) - 180.0 + 180.0) % 360.0 - 180.0)
        self.assertLess(heading_error, 12.0)

    def test_live_final_turn_keeps_turning_at_recorded_early_rollout(self) -> None:
        """Do not unload while still 28 degrees short at centerline."""

        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-1.39 * NM_M,
                lateral_m=-1.20 * NM_M,
                heading_deg=180.0,
                ias_kts=200.0,
                bank_deg=0.0,
            ),
            mission("DOWNWIND"),
        )
        recorded = telemetry(
            along_m=-1.77 * NM_M,
            lateral_m=-0.01 * NM_M,
            heading_deg=28.1,
            ias_kts=220.0,
            agl_ft=641.0,
            bank_deg=-26.5,
            vertical_speed_fpm=-1_000.0,
        )
        command = profile.update(recorded, mission("FINAL"), dt=0.05)

        self.assertEqual(profile.last_guidance.control_stage, "FINAL")
        self.assertLess(command.roll, 0.0)

    def test_live_final_turn_bank_hold_replay_captures_runway(self) -> None:
        """Replay the logged turn with DCS bank hold through the FINAL handoff."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-1.39 * NM_M,
                lateral_m=-1.20 * NM_M,
                heading_deg=180.0,
                ias_kts=200.0,
                bank_deg=0.0,
            ),
            mission("DOWNWIND", landing_weight=40_000),
        )
        state = SimState(
            heading_rad=math.radians(174.65),
            bank_rad=math.radians(-24.4),
            altitude_m=runway.threshold_y_m + 1_240.0 * 0.3048,
            speed_mps=220.0 / MPS_TO_KNOTS,
            north_m=-1.50 * NM_M,
            east_m=-1.36 * NM_M,
        )

        phase = "FINAL_TURN"
        crossing_heading_error: float | None = None
        maximum_far_side_m = 0.0
        dt = 0.05
        for sequence in range(round(55.0 / dt)):
            command = profile.update(
                state.telemetry(sequence),
                mission(phase, landing_weight=40_000),
                dt=dt,
            )

            # DCS holds an established bank with neutral lateral stick.  The
            # generic point-mass smoke simulator intentionally self-levels,
            # so use the logged aircraft response for this horizontal replay.
            state.roll_rate_rps = command.roll * math.radians(70.0)
            state.bank_rad = clamp(
                state.bank_rad + state.roll_rate_rps * dt,
                math.radians(-80.0),
                math.radians(80.0),
            )
            state.heading_rad = wrap_radians(
                state.heading_rad + 9.80665 * math.tan(state.bank_rad) / state.speed_mps * dt
            )
            state.north_m += state.speed_mps * math.cos(state.heading_rad) * dt
            state.east_m += state.speed_mps * math.sin(state.heading_rad) * dt
            state.time_s += dt

            current_geometry = runway_geometry(runway, state.telemetry(sequence))
            if phase == "FINAL_TURN" and final_entry_gate_met(
                current_geometry,
                math.degrees(state.bank_rad),
            ):
                crossing_heading_error = abs(math.degrees(state.heading_rad))
                phase = "FINAL"
            if phase == "FINAL":
                maximum_far_side_m = max(maximum_far_side_m, state.east_m)

        self.assertIsNotNone(
            crossing_heading_error,
            f"ended heading={math.degrees(state.heading_rad):.1f}, lateral={state.east_m:.1f}",
        )
        self.assertLessEqual(crossing_heading_error or 180.0, 26.0)
        self.assertLessEqual(maximum_far_side_m, 4.0 * runway.width_m)
        self.assertLess(state.east_m, maximum_far_side_m * 0.5)

    def test_latest_al_dhafra_final_turn_replay_tightens_before_centerline(self) -> None:
        """Replay the 22:42:06 start that crossed centerline 40 degrees short."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-0.5 * NM_M,
                lateral_m=-1.124 * NM_M,
                heading_deg=180.0,
                ias_kts=205.0,
                bank_deg=0.0,
            ),
            mission("DOWNWIND", landing_weight=40_000),
        )
        state = SimState(
            heading_rad=math.radians(178.35),
            bank_rad=math.radians(-23.6),
            altitude_m=runway.threshold_y_m + 1_241.0 * 0.3048,
            speed_mps=219.7 / MPS_TO_KNOTS,
            north_m=-1.257 * NM_M,
            east_m=-1.124 * NM_M,
        )

        phase = "FINAL_TURN"
        crossing_heading_error: float | None = None
        maximum_far_side_m = 0.0
        dt = 0.05
        for sequence in range(round(55.0 / dt)):
            command = profile.update(
                state.telemetry(sequence),
                mission(phase, landing_weight=40_000),
                dt=dt,
            )
            state.roll_rate_rps = command.roll * math.radians(70.0)
            state.bank_rad = clamp(
                state.bank_rad + state.roll_rate_rps * dt,
                math.radians(-80.0),
                math.radians(80.0),
            )
            state.heading_rad = wrap_radians(
                state.heading_rad + 9.80665 * math.tan(state.bank_rad) / state.speed_mps * dt
            )
            state.north_m += state.speed_mps * math.cos(state.heading_rad) * dt
            state.east_m += state.speed_mps * math.sin(state.heading_rad) * dt
            state.time_s += dt

            current_geometry = runway_geometry(runway, state.telemetry(sequence))
            if phase == "FINAL_TURN" and final_entry_gate_met(
                current_geometry,
                math.degrees(state.bank_rad),
            ):
                crossing_heading_error = abs(math.degrees(state.heading_rad))
                phase = "FINAL"
            if phase == "FINAL":
                maximum_far_side_m = max(maximum_far_side_m, state.east_m)

        self.assertIsNotNone(
            crossing_heading_error,
            f"ended heading={math.degrees(state.heading_rad):.1f}, lateral={state.east_m:.1f}",
        )
        self.assertLessEqual(crossing_heading_error or 180.0, 25.0)
        self.assertLessEqual(
            maximum_far_side_m,
            2.0 * runway.width_m,
            f"crossing={crossing_heading_error}, overshoot={maximum_far_side_m}",
        )

    def test_latest_al_dhafra_final_turn_replay_keeps_grader_altitude(self) -> None:
        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=0.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-0.5 * NM_M,
                lateral_m=-1.124 * NM_M,
                heading_deg=180.0,
                ias_kts=205.0,
                bank_deg=0.0,
            ),
            mission("DOWNWIND", landing_weight=40_000),
        )
        state = FinalTurnSimState(
            heading_deg=178.35,
            bank_deg=-23.6,
            agl_ft=1_241.0,
            speed_kts=219.7,
            along_m=-1.257 * NM_M,
            lateral_m=-1.124 * NM_M,
            aoa_deg=11.0,
        )

        phase = "FINAL_TURN"
        altitude_at_ninety_ft: float | None = None
        maximum_sink_fpm = 0.0
        final_geometry = None
        dt = 0.05
        for sequence in range(round(60.0 / dt)):
            command = profile.update(
                state.telemetry(sequence),
                mission(phase, landing_weight=40_000),
                dt=dt,
            )
            state.step(command, dt)
            sample = state.telemetry(sequence)
            maximum_sink_fpm = max(
                maximum_sink_fpm,
                -sample.vertical_speed_mps / 0.3048 * 60.0,
            )
            heading_offset = abs(math.degrees(state.heading_rad))
            if altitude_at_ninety_ft is None and heading_offset <= 90.0:
                altitude_at_ninety_ft = sample.agl_m / 0.3048
            geometry = runway_geometry(runway, sample)
            if phase == "FINAL_TURN" and final_entry_gate_met(
                geometry,
                math.degrees(state.bank_rad),
            ):
                phase = "FINAL"
                final_geometry = geometry
                break

        self.assertIsNotNone(altitude_at_ninety_ft)
        replay_context = (
            f"altitude_at_90={altitude_at_ninety_ft}, "
            f"maximum_sink={maximum_sink_fpm:.0f}, "
            f"rollout_glidepath={None if final_geometry is None else final_geometry.glidepath_deg}"
        )
        self.assertGreaterEqual(altitude_at_ninety_ft or 0.0, 700.0, replay_context)
        self.assertLessEqual(altitude_at_ninety_ft or 10_000.0, 1_000.0, replay_context)
        self.assertLess(maximum_sink_fpm, 2_800.0, replay_context)
        self.assertIsNotNone(final_geometry)
        self.assertGreaterEqual(final_geometry.glidepath_deg or 0.0, 1.75)
        self.assertLessEqual(final_geometry.glidepath_deg or 10.0, 3.25, replay_context)

    def test_recorded_pattern_reaches_flare_and_keeps_rollout_liftoff_guard(self) -> None:
        """Verify the recorded approach gates with the point-mass turn model.

        This model clamps altitude without simulating gear reaction, so it
        cannot establish contact quality or touchdown AoA. Delayed lift and
        compliant contact are tested in test_flare_refinement; actual ground
        stopping is covered by test_rollout_braking and the recovery tests.
        """

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=0.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=0.466 * NM_M,
                lateral_m=-1.199 * NM_M,
                heading_deg=180.0,
                ias_kts=204.1,
                agl_ft=1_483.0,
                bank_deg=0.0,
                vertical_speed_fpm=140.0,
            ),
            mission("DOWNWIND", landing_weight=40_000),
        )
        state = FinalTurnSimState(
            heading_deg=180.0,
            bank_deg=0.0,
            agl_ft=1_483.0,
            speed_kts=204.1,
            along_m=0.466 * NM_M,
            lateral_m=-1.199 * NM_M,
            vertical_speed_fpm=140.0,
            aoa_deg=7.5,
        )

        phase = "DOWNWIND"
        downwind_altitudes_ft: list[float] = []
        final_turn_entry_altitude_ft: float | None = None
        altitude_at_ninety_ft: float | None = None
        aoa_at_ninety_deg: float | None = None
        maximum_sink_fpm = 0.0
        final_geometry = None
        final_heading_error_deg: float | None = None
        go_around_reason: str | None = None
        dt = 0.05
        for sequence in range(round(140.0 / dt)):
            sample = state.telemetry(sequence)
            geometry = runway_geometry(runway, sample)
            if phase == "DOWNWIND":
                downwind_altitudes_ft.append(sample.agl_m / 0.3048)
                if geometry.lineup_deg is not None and abs(geometry.lineup_deg) <= 45.0:
                    phase = "FINAL_TURN"
                    final_turn_entry_altitude_ft = sample.agl_m / 0.3048
            elif phase == "FINAL" and sample.agl_m / 0.3048 <= 150.0:
                phase = "SHORT_FINAL"

            command = profile.update(
                sample,
                mission(phase, landing_weight=40_000),
                dt=dt,
            )
            state.step(command, dt)
            maximum_sink_fpm = max(
                maximum_sink_fpm,
                -state.vertical_speed_mps / 0.3048 * 60.0,
            )
            if profile.last_guidance is not None and profile.last_guidance.go_around_reason:
                go_around_reason = profile.last_guidance.go_around_reason
                break
            if profile.last_guidance.control_stage == "FLARE":
                break

            if phase == "FINAL_TURN":
                heading_offset = abs(math.degrees(state.heading_rad))
                if altitude_at_ninety_ft is None and heading_offset <= 90.0:
                    altitude_at_ninety_ft = state.altitude_m / 0.3048
                    aoa_at_ninety_deg = math.degrees(state.aoa_rad)
                geometry = runway_geometry(runway, state.telemetry(sequence))
                if final_geometry is None and final_entry_gate_met(
                    geometry,
                    math.degrees(state.bank_rad),
                ):
                    final_geometry = geometry
                    final_heading_error_deg = heading_offset
                    phase = "FINAL"

        context = (
            f"entry_alt={final_turn_entry_altitude_ft}, alt_90={altitude_at_ninety_ft}, "
            f"aoa_90={aoa_at_ninety_deg}, "
            f"sink={maximum_sink_fpm:.0f}, final={final_geometry}, "
            f"heading_error={final_heading_error_deg}, phase={phase}, "
            f"stage={profile.last_guidance.control_stage}, go_around={go_around_reason}"
        )
        self.assertTrue(downwind_altitudes_ft, context)
        self.assertGreaterEqual(statistics.fmean(downwind_altitudes_ft), 1_400.0, context)
        self.assertLessEqual(statistics.fmean(downwind_altitudes_ft), 1_600.0, context)
        self.assertIsNotNone(final_turn_entry_altitude_ft, context)
        self.assertLessEqual(final_turn_entry_altitude_ft or 10_000.0, 1_475.0, context)
        self.assertIsNotNone(altitude_at_ninety_ft, context)
        self.assertGreaterEqual(altitude_at_ninety_ft or 0.0, 700.0, context)
        self.assertLessEqual(altitude_at_ninety_ft or 10_000.0, 1_000.0, context)
        self.assertGreaterEqual(aoa_at_ninety_deg or 0.0, 10.4, context)
        self.assertLessEqual(aoa_at_ninety_deg or 90.0, 12.5, context)
        self.assertLess(maximum_sink_fpm, 2_800.0, context)
        self.assertIsNotNone(final_geometry, context)
        self.assertGreaterEqual(final_geometry.glidepath_deg or 0.0, 1.75, context)
        self.assertLessEqual(final_geometry.glidepath_deg or 10.0, 3.25, context)
        self.assertLessEqual(final_heading_error_deg or 180.0, 25.0, context)
        self.assertIsNone(go_around_reason, context)
        self.assertEqual(profile.last_guidance.control_stage, "FLARE", context)
        self.assertTrue(command.gear_down)
        self.assertFalse(command.wheel_brake)
        self.assertLessEqual(command.throttle, 0.20)
        self.assertLessEqual(command.pitch, 0.45)

        airborne_profile = LandingProfileExecutor(runway)
        airborne = telemetry(
            along_m=1_200, lateral_m=0, heading_deg=0, ias_kts=172.3,
            agl_ft=20.2, pitch_deg=12.3, aoa_deg=11.4, vertical_speed_fpm=274.8,
        )
        recovery = airborne_profile.update(airborne, mission("ROLLOUT"), dt=0.05)
        self.assertEqual(
            airborne_profile.go_around_reason,
            "aircraft became airborne after touchdown",
        )
        self.assertEqual(airborne_profile.last_guidance.control_stage, "GO_AROUND")
        self.assertFalse(recovery.wheel_brake)
        self.assertGreater(recovery.throttle, 0.9)
        back_near_ground = replace(airborne, agl_m=7.0 * 0.3048)
        self.assertEqual(
            airborne_profile.guidance(back_near_ground, mission("ROLLOUT")).control_stage,
            "GO_AROUND",
        )

    def test_current_live_sink_transient_commands_immediate_recovery(self) -> None:
        """The 23:33 trace must not repeat its forward-stick/sink divergence."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=0.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-0.5 * NM_M,
                lateral_m=-1.2 * NM_M,
                heading_deg=180.0,
                ias_kts=204.0,
                agl_ft=1_500.0,
                bank_deg=0.0,
            ),
            mission("DOWNWIND", landing_weight=40_000),
        )
        recorded = (
            # heading, bank, AGL ft, sink fpm, pitch, AoA
            (179.32, -6.2, 1_584.8, -2.0, 7.4, 7.5),
            (178.65, -11.6, 1_584.6, -40.0, 6.6, 6.8),
            (177.98, -18.1, 1_584.2, -119.0, 5.3, 5.9),
            (177.47, -24.8, 1_583.3, -239.0, 3.9, 4.8),
            (176.75, -34.9, 1_579.5, -620.0, 1.4, 3.5),
            (175.51, -40.3, 1_572.3, -1_069.0, 0.1, 3.5),
            (173.47, -42.7, 1_561.1, -1_548.0, -1.3, 3.5),
            (171.79, -43.9, 1_546.0, -2_034.0, -2.6, 3.7),
            (170.79, -44.3, 1_536.9, -2_278.0, -3.2, 4.0),
        )

        commands: list[float] = []
        for heading, bank, agl, sink, pitch, aoa in recorded:
            sample = telemetry(
                along_m=-1.3 * NM_M,
                lateral_m=-1.2 * NM_M,
                heading_deg=heading,
                ias_kts=203.0,
                agl_ft=agl,
                pitch_deg=pitch,
                bank_deg=bank,
                aoa_deg=aoa,
                vertical_speed_fpm=sink,
            )
            command = profile.update(
                sample,
                mission("FINAL_TURN", landing_weight=40_000),
                dt=0.25,
            )
            commands.append(command.pitch)

        self.assertGreaterEqual(min(commands), 0.0)
        self.assertGreater(commands[-1], 0.25)

    def test_high_perch_extends_downwind_until_within_turn_entry_tolerance(self) -> None:
        """A zoomed light jet in PERCH descends on extended downwind before turning."""

        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-0.5 * NM_M,
                lateral_m=-1.2 * NM_M,
                heading_deg=180.0,
                ias_kts=204.0,
                agl_ft=1_500.0,
                bank_deg=0.0,
            ),
            mission("DOWNWIND", landing_weight=24_400),
        )
        high_perch = profile.guidance(
            telemetry(
                along_m=-1.3 * NM_M,
                lateral_m=-1.2 * NM_M,
                heading_deg=180.0,
                ias_kts=200.0,
                agl_ft=1_570.0,
                bank_deg=0.0,
            ),
            mission("PERCH", landing_weight=24_400),
        )
        self.assertEqual(high_perch.control_stage, "DOWNWIND_CAPTURE")
        ready_perch = profile.guidance(
            telemetry(
                along_m=-1.5 * NM_M,
                lateral_m=-1.2 * NM_M,
                heading_deg=180.0,
                ias_kts=200.0,
                agl_ft=1_380.0,
                bank_deg=0.0,
            ),
            mission("PERCH", landing_weight=24_400),
        )
        self.assertEqual(ready_perch.control_stage, "FINAL_TURN")

    def test_eighth_live_pass_preloads_lift_and_unloads_before_sink_trip(self) -> None:
        """Reproduce the 3,912-fpm eighth-pass transient before the session gate."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=0.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-0.7 * NM_M,
                lateral_m=-1.203 * NM_M,
                heading_deg=180.0,
                ias_kts=204.0,
                agl_ft=1_450.0,
                bank_deg=0.0,
            ),
            mission("DOWNWIND"),
        )

        entry = telemetry(
            along_m=-1.302 * NM_M,
            lateral_m=-1.203 * NM_M,
            heading_deg=177.9,
            ias_kts=209.5,
            agl_ft=1_312.1,
            pitch_deg=6.3,
            bank_deg=-11.8,
            aoa_deg=10.4,
            vertical_speed_fpm=-808.8,
        )
        entry_command = profile.update(entry, mission("FINAL_TURN"), dt=0.25)
        self.assertEqual(profile.last_guidance.control_stage, "FINAL_TURN")
        self.assertLessEqual(profile.last_guidance.max_bank_deg, 30.0)
        self.assertEqual(profile.last_guidance.directive.airspeed_kts, 205.0)
        self.assertGreaterEqual(entry_command.pitch, 0.18)

        worsening = telemetry(
            along_m=-1.55 * NM_M,
            lateral_m=-1.15 * NM_M,
            heading_deg=170.0,
            ias_kts=212.0,
            agl_ft=1_180.0,
            pitch_deg=1.0,
            bank_deg=-38.0,
            aoa_deg=8.7,
            vertical_speed_fpm=-1_750.0,
        )
        profile.update(worsening, mission("FINAL_TURN"), dt=0.25)

        protected = telemetry(
            along_m=-1.70 * NM_M,
            lateral_m=-1.05 * NM_M,
            heading_deg=162.0,
            ias_kts=213.0,
            agl_ft=1_080.0,
            pitch_deg=-0.5,
            bank_deg=-44.0,
            aoa_deg=8.2,
            vertical_speed_fpm=-2_050.0,
        )
        recovery_command = profile.update(protected, mission("FINAL_TURN"), dt=0.25)
        self.assertLessEqual(profile.last_guidance.max_bank_deg, 30.0)
        self.assertGreater(recovery_command.roll, 0.0)
        self.assertGreater(recovery_command.pitch, entry_command.pitch)

        trip_sample = telemetry(
            along_m=-1.801 * NM_M,
            lateral_m=-1.048 * NM_M,
            heading_deg=136.9,
            ias_kts=214.9,
            agl_ft=999.7,
            pitch_deg=-2.8,
            bank_deg=-48.6,
            aoa_deg=7.4,
            vertical_speed_fpm=-3_912.4,
        )
        trip_command = profile.update(trip_sample, mission("FINAL_TURN"), dt=0.25)
        self.assertLessEqual(profile.last_guidance.max_bank_deg, 15.0)
        self.assertGreater(trip_command.roll, 0.0)
        self.assertGreaterEqual(trip_command.pitch, 0.45)

    def test_ninth_live_pass_keeps_capture_bank_at_scheduled_sink(self) -> None:
        """Do not turn a 1,912-fpm vertical correction into a 644-m lateral miss."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile.guidance(
            telemetry(
                along_m=-1.251 * NM_M,
                lateral_m=-1.331 * NM_M,
                heading_deg=180.0,
                ias_kts=207.0,
                agl_ft=1_189.7,
                bank_deg=0.0,
                vertical_speed_fpm=-218.0,
            ),
            mission("DOWNWIND"),
        )

        entry = telemetry(
            along_m=-1.35 * NM_M,
            lateral_m=-1.32 * NM_M,
            heading_deg=178.0,
            ias_kts=205.0,
            agl_ft=1_185.0,
            pitch_deg=4.0,
            bank_deg=-8.0,
            aoa_deg=10.0,
            vertical_speed_fpm=-250.0,
        )
        entry_command = profile.update(entry, mission("FINAL_TURN"), dt=0.25)
        self.assertLessEqual(profile.last_guidance.max_bank_deg, 30.0)
        self.assertGreaterEqual(entry_command.pitch, 0.18)

        developing = telemetry(
            along_m=-1.72 * NM_M,
            lateral_m=-1.25 * NM_M,
            heading_deg=150.0,
            ias_kts=202.0,
            agl_ft=1_080.0,
            pitch_deg=2.0,
            bank_deg=-34.0,
            aoa_deg=10.2,
            vertical_speed_fpm=-1_200.0,
        )
        profile.update(developing, mission("FINAL_TURN"), dt=0.25)

        recorded = telemetry(
            along_m=-2.012 * NM_M,
            lateral_m=-1.086 * NM_M,
            heading_deg=129.56,
            ias_kts=200.4,
            agl_ft=978.8,
            pitch_deg=1.0,
            bank_deg=-38.8,
            aoa_deg=10.6,
            vertical_speed_fpm=-1_912.0,
        )
        capture_command = profile.update(recorded, mission("FINAL_TURN"), dt=0.25)
        self.assertGreaterEqual(profile.last_guidance.max_bank_deg, 40.0)
        self.assertLess(capture_command.roll, 0.0)
        self.assertGreater(capture_command.pitch, entry_command.pitch)

        unsafe = telemetry(
            along_m=-2.12 * NM_M,
            lateral_m=-0.90 * NM_M,
            heading_deg=112.0,
            ias_kts=201.0,
            agl_ft=820.0,
            pitch_deg=0.0,
            bank_deg=-45.0,
            aoa_deg=9.5,
            vertical_speed_fpm=-2_800.0,
        )
        recovery_command = profile.update(unsafe, mission("FINAL_TURN"), dt=0.25)
        self.assertLessEqual(profile.last_guidance.max_bank_deg, 15.0)
        self.assertGreater(recovery_command.roll, 0.0)

    def test_tenth_live_pass_prioritizes_low_sink_recovery_over_moderate_aoa(self) -> None:
        """Do not subtract pitch at the recorded low, sinking 12.7-degree-AoA point."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )

        def profile_at_recorded_final_turn(
            aoa_deg: float,
        ) -> tuple[LandingProfileExecutor, AxisCommand]:
            profile = LandingProfileExecutor(runway, traffic_side="left")
            profile.guidance(
                telemetry(
                    along_m=-0.743 * NM_M,
                    lateral_m=-1.254 * NM_M,
                    heading_deg=180.0,
                    ias_kts=208.0,
                    agl_ft=1_389.0,
                    bank_deg=0.0,
                    vertical_speed_fpm=-623.0,
                ),
                mission("DOWNWIND"),
            )
            profile.update(
                telemetry(
                    along_m=-1.675 * NM_M,
                    lateral_m=-1.193 * NM_M,
                    heading_deg=155.46,
                    ias_kts=200.4,
                    agl_ft=1_257.0,
                    pitch_deg=4.3,
                    bank_deg=-36.7,
                    aoa_deg=9.5,
                    vertical_speed_fpm=-1_221.0,
                ),
                mission("FINAL_TURN"),
                dt=0.25,
            )
            command = profile.update(
                telemetry(
                    along_m=-2.104 * NM_M,
                    lateral_m=-0.275 * NM_M,
                    heading_deg=57.66,
                    ias_kts=201.4,
                    agl_ft=508.0,
                    pitch_deg=3.3,
                    bank_deg=-41.0,
                    aoa_deg=aoa_deg,
                    vertical_speed_fpm=-2_226.0,
                ),
                mission("FINAL_TURN"),
                # These two live points were 20 model-time seconds apart. Use
                # that elapsed time so the moving altitude target's feedforward
                # is not mistaken for a one-packet dive command.
                dt=20.0,
            )
            return profile, command

        _on_target_profile, on_target_command = profile_at_recorded_final_turn(11.0)
        recorded_profile, recorded_command = profile_at_recorded_final_turn(12.7)

        self.assertEqual(recorded_profile.last_guidance.control_stage, "FINAL_TURN")
        self.assertGreater(recorded_profile.last_guidance.target_agl_ft, 508.0)
        self.assertGreaterEqual(recorded_profile.last_guidance.max_bank_deg, 40.0)
        self.assertLess(recorded_command.roll, 0.0)
        self.assertGreaterEqual(recorded_command.pitch, 0.30)
        self.assertAlmostEqual(recorded_command.pitch, on_target_command.pitch, delta=0.01)

    def test_rollout_aoa_trim_does_not_pull_while_climbing_above_schedule(self) -> None:
        """2026-10-04 Al Dhafra: 11-degree AoA trim held +0.17 stick on roll-out.

        With the wings coming level that stick is more than 1 g: -25 to +1,316
        fpm in 4.5 s, and the trainer's go-around detector fired on final.
        """

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )

        def rollout_command(vertical_speed_fpm: float) -> AxisCommand:
            profile = LandingProfileExecutor(runway, traffic_side="left")
            profile.guidance(
                telemetry(
                    along_m=-1_574.2,
                    lateral_m=-2_502.1,
                    heading_deg=175.66,
                    ias_kts=207.0,
                    agl_ft=1_293.0,
                    bank_deg=0.9,
                    vertical_speed_fpm=-360.0,
                ),
                mission("DOWNWIND"),
            )
            profile.update(
                telemetry(
                    along_m=-3_096.5,
                    lateral_m=-2_350.2,
                    heading_deg=156.26,
                    ias_kts=204.8,
                    agl_ft=1_304.5,
                    pitch_deg=6.1,
                    bank_deg=-44.7,
                    aoa_deg=8.9,
                    vertical_speed_fpm=-105.0,
                ),
                mission("FINAL_TURN"),
                dt=0.1,
            )
            command = AxisCommand()
            for _ in range(30):
                command = profile.update(
                    telemetry(
                        along_m=-2_811.3,
                        lateral_m=-64.8,
                        heading_deg=2.66,
                        ias_kts=207.7,
                        agl_ft=413.6,
                        pitch_deg=9.2,
                        bank_deg=-17.1,
                        aoa_deg=9.4,
                        vertical_speed_fpm=vertical_speed_fpm,
                    ),
                    mission("FINAL_TURN"),
                    dt=0.1,
                )
            self.assertEqual(profile.last_guidance.control_stage, "FINAL_TURN")
            self.assertLess(profile.last_guidance.target_agl_ft, 413.6)
            return command

        # Recorded: level, starting to climb, target below. No pull for AoA.
        self.assertLessEqual(rollout_command(84.0).pitch, 0.02)
        # Sinking faster than the schedule, the same AoA deficit still pulls.
        self.assertGreater(rollout_command(-1_500.0).pitch, 0.15)

    def test_eleventh_live_pass_recaptures_spacing_and_prevents_midturn_deficit(self) -> None:
        """Reproduce the 1.40-NM downwind and 620-ft midturn state."""

        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=0.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=0.0,
            threshold_y_m=10.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(runway, traffic_side="left")
        wide_downwind = telemetry(
            along_m=-0.108 * NM_M,
            lateral_m=-1.404 * NM_M,
            heading_deg=178.2,
            ias_kts=207.4,
            agl_ft=1_341.5,
            pitch_deg=5.7,
            bank_deg=-1.4,
            aoa_deg=7.2,
            vertical_speed_fpm=-572.7,
        )
        downwind = profile.guidance(wide_downwind, mission("DOWNWIND"))
        downwind_intercept_deg = angle_diff(
            downwind.directive.heading_deg,
            runway.reciprocal_deg,
        )
        self.assertLessEqual(downwind_intercept_deg, -4.5)

        perch = telemetry(
            along_m=-1.358 * NM_M,
            lateral_m=-1.358 * NM_M,
            heading_deg=177.96,
            ias_kts=206.3,
            agl_ft=1_177.8,
            pitch_deg=7.7,
            bank_deg=0.2,
            aoa_deg=7.9,
            vertical_speed_fpm=-60.3,
        )
        profile.guidance(perch, mission("DOWNWIND"))
        profile.update(
            telemetry(
                along_m=-2.003 * NM_M,
                lateral_m=-1.187 * NM_M,
                heading_deg=137.36,
                ias_kts=198.6,
                agl_ft=1_090.8,
                pitch_deg=2.8,
                bank_deg=-41.6,
                aoa_deg=10.5,
                vertical_speed_fpm=-1_819.1,
            ),
            mission("FINAL_TURN"),
            dt=12.0,
        )
        recovery = profile.update(
            telemetry(
                along_m=-2.294 * NM_M,
                lateral_m=-0.583 * NM_M,
                heading_deg=77.56,
                ias_kts=201.1,
                agl_ft=620.1,
                pitch_deg=2.9,
                bank_deg=-41.8,
                aoa_deg=12.4,
                vertical_speed_fpm=-2_309.5,
            ),
            mission("FINAL_TURN"),
            dt=12.5,
        )

        self.assertEqual(profile.last_guidance.control_stage, "FINAL_TURN")
        self.assertGreater(profile.last_guidance.target_agl_ft, 620.1)
        self.assertGreaterEqual(profile.last_guidance.max_bank_deg, 40.0)
        self.assertGreaterEqual(recovery.pitch, 0.40)

    def test_premature_trainer_final_turn_retains_left_downwind_capture(self) -> None:
        """The second 2026-08-08 live pass must not reverse out of left traffic."""

        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        premature = telemetry(
            along_m=-1.418 * NM_M,
            lateral_m=-1.179 * NM_M,
            heading_deg=222.3,
            ias_kts=245.0,
            agl_ft=1_272.0,
            bank_deg=32.0,
        )
        guidance = profile.guidance(premature, mission("FINAL_TURN"))
        command = profile.update(premature, mission("FINAL_TURN"), dt=0.05)

        self.assertEqual(guidance.control_stage, "DOWNWIND_CAPTURE")
        # 0.021 NM inside the 1.2-NM spacing at 0.03 deg/m: 1.2 degrees outward.
        self.assertAlmostEqual(guidance.directive.heading_deg, 181.17, delta=0.25)
        self.assertLess(command.roll, 0.0)
        self.assertEqual(guidance.directive.airspeed_kts, 200.0)

        established = telemetry(
            along_m=-1.7 * NM_M,
            lateral_m=-1.2 * NM_M,
            heading_deg=185.0,
            ias_kts=220.0,
            agl_ft=1_300.0,
            bank_deg=-10.0,
        )
        turn = profile.guidance(established, mission("FINAL_TURN"))
        turn_command = profile.update(established, mission("FINAL_TURN"), dt=0.05)
        self.assertEqual(turn.control_stage, "FINAL_TURN")
        self.assertLess(turn_command.roll, 0.0)

    def test_downwind_capture_decelerates_through_live_dcs_throttle_plateau(self) -> None:
        """The fourth live pass must not remain at 234.7 KCAS and extend forever."""

        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        speed_kts = 234.7
        along_nm = -0.7
        minimum_throttle = 1.0
        dt = 0.05

        # The live aircraft held 234.7 KCAS at 0.32 throttle.  Use that
        # measured operating point as a small offline speed plant: commands
        # below 0.32 must provide enough deceleration to cross the guarded
        # 230-KCAS final-turn gate without adding an excessive downwind leg.
        for _ in range(round(12.0 / dt)):
            sample = telemetry(
                along_m=along_nm * NM_M,
                lateral_m=-1.35 * NM_M,
                heading_deg=180.0,
                ias_kts=speed_kts,
                agl_ft=1_300.0,
                bank_deg=0.0,
            )
            command = profile.update(sample, mission("FINAL_TURN"), dt=dt)
            minimum_throttle = min(minimum_throttle, command.throttle)
            if profile.last_guidance.control_stage == "FINAL_TURN":
                break
            speed_kts += (command.throttle - 0.32) * 8.0 * dt
            along_nm -= speed_kts * dt / 3_600.0

        self.assertEqual(profile.last_guidance.control_stage, "FINAL_TURN")
        self.assertLessEqual(speed_kts, 230.0)
        self.assertGreater(along_nm, -2.0)
        self.assertLess(minimum_throttle, 0.15)

    def test_passed_threshold_final_turn_latches_go_around(self) -> None:
        """A trainer stuck in FINAL_TURN cannot fly parallel past the runway."""

        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        missed = telemetry(
            along_m=1.231 * NM_M,
            lateral_m=-2.579 * NM_M,
            heading_deg=3.5,
            ias_kts=241.0,
            agl_ft=559.0,
            pitch_deg=4.0,
            bank_deg=-3.2,
            vertical_speed_fpm=-69.0,
        )
        guidance = profile.guidance(missed, mission("FINAL_TURN"))
        command = profile.update(missed, mission("FINAL_TURN"), dt=0.05)

        self.assertEqual(guidance.control_stage, "GO_AROUND")
        self.assertIn("missed final intercept", guidance.go_around_reason or "")
        self.assertEqual(command.throttle, 1.0)
        self.assertGreater(command.pitch, 0.0)

    def test_final_tracks_glidepath_in_offline_simulator(self) -> None:
        diagonal_runway = Runway(
            airbase="Sim",
            designator="05",
            heading_deg=45.0,
            width_m=45.0,
            length_m=3_200.0,
            threshold_x_m=0.0,
            threshold_y_m=0.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(diagonal_runway)
        state = SimState(
            heading_rad=math.radians(45.0),
            altitude_m=500.0 * 0.3048,
            speed_mps=175.0 / MPS_TO_KNOTS,
            east_m=-NM_M / math.sqrt(2.0),
            north_m=-NM_M / math.sqrt(2.0),
        )
        initial = runway_geometry(diagonal_runway, state.telemetry(0))
        initial_altitude_m = state.altitude_m
        maximum_descent_fpm = 0.0
        for sequence in range(240):
            command = profile.update(state.telemetry(sequence), mission("FINAL"), dt=0.05)
            state.step(command, 0.05)
            maximum_descent_fpm = max(
                maximum_descent_fpm,
                -state.vertical_speed_mps / 0.3048 * 60.0,
            )
        final = runway_geometry(diagonal_runway, state.telemetry(240))

        self.assertGreater(final.along_m, initial.along_m)
        self.assertLess(state.altitude_m, initial_altitude_m)
        self.assertLess(
            abs((final.glidepath_deg or 0.0) - 2.5),
            abs((initial.glidepath_deg or 0.0) - 2.5),
        )
        self.assertLess(abs(final.lateral_m), 5.0)
        self.assertLess(maximum_descent_fpm, 2_360.0)

    def test_flare_does_not_balloon_in_offline_simulator(self) -> None:
        diagonal_runway = Runway(
            airbase="Sim",
            designator="05",
            heading_deg=45.0,
            width_m=45.0,
            length_m=3_200.0,
            threshold_x_m=0.0,
            threshold_y_m=0.0,
            threshold_z_m=0.0,
        )
        profile = LandingProfileExecutor(diagonal_runway)
        state = SimState(
            heading_rad=math.radians(45.0),
            altitude_m=35.0 * 0.3048,
            speed_mps=155.0 / MPS_TO_KNOTS,
            east_m=-100.0 / math.sqrt(2.0),
            north_m=-100.0 / math.sqrt(2.0),
        )
        initial_altitude_m = state.altitude_m
        peak_altitude_m = state.altitude_m
        for sequence in range(60):
            command = profile.update(
                state.telemetry(sequence),
                mission("SHORT_FINAL"),
                dt=0.05,
            )
            state.step(command, 0.05)
            peak_altitude_m = max(peak_altitude_m, state.altitude_m)

        self.assertLessEqual(peak_altitude_m, initial_altitude_m + 0.25)
        self.assertLess(state.altitude_m, initial_altitude_m)

    def test_flare_and_rollout_add_landing_discretes(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        flare_sample = telemetry(
            along_m=-100,
            lateral_m=0,
            heading_deg=0,
            ias_kts=155,
            agl_ft=35,
            pitch_deg=5,
        )
        flare = profile.update(flare_sample, mission("SHORT_FINAL"), dt=0.05)
        self.assertTrue(flare.gear_down)
        self.assertFalse(flare.wheel_brake)
        self.assertLess(flare.pitch, 0)

        high_short_final = profile.guidance(
            telemetry(
                along_m=-500,
                lateral_m=0,
                heading_deg=0,
                ias_kts=155,
                agl_ft=100,
            ),
            mission("SHORT_FINAL"),
        )
        self.assertEqual(high_short_final.control_stage, "SHORT_FINAL")

        rollout_sample = telemetry(
            along_m=500,
            lateral_m=0,
            heading_deg=0,
            ias_kts=80,
            agl_ft=0,
            pitch_deg=5,
        )
        rollout = profile.update(rollout_sample, mission("ROLLOUT"), dt=0.05)
        self.assertTrue(rollout.gear_down)
        self.assertTrue(rollout.wheel_brake)
        self.assertEqual(rollout.throttle, 0)


class GearDownFinalPlant:
    """Wings-level gear-down F-16 pitch response, fitted to live finals.

    Least-squares fit (RMS 0.67) to the 2026-10-04 17:01 and 17:33 Al Dhafra
    traces: stick commands pitch rate through an FLCS lag, and the path
    follows the AoA excess through a lift lag. Speed is held constant.
    """

    RATE_DEG_S_PER_STICK = 13.8
    ZERO_RATE_STICK = 0.15
    AOA_FEEDBACK = 0.029
    AOA_FEEDBACK_REFERENCE_DEG = 12.3
    FLCS_LAG_S = 0.82
    LEVEL_AOA_DEG = 7.47
    PATH_LAG_S = 2.39

    def __init__(
        self, *, along_m: float, height_ft: float, vertical_speed_fpm: float, speed_kts: float,
    ) -> None:
        self.speed_mps = speed_kts / MPS_TO_KNOTS
        self.path_rad = math.asin(vertical_speed_fpm * 0.3048 / 60.0 / self.speed_mps)
        self.pitch_rad = self.path_rad + math.radians(self.LEVEL_AOA_DEG)
        self.pitch_rate_rps = 0.0
        self.along_m = along_m
        self.height_m = height_ft * 0.3048
        self.time_s = 100.0

    @property
    def vertical_speed_fpm(self) -> float:
        return self.speed_mps * math.sin(self.path_rad) / 0.3048 * 60.0

    def telemetry(self) -> Telemetry:
        vertical_speed_mps = self.speed_mps * math.sin(self.path_rad)
        return Telemetry(
            sequence=int(self.time_s * 100),
            model_time=self.time_s,
            aircraft="F-16C_50",
            position_m=Vec3(self.along_m, RUNWAY.threshold_y_m + self.height_m, 0.0),
            velocity_mps=Vec3(self.speed_mps * math.cos(self.path_rad), vertical_speed_mps, 0.0),
            angular_velocity_rps=Vec3(0.0, 0.0, self.pitch_rate_rps),
            heading_rad=0.0,
            pitch_rad=self.pitch_rad,
            bank_rad=0.0,
            ias_mps=self.speed_mps,
            tas_mps=self.speed_mps,
            vertical_speed_mps=vertical_speed_mps,
            aoa_rad=self.pitch_rad - self.path_rad,
            agl_m=self.height_m,
            gear_nose=1.0,
            gear_left=1.0,
            gear_right=1.0,
        )

    def step(self, stick: float, dt: float) -> None:
        aoa_deg = math.degrees(self.pitch_rad - self.path_rad)
        commanded_rate = math.radians(self.RATE_DEG_S_PER_STICK * (
            stick - self.ZERO_RATE_STICK
            - self.AOA_FEEDBACK * (aoa_deg - self.AOA_FEEDBACK_REFERENCE_DEG)
        ))
        self.pitch_rate_rps += (commanded_rate - self.pitch_rate_rps) * min(
            1.0, dt / self.FLCS_LAG_S,
        )
        self.pitch_rad += self.pitch_rate_rps * dt
        self.path_rad += math.radians((aoa_deg - self.LEVEL_AOA_DEG) / self.PATH_LAG_S) * dt
        self.along_m += self.speed_mps * math.cos(self.path_rad) * dt
        self.height_m += self.speed_mps * math.sin(self.path_rad) * dt
        self.time_s += dt


class GearDownFinalApproachTests(unittest.TestCase):
    def fly_final(self, *, height_ft: float, vertical_speed_fpm: float) -> list[float]:
        """Fly FINAL from 2,346 m out down to 150 ft; return each sample's sink."""

        runway = replace(RUNWAY, airbase="Al Dhafra AFB", designator="13",
                         width_m=60.0, length_m=3_475.8)
        profile = LandingProfileExecutor(runway, traffic_side="left")
        plant = GearDownFinalPlant(
            along_m=-2_346.0, height_ft=height_ft,
            vertical_speed_fpm=vertical_speed_fpm, speed_kts=180.0,
        )
        samples = []
        while plant.height_m > 150.0 * 0.3048:
            command = profile.update(plant.telemetry(), mission("FINAL"), dt=0.05)
            self.assertEqual(profile.last_guidance.control_stage, "FINAL")
            plant.step(command.pitch, 0.05)
            samples.append(plant.vertical_speed_fpm)
        return samples

    def test_level_rollout_entry_does_not_dive_through_the_sink_guard(self) -> None:
        """17:33 live entry: 384 ft above the threshold, 2,346 m out, +453 fpm."""

        samples = self.fly_final(height_ft=384.0, vertical_speed_fpm=453.0)
        # At this 180-kt test speed the undamped full push reached -1,825 fpm
        # (-2,380 fpm at 208 kt live); the bounded, damped loop about -1,565.
        self.assertGreater(min(samples), -1_700.0)

    def test_high_level_entry_converges_inside_the_envelope_guard(self) -> None:
        """150 ft above a 3-degree path and level: the old loop sank 2,630 fpm."""

        on_path_ft = (2_346.0 + 305.0) * math.tan(math.radians(3.0)) / 0.3048
        samples = self.fly_final(height_ft=on_path_ft + 150.0, vertical_speed_fpm=0.0)
        self.assertGreater(min(samples), -2_150.0)


class HeavyGearDownFinalPlant(GearDownFinalPlant):
    """The 2026-10-06 heavy final: 30,500 lb at 180-189 KCAS flew 11-12 degrees AoA.

    There the stick that holds attitude is about 0.1, so a proportional path
    loop settles below the glidepath.
    """

    LEVEL_AOA_DEG = 10.8


class LearnedFinalPitchTrimTests(unittest.TestCase):
    def low_by_ft(self, *, height_ft: float, vertical_speed_fpm: float) -> dict[int, float]:
        runway = replace(RUNWAY, airbase="Al Dhafra AFB", designator="13",
                         width_m=60.0, length_m=3_475.8)
        profile = LandingProfileExecutor(runway, traffic_side="left")
        plant = HeavyGearDownFinalPlant(
            along_m=-3_213.0, height_ft=height_ft,
            vertical_speed_fpm=vertical_speed_fpm, speed_kts=182.0,
        )
        marks: dict[int, float] = {}
        while plant.height_m > 90.0 * 0.3048:
            height = plant.height_m / 0.3048
            phase = "SHORT_FINAL" if height <= 150.0 else "FINAL"
            command = profile.update(plant.telemetry(), mission(phase), dt=0.05)
            self.assertIsNone(profile.go_around_reason)
            for mark in (300, 150, 100):
                if mark not in marks and height <= mark:
                    marks[mark] = profile.last_guidance.target_agl_ft - height
            plant.step(command.pitch, 0.05)
        return marks

    def test_run_7_entry_regains_the_path_instead_of_drifting_low(self) -> None:
        """FINAL at 381 ft, 80 ft low, -463 fpm (live 2026-10-06 run 7)."""
        marks = self.low_by_ft(height_ft=381.0, vertical_speed_fpm=-463.0)
        # Proportional only: 27 ft low at 150 ft and 25 ft at 100 ft.
        self.assertLess(marks[150], 8.0)
        self.assertLess(marks[100], 8.0)

    def test_trim_learns_a_large_sink_error_but_not_a_large_climb_error(self) -> None:
        """Live 2026-10-08 run 15 was 2.3 m/s too fast down, outside the old zone."""
        def trim_after(vertical_speed_fpm: float) -> float:
            runway = replace(RUNWAY, airbase="Al Dhafra AFB", designator="13",
                             width_m=60.0, length_m=3_475.8)
            profile = LandingProfileExecutor(runway, traffic_side="left")
            plant = HeavyGearDownFinalPlant(
                along_m=-2_000.0, height_ft=270.0, vertical_speed_fpm=vertical_speed_fpm,
                speed_kts=167.0,
            )
            for _ in range(40):
                profile.update(plant.telemetry(), mission("FINAL"), dt=0.05)
                plant.time_s += 0.05
            return profile._final_pitch_trim or 0.0

        self.assertGreater(trim_after(-860.0), 0.03)
        self.assertAlmostEqual(trim_after(500.0), 0.0)

    def test_on_path_final_stays_on_the_path(self) -> None:
        marks = self.low_by_ft(height_ft=461.0, vertical_speed_fpm=-800.0)
        # Proportional only: 23-25 ft low all the way down.
        self.assertLess(abs(marks[300]), 12.0)
        for mark in (150, 100):
            self.assertLess(abs(marks[mark]), 6.0, mark)


class FlareFloatThrottleTests(unittest.TestCase):
    def test_floating_or_fast_flare_goes_to_idle(self) -> None:
        """Live 2026-10-08 run 17 floated 1.1 km at the flare's 0.20 throttle."""
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        profile._final_speed_kts = 162.0
        base = AxisCommand(throttle=0.6)

        def throttle(agl_ft: float, vs_fpm: float, ias_kts: float) -> float:
            sample = telemetry(along_m=300.0, lateral_m=0.0, heading_deg=RUNWAY.heading_deg,
                               ias_kts=ias_kts, agl_ft=agl_ft, vertical_speed_fpm=vs_fpm)
            return profile._flare_throttle(sample, base, agl_ft)

        # Descending normally through the flare: a little power stays.
        self.assertAlmostEqual(throttle(40.0, -600.0, 162.0), 0.20)
        self.assertAlmostEqual(throttle(12.0, -300.0, 162.0), 0.20)
        # Hanging just above the wheels, or faster than the target: idle.
        self.assertEqual(throttle(9.0, 0.0, 165.0), 0.0)
        self.assertEqual(throttle(40.0, -600.0, 166.0), 0.0)


class PredictedTouchdownTests(unittest.TestCase):
    def test_flight_path_meets_the_runway_where_run_21_was_heading(self) -> None:
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        sample = telemetry(along_m=-3_021.0, lateral_m=0.0, heading_deg=RUNWAY.heading_deg,
                           ias_kts=172.0, agl_ft=300.0, vertical_speed_fpm=-508.0)
        geometry = runway_geometry(RUNWAY, sample)
        # 300 ft at -508 fpm is 35.4 s; at 172 kt that is 3,134 m: 114 m past.
        self.assertAlmostEqual(profile._predicted_touchdown_along_m(sample, geometry), 114.0,
                               delta=5.0)
        level = replace(sample, vertical_speed_mps=0.0)
        self.assertIsNone(profile._predicted_touchdown_along_m(level, geometry))


class InitialLineUpTests(unittest.TestCase):
    def test_initial_steers_onto_centerline_before_the_break(self) -> None:
        """Live 2026-10-08 slot 2 broke 500 m right after holding runway heading."""
        profile = LandingProfileExecutor(RUNWAY, traffic_side="left")
        right = profile.guidance(
            telemetry(along_m=-800.0, lateral_m=600.0, heading_deg=RUNWAY.heading_deg,
                      ias_kts=335.0),
            mission("INITIAL"),
        )
        self.assertEqual(right.control_stage, "INITIAL")
        self.assertAlmostEqual(
            angle_diff(right.directive.heading_deg, RUNWAY.heading_deg), -15.0, delta=0.5,
        )
        on_line = LandingProfileExecutor(RUNWAY, traffic_side="left").guidance(
            telemetry(along_m=-800.0, lateral_m=0.0, heading_deg=RUNWAY.heading_deg,
                      ias_kts=335.0),
            mission("INITIAL"),
        )
        self.assertAlmostEqual(
            angle_diff(on_line.directive.heading_deg, RUNWAY.heading_deg), 0.0, delta=0.5,
        )


class TrafficDirectionTurnTests(unittest.TestCase):
    """Live 2026-10-08: right traffic needed 185 degrees right and turned left."""

    def final_turn(self, side: str, heading_deg: float, wind: Vec3) -> float:
        profile = LandingProfileExecutor(RUNWAY, traffic_side=side)
        profile._downwind_established = True
        lateral = 3_100.0 if side == "right" else -3_100.0
        sample = replace(
            telemetry(along_m=-3_240.0, lateral_m=lateral, heading_deg=heading_deg,
                      ias_kts=231.0, agl_ft=1_260.0),
            wind_mps=wind,
        )
        profile.airframe.update(sample)
        guidance = profile.guidance(sample, mission("FINAL_TURN"))
        self.assertEqual(guidance.control_stage, "FINAL_TURN")
        return angle_diff(guidance.directive.heading_deg, heading_deg)

    def test_final_turn_goes_the_traffic_way_past_180_degrees(self) -> None:
        # Crosswind from the right of runway 01 (air moving west), crabbed
        # downwind 10 degrees left of the reciprocal: 190 degrees to go right.
        from_right = Vec3(0.0, 0.0, -8.0)
        self.assertGreater(self.final_turn("right", 170.0, from_right), 0.0)
        # Mirrored: left traffic, wind from the left, 190 degrees to go left.
        self.assertLess(self.final_turn("left", 190.0, Vec3(0.0, 0.0, 8.0)), 0.0)
        # A normal turn is unchanged: left traffic, 170 degrees to go left.
        self.assertLess(self.final_turn("left", 170.0, from_right), 0.0)

    def test_a_small_overshoot_may_still_be_taken_back(self) -> None:
        profile = LandingProfileExecutor(RUNWAY, traffic_side="right")
        sample = telemetry(along_m=-2_000.0, lateral_m=50.0, heading_deg=20.0)
        self.assertEqual(profile._traffic_direction_heading(sample, 0.0), 0.0)
        # 200 degrees still to turn the traffic way: lead it, never reverse.
        self.assertAlmostEqual(profile._traffic_direction_heading(sample, 220.0), 140.0)


class FinalTurnLowRolloutTrimTests(unittest.TestCase):
    """Live 2026-10-08 Kerman: 155 ft below the turn target at -770 fpm, stick 0.15."""

    def rollout_pitch(self, *, agl_ft: float, vertical_speed_fpm: float, hold: bool) -> float:
        runway = replace(RUNWAY, airbase="Kerman", designator="16", width_m=45.0)
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile._downwind_established = True
        profile._final_turn_rate_integral = 0.25
        command = None
        with patch.object(
            landing_module, "FINAL_TURN_LOW_TRIM_HOLD_M", 15.0 if hold else 1.0e9,
        ):
            for sequence in range(20):
                sample = replace(
                    telemetry(along_m=-3_400.0, lateral_m=-100.0, heading_deg=4.0,
                              ias_kts=184.0, agl_ft=agl_ft, pitch_deg=9.0, bank_deg=-8.0,
                              aoa_deg=11.0, vertical_speed_fpm=vertical_speed_fpm),
                    sequence=sequence, model_time=1.0 + sequence * 0.05,
                )
                command = profile.update(sample, mission("FINAL_TURN"), dt=0.05)
        assert command is not None
        return command.pitch

    def test_low_and_sinking_rollout_keeps_the_learned_trim(self) -> None:
        held = self.rollout_pitch(agl_ft=330.0, vertical_speed_fpm=-770.0, hold=True)
        faded = self.rollout_pitch(agl_ft=330.0, vertical_speed_fpm=-770.0, hold=False)
        self.assertGreater(held, faded + 0.15)

    def test_on_or_above_the_schedule_still_fades_the_trim(self) -> None:
        held = self.rollout_pitch(agl_ft=560.0, vertical_speed_fpm=-300.0, hold=True)
        faded = self.rollout_pitch(agl_ft=560.0, vertical_speed_fpm=-300.0, hold=False)
        self.assertAlmostEqual(held, faded)


class FinalTurnRolloutFloorTests(unittest.TestCase):
    def rollout_command(self, bank_deg: float) -> AxisCommand:
        """Above target and climbing on the roll-out, the vertical terms push."""

        runway = replace(RUNWAY, airbase="Al Dhafra AFB", designator="13",
                         width_m=60.0, length_m=3_475.8)
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile.guidance(
            telemetry(along_m=-1_574.2, lateral_m=-2_502.1, heading_deg=175.66,
                      ias_kts=207.0, agl_ft=1_293.0, bank_deg=0.9,
                      vertical_speed_fpm=-360.0),
            mission("DOWNWIND"),
        )
        command = AxisCommand()
        for _ in range(40):
            command = profile.update(
                telemetry(along_m=-2_811.3, lateral_m=-64.8, heading_deg=2.66,
                          ias_kts=207.7, agl_ft=430.0, pitch_deg=8.7, bank_deg=bank_deg,
                          aoa_deg=7.5, vertical_speed_fpm=450.0),
                mission("FINAL_TURN"),
                dt=0.1,
            )
        self.assertEqual(profile.last_guidance.control_stage, "FINAL_TURN")
        return command

    def test_rollout_may_push_to_start_the_descent(self) -> None:
        # Live 17:33: zero stick held attitude and the jet reached FINAL at +453 fpm.
        self.assertLess(self.rollout_command(-5.0).pitch, -0.05)

    def test_steep_bank_keeps_the_zero_floor(self) -> None:
        self.assertGreaterEqual(self.rollout_command(-40.0).pitch, 0.0)

    def test_rollout_unloads_aft_turn_pull_before_ballooning(self) -> None:
        runway = replace(RUNWAY, airbase="Kutaisi", designator="07",
                         width_m=60.0, length_m=2_419.0)
        profile = LandingProfileExecutor(runway, traffic_side="left")
        profile.guidance(
            telemetry(along_m=-1_500.0, lateral_m=-2_400.0, heading_deg=180.0,
                      ias_kts=205.0, agl_ft=1_350.0, bank_deg=0.0,
                      vertical_speed_fpm=-300.0),
            mission("DOWNWIND"),
        )
        # Seed aft turn pull from a banked final turn, then roll wings level
        # while still descending gently (-600 fpm) on schedule.
        profile._final_turn_pitch_command = 0.40
        cmd = profile.update(
            telemetry(along_m=-2_800.0, lateral_m=-50.0, heading_deg=10.0,
                      ias_kts=182.0, agl_ft=510.0, pitch_deg=6.0, bank_deg=-10.0,
                      aoa_deg=10.5, vertical_speed_fpm=-600.0),
            mission("FINAL_TURN"),
            dt=0.1,
        )
        # Unload should exceed the old 0.20/s (0.02 per 0.1 s) throttle so wings-level
        # excess lift does not balloon into UPWIND.
        self.assertLess(cmd.pitch, 0.34)


if __name__ == "__main__":
    unittest.main()
