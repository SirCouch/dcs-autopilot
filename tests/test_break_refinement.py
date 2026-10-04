"""Local break plant fitted from the 22:49 flight; live slot validation is separate."""

import math
import unittest

from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.mission import MissionState, Runway
from dcs_ai_pilot.models import MPS_TO_KNOTS, AxisCommand, Telemetry, Vec3

RUNWAY = Runway(
    airbase="Break replay",
    designator="36",
    heading_deg=0,
    width_m=60,
    length_m=3475.8,
    threshold_x_m=0,
    threshold_y_m=16,
    threshold_z_m=0,
)


class MeasuredBreakPlant:
    """Second-order AoA and speed-squared lift, without ground/contact modeling.

    Lift fit residual was0.118g; AoA-acceleration residual2.89deg/s2. The
    coefficients remain fixed while comparing controller candidates. This is
    a local regression, not evidence that every DCS slot is already qualified.
    """

    def __init__(self, speed_kts: float = 333.0) -> None:
        self.time = 0.0
        self.speed = speed_kts / MPS_TO_KNOTS
        self.altitude = 16 + 1475 * 0.3048
        self.vs = -55 * 0.3048 / 60
        self.alpha = 3.6
        self.alpha_rate = 0.0
        self.bank = self.roll_rate = self.track = 0.0
        self.x, self.z = 1300.0, 0.0
        self.gear = False
        self.load = 1.0

    def telemetry(self) -> Telemetry:
        heading = self.track + math.atan(math.tan(math.radians(self.alpha)) * math.sin(self.bank))
        return Telemetry(
            sequence=round(self.time * 20) + 1,
            model_time=self.time,
            aircraft="F-16C_50",
            position_m=Vec3(self.x, self.altitude, self.z),
            velocity_mps=Vec3(
                self.speed * math.cos(self.track), self.vs, self.speed * math.sin(self.track)
            ),
            angular_velocity_rps=Vec3(self.roll_rate, 0, 0),
            heading_rad=heading,
            bank_rad=self.bank,
            pitch_rad=math.atan2(self.vs, self.speed)
            + math.radians(self.alpha) * math.cos(self.bank),
            aoa_rad=math.radians(self.alpha),
            ias_mps=self.speed,
            tas_mps=self.speed,
            vertical_speed_mps=self.vs,
            agl_m=self.altitude - 16,
            gear_nose=float(self.gear),
            gear_left=float(self.gear),
            gear_right=float(self.gear),
        )

    def step(self, command: AxisCommand, dt: float) -> None:
        if command.gear_down is not None:
            self.gear = command.gear_down
        self.roll_rate += dt / (0.25 + dt) * (math.radians(100) * command.roll - self.roll_rate)
        self.bank += self.roll_rate * dt
        self.bank = max(math.radians(-80), min(math.radians(80), self.bank))
        alpha_accel = (
            9.8562885
            + 8.1748713 * command.pitch
            - 0.8300729 * self.alpha
            - 0.5132918 * self.alpha_rate
            - 4.2042817 * self.speed * MPS_TO_KNOTS / 330
        )
        self.alpha_rate += alpha_accel * dt
        self.alpha += self.alpha_rate * dt
        pressure = (self.speed * MPS_TO_KNOTS / 330) ** 2
        lift_intercept, lift_slope = (0.8927135, 0.2244114) if self.gear else (0.2932293, 0.2331553)
        self.load = pressure * (lift_intercept + lift_slope * self.alpha)
        self.vs += 9.80665 * (self.load * math.cos(self.bank) - 1) * dt
        self.altitude += self.vs * dt
        self.track += 9.80665 * self.load * math.sin(self.bank) / max(self.speed, 30) * dt
        drag = (0.5 + 0.05 * (self.alpha - 3) ** 2) * pressure
        self.speed = max(30.0, self.speed + (5 * command.throttle - drag) * dt)
        self.x += self.speed * math.cos(self.track) * dt
        self.z += self.speed * math.sin(self.track) * dt
        self.time += dt


def run_break(profile: LandingProfileExecutor, speed_kts: float = 333.0) -> dict:
    state = MeasuredBreakPlant(speed_kts)
    samples = []
    phase = "INITIAL"
    for _ in range(800):
        t = state.telemetry()
        if phase == "INITIAL" and abs(math.degrees(state.bank)) > 40:
            phase = "BREAK"
        if (
            phase == "BREAK"
            and abs(math.degrees(state.track)) > 130
            and abs(math.degrees(state.bank)) < 30
        ):
            phase = "DOWNWIND"
        m = MissionState(
            sequence=1, received_at=1, active=True, fields={"phase": phase, "version": "0.3.0"}
        )
        command = profile.update(t, m, dt=0.05)
        samples.append(
            {
                "time": state.time,
                "alpha": state.alpha,
                "load": state.load,
                "agl_ft": (state.altitude - 16) / 0.3048,
                "pitch": command.pitch,
                "bank": math.degrees(state.bank),
                "stage": profile.last_guidance.control_stage,
                "bank_limit": profile.last_guidance.max_bank_deg,
            }
        )
        state.step(command, 0.05)
        if phase == "DOWNWIND" and abs(math.degrees(state.track)) >= 175:
            break
    return {
        "samples": samples,
        "peak_alpha": max(s["alpha"] for s in samples),
        "peak_load": max(s["load"] for s in samples),
        "minimum_agl": min(s["agl_ft"] for s in samples),
        "spacing_nm": abs(state.z) / 1852,
        "time": state.time,
        "track_deg": math.degrees(state.track),
        "end_ias_kts": state.speed * MPS_TO_KNOTS,
    }


class BreakRefinementTests(unittest.TestCase):
    def test_break_is_damped_in_measured_offline_plant(self) -> None:
        for speed in (323.0, 333.0, 343.0):
            with self.subTest(speed=speed):
                result = run_break(LandingProfileExecutor(RUNWAY), speed)
                summary = {k: v for k, v in result.items() if k != "samples"}
                self.assertLess(result["peak_alpha"], 14.0, summary)
                self.assertLess(result["peak_load"], 3.6, summary)
                self.assertGreater(result["minimum_agl"], 1350.0, summary)
                self.assertGreaterEqual(abs(result["track_deg"]), 175.0, summary)

    def test_protection_does_not_reopen_the_break_bank_limit(self) -> None:
        from dataclasses import replace

        state = MeasuredBreakPlant()
        profile = LandingProfileExecutor(RUNWAY)
        m = MissionState(
            sequence=1, received_at=1, active=True, fields={"phase": "BREAK", "version": "0.3.0"}
        )
        sample = replace(
            state.telemetry(),
            bank_rad=math.radians(-70),
            aoa_rad=math.radians(16.9),
            agl_m=1348 * 0.3048,
        )
        profile.update(sample, m, dt=0.05)
        self.assertEqual(profile.last_guidance.max_bank_deg, 55.0)
        recovered = replace(
            sample,
            model_time=0.1,
            bank_rad=math.radians(-56.5),
            aoa_rad=math.radians(9.1),
            agl_m=1454 * 0.3048,
            vertical_speed_mps=1491 * 0.3048 / 60,
        )
        profile.update(recovered, m, dt=0.1)
        self.assertLessEqual(profile.last_guidance.max_bank_deg, 55.0)
        profile.reset()
        self.assertIsNone(profile._break_bank_ceiling)
