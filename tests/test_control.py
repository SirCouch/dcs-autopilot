from __future__ import annotations

import math
import unittest
from collections import deque
from dataclasses import replace

from dcs_ai_pilot.control import ControllerConfig, FlightController
from dcs_ai_pilot.models import AxisCommand, FlightDirective, Telemetry, Vec3
from dcs_ai_pilot.refueling_simulator import RefuelingPlant
from dcs_ai_pilot.safety import SafetyGate, SafetyViolation
from dcs_ai_pilot.simulator import simulate

# Live-identified F-16 receiver fits (rounded). V6: identification.json; V11
# (three external tanks): heavy-v11-fit.json, both in
# logs/refueling_plant_id_20261003. At 270 KIAS they need 0.32 and 0.48
# throttle, far from the cruise controller's 0.62 trim.
V6_FIT = dict(
    pitch_rate_gain_dps=9.717, pitch_response_s=0.520, flight_path_response_s=1.768,
    trim_alpha_deg=4.399, negative_pitch_effectiveness=0.451, pitch_deadband=0.0235,
    thrust_effectiveness=0.234, trim_bias=-0.278, thrust_response_s=0.611,
)
V11_FIT = dict(
    pitch_rate_gain_dps=7.674, pitch_response_s=0.795, flight_path_response_s=2.425,
    trim_alpha_deg=5.847, negative_pitch_effectiveness=0.701, pitch_deadband=0.0208,
    thrust_effectiveness=0.2024, trim_bias=-0.1193, thrust_response_s=1.874,
)


def fly_identified(
    config: ControllerConfig,
    fit: dict = V6_FIT,
    *,
    climb_ft: float = 0.0,
    heading_deg: float = 0.0,
    duration_s: float = 150.0,
    latency_steps: int = 0,
) -> tuple[Telemetry, FlightDirective, list[float]]:
    """Fly a directive from the takeover state; return altitude errors (ft)."""

    plant = RefuelingPlant(pitch_model="rate", tanker_speed_mps=209.43, ias_ratio=0.6626, **fit)
    start = plant.telemetry(0)
    target = FlightDirective(
        heading_deg=heading_deg,
        altitude_ft=start.altitude_ft + climb_ft,
        airspeed_kts=start.ias_kts,
    )
    controller = FlightController(config)
    # DCS applies a command one or more frames after it is computed.
    pending = deque([AxisCommand(throttle=0.6 + fit["trim_bias"])] * latency_steps)
    altitude_errors = []
    for sequence in range(round(duration_s / 0.05)):
        pending.append(controller.update(plant.telemetry(sequence), target, dt=0.05))
        plant.step(pending.popleft(), 0.05)
        altitude_errors.append(plant.telemetry(sequence).altitude_ft - target.altitude_ft)
    return plant.telemetry(0), target, altitude_errors


# The cruise law before learned trim and damping, for comparison.
PREVIOUS_CRUISE = replace(
    ControllerConfig(),
    throttle_speed_gain=0.012,
    throttle_speed_integral_gain=0.0,
    pitch_rate_damping=0.0,
    vertical_speed_integral_gain=0.0,
)


def telemetry(
    *,
    heading_deg: float = 0,
    bank_deg: float = 0,
    pitch_deg: float = 0,
    roll_rate_dps: float = 0,
    altitude_ft: float = 15_000,
    vertical_speed_fpm: float = 0,
    agl_m: float = 3000,
) -> Telemetry:
    vertical_speed_mps = vertical_speed_fpm * 0.3048 / 60.0
    return Telemetry(
        sequence=1,
        model_time=1,
        aircraft="F-16C_50",
        position_m=Vec3(0, altitude_ft * 0.3048, 0),
        velocity_mps=Vec3(154.3, vertical_speed_mps, 0),
        angular_velocity_rps=Vec3(math.radians(roll_rate_dps), 0, 0),
        heading_rad=math.radians(heading_deg),
        pitch_rad=math.radians(pitch_deg),
        bank_rad=math.radians(bank_deg),
        ias_mps=154.3,
        tas_mps=154.3,
        vertical_speed_mps=vertical_speed_mps,
        agl_m=agl_m,
    )


class ControlTests(unittest.TestCase):
    def test_heading_wrap_uses_short_turn(self) -> None:
        controller = FlightController()
        command = controller.update(
            telemetry(heading_deg=1),
            FlightDirective(heading_deg=359, altitude_ft=15000, airspeed_kts=300),
            dt=0.05,
        )
        self.assertLess(command.roll, 0)

    def test_excessive_bank_forces_wings_level(self) -> None:
        guarded = SafetyGate().guard_axes(
            telemetry(bank_deg=60),
            AxisCommand(roll=0.5, throttle=0.6),
        )
        self.assertLessEqual(guarded.roll, -0.75)

    def test_live_turn_command_is_gentle_and_rate_damped(self) -> None:
        config = ControllerConfig()
        controller = FlightController(config=config)
        target = FlightDirective(heading_deg=90, altitude_ft=15000, airspeed_kts=300)
        command = AxisCommand()
        for _ in range(20):
            command = controller.update(telemetry(), target, dt=0.05)
        self.assertLessEqual(abs(command.roll), config.max_roll_command)

        controller.reset()
        for _ in range(20):
            calm_command = controller.update(telemetry(), target, dt=0.05)
        controller.reset()
        for _ in range(20):
            rolling_command = controller.update(
                telemetry(roll_rate_dps=20),
                target,
                dt=0.05,
            )
        self.assertLess(rolling_command.roll, calm_command.roll)

    def test_target_bounds_reject_unsafe_directive(self) -> None:
        with self.assertRaises(SafetyViolation):
            SafetyGate().validate_directive(
                FlightDirective(heading_deg=0, altitude_ft=100, airspeed_kts=300)
            )

    def test_altitude_loop_uses_flight_path_not_gear_down_pitch_attitude(self) -> None:
        """A nose-up, level F-16 must still climb when it is below target."""

        controller = FlightController()
        sample = telemetry(
            pitch_deg=6.4,
            altitude_ft=15_000,
            vertical_speed_fpm=42.0,
        )
        target = FlightDirective(heading_deg=0, altitude_ft=15_300, airspeed_kts=300)
        command = AxisCommand()
        for _ in range(20):
            command = controller.update(sample, target, dt=0.05)

        self.assertGreater(command.pitch, 0.08)

    def test_offline_controller_converges(self) -> None:
        target = FlightDirective(heading_deg=90, altitude_ft=15000, airspeed_kts=300)
        trace = simulate(target, duration_s=180)
        final = trace[-1]
        heading_error = abs((final.heading_deg - 90 + 180) % 360 - 180)
        maximum_bank = max(abs(math.degrees(sample.bank_rad or 0.0)) for sample in trace)
        self.assertLess(heading_error, 8)
        self.assertLessEqual(maximum_bank, 18)
        self.assertLess(abs(final.altitude_ft - 15000), 600)
        self.assertLess(abs(final.ias_kts - 300), 25)

    def test_speed_integrator_learns_the_throttle_this_jet_needs(self) -> None:
        """A wrong fixed trim must not become a steady airspeed error."""

        final, target, _ = fly_identified(PREVIOUS_CRUISE)
        self.assertGreater(final.ias_kts - target.airspeed_kts, 25)

        final, target, altitude_errors = fly_identified(ControllerConfig())
        self.assertLess(abs(final.ias_kts - target.airspeed_kts), 1.0)
        self.assertLess(max(abs(error) for error in altitude_errors), 100)

    def test_pitch_damping_stops_heavy_jet_level_off_porpoising(self) -> None:
        """With 0.1 s command latency the undamped law overshot and porpoised."""

        _, _, previous = fly_identified(
            PREVIOUS_CRUISE, V11_FIT, climb_ft=1500, duration_s=180, latency_steps=2
        )
        self.assertGreater(max(previous[200:]), 80)

        _, _, current = fly_identified(
            ControllerConfig(), V11_FIT, climb_ft=1500, duration_s=180, latency_steps=2
        )
        self.assertLess(max(current[200:]), 20)
        self.assertLess(abs(current[-1]), 15)

    def test_vertical_integrator_trims_out_sustained_turn_sag(self) -> None:
        """A 180-degree turn at 15 degrees bank is still turning at 150 s."""

        _, _, previous = fly_identified(PREVIOUS_CRUISE, heading_deg=180)
        self.assertGreater(abs(previous[-1]), 35)

        _, _, current = fly_identified(ControllerConfig(), heading_deg=180)
        # The slow outer altitude loop still settles over tens of seconds;
        # the whole turn stays within 10 ft of target in the identified plant.
        self.assertLess(max(abs(error) for error in current), 15)

    def test_vertical_integrator_holds_still_outside_its_zone(self) -> None:
        controller = FlightController()
        target = FlightDirective(heading_deg=0, altitude_ft=16000, airspeed_kts=300)
        for _ in range(200):
            controller.update(telemetry(), target, dt=0.05)
        self.assertEqual(controller._vertical_pid.integral, 0.0)

    def test_speed_integrator_resets_with_the_controller(self) -> None:
        controller = FlightController()
        slow = telemetry()
        # 10 kt slow stays below full throttle, so anti-windup lets it integrate.
        target = FlightDirective(heading_deg=0, altitude_ft=15000, airspeed_kts=310)
        for _ in range(200):
            controller.update(slow, target, dt=0.05)
        self.assertGreater(controller._speed_pid.integral, 0.0)
        controller.reset()
        self.assertEqual(controller._speed_pid.integral, 0.0)

    def test_speed_integrator_does_not_wind_up_at_full_throttle(self) -> None:
        controller = FlightController()
        target = FlightDirective(heading_deg=0, altitude_ft=15000, airspeed_kts=450)
        for _ in range(400):
            controller.update(telemetry(), target, dt=0.05)
        self.assertEqual(controller._speed_pid.integral, 0.0)


if __name__ == "__main__":
    unittest.main()
