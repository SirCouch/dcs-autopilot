"""Independent control-law tests; these cannot qualify a live DCS aircraft."""
from __future__ import annotations

import itertools
import unittest

from dcs_ai_pilot.models import AxisCommand
from dcs_ai_pilot.refueling import norm, sub
from dcs_ai_pilot.refueling_control import RefuelingConfig, RefuelingController
from dcs_ai_pilot.refueling_loop import assess
from dcs_ai_pilot.refueling_simulator import RefuelingPlant, run_scenario


class RefuelingResponseTests(unittest.TestCase):
    def test_releasing_rate_command_stops_rotation_but_does_not_arrest_climb(self):
        plant = RefuelingPlant(pitch_model="rate", pitch_response_s=.25)
        for _ in range(40):
            plant.step(AxisCommand(pitch=.1, throttle=.6), .05)
        pitched = plant.telemetry(0).pitch_rad
        for _ in range(140):
            plant.step(AxisCommand(throttle=.6), .05)
        self.assertGreaterEqual(plant.telemetry(0).pitch_rad, pitched)
        self.assertLess(abs(plant.pitch_rate), 1e-6)
        self.assertGreater(plant.vertical_speed, 4)

    def test_control_holds_through_transfer_turn_and_separation_in_rate_models(self):
        # The previous .045 velocity gain fails 8/16 of these cases. No station
        # target, controller gain or demanded velocity is fed into plant physics.
        for bank, heading, deadband, gain in itertools.product(
            (-20, 20), (0, 179), (0, .03), (6, 12)
        ):
            with self.subTest(bank=bank, heading=heading, deadband=deadband, gain=gain):
                result = run_scenario(
                    pitch_model="rate", pitch_response_s=.5, thrust_response_s=1.5,
                    tanker_speed_mps=210, ias_ratio=.66, trim_bias=-.16,
                    turn_bank_deg=bank, heading_deg=heading, wind_mps=8,
                    pitch_rate_gain_dps=gain, negative_pitch_effectiveness=.35,
                    pitch_deadband=deadband, flight_path_response_s=2,
                    initial_vertical_offset_m=-.8, initial_lateral_m=2, duration_s=300)
                self.assertTrue(assess(result)["passed"], result)
                self.assertGreater(result["contact_duration_s"], 80)
                self.assertLess(result["max_contact_error_m"], 3.5)

    def test_untrimmed_rate_startup_acquires_station_without_advancing_to_contact(self):
        for gain, lag in itertools.product((6, 12), (1, 2)):
            with self.subTest(gain=gain, lag=lag):
                plant = RefuelingPlant(
                    pitch_model="rate", pitch_rate_gain_dps=gain,
                    negative_pitch_effectiveness=.35, pitch_deadband=.03,
                    flight_path_response_s=lag, pitch_response_s=.5, thrust_response_s=1.5,
                    tanker_speed_mps=210, ias_ratio=.66, trim_bias=-.16,
                    initial_forward_offset_m=-10, initial_lateral_m=-1.9,
                    initial_speed_error_mps=-.4, initial_vertical_speed_mps=-5.1,
                    initial_pitch_deg=.9, initial_forward_acceleration_mps2=2.7)
                controller = RefuelingController(RefuelingConfig(precontact_only=True))
                for sequence in range(2400):
                    guidance = controller.update(plant.telemetry(sequence),
                                                 plant.observation(sequence), dt=.05)
                    self.assertIn(guidance.stage, {"STABILIZE", "WAIT_CLEARANCE"})
                    self.assertLessEqual(abs(guidance.command.pitch), .18)
                    plant.step(guidance.command, .05)
                self.assertEqual(controller.stage, "WAIT_CLEARANCE")
                self.assertLess(norm(sub(guidance.relative.position_m,
                                         controller.config.precontact_m)), 2)
                self.assertLess(norm(guidance.relative.velocity_mps), .4)
                self.assertFalse(plant.contact)

    def test_response_models_reject_nonfinite_and_out_of_range_parameters(self):
        for kwargs in (
            {"pitch_model": "auto"}, {"pitch_rate_gain_dps": float("nan")},
            {"negative_pitch_effectiveness": 0}, {"pitch_deadband": True},
            {"flight_path_response_s": 0}, {"initial_pitch_deg": float("inf")},
            {"tanker_speed_mps": 0}, {"ias_ratio": 2},
        ):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                RefuelingPlant(**kwargs)

    def test_thrust_trim_mismatch_does_not_leave_receiver_stuck_forward_of_station(self):
        # V6 needed about .317 throttle at near-zero closure. A +/-0.2
        # correction around .6 cannot reach that trim at the requested station.
        # Exercise both pitch hypotheses and a high-thrust-demand receiver too.
        for model, bias in itertools.product(("acceleration", "rate"), (-.32, -.29, .20)):
            with self.subTest(model=model, bias=bias):
                plant = RefuelingPlant(
                    pitch_model=model, pitch_rate_gain_dps=12,
                    negative_pitch_effectiveness=.35, pitch_deadband=.03,
                    pitch_response_s=.5, flight_path_response_s=2, thrust_response_s=1.5,
                    trim_bias=bias, tanker_speed_mps=210, ias_ratio=.66,
                    initial_forward_offset_m=-10, initial_vertical_offset_m=-.5)
                controller = RefuelingController(RefuelingConfig(precontact_only=True))
                previous_throttle = .6
                for sequence in range(1600):
                    g = controller.update(plant.telemetry(sequence),
                                          plant.observation(sequence), dt=.05)
                    self.assertIn(g.stage, {"STABILIZE", "WAIT_CLEARANCE"})
                    self.assertGreaterEqual(g.command.throttle, .15)
                    self.assertLessEqual(g.command.throttle, .85)
                    self.assertGreaterEqual(g.command.throttle-previous_throttle, -.025-1e-9)
                    self.assertLessEqual(g.command.throttle-previous_throttle, .0075+1e-9)
                    previous_throttle = g.command.throttle
                    plant.step(g.command, .05)
                self.assertEqual(controller.stage, "WAIT_CLEARANCE")
                self.assertLess(norm(sub(g.relative.position_m, controller.config.precontact_m)), 1)
                self.assertLess(norm(g.relative.velocity_mps), .1)
                self.assertFalse(plant.contact)
