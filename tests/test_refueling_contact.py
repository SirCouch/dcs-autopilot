from __future__ import annotations

import json
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from test_refueling_session import packets

from dcs_ai_pilot.models import AxisCommand, Vec3
from dcs_ai_pilot.refueling import norm, relative_state, sub
from dcs_ai_pilot.refueling_calibration import (
    CALIBRATION_SCHEMA,
    calibrate_contact,
    load_contact_calibration,
    write_calibration,
)
from dcs_ai_pilot.refueling_control import RefuelingConfig, RefuelingController
from dcs_ai_pilot.refueling_simulator import RefuelingPlant, run_scenario


def drive_to_closure(predicate, *, config=None, limit_s=200.0):
    """Fly the independent plant until CLOSURE satisfies ``predicate``."""
    plant, controller = RefuelingPlant(), RefuelingController(config)
    sequence = 0
    while plant.time < limit_s:
        sequence += 1
        obs = plant.observation(sequence)
        guidance = controller.update(plant.telemetry(sequence), obs, dt=.05)
        if guidance.stage == "CLOSURE" and predicate(guidance.relative.position_m):
            return plant, controller, sequence
        plant.step(guidance.command, .05)
    raise AssertionError("closure condition was never reached")


class ContactAcquisitionTests(unittest.TestCase):
    def test_contact_within_acceptance_holds_where_the_boom_connected(self):
        contact = RefuelingConfig().contact_m
        plant, controller, sequence = drive_to_closure(
            lambda p: 2.0 < norm(sub(p, contact)) < 3.0)
        sequence += 1
        plant.step(controller.last_guidance.command, .05)
        guidance = controller.update(plant.telemetry(sequence), replace(
            plant.observation(sequence), contact=True), dt=.05)
        self.assertEqual(guidance.stage, "CONTACT")
        observed = guidance.relative.position_m
        self.assertGreater(norm(sub(observed, contact)), 1.5)
        # The hold target is the observed connection, not the synthetic station.
        self.assertLess(norm(sub(guidance.target_m, observed)), 1e-9)
        self.assertFalse(guidance.disconnect_requested)

    def test_contact_far_from_expected_station_is_a_controlled_disconnect(self):
        contact = RefuelingConfig().contact_m
        plant, controller, sequence = drive_to_closure(
            lambda p: norm(sub(p, contact)) > 20)
        sequence += 1
        plant.step(controller.last_guidance.command, .05)
        guidance = controller.update(plant.telemetry(sequence), replace(
            plant.observation(sequence), contact=True), dt=.05)
        # Staying armed keeps a controlled separation; Lua closes AIR REFUEL.
        self.assertEqual(guidance.stage, "BREAKAWAY")
        self.assertTrue(guidance.disconnect_requested)
        self.assertIn("outside the expected station", guidance.reason)

    def test_contact_before_cleared_closure_still_faults(self):
        plant, controller = RefuelingPlant(), RefuelingController()
        controller.update(plant.telemetry(1), plant.observation(1), dt=.05)
        plant.step(controller.last_guidance.command, .05)
        with self.assertRaisesRegex(ValueError, "before cleared closure"):
            controller.update(plant.telemetry(2), replace(plant.observation(2), contact=True),
                              dt=.05)
        self.assertEqual(controller.stage, "FAULT")

    def test_moderately_miscalibrated_boom_completes_the_full_sequence(self):
        result = run_scenario(boom_contact_m=(-27, -8.6, .6), boom_capture_radius_m=2.5,
                              turn_bank_deg=15, duration_s=300)
        stages = [row["stage"] for row in result["stages"]]
        self.assertEqual(stages, ["STABILIZE", "WAIT_CLEARANCE", "CLOSURE", "CONTACT",
                                  "TRANSFER", "DISCONNECT", "SEPARATE", "COMPLETE"])
        self.assertGreaterEqual(result["fuel_fraction"], .85)

    def test_unreachable_boom_separates_after_bounded_wait_without_contact(self):
        result = run_scenario(boom_contact_m=(-21, -8, 0), duration_s=300)
        stages = [row["stage"] for row in result["stages"]]
        self.assertEqual(stages, ["STABILIZE", "WAIT_CLEARANCE", "CLOSURE", "BREAKAWAY",
                                  "COMPLETE"])
        breakaway = next(row for row in result["stages"] if row["stage"] == "BREAKAWAY")
        self.assertIn("calibrate contact_m", breakaway["reason"])
        closure = next(row for row in result["stages"] if row["stage"] == "CLOSURE")
        # Well inside the 120 s clearance window: the trial budget is preserved.
        self.assertLess(breakaway["time_s"]-closure["time_s"], 90)
        self.assertEqual(result["fuel_fraction"], .6)

    def test_relative_fuel_target_shortens_a_first_contact_trial(self):
        full = run_scenario()
        short = run_scenario(config=RefuelingConfig(target_fuel_gain=.05))
        self.assertEqual(short["final_stage"], "COMPLETE")
        self.assertTrue(short["fuel_transfer_observed"])
        self.assertGreaterEqual(short["fuel_fraction"], .65)
        self.assertLess(short["fuel_fraction"], .7)
        self.assertLess(short["time_s"], full["time_s"]-40)

    def test_decimated_paired_frames_within_command_lifetime_do_not_fault(self):
        # First live contact trial: processed paired frames 52.465 -> 52.689 s
        # (0.224 s) while both were fresh; the 0.2 s limit faulted the trial.
        plant, controller = RefuelingPlant(), RefuelingController()
        sequence = 0

        def advance(seconds: float) -> None:
            for _ in range(round(seconds/.004)):
                plant.step(controller.last_guidance.command, .004)

        for _ in range(40):
            sequence += 1
            controller.update(plant.telemetry(sequence), plant.observation(sequence), dt=.05)
            advance(.05)
        advance(.174)
        sequence += 1
        guidance = controller.update(plant.telemetry(sequence), plant.observation(sequence),
                                     dt=.224)
        self.assertIn(guidance.stage, {"STABILIZE", "WAIT_CLEARANCE"})
        # Fifth full-refuel attempt: 0.304 s between processed frames.
        advance(.304)
        sequence += 1
        guidance = controller.update(plant.telemetry(sequence), plant.observation(sequence),
                                     dt=.304)
        self.assertIn(guidance.stage, {"STABILIZE", "WAIT_CLEARANCE"})
        advance(.55)
        sequence += 1
        with self.assertRaisesRegex(ValueError, "control interval"):
            controller.update(plant.telemetry(sequence), plant.observation(sequence), dt=.55)

    def test_stick_dead_zone_no_longer_stalls_closure(self):
        # Third live trial: inside the F-16's ~0.04 stick dead zone a
        # proportional-only pitch law parked 1.6 m low and closure froze.
        plant = {"pitch_model": "rate", "pitch_rate_gain_dps": 9.72, "pitch_response_s": .52,
                 "flight_path_response_s": 1.77, "trim_alpha_deg": 4.4,
                 "negative_pitch_effectiveness": .45, "pitch_deadband": .045,
                 "thrust_effectiveness": .234, "trim_bias": -.278, "thrust_response_s": .61,
                 "tanker_speed_mps": 209.4, "ias_ratio": .66}
        contact = Vec3(-23.66, -8.2, 0.0)
        boom = (contact.x, contact.y, contact.z)
        frozen = run_scenario(config=RefuelingConfig(contact_m=contact, target_fuel_gain=.05,
                                                     pitch_integral_gain=0.0),
                              boom_contact_m=boom, duration_s=420, **plant)
        self.assertIsNone(frozen["contact_time_s"])
        fixed = run_scenario(config=RefuelingConfig(contact_m=contact, target_fuel_gain=.05),
                             boom_contact_m=boom, duration_s=420, **plant)
        stages = [row["stage"] for row in fixed["stages"]]
        self.assertEqual(stages, ["STABILIZE", "WAIT_CLEARANCE", "CLOSURE", "CONTACT",
                                  "TRANSFER", "DISCONNECT", "SEPARATE", "COMPLETE"])
        self.assertLess(fixed["time_s"], 240)

    def test_heavy_three_tank_jet_with_latency_completes_the_sequence(self):
        # Fit from the first full-refuel attempt (three external tanks): slower
        # pitch and thrust response. With ~0.2 s live control latency the old
        # gains oscillated at precontact and in separation.
        heavy = {"pitch_model": "rate", "pitch_rate_gain_dps": 7.674, "pitch_response_s": .795,
                 "flight_path_response_s": 2.425, "trim_alpha_deg": 5.847,
                 "negative_pitch_effectiveness": .701, "pitch_deadband": .03,
                 "thrust_effectiveness": .202, "trim_bias": -.119, "thrust_response_s": 1.875,
                 "tanker_speed_mps": 209.4, "ias_ratio": .66}
        contact = Vec3(-23.66, -8.2, 0.0)
        boom = (contact.x, contact.y, contact.z)
        expected = ["STABILIZE", "WAIT_CLEARANCE", "CLOSURE", "CONTACT", "TRANSFER",
                    "DISCONNECT", "SEPARATE", "COMPLETE"]
        for delay in (.15, .25):
            with self.subTest(delay=delay):
                result = run_scenario(
                    config=RefuelingConfig(contact_m=contact, target_fuel_gain=.05,
                                           throttle_trim=.48),
                    boom_contact_m=boom, duration_s=420, command_delay_s=delay, **heavy)
                self.assertEqual([row["stage"] for row in result["stages"]], expected)
        old = run_scenario(
            config=RefuelingConfig(contact_m=contact, target_fuel_gain=.05, throttle_trim=.48,
                                   throttle_proportional_gain=.08, vertical_position_gain=.4,
                                   separation_vertical_gain=.4, separation_vertical_speed_mps=2),
            boom_contact_m=boom, duration_s=420, command_delay_s=.2, **heavy)
        self.assertNotEqual(old["final_stage"], "COMPLETE")

    def test_new_configuration_fields_are_bounded(self):
        for field, value in (("contact_acceptance_m", .5), ("contact_acceptance_m", 9),
                             ("contact_wait_s", 4), ("target_fuel_gain", 0),
                             ("target_fuel_gain", True), ("pitch_velocity_gain", .2),
                             ("throttle_proportional_gain", .01),
                             ("throttle_integral_gain", float("nan")),
                             ("pitch_integral_gain", .06), ("pitch_integral_limit", -.01),
                             ("vertical_position_gain", .05), ("separation_vertical_gain", .7),
                             ("separation_vertical_speed_mps", 3)):
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                RefuelingConfig(**{field: value})
        defaults = RefuelingConfig()
        # Throttle P .12 and vertical position gain .25 were chosen against the
        # identified clean and three-tank plants with 0.15-0.25 s latency.
        self.assertEqual((defaults.pitch_velocity_gain, defaults.throttle_proportional_gain,
                          defaults.throttle_integral_gain, defaults.vertical_position_gain),
                         (.088, .12, .008, .25))
        self.assertIsNone(defaults.target_fuel_gain)


def contact_capture(boom: Vec3, *, steps=100, tanker_unit=None, jitter=0.0) -> list[str]:
    """Paired native frames of a receiver steadily connected at ``boom``."""
    plant = RefuelingPlant(initial_forward_offset_m=boom.x+65,
                           initial_vertical_offset_m=boom.y+12, initial_lateral_m=boom.z,
                           boom_contact_m=boom, boom_limit_m=6)
    plant.contact = True
    lines = []
    for sequence in range(1, steps+1):
        if jitter:
            # Alternate between the boom point and a vertically displaced one;
            # within the plant's boom limit so contact itself persists.
            plant.position = Vec3(plant.position.x,
                                  plant.position.y + (jitter if sequence % 2 else -jitter),
                                  plant.position.z)
        plant.step(AxisCommand(throttle=.6), .05)
        _, _, line = packets(plant, sequence, ready=True)
        if tanker_unit is not None:
            line = line.replace('"Texaco-1"', json.dumps(tanker_unit))
        lines.append(line.rstrip("\n"))
    return lines


class ContactCalibrationTests(unittest.TestCase):
    def test_steady_contact_yields_accepted_median_offset(self):
        boom = Vec3(-31.5, -9.5, .4)
        result = calibrate_contact(contact_capture(boom), tanker_id="Texaco-1")
        self.assertTrue(result["accepted"], result["reasons"])
        self.assertEqual(result["schema"], CALIBRATION_SCHEMA)
        measured = Vec3(**result["contact_m"])
        self.assertLess(norm(sub(measured, boom)), .3)
        self.assertGreaterEqual(result["steady_samples"], 40)

    def test_insufficient_inconsistent_or_implausible_contact_is_rejected(self):
        cases = {
            "steady contact samples": contact_capture(Vec3(-31.5, -9.5, .4), steps=20),
            "outside": contact_capture(Vec3(-50, -9.5, .4)),
            "spread": contact_capture(Vec3(-31.5, -9.5, .4), jitter=4.0),
            "KC-135": contact_capture(Vec3(-31.5, -9.5, .4), tanker_unit="Other"),
        }
        for reason, lines in cases.items():
            with self.subTest(reason=reason):
                result = calibrate_contact(lines, tanker_id="Texaco-1")
                self.assertFalse(result["accepted"])
                self.assertTrue(any(reason in text for text in result["reasons"]),
                                result["reasons"])

    def test_capture_without_contact_never_calibrates(self):
        plant = RefuelingPlant()
        lines = []
        for sequence in range(1, 120):
            plant.step(AxisCommand(throttle=.6), .05)
            lines.append(packets(plant, sequence)[2].rstrip("\n"))
        result = calibrate_contact(lines, tanker_id="Texaco-1")
        self.assertFalse(result["accepted"])
        self.assertIsNone(result["contact_m"])

    def test_calibration_file_round_trip_and_rejections(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root/"dcs.log"
            source.write_text("\n".join(contact_capture(Vec3(-31.5, -9.5, .4))) + "\n")
            output = root/"calibration.json"
            written = write_calibration(source, output, tanker_id="Texaco-1")
            self.assertTrue(written["accepted"])
            contact, provenance = load_contact_calibration(output, tanker_id="Texaco-1")
            self.assertLess(norm(sub(contact, Vec3(-31.5, -9.5, .4))), .3)
            self.assertEqual(len(provenance["sha256"]), 64)
            config = RefuelingConfig(contact_m=contact)
            self.assertEqual(config.contact_m, contact)
            with self.assertRaises(FileExistsError):
                write_calibration(source, output, tanker_id="Texaco-1")
            with self.assertRaisesRegex(ValueError, "different tanker"):
                load_contact_calibration(output, tanker_id="Shell-1")
            record = json.loads(output.read_text())
            for mutate, message in (
                (lambda r: r.update(accepted=False), "not accepted"),
                (lambda r: r.update(schema="other"), "schema"),
                (lambda r: r["contact_m"].update(x=-60.0), "plausible"),
            ):
                altered = json.loads(json.dumps(record))
                mutate(altered)
                path = root/f"bad-{message}.json"
                path.write_text(json.dumps(altered))
                with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                    load_contact_calibration(path, tanker_id="Texaco-1")

    def test_relative_geometry_matches_the_capture_recomputation(self):
        boom = Vec3(-31.5, -9.5, .4)
        plant = RefuelingPlant(initial_forward_offset_m=boom.x+65,
                               initial_vertical_offset_m=boom.y+12, initial_lateral_m=boom.z)
        state = relative_state(plant.telemetry(1), plant.tanker())
        self.assertLess(norm(sub(state.position_m, boom)), 1e-6)


if __name__ == "__main__":
    unittest.main()
