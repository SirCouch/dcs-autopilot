from __future__ import annotations

import json
import math
import shutil
import subprocess
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from dcs_ai_pilot.models import AxisCommand, Vec3
from dcs_ai_pilot.refueling import (
    add,
    cross,
    encode_refueling,
    encode_refueling_command,
    norm,
    parse_refueling,
    relative_state,
    sub,
)
from dcs_ai_pilot.refueling_control import RefuelingConfig, RefuelingController
from dcs_ai_pilot.refueling_shadow import analyze_capture, install_refueling_hook
from dcs_ai_pilot.refueling_simulator import RefuelingPlant, run_scenario


class RefuelingTurnRefinementTests(unittest.TestCase):
    def test_delayed_startup_response_is_arrested_without_breakaway(self):
        # Approximate the measured V4 start's closure/sink, but deliberately
        # sweep independent lag models. This is not a fitted DCS digital twin.
        for lag in (.5, 1, 1.5, 2, 3):
            with self.subTest(lag=lag):
                plant = RefuelingPlant(
                    initial_forward_offset_m=-3.7, initial_vertical_offset_m=5.6,
                    initial_lateral_m=-1.8, initial_speed_error_mps=5.55,
                    initial_vertical_speed_mps=-5.5,
                    initial_forward_acceleration_mps2=3.5,
                    initial_vertical_acceleration_mps2=-2.5,
                    pitch_response_s=lag, thrust_response_s=lag)
                controller = RefuelingController(RefuelingConfig(precontact_only=True))
                stages = set()
                previous = AxisCommand(throttle=.6)
                for sequence in range(1200):
                    guidance = controller.update(plant.telemetry(sequence),
                                                 plant.observation(sequence), dt=.05)
                    stages.add(guidance.stage)
                    self.assertGreaterEqual(guidance.command.throttle-previous.throttle,
                                            -.5*.05-1e-9)
                    self.assertLessEqual(guidance.command.throttle-previous.throttle,
                                         .15*.05+1e-9)
                    previous = guidance.command
                    plant.step(guidance.command, .05)
                self.assertEqual(controller.stage, "WAIT_CLEARANCE")
                self.assertNotIn("BREAKAWAY", stages)
                self.assertNotIn("CLOSURE", stages)
                self.assertLess(norm(sub(guidance.relative.position_m,
                                         controller.config.precontact_m)), .5)
                self.assertLess(norm(guidance.relative.velocity_mps), .4)

    def test_tanker_motion_trial_limit_is_explicit_bounded_and_faults_stay_latched(self):
        plant = RefuelingPlant()
        plant.tanker_omega = Vec3(.036, 0, 0)
        with self.assertRaisesRegex(ValueError, "angular rate"):
            RefuelingController().update(plant.telemetry(1), plant.observation(1), dt=.05)
        config = RefuelingConfig(max_tanker_angular_rate_rps=.040)
        controller = RefuelingController(config)
        controller.update(plant.telemetry(1), plant.observation(1), dt=.05)
        plant.time, plant.tanker_omega = .05, Vec3(.04001, 0, 0)
        with self.assertRaisesRegex(ValueError, "angular rate"):
            controller.update(plant.telemetry(2), plant.observation(2), dt=.05)
        plant.time, plant.tanker_omega = .10, Vec3(0, 0, 0)
        with self.assertRaisesRegex(ValueError, "latched"):
            controller.update(plant.telemetry(3), plant.observation(3), dt=.05)
        for rate in (0, True, .041, float("nan")):
            with self.subTest(rate=rate), self.assertRaises(ValueError):
                RefuelingConfig(max_tanker_angular_rate_rps=rate)
        self.assertEqual(RefuelingConfig().max_tanker_angular_rate_rps, .035)

    def test_faster_tanker_rolls_preserve_transfer_with_uncertain_receiver_response(self):
        for heading in (0, 90, 179, 270):
            for bank in (-20, 20):
                for effectiveness in (.85, 1.15):
                    with self.subTest(heading=heading, bank=bank, effectiveness=effectiveness):
                        result = run_scenario(
                            heading_deg=heading, turn_bank_deg=bank, wind_mps=8,
                            tanker_roll_rate_dps=1.8, roll_effectiveness=effectiveness,
                            config=RefuelingConfig(max_tanker_angular_rate_rps=.040))
                        self.assertEqual(result["final_stage"], "COMPLETE", result)
                        self.assertGreaterEqual(result["fuel_fraction"], .85)
                        self.assertTrue(result["fuel_transfer_observed"])
                        self.assertLess(result["max_contact_error_m"], 3.0)
                        self.assertNotIn("BREAKAWAY", [s["stage"] for s in result["stages"]])


class RefuelingProtocolTests(unittest.TestCase):
    def test_disconnect_command_retains_expiry_and_shadow_guards(self):
        args = dict(session_id="abcd", sequence=1, model_time=10,
                    expires_model_time=10.25, disconnect=True)
        packet = encode_refueling_command(AxisCommand(throttle=0.6), armed=True, **args)
        self.assertEqual(packet, b"DCSAI/3|abcd|1|10.250000|1|0.000000|0.000000|"
                                 b"0.000000|0.600000|-1|0|1")
        shadow = encode_refueling_command(AxisCommand(), armed=False, **args)
        self.assertTrue(shadow.endswith(b"|0"))
        for expiry in (10, 10.251, float("nan")):
            with self.subTest(expiry=expiry), self.assertRaises(ValueError):
                encode_refueling_command(AxisCommand(), armed=True,
                                         **{**args, "expires_model_time": expiry})
        for command in (AxisCommand(gear_down=True), AxisCommand(wheel_brake=True)):
            with self.assertRaises(ValueError):
                encode_refueling_command(command, armed=True, **args)
        with self.assertRaises(ValueError):
            encode_refueling_command(AxisCommand(), armed=True, **{**args, "disconnect": 1})

    def test_round_trip_and_reject_malformed_contract(self):
        observation = RefuelingPlant().observation(1)
        packet = encode_refueling(observation)
        self.assertEqual(parse_refueling(packet), observation)
        for key, value in (
            ("sequence", True),
            ("model_time", float("nan")),
            ("fuel_fraction", -0.2),
            ("offline", 1),
            ("source", ""),
            ("clearance", "probably"),
            ("clearance_time", 999),
            ("door_open", "yes"),
            ("contact", 1),
        ):
            data = json.loads(packet)
            data[key] = value
            with self.subTest(field=key), self.assertRaises(ValueError):
                parse_refueling(json.dumps(data))
        with self.assertRaisesRegex(ValueError, "duplicate"):
            parse_refueling(packet[:-1] + b',"sequence":1}')
        with self.assertRaises(ValueError):
            parse_refueling(b"x" * 16_385)
        with self.assertRaises(ValueError):
            parse_refueling(b"\xff")

    def test_reflected_or_distorted_frames_rejected(self):
        plant = RefuelingPlant()
        obs = plant.observation(1)
        for right in (Vec3(0, 0, -1), Vec3(0, 0, 2), Vec3(0, 1, 0)):
            with self.subTest(right=right), self.assertRaises(ValueError):
                encode_refueling(replace(obs, tanker=replace(obs.tanker, right=right)))

    def test_rotating_frame_velocity_and_heading_invariance(self):
        for heading in (0, 90, 180, 270, 359):
            plant = RefuelingPlant(heading=math.radians(heading), north=-100000, east=500000)
            tanker = replace(plant.tanker(), angular_velocity_rps=Vec3(0, -0.02, 0))
            offset = tanker.to_world(Vec3(-60, -12, 2))
            own = replace(
                plant.telemetry(1),
                position_m=add(tanker.position_m, offset),
                velocity_mps=add(tanker.velocity_mps, cross(tanker.angular_velocity_rps, offset)),
            )
            result = relative_state(own, tanker)
            self.assertAlmostEqual(result.position_m.x, -60)
            self.assertAlmostEqual(result.position_m.y, -12)
            self.assertAlmostEqual(result.position_m.z, 2)
            self.assertAlmostEqual(result.velocity_mps.x, 0)
            self.assertAlmostEqual(result.velocity_mps.z, 0)


class RefuelingControlTests(unittest.TestCase):
    def test_full_sequence_tracks_turns_crosswind_and_map_transforms(self):
        # The report CLI expands this to 48 cases. Unit tests cover both turn signs
        # and a cardinal/wrap-around rotation with the independent plant.
        for heading, altitude, bank, wind in (
            (0, 3000, 0, 0),
            (90, 6000, 20, 8),
            (179, 3000, -20, 8),
            (270, 6000, 0, 8),
        ):
            with self.subTest(heading=heading, bank=bank):
                result = run_scenario(
                    heading_deg=heading,
                    altitude_m=altitude,
                    turn_bank_deg=bank,
                    wind_mps=wind,
                    trim_bias=0.015,
                    initial_lateral_m=2,
                )
                self.assertEqual(result["final_stage"], "COMPLETE", result)
                self.assertGreaterEqual(result["fuel_fraction"], 0.85)
                self.assertLess(result["max_contact_error_m"], 3.5)
                self.assertGreater(result["min_origin_distance_m"], 20)
                self.assertLess(result["max_receiver_bank_deg"], 30)
                stages = [row["stage"] for row in result["stages"]]
                # Clearance is issued only after the precontact hold, so the
                # hold is an emitted stage and closure follows the clearance.
                closure_at = next(row["time_s"] for row in result["stages"]
                                  if row["stage"] == "CLOSURE")
                self.assertGreaterEqual(closure_at, result["clearance_time_s"])
                self.assertEqual(
                    stages,
                    [
                        "STABILIZE",
                        "WAIT_CLEARANCE",
                        "CLOSURE",
                        "CONTACT",
                        "TRANSFER",
                        "DISCONNECT",
                        "SEPARATE",
                        "COMPLETE",
                    ],
                )

    def test_no_clearance_holds_precontact(self):
        result = run_scenario(clearance="unknown", duration_s=70)
        self.assertEqual(result["final_stage"], "WAIT_CLEARANCE")
        self.assertIsNone(result["contact_time_s"])
        self.assertGreater(result["min_origin_distance_m"], 60)

    def test_delayed_clearance_requires_restabilizing_after_drift(self):
        plant, controller = RefuelingPlant(), RefuelingController()
        sequence, dt = 0, 0.05
        while plant.time < 4:
            guidance = controller.update(plant.telemetry(sequence),
                                         plant.observation(sequence, clearance="unknown"), dt=dt)
            plant.step(guidance.command, dt)
            sequence += 1
        self.assertEqual(controller.stage, "WAIT_CLEARANCE")
        plant.position = add(plant.position, Vec3(0, 0, 5))
        cleared_at = plant.time
        guidance = controller.update(plant.telemetry(sequence), plant.observation(sequence), dt=dt)
        self.assertEqual(guidance.stage, "STABILIZE")
        while plant.time < 40 and guidance.stage != "CLOSURE":
            plant.step(guidance.command, dt)
            sequence += 1
            guidance = controller.update(plant.telemetry(sequence),
                                         plant.observation(sequence), dt=dt)
        self.assertEqual(guidance.stage, "CLOSURE")
        self.assertGreater(plant.time - cleared_at, controller.config.stable_dwell_s)
        self.assertLess(abs(guidance.relative.position_m.z), 2)

    def test_unconfirmed_disconnect_faults_without_claiming_separation(self):
        result = run_scenario(fault="disconnect_failure")
        self.assertEqual(result["final_stage"], "FAULT")
        self.assertEqual(result["fault"], "requested disconnect was not observed")
        self.assertNotIn("SEPARATE", [row["stage"] for row in result["stages"]])

    def test_measured_fuel_jitter_cannot_claim_transfer_or_reaching_target(self):
        plant = RefuelingPlant()
        controller = RefuelingController(RefuelingConfig(target_fuel_fraction=.6002))
        stages, reasons, raw_peak = set(), set(), 0.0
        for seq in range(2200):
            observation = plant.observation(seq)
            # The V4 no-contact recording contained positive steps of 0.000441.
            # Here the sensor crosses the requested target while the separate
            # plant delivers no fuel. That must still time out as absent flow.
            noisy = plant.fuel + .00045*math.sin(seq*1.9)
            raw_peak = max(raw_peak, noisy)
            observation = replace(observation, fuel_fraction=noisy)
            guidance = controller.update(plant.telemetry(seq), observation, dt=.05)
            stages.add(guidance.stage)
            reasons.add(guidance.reason)
            plant.step(guidance.command, .05, fuel_flow=False,
                       disconnect_requested=guidance.disconnect_requested)
            if guidance.stage == "COMPLETE":
                break
        self.assertGreater(raw_peak, controller.config.target_fuel_fraction)
        self.assertFalse(controller.fuel_transfer_observed)
        self.assertNotIn("TRANSFER", stages)
        self.assertIn("contact without continuing fuel transfer", reasons)
        self.assertNotIn("requested fuel quantity reached", reasons)
        self.assertAlmostEqual(plant.fuel, .6)
        self.assertEqual(controller.stage, "COMPLETE")

    def test_real_flow_with_jitter_is_confirmed_over_time_and_then_completes(self):
        plant = RefuelingPlant()
        controller = RefuelingController(RefuelingConfig(target_fuel_fraction=.62))
        first_contact, first_transfer = None, None
        for seq in range(2500):
            observation = replace(plant.observation(seq),
                                  fuel_fraction=plant.fuel+.00045*math.sin(seq*1.9))
            guidance = controller.update(plant.telemetry(seq), observation, dt=.05)
            if guidance.stage == "CONTACT" and first_contact is None:
                first_contact = plant.time
            if guidance.stage == "TRANSFER" and first_transfer is None:
                first_transfer = plant.time
            plant.step(guidance.command, .05, disconnect_requested=guidance.disconnect_requested)
            if guidance.stage == "COMPLETE":
                break
        self.assertTrue(controller.fuel_transfer_observed)
        self.assertGreaterEqual(first_transfer-first_contact, 2)
        self.assertGreaterEqual(plant.fuel, .62)
        self.assertEqual(controller.stage, "COMPLETE")

    def test_jet_arriving_above_an_absolute_target_fills_until_flow_stops(self):
        """External tanks put DCS fuel above 1.0; the 0.85 default must not end at once."""
        plant = RefuelingPlant()
        plant.fuel = .9
        controller = RefuelingController(RefuelingConfig())
        self.assertLess(controller.config.target_fuel_fraction, plant.fuel)
        reasons = []
        for seq in range(5000):
            guidance = controller.update(plant.telemetry(seq), plant.observation(seq), dt=.05)
            if not reasons or reasons[-1] != guidance.reason:
                reasons.append(guidance.reason)
            plant.step(guidance.command, .05, disconnect_requested=guidance.disconnect_requested)
            if guidance.stage == "COMPLETE":
                break
        self.assertTrue(controller.fuel_transfer_observed)
        self.assertNotIn("requested fuel quantity reached", reasons)
        self.assertIn("fuel transfer stopped (receiver full or tanker stopped)", reasons)
        self.assertGreaterEqual(plant.fuel, .999)
        self.assertEqual(controller.stage, "COMPLETE")

    def test_tanker_roll_in_trips_the_total_rate_limit_unless_roll_is_split_out(self):
        """A 25-degree orbit turns at 0.022 rad/s, but a 2 deg/s roll-in adds 0.035 rad/s."""
        default = run_scenario(turn_bank_deg=25, tanker_roll_rate_dps=2.0, duration_s=300)
        self.assertEqual(default["final_stage"], "FAULT")
        self.assertIn("tanker angular rate", default["fault"])

        split = replace(RefuelingConfig(), max_tanker_roll_rate_rps=.06)
        orbit = run_scenario(turn_bank_deg=25, tanker_roll_rate_dps=2.0, config=split,
                             duration_s=300)
        self.assertEqual(orbit["final_stage"], "COMPLETE")
        self.assertIn("TRANSFER", [row["stage"] for row in orbit["stages"]])

        # The turning component keeps its own limit: 30 degrees at 150 m/s is too fast.
        steep = run_scenario(turn_bank_deg=30, tanker_roll_rate_dps=1.0, config=split,
                             duration_s=300)
        self.assertIn("tanker turn rate", steep["fault"] or "")

    def test_tanker_roll_rate_limit_is_bounded(self):
        for value in (0.0, -0.01, 0.08, True):
            with self.subTest(value=value), self.assertRaises(ValueError):
                replace(RefuelingConfig(), max_tanker_roll_rate_rps=value)

    def test_large_positive_fuel_signal_jump_is_a_latched_fault(self):
        plant, controller = RefuelingPlant(), RefuelingController()
        for seq in range(2000):
            observation = plant.observation(seq)
            if controller.stage == "CONTACT":
                observation = replace(observation, fuel_fraction=plant.fuel+.03)
                with self.assertRaisesRegex(ValueError, "discontinuously"):
                    controller.update(plant.telemetry(seq), observation, dt=.05)
                self.assertEqual(controller.stage, "FAULT")
                return
            guidance = controller.update(plant.telemetry(seq), observation, dt=.05)
            plant.step(guidance.command, .05)
        self.fail("independent plant never reached contact")

    def test_fault_injections_latch_or_separate_without_claiming_fuel_completion(self):
        for fault in ("stale", "tanker_change", "breakaway", "contact_loss", "no_flow"):
            with self.subTest(fault=fault):
                result = run_scenario(fault=fault)
                stages = [row["stage"] for row in result["stages"]]
                if fault in {"stale", "tanker_change"}:
                    self.assertEqual(result["final_stage"], "FAULT")
                else:
                    self.assertEqual(result["final_stage"], "COMPLETE")
                    self.assertIn("DISCONNECT" if fault == "no_flow" else "BREAKAWAY", stages)
                self.assertLess(result["fuel_fraction"], 0.85)

    def test_fault_stays_latched_until_reset(self):
        plant = RefuelingPlant()
        controller = RefuelingController()
        with self.assertRaises(ValueError):
            controller.update(
                plant.telemetry(1), replace(plant.observation(1), offline=False), dt=0.05
            )
        with self.assertRaisesRegex(ValueError, "latched"):
            controller.update(plant.telemetry(1), plant.observation(1), dt=0.05)
        controller.reset()
        self.assertEqual(
            controller.update(plant.telemetry(1), plant.observation(1), dt=0.05).stage, "STABILIZE"
        )

    def test_airborne_and_observation_interlocks(self):
        plant = RefuelingPlant()
        own, obs = plant.telemetry(1), plant.observation(1)
        for bad in (
            replace(own, agl_m=500),
            replace(own, gear_nose=1),
            replace(own, gear_nose=None),
            replace(own, ias_mps=60),
            replace(own, aircraft="FA-18C_hornet"),
            replace(own, bank_rad=1),
        ):
            with self.subTest(own=bad), self.assertRaises(ValueError):
                RefuelingController().update(bad, obs, dt=0.05)
        for bad in (
            replace(obs, contact=None),
            replace(obs, door_open=False),
            replace(obs, ready_precontact=False),
            replace(obs, offline=False),
            replace(obs, tanker=replace(obs.tanker, aircraft="KC135MPRS")),
        ):
            with self.subTest(obs=bad), self.assertRaises(ValueError):
                RefuelingController().update(own, bad, dt=0.05)

    def test_repeated_sample_rejected(self):
        plant = RefuelingPlant()
        controller = RefuelingController()
        controller.update(plant.telemetry(1), plant.observation(1), dt=0.05)
        plant.step(AxisCommand(throttle=0.6), 0.05)
        with self.assertRaisesRegex(ValueError, "repeated"):
            controller.update(plant.telemetry(2), plant.observation(1), dt=0.05)

    def test_configuration_rejects_invalid_geometry(self):
        for values in (
            {"contact_m": Vec3(0, 0, 0)},
            {"closure_mps": 5},
            {"target_fuel_fraction": float("nan")},
            {"max_sample_age_s": 10},
        ):
            with self.assertRaises(ValueError):
                RefuelingConfig(**values)


class RefuelingCaptureTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("texlua"), "texlua is required for Lua/Python parity")
    def test_lua_capture_matches_python_protocol_and_is_read_only(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as temporary:
            fixture = Path(temporary) / "refueling.json"
            result = subprocess.run(
                [
                    shutil.which("texlua"),
                    str(root / "dcs/verify_refueling_hook.lua"),
                    str(root / "dcs/DCSAIPilotRefuelingHook.lua"),
                    str(fixture),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            packet = fixture.read_text(encoding="utf-8")
            obs = parse_refueling(packet)
            self.assertEqual(obs.tanker.unit_id, 'Texaco|"1"')
            self.assertFalse(obs.ready_precontact)
            self.assertEqual(obs.clearance, "unknown")
            report = analyze_capture([packet, packet])
            self.assertEqual(report["samples"], 1, report)
            self.assertFalse(report["errors"])
            self.assertFalse(report["armed"])

    def test_installer_is_idempotent_and_backs_up_every_update(self):
        with tempfile.TemporaryDirectory() as temporary:
            variant = Path(temporary)
            destination = variant / "Scripts/Hooks/DCSAIPilotRefuelingHook.lua"
            install_refueling_hook(variant, dry_run=True)
            self.assertFalse(destination.exists())
            install_refueling_hook(variant)
            original = destination.read_bytes()
            self.assertIn("already current", install_refueling_hook(variant)[0])
            destination.write_bytes(original + b"\n-- previous local revision\n")
            install_refueling_hook(variant)
            self.assertEqual(destination.read_bytes(), original)
            backups = [path for path in destination.parent.iterdir() if path != destination]
            self.assertEqual(len(backups), 1)
            self.assertTrue(backups[0].read_bytes().endswith(b"-- previous local revision\n"))

    def test_empty_capture_is_never_qualified(self):
        report = analyze_capture([])
        self.assertEqual(report["samples"], 0)
        self.assertFalse(report["armed"])
        self.assertFalse(report["live_dcs_qualified"])
        self.assertIsNone(report["observed_contact_offsets"])

    def test_unrelated_multiline_log_and_native_radio_evidence_are_not_flight_samples(self):
        event = {"callback": "onRadioMessage", "payload": "cleared contact",
                 "receiver_radios": [{"device_id": 36, "name": "COM1/UHF",
                                      "frequency_hz": 251000000, "modulation": 0, "powered": True}]}
        report = analyze_capture([
            "{", '  "DCS settings": 1', "}",
            "DCS_AI_PILOT_REFUEL_RADIO|"+json.dumps(event),
        ])
        self.assertFalse(report["errors"])
        self.assertEqual(report["samples"], 0)
        self.assertEqual(len(report["radio_callback_events"]), 1)
        self.assertEqual(report["radio_callback_events"][0]["receiver_radios"],
                         event["receiver_radios"])
        self.assertEqual(report["observed_radio_states_after_ready"], [])


if __name__ == "__main__":
    unittest.main()
