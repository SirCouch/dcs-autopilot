from __future__ import annotations

import json
import tempfile
import unittest
from dataclasses import asdict, replace
from pathlib import Path
from unittest.mock import patch

from dcs_ai_pilot.config import RuntimeConfig
from dcs_ai_pilot.models import AxisCommand, FlightDirective, Vec3
from dcs_ai_pilot.protocol import parse_telemetry
from dcs_ai_pilot.refueling import add, encode_refueling, scale
from dcs_ai_pilot.refueling_control import RefuelingConfig
from dcs_ai_pilot.refueling_feed import RefuelingFeed
from dcs_ai_pilot.refueling_profile import RefuelingProfile
from dcs_ai_pilot.refueling_shadow import RELAY_MARKER
from dcs_ai_pilot.refueling_simulator import RefuelingPlant
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSession, FlightSessionError


def packets(plant, sequence, *, ready=True, capability=True, clearance="cleared",
            clearance_time=None):
    own = replace(plant.telemetry(sequence), refueling_disconnect_supported=capability)
    udp = {
        "source": "DCSAIPilot", "kind": "telemetry", "version": 2,
        "sequence": sequence, "model_time": own.model_time, "aircraft": own.aircraft,
        "position_m": asdict(own.position_m), "velocity_mps": asdict(own.velocity_mps),
        "angular_velocity_rps": asdict(own.angular_velocity_rps),
        "attitude_rad": {"heading": own.heading_rad, "pitch": own.pitch_rad, "bank": own.bank_rad},
        "ias_mps": own.ias_mps, "tas_mps": own.tas_mps, "agl_m": own.agl_m,
        "vertical_speed_mps": own.vertical_speed_mps,
        "gear": {"nose": 0, "left": 0, "right": 0},
        "refueling_disconnect_supported": capability,
    }
    obs = replace(plant.observation(sequence, clearance=clearance), ready_precontact=ready)
    if clearance_time is not None:
        obs = replace(obs, clearance_time=clearance_time)
    data = json.loads(encode_refueling(obs))
    data["ownship"] = udp
    return own, json.dumps(udp).encode(), RELAY_MARKER + json.dumps(data) + "\n"


class SimulatedBridge:
    """Exercise the real session loop and packet boundary with a separate plant."""

    def __init__(self, session, path, *, seconds=12, ready=False, fault=None, race_arm=False):
        self.session, self.path = session, path
        self.plant = RefuelingPlant(turn_bank_deg=15, initial_lateral_m=1)
        self.seconds, self.ready, self.fault = seconds, ready, fault
        self.now, self.sequence = 100.0, 0
        self.command = AxisCommand(throttle=.6)
        self.disconnect = self.armed_once = False
        self.sent = []
        self.arm_error = None
        self.arm_token = None
        self.last_active_at = None
        self.race_arm = race_arm
        # Mirrors DCSAIPilotExport.lua: acknowledge applied commands, and on a
        # refueling release disconnect an engaged receiver and ease thrust.
        self.ack = None
        self.release_outcome = None
        self.release_contact = None

    def make_packets(self, sequence, *, capability=True):
        return packets(self.plant, sequence, ready=self.ready, capability=capability)

    def recvfrom(self, _size):
        if self.sequence == 22 and not self.race_arm:
            try:
                self.session.arm(ARM_CONFIRMATION)
                self.arm_token = self.session._session_id
                self.armed_once = True
            except FlightSessionError as exc:
                self.arm_error = str(exc)
        self.plant.step(self.command, .05, disconnect_requested=self.disconnect)
        self.sequence += 1
        self.now += .05
        _, udp, line = self.make_packets(self.sequence, capability=self.fault != "capability")
        if self.fault == "reset" and self.sequence == 35:
            self.plant.time = .05
            _, udp, line = self.make_packets(1)
        if ((self.fault != "stale" or self.sequence < 30)
                and (self.fault != "startup" or self.sequence >= 5)):
            with self.path.open("a", encoding="utf-8") as stream:
                stream.write(line)
        if self.ack is not None:
            data = json.loads(udp)
            data["control_ack"] = self.ack
            udp = json.dumps(data).encode()
        if self.fault == "bridge" and self.sequence == 35:
            data = json.loads(udp)
            data["control_ack"] = {"active": False, "session": self.arm_token,
                                   "sequence": 34, "fault": "test actuator fault"}
            udp = json.dumps(data).encode()
        if self.now >= 100+self.seconds:
            self.session._stop_event.set()
        return udp, ("127.0.0.1", 1234)

    def sendto(self, data, address):
        if address[1] != self.session.config.command_port:
            return
        fields = data.decode().split("|")
        self.sent.append((self.now, fields))
        if fields[4] == "1":
            if self.fault == "socket":
                raise OSError("test command transport failure")
            if fields[0] != "DCSAI/3":
                raise AssertionError("refueling used the wrong command schema")
            if not 0 < float(fields[3])-self.plant.time <= .250001:
                raise AssertionError("command expiry not bounded")
            self.last_active_at = self.now
            self.command = AxisCommand(*map(float, fields[5:9]))
            self.disconnect = fields[11] == "1"
            self.ack = {"active": True, "session": fields[1], "sequence": int(fields[2]),
                        "throttle": self.command.throttle}
        else:
            # Once disarmed, DCS no longer applies packets, so a zero-throttle
            # shadow packet has no effect. Releasing held authority is a
            # breakaway: disconnect if engaged and ease (never add) thrust.
            self.disconnect = False
            if self.ack is not None and self.ack["active"]:
                self.release_contact = self.plant.contact
                self.release_outcome = "disconnected" if self.plant.contact else "not_in_contact"
                if self.plant.contact:
                    self.plant.contact, self.plant.disconnected = False, True
                throttle = self.command.throttle
                self.command = replace(self.command, throttle=max(min(throttle, .15),
                                                                  throttle-.2))
                self.ack = {"active": False, "session": self.ack["session"],
                            "sequence": self.ack["sequence"],
                            "refueling_release": self.release_outcome}


class RefuelingSessionTests(unittest.TestCase):
    def run_session(self, *, precontact=True, seconds=12, duration=10, ready=False, fault=None,
                    race_arm=False):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "dcs.log"
            path.write_text("")
            session = FlightSession(config=RuntimeConfig(mission_log_fallback=False))
            session._running = True
            session.prepare_refueling_profile("Texaco-1", str(path), precontact_only=precontact,
                                              maximum_duration_s=duration)
            bridge = SimulatedBridge(session, path, seconds=seconds, ready=ready, fault=fault,
                                     race_arm=race_arm)
            if race_arm:
                class ConcurrentArm:
                    def poll(self, *, received_at):
                        # The session polls the log at 5 Hz, so arm at the
                        # first poll from frame 22 on.
                        if bridge.sequence >= 22 and not bridge.armed_once:
                            # Deterministically interleave the foreground arm
                            # between UDP arrival and acquisition of the loop lock.
                            # It polls a newer log frame using a newer wall clock.
                            bridge.now = received_at+.001
                            session.arm(ARM_CONFIRMATION)
                            bridge.armed_once = True
                        return None
                session._mission_log_source = ConcurrentArm()
            session._sender = session._receiver = bridge
            with patch("dcs_ai_pilot.session.time.monotonic", side_effect=lambda: bridge.now):
                session._control_loop()
                status = session.status()
            if session._refueling_profile:
                session._refueling_profile.close()
            return session, bridge, status

    def test_concurrent_arm_does_not_make_a_fresh_frame_look_future_dated(self):
        _, bridge, status = self.run_session(race_arm=True, seconds=4, duration=2)
        self.assertTrue(bridge.armed_once)
        self.assertTrue(any(row[4] == "1" for _, row in bridge.sent))
        self.assertIn("trial duration reached", status["last_disarm_reason"])
        self.assertGreater(bridge.last_active_at, 103)
        self.assertFalse(status["armed"])

    def test_precontact_no_ready_holds_station_then_releases_at_deadline(self):
        session, bridge, status = self.run_session()
        self.assertIsNone(bridge.arm_error)
        self.assertTrue(bridge.armed_once)
        self.assertFalse(status["armed"])
        self.assertIn("duration", status["last_disarm_reason"])
        self.assertLessEqual(bridge.last_active_at, 111.11)
        self.assertFalse(bridge.plant.contact)
        self.assertEqual(status["refueling_profile"]["stage"], "WAIT_CLEARANCE")
        self.assertTrue(any(row[4] == "1" for _, row in bridge.sent))
        self.assertTrue(all(row[-1] == "0" for _, row in bridge.sent))
        self.assertTrue(session.config.simulation_rate_guard)

    def test_shadow_waits_for_first_log_frame_instead_of_latching_released(self):
        _, bridge, status = self.run_session(seconds=1, fault="startup")
        self.assertFalse(bridge.armed_once)
        self.assertFalse(status["armed"])
        self.assertFalse(status["refueling_profile"]["released"])
        self.assertIsNone(status["last_error"])
        self.assertIsNotNone(status["refueling_profile"]["guidance"])
        self.assertTrue(all(row[4] == "0" for _, row in bridge.sent))

    def test_shadow_waits_for_initial_envelope_but_later_loss_faults(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"dcs.log"
            path.write_text("")
            profile = RefuelingProfile(RefuelingFeed(path, "Texaco-1"))
            try:
                for sequence, speed_error in ((1, 13), (2, 0), (3, 13)):
                    plant = RefuelingPlant(initial_speed_error_mps=speed_error)
                    plant.time = sequence*.05
                    own, _, line = packets(plant, sequence, ready=False)
                    with path.open("a") as stream:
                        stream.write(line)
                    profile.poll(plant.time)
                    if sequence == 3:
                        with self.assertRaisesRegex(ValueError, "relative speed"):
                            profile.update(own, plant.time)
                        self.assertEqual(profile.controller.stage, "FAULT")
                    else:
                        profile.update(own, plant.time)
                        if sequence == 1:
                            self.assertIsNone(profile.controller.last_guidance)
                            self.assertIn("relative speed", profile.shadow_wait_reason)
                        else:
                            self.assertIsNotNone(profile.controller.last_guidance)
                            self.assertIsNone(profile.shadow_wait_reason)
            finally:
                profile.close()

    def test_log_feed_trailing_udp_across_one_hitch_reissues_guidance(self):
        # Second V11 full-refuel attempt: one 0.22 s native frame left the log
        # feed 0.273 s behind UDP and the 0.25 s pairing limit disarmed.
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"dcs.log"
            path.write_text("")
            profile = RefuelingProfile(RefuelingFeed(path, "Texaco-1"))
            try:
                plant = RefuelingPlant()
                plant.time = .05
                own, _, line = packets(plant, 1, ready=False)
                with path.open("a") as stream:
                    stream.write(line)
                profile.poll(plant.time)
                command = profile.update(own, plant.time)
                self.assertIsNotNone(profile.controller.last_guidance)

                def ahead(seconds):
                    return replace(own, model_time=own.model_time+seconds, position_m=add(
                        own.position_m, scale(own.velocity_mps, seconds)))

                self.assertEqual(profile.update(ahead(.273), plant.time+.1), command)
                for seconds in (.55, -.3):
                    with self.assertRaisesRegex(ValueError, "does not match fresh UDP"):
                        profile.update(ahead(seconds), plant.time+.1)
            finally:
                profile.close()

    def test_full_session_uses_disconnect_packet_and_disarms_before_complete_axes(self):
        _, bridge, status = self.run_session(
            precontact=False, seconds=235, duration=300, ready=True,
        )
        self.assertIsNone(bridge.arm_error)
        self.assertEqual(status["refueling_profile"]["stage"], "COMPLETE", status["last_error"])
        self.assertTrue(status["refueling_profile"]["released"])
        self.assertIsNone(status["last_error"])
        self.assertGreaterEqual(bridge.plant.fuel, .85)
        self.assertTrue(bridge.plant.disconnected)
        self.assertFalse(status["armed"])
        self.assertIn("separation complete", status["last_disarm_reason"])
        self.assertTrue(any(row[4] == "1" and row[-1] == "1" for _, row in bridge.sent))
        self.assertTrue(all(row[9:11] == ["-1", "0"] for _, row in bridge.sent))
        self.assertFalse(any(row[4] == "1" and float(row[8]) == 0 for _, row in bridge.sent))

    def test_release_during_transfer_is_a_confirmed_bridge_disconnect(self):
        # The trial timer expires while the receiver is on the boom. Python only
        # disarms; the bridge's release must disconnect and say so.
        _, bridge, status = self.run_session(
            precontact=False, seconds=80, duration=70, ready=True,
        )
        self.assertIn("trial duration reached", status["last_disarm_reason"])
        release = status["refueling_profile"]["release"]
        self.assertIn(release["stage"], {"CONTACT", "TRANSFER"})
        self.assertTrue(release["contact_observed"])
        self.assertTrue(bridge.release_contact)
        self.assertTrue(bridge.plant.disconnected)
        self.assertFalse(bridge.plant.contact)
        self.assertLess(bridge.command.throttle, bridge.ack.get("throttle", 1))
        self.assertFalse(status["bridge_release"]["pending"])
        self.assertEqual(status["bridge_release"]["last"]["refueling_release"], "disconnected")

    def test_bridge_release_wait_is_bounded_and_never_waits_while_armed(self):
        session = FlightSession(config=RuntimeConfig(mission_log_fallback=False))
        self.assertEqual(session.wait_for_bridge_release(0)["reason"], "no authority was held")
        session._armed, session._session_id = True, "abcd"
        self.assertFalse(session.wait_for_bridge_release(5)["acknowledged"])
        with patch("dcs_ai_pilot.session.time.monotonic", return_value=10.0):
            session._latch_disarm_locked("test disarm")
        self.assertTrue(session.status()["bridge_release"]["pending"])
        timed_out = session.wait_for_bridge_release(.01)
        self.assertFalse(timed_out["acknowledged"])
        plant = RefuelingPlant()
        own, udp, _ = packets(plant, 1)
        data = json.loads(udp)
        # A packet sent before DCS processed the disarm still shows authority.
        data["control_ack"] = {"active": True, "session": "abcd", "sequence": 3}
        session._accept_telemetry_locked(
            parse_telemetry(json.dumps(data).encode()), 11.0)
        self.assertTrue(session.status()["bridge_release"]["pending"])
        data["sequence"] = 2
        data["control_ack"] = {"active": False, "session": "abcd", "sequence": 3,
                               "refueling_release": "disconnected"}
        session._accept_telemetry_locked(
            parse_telemetry(json.dumps(data).encode()), 11.1)
        result = session.wait_for_bridge_release(.01)
        self.assertTrue(result["acknowledged"])
        self.assertEqual(result["refueling_release"], "disconnected")
        for invalid in (-1, float("nan"), True):
            with self.assertRaises(ValueError):
                session.wait_for_bridge_release(invalid)

    def test_feed_stale_bridge_fault_and_socket_fault_latch_disarmed(self):
        for fault in ("stale", "bridge", "socket"):
            with self.subTest(fault=fault):
                _, bridge, status = self.run_session(seconds=3, fault=fault)
                self.assertTrue(bridge.armed_once)
                self.assertFalse(status["armed"])
                self.assertLess(bridge.last_active_at or 0, 102)
                self.assertTrue(all(row[4] == "0" for t, row in bridge.sent if t > 102))

    def test_missing_capability_or_ready_cannot_arm(self):
        for options in ({"fault": "capability"}, {"precontact": False}):
            with self.subTest(options=options):
                _, bridge, status = self.run_session(seconds=2, **options)
                self.assertIsNotNone(bridge.arm_error)
                self.assertFalse(status["armed"])
                self.assertTrue(all(row[4] == "0" for _, row in bridge.sent))

    def test_reset_cancels_refueling_and_cannot_rearm_itself(self):
        _, bridge, status = self.run_session(seconds=3, fault="reset")
        self.assertTrue(bridge.armed_once)
        self.assertFalse(status["armed"])
        self.assertIsNone(status["refueling_profile"])
        self.assertTrue(all(row[4] == "0" for t, row in bridge.sent if t > 102))

    def test_prepare_status_exact_phrase_and_exclusive_modes(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "dcs.log"
            path.write_text("")
            session = FlightSession()
            session._running = True
            status = session.prepare_refueling_profile("Texaco-1", str(path))
            self.assertFalse(status["armed"])
            self.assertEqual(status["arm_requirements"]["ias_kts"], [180, 400])
            _, _, line = packets(RefuelingPlant(), 1)
            path.write_text(line)
            self.assertIsNone(session.status()["refueling_profile"]["observation"])
            for phrase in ("--yolo", ARM_CONFIRMATION.lower(), ARM_CONFIRMATION+" "):
                with self.assertRaisesRegex(FlightSessionError, "exact"):
                    session.arm(phrase)
            for action in (session.hold_current_flight, session.prepare_landing_profile,
                           session.prepare_overhead_recovery,
                           lambda: session.set_directive(FlightDirective(0, 20000, 280)),
                           lambda: session.land_at_airport(ARM_CONFIRMATION)):
                with self.assertRaisesRegex(FlightSessionError, "cancel the refueling"):
                    action()
            self.assertIsNone(session.cancel_refueling_profile()["refueling_profile"])
            self.assertTrue(session.set_directive(FlightDirective(0, 20000, 280)))

    def test_profile_rejects_udp_mismatch_closed_door_and_partial_gear(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "dcs.log"
            path.write_text("")
            profile = RefuelingProfile(RefuelingFeed(path, "Texaco-1"))
            try:
                own, _, line = packets(RefuelingPlant(), 1)
                path.write_text(line)
                profile.poll(100)
                self.assertIsNone(profile.arming_failure(own, 100))
                for altered in (replace(own, position_m=Vec3(999, 4000, 0)),
                                replace(own, gear_left=.4), replace(own, model_time=50)):
                    self.assertIsNotNone(profile.arming_failure(altered, 100))
                frame = profile.feed.latest
                profile.feed.latest = replace(frame, observation=replace(
                    frame.observation, door_open=False))
                self.assertIn("AIR REFUEL", profile.arming_failure(own, 100))
            finally:
                profile.close()

    def test_explicit_closure_disabled_even_with_ready_and_clearance(self):
        _, bridge, status = self.run_session(ready=True, seconds=10, duration=9)
        self.assertIsNone(bridge.arm_error)
        self.assertEqual(status["refueling_profile"]["stage"], "WAIT_CLEARANCE")
        self.assertFalse(bridge.plant.contact)

    def test_configuration_rejects_invalid_timing_and_mode(self):
        for value in (True, 0, 601, float("nan")):
            with self.assertRaises(ValueError):
                RefuelingProfile(None, maximum_duration_s=value)
        with self.assertRaises(ValueError):
            RefuelingConfig(precontact_only="yes")
