"""Station/radio integration against the independent plant and session boundary."""

from __future__ import annotations

import json
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from threading import Event, Thread
from unittest.mock import patch

from test_refueling_session import SimulatedBridge, packets

from dcs_ai_pilot.config import RuntimeConfig
from dcs_ai_pilot.models import AxisCommand, Vec3
from dcs_ai_pilot.refueling import norm, relative_state, sub
from dcs_ai_pilot.refueling_control import RefuelingConfig, RefuelingController
from dcs_ai_pilot.refueling_setup import SetupError
from dcs_ai_pilot.refueling_shadow import RADIO_MARKER
from dcs_ai_pilot.refueling_simulator import RefuelingPlant
from dcs_ai_pilot.session import FlightSession


def radio_event(message, when, duration):
    return {"callback": "onRadioMessage", "receiver_id": "Viper-1",
            "payload": message, "model_time": when, "duration": duration}


class ImmediateWorker:
    """Deterministic worker scheduling; separate tests exercise real concurrency."""

    def __init__(self, *, target, args, **_):
        self.target, self.args = target, args

    def start(self):
        self.target(*self.args)

    def is_alive(self):
        return False


class RadioBridge(SimulatedBridge):
    def __init__(self, session, path, *, failure=None):
        super().__init__(session, path, seconds=65 if failure else 275)
        self.events = []
        self.calls = []
        self.hold_errors = []
        self.clearance_at = None
        self.radio_failure = failure

    def make_packets(self, sequence, *, capability=True):
        due = [event for event in self.events if event["model_time"] <= self.plant.time]
        self.events = [event for event in self.events if event not in due]
        with self.path.open("a", encoding="utf-8") as stream:
            for event in due:
                stream.write(RADIO_MARKER+json.dumps(event)+"\n")
                if event["payload"] == "PLAYER: ready pre-contact":
                    self.ready = True
                if "cleared contact" in event["payload"]:
                    self.clearance_at = event["model_time"]
        return packets(
            self.plant, sequence, ready=self.ready, capability=capability,
            clearance="cleared" if self.clearance_at is not None else "unknown",
            clearance_time=self.clearance_at,
        )

    def recvfrom(self, size):
        udp, address = super().recvfrom(size)
        data = json.loads(udp)
        if self.armed_once:
            data["control_ack"] = {"active": self.session._armed, "session": self.arm_token,
                                   "sequence": self.session._command_sequence, "fault": None}
        if self.calls and not self.ready:
            state = relative_state(self.plant.telemetry(0), self.plant.tanker())
            self.hold_errors.append(norm(sub(state.position_m, Vec3(-65, -12, 0))))
        return json.dumps(data).encode(), address

    def request(self, action, *, mission, tanker_id, dispatch_guard):
        if mission != "offline.miz" or tanker_id != "Texaco-1":
            raise AssertionError("wrong radio recipient")
        with dispatch_guard({"player": "Viper-1"}):
            self.calls.append((action, self.plant.time))
            if self.radio_failure == "uncertain":
                raise SetupError("dispatch acknowledgement lost")
            if action == "intent":
                recipient = "Other 2" if self.radio_failure == "unaddressed" else "Viper 1"
                self.events += [
                    radio_event("PLAYER: Texaco1-1, Viper 1, request rejoin",
                                self.plant.time+.05, 6.02),
                    radio_event(f"TANKER (Texaco1-1): {recipient}, Texaco1-1, "
                                "proceed to pre-contact at 26000 at velocity 270",
                                self.plant.time+6.17, 10.07),
                ]
            elif action == "ready":
                self.events += [
                    radio_event("PLAYER: ready pre-contact", self.plant.time+.05, 2.81),
                    radio_event("TANKER (Texaco1-1): Viper 1, Texaco1-1, cleared contact",
                                self.plant.time+2.96, 2.0),
                ]
        return {"dispatched": True, "radio_setup": "simulated UHF"}


class RefuelingRadioControlTests(unittest.TestCase):
    def test_wait_mode_holds_without_ready_even_if_clearance_is_set(self):
        plant = RefuelingPlant(initial_lateral_m=1, turn_bank_deg=15)
        controller = RefuelingController(RefuelingConfig(await_ready_precontact=True))
        for sequence in range(1, 5201):
            own = plant.telemetry(sequence)
            obs = replace(plant.observation(sequence), ready_precontact=plant.time >= 25)
            guidance = controller.update(own, obs, dt=.05)
            if plant.time < 25:
                self.assertIn(guidance.stage, {"STABILIZE", "WAIT_CLEARANCE"})
                self.assertEqual(guidance.target_m, Vec3(-65, -12, 0))
                self.assertFalse(plant.contact)
                self.assertLessEqual(plant.fuel, .6)
            plant.step(guidance.command, .05, disconnect_requested=guidance.disconnect_requested)
            if guidance.stage == "COMPLETE":
                break
        self.assertEqual(controller.stage, "COMPLETE")
        self.assertGreater(plant.max_bank, 14)
        self.assertGreaterEqual(plant.fuel, .85)
        self.assertTrue(plant.disconnected)

    def test_lost_observed_ready_faults_instead_of_reopening_the_wait_gate(self):
        plant = RefuelingPlant()
        controller = RefuelingController(RefuelingConfig(await_ready_precontact=True))
        controller.update(plant.telemetry(1), plant.observation(1), dt=.05)
        plant.step(AxisCommand(throttle=.6), .05)
        with self.assertRaisesRegex(ValueError, "observed Ready"):
            controller.update(plant.telemetry(2), replace(
                plant.observation(2), ready_precontact=False), dt=.05)
        self.assertEqual(controller.stage, "FAULT")

    def run_radio_session(self, *, failure=None):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"dcs.log"
            path.write_text("")
            session = FlightSession(config=RuntimeConfig(mission_log_fallback=False))
            session._running = True
            session.prepare_refueling_profile("Texaco-1", str(path), precontact_only=False,
                                              maximum_duration_s=300, radio_mission="offline.miz")
            bridge = RadioBridge(session, path, failure=failure)
            session._receiver = session._sender = bridge
            with patch("dcs_ai_pilot.session.Thread", ImmediateWorker), patch(
                "dcs_ai_pilot.session.RefuelingSetupClient", return_value=bridge
            ), patch("dcs_ai_pilot.session.time.monotonic", side_effect=lambda: bridge.now):
                session._control_loop()
                status = session.status()
            session._refueling_profile.close()
            return bridge, status

    def test_native_sequence_keeps_station_through_speech_then_refuels_through_turn(self):
        bridge, status = self.run_radio_session()
        self.assertIsNone(bridge.arm_error)
        self.assertEqual([action for action, _ in bridge.calls], ["intent", "ready"])
        self.assertGreaterEqual(bridge.calls[0][1], 4)
        self.assertGreater(bridge.calls[1][1]-bridge.calls[0][1], 16.3)
        self.assertLess(max(bridge.hold_errors), 2)
        self.assertGreater(len(bridge.hold_errors), 300)
        self.assertEqual(status["refueling_profile"]["stage"], "COMPLETE", status["last_error"])
        self.assertGreaterEqual(bridge.plant.fuel, .85)
        self.assertGreater(bridge.plant.max_bank, 14)
        self.assertTrue(bridge.plant.disconnected)
        self.assertFalse(status["armed"])

    def test_uncertain_radio_dispatch_disarms_without_retry(self):
        bridge, status = self.run_radio_session(failure="uncertain")
        self.assertEqual([action for action, _ in bridge.calls], ["intent"])
        self.assertFalse(status["armed"])
        self.assertIn("no automatic retry", status["last_disarm_reason"])
        self.assertFalse(bridge.plant.contact)

    def test_unaddressed_reply_times_out_without_ready_or_contact(self):
        bridge, status = self.run_radio_session(failure="unaddressed")
        self.assertEqual([action for action, _ in bridge.calls], ["intent"])
        self.assertFalse(status["armed"])
        self.assertIn("radio sequence timed out", status["last_disarm_reason"])
        self.assertFalse(bridge.plant.contact)

    def test_ready_dispatch_rechecks_drift_freshness_and_receiver(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"dcs.log"
            path.write_text("")
            session = FlightSession(config=RuntimeConfig(mission_log_fallback=False))
            session._running = True
            session.prepare_refueling_profile("Texaco-1", str(path), radio_mission="offline.miz")
            profile, plant = session._refueling_profile, RefuelingPlant()
            try:
                for seq in range(1, 75):
                    plant.step(AxisCommand(throttle=.6), .05)
                    own, _, line = packets(plant, seq, ready=False, clearance="unknown")
                    with path.open("a") as stream:
                        stream.write(line)
                    profile.poll(plant.time)
                    if seq == 1:
                        profile.begin(own, plant.time)
                    profile.update(own, plant.time)
                self.assertEqual(profile.next_radio_action(own, plant.time), "intent")
                profile.radio_attempts["intent"] = plant.time-2
                profile.radio_sequence.intent_dispatched_at = plant.time-2
                profile.radio_sequence.observe(radio_event(
                    "PLAYER: Texaco1-1, Viper 1, request rejoin", plant.time-1.5, .1))
                profile.radio_sequence.observe(radio_event(
                    "TANKER (Texaco1-1): Viper 1, Texaco1-1, proceed to pre-contact",
                    plant.time-.5, .1))
                self.assertEqual(profile.next_radio_action(own, plant.time), "ready")
                profile.radio_attempts["ready"] = plant.time
                native = {"player": "Viper-1"}
                profile.validate_radio_dispatch("ready", own, plant.time, native)
                with self.assertRaisesRegex(ValueError, "receiver changed"):
                    profile.validate_radio_dispatch("ready", own, plant.time, {"player": "wrong"})
                with self.assertRaisesRegex(ValueError, "fresh"):
                    profile.validate_radio_dispatch("ready", own, plant.time+.55, native)
                # The old guidance still says WAIT_CLEARANCE; the next measured
                # position must independently veto transmission after drift.
                drifted = replace(own, position_m=Vec3(own.position_m.x, own.position_m.y, 3))
                with self.assertRaisesRegex(ValueError, "station or receiver changed"):
                    profile.validate_radio_dispatch("ready", drifted, plant.time, native)
                profile.feed.latest = replace(profile.feed.latest, ownship=drifted)
                with self.assertRaisesRegex(ValueError, "station or receiver changed"):
                    profile.validate_radio_dispatch("ready", drifted, plant.time, native)
                self.assertEqual(profile.controller.stage, "WAIT_CLEARANCE")
            finally:
                profile.close()

    def test_blocked_radio_status_does_not_hold_control_lock_and_disarm_cancels_send(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"dcs.log"
            path.write_text("")
            session = FlightSession(config=RuntimeConfig(mission_log_fallback=False))
            session._running = True
            session.prepare_refueling_profile("Texaco-1", str(path), radio_mission="offline.miz")
            session._armed = True
            entered, release = Event(), Event()
            sent = []

            class BlockedClient:
                def request(self, _, *, dispatch_guard, **kwargs):
                    entered.set()
                    if not release.wait(2):
                        raise AssertionError("test did not release the blocked status")
                    with dispatch_guard({"player": "Viper-1"}):
                        sent.append(True)
                    return {"dispatched": True}

            with patch("dcs_ai_pilot.session.RefuelingSetupClient", BlockedClient):
                worker = Thread(target=session._run_refueling_radio,
                                args=(session._refueling_profile, session._session_id, "intent"))
                worker.start()
                try:
                    self.assertTrue(entered.wait(1))
                    acquired = session._lock.acquire(timeout=.2)
                    self.assertTrue(acquired, "radio wait blocked the axis control lock")
                    if acquired:
                        session._lock.release()
                    session.disarm("operator cancelled while radio status was pending")
                finally:
                    release.set()
                    worker.join(2)
            self.assertFalse(worker.is_alive())
            self.assertEqual(sent, [])
            self.assertFalse(session._armed)
            self.assertIn("operator cancelled", session._last_disarm_reason)
            session._refueling_profile.close()
