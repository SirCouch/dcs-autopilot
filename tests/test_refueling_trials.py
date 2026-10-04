from __future__ import annotations

import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from dcs_ai_pilot.refueling_shadow import RADIO_MARKER, RELAY_MARKER
from dcs_ai_pilot.refueling_timing import TIMING_MARKER
from dcs_ai_pilot.refueling_trials import assess_setup, run_shadow_trials, run_station_trial
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSessionError


class RefuelingTrialTests(unittest.TestCase):
    def test_timing_tail_is_retained_only_after_pause_without_arming(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            lifecycle = session.practice_action.side_effect
            clock, captured = [0.0], []
            record = {"schema": "DCSAI_EXPORT_TIMING/1", "clock": "socket.gettime",
                      "wall_time_s": 10, "model_time_s": 1.2, "frames": 5,
                      "frame_gap_s": .21, "frame_model_gap_s": .21,
                      "previous_before_s": .18, "pilot_before_s": .001,
                      "previous_after_s": .001, "pilot_after_s": .001,
                      "control_active": False}

            def action(name, **kwargs):
                result = lifecycle(name, **kwargs)
                if name == "pause":
                    with log.open("a") as stream:
                        stream.write(TIMING_MARKER+json.dumps(record)+"\n")
                return result

            def sleep(seconds):
                clock[0] += seconds

            def replay(path, **kwargs):
                captured.extend(path.read_text().splitlines())
                return {"result": "capture_valid", "capture": {}}

            session.practice_action.side_effect = action
            with (patch("dcs_ai_pilot.refueling_trials.time.monotonic",
                        side_effect=lambda: clock[0]),
                  patch("dcs_ai_pilot.refueling_trials.time.sleep", side_effect=sleep),
                  patch("dcs_ai_pilot.refueling_trials.replay_capture", side_effect=replay)):
                report = run_shadow_trials(Path(directory)/"run", mission=mission, log=log,
                                           tanker_id="test", session=session, client=client,
                                           attempts=1, duration_s=1)
            self.assertEqual(report["status"], "capture_passed")
            self.assertEqual(len(captured), 1)
            self.assertEqual(report["attempts"][0]["timing"]["records"], 1)
            self.assertEqual([call.args[0] for call in session.practice_action.call_args_list],
                             ["reset", "resume", "pause", "pause"])
            session.arm.assert_not_called()

    def test_native_radio_loop_waits_for_observed_addressed_reply_without_arming(self):
        for wrong_tanker in (False, True):
            with (self.subTest(wrong_tanker=wrong_tanker),
                  tempfile.TemporaryDirectory() as directory):
                mission, log, client, session = self.fixture(directory)
                clock, sent_events, radio_actions = [0.0], set(), []
                lifecycle = session.practice_action.side_effect

                def write_frame(clock=clock, log=log):
                    frame = {"model_time": 1.3+clock[0], "door_open": True,
                             "tanker": {"unit_id": "test"}}
                    with log.open("a") as stream:
                        stream.write(RELAY_MARKER+json.dumps(frame)+"\n")

                def action(name, lifecycle=lifecycle, write_frame=write_frame, **kwargs):
                    result = lifecycle(name, **kwargs)
                    if name == "resume":
                        write_frame()
                    return result

                def setup(name, clock=clock, radio_actions=radio_actions, **kwargs):
                    radio_actions.append((name, 1.3+clock[0], kwargs))
                    return {"dispatched": True}

                def sleep(seconds, clock=clock, wrong_tanker=wrong_tanker, log=log,
                          sent_events=sent_events, write_frame=write_frame):
                    clock[0] += seconds
                    tanker = "Shell1-1" if wrong_tanker else "Arco1-1"
                    for at, payload in ((.02, "PLAYER: Arco1-1, Colt 1, request rejoin"),
                                        (.04, f"TANKER ({tanker}): Colt 1, {tanker}, "
                                         "proceed to pre-contact at 26000 at velocity 270")):
                        if clock[0] >= at and at not in sent_events:
                            sent_events.add(at)
                            event = {"callback": "onRadioMessage", "receiver_id": "1",
                                     "model_time": 1.3+at, "duration": .1, "payload": payload}
                            with log.open("a") as stream:
                                stream.write(RADIO_MARKER+json.dumps(event)+"\n")
                    write_frame()

                session.practice_action.side_effect = action
                session.refueling_setup.side_effect = setup
                result = {"result": "capture_valid", "capture": {
                    "door_open_samples": 10, "ready_precontact_samples": 0 if wrong_tanker else 5}}
                with (
                    patch("dcs_ai_pilot.refueling_trials.time.monotonic",
                          side_effect=lambda clock=clock: clock[0]),
                    patch("dcs_ai_pilot.refueling_trials.time.sleep", side_effect=sleep),
                    patch("dcs_ai_pilot.refueling_trials.replay_capture", return_value=result),
                ):
                    report = run_shadow_trials(Path(directory)/"run", mission=mission, log=log,
                                               tanker_id="test", session=session, client=client,
                                               attempts=1, duration_s=1, prepare_cockpit=True,
                                               call_ready=True)
                expected = ["open", "intent"] if wrong_tanker else ["open", "intent", "ready"]
                self.assertEqual([entry[0] for entry in radio_actions], expected)
                self.assertEqual(report["setup_passed"], not wrong_tanker)
                for _, _when, kwargs in radio_actions[1:]:
                    self.assertEqual(kwargs["tanker_id"], "test")
                if not wrong_tanker:
                    self.assertGreaterEqual(radio_actions[-1][1], 1.54)
                session.arm.assert_not_called()
                session.disarm.assert_called_once()
                self.assertEqual(session.practice_action.call_args.args[0], "pause")

    def test_setup_requires_observed_state_and_not_dispatch(self):
        result = {"capture": {"door_open_samples": 80, "ready_precontact_samples": 0}}
        self.assertTrue(assess_setup(result, prepare_cockpit=True, call_ready=False)["passed"])
        self.assertFalse(assess_setup(result, prepare_cockpit=True, call_ready=True)["passed"])
        result["capture"]["ready_precontact_samples"] = 3
        self.assertTrue(assess_setup(result, prepare_cockpit=True, call_ready=True)["passed"])
        result["capture"]["door_open_samples"] = 0
        self.assertFalse(assess_setup(result, prepare_cockpit=True, call_ready=True)["passed"])

    def test_missing_ready_stops_loop_even_when_capture_and_dispatch_succeed(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            result = {"result": "capture_valid",
                      "capture": {"door_open_samples": 80, "ready_precontact_samples": 0}}
            session.refueling_setup.return_value = {"dispatched": True}
            with (
                patch("dcs_ai_pilot.refueling_trials.time.monotonic", side_effect=[0, 0, 2]),
                patch("dcs_ai_pilot.refueling_trials.replay_capture", return_value=result),
            ):
                report = run_shadow_trials(Path(directory)/"run", mission=mission, log=log,
                                           tanker_id="test", session=session, client=client,
                                           attempts=3, duration_s=1, prepare_cockpit=True,
                                           call_ready=True)
            self.assertTrue(report["capture_valid"])
            self.assertFalse(report["setup_passed"])
            self.assertEqual(report["status"], "blocked")
            self.assertEqual(report["attempts_completed"], 1)
            self.assertIn("ready_precontact_observed", report["error"])
            session.arm.assert_not_called()

    def fixture(self, directory):
        mission = Path(directory)/"fixture.miz"
        mission.write_bytes(b"test mission placeholder")
        mission.with_suffix(".json").write_text(json.dumps({
            "output_sha256": hashlib.sha256(mission.read_bytes()).hexdigest(),
        }))
        log = Path(directory)/"dcs.log"
        log.write_text("")
        state = {"mission": str(mission.resolve()), "offline": True, "loading": False,
                 "aircraft_present": True, "player_unit": "1", "paused": True,
                 "generation": 1}
        client = Mock()
        client.request.return_value = state
        session = Mock()
        session.status.return_value = {"armed": False}

        def action(name, **_kwargs):
            if name == "reset":
                state["generation"] += 1
            state["paused"] = name != "resume"
            return {"practice": dict(state)}

        session.practice_action.side_effect = action
        return mission, log, client, session

    def test_busy_port_never_changes_other_session(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            session.start.side_effect = OSError("port already owned")
            report = run_shadow_trials(Path(directory)/"run", mission=mission, log=log,
                                       tanker_id="test", session=session, client=client)
            self.assertEqual(report["status"], "blocked")
            session.practice_action.assert_not_called()
            session.arm.assert_not_called()
            session.stop.assert_not_called()
            client.request.assert_not_called()

    def test_wrong_mission_or_unoccupied_cockpit_never_resets(self):
        for changed in ({"mission": "elsewhere.miz"}, {"offline": False},
                        {"aircraft_present": False}, {"loading": True}):
            with self.subTest(changed=changed), tempfile.TemporaryDirectory() as directory:
                mission, log, client, session = self.fixture(directory)
                client.request.return_value.update(changed)
                report = run_shadow_trials(Path(directory)/"run", mission=mission, log=log,
                                           tanker_id="test", session=session, client=client)
                self.assertEqual(report["status"], "blocked")
                session.practice_action.assert_not_called()
                session.arm.assert_not_called()
                session.disarm.assert_called_once()
                session.stop.assert_called_once()

    def test_failed_reset_is_not_retried_and_cleanup_pauses_disarmed(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            state = client.request.return_value
            session.practice_action.side_effect = [OSError("ack lost"), {"practice": state}]
            report = run_shadow_trials(Path(directory)/"run", mission=mission, log=log,
                                       tanker_id="test", session=session, client=client)
            self.assertEqual(report["attempts_completed"], 0)
            self.assertEqual(report["error"], "ack lost")
            self.assertEqual([call.args[0] for call in session.practice_action.call_args_list],
                             ["reset", "pause"])
            session.arm.assert_not_called()
            session.disarm.assert_called_once()
            session.stop.assert_called_once()

    def test_empty_capture_stops_after_first_attempt_and_records_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            with patch("dcs_ai_pilot.refueling_trials.time.monotonic", side_effect=[0, 0, 2]):
                report = run_shadow_trials(Path(directory)/"run", mission=mission, log=log,
                                           tanker_id="test", session=session, client=client,
                                           attempts=3, duration_s=1)
            self.assertEqual(report["status"], "blocked")
            self.assertEqual(report["attempts_completed"], 1)
            self.assertEqual([call.args[0] for call in session.practice_action.call_args_list],
                             ["reset", "resume", "pause", "pause"])
            self.assertEqual(report["attempts"][0]["result"]["capture"]["samples"], 0)
            session.arm.assert_not_called()

    def test_changed_fixture_refused_before_session_start(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            mission.write_bytes(b"modified")
            with self.assertRaisesRegex(ValueError, "hash"):
                run_shadow_trials(Path(directory)/"run", mission=mission, log=log,
                                  tanker_id="test", session=session, client=client)
            session.start.assert_not_called()

    def run_station(self, directory, *, confirmation=None, fault=False, acknowledgement=True,
                    duration_s=1):
        mission, log, client, session = self.fixture(directory)
        clock = [0.0]
        armed_at = [None]
        session.wait_for_fresh_telemetry.return_value = True
        session.refueling_setup.return_value = {"dispatched": True}

        def status():
            armed = armed_at[0] is not None and clock[0]-armed_at[0] < (
                .15 if fault else duration_s)
            ended = armed_at[0] is not None and not armed
            return {"armed": armed, "control_active": armed and acknowledgement,
                    "refueling_profile": {"stage": "FAULT" if fault and ended else "STABILIZE"},
                    "telemetry": {"model_time_s": clock[0]}, "simulation_timing": {},
                    "control_proof": {}, "last_axes": {}, "last_error": None,
                    "last_disarm_reason": ("feed stale" if fault else "trial duration reached")
                    if ended else None}

        def arm(phrase):
            self.assertEqual(phrase, ARM_CONFIRMATION)
            armed_at[0] = clock[0]
            return status()

        session.status.side_effect = status
        session.arm.side_effect = arm
        session.refueling_readiness.side_effect = lambda: {
            "ready": clock[0] >= .1, "reason": None, "armed": status()["armed"]}

        def sleep(seconds):
            clock[0] += seconds

        capture = {"result": "capture_valid",
                   "capture": {"door_open_samples": 80, "ready_precontact_samples": 0}}
        with (
            patch("dcs_ai_pilot.refueling_trials.time.monotonic", side_effect=lambda: clock[0]),
            patch("dcs_ai_pilot.refueling_trials.time.sleep", side_effect=sleep),
            patch("dcs_ai_pilot.refueling_trials.replay_capture", return_value=capture),
        ):
            report = run_station_trial(Path(directory)/"run", mission=mission, log=log,
                                       tanker_id="test", session=session, client=client,
                                       duration_s=duration_s, confirmation=confirmation)
        return report, session

    def test_station_defaults_to_shadow_and_records_full_readiness_window(self):
        with tempfile.TemporaryDirectory() as directory:
            report, session = self.run_station(directory)
            self.assertEqual(report["status"], "shadow_ready", report["error"])
            self.assertGreater(report["attempts"][0]["station"]["arming_ready_samples"], 0)
            session.arm.assert_not_called()
            session.prepare_refueling_profile.assert_called_once()
            self.assertTrue(session.prepare_refueling_profile.call_args.kwargs["precontact_only"])
            session.disarm.assert_called_once()
            session.stop.assert_called_once()

    def test_live_station_arms_once_and_requires_acknowledged_full_duration(self):
        for fault, ack, expected in ((False, True, "control_completed_station_failed"),
                                     (True, True, "blocked"), (False, False, "blocked")):
            with self.subTest(fault=fault, ack=ack), tempfile.TemporaryDirectory() as directory:
                report, session = self.run_station(directory, confirmation=ARM_CONFIRMATION,
                                                   fault=fault, acknowledgement=ack)
                self.assertEqual(report["status"], expected, report["error"])
                session.arm.assert_called_once_with(ARM_CONFIRMATION)
                self.assertEqual(report["attempts_requested"], 1)
                self.assertFalse(report["armed"])
                self.assertFalse(report["live_dcs_qualified"])
                self.assertFalse(report["station_holding_passed"])
                self.assertEqual(session.practice_action.call_args.args[0], "pause")

    def test_station_rejects_wrong_confirmation_and_unbounded_duration_before_io(self):
        with tempfile.TemporaryDirectory() as directory:
            session = Mock()
            for args in ({"confirmation": "yolo"}, {"confirmation": ARM_CONFIRMATION+" "},
                         {"duration_s": 61}, {"duration_s": float("nan")},
                         {"duration_s": True}, {"duration_s": 0}):
                with self.subTest(args=args), self.assertRaises(ValueError):
                    run_station_trial(Path(directory)/"run", mission=Path("missing.miz"),
                                      log=Path("missing.log"), tanker_id="test",
                                      session=session, **args)
            session.start.assert_not_called()
            session.arm.assert_not_called()
            self.assertFalse((Path(directory)/"run").exists())

    def test_longer_station_window_keeps_one_arm_fault_latch_and_short_shadow(self):
        for confirmation, fault in ((None, False), (ARM_CONFIRMATION, False),
                                    (ARM_CONFIRMATION, True)):
            with self.subTest(confirmation=confirmation, fault=fault):
                with tempfile.TemporaryDirectory() as directory:
                    report, session = self.run_station(
                        directory, confirmation=confirmation, fault=fault, duration_s=60)
                    setup = json.loads((Path(directory)/"run"/"setup.json").read_text())
                    station = report["attempts"][0]["station"]
                self.assertEqual(setup["maximum_control_duration_s"], 60)
                self.assertEqual(setup["duration_s"], 65 if confirmation else 15)
                self.assertEqual(session.arm.call_count, int(confirmation is not None))
                self.assertEqual(session.prepare_refueling_profile.call_args.kwargs[
                    "maximum_duration_s"], 60)
                self.assertTrue(session.prepare_refueling_profile.call_args.kwargs["precontact_only"])
                self.assertFalse(report["armed"])
                self.assertFalse(report["station_holding_passed"])
                if confirmation:
                    self.assertEqual(report["control_duration_completed"], not fault)
                    end_time = station["last_session"]["telemetry"]["model_time_s"]
                    self.assertLess(end_time, 1 if fault else 60.2)
                session.disarm.assert_called_once()
                self.assertEqual(session.practice_action.call_args.args[0], "pause")
    def test_long_radio_shadow_window_has_no_arm_path_and_retains_a_limit(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            session.refueling_setup.return_value = {"dispatched": True}
            result = {"result": "capture_valid", "capture": {
                "door_open_samples": 10, "ready_precontact_samples": 5}}
            with (
                patch("dcs_ai_pilot.refueling_trials.time.monotonic", side_effect=[0, 0, 31]),
                patch("dcs_ai_pilot.refueling_trials.replay_capture", return_value=result),
            ):
                report = run_shadow_trials(Path(directory)/"run", mission=mission, log=log,
                                           tanker_id="test", attempts=1, duration_s=30,
                                           prepare_cockpit=True, call_ready=True,
                                           session=session, client=client)
            self.assertEqual(report["status"], "capture_passed")
            session.arm.assert_not_called()
            for duration, call_ready in ((61, True), (30, False)):
                with self.assertRaises(ValueError):
                    run_shadow_trials(Path(directory)/"rejected", mission=mission, log=log,
                                      tanker_id="test", duration_s=duration,
                                      prepare_cockpit=True, call_ready=call_ready)

    def test_readiness_check_never_arms_or_resets_the_controller(self):
        from dcs_ai_pilot.session import FlightSession

        session = FlightSession()
        self.assertFalse(session.refueling_readiness()["ready"])
        session._refueling_profile = Mock()
        with (
            patch.object(session, "_require_fresh_telemetry_locked", return_value=Mock()),
            patch.object(session, "_arming_failure_locked", return_value=None),
            patch.object(session, "arm") as arm,
        ):
            self.assertTrue(session.refueling_readiness()["ready"])
            self.assertFalse(session._armed)
            arm.assert_not_called()
            session._refueling_profile.begin.assert_not_called()
        with patch.object(session, "_require_fresh_telemetry_locked",
                          side_effect=FlightSessionError("stale")):
            self.assertEqual(session.refueling_readiness()["reason"], "stale")
