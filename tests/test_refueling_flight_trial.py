from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import test_refueling_trials
from test_refueling_contact import contact_capture

from dcs_ai_pilot.config import RuntimeConfig
from dcs_ai_pilot.models import Vec3
from dcs_ai_pilot.refueling_calibration import write_calibration
from dcs_ai_pilot.refueling_flight_trial import (
    COMPLETE_REASON,
    _ready_declined,
    _release_check,
    _validate_native_mission_id,
    assess_shadow_freshness,
    assess_shadow_native_timing,
    run_flight_trial,
)
from dcs_ai_pilot.refueling_hook_timing import TIMING_MARKER as HOOK_TIMING_MARKER
from dcs_ai_pilot.refueling_timing import DURATION_FIELDS, TIMING_MARKER
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSessionError

MODULE = "dcs_ai_pilot.refueling_flight_trial"


class RefuelingFlightTrialTests(unittest.TestCase):
    def fixture(self, directory):
        fixture = test_refueling_trials.RefuelingTrialTests().fixture(directory)
        mission, log, client, session = fixture
        session.config = RuntimeConfig()
        session.refueling_setup.return_value = {"dispatched": True}
        return fixture

    def run_trial(self, directory, *, confirmation=None, duration_s=180,
                  outcome="complete", assessment_passed=False, acknowledged=True,
                  arm_error=False, prefixed=False, age_trace=None, native_records=None,
                  straight_passed=None, **trial_options):
        mission, log, client, session = self.fixture(directory)
        clock, armed_at, released, disarm_reason = [0.0], [None], [False], [None]
        session.wait_for_fresh_telemetry.return_value = True
        session.refueling_setup.return_value = {"dispatched": True}
        lifecycle = session.practice_action.side_effect

        def action(name, **kwargs):
            result = lifecycle(name, **kwargs)
            if name == "resume":
                lines = [self.native_timing_line()] if native_records is None else native_records
                with log.open("a", encoding="utf-8") as stream:
                    stream.writelines(line+"\n" for line in lines)
            return result

        session.practice_action.side_effect = action

        def status():
            ended = (outcome not in {"running", "declined"} and armed_at[0] is not None
                     and clock[0]-armed_at[0] >= .2)
            armed = armed_at[0] is not None and not ended and not released[0]
            reason = {"complete": COMPLETE_REASON, "timeout": "refueling trial duration reached",
                      "fault": "fresh refueling frame required"}.get(outcome)
            if prefixed and reason:
                reason = "flight envelope exceeded: "+reason
            stage = "COMPLETE" if ended and outcome == "complete" else "STABILIZE"
            if ended and outcome == "fault":
                stage = "FAULT"
            udp_age, feed_age = age_trace(clock[0]) if age_trace else (.02, .03)
            profile = {"mode": "refuel", "stage": stage, "feed_age_s": feed_age}
            if (outcome == "declined" and armed_at[0] is not None
                    and clock[0]-armed_at[0] >= .1):
                profile.update(self.declined_flight()["refueling_profile"])
                profile["automatic_radio"]["attempts"]["ready"] = armed_at[0]+.04
                profile["observation"].update(
                    model_time=clock[0], clearance_time=armed_at[0]+.08)
            return {
                "armed": armed, "control_active": bool(armed and acknowledged),
                "telemetry": {"model_time_s": clock[0]}, "simulation_timing": {},
                "refueling_profile": profile, "last_error": None,
                "telemetry_age_s": udp_age,
                "last_disarm_reason": disarm_reason[0] if released[0]
                else reason if ended else None,
                "last_axes": {}, "control_proof": {},
            }

        def arm(phrase):
            self.assertEqual(phrase, ARM_CONFIRMATION)
            armed_at[0] = clock[0]
            if arm_error:
                raise FlightSessionError("arming response lost")
            return status()

        def sleep(seconds):
            clock[0] += seconds

        def disarm(reason):
            released[0], disarm_reason[0] = True, reason

        session.status.side_effect = status
        session.arm.side_effect = arm
        session.disarm.side_effect = disarm
        session.refueling_readiness.side_effect = lambda: {
            "ready": clock[0] >= .1, "reason": None, "armed": status()["armed"]}
        capture = {"result": "capture_valid", "capture": {
            "door_open_samples": 8, "ready_precontact_samples": 0}}
        assessment = {"passed": assessment_passed,
                      "straight_sequence_passed": (assessment_passed if straight_passed is None
                                                   else straight_passed),
                      "checks": {}, "evidence": {}, "live_refueling_qualified": False}
        with (
            patch(MODULE+".time.monotonic", side_effect=lambda: clock[0]),
            patch(MODULE+".time.sleep", side_effect=sleep),
            patch(MODULE+".replay_capture", return_value=capture),
            patch(MODULE+".assess_flight", return_value=assessment) as assessor,
        ):
            report = run_flight_trial(
                Path(directory)/"run", mission=mission, log=log, tanker_id="test",
                session=session, client=client, confirmation=confirmation,
                duration_s=duration_s, **trial_options)
        return report, session, clock[0], assessor

    @staticmethod
    def declined_flight():
        return {"refueling_profile": {
            "stage": "WAIT_CLEARANCE",
            "automatic_radio": {"enabled": True, "attempts": {"ready": 8.0}},
            "observation": {"receiver_id": "1", "ready_precontact": True, "contact": False,
                            "clearance": "return_precontact", "clearance_time": 9.0,
                            "model_time": 10.0, "tanker": {"unit_id": "test"}},
        }}

    @staticmethod
    def native_timing_line(**changes):
        record = {"schema": "DCSAI_EXPORT_TIMING/1", "clock": "socket.gettime",
                  "wall_time_s": 1791000000.25, "model_time_s": 1.2,
                  "frames": 15, "control_active": False,
                  **dict.fromkeys(DURATION_FIELDS, .001), **changes}
        return TIMING_MARKER+json.dumps(record)

    def test_default_shadow_prepares_full_profile_and_guarded_radio_without_arming(self):
        with tempfile.TemporaryDirectory() as directory:
            report, session, elapsed, assessor = self.run_trial(directory)
            self.assertEqual(report["status"], "shadow_ready", report["error"])
            self.assertLessEqual(elapsed, 15.02)
            self.assertFalse(report["flight_passed"])
            self.assertFalse(report["live_refueling_qualified"])
            self.assertGreater(report["flight"]["arming_ready_samples"], 0)
            session.arm.assert_not_called()
            session.prepare_refueling_profile.assert_called_once_with(
                "test", str(Path(directory)/"dcs.log"), precontact_only=False,
                maximum_duration_s=180, max_tanker_angular_rate_rps=.035,
                max_tanker_roll_rate_rps=None,
                radio_mission=str((Path(directory)/"fixture.miz").resolve()),
                contact_m=Vec3(-25, -8, 0), target_fuel_gain=None,
                target_fuel_fraction=None, throttle_trim=None)
            setup = json.loads((Path(directory)/"run"/"setup.json").read_text())
            self.assertEqual(setup["contact_geometry"], "synthetic (uncalibrated)")
            self.assertIsNone(setup["contact_calibration"])
            self.assertEqual([call.args[0] for call in session.refueling_setup.call_args_list],
                             ["open"])
            session.disarm.assert_called_once()
            session.stop.assert_called_once()
            assessor.assert_called_once()
            self.assertTrue(report["shadow_native_timing"]["passed"])

    def test_accepted_contact_calibration_reaches_session_manifest_and_assessor(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)/"manual-contact.log"
            source.write_text("\n".join(contact_capture(Vec3(-31.5, -9.5, .4))) + "\n")
            calibration = Path(directory)/"contact.json"
            # The fixture's tanker unit name is "test".
            source.write_text(source.read_text().replace('"Texaco-1"', '"test"'))
            self.assertTrue(write_calibration(source, calibration, tanker_id="test")["accepted"])
            report, session, _, assessor = self.run_trial(
                directory, contact_calibration=calibration, target_fuel_gain=.05)
            kwargs = session.prepare_refueling_profile.call_args.kwargs
            self.assertLess(abs(kwargs["contact_m"].x+31.5), .3)
            self.assertEqual(kwargs["target_fuel_gain"], .05)
            setup = json.loads((Path(directory)/"run"/"setup.json").read_text())
            self.assertEqual(setup["contact_geometry"], "calibrated")
            self.assertEqual(len(setup["contact_calibration"]["sha256"]), 64)
            self.assertEqual(setup["controller_config"]["target_fuel_gain"], .05)
            self.assertEqual(assessor.call_args.kwargs["config"].contact_m, kwargs["contact_m"])

    def test_rejected_calibration_stops_before_any_simulator_mutation(self):
        with tempfile.TemporaryDirectory() as directory:
            bad = Path(directory)/"contact.json"
            bad.write_text(json.dumps({"schema": "DCSAI_REFUEL_CONTACT_CALIBRATION/1",
                                       "accepted": False, "reasons": ["too few"],
                                       "tanker_id": "test"}))
            mission, log, client, session = self.fixture(directory)
            with self.assertRaisesRegex(ValueError, "not accepted"):
                run_flight_trial(Path(directory)/"run", mission=mission, log=log,
                                 tanker_id="test", session=session, client=client,
                                 contact_calibration=bad)
            session.start.assert_not_called()
            session.practice_action.assert_not_called()
            self.assertFalse((Path(directory)/"run").exists())

    def test_straight_scoring_is_explicit_and_turn_scoring_is_the_default(self):
        for require_turn, expected in ((True, False), (False, True)):
            with (self.subTest(require_turn=require_turn),
                  tempfile.TemporaryDirectory() as directory):
                report, _, _, _ = self.run_trial(
                    directory, confirmation=ARM_CONFIRMATION, outcome="complete",
                    assessment_passed=False, straight_passed=True, require_turn=require_turn)
                self.assertEqual(report["flight_passed"], expected, report["error"])
                setup = json.loads((Path(directory)/"run"/"setup.json").read_text())
                self.assertEqual(setup["require_tanker_turn"], require_turn)

    def test_native_stall_blocks_shadow_even_when_host_age_snapshots_stay_fresh(self):
        for field in ("frame_work_s", "frame_gap_s"):
            with self.subTest(field=field), tempfile.TemporaryDirectory() as directory:
                # Beyond the 0.5 s wall-clock hang limit (live hitches were <= 0.31 s).
                native = self.native_timing_line(**{field: .61})
                report, session, _, _ = self.run_trial(
                    directory, duration_s=1, native_records=[native])
                self.assertTrue(report["shadow_freshness"]["passed"])
                self.assertFalse(report["shadow_native_timing"]["passed"])
                self.assertEqual(report["shadow_native_timing"]["stalled_records"], 1)
                self.assertFalse(report["shadow_ready"])
                self.assertEqual(report["status"], "blocked")
                self.assertIn("native frame timing exceeded", report["error"])
                session.arm.assert_not_called()

    def test_missing_or_invalid_native_records_cannot_qualify_shadow(self):
        healthy = self.native_timing_line()
        for records in ([], [TIMING_MARKER+"{broken"],
                        [healthy, self.native_timing_line(frame_work_s=None)]):
            with self.subTest(records=records), tempfile.TemporaryDirectory() as directory:
                report, _, _, _ = self.run_trial(directory, duration_s=1, native_records=records)
                self.assertTrue(report["shadow_freshness"]["passed"])
                self.assertFalse(report["shadow_native_timing"]["passed"])
                self.assertEqual(report["status"], "blocked")

    def test_native_timing_checks_each_record_and_includes_startup_interval_maxima(self):
        healthy = self.native_timing_line(frame_gap_s=.15, frame_work_s=.15)
        self.assertTrue(assess_shadow_native_timing([healthy], max_sample_age_s=.15)["passed"])
        for value in (None, True, -.001, float("nan"), float("inf")):
            with self.subTest(value=value):
                result = assess_shadow_native_timing(
                    [healthy, self.native_timing_line(frame_work_s=value)], max_sample_age_s=.15)
                self.assertFalse(result["passed"])
                json.dumps(result, allow_nan=False)
        legacy = json.loads(healthy.split(TIMING_MARKER, 1)[1])
        del legacy["frame_work_s"]
        result = assess_shadow_native_timing(
            [healthy, TIMING_MARKER+json.dumps(legacy)], max_sample_age_s=.15)
        self.assertEqual(result["incomplete_frame_work_records"], 1)
        self.assertFalse(result["passed"])
        startup = self.native_timing_line(model_time_s=.25, frame_work_s=.2)
        result = assess_shadow_native_timing([startup, healthy], max_sample_age_s=.15)
        self.assertFalse(result["passed"])
        self.assertEqual(result["first_stall"]["model_time_s"], .25)

    def test_later_stale_age_rejects_shadow_despite_earlier_ready_samples(self):
        for stale_feed in (False, True):
            def ages(now, stale_feed=stale_feed):
                return ((.02, .6) if stale_feed else (.6, .03)) if now >= .4 else (.02, .03)

            with self.subTest(stale_feed=stale_feed), tempfile.TemporaryDirectory() as directory:
                report, session, _, _ = self.run_trial(directory, duration_s=1, age_trace=ages)
                self.assertEqual(report["status"], "blocked")
                self.assertGreater(report["flight"]["arming_ready_samples"], 0)
                self.assertFalse(report["shadow_ready"])
                self.assertFalse(report["shadow_freshness"]["passed"])
                self.assertIn("stale or invalid", report["error"])
                field = "feed_age_s" if stale_feed else "telemetry_age_s"
                self.assertGreater(report["shadow_freshness"]["age_failures"][field]["stale"], 0)
                session.arm.assert_not_called()

    def test_shadow_freshness_excludes_settling_but_not_later_geometry_faults(self):
        rows = [
            {"arming_check": {"ready": False}, "telemetry_age_s": None,
             "refueling_profile": {"feed_age_s": .9}},
            {"arming_check": {"ready": True}, "telemetry_age_s": .1,
             "refueling_profile": {"feed_age_s": .15}},
            {"arming_check": {"ready": False}, "telemetry_age_s": .12,
             "refueling_profile": {"stage": "FAULT", "feed_age_s": .14}},
        ]
        result = assess_shadow_freshness(rows, max_sample_age_s=.15)
        self.assertTrue(result["passed"])
        self.assertEqual(result["initial_rows_excluded"], 1)
        self.assertEqual(result["rows_checked"], 2)
        rows[-1]["refueling_profile"]["feed_age_s"] = .151
        result = assess_shadow_freshness(rows, max_sample_age_s=.15)
        self.assertFalse(result["passed"])
        self.assertEqual(result["failed_rows"], 1)
        self.assertEqual(result["first_failure"]["row_index"], 2)
        self.assertEqual(result["maxima_s"]["feed_age_s"], .151)

    def test_shadow_freshness_fails_closed_on_invalid_ages_and_missing_readiness(self):
        for field in ("telemetry_age_s", "feed_age_s"):
            for invalid in (None, True, "0.01", -.01, float("nan"), float("inf")):
                with self.subTest(field=field, invalid=invalid):
                    row = {"arming_check": {"ready": True}, "telemetry_age_s": .01,
                           "refueling_profile": {"feed_age_s": .02}}
                    target = row if field == "telemetry_age_s" else row["refueling_profile"]
                    target[field] = invalid
                    result = assess_shadow_freshness([row], max_sample_age_s=.15)
                    self.assertFalse(result["passed"])
                    self.assertEqual(result["age_failures"][field]["invalid"], 1)
                    json.dumps(result, allow_nan=False)
        self.assertFalse(assess_shadow_freshness([], max_sample_age_s=.15)["passed"])
        self.assertFalse(assess_shadow_freshness(
            [{"arming_check": {"ready": False}}], max_sample_age_s=.15)["passed"])
        with self.assertRaises(ValueError):
            assess_shadow_freshness([], max_sample_age_s=float("nan"))

    def test_wrong_confirmation_and_invalid_bounds_refused_before_any_io(self):
        with tempfile.TemporaryDirectory() as directory:
            session = Mock()
            for args in ({"confirmation": "yolo"}, {"confirmation": ARM_CONFIRMATION+" "},
                         {"duration_s": 241}, {"duration_s": 0}, {"duration_s": True},
                         {"duration_s": float("nan")}, {"wait_ready_s": -1},
                         {"wait_ready_s": True}, {"max_tanker_angular_rate_rps": .041}):
                with self.subTest(args=args), self.assertRaises(ValueError):
                    run_flight_trial(Path(directory)/"run", mission=Path("missing.miz"),
                                     log=Path("missing.log"), tanker_id="test",
                                     session=session, **args)
            session.start.assert_not_called()
            session.arm.assert_not_called()
            self.assertFalse((Path(directory)/"run").exists())

    def test_normal_completion_requires_independent_pass_and_one_acknowledged_arm(self):
        for passed, ack, prefixed in ((True, True, False), (True, True, True),
                                      (False, True, False), (True, False, False)):
            with (self.subTest(passed=passed, ack=ack, prefixed=prefixed),
                  tempfile.TemporaryDirectory() as directory):
                report, session, _, _ = self.run_trial(
                    directory, confirmation=ARM_CONFIRMATION, assessment_passed=passed,
                    acknowledged=ack, prefixed=prefixed)
                self.assertEqual(report["flight_passed"], passed and ack)
                self.assertEqual(report["status"], "flight_passed" if passed and ack
                                 else "blocked", report["error"])
                session.arm.assert_called_once_with(ARM_CONFIRMATION)
                self.assertTrue(report["flight"]["normal_completion"])
                self.assertFalse(report["armed"])
                self.assertFalse(report["live_refueling_qualified"])
                self.assertIsNone(report["shadow_freshness"])
                self.assertIsNone(report["shadow_native_timing"])
                self.assertEqual(session.practice_action.call_args.args[0], "pause")
                session.disarm.assert_called_once()
                session.stop.assert_called_once()

    def test_timeout_fault_and_arm_exception_never_retry_or_count_as_success(self):
        for outcome, arm_error in (("timeout", False), ("fault", False), ("complete", True)):
            with (self.subTest(outcome=outcome, arm_error=arm_error),
                  tempfile.TemporaryDirectory() as directory):
                report, session, elapsed, _ = self.run_trial(
                    directory, confirmation=ARM_CONFIRMATION, outcome=outcome,
                    assessment_passed=True, arm_error=arm_error)
                self.assertEqual(report["status"], "blocked")
                self.assertFalse(report["flight_passed"])
                self.assertLess(elapsed, 1)
                session.arm.assert_called_once_with(ARM_CONFIRMATION)
                self.assertEqual(session.practice_action.call_args.args[0], "pause")
                session.stop.assert_called_once()
                self.assertGreaterEqual(session.disarm.call_count, 1)
                if outcome == "timeout":
                    self.assertEqual(report["flight"]["termination"], "control_time_expired")
                if arm_error:
                    self.assertEqual(report["error"], "arming response lost")

    def test_readiness_is_not_polled_after_the_arm_attempt(self):
        with tempfile.TemporaryDirectory() as directory:
            report, session, elapsed, _ = self.run_trial(
                directory, confirmation=ARM_CONFIRMATION, duration_s=1,
                outcome="running", assessment_passed=True)
            session.arm.assert_called_once_with(ARM_CONFIRMATION)
            # Ready at clock 0.1 with 20 ms polling: about six polls, then none
            # for the remaining ~6 s of armed capture.
            self.assertLessEqual(session.refueling_readiness.call_count, 7)
            self.assertGreater(elapsed, 5)
            rows = [json.loads(line) for line in
                    (Path(directory)/"run"/"attempt-001-session.ndjson").read_text().splitlines()]
            armed_rows = [row for row in rows if row["armed"]]
            self.assertGreater(len(armed_rows), 1)
            # The arming iteration records the readiness that triggered it.
            self.assertIs(armed_rows[0]["arming_check"]["ready"], True)
            self.assertTrue(all(row["arming_check"]["ready"] is None for row in armed_rows[1:]))

    def test_capture_deadline_disarms_before_pause_without_retry_or_success(self):
        with tempfile.TemporaryDirectory() as directory:
            duration_s = 1
            report, session, elapsed, _ = self.run_trial(
                directory, confirmation=ARM_CONFIRMATION, duration_s=duration_s,
                outcome="running", assessment_passed=True)

            self.assertGreaterEqual(elapsed, duration_s+5)
            self.assertLessEqual(elapsed, duration_s+5+.021)
            self.assertEqual(report["status"], "blocked")
            self.assertFalse(report["flight_passed"])
            self.assertFalse(report["flight"]["normal_completion"])
            self.assertEqual(report["flight"]["termination"], "capture_time_expired")
            # The coordinator must withdraw authority even when the underlying
            # session has not independently released control at its time limit.
            self.assertTrue(report["flight"]["last_session"]["armed"])
            session.arm.assert_called_once_with(ARM_CONFIRMATION)
            calls = session.mock_calls
            disarm_index = next(i for i, call in enumerate(calls) if call[0] == "disarm")
            pause_index = next(i for i, call in enumerate(calls)
                               if call[0] == "practice_action" and call.args[0] == "pause")
            self.assertLess(disarm_index, pause_index)
            self.assertEqual(calls[disarm_index].args[0], "bounded refueling flight capture ended")
            self.assertFalse(session.status()["armed"])
            self.assertEqual([call.args[0] for call in session.refueling_setup.call_args_list],
                             ["open"])
            self.assertEqual([call.args[0] for call in session.practice_action.call_args_list],
                             ["reset", "resume", "pause", "pause"])
            session.stop.assert_called_once()

    def test_native_ready_decline_ends_one_attempt_with_disarmed_terminal_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            report, session, elapsed, _ = self.run_trial(
                directory, confirmation=ARM_CONFIRMATION, outcome="declined",
                assessment_passed=True)
            self.assertLess(elapsed, 1)
            self.assertEqual(report["status"], "blocked")
            self.assertFalse(report["flight_passed"])
            self.assertEqual(report["flight"]["termination"], "ready_declined")
            terminal = report["flight"]["last_session"]
            self.assertFalse(terminal["armed"])
            self.assertFalse(terminal["control_active"])
            self.assertIn("tanker returned receiver to precontact", terminal["last_disarm_reason"])
            self.assertGreater(report["flight"]["control_acknowledged_samples"], 0)
            session.arm.assert_called_once_with(ARM_CONFIRMATION)
            calls = session.mock_calls
            disarm_index = next(i for i, call in enumerate(calls) if call[0] == "disarm")
            pause_index = next(i for i, call in enumerate(calls)
                               if call[0] == "practice_action" and call.args[0] == "pause")
            self.assertLess(disarm_index, pause_index)
            self.assertEqual([call.args[0] for call in session.refueling_setup.call_args_list],
                             ["open"])
            self.assertEqual([call.args[0] for call in session.practice_action.call_args_list],
                             ["reset", "resume", "pause", "pause"])
            session.stop.assert_called_once()
            saved = [json.loads(line) for line in
                     (Path(directory)/"run"/"attempt-001-session.ndjson").read_text().splitlines()]
            self.assertEqual(saved[-1], terminal)

    def test_ready_decline_requires_current_post_dispatch_rejection_at_precontact(self):
        for stage in ("STABILIZE", "WAIT_CLEARANCE"):
            flight = self.declined_flight()
            flight["refueling_profile"]["stage"] = stage
            self.assertTrue(_ready_declined(flight, "test"))

        invalid = [
            (("stage",), stage) for stage in ("CLOSURE", "CONTACT", "BREAKAWAY", "SEPARATE")
        ] + [
            (("observation", "tanker", "unit_id"), "other-tanker"),
            (("observation", "contact"), True),
            (("observation", "contact"), None),
            (("observation", "ready_precontact"), False),
            (("observation", "clearance"), "cleared"),
            (("automatic_radio", "enabled"), False),
            (("observation", "clearance_time"), 7.9),  # Before this Ready dispatch.
            (("observation", "clearance_time"), 10.1),  # From a future timeline.
            (("observation", "model_time"), 130.0),  # Rejection is no longer current.
            (("automatic_radio", "attempts", "ready"), -1),
        ]
        for path in (("automatic_radio", "attempts", "ready"),
                     ("observation", "clearance_time"), ("observation", "model_time")):
            invalid.extend((path, value) for value in
                           (None, True, "9", float("nan"), float("inf"), -float("inf")))
        for path, value in invalid:
            with self.subTest(path=path, value=value):
                flight = self.declined_flight()
                target = flight["refueling_profile"]
                for key in path[:-1]:
                    target = target[key]
                target[path[-1]] = value
                self.assertFalse(_ready_declined(flight, "test"))

    def test_wrong_lifecycle_never_resets_or_arms(self):
        for changed in ({"mission": "elsewhere.miz"}, {"offline": False},
                        {"aircraft_present": False}, {"loading": True}, {"paused": False}):
            with self.subTest(changed=changed), tempfile.TemporaryDirectory() as directory:
                mission, log, client, session = self.fixture(directory)
                client.request.return_value.update(changed)
                report = run_flight_trial(Path(directory)/"run", mission=mission, log=log,
                                          tanker_id="test", session=session, client=client,
                                          confirmation=ARM_CONFIRMATION)
                self.assertEqual(report["status"], "blocked")
                session.practice_action.assert_not_called()
                session.arm.assert_not_called()
                session.disarm.assert_called_once()
                session.stop.assert_called_once()

    def test_release_in_contact_requires_a_confirmed_bridge_disconnect(self):
        engaged = {"refueling_profile": {"release": {"stage": "TRANSFER",
                                                     "contact_observed": True}}}
        clear = {"refueling_profile": {"release": {"stage": "WAIT_CLEARANCE",
                                                   "contact_observed": False}}}
        self.assertFalse(_release_check(clear, None)["required"])
        self.assertTrue(_release_check(clear, None)["passed"])
        self.assertTrue(_release_check({}, None)["passed"])
        for outcome in ("disconnected", "not_in_contact", "door_closed"):
            check = _release_check(engaged, {"acknowledged": True, "refueling_release": outcome})
            self.assertTrue(check["required"] and check["passed"], outcome)
        for bridge in (None, {"acknowledged": False, "reason": "timeout"},
                       {"acknowledged": True, "refueling_release": None},
                       {"acknowledged": True, "refueling_release": "failed"},
                       {"acknowledged": True, "refueling_release": "unavailable"}):
            check = _release_check(engaged, bridge)
            self.assertFalse(check["passed"], bridge)
            self.assertIn("may remain attached", check["reason"])

    def test_native_mission_identity_preserves_wire_limit_and_generation_digit_boundary(self):
        _validate_native_mission_id("x"*158, 1)  # Exactly 160 characters.
        _validate_native_mission_id("x"*158, 9)
        _validate_native_mission_id("x"*157, 9, pending_reset=True)
        for mission, generation, pending_reset in (("x"*159, 1, False),
                                                   ("x"*158, 9, True)):
            with (self.subTest(generation=generation, pending_reset=pending_reset),
                  self.assertRaisesRegex(ValueError, "shorten the mission path.*160")):
                _validate_native_mission_id(mission, generation, pending_reset=pending_reset)
        for generation in (True, -1, 1.0, float("nan"), float("inf"), "1", None):
            with self.subTest(generation=generation), self.assertRaisesRegex(ValueError, "integer"):
                _validate_native_mission_id("test.miz", generation, pending_reset=True)

    def test_overlength_next_native_identity_prevents_all_simulator_mutations(self):
        for identity_length in (160, 161):
            with self.subTest(length=identity_length), tempfile.TemporaryDirectory() as directory:
                original, log, client, session = self.fixture(directory)
                generation = 9
                # Include a character that expands when casefolded: the hook
                # emits the exact native filename, not the comparison key.
                stem_length = identity_length-len("10:")-len(str(Path(directory).resolve()))-5
                mission = Path(directory)/("\u00df"+"x"*(stem_length-1)+".miz")
                mission.write_bytes(original.read_bytes())
                mission.with_suffix(".json").write_bytes(original.with_suffix(".json").read_bytes())
                client.request.return_value.update(
                    mission=str(mission.resolve()), generation=generation)
                self.assertEqual(len(f"10:{mission.resolve()}"), identity_length)
                with patch.object(self, "fixture", return_value=(mission, log, client, session)):
                    report, _, _, _ = self.run_trial(
                        directory, duration_s=1,
                        confirmation=ARM_CONFIRMATION if identity_length == 161 else None)
                session.arm.assert_not_called()
                if identity_length == 161:
                    self.assertEqual(report["status"], "blocked")
                    self.assertIn("shorten the mission path", report["error"])
                    session.practice_action.assert_not_called()
                    session.refueling_setup.assert_not_called()
                    session.prepare_refueling_profile.assert_not_called()
                    self.assertFalse(report["arm_attempted"])
                else:
                    self.assertEqual(report["status"], "shadow_ready", report["error"])
                    self.assertEqual(session.practice_action.call_args_list[0].args[0], "reset")
                    self.assertEqual(report["generation"], 10)
                session.stop.assert_called_once()

    def test_exclusive_port_and_fixture_hash_checked_before_dcs_mutation(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            session.start.side_effect = OSError("port owned")
            report = run_flight_trial(Path(directory)/"run", mission=mission, log=log,
                                      tanker_id="test", session=session, client=client)
            self.assertEqual(report["status"], "blocked")
            client.request.assert_not_called()
            session.practice_action.assert_not_called()
            session.disarm.assert_not_called()
            session.stop.assert_not_called()
            session.start.reset_mock()
            mission.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "hash"):
                run_flight_trial(Path(directory)/"rejected", mission=mission, log=log,
                                 tanker_id="test", session=session, client=client)
            session.start.assert_not_called()

    def test_post_resume_udp_is_required_before_profile_or_arm(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            session.wait_for_fresh_telemetry.return_value = False
            report = run_flight_trial(Path(directory)/"run", mission=mission, log=log,
                                      tanker_id="test", session=session, client=client,
                                      confirmation=ARM_CONFIRMATION)
            self.assertEqual(report["status"], "blocked")
            self.assertIn("fresh post-resume", report["error"])
            session.prepare_refueling_profile.assert_not_called()
            session.arm.assert_not_called()
            session.disarm.assert_called_once()
            session.stop.assert_called_once()
            self.assertEqual(session.practice_action.call_args.args[0], "pause")

    def test_tail_written_during_pause_is_preserved_for_independent_assessment(self):
        with tempfile.TemporaryDirectory() as directory:
            mission, log, client, session = self.fixture(directory)
            lifecycle = session.practice_action.side_effect
            clock = [0.0]
            timing_line = self.native_timing_line()
            hook_line = HOOK_TIMING_MARKER+json.dumps({
                "schema": "DCSAI_REFUEL_HOOK_TIMING/1", "clock": "socket.gettime",
                "wall_time_s": 1000, "model_time_s": 1, "frames": 1,
                "work_s": .020, "install_s": .015, "observer_s": .001,
                "prepare_s": .001, "capture_s": .001,
            })

            def action(name, **kwargs):
                result = lifecycle(name, **kwargs)
                if name == "pause":
                    with log.open("a") as stream:
                        stream.write(timing_line+"\n"+hook_line+"\n")
                return result

            def sleep(seconds):
                clock[0] += seconds

            session.practice_action.side_effect = action
            session.status.return_value = {
                "armed": False, "control_active": False,
                "refueling_profile": {"stage": "STABILIZE", "feed_age_s": .02},
                "telemetry_age_s": .01,
                "telemetry": {"model_time_s": 1}, "last_error": None,
                "last_disarm_reason": None}
            session.wait_for_fresh_telemetry.return_value = True
            session.refueling_setup.return_value = {"dispatched": True}
            session.refueling_readiness.return_value = {"ready": True, "reason": None}
            capture = {"result": "capture_valid", "capture": {"door_open_samples": 1}}
            with (
                patch(MODULE+".time.monotonic", side_effect=lambda: clock[0]),
                patch(MODULE+".time.sleep", side_effect=sleep),
                patch(MODULE+".replay_capture", return_value=capture),
                patch(MODULE+".assess_flight", return_value={"passed": False}) as assessor,
            ):
                report = run_flight_trial(Path(directory)/"run", mission=mission, log=log,
                                          tanker_id="test", duration_s=1,
                                          session=session, client=client)
            self.assertEqual(report["status"], "shadow_ready", report["error"])
            lines = assessor.call_args.args[0]
            self.assertEqual(lines, [timing_line, hook_line])
            self.assertEqual(report["hook_timing"]["records"], 1)
            self.assertEqual(report["hook_timing"]["maxima_s"]["work_s"], .020)
            session.arm.assert_not_called()
            self.assertEqual([call.args[0] for call in session.refueling_setup.call_args_list],
                             ["open"])
            setup = json.loads((Path(directory)/"run"/"setup.json").read_text())
            self.assertEqual(setup["maximum_arm_attempts"], 0)
