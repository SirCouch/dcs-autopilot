from __future__ import annotations

import unittest
from unittest.mock import Mock, patch

from dcs_ai_pilot.practice import PracticeError
from dcs_ai_pilot.session import ARM_CONFIRMATION
from scripts import live_al_dhafra_landing as runner


class LandingRunnerTests(unittest.TestCase):
    def test_break_probe_disarms_then_resets_and_pauses_without_rearming(self) -> None:
        self.practice_client.request.return_value.update({
            "paused": True, "aircraft_present": True, "player_unit": "3", "reset_state": "idle",
        })
        downwind = {
            **self.ready, "armed": True, "dcs_control_acknowledged": True,
            "telemetry": {"heading_deg": 307.9, "bank_deg": -24.0, "pitch_deg": 6.0,
                          "altitude_ft_agl": 1460, "vertical_speed_fpm": -300, "airspeed_kts": 220},
            "runway_relative": {"runway": {"heading_deg": 127.9}},
            "overhead_recovery": {"guidance": {"control_stage": "DOWNWIND"}},
        }
        turn = {**downwind, "overhead_recovery": {"guidance": {"control_stage": "BREAK"}}}
        session = Mock()
        session.status.side_effect = [self.ready, turn, downwind]
        with (
            patch.object(runner, "FlightSession", return_value=session),
            patch.object(runner, "emit") as emit,
            patch.object(runner.time, "sleep"),
        ):
            result = runner.run(True, ARM_CONFIRMATION, reset_after=True,
                                resume_before=True, break_only=True)
        self.assertEqual(result, 0)
        session.disarm.assert_called_once_with("break probe completed")
        session.land_at_airport.assert_called_once()
        self.assertEqual([call.args[0] for call in session.practice_action.call_args_list],
                         ["resume", "reset", "pause"])
        emit.assert_any_call("BREAK_PROBE_COMPLETE", downwind)
        session.stop.assert_called_once()

    def test_reset_preflight_runs_before_resume_so_arming_is_prompt(self) -> None:
        """The air start dives ~1,000 fpm/s; no hook round trip after resume."""
        self.practice_client.request.return_value.update({
            "paused": True, "aircraft_present": True, "player_unit": "1", "reset_state": "idle",
        })
        order: list[str] = []
        reply = self.practice_client.request.return_value
        self.practice_client.request.side_effect = (
            lambda *args: order.append("practice request") or reply
        )
        session = Mock()
        session.practice_action.side_effect = lambda action: order.append(action) or {}
        session.land_at_airport.side_effect = lambda *args: order.append("arm") or {}
        session.status.side_effect = [self.ready, {
            "armed": False, "dcs_control_acknowledged": True,
            "last_disarm_reason": "landing profile completed and aircraft stopped",
        }]
        with (
            patch.object(runner, "FlightSession", return_value=session),
            patch.object(runner, "emit"),
        ):
            runner.run(True, ARM_CONFIRMATION, reset_after=True, resume_before=True)
        self.assertEqual(order[order.index("resume") + 1], "arm")

    def test_break_probe_waits_for_reciprocal_heading_and_stable_downwind(self) -> None:
        status = {
            "dcs_control_acknowledged": True,
            "telemetry": {"heading_deg": 180, "bank_deg": 20, "pitch_deg": 5,
                          "altitude_ft_agl": 1500, "vertical_speed_fpm": 0, "airspeed_kts": 220},
            "runway_relative": {"runway": {"heading_deg": 0}},
            "overhead_recovery": {"guidance": {"control_stage": "DOWNWIND"}},
        }
        self.assertTrue(runner.break_probe_ready(status))
        for field, value in (("heading_deg", 0), ("bank_deg", 45), ("pitch_deg", 20),
                             ("altitude_ft_agl", 800), ("vertical_speed_fpm", 2500),
                             ("airspeed_kts", 170), ("bank_deg", None)):
            with self.subTest(field=field):
                self.assertFalse(runner.break_probe_ready({
                    **status, "telemetry": {**status["telemetry"], field: value},
                }))
        self.assertFalse(runner.break_probe_ready({**status, "dcs_control_acknowledged": False}))

    def test_local_resume_precedes_readiness_and_always_pauses_after_failure(self) -> None:
        self.practice_client.request.return_value = {
            "offline": True, "loading": False, "mission": "practice.miz",
            "paused": True, "aircraft_present": True, "player_unit": "1", "reset_state": "idle",
        }
        session = Mock()
        session.status.return_value = self.ready
        session.land_at_airport.side_effect = ValueError("unsafe startup sink")
        with (
            patch.object(runner, "FlightSession", return_value=session),
            patch.object(runner, "emit"),
        ):
            self.assertEqual(runner.run(True, ARM_CONFIRMATION, resume_before=True), 2)
        actions = [call.args[0] for call in session.practice_action.call_args_list]
        self.assertEqual(actions, ["resume", "pause"])
        calls = [call[0] for call in session.method_calls]
        self.assertLess(calls.index("practice_action"), calls.index("status"))
        session.land_at_airport.assert_called_once()
        session.stop.assert_called_once()

    def test_local_resume_refuses_an_empty_or_unpaused_cockpit(self) -> None:
        for invalid in ({"aircraft_present": False}, {"paused": False}, {"player_unit": ""}):
            self.practice_client.request.return_value = {
                "offline": True, "loading": False, "mission": "practice.miz",
                "paused": True, "aircraft_present": True, "player_unit": "1",
                "reset_state": "idle", **invalid,
            }
            session = Mock()
            with (
                self.subTest(invalid=invalid),
                patch.object(runner, "FlightSession", return_value=session),
                patch.object(runner, "emit"),
            ):
                self.assertEqual(runner.run(True, ARM_CONFIRMATION, resume_before=True), 2)
            session.practice_action.assert_not_called()
            session.land_at_airport.assert_not_called()
            session.stop.assert_called_once()

    def setUp(self) -> None:
        self.ready = {
            "telemetry_fresh": True, "telemetry_controllable": True, "aircraft": "F-16C_50",
            "mission_state_fresh": True,
            "mission": {"runway": None, "nearby_runway_catalog": {"count": 12}},
            "simulation_timing": {"compatible_with_control": True},
        }
        practice = patch.object(runner, "PracticeClient")
        self.practice_client = practice.start().return_value
        self.addCleanup(practice.stop)
        # Never touch the real logs/ directory from a test.
        rotation = patch.object(runner, "rotate_large_log")
        rotation.start()
        self.addCleanup(rotation.stop)
        self.practice_client.request.return_value = {
            "offline": True, "loading": False, "mission": "practice.miz", "reset_available": True,
        }

    def test_runner_leaves_zoom_climb_handoff_to_the_shared_session(self) -> None:
        ready = self.ready
        zoom = {
            **ready,
            "armed": True,
            "dcs_control_acknowledged": True,
            "telemetry": {
                "altitude_ft_agl": 808.0,
                "vertical_speed_fpm": 11_251.0,
                "bank_deg": 0.0,
            },
            "overhead_recovery": {"guidance": {"control_stage": "GO_AROUND"}},
        }
        recovered = {
            **zoom,
            "armed": False,
            "last_disarm_reason": "go-around stabilized; pilot takeover required",
        }
        session = Mock()
        session.status.side_effect = [ready, zoom, recovered]
        with (
            patch.object(runner, "FlightSession", return_value=session),
            patch.object(runner, "emit") as emit,
            patch.object(runner.time, "sleep"),
        ):
            result = runner.run(True, ARM_CONFIRMATION, airbase="Test Airport", runway="27")
        self.assertEqual(result, 2)
        session.land_at_airport.assert_called_once_with(
            ARM_CONFIRMATION, "Test Airport", "27", "auto"
        )
        # A zoom through the old 800-ft gate must remain under session control.
        session.disarm.assert_not_called()
        session.stop.assert_called_once()
        emit.assert_any_call("STATUS", zoom)
        emit.assert_any_call("DISARMED", recovered)

    def test_reset_after_attempt_runs_once_and_never_rearms(self) -> None:
        for reset_fails in (False, True):
            session = Mock()
            session.status.side_effect = [
                self.ready,
                {
                    "armed": False, "dcs_control_acknowledged": False,
                    "last_disarm_reason": "go-around stabilized",
                },
            ]
            if reset_fails:
                session.practice_action.side_effect = PracticeError("reset test failure")
            with (
                patch.object(runner, "FlightSession", return_value=session),
                patch.object(runner, "emit") as emit,
            ):
                result = runner.run(True, ARM_CONFIRMATION, reset_after=True)
            self.assertEqual(result, 2)
            session.land_at_airport.assert_called_once()
            session.arm.assert_not_called()
            session.practice_action.assert_called_once_with("reset")
            session.stop.assert_called_once()
            self.assertIn("RESET_FAILED" if reset_fails else "RESET_READY", [
                call.args[0] for call in emit.call_args_list
            ])

    def test_completed_landing_is_preserved_and_paused(self) -> None:
        self.practice_client.request.return_value.update({
            "paused": True, "aircraft_present": True, "player_unit": "1", "reset_state": "idle",
        })
        session = Mock()
        session.status.side_effect = [self.ready, {
            "armed": False, "dcs_control_acknowledged": True,
            "last_disarm_reason": "landing profile completed and aircraft stopped",
        }]
        with (
            patch.object(runner, "FlightSession", return_value=session),
            patch.object(runner, "emit"),
        ):
            result = runner.run(True, ARM_CONFIRMATION, reset_after=True, resume_before=True)
        self.assertEqual(result, 0)
        self.assertEqual(
            [call.args[0] for call in session.practice_action.call_args_list],
            ["resume", "pause"],
        )
        session.stop.assert_called_once()

    def test_shadow_preflight_failure_and_interrupt_do_not_reset_mission(self) -> None:
        for kind in ("shadow", "preflight", "interrupt"):
            session = Mock()
            session.status.side_effect = [
                self.ready,
                KeyboardInterrupt(),
            ]
            if kind == "preflight":
                session.land_at_airport.side_effect = ValueError("arming denied")
            with (
                patch.object(runner, "FlightSession", return_value=session),
                patch.object(runner, "emit"),
            ):
                if kind == "interrupt":
                    with self.assertRaises(KeyboardInterrupt):
                        runner.run(True, ARM_CONFIRMATION, reset_after=True)
                else:
                    runner.run(kind != "shadow", ARM_CONFIRMATION, reset_after=True)
            session.practice_action.assert_not_called()
            session.stop.assert_called_once()

    def test_missing_reset_hook_refuses_before_arming(self) -> None:
        self.practice_client.request.side_effect = PracticeError("hook unavailable")
        session = Mock()
        session.status.return_value = self.ready
        with (
            patch.object(runner, "FlightSession", return_value=session),
            patch.object(runner, "emit"),
        ):
            self.assertEqual(runner.run(True, ARM_CONFIRMATION, reset_after=True), 2)
        session.land_at_airport.assert_not_called()
        session.practice_action.assert_not_called()
        session.stop.assert_called_once()

    def test_shadow_runner_only_prepares_live_runway_geometry(self) -> None:
        session = Mock()
        session.status.return_value = self.ready
        with (
            patch.object(runner, "FlightSession", return_value=session),
            patch.object(runner, "emit"),
        ):
            self.assertEqual(runner.run(False), 0)
        session.prepare_overhead_recovery.assert_called_once_with("", "", "auto")
        session.land_at_airport.assert_not_called()
        session.arm.assert_not_called()
        session.stop.assert_called_once()

    def test_heartbeat_without_cockpit_waits_before_shadow_preparation(self) -> None:
        session = Mock()
        session.status.side_effect = [
            {**self.ready, "telemetry_controllable": False, "aircraft": None}, self.ready,
        ]
        with (
            patch.object(runner, "FlightSession", return_value=session),
            patch.object(runner, "emit"), patch.object(runner.time, "sleep") as sleep,
        ):
            self.assertEqual(runner.run(False), 0)
        sleep.assert_called_once()
        session.prepare_overhead_recovery.assert_called_once()
        session.land_at_airport.assert_not_called()

    def test_heartbeat_or_wrong_aircraft_times_out_without_arming_or_resetting(self) -> None:
        for invalid in (
            {"telemetry_controllable": False, "aircraft": None},
            {"aircraft": "A-10C"}, {"telemetry_controllable": False},
            {"mission": None},
            {"mission": {"runway": None, "nearby_runway_catalog": {"count": 0}}},
        ):
            session = Mock()
            session.status.return_value = {**self.ready, **invalid}
            with (
                self.subTest(invalid=invalid),
                patch.object(runner, "FlightSession", return_value=session),
                patch.object(runner, "emit") as emit,
                patch.object(runner.time, "sleep"),
                patch.object(runner.time, "monotonic", side_effect=[0, 1, 2, 3, 4, 5.1]),
            ):
                self.assertEqual(runner.run(True, ARM_CONFIRMATION, reset_after=True), 2)
            session.prepare_overhead_recovery.assert_not_called()
            session.land_at_airport.assert_not_called()
            session.practice_action.assert_not_called()
            session.stop.assert_called_once()
            self.assertIn("occupied F-16 cockpit", emit.call_args.args[1])

    def test_fresh_mission_heartbeat_waits_for_actual_runway_geometry(self) -> None:
        for available in (
            self.ready["mission"],
            {"runway": {"name": "Al Dhafra AFB RWY 13"}, "nearby_runway_catalog": {"count": 0}},
        ):
            session = Mock()
            session.status.side_effect = [
                {**self.ready, "mission": {
                    "active": False, "reason": "F16LT not loaded", "runway": None,
                    "nearby_runway_catalog": {"count": 0},
                }},
                {**self.ready, "mission": available},
            ]
            with (
                self.subTest(available=available),
                patch.object(runner, "FlightSession", return_value=session),
                patch.object(runner, "emit"), patch.object(runner.time, "sleep") as sleep,
            ):
                self.assertEqual(runner.run(False), 0)
            sleep.assert_called_once()
            session.prepare_overhead_recovery.assert_called_once()
            session.land_at_airport.assert_not_called()


class LogRotationTests(unittest.TestCase):
    def test_large_logs_are_archived_before_a_run(self) -> None:
        import tempfile
        from pathlib import Path

        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "live_landing_trace.ndjson"
            log.write_text("x" * 50)
            self.assertIsNone(runner.rotate_large_log(log, limit_bytes=100))
            self.assertTrue(log.exists())
            archive = runner.rotate_large_log(log, limit_bytes=10)
            self.assertFalse(log.exists())
            self.assertTrue(archive.name.startswith("live_landing_trace_"))
            self.assertEqual(archive.read_text(), "x" * 50)
