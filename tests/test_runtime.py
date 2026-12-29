from __future__ import annotations

import io
import unittest
from concurrent.futures import Future
from contextlib import redirect_stdout
from unittest.mock import Mock, patch

from dcs_ai_pilot.config import RuntimeConfig
from dcs_ai_pilot.models import AxisCommand, FlightDirective
from dcs_ai_pilot.planner import PlannerAuthError, PlannerError
from dcs_ai_pilot.runtime import PilotRuntime
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSessionError
from dcs_ai_pilot.simulator import SimState


class _InlineExecutor:
    def submit(self, fn, *args, **kwargs) -> Future:
        future: Future = Future()
        try:
            future.set_result(fn(*args, **kwargs))
        except Exception as exc:
            future.set_exception(exc)
        return future

    def shutdown(self, **_kwargs) -> None:
        return None


class RuntimeTests(unittest.TestCase):
    def test_cli_consumes_authorization_once_across_a_telemetry_outage(self) -> None:
        session = Mock()
        session.latest_snapshot.return_value = (SimState().telemetry(1), AxisCommand())
        ready = {
            "running": True, "telemetry_fresh": True, "armed": False,
            "simulation_timing": {"compatible_with_control": True},
            "last_disarm_reason": None,
        }
        session.status.side_effect = [
            ready, {**ready, "telemetry_fresh": False},
            {**ready, "last_disarm_reason": "telemetry became stale; re-arm is required"},
        ]
        session.arm.return_value = {**ready, "armed": True}
        runtime = PilotRuntime(
            FlightDirective(90, 15000, 300), armed=True, confirmation=ARM_CONFIRMATION
        )
        with (
            patch("dcs_ai_pilot.runtime.FlightSession", return_value=session),
            patch("dcs_ai_pilot.runtime.time.sleep", side_effect=[None, None, KeyboardInterrupt]),
            redirect_stdout(io.StringIO()),
        ):
            runtime.run()
        session.arm.assert_called_once_with(ARM_CONFIRMATION)
        session.stop.assert_called_once()
        self.assertFalse(runtime.armed)

    def test_cli_requires_explicit_phrase_and_cleans_up_a_failed_session(self) -> None:
        with self.assertRaises(FlightSessionError):
            PilotRuntime(FlightDirective(90, 15000, 300), armed=True)
        session = Mock()
        session.status.return_value = {"running": False, "last_error": "receiver failed"}
        with (
            patch("dcs_ai_pilot.runtime.FlightSession", return_value=session),
            redirect_stdout(io.StringIO()),
            self.assertRaisesRegex(FlightSessionError, "receiver failed"),
        ):
            PilotRuntime(FlightDirective(90, 15000, 300)).run()
        session.stop.assert_called_once()

    def test_runtime_disables_planner_after_consecutive_failures(self) -> None:
        session = Mock()
        session.latest_snapshot.return_value = (SimState().telemetry(1), AxisCommand())
        ready = {
            "running": True, "telemetry_fresh": True, "armed": False,
            "simulation_timing": {"compatible_with_control": True},
            "last_disarm_reason": None,
        }
        session.status.return_value = ready
        planner = Mock()
        planner.plan.side_effect = PlannerError("temporary timeout")
        clock = [0.0]

        def advance_sleep(_seconds: float) -> None:
            clock[0] += 1.0
            if clock[0] >= 10.0:
                raise KeyboardInterrupt

        runtime = PilotRuntime(
            FlightDirective(90, 15000, 300),
            planner=planner,
            config=RuntimeConfig(planner_interval_s=0.1),
            max_planner_failures=3,
        )
        with (
            patch("dcs_ai_pilot.runtime.FlightSession", return_value=session),
            patch("dcs_ai_pilot.runtime.ThreadPoolExecutor", return_value=_InlineExecutor()),
            patch("dcs_ai_pilot.runtime.time.monotonic", side_effect=lambda: clock[0]),
            patch("dcs_ai_pilot.runtime.time.sleep", side_effect=advance_sleep),
            redirect_stdout(io.StringIO()),
        ):
            runtime.run()
        self.assertTrue(runtime.planner_disabled)
        self.assertEqual(planner.plan.call_count, 3)

    def test_runtime_disables_planner_immediately_on_auth_error(self) -> None:
        session = Mock()
        session.latest_snapshot.return_value = (SimState().telemetry(1), AxisCommand())
        session.status.return_value = {
            "running": True, "telemetry_fresh": True, "armed": False,
            "simulation_timing": {"compatible_with_control": True},
            "last_disarm_reason": None,
        }
        planner = Mock()
        planner.plan.side_effect = PlannerAuthError("401 unauthorized")
        clock = [0.0]

        def advance_sleep(_seconds: float) -> None:
            clock[0] += 1.0
            if clock[0] >= 5.0:
                raise KeyboardInterrupt

        runtime = PilotRuntime(
            FlightDirective(90, 15000, 300),
            planner=planner,
            config=RuntimeConfig(planner_interval_s=0.1),
            max_planner_failures=3,
        )
        with (
            patch("dcs_ai_pilot.runtime.FlightSession", return_value=session),
            patch("dcs_ai_pilot.runtime.ThreadPoolExecutor", return_value=_InlineExecutor()),
            patch("dcs_ai_pilot.runtime.time.monotonic", side_effect=lambda: clock[0]),
            patch("dcs_ai_pilot.runtime.time.sleep", side_effect=advance_sleep),
            redirect_stdout(io.StringIO()),
        ):
            runtime.run()
        self.assertTrue(runtime.planner_disabled)
        self.assertEqual(planner.plan.call_count, 1)
