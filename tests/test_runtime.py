from __future__ import annotations

import io
import unittest
from contextlib import redirect_stdout
from threading import RLock
from unittest.mock import Mock, patch

from dcs_ai_pilot.models import AxisCommand, FlightDirective
from dcs_ai_pilot.runtime import PilotRuntime
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSessionError
from dcs_ai_pilot.simulator import SimState


class RuntimeTests(unittest.TestCase):
    def test_cli_consumes_authorization_once_across_a_telemetry_outage(self) -> None:
        session = Mock()
        session._lock = RLock()
        session._latest = SimState().telemetry(1)
        session._last_command = AxisCommand()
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
