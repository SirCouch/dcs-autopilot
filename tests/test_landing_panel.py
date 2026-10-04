from __future__ import annotations

import unittest
from unittest.mock import Mock

from dcs_ai_pilot.landing_panel import LandingPanel, landing_enabled
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSessionError


class LandingPanelTests(unittest.TestCase):
    def test_button_requires_phrase_and_fresh_disarmed_f16_state(self) -> None:
        status = {
            "running": True, "armed": False, "telemetry_fresh": True,
            "mission_state_fresh": True, "aircraft": "F-16C_50",
            "simulation_timing": {"compatible_with_control": True},
        }
        self.assertTrue(landing_enabled(status, ARM_CONFIRMATION))
        self.assertFalse(landing_enabled(status, "yes"))
        for change in (
            {"running": False}, {"armed": True}, {"telemetry_fresh": False},
            {"mission_state_fresh": False}, {"aircraft": "A-10C"},
            {"simulation_timing": {"compatible_with_control": False}},
        ):
            with self.subTest(change=change):
                self.assertFalse(landing_enabled({**status, **change}, ARM_CONFIRMATION))

    def test_button_consumes_phrase_and_calls_shared_landing_action(self) -> None:
        panel = LandingPanel.__new__(LandingPanel)
        panel.session = Mock()
        panel.session.land_at_airport.return_value = {
            "overhead_recovery": {"reference": {"runway_selection": {
                "runway": {"name": "Selected Airport RWY 27"}
            }}}
        }
        panel.confirmation = Mock()
        panel.confirmation.get.return_value = ARM_CONFIRMATION
        panel.airport = Mock()
        panel.airport.get.return_value = ""
        panel.runway = Mock()
        panel.runway.get.return_value = ""
        panel.side = Mock()
        panel.side.get.return_value = "left"
        panel.land_button = Mock()
        panel.message = Mock()
        panel.land()
        panel.session.land_at_airport.assert_called_once_with(ARM_CONFIRMATION, "", "", "left")
        panel.confirmation.set.assert_called_with("")
        panel.session.land_at_airport.side_effect = FlightSessionError("runway state is stale")
        panel.land()
        self.assertIn("did not start", panel.message.configure.call_args.kwargs["text"])
        panel.session.arm.assert_not_called()

    def test_disarm_and_close_reach_shared_session(self) -> None:
        panel = LandingPanel.__new__(LandingPanel)
        panel._closed = False
        panel.session = Mock()
        panel.root = Mock()
        panel.confirmation = Mock()
        panel.message = Mock()
        panel.disarm()
        panel.session.disarm.assert_called_once()
        panel.close()
        panel.close()
        panel.session.stop.assert_called_once()
        panel.root.destroy.assert_called_once()
