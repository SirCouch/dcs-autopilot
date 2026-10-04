from __future__ import annotations

import unittest

from test_refueling_feed import packet

from dcs_ai_pilot.models import AxisCommand
from dcs_ai_pilot.refueling_shadow import RELAY_MARKER
from dcs_ai_pilot.refueling_simulator import RefuelingPlant
from dcs_ai_pilot.refueling_station import assess_station


class StationEvidenceTests(unittest.TestCase):
    def evidence(self, *, moving=False):
        plant, lines, rows = RefuelingPlant(), [], []
        for sequence in range(81):
            if moving:
                plant.speed = 156
            lines.append(RELAY_MARKER+packet(plant, sequence))
            rows.append({"armed": True, "control_active": True,
                         "control_proof": {"acknowledged": True, "session_matches": True},
                         "telemetry": {"model_time_s": plant.time},
                         "refueling_profile": {"stage": "STABILIZE"}})
            plant.step(AxisCommand(throttle=.6), .05)
        return lines, rows

    def test_independent_stable_motion_and_acknowledgements_are_both_required(self):
        lines, rows = self.evidence()
        result = assess_station(lines, rows, tanker_id="Texaco-1")
        self.assertTrue(result["passed"], result)
        self.assertAlmostEqual(result["longest_stable_dwell_s"], 4)
        # A disarmed preflight candidate can reject a startup frame before the
        # actual authorized controller is reset; that is not an in-flight fault.
        prior = {"armed": False, "refueling_profile": {"stage": "FAULT"}}
        self.assertTrue(assess_station(lines, [prior]+rows, tanker_id="Texaco-1")["passed"])
        for row in rows:
            row["control_proof"]["session_matches"] = False
        self.assertFalse(assess_station(lines, rows, tanker_id="Texaco-1")["passed"])

    def test_acknowledged_drifting_trial_and_breakaway_are_not_station_success(self):
        lines, rows = self.evidence(moving=True)
        result = assess_station(lines, rows, tanker_id="Texaco-1")
        self.assertFalse(result["passed"])
        self.assertGreater(result["maximum_station_error_m"], 20)
        lines, rows = self.evidence()
        rows[3]["refueling_profile"]["stage"] = "BREAKAWAY"
        self.assertFalse(assess_station(lines, rows, tanker_id="Texaco-1")["passed"])

    def test_gaps_and_reversed_time_cannot_manufacture_continuous_dwell(self):
        lines, rows = self.evidence()
        result = assess_station(lines[:35]+lines[45:], rows, tanker_id="Texaco-1")
        self.assertFalse(result["passed"])
        self.assertLess(result["longest_stable_dwell_s"], 3)
        result = assess_station(list(reversed(lines)), rows, tanker_id="Texaco-1")
        self.assertFalse(result["passed"])
        self.assertTrue(result["errors"])

    def test_session_fault_cannot_be_hidden_by_frozen_stabilize_guidance(self):
        lines, rows = self.evidence()
        ended = {"armed": False, "control_active": False,
                 "telemetry": {"model_time_s": 4.05},
                 "refueling_profile": {"stage": "STABILIZE"},
                 "last_disarm_reason": "fresh refueling frame required: age 0.187000s"}
        result = assess_station(lines, rows+[ended], tanker_id="Texaco-1")
        self.assertTrue(result["checks"]["continuous_stable_dwell"])
        self.assertFalse(result["checks"]["no_breakaway_or_fault"])
        self.assertFalse(result["passed"])
        self.assertIn("fresh refueling frame", result["control_interruptions"][0]["reason"])
        ended["last_disarm_reason"] = "refueling trial duration reached; control released"
        self.assertTrue(assess_station(lines, rows+[ended], tanker_id="Texaco-1")["passed"])

    def test_empty_or_shadow_capture_cannot_claim_controlled_station(self):
        lines, rows = self.evidence()
        for row in rows:
            row["armed"] = False
        self.assertFalse(assess_station(lines, rows, tanker_id="Texaco-1")["passed"])
        self.assertFalse(assess_station([], [], tanker_id="Texaco-1")["passed"])
