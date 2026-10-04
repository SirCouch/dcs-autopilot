from __future__ import annotations

import copy
import json
import math
import unittest
from dataclasses import asdict, replace
from unittest.mock import patch

from test_refueling_feed import packet

from dcs_ai_pilot.models import Vec3
from dcs_ai_pilot.refueling import add, scale
from dcs_ai_pilot.refueling_control import RefuelingConfig
from dcs_ai_pilot.refueling_flight_assessment import assess_flight
from dcs_ai_pilot.refueling_shadow import RELAY_MARKER
from dcs_ai_pilot.refueling_simulator import RefuelingPlant

_COMPLETE = "refueling separation complete; control released"


class FlightAssessmentTests(unittest.TestCase):
    def fixture(self, *, turn=True):
        """Construct observations independently of controller transition logic."""
        plant, lines, rows = RefuelingPlant(), [], []
        for sequence in range(341):
            timestamp = sequence/20
            plant.time = timestamp
            plant.tanker_heading = math.radians(min(8, max(0, timestamp-6)*2) if turn else 0)
            plant.heading = plant.tanker_heading
            tanker = plant.tanker()
            if timestamp <= 4:
                position, stage = Vec3(-65, -12, 0), "STABILIZE"
            elif timestamp < 6:
                fraction = (timestamp-4)/2
                position = Vec3(-65+40*fraction, -12+4*fraction, 0)
                stage = "CLOSURE"
            elif timestamp < 11:
                position, stage = Vec3(-25, -8, 0), "CONTACT" if timestamp < 8 else "TRANSFER"
            elif timestamp <= 11.1:
                position, stage = Vec3(-25, -8, 0), "DISCONNECT"
            elif timestamp < 13.5:
                fraction = (timestamp-11.1)/2.4
                position = Vec3(-25-85*fraction, -8-20*fraction, 0)
                stage = "SEPARATE"
            else:
                position, stage = Vec3(-110, -28, 0), "SEPARATE"
            plant.position = add(tanker.position_m, tanker.to_world(position))
            data = json.loads(packet(plant, sequence, ready=timestamp >= 4))
            data.update(source="DCS_refueling_hook", hook_version=5,
                        radio_observer_available=True, contact=6 <= timestamp <= 11.1,
                        door_open=timestamp <= 11.1,
                        fuel_fraction=.84+min(.014, max(0, timestamp-6)*.003),
                        clearance="cleared" if timestamp >= 4 else "unknown",
                        clearance_time=3.95 if timestamp >= 4 else None)
            data["ownship"]["velocity_mps"] = asdict(scale(tanker.forward, plant.speed))
            lines.append(RELAY_MARKER+json.dumps(data))
            rows.append({"armed": True, "control_active": True,
                         "control_proof": {"acknowledged": True, "session_matches": True,
                                           "session_suffix": "abc123"},
                         "telemetry": {"model_time_s": timestamp},
                         "refueling_profile": {
                             "stage": stage, "released": False,
                             "guidance": {"disconnect_requested": stage == "DISCONNECT"}}})
        rows.append({"armed": False, "control_active": False,
                     "last_disarm_reason": _COMPLETE,
                     "telemetry": {"model_time_s": 17.05},
                     "refueling_profile": {"stage": "COMPLETE", "released": True}})
        return lines, rows

    def assess(self, lines, rows):
        return assess_flight(lines, rows, tanker_id="Texaco-1")

    def alter(self, lines, predicate, update):
        result = []
        for line in lines:
            data = json.loads(line.split(RELAY_MARKER)[1])
            if predicate(data):
                update(data)
            result.append(RELAY_MARKER+json.dumps(data))
        return result

    def test_complete_independent_sequence_passes_without_claiming_qualification(self):
        lines, rows = self.fixture()
        with patch("socket.socket", side_effect=AssertionError("assessment opened a socket")):
            report = self.assess(lines, rows)
        self.assertTrue(report["passed"], report)
        self.assertTrue(report["straight_sequence_passed"])
        self.assertFalse(report["live_refueling_qualified"])
        self.assertAlmostEqual(report["evidence"]["observed_precontact_dwell_s"], 4)
        self.assertAlmostEqual(report["evidence"]["precontact_dwell_lower_bound_s"], 3.85)
        self.assertEqual(report["evidence"]["ready_observation_uncertainty_s"], .15)
        self.assertGreaterEqual(report["evidence"]["heading_change_during_transfer_deg"], 5)
        self.assertAlmostEqual(report["evidence"]["contact_offset_m"]["x"]["median"], -25)
        # Exact prefixed session completion is accepted, not substring matches.
        rows[-1]["last_disarm_reason"] = "flight envelope exceeded: "+_COMPLETE
        self.assertTrue(self.assess(lines, rows)["passed"])

    def test_stations_and_fuel_target_come_from_the_trial_configuration(self):
        lines, rows = self.fixture()
        # The fixture transfers 0.014; a relative target is scored as a gain.
        for gain, expected in ((.012, True), (.02, False)):
            with self.subTest(gain=gain):
                report = assess_flight(lines, rows, tanker_id="Texaco-1",
                                       config=RefuelingConfig(target_fuel_gain=gain))
                self.assertEqual(
                    report["checks"]["filtered_fuel_target_before_disconnect"], expected)
                self.assertEqual(report["evidence"]["fuel_target"], {"gain": gain})
        # A different configured precontact station is not credited for a hold
        # flown at the old synthetic one.
        moved = replace(RefuelingConfig(), precontact_m=Vec3(-58, -12, 0))
        report = assess_flight(lines, rows, tanker_id="Texaco-1", config=moved)
        self.assertFalse(report["checks"]["stable_precontact_before_ready"])
        self.assertEqual(report["evidence"]["scored_stations_m"]["precontact"], [-58, -12, 0])

    def test_straight_sequence_does_not_claim_tanker_turn_success(self):
        lines, rows = self.fixture(turn=False)
        report = self.assess(lines, rows)
        self.assertTrue(report["straight_sequence_passed"], report)
        self.assertFalse(report["passed"])
        self.assertFalse(report["checks"]["fuel_transfer_during_tanker_turn"])

    def test_no_fuel_single_noise_spike_step_and_discontinuity_fail(self):
        lines, rows = self.fixture()
        for kind in ("none", "spike", "step", "discontinuity", "too_little"):
            with self.subTest(kind=kind):
                def change(data, kind=kind):
                    t = data["model_time"]
                    data["fuel_fraction"] = {
                        "none": .84, "spike": .86 if t == 9 else .84,
                        "step": .854 if t >= 9 else .84,
                        "discontinuity": data["fuel_fraction"] + (.05 if t >= 9 else 0),
                        "too_little": .84+max(0, t-6)*.0001,
                    }[kind]
                report = self.assess(self.alter(lines, lambda _: True, change), rows)
                self.assertFalse(report["passed"])
                self.assertFalse(report["checks"]["sustained_fuel_gain"], report)

    def test_fuel_gain_without_filtered_target_does_not_complete(self):
        lines, rows = self.fixture()
        changed = self.alter(lines, lambda _: True,
                             lambda d: d.update(fuel_fraction=d["fuel_fraction"]-.1))
        report = self.assess(changed, rows)
        self.assertTrue(report["checks"]["sustained_fuel_gain"])
        self.assertFalse(report["checks"]["filtered_fuel_target_before_disconnect"])
        self.assertFalse(report["passed"])

    def test_ready_clearance_and_modern_bound_observer_are_required(self):
        lines, rows = self.fixture()
        changes = ({"ready_precontact": False}, {"hook_version": 4},
                   {"radio_observer_available": False}, {"source": "synthetic"},
                   {"clearance_time": 0}, {"clearance": "unknown", "clearance_time": None})
        for change in changes:
            with self.subTest(change=change):
                changed = self.alter(lines, lambda d: d["model_time"] >= 4,
                                     lambda d, change=change: d.update(change))
                self.assertFalse(self.assess(changed, rows)["passed"])
        # The first bound Ready frame may follow its native clearance by <=150 ms.
        changed = self.alter(lines, lambda d: d["model_time"] >= 4,
                             lambda d: d.update(clearance_time=3.85))
        self.assertTrue(self.assess(changed, rows)["passed"])

    def test_precontact_requires_three_continuous_seconds_before_ready(self):
        lines, rows = self.fixture()
        changed = self.alter(lines, lambda d: d["model_time"] < 1.5,
                             lambda d: d["ownship"]["position_m"].update(y=3980))
        report = self.assess(changed, rows)
        self.assertFalse(report["checks"]["stable_precontact_before_ready"])
        self.assertFalse(report["passed"])

    def test_changed_session_and_future_clearance_cannot_authorize_approach(self):
        lines, rows = self.fixture()
        changed = copy.deepcopy(rows)
        changed[120]["control_proof"]["session_suffix"] = "def456"
        self.assertFalse(self.assess(lines, changed)["passed"])
        changed = copy.deepcopy(rows)
        for row in changed:
            if row["refueling_profile"]["stage"] == "CLOSURE":
                row["refueling_profile"]["observation"] = {"model_time": 3.9}
                break
        report = self.assess(lines, changed)
        self.assertFalse(report["checks"]["native_ready_and_fresh_clearance_before_closure"])
        self.assertFalse(report["passed"])

    def test_forward_approach_without_current_permission_fails(self):
        lines, rows = self.fixture()
        changed = self.alter(lines, lambda d: d["model_time"] == 5,
                             lambda d: d.update(clearance="unknown", clearance_time=None))
        report = self.assess(changed, rows)
        self.assertFalse(report["checks"]["no_forward_approach_without_permission"])
        self.assertFalse(report["passed"])

    def test_closure_decision_timestamp_matches_runtime_paired_udp_envelope(self):
        lines, rows = self.fixture()
        for delta, valid in ((.10, True), (.16, False), (-.10, True), (-.16, False)):
            changed = copy.deepcopy(rows)
            first_closure = next(row for row in changed
                                 if row["refueling_profile"]["stage"] == "CLOSURE")
            first_closure["refueling_profile"]["observation"] = {
                "model_time": first_closure["telemetry"]["model_time_s"]+delta}
            with self.subTest(delta=delta):
                report = self.assess(lines, changed)
                self.assertEqual(report["checks"]["valid_independent_capture"], valid, report)
                self.assertEqual(report["passed"], valid, report)

    def test_contact_loss_or_unknown_contact_cannot_be_hidden_by_complete(self):
        lines, rows = self.fixture()
        for value in (False, None):
            with self.subTest(contact=value):
                changed = self.alter(lines, lambda d: d["model_time"] == 9,
                                     lambda d, value=value: d.update(contact=value))
                report = self.assess(changed, rows)
                self.assertFalse(report["checks"]["continuous_contact_through_transfer"])
                self.assertFalse(report["passed"])

    def test_acknowledgements_and_session_matching_cannot_bridge_a_control_gap(self):
        lines, rows = self.fixture()
        for kind in ("no_ack", "no_session", "lost_control", "missing_rows"):
            modified = copy.deepcopy(rows)
            if kind == "missing_rows":
                modified = [r for r in modified if not 8 < r["telemetry"]["model_time_s"] < 8.4]
            elif kind == "lost_control":
                modified[100]["control_active"] = False
            else:
                key = "acknowledged" if kind == "no_ack" else "session_matches"
                for row in modified[:-1]:
                    row["control_proof"][key] = False
            with self.subTest(kind=kind):
                report = self.assess(lines, modified)
                self.assertFalse(report["checks"]["continuous_acknowledged_control"])
                self.assertFalse(report["passed"])

    def test_fault_rearm_breakaway_and_timer_completion_fail(self):
        lines, rows = self.fixture()
        for kind in ("error", "rearm", "breakaway", "timer", "active", "unreleased"):
            modified = copy.deepcopy(rows)
            if kind == "error":
                modified[100]["last_error"] = "telemetry stale"
            elif kind == "rearm":
                released = copy.deepcopy(modified[-1])
                released["telemetry"]["model_time_s"] = 5
                modified.insert(101, released)
            elif kind == "breakaway":
                modified[100]["refueling_profile"]["stage"] = "BREAKAWAY"
            elif kind == "timer":
                modified[-1]["last_disarm_reason"] = (
                    "refueling trial duration reached; control released")
            elif kind == "active":
                modified[-1]["control_active"] = True
            else:
                modified[-1]["refueling_profile"]["released"] = False
            with self.subTest(kind=kind):
                self.assertFalse(self.assess(lines, modified)["passed"])

    def test_dedicated_disconnect_native_release_and_stable_separation_required(self):
        lines, rows = self.fixture()
        for kind in ("no_intent", "no_release", "door_open", "not_separated", "ends_unstable"):
            changed, modified = lines, copy.deepcopy(rows)
            if kind == "no_intent":
                for row in modified[:-1]:
                    row["refueling_profile"]["guidance"]["disconnect_requested"] = False
            else:
                def change(d, kind=kind):
                    if kind == "no_release":
                        d["contact"] = True
                    elif kind == "door_open":
                        d["door_open"] = True
                    elif kind == "not_separated" or d["model_time"] == 17:
                        d["ownship"]["position_m"]["y"] += 10
                changed = self.alter(lines, lambda d: d["model_time"] > 11.1, change)
            with self.subTest(kind=kind):
                self.assertFalse(self.assess(changed, modified)["passed"])

    def test_observation_gaps_reordering_identity_changes_and_malformed_data_fail(self):
        lines, rows = self.fixture()
        # A 0.35 s gap is within the runtime's accepted feed interval (0.304 s
        # live); 0.6 s exceeds it.
        self.assertTrue(self.assess(lines[:100]+lines[106:], rows)["checks"][
            "continuous_observations"])
        cases = [lines[:100]+lines[111:], lines[:100]+[lines[99]]+lines[100:],
                 list(reversed(lines)), lines+[RELAY_MARKER+"{}"],
                 self.alter(lines, lambda d: d["model_time"] == 8,
                            lambda d: d.update(receiver_id="different")),
                 self.alter(lines, lambda d: d["model_time"] == 8,
                            lambda d: d.update(mission_id="different"))]
        for index, changed in enumerate(cases):
            with self.subTest(index=index):
                self.assertFalse(self.assess(changed, rows)["passed"])
        self.assertFalse(self.assess([], [])["passed"])

    def test_turn_after_transfer_does_not_supply_missing_fuel_turn_evidence(self):
        lines, rows = self.fixture(turn=False)
        # Changing heading only after disconnect must not qualify the contact turn.
        changed = self.alter(lines, lambda d: d["model_time"] > 11.1,
                             lambda d: d["tanker"].update(
                                 forward={"x": 0, "y": 0, "z": 1},
                                 right={"x": -1, "y": 0, "z": 0}))
        report = self.assess(changed, rows)
        self.assertFalse(report["checks"]["fuel_transfer_during_tanker_turn"])
        self.assertFalse(report["passed"])
