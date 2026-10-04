from __future__ import annotations

import json
import tempfile
import unittest
from dataclasses import asdict, replace
from pathlib import Path
from unittest.mock import patch

from dcs_ai_pilot.models import AxisCommand
from dcs_ai_pilot.refueling import encode_refueling
from dcs_ai_pilot.refueling_feed import RefuelingFeed, parse_frame, watch
from dcs_ai_pilot.refueling_shadow import RELAY_MARKER
from dcs_ai_pilot.refueling_simulator import RefuelingPlant


def packet(plant, sequence, *, ready=True):
    obs = replace(plant.observation(sequence, clearance="unknown"), ready_precontact=ready)
    data = json.loads(encode_refueling(obs))
    own = plant.telemetry(sequence)
    data["ownship"] = {
        "source": "DCSAIPilot", "kind": "telemetry", "version": 2,
        "aircraft": own.aircraft, "sequence": sequence, "model_time": own.model_time,
        "position_m": asdict(own.position_m), "velocity_mps": asdict(own.velocity_mps),
        "angular_velocity_rps": asdict(own.angular_velocity_rps),
        "attitude_rad": {"heading": own.heading_rad, "pitch": own.pitch_rad, "bank": own.bank_rad},
        "ias_mps": own.ias_mps, "tas_mps": own.tas_mps, "agl_m": own.agl_m,
        "vertical_speed_mps": own.vertical_speed_mps, "gear": {"nose": 0, "right": 0, "left": 0},
    }
    return json.dumps(data)


class RefuelingFeedTests(unittest.TestCase):
    def test_no_historical_replay_partial_lines_and_freshness(self):
        plant = RefuelingPlant()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "dcs.log"
            old = RELAY_MARKER + packet(plant, 0) + "\n"
            path.write_text(old, encoding="utf-8")
            feed = RefuelingFeed(path, plant.observation(0).tanker.unit_id)
            try:
                self.assertIsNone(feed.poll(now=10))
                with self.assertRaisesRegex(ValueError, "fresh"):
                    feed.require_fresh(now=10)
                plant.step(AxisCommand(throttle=.6), .05)
                line = RELAY_MARKER + packet(plant, 1)
                with path.open("a", encoding="utf-8") as stream:
                    stream.write(line)
                self.assertIsNone(feed.poll(now=10.01))
                with path.open("a", encoding="utf-8") as stream:
                    stream.write("\n")
                self.assertEqual(feed.poll(now=10.02).observation.sequence, 1)
                self.assertEqual(feed.require_fresh(now=10.1).observation.sequence, 1)
                with self.assertRaisesRegex(ValueError, "fresh"):
                    feed.require_fresh(now=10.18)
                with path.open("a", encoding="utf-8") as stream:
                    stream.write(old)
                with self.assertRaisesRegex(ValueError, "timeline"):
                    feed.poll(now=10.2)
                self.assertIsNone(feed.latest)
                with self.assertRaisesRegex(ValueError, "latched"):
                    feed.poll(now=10.21)
            finally:
                feed.close()

    def test_mismatched_aircraft_and_timeline_rejected(self):
        plant = RefuelingPlant()
        for key, value in (("model_time", 20), ("aircraft", "A-10C")):
            data = json.loads(packet(plant, 1))
            data["ownship"][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                parse_frame(json.dumps(data), 10)

    def test_log_truncation_latches_fault(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "dcs.log"
            path.write_text("old data\n")
            feed = RefuelingFeed(path, "Tanker")
            try:
                path.write_text("")
                with self.assertRaisesRegex(ValueError, "truncated"):
                    feed.poll()
            finally:
                feed.close()

    def test_shadow_waits_for_observed_ready_and_never_opens_a_socket(self):
        plant, elapsed, sequence = RefuelingPlant(), 0.0, 0
        with tempfile.TemporaryDirectory() as directory:
            path, output = Path(directory) / "dcs.log", Path(directory) / "watch.ndjson"
            path.write_text("")

            def advance(_delay):
                nonlocal elapsed, sequence
                elapsed += .05
                sequence += 1
                plant.step(AxisCommand(throttle=.6), .05)
                with path.open("a", encoding="utf-8") as stream:
                    row = packet(plant, sequence, ready=elapsed >= .15)
                    stream.write(RELAY_MARKER + row + "\n")

            with (
                patch("dcs_ai_pilot.refueling_feed.time.monotonic", side_effect=lambda: elapsed),
                patch("dcs_ai_pilot.refueling_feed.time.sleep", side_effect=advance),
                patch("socket.socket", side_effect=AssertionError("shadow opened a socket")),
            ):
                report = watch(path, output, tanker_id=plant.observation(0).tanker.unit_id,
                               duration_s=.4)
            self.assertIsNone(report["error"], report)
            self.assertFalse(report["armed"])
            records = [json.loads(line) for line in output.read_text().splitlines()]
            self.assertEqual(records[0]["stage"], "WAIT_READY_PRECONTACT")
            self.assertEqual(records[-1]["stage"], "STABILIZE")
            self.assertTrue(all(row["armed"] is False for row in records))
