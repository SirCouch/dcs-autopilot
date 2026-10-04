from __future__ import annotations

import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from dcs_ai_pilot.refueling_feed import parse_frame
from dcs_ai_pilot.refueling_hook_timing import (
    DURATION_FIELDS,
    SCHEMA,
    TIMING_MARKER,
    analyze_hook_timing,
    encode_hook_timing,
    parse_hook_timing,
)


class RefuelingHookTimingTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("texlua"), "texlua is required for Lua/Python parity")
    def test_actual_lua_timing_packets_match_python_without_changing_capture_fixture(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as temporary:
            capture = Path(temporary)/"refueling.json"
            timing = Path(temporary)/"refueling-hook-timing.ndjson"
            result = subprocess.run(
                [shutil.which("texlua"), str(root/"dcs/verify_refueling_hook.lua"),
                 str(root/"dcs/DCSAIPilotRefuelingHook.lua"), str(capture), str(timing)],
                capture_output=True, text=True, check=False, timeout=30)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            frame = parse_frame(capture.read_text(encoding="utf-8"), 0)
            self.assertEqual(frame.observation.source, "DCS_refueling_hook")
            records = [parse_hook_timing(line)
                       for line in timing.read_text(encoding="utf-8").splitlines()]
        self.assertGreaterEqual(len(records), 4)
        self.assertGreaterEqual(max(record["install_s"] for record in records), .02)
        self.assertGreaterEqual(max(record["capture_s"] for record in records), .0279)
        self.assertTrue(any(record["work_s"] < .001 for record in records))
        self.assertTrue(all(record["frames"] > 0 for record in records))
        self.assertEqual({record["clock"] for record in records}, {"socket.gettime"})

    def record(self, **changes):
        return {"schema": SCHEMA, "clock": "socket.gettime",
                "wall_time_s": 1791000000.25, "model_time_s": 8.3, "frames": 20,
                **dict.fromkeys(DURATION_FIELDS, .001), **changes}

    def line(self, record):
        return "2026-10-03 INFO hook: "+TIMING_MARKER+encode_hook_timing(record)

    def test_delayed_install_is_reported_without_summing_independent_window_maxima(self):
        install = self.record(work_s=.21, install_s=.18, observer_s=.10,
                              prepare_s=.09, capture_s=.12)
        capture = self.record(wall_time_s=1791000001.25, model_time_s=9.3,
                              work_s=.24, capture_s=.22)
        result = analyze_hook_timing([self.line(install), self.line(capture)])
        self.assertEqual(result["status"], "available")
        self.assertTrue(result["available"])
        self.assertTrue(result["valid"])
        self.assertFalse(result["authority"])
        self.assertEqual(result["records"], 2)
        self.assertEqual(result["maxima_s"], {
            "work_s": .24, "install_s": .18, "observer_s": .10,
            "prepare_s": .09, "capture_s": .22})
        self.assertGreater(sum(result["maxima_s"].values()), result["maxima_s"]["work_s"])
        self.assertEqual(result["largest_work_windows"], [capture, install])
        self.assertIn("do not sum", result["measurement_semantics"])
        self.assertIn("do not identify the exact time", result["measurement_semantics"])

    def test_missing_and_partially_invalid_evidence_never_imply_clean_zero_work(self):
        missing = analyze_hook_timing(["ordinary DCS log", ""])
        self.assertEqual(missing["status"], "missing")
        self.assertFalse(missing["available"])
        self.assertFalse(missing["valid"])
        self.assertEqual(missing["maxima_s"], dict.fromkeys(DURATION_FIELDS))
        self.assertEqual(missing["largest_work_windows"], [])
        malformed = TIMING_MARKER+'{"schema":"DCSAI_REFUEL_HOOK_TIMING/1"}'
        mixed = analyze_hook_timing([self.line(self.record()), malformed])
        self.assertEqual(mixed["status"], "invalid")
        self.assertTrue(mixed["available"])
        self.assertFalse(mixed["valid"])
        self.assertFalse(mixed["authority"])
        self.assertEqual(mixed["records"], 1)
        self.assertEqual(mixed["invalid_records"], 1)
        self.assertIn("incomplete", mixed["errors"][0])

    def test_fixture_encoding_roundtrips_and_validates_without_mutating_source(self):
        original = self.record()
        before = dict(original)
        encoded = encode_hook_timing(original)
        self.assertNotIn(TIMING_MARKER, encoded)
        self.assertEqual(parse_hook_timing(encoded), original)
        self.assertEqual(parse_hook_timing(encoded.encode("utf-8")), original)
        self.assertEqual(original, before)
        for record in (self.record(work_s=float("nan")), self.record(frames=0),
                       self.record(capture_s=None), {"authority": True}):
            with self.subTest(record=record), self.assertRaises(ValueError):
                encode_hook_timing(record)

    def test_strict_fields_numbers_and_clock_reject_unknown_or_invalid_evidence(self):
        for field in ("wall_time_s", "model_time_s", *DURATION_FIELDS):
            for value in (-1, True, None, "0.1", float("nan"), float("inf"),
                          -float("inf"), 10**400):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    parse_hook_timing(json.dumps(self.record(**{field: value})))
        for value in (0, -1, True, 1.0, None):
            with self.subTest(frames=value), self.assertRaisesRegex(ValueError, "positive integer"):
                parse_hook_timing(json.dumps(self.record(frames=value)))
        for changed in ({"clock": "unknown"}, {"schema": "other"}, {"extra": 1}):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                parse_hook_timing(json.dumps(self.record(**changed)))
        for field in self.record():
            record = self.record()
            del record[field]
            with self.subTest(missing=field), self.assertRaisesRegex(ValueError, "incomplete"):
                parse_hook_timing(json.dumps(record))
        duplicate = encode_hook_timing(self.record())[:-1]+',"work_s":0.2}'
        with self.assertRaisesRegex(ValueError, "duplicate"):
            parse_hook_timing(duplicate)
        for packet in ("{broken", "[]", b"\xff", " "*16_385, None):
            with self.subTest(packet_type=type(packet)), self.assertRaises(ValueError):
                parse_hook_timing(packet)

    def test_reset_ordering_does_not_invent_a_generation_or_claim_peak_timestamp(self):
        before = self.record(model_time_s=100, wall_time_s=200, work_s=.2)
        after = self.record(model_time_s=.1, wall_time_s=199, work_s=.01)
        result = analyze_hook_timing([self.line(before), self.line(after)])
        self.assertTrue(result["valid"])
        self.assertFalse(result["model_time_ordering_checked"])
        self.assertEqual(result["largest_work_windows"], [before, after])

    def test_errors_are_bounded_without_hiding_the_total_invalid_count(self):
        result = analyze_hook_timing([TIMING_MARKER+"{broken"]*25)
        self.assertEqual(result["status"], "invalid")
        self.assertEqual(result["invalid_records"], 25)
        self.assertEqual(len(result["errors"]), 20)
        self.assertFalse(result["valid"])
        self.assertFalse(result["available"])
        self.assertEqual(result["maxima_s"], dict.fromkeys(DURATION_FIELDS))


if __name__ == "__main__":
    unittest.main()
