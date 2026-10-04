from __future__ import annotations

import json
import unittest

from dcs_ai_pilot.refueling_timing import (
    DURATION_FIELDS,
    TIMING_MARKER,
    analyze_export_timing,
    parse_export_timing,
)


class ExportTimingTests(unittest.TestCase):
    def record(self, **changes):
        return {"schema": "DCSAI_EXPORT_TIMING/1", "clock": "socket.gettime",
                "wall_time_s": 1791000000.25, "model_time_s": 41.4,
                "frames": 15, "control_active": False,
                **dict.fromkeys(DURATION_FIELDS, 0.0),
                "frame_gap_s": .21, "frame_model_gap_s": .21, **changes}

    def test_separates_native_callback_durations_and_python_observed_age(self):
        upstream = self.record(previous_before_s=.18)
        between = self.record(wall_time_s=1791000001.3, model_time_s=42.45,
                              frame_gap_s=.25, frame_model_gap_s=.25)
        result = analyze_export_timing(
            ["2026-10-03 log: " + TIMING_MARKER+json.dumps(row) for row in (upstream, between)],
            [{"recorded_monotonic_s": 100, "telemetry_age_s": .01,
              "refueling_profile": {"feed_age_s": .02}},
             {"recorded_monotonic_s": 100.2, "telemetry_age_s": .19,
              "refueling_profile": {"feed_age_s": .18}}])
        self.assertTrue(result["available"])
        self.assertFalse(result["authority"])
        self.assertEqual(result["records"], 2)
        self.assertEqual(result["maxima_s"]["previous_before_s"], .18)
        self.assertEqual(result["maxima_s"]["pilot_before_s"], 0)
        self.assertEqual(result["largest_frame_gaps"][0], between)
        self.assertEqual(result["maximum_recorded_udp_age_s"], .19)
        self.assertAlmostEqual(result["maximum_recorded_status_gap_s"], .2)

    def test_missing_timing_does_not_imply_zero_latency(self):
        result = analyze_export_timing(["ordinary log line"])
        self.assertFalse(result["available"])
        self.assertIsNone(result["maxima_s"]["frame_gap_s"])
        self.assertIsNone(result["maximum_recorded_udp_age_s"])
        old = self.record()
        del old["frame_work_s"], old["between_callbacks_s"]
        legacy = analyze_export_timing([TIMING_MARKER+json.dumps(old)])
        self.assertTrue(legacy["available"])
        self.assertIsNone(legacy["maxima_s"]["frame_work_s"])
        self.assertEqual(legacy["longest_frames"], [])

    def test_native_frame_stall_is_visible_without_a_later_frame(self):
        row = self.record(frame_gap_s=.01, frame_model_gap_s=.01,
                          frame_work_s=.21, between_callbacks_s=.208)
        result = analyze_export_timing([TIMING_MARKER+json.dumps(row)])
        self.assertEqual(result["maxima_s"]["frame_gap_s"], .01)
        self.assertEqual(result["maxima_s"]["frame_work_s"], .21)
        self.assertEqual(result["longest_frames"], [row])

    def test_timing_schema_rejects_malformed_or_nonfinite_fields(self):
        changes = [{"clock": "unknown"}, {"schema": "DCSAIPilot"},
                   {"frames": True}, {"frames": 0}, {"control_active": 1}]
        for field in ("wall_time_s", "model_time_s", *DURATION_FIELDS):
            changes.extend({field: value} for value in
                           (True, -1, float("nan"), float("inf"), 10**400))
            if field not in {"frame_work_s", "between_callbacks_s"}:
                changes.append({field: None})
        for change in changes:
            with self.subTest(change=change), self.assertRaises(ValueError):
                parse_export_timing(json.dumps(self.record(**change)))
        result = analyze_export_timing([TIMING_MARKER+"{broken"])
        self.assertFalse(result["available"])
        self.assertEqual(len(result["errors"]), 1)


if __name__ == "__main__":
    unittest.main()
