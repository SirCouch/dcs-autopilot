"""Tanker discovery at any range (refueling hook v6) and the read-only MCP tool."""

from __future__ import annotations

import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from dcs_ai_pilot import mcp_server
from dcs_ai_pilot.tanker_directory import (
    MARKER,
    TankerDirectorySource,
    latest_tanker_directory,
    parse_tanker_directory,
)


def directory_line(model_time: float, tankers: list[dict]) -> str:
    record = {
        "schema": "DCSAI_TANKERS/1", "mission_id": "1:test.miz", "model_time": model_time,
        "receiver_position_m": {"x": 0, "y": 4000, "z": 0}, "tankers": tankers,
    }
    return "INFO    SCRIPTING (Main): " + MARKER + json.dumps(record) + "\n"


def tanker(unit_id: str, aircraft: str, north: float, distance: float) -> dict:
    return {
        "unit_id": unit_id, "aircraft": aircraft, "callsign": unit_id + "11",
        "position_m": {"x": north, "y": 7600, "z": 0},
        "velocity_mps": {"x": 0, "y": 0, "z": 200}, "forward": {"x": 0, "y": 0, "z": 1},
        "distance_m": distance,
    }


class TankerDirectoryTests(unittest.TestCase):
    def test_summary_orders_by_distance_and_explains_compatibility(self) -> None:
        line = directory_line(50.0, [
            tanker("Shell", "KC135MPRS", 90_000, 90_000),
            tanker("Arco", "KC-135", 180_000, 180_000),
        ])
        directory = parse_tanker_directory(line.split(MARKER, 1)[1])
        summary = directory.summary()
        self.assertEqual([row["unit_id"] for row in summary["tankers"]], ["Shell", "Arco"])
        shell, arco = summary["tankers"]
        self.assertFalse(shell["compatible"])
        self.assertIn("drogue", shell["incompatibility"])
        self.assertTrue(arco["compatible"])
        self.assertAlmostEqual(arco["distance_nm"], 97.19, places=2)
        self.assertEqual(arco["track_true_deg"], 90.0)
        self.assertEqual(arco["bearing_true_deg"], 0.0)
        self.assertEqual(directory.find("Arco").aircraft, "KC-135")

    def test_invalid_records_are_rejected(self) -> None:
        for payload in ("not json", json.dumps({"schema": "OTHER"}),
                        json.dumps({"schema": "DCSAI_TANKERS/1", "model_time": "x",
                                    "tankers": []})):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                parse_tanker_directory(payload)

    def test_source_tails_only_new_lines(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "dcs.log"
            path.write_text(directory_line(1.0, [tanker("Old", "KC-135", 1, 1)]), encoding="utf-8")
            source = TankerDirectorySource(path)
            self.assertIsNone(source.poll())
            with path.open("a", encoding="utf-8") as stream:
                stream.write(directory_line(2.0, [tanker("Arco", "KC-135", 5, 5)]))
            self.assertEqual(source.poll().tankers[0].unit_id, "Arco")
            self.assertEqual(latest_tanker_directory(path).model_time, 2.0)

    def test_mcp_tool_is_read_only_and_reports_absence(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "dcs.log"
            path.write_text("no tanker lines yet\n", encoding="utf-8")
            empty = mcp_server.list_tankers(str(path))
            self.assertFalse(empty["available"])
            with path.open("a", encoding="utf-8") as stream:
                stream.write(directory_line(3.0, [tanker("Arco", "KC-135", 5, 5)]))
            listed = mcp_server.list_tankers(str(path))
        self.assertTrue(listed["available"])
        self.assertEqual(listed["tankers"][0]["unit_id"], "Arco")

    @unittest.skipUnless(shutil.which("texlua"), "texlua is required for Lua/Python parity")
    def test_python_reads_the_directory_the_v6_hook_logs(self) -> None:
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as folder:
            capture = Path(folder) / "refueling.json"
            result = subprocess.run(
                [shutil.which("texlua"), str(root / "dcs/verify_refueling_hook.lua"),
                 str(root / "dcs/DCSAIPilotRefuelingHook.lua"), str(capture)],
                capture_output=True, text=True, check=False, timeout=30)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            directory = latest_tanker_directory(Path(str(capture) + ".tankers.log"))
        assert directory is not None
        only = directory.tankers[0]
        self.assertEqual((only.aircraft, only.callsign), ("KC-135", "Texaco11"))
        self.assertEqual(only.unit_id, 'Texaco|"1"')
        self.assertIsNone(only.compatibility)


if __name__ == "__main__":
    unittest.main()
