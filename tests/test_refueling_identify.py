from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from test_refueling_session import packets

from dcs_ai_pilot.refueling_control import RefuelingConfig, RefuelingController
from dcs_ai_pilot.refueling_identify import (
    identify,
    load_identified_scenario,
    load_trial,
    write_identification,
)
from dcs_ai_pilot.refueling_loop import identified_scenario_set, run_loop
from dcs_ai_pilot.refueling_simulator import RefuelingPlant, run_scenario

TRUE_PLANT = {"pitch_model": "rate", "pitch_rate_gain_dps": 9.0, "pitch_response_s": .5,
              "flight_path_response_s": 1.8, "trim_alpha_deg": 4.4,
              "negative_pitch_effectiveness": .5, "pitch_deadband": .02,
              "thrust_effectiveness": .25, "trim_bias": -.28, "thrust_response_s": .6,
              "tanker_speed_mps": 205.0, "ias_ratio": .66}


def record_trial(directory: Path, *, forward=0.0, vertical=0.0, seconds=45.0,
                 acknowledged=True) -> Path:
    """Write a controlled trial in the live formats from a plant with known response."""
    directory.mkdir(parents=True)
    plant = RefuelingPlant(initial_forward_offset_m=forward, initial_vertical_offset_m=vertical,
                           initial_speed_error_mps=-1.0,
                           **{k: v for k, v in TRUE_PLANT.items()})
    controller = RefuelingController(RefuelingConfig(precontact_only=True))
    (directory/"setup.json").write_text(json.dumps({"tanker_id": "Texaco-1"}))
    with (directory/"attempt-001.ndjson").open("w") as capture, \
            (directory/"attempt-001-session.ndjson").open("w") as session:
        sequence = 0
        while plant.time < seconds:
            sequence += 1
            own, _, line = packets(plant, sequence, ready=False, clearance="unknown")
            capture.write(line)
            guidance = controller.update(own, plant.observation(sequence, clearance="unknown"),
                                         dt=.05)
            command = guidance.command
            session.write(json.dumps({
                "armed": True, "control_active": acknowledged,
                "control_proof": {"acknowledged": acknowledged, "session_matches": True},
                "telemetry": {"model_time_s": plant.time},
                "last_axes": {"pitch": command.pitch, "throttle": command.throttle},
            }) + "\n")
            plant.step(command, .05)
    return directory


class PlantIdentificationTests(unittest.TestCase):
    def test_recovers_known_response_and_beats_default_on_held_out_trial(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            train = [record_trial(root/"a", forward=-8, vertical=-3),
                     record_trial(root/"b", forward=6, vertical=2)]
            test = [record_trial(root/"c", forward=-4, vertical=3)]
            result = identify(train, test)
            self.assertTrue(result["accepted"], result["reason"])
            fitted = result["scenario"]
            self.assertAlmostEqual(fitted["trim_bias"], TRUE_PLANT["trim_bias"], delta=.04)
            self.assertAlmostEqual(fitted["thrust_effectiveness"],
                                   TRUE_PLANT["thrust_effectiveness"], delta=.08)
            self.assertAlmostEqual(fitted["trim_alpha_deg"], TRUE_PLANT["trim_alpha_deg"],
                                   delta=.5)
            held = next(iter(result["scores"]["test"].values()))
            self.assertLess(held["identified_forward_mse"], held["default_forward_mse"]/10)
            self.assertLess(held["identified_vertical_mse"], held["default_vertical_mse"])
            # The identified plant parameterises the scenario runner directly.
            # Closed-loop success on it is the loop's identified holdout, not
            # an identification property.
            outcome = run_scenario(duration_s=5, **fitted)
            self.assertEqual(outcome["pitch_model"], "rate")

    def test_unacknowledged_intervals_are_never_used(self):
        with tempfile.TemporaryDirectory() as root:
            trial = record_trial(Path(root)/"a", seconds=10, acknowledged=False)
            segments, provenance = load_trial(trial)
            self.assertEqual(segments, [])
            self.assertEqual(provenance["acknowledged_commands"], 0)
            with self.assertRaisesRegex(ValueError, "too few"):
                identify([trial], [record_trial(Path(root)/"b", seconds=10)])

    def test_train_and_test_trials_must_be_disjoint(self):
        with tempfile.TemporaryDirectory() as root:
            trial = record_trial(Path(root)/"a", seconds=10)
            with self.assertRaisesRegex(ValueError, "disjoint"):
                identify([trial], [trial])

    def test_identification_file_gates_the_loop(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            train = [record_trial(root/"a", forward=-8, vertical=-3)]
            test = [record_trial(root/"b", forward=6, vertical=2)]
            path = root/"identification.json"
            written = write_identification(train, test, path)
            scenario, digest = load_identified_scenario(path)
            self.assertEqual(scenario, written["scenario"])
            self.assertEqual(len(digest), 64)
            cases = identified_scenario_set(scenario, 7, 3)
            self.assertEqual(cases, identified_scenario_set(scenario, 7, 3))
            self.assertTrue(all(case["pitch_model"] == "rate" for case in cases))
            report = run_loop(root/"loop", train_cases=1, holdout_cases=1, rounds=0,
                              identified=path, progress=lambda _: None)
            manifest = json.loads((root/"loop"/"manifest.json").read_text())
            self.assertEqual(manifest["identified_plant"]["sha256"], digest)
            self.assertEqual(report["identified_holdout"]["cases"], 1)
            self.assertIn(report["status"], {"passed", "failed"})
            for mutate, message in (
                (lambda r: r.update(accepted=False), "not accepted"),
                (lambda r: r["scenario"].update(trim_alpha_deg=12.0), "out of bounds"),
                (lambda r: r.update(schema="other"), "schema"),
            ):
                record = json.loads(path.read_text())
                mutate(record)
                bad = root/f"bad-{message}.json"
                bad.write_text(json.dumps(record))
                with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                    load_identified_scenario(bad)
            with self.assertRaisesRegex(ValueError, "not accepted"):
                record = json.loads(path.read_text())
                record["accepted"] = False
                (root/"rejected.json").write_text(json.dumps(record))
                run_loop(root/"loop2", train_cases=1, holdout_cases=1, rounds=0,
                         identified=root/"rejected.json", progress=lambda _: None)
            self.assertFalse((root/"loop2").exists())


if __name__ == "__main__":
    unittest.main()
