from __future__ import annotations

import json
import tempfile
import unittest
from dataclasses import asdict, replace
from pathlib import Path

from test_refueling_feed import packet

from dcs_ai_pilot.models import Vec3
from dcs_ai_pilot.refueling import encode_refueling
from dcs_ai_pilot.refueling_loop import (
    assess,
    replay_capture,
    response_scenario_set,
    run_loop,
    scenario_set,
)
from dcs_ai_pilot.refueling_simulator import RefuelingPlant, run_scenario


class RefuelingLoopTests(unittest.TestCase):
    def test_replay_waits_for_the_same_precontact_corridor_as_live_arming(self):
        plant = RefuelingPlant(initial_vertical_offset_m=11)
        lines = [packet(plant, 0, ready=False)]
        plant.time = .05
        plant.position = replace(plant.position, y=plant.position.y-11)
        lines.append(packet(plant, 1, ready=False))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"capture.ndjson"
            path.write_text("\n".join(lines))
            result = replay_capture(path, tanker_id="Texaco-1")
        self.assertEqual(result["precontact_eligible_frames"], 1)
        self.assertEqual(result["precontact_rehearsal"]["started_at_s"], .05)
        self.assertEqual(result["precontact_rehearsal"]["first_guidance"]["stage"], "STABILIZE")

    def test_precontact_replay_starts_on_eligible_frame_and_latches_fault_without_ready(self):
        plant, rows = RefuelingPlant(), []
        for sequence in range(1, 6):
            plant.time = sequence*.05
            plant.tanker_omega = Vec3(0, .1 if sequence == 1 else 0, 0)
            plant.speed = 200 if sequence == 3 else 150
            own = plant.telemetry(sequence)
            observation = replace(plant.observation(sequence), ready_precontact=False)
            row = json.loads(encode_refueling(observation))
            row["ownship"] = {
                "source": "DCSAIPilot", "kind": "telemetry", "version": 2,
                "aircraft": own.aircraft, "sequence": sequence, "model_time": own.model_time,
                "position_m": asdict(own.position_m), "velocity_mps": asdict(own.velocity_mps),
                "angular_velocity_rps": asdict(own.angular_velocity_rps),
                "attitude_rad": {"heading": 0, "pitch": 0, "bank": 0},
                "ias_mps": own.ias_mps, "tas_mps": own.tas_mps, "agl_m": own.agl_m,
                "vertical_speed_mps": 0, "gear": {"nose": 0, "left": 0, "right": 0},
            }
            rows.append(json.dumps(row))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"capture.ndjson"
            path.write_text("\n".join(rows))
            result = replay_capture(path, tanker_id="Texaco-1")
        self.assertEqual(result["result"], "capture_valid")
        self.assertEqual(result["precontact_eligible_frames"], 3)
        rehearsal = result["precontact_rehearsal"]
        self.assertEqual(rehearsal["started_at_s"], .1)
        self.assertEqual(rehearsal["decisions"], 1)
        self.assertAlmostEqual(rehearsal["first_latched_fault"]["model_time_s"], .15)
        self.assertEqual(rehearsal["first_guidance"]["stage"], "STABILIZE")
        self.assertEqual(result["decisions"], 0)  # Full refueling still waits for Ready.
        self.assertEqual(result["axes_sent"], 0)
        self.assertFalse(result["live_dcs_qualified"])

    def test_scenario_streams_are_reproducible_and_disjoint(self):
        train = scenario_set(123, 10)
        self.assertEqual(train, scenario_set(123, 10))
        held = scenario_set(123 ^ 0x5A17C9E3, 10)
        self.assertTrue(all(row not in held for row in train))
        self.assertTrue(any(row["turn_bank_deg"] < 0 for row in train + held))
        self.assertTrue(any(row["turn_bank_deg"] > 0 for row in train + held))
        responses = response_scenario_set(123, 10)
        self.assertEqual(responses, response_scenario_set(123, 10))
        self.assertTrue(all(row not in train+held for row in responses))
        self.assertEqual({row["pitch_model"] for row in responses}, {"rate"})

    def test_no_flow_complete_is_safe_abort_and_not_refueling_success(self):
        result = run_scenario(fault="no_flow", fuel_noise_fraction=.0005, noise_seed=3)
        self.assertEqual(result["final_stage"], "COMPLETE")
        self.assertFalse(result["fuel_transfer_observed"])
        self.assertTrue(assess(result)["passed"])
        result["fault_injection"] = None
        self.assertFalse(assess(result)["passed"])

    def test_randomized_dynamics_and_noise_reproduce_independent_plant_success(self):
        case = scenario_set(912, 1)[0]
        result = run_scenario(**case)
        self.assertEqual(result, run_scenario(**case))
        self.assertTrue(assess(result)["passed"], result)
        self.assertGreater(result["contact_duration_s"], 80)

    def test_loop_writes_auditable_artifacts_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"run"
            report = run_loop(path, train_cases=1, holdout_cases=1, rounds=0,
                              progress=lambda _: None)
            manifest = json.loads((path/"manifest.json").read_text())
            candidate = json.loads((path/"selected_candidate.json").read_text())
            rows = [json.loads(line) for line in (path/"attempts.ndjson").read_text().splitlines()]
            self.assertEqual(len(rows), report["attempts"])
            self.assertEqual(report["status"], "passed", report["faults"])
            self.assertEqual(report["regression"]["passed"], 48)
            self.assertEqual(report["faults"]["passed"], 6)
            self.assertEqual(report["response_holdout"]["passed"], 1)
            self.assertEqual(report["baseline_response_holdout"]["passed"], 1)
            self.assertEqual(manifest["response_holdout_cases"][0]["pitch_model"], "rate")
            self.assertFalse(report["live_dcs_qualified"])
            self.assertFalse(candidate["installed"])
            self.assertEqual(report["axes_sent"], 0)
            self.assertIn("refueling_control.py", manifest["source_sha256"])
            with self.assertRaises(FileExistsError):
                run_loop(path, train_cases=1, holdout_cases=1, rounds=0)

    def test_invalid_inputs_do_not_create_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"run"
            for values in ({"train_cases": 0}, {"holdout_cases": 0}, {"rounds": 5},
                           {"seed": True}, {"replay": path/"missing"}):
                with self.assertRaises(ValueError):
                    run_loop(path, **values)
            self.assertFalse(path.exists())
