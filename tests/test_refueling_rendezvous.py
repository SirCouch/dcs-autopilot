"""Tanker join-up from anywhere, flown offline by the cruise controller."""

from __future__ import annotations

import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from dcs_ai_pilot.config import RuntimeConfig
from dcs_ai_pilot.control import FlightController
from dcs_ai_pilot.models import FlightDirective, Vec3
from dcs_ai_pilot.refueling_control import RefuelingController
from dcs_ai_pilot.refueling_rendezvous import RendezvousGuide, intercept_heading_rad
from dcs_ai_pilot.refueling_simulator import RefuelingPlant
from dcs_ai_pilot.session import FlightSession, FlightSessionError
from dcs_ai_pilot.tanker_directory import MARKER, TankerContact


def tanker_contact(plant: RefuelingPlant, aircraft: str = "KC-135") -> TankerContact:
    tanker = plant.tanker()
    return TankerContact(
        unit_id="Texaco-1", aircraft=aircraft, callsign="Texaco11",
        position_m=tanker.position_m, velocity_mps=tanker.velocity_mps, forward=tanker.forward,
        distance_m=0.0,
    )


def fly_join(north_m: float, east_m: float, heading_deg: float, below_m: float, *,
             duration_s: float, **plant_options: object):
    """Fly with a 1 Hz tanker directory, as the hook logs it; return the run."""

    plant = RefuelingPlant(tanker_speed_mps=180.0, **plant_options)
    start = plant.tanker().position_m
    plant.position = Vec3(start.x + north_m, start.y - below_m, start.z + east_m)
    plant.heading = math.radians(heading_deg)
    controller, guide = FlightController(), RendezvousGuide("Texaco-1")
    contact, contact_time, stages, closest = None, None, [], math.inf
    sequence = 0
    while plant.time < duration_s:
        own = plant.telemetry(sequence)
        if contact_time is None or plant.time - contact_time >= 1.0:
            contact, contact_time = tanker_contact(plant), plant.time
        guidance = guide.update(own, contact, contact_time)
        if not stages or stages[-1][1] != guidance.stage:
            stages.append((plant.time, guidance.stage))
        closest = min(closest, guidance.tanker_distance_m)
        plant.step(controller.update(own, guidance.directive, dt=0.05), 0.05)
        sequence += 1
        if guidance.stage == "COMPLETE" and plant.time - stages[-1][0] > 20:
            break
    return plant, sequence, stages, closest


class InterceptGeometryTests(unittest.TestCase):
    def test_stationary_target_is_pure_bearing_and_moving_target_is_led(self) -> None:
        self.assertAlmostEqual(intercept_heading_rad((1000.0, 0.0), (0.0, 0.0), 200.0), 0.0)
        led = intercept_heading_rad((10_000.0, 0.0), (0.0, 150.0), 250.0)
        self.assertGreater(led, 0.0)  # aim ahead of a target moving east
        # A target faster than the interceptor falls back to pure pursuit.
        self.assertAlmostEqual(intercept_heading_rad((1000.0, 0.0), (0.0, 300.0), 200.0), 0.0)


class JoinUpTests(unittest.TestCase):
    def assert_ready_for_refueling(self, plant: RefuelingPlant, sequence: int) -> None:
        guidance = RefuelingController().update(
            plant.telemetry(sequence), plant.observation(sequence), dt=0.05)
        self.assertEqual(guidance.stage, "STABILIZE")

    def test_join_from_astern_ends_inside_the_refueling_arming_corridor(self) -> None:
        plant, sequence, stages, closest = fly_join(-15_000, 0, 0, 900, duration_s=1_200)
        order = ["INTERCEPT", "CONVERSION", "TRAIL", "APPROACH", "COMPLETE"]
        names = [stage for _, stage in stages]
        self.assertEqual(names, sorted(names, key=order.index))  # never goes backwards
        self.assertEqual((names[0], names[-1]), ("INTERCEPT", "COMPLETE"))
        self.assertGreater(closest, 200.0)
        self.assert_ready_for_refueling(plant, sequence)

    def test_join_from_ahead_turns_around_and_completes(self) -> None:
        plant, sequence, stages, closest = fly_join(60_000, -10_000, 90, -300, duration_s=2_400)
        self.assertEqual(stages[-1][1], "COMPLETE")
        self.assertGreater(closest, 200.0)
        self.assert_ready_for_refueling(plant, sequence)

    def test_turning_tanker_is_never_approached(self) -> None:
        # The plant's tanker starts a 20-degree-bank orbit at 85 s.
        _, _, stages, closest = fly_join(-15_000, 0, 0, 900, duration_s=900, turn_bank_deg=20.0)
        self.assertNotIn("APPROACH", [stage for time, stage in stages if time > 100])
        self.assertNotIn("COMPLETE", [stage for _, stage in stages])
        self.assertGreater(closest, 1_000.0)


class JoinUpFaultTests(unittest.TestCase):
    def setUp(self) -> None:
        self.plant = RefuelingPlant(tanker_speed_mps=180.0)
        start = self.plant.tanker().position_m
        self.plant.position = Vec3(start.x - 5_000, start.y - 150, start.z)
        self.own = self.plant.telemetry(0)

    def test_stale_or_incompatible_tanker_data_is_refused(self) -> None:
        guide = RendezvousGuide("Texaco-1")
        with self.assertRaisesRegex(ValueError, "old"):
            guide.update(self.own, tanker_contact(self.plant), self.own.model_time - 6.0)
        with self.assertRaisesRegex(ValueError, "drogue"):
            guide.update(self.own, tanker_contact(self.plant, "KC130"), self.own.model_time)

    def test_closing_inside_the_minimum_separation_faults(self) -> None:
        start = self.plant.tanker().position_m
        too_close = replace(self.own, position_m=Vec3(start.x - 80, start.y - 20, start.z))
        with self.assertRaisesRegex(ValueError, "minimum"):
            RendezvousGuide("Texaco-1").update(
                too_close, tanker_contact(self.plant), self.own.model_time)


class JoinUpSessionTests(unittest.TestCase):
    def directory_log(self, folder: str, model_time: float) -> Path:
        def row(unit_id: str, aircraft: str) -> dict:
            return {"unit_id": unit_id, "aircraft": aircraft, "callsign": unit_id + "11",
                    "position_m": {"x": 20_000, "y": 7600, "z": 0},
                    "velocity_mps": {"x": 180, "y": 0, "z": 0},
                    "forward": {"x": 1, "y": 0, "z": 0}, "distance_m": 20_000}
        record = {"schema": "DCSAI_TANKERS/1", "mission_id": "1:test.miz",
                  "model_time": model_time, "receiver_position_m": {"x": 0, "y": 7000, "z": 0},
                  "tankers": [row("Arco", "KC-135"), row("Shell", "KC130")]}
        path = Path(folder) / "dcs.log"
        path.write_text("INFO    SCRIPTING (Main): " + MARKER + json.dumps(record) + "\n",
                        encoding="utf-8")
        return path

    def test_prepare_validates_the_tanker_and_manual_directives_take_over(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            path = self.directory_log(folder, 100.0)
            session = FlightSession(config=RuntimeConfig(mission_log_fallback=False))
            session._running = True
            with self.assertRaisesRegex(FlightSessionError, "available: Arco, Shell"):
                session.prepare_tanker_rendezvous("Texaco", str(path))
            with self.assertRaisesRegex(FlightSessionError, "drogue"):
                session.prepare_tanker_rendezvous("Shell", str(path))
            status = session.prepare_tanker_rendezvous("Arco", str(path))
            self.assertTrue(status["tanker_rendezvous"]["active"])
            self.assertFalse(status["armed"])

            # The seeded directory feeds the first tick without waiting a second.
            plant = RefuelingPlant(tanker_speed_mps=180.0)
            own = replace(plant.telemetry(0), model_time=101.0,
                          position_m=Vec3(0.0, 7000.0, 0.0))
            directive = session._rendezvous.directive(own)
            self.assertEqual(directive.source, "rendezvous")

            session.set_directive(FlightDirective(heading_deg=90, altitude_ft=20_000,
                                                  airspeed_kts=300))
            self.assertFalse(session.status()["tanker_rendezvous"]["active"])


if __name__ == "__main__":
    unittest.main()
