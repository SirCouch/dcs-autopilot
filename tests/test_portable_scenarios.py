"""Scenario sweep for portability: generated airfields and tankers, not one map.

Airfields span elevation, length, slope and wind. Every selection must be
justified, and every refusal must name a reason for every direction.
Tankers span altitude and speed; every join-up must finish in the refueling
arming corridor. The outcome counts are the recorded baseline.
"""

from __future__ import annotations

import itertools
import math
import unittest

from dcs_ai_pilot.control import FlightController
from dcs_ai_pilot.mission import Runway, RunwayCatalogEntry
from dcs_ai_pilot.models import MPS_TO_KNOTS, Vec3
from dcs_ai_pilot.recovery import select_runway
from dcs_ai_pilot.refueling_control import RefuelingController
from dcs_ai_pilot.refueling_rendezvous import RendezvousGuide
from dcs_ai_pilot.refueling_simulator import RefuelingPlant
from dcs_ai_pilot.runway_suitability import choose_traffic_side, runway_rejection
from dcs_ai_pilot.tanker_directory import TankerContact

KT = 1.0 / MPS_TO_KNOTS
LIMITS = dict(max_crosswind_kts=15.0, max_tailwind_kts=5.0)
ELEVATIONS_M = (-100.0, 0.0, 1_500.0, 3_000.0, 4_500.0)
LENGTHS_M = (1_500.0, 2_400.0, 3_500.0)
SLOPES = (-0.01, 0.0, 0.01)
# World-frame wind velocity (north, east) for an east-west runway:
WINDS = {
    "calm": (0.0, 0.0),
    "12 kt from the east": (0.0, -12 * KT),
    "20 kt across": (20 * KT, 0.0),
    "12 kt from the west": (0.0, 12 * KT),
}


def airfield(elevation: float, length: float, slope: float, wind: tuple[float, float]):
    """Runway 09/27 as both landing directions, as the hook reports them."""

    rise = slope * length
    east = Runway("Gen", "09", 90.0, 45.0, length, 0.0, elevation, 0.0, end_y_m=elevation + rise)
    west = Runway("Gen", "27", 270.0, 45.0, length, 0.0, elevation + rise, length,
                  end_y_m=elevation)
    return tuple(
        RunwayCatalogEntry(runway, "DCS_API", wind_north_mps=wind[0], wind_east_mps=wind[1],
                           terrain_left_m=elevation + 50.0, terrain_right_m=elevation + 50.0)
        for runway in (east, west)
    )


class AirfieldSweepTests(unittest.TestCase):
    def test_every_generated_airfield_is_justified_or_refused_with_reasons(self) -> None:
        outcomes = {"selected": 0, "refused": 0}
        for elevation, length, slope, (label, wind) in itertools.product(
                ELEVATIONS_M, LENGTHS_M, SLOPES, WINDS.items()):
            entries = airfield(elevation, length, slope, wind)
            case = f"{elevation:.0f} m, {length:.0f} m, slope {slope:+.0%}, {label}"
            with self.subTest(case=case):
                reasons = [runway_rejection(entry, **LIMITS) for entry in entries]
                try:
                    selected, basis = select_runway(entries, north_m=0.0, east_m=-20_000.0)
                except ValueError as exc:
                    outcomes["refused"] += 1
                    self.assertTrue(all(reasons), case)
                    self.assertIn("no usable runway", str(exc))
                    continue
                outcomes["selected"] += 1
                self.assertIsNone(runway_rejection(selected, **LIMITS), case)
                usable = [e for e, reason in zip(entries, reasons, strict=True) if not reason]
                best = max(entry.wind_components_kts()[0] for entry in usable)
                self.assertGreaterEqual(selected.wind_components_kts()[0], best - 1.0, case)
                side, _ = choose_traffic_side(selected, entries)
                self.assertIn(side, {"left", "right"})
                self.assertIn("wind limits", basis)
        # Baseline at the 30,000 lb assumed weight, recorded 2026-10-04:
        # - 60 refusals are the 1,500 m strips;
        # - 30 more are the 20-kt crosswinds;
        # - 26 are 2,400 m runways at 1,500 m elevation or higher (density
        #   altitude), except landing uphill into a headwind.
        # Downhill directions fall to their uphill reciprocal, and tailwinds to
        # the into-wind direction.
        self.assertEqual(outcomes, {"selected": 64, "refused": 116})


def tanker_contact(plant: RefuelingPlant) -> TankerContact:
    tanker = plant.tanker()
    return TankerContact("Texaco-1", "KC-135", "Texaco11", tanker.position_m,
                         tanker.velocity_mps, tanker.forward, 0.0)


class TankerSweepTests(unittest.TestCase):
    def test_join_up_completes_across_tanker_altitude_and_speed(self) -> None:
        for altitude, speed in itertools.product((3_000.0, 6_000.0, 9_000.0),
                                                 (140.0, 170.0, 200.0)):
            with self.subTest(altitude=altitude, speed=speed):
                plant = RefuelingPlant(altitude=altitude, tanker_speed_mps=speed)
                start = plant.tanker().position_m
                plant.position = Vec3(start.x - 12_000.0, start.y - 400.0, start.z + 3_000.0)
                plant.heading = math.radians(20.0)
                controller, guide = FlightController(), RendezvousGuide("Texaco-1")
                contact_time, closest, sequence = None, math.inf, 0
                stage = "INTERCEPT"
                while plant.time < 1_500.0:
                    own = plant.telemetry(sequence)
                    if contact_time is None or plant.time - contact_time >= 1.0:
                        contact, contact_time = tanker_contact(plant), plant.time
                    guidance = guide.update(own, contact, contact_time)
                    closest = min(closest, guidance.tanker_distance_m)
                    plant.step(controller.update(own, guidance.directive, dt=0.05), 0.05)
                    sequence += 1
                    if guidance.stage == "COMPLETE":
                        stage = "COMPLETE"
                        break
                self.assertEqual(stage, "COMPLETE")
                self.assertGreater(closest, 200.0)
                arming = RefuelingController().update(
                    plant.telemetry(sequence), plant.observation(sequence), dt=0.05)
                self.assertEqual(arming.stage, "STABILIZE")


if __name__ == "__main__":
    unittest.main()
