"""Stopping distance, pattern terrain and traffic side for any runway."""

from __future__ import annotations

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from dcs_ai_pilot.mission import Runway, RunwayCatalogEntry, merged_catalog
from dcs_ai_pilot.mission_log import MissionLogSource
from dcs_ai_pilot.models import MPS_TO_KNOTS
from dcs_ai_pilot.recovery import select_runway
from dcs_ai_pilot.runway_suitability import (
    choose_traffic_side,
    landing_distance,
    pattern_clearance_ft,
    runway_rejection,
)

KT = 1.0 / MPS_TO_KNOTS
LIMITS = dict(max_crosswind_kts=15.0, max_tailwind_kts=5.0)


def entry(
    *,
    designator: str = "09",
    heading: float = 90.0,
    length: float = 3000.0,
    elevation: float = 10.0,
    end_elevation: float | None = None,
    north: float = 0.0,
    east: float = 0.0,
    airbase: str = "Test Field",
    wind: tuple[float, float] | None = None,
    terrain: tuple[float | None, float | None] = (None, None),
) -> RunwayCatalogEntry:
    runway = Runway(
        airbase=airbase, designator=designator, heading_deg=heading, width_m=45.0,
        length_m=length, threshold_x_m=north, threshold_y_m=elevation, threshold_z_m=east,
        end_y_m=elevation if end_elevation is None else end_elevation,
    )
    return RunwayCatalogEntry(
        runway, "DCS_API",
        wind_north_mps=None if wind is None else wind[0],
        wind_east_mps=None if wind is None else wind[1],
        terrain_left_m=terrain[0], terrain_right_m=terrain[1],
    )


class LandingDistanceTests(unittest.TestCase):
    def test_sea_level_calm_heavy_jet_needs_about_2_3_km(self) -> None:
        distance = landing_distance(entry())
        self.assertTrue(distance.weight_assumed)
        self.assertEqual(distance.weight_lb, 30_000)
        self.assertGreater(distance.required_m, 2_100)
        self.assertLess(distance.required_m, 2_500)
        self.assertTrue(distance.suitable)
        self.assertFalse(landing_distance(entry(length=2_000.0)).suitable)

    def test_lighter_jet_needs_less_and_is_not_marked_assumed(self) -> None:
        light = landing_distance(entry(), weight_lb=20_000)
        self.assertFalse(light.weight_assumed)
        self.assertLess(light.required_m, landing_distance(entry()).required_m)

    def test_elevation_downhill_and_tailwind_all_lengthen_the_stop(self) -> None:
        base = landing_distance(entry()).required_m
        self.assertGreater(landing_distance(entry(elevation=2_000.0)).required_m, base + 300)
        downhill = entry(end_elevation=10.0 - 30.0)  # -1 % over 3 km
        self.assertGreater(landing_distance(downhill).required_m, base)
        headwind = landing_distance(entry(wind=(0.0, -10 * KT))).required_m
        tailwind = landing_distance(entry(wind=(0.0, 5 * KT))).required_m
        self.assertLess(headwind, base)
        self.assertGreater(tailwind - base, base - headwind)

    def test_rejection_reasons_name_the_limit(self) -> None:
        self.assertIsNone(runway_rejection(entry(), **LIMITS))
        self.assertIn("needs", runway_rejection(entry(length=1_800.0), **LIMITS))
        self.assertIn("crosswind", runway_rejection(entry(wind=(20 * KT, 0.0)), **LIMITS))
        walled = entry(terrain=(400.0, 450.0))  # pattern is 467 m MSL
        self.assertIn("terrain", runway_rejection(walled, **LIMITS))


class TrafficSideTests(unittest.TestCase):
    def test_pattern_clearance_is_relative_to_the_threshold(self) -> None:
        clearance = pattern_clearance_ft(entry(elevation=1_000.0, terrain=(1_100.0, None)))
        self.assertAlmostEqual(clearance["left"], 1_500.0 - 100.0 / 0.3048, places=3)
        self.assertIsNone(clearance["right"])

    def test_auto_takes_the_only_side_clear_of_terrain(self) -> None:
        ridge_right = entry(terrain=(20.0, 300.0))
        self.assertEqual(choose_traffic_side(ridge_right)[0], "left")
        ridge_left = entry(terrain=(300.0, 20.0))
        side, basis = choose_traffic_side(ridge_left)
        self.assertEqual(side, "right")
        self.assertIn("only side clear of terrain", basis)

    def test_an_explicit_side_into_terrain_is_refused(self) -> None:
        with self.assertRaisesRegex(ValueError, "right traffic"):
            choose_traffic_side(entry(terrain=(20.0, 300.0)), requested="right")
        with self.assertRaises(ValueError):
            choose_traffic_side(entry(), requested="sideways")

    def test_auto_flies_away_from_a_parallel_runway(self) -> None:
        main = entry(designator="09L")
        # 09R lies 400 m south, which is right of an eastbound landing.
        parallel = entry(designator="09R", north=-400.0)
        side, basis = choose_traffic_side(main, (main, parallel))
        self.assertEqual(side, "left")
        self.assertIn("parallel", basis)
        side, _ = choose_traffic_side(parallel, (main, parallel))
        self.assertEqual(side, "right")

    def test_auto_prefers_clearly_more_clearance_then_standard_left(self) -> None:
        self.assertEqual(choose_traffic_side(entry(terrain=(150.0, 20.0)))[0], "right")
        self.assertEqual(choose_traffic_side(entry(terrain=(30.0, 20.0)))[0], "left")
        side, basis = choose_traffic_side(entry())
        self.assertEqual(side, "left")
        self.assertIn("terrain unknown", basis)


class SelectionTests(unittest.TestCase):
    def test_short_or_walled_directions_are_skipped_or_refused(self) -> None:
        open_dir = entry(designator="27", heading=270.0, east=3000.0, terrain=(20.0, 20.0))
        walled = entry(terrain=(400.0, 450.0))
        selected, _ = select_runway((walled, open_dir), north_m=0.0, east_m=0.0)
        self.assertEqual(selected.runway.designator, "27")
        with self.assertRaisesRegex(ValueError, "no usable runway.*needs"):
            select_runway((entry(length=1_500.0),), north_m=0.0, east_m=0.0)

    def test_a_known_light_weight_makes_a_shorter_runway_usable(self) -> None:
        short = entry(length=1_900.0)
        with self.assertRaises(ValueError):
            select_runway((short,), north_m=0.0, east_m=0.0)
        selected, _ = select_runway((short,), north_m=0.0, east_m=0.0, weight_lb=18_000)
        self.assertIs(selected, short)

    def test_high_field_shortfall_is_reported_with_the_assumed_weight(self) -> None:
        high = entry(elevation=4_500.0, length=2_800.0)
        with self.assertRaisesRegex(ValueError, "assumed weight"):
            select_runway((high,), north_m=0.0, east_m=0.0)


class LuaTerrainParityTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("texlua"), "texlua is required for Lua/Python parity")
    def test_hook_terrain_samples_drive_the_traffic_side(self) -> None:
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as folder:
            log_path = Path(folder) / "dcs.log"
            result = subprocess.run(
                [shutil.which("texlua"), str(root / "dcs/verify_mission_hook.lua"),
                 str(root / "dcs/DCSAIPilotMissionHook.lua"), str(log_path)],
                capture_output=True, text=True, check=False, timeout=30)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            source = MissionLogSource([log_path])
            source.poll(received_at=1.0)
        catalog = merged_catalog(source.directory.entries)
        by_name = {(item.runway.airbase, item.runway.designator): item for item in catalog}
        # The mock ridge (900.5 m) lies south: right of 09, left of 27.
        self.assertEqual(choose_traffic_side(by_name[("Far Field 01", "09")], catalog)[0], "left")
        self.assertEqual(choose_traffic_side(by_name[("Far Field 01", "27")], catalog)[0], "right")
        self.assertEqual(by_name[("Far Field 01", "09")].terrain_right_m, 900.5)


if __name__ == "__main__":
    unittest.main()
