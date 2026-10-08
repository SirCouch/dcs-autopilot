"""Map-wide runway discovery and wind-aware runway choice (mission hook v6)."""

from __future__ import annotations

import math
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from urllib.parse import quote

from dcs_ai_pilot.mission import (
    RunwayCatalogEntry,
    RunwayDirectory,
    merged_catalog,
    parse_runway_row,
)
from dcs_ai_pilot.mission_log import MissionLogSource
from dcs_ai_pilot.models import MPS_TO_KNOTS
from dcs_ai_pilot.recovery import select_runway
from dcs_ai_pilot.runway_suitability import choose_traffic_side

KT = 1.0 / MPS_TO_KNOTS  # m/s per knot


def row(
    airbase: str,
    designator: str,
    heading: float,
    north: float,
    east: float,
    *,
    elevation: str = "15",
    wind: tuple[float, float] | None = None,
    wind_columns: bool = True,
) -> str:
    """One hook runway row, encoded exactly as DCSAIPilotMissionHook v6 does."""

    columns = [
        airbase.replace("%", "%25").replace(",", "%2C"), designator, str(heading), "45",
        "3000", "3000", "0", str(north), elevation, str(east), "16", "DCS_API",
    ]
    if wind_columns:
        columns += ["", ""] if wind is None else [str(wind[0]), str(wind[1])]
    return ",".join(columns)


def entry(
    airbase: str, designator: str, heading: float, north: float, east: float,
    wind: tuple[float, float] | None = None,
) -> RunwayCatalogEntry:
    parsed = parse_runway_row(row(airbase, designator, heading, north, east, wind=wind))
    assert parsed is not None
    return parsed


def directory_page(generation: int, page: int, pages: int, rows: dict[int, str]) -> str:
    fields = [f"generation={generation}", f"page={page}", f"pages={pages}",
              f"count={sum(1 for _ in rows)}", "source=DCS_API", "theatre=Caucasus"]
    fields += [f"runway_{index}={quote(text, safe=',.- ')}" for index, text in rows.items()]
    return "|".join(fields)


class RunwayRowTests(unittest.TestCase):
    def test_v5_rows_still_parse_without_wind(self) -> None:
        parsed = parse_runway_row(row("Batumi", "13", 125.0, 1000.0, 2000.0, wind_columns=False))
        assert parsed is not None
        self.assertEqual(parsed.runway.designator, "13")
        self.assertIsNone(parsed.wind_components_kts())

    def test_v6_rows_carry_wind_and_blank_wind_is_unknown(self) -> None:
        parsed = parse_runway_row(row("Batumi", "13", 125.0, 0.0, 0.0, wind=(-3.0, 4.0)))
        assert parsed is not None
        self.assertEqual((parsed.wind_north_mps, parsed.wind_east_mps), (-3.0, 4.0))
        blank = parse_runway_row(row("Batumi", "13", 125.0, 0.0, 0.0, wind=None))
        assert blank is not None
        self.assertIsNone(blank.wind_components_kts())

    def test_unknown_threshold_elevation_drops_the_row(self) -> None:
        self.assertIsNone(parse_runway_row(row("Batumi", "13", 125.0, 0.0, 0.0, elevation="")))

    def test_wind_components_are_relative_to_the_landing_direction(self) -> None:
        # Runway 09 lands east. Air moving west is a headwind; air moving north
        # comes from the south, which is the right-hand side.
        westward = entry("A", "09", 90.0, 0, 0, wind=(0.0, -10 * KT))
        headwind, crosswind = westward.wind_components_kts()
        self.assertAlmostEqual(headwind, 10.0)
        self.assertAlmostEqual(crosswind, 0.0, places=6)
        northward = entry("A", "09", 90.0, 0, 0, wind=(8 * KT, 0.0))
        headwind, crosswind = northward.wind_components_kts()
        self.assertAlmostEqual(headwind, 0.0, places=6)
        self.assertAlmostEqual(crosswind, 8.0)


class RunwayDirectoryTests(unittest.TestCase):
    def test_pages_publish_only_when_a_generation_is_complete(self) -> None:
        directory = RunwayDirectory()
        rows = {index: row(f"Field {index:02d}", "09", 90.0, index * 1e4, 0.0)
                for index in range(1, 26)}
        pages = [dict(list(rows.items())[start:start + 12]) for start in (0, 12, 24)]
        self.assertFalse(directory.accept(directory_page(1, 3, 3, pages[2])))
        self.assertFalse(directory.accept(directory_page(1, 1, 3, pages[0])))
        self.assertEqual(directory.entries, ())
        self.assertTrue(directory.accept(directory_page(1, 2, 3, pages[1])))
        self.assertEqual(len(directory.entries), 25)
        self.assertEqual(directory.theatre, "Caucasus")
        self.assertEqual(directory.airbases[0], "Field 01")

        # A newer partial generation does not disturb the published one.
        self.assertFalse(directory.accept(directory_page(2, 1, 2, {1: rows[1]})))
        self.assertEqual(len(directory.entries), 25)
        self.assertTrue(directory.accept(directory_page(2, 2, 2, {2: rows[2]})))
        self.assertEqual(len(directory.entries), 2)

    def test_malformed_pages_are_ignored(self) -> None:
        directory = RunwayDirectory()
        for payload in (
            "",
            "generation=x|page=1|pages=1|count=0",
            "generation=1|page=2|pages=1|count=0",
            "generation=1|page=1|pages=1|count=999999",
        ):
            self.assertFalse(directory.accept(payload))
        self.assertEqual(directory.entries, ())

    def test_log_source_collects_the_directory_and_clears_it_on_reload(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            log_path = Path(folder) / "dcs.log"
            kutaisi = row("Kutaisi", "07", 74.0, 1.0, 2.0, wind=(1.0, 2.0))
            page = directory_page(1, 1, 1, {1: kutaisi})
            log_path.write_text(
                "2026-10-04 12:00:00.000 INFO    SCRIPTING (Main): DCS_AI_PILOT_DIRECTORY|"
                + page + "\n"
                + "2026-10-04 12:00:00.100 INFO    SCRIPTING (Main): DCS_AI_PILOT_STATE|active=0\n",
                encoding="utf-8",
            )
            source = MissionLogSource([log_path])
            self.assertIsNotNone(source.poll(received_at=1.0))
            self.assertEqual([e.runway.airbase for e in source.directory.entries], ["Kutaisi"])
            with log_path.open("a", encoding="utf-8") as stream:
                stream.write(
                    "2026-10-04 12:01:00.000 INFO    Dispatcher (Main): loadMission x.miz\n"
                )
            source.poll(received_at=2.0)
            self.assertEqual(source.directory.entries, ())


class LuaHookParityTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("texlua"), "texlua is required for Lua/Python parity")
    def test_python_reads_what_the_v6_hook_actually_logs(self) -> None:
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as folder:
            log_path = Path(folder) / "dcs.log"
            result = subprocess.run(
                [shutil.which("texlua"), str(root / "dcs/verify_mission_hook.lua"),
                 str(root / "dcs/DCSAIPilotMissionHook.lua"), str(log_path)],
                capture_output=True, text=True, check=False, timeout=30)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            source = MissionLogSource([log_path])
            state = source.poll(received_at=1.0)
        assert state is not None
        nearby = state.nearby_runways()
        self.assertEqual(len(nearby), 12)
        self.assertTrue(all(item.wind_north_mps == -5.5 and item.wind_east_mps == 2.25
                            for item in nearby))
        directory = source.directory
        self.assertEqual(directory.generation, 2)
        self.assertEqual(len(directory.entries), 30)
        self.assertEqual(len(directory.airbases), 15)
        self.assertIn("Al Dhafra, AFB", directory.airbases)
        catalog = merged_catalog(nearby, directory.entries)
        self.assertEqual(len(catalog), 30)
        selected, _ = select_runway(catalog, north_m=-216000.0, east_m=-168000.0,
                                    airbase="Far Field 14", designator="09")
        self.assertEqual(selected.runway.threshold_z_m, 300000.0 - 1250.0)


def al_dhafra_rows(wind: tuple[float, float] | None = None) -> tuple[RunwayCatalogEntry, ...]:
    """Al Dhafra's two strips exactly as DCS reported them on 2026-10-08.

    Both are named 13/31 with headings 0.004 degrees apart, 1.3 km abreast.
    """
    return (
        entry("Al Dhafra AFB", "13", 127.94497500451, -209959.14095956, -174610.50813363, wind),
        entry("Al Dhafra AFB", "13", 127.94877258969, -211877.53449913, -174306.90605075, wind),
        entry("Al Dhafra AFB", "31", 307.94497500451, -212096.42154044, -171869.49186637, wind),
        entry("Al Dhafra AFB", "31", 307.94877258969, -214014.99675087, -171566.03144925, wind),
    )


def along_centerline(runway_entry: RunwayCatalogEntry, along_m: float,
                     lateral_m: float = 0.0) -> tuple[float, float]:
    runway = runway_entry.runway
    heading = runway.heading_rad
    return (
        runway.threshold_x_m + along_m * math.cos(heading) - lateral_m * math.sin(heading),
        runway.threshold_z_m + along_m * math.sin(heading) + lateral_m * math.cos(heading),
    )


class ParallelRunwayTests(unittest.TestCase):
    """DCS names parallel strips alike; live 2026-10-08 the pilot landed on the wrong one."""

    def test_parallel_strips_with_one_designator_both_survive_the_merge(self) -> None:
        rows = al_dhafra_rows()
        # The same rows again (nearby list plus map directory) still merge.
        catalog = merged_catalog(rows, rows)
        self.assertEqual(len(catalog), 4)
        self.assertEqual(
            sorted(round(item.runway.threshold_x_m) for item in catalog
                   if item.runway.designator == "13"),
            [-211878, -209959],
        )
        # A slightly different reading of the same threshold is not a new strip.
        moved = entry("Al Dhafra AFB", "13", 127.95, -209_959.1 + 40.0, -174_610.5)
        self.assertEqual(len(merged_catalog(rows, (moved,))), 4)

    def test_selects_the_strip_the_jet_is_lined_up_with(self) -> None:
        # The 2026-10-08 ground wind: 12 kt head, 7 kt from the right on 13.
        rows = al_dhafra_rows(wind=(5.6, -2.0))
        left_13, right_13 = rows[0], rows[1]
        # Slot 2's air start: 9.7 km out, 1,337 m right of the left strip.
        selected, basis = select_runway(rows, north_m=-205_019.0, east_m=-183_119.6)
        self.assertIs(selected, right_13)
        self.assertIn("right of 2 parallel runways", basis)
        self.assertIn("most-into-wind", basis)
        north, east = along_centerline(left_13, -9_760.0, 9.0)
        selected, basis = select_runway(rows, north_m=north, east_m=east)
        self.assertIs(selected, left_13)
        self.assertIn("left of 2 parallel runways", basis)
        # Requesting "13" by name is still resolved by alignment.
        selected, _ = select_runway(rows, north_m=-205_019.0, east_m=-183_119.6,
                                    airbase="Al Dhafra", designator="13")
        self.assertIs(selected, right_13)
        # The pattern stays outside, away from the other strip.
        self.assertEqual(choose_traffic_side(right_13, rows)[0], "right")
        self.assertEqual(choose_traffic_side(left_13, rows)[0], "left")

    def test_alignment_choice_holds_at_any_heading_and_location(self) -> None:
        for heading in (0.0, 45.0, 137.0, 225.0, 359.0):
            with self.subTest(heading=heading):
                origin_north, origin_east = 310_000.0, -42_000.0
                right_north = -math.sin(math.radians(heading))
                right_east = math.cos(math.radians(heading))
                strips = tuple(
                    entry("Anyfield", "09", heading,
                          origin_north + offset * right_north + stagger * right_north * 0.0
                          + stagger * math.cos(math.radians(heading)),
                          origin_east + offset * right_east
                          + stagger * math.sin(math.radians(heading)))
                    for offset, stagger in ((-400.0, 0.0), (0.0, 900.0), (400.0, -600.0))
                )
                for index, side in enumerate(("left", "center", "right")):
                    north, east = along_centerline(strips[index], -15_000.0, 60.0)
                    selected, basis = select_runway(strips, north_m=north, east_m=east)
                    self.assertIs(selected, strips[index])
                    self.assertIn(f"{side} of 3 parallel runways", basis)


class WindAwareSelectionTests(unittest.TestCase):
    def test_into_wind_direction_beats_the_nearer_threshold(self) -> None:
        wind_from_east = (0.0, -10 * KT)  # air moving west
        entries = (
            entry("Senaki", "09", 90.0, 0.0, 0.0, wind_from_east),
            entry("Senaki", "27", 270.0, 0.0, 2500.0, wind_from_east),
        )
        selected, basis = select_runway(entries, north_m=0.0, east_m=3000.0)
        self.assertEqual(selected.runway.designator, "09")
        self.assertIn("most-into-wind", basis)
        self.assertIn("headwind 10 kt", basis)

    def test_calm_wind_keeps_the_nearest_threshold(self) -> None:
        entries = (
            entry("Senaki", "09", 90.0, 0.0, 0.0, (0.0, 0.0)),
            entry("Senaki", "27", 270.0, 0.0, 2500.0, (0.0, 0.0)),
        )
        selected, _ = select_runway(entries, north_m=0.0, east_m=3000.0)
        self.assertEqual(selected.runway.designator, "27")

    def test_unsafe_wind_is_refused_not_guessed(self) -> None:
        crosswind = (20 * KT, 0.0)  # 20 kt across an east-west runway
        entries = (
            entry("Senaki", "09", 90.0, 0.0, 0.0, crosswind),
            entry("Senaki", "27", 270.0, 0.0, 2500.0, crosswind),
        )
        with self.assertRaisesRegex(ValueError, "crosswind"):
            select_runway(entries, north_m=0.0, east_m=0.0)
        tailwind = (0.0, 8 * KT)  # air moving east: tailwind for 09
        entries = (entry("Senaki", "09", 90.0, 0.0, 0.0, tailwind),)
        with self.assertRaisesRegex(ValueError, "tailwind"):
            select_runway(entries, north_m=0.0, east_m=0.0, designator="09")

    def test_no_airbase_means_the_nearest_airbase_even_with_better_wind_elsewhere(self) -> None:
        entries = (
            entry("Near", "27", 270.0, 0.0, 1000.0, (0.0, 2 * KT)),
            entry("Far", "09", 90.0, 200_000.0, 0.0, (0.0, -15 * KT)),
        )
        selected, basis = select_runway(entries, north_m=0.0, east_m=0.0)
        self.assertEqual(selected.runway.airbase, "Near")
        self.assertIn("nearest live DCS airbase", basis)

    def test_a_distant_directory_airfield_can_be_selected_by_name(self) -> None:
        nearby = (entry("Near", "27", 270.0, 0.0, 1000.0),)
        directory = (
            entry("Near", "27", 270.0, 0.0, 1000.0),
            entry("Mozdok", "08", 80.0, 450_000.0, 300_000.0),
            entry("Mozdok", "26", 260.0, 450_500.0, 303_000.0),
        )
        catalog = merged_catalog(nearby, directory)
        self.assertEqual(len(catalog), 3)
        selected, _ = select_runway(catalog, north_m=0.0, east_m=0.0, airbase="Mozdok")
        self.assertEqual(selected.runway.airbase, "Mozdok")
        threshold = selected.runway
        distance_nm = math.hypot(threshold.threshold_x_m, threshold.threshold_z_m) / 1852
        self.assertGreater(distance_nm, 250)


if __name__ == "__main__":
    unittest.main()
