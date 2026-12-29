"""Universal DCS multi-map runway selection, terrain protection, and recovery matrix."""

from __future__ import annotations

import math
import unittest
from dataclasses import replace

from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.mission import (
    FEET_TO_METERS,
    NM_M,
    MissionState,
    Runway,
    RunwayCatalogEntry,
    parse_runway_row,
    runway_geometry,
)
from dcs_ai_pilot.models import MPS_TO_KNOTS, Vec3
from dcs_ai_pilot.recovery import RunwayRecoveryExecutor, select_runway
from dcs_ai_pilot.runway_suitability import (
    arrival_clearance_ft,
    choose_traffic_side,
    departure_clearance_ft,
    landing_distance,
    non_isa_density_scale,
    runway_rejection,
)
from dcs_ai_pilot.simulator import SimState

KT = 1.0 / MPS_TO_KNOTS


def _entry(
    *,
    airbase: str,
    designator: str = "09",
    heading: float = 90.0,
    length: float = 3_200.0,
    width: float = 45.0,
    elevation: float = 20.0,
    end_elevation: float | None = None,
    north: float = 0.0,
    east: float = 0.0,
    wind: tuple[float, float] | None = None,
    terrain_left: float | None = None,
    terrain_right: float | None = None,
    terrain_arrival: float | None = None,
    terrain_departure: float | None = None,
) -> RunwayCatalogEntry:
    runway = Runway(
        airbase=airbase,
        designator=designator,
        heading_deg=heading,
        width_m=width,
        length_m=length,
        threshold_x_m=north,
        threshold_y_m=elevation,
        threshold_z_m=east,
        end_y_m=elevation if end_elevation is None else end_elevation,
    )
    return RunwayCatalogEntry(
        runway=runway,
        source="DCS_API",
        wind_north_mps=None if wind is None else wind[0],
        wind_east_mps=None if wind is None else wind[1],
        terrain_left_m=terrain_left,
        terrain_right_m=terrain_right,
        terrain_arrival_m=terrain_arrival,
        terrain_departure_m=terrain_departure,
    )


def _inactive_mission(sequence: int, theatre: str) -> MissionState:
    return MissionState(
        sequence=sequence,
        received_at=1.0,
        active=False,
        fields={"phase": "SEARCH", "theatre": theatre},
    )


class ProtocolAndTerrainCatalogTests(unittest.TestCase):
    def test_parse_runway_row_supports_v5_v6_and_v7_columns(self) -> None:
        base_12 = "Kerman,16L,160,45,3800,3800,0,-120000,1751,420000,1754,DCS_API"
        row_12 = parse_runway_row(base_12)
        assert row_12 is not None
        self.assertIsNone(row_12.wind_north_mps)
        self.assertIsNone(row_12.terrain_arrival_m)

        row_16 = parse_runway_row(base_12 + ",-4.0,1.5,1800.0,2100.0")
        assert row_16 is not None
        self.assertEqual(row_16.terrain_left_m, 1800.0)
        self.assertEqual(row_16.terrain_right_m, 2100.0)
        self.assertIsNone(row_16.terrain_arrival_m)
        self.assertIsNone(row_16.terrain_departure_m)

        row_18 = parse_runway_row(base_12 + ",-4.0,1.5,1800.0,2100.0,1920.5,2450.25")
        assert row_18 is not None
        self.assertEqual(row_18.terrain_arrival_m, 1920.5)
        self.assertEqual(row_18.terrain_departure_m, 2450.25)

        # Reject malformed column counts (e.g. 17 or 19).
        self.assertIsNone(parse_runway_row(base_12 + ",-4.0,1.5,1800.0,2100.0,1920.5"))

    def test_hot_high_atmosphere_and_gusts_lengthen_stopping_distance(self) -> None:
        kabul = _entry(
            airbase="Kabul", designator="11", heading=110.0, length=2_900.0, elevation=1_791.0
        )
        isa_calm = landing_distance(kabul, weight_lb=30_000.0)
        # Hot 38 C day reduces density by ~10% across altitude.
        hot_scale = non_isa_density_scale(5_000.0, 0.90 * 0.6012)
        self.assertLess(hot_scale, 0.93)
        hot_gusty = landing_distance(
            kabul,
            weight_lb=30_000.0,
            atmosphere_scale=hot_scale,
            gust_kts=16.0,
        )
        self.assertTrue(isa_calm.suitable)
        self.assertFalse(hot_gusty.suitable)
        self.assertGreater(hot_gusty.required_m, isa_calm.required_m + 250.0)

    def test_nearest_usable_airbase_fallback_skips_unsuitable_strips(self) -> None:
        # Closest field is too short for a 30,000 lb jet; second is blocked by
        # arrival-corridor mountains; third is usable.
        short_strip = _entry(
            airbase="Forward Strip",
            designator="09",
            length=1_500.0,
            north=5_000.0,
            east=0.0,
        )
        walled_valley = _entry(
            airbase="Beslan Gorge",
            designator="10",
            length=3_000.0,
            elevation=500.0,
            north=12_000.0,
            east=0.0,
            terrain_arrival=850.0,  # Only ~350 ft below 1,500 ft pattern altitude.
        )
        main_base = _entry(
            airbase="Mozdok",
            designator="08",
            heading=80.0,
            length=3_500.0,
            elevation=155.0,
            north=25_000.0,
            east=5_000.0,
            terrain_left=160.0,
            terrain_right=160.0,
            terrain_arrival=170.0,
            terrain_departure=170.0,
        )
        catalog = (short_strip, walled_valley, main_base)

        selected, basis = select_runway(catalog, north_m=0.0, east_m=0.0)
        self.assertEqual(selected.runway.airbase, "Mozdok")
        self.assertIn("skipped closer unsuitable", basis)
        self.assertIn("Forward Strip", basis)
        self.assertIn("Beslan Gorge", basis)

        # Requesting an unsuitable airbase explicitly must still refuse (never silently divert).
        with self.assertRaisesRegex(ValueError, "arrival corridor terrain"):
            select_runway(catalog, north_m=0.0, east_m=0.0, airbase="Beslan Gorge")
        with self.assertRaisesRegex(ValueError, "needs"):
            select_runway(catalog, north_m=0.0, east_m=0.0, airbase="Forward Strip")

    def test_arrival_and_departure_terrain_floors_protect_recovery_and_go_around(self) -> None:
        # Mountain valley: runway at 500 m, moderate arrival ridge at 750 m
        # (still >= 500 ft below pattern? 500 + 457.2 = 957.2 m; 957.2 - 750 = 207.2 m = 680 ft >=
        # 500 ft),
        # tall departure ridge at 1,050 m (needs go-around climb above 1,050 m + 1,000 ft).
        valley = _entry(
            airbase="Kola Fjord",
            designator="25",
            heading=250.0,
            length=3_100.0,
            elevation=500.0,
            terrain_left=520.0,
            terrain_right=1_100.0,
            terrain_arrival=750.0,
            terrain_departure=1_050.0,
        )
        self.assertIsNone(runway_rejection(valley, max_crosswind_kts=15.0, max_tailwind_kts=5.0))
        self.assertGreater(arrival_clearance_ft(valley) or 0.0, 500.0)
        self.assertLess(departure_clearance_ft(valley) or 0.0, 0.0)

        side, _ = choose_traffic_side(valley)
        self.assertEqual(side, "left")

        executor = RunwayRecoveryExecutor(
            valley.runway,
            traffic_side=side,
            cruise_altitude_ft=3_200.0,
            runway_source="DCS_API",
            selection_basis="fjord terrain test",
            arrival_terrain_m=valley.terrain_arrival_m,
            departure_terrain_m=valley.terrain_departure_m,
        )
        # 10 NM before initial: arrival floor must hold >= 750 m + 1,000 ft (~3,460 ft MSL).
        far_state = SimState(
            altitude_m=3_200.0 * FEET_TO_METERS,
            heading_rad=valley.runway.heading_rad,
            speed_mps=320.0 / MPS_TO_KNOTS,
            north_m=-15.0 * NM_M * math.cos(valley.runway.heading_rad),
            east_m=-15.0 * NM_M * math.sin(valley.runway.heading_rad),
        )
        guidance = executor.guidance(far_state.telemetry(1), _inactive_mission(1, "Kola"))
        expected_floor_ft = 750.0 / FEET_TO_METERS + 1_000.0
        self.assertGreaterEqual(guidance.directive.altitude_ft, expected_floor_ft - 1.0)

        # Go-around target must climb well above the 1,050 m departure ridge (+1,000 ft).
        landing = LandingProfileExecutor(
            valley.runway,
            traffic_side="left",
            departure_terrain_m=valley.terrain_departure_m,
        )
        expected_ga_msl_ft = 1_050.0 / FEET_TO_METERS + 1_000.0
        self.assertGreaterEqual(
            valley.runway.threshold_y_m / FEET_TO_METERS + landing._go_around_target_agl_ft,
            expected_ga_msl_ft - 1.0,
        )


class MultiMapUniversalRecoveryMatrixTests(unittest.TestCase):
    """Exercise closed-loop recovery across representative runways from 10 DCS maps."""

    # (map_name, airbase, rwy, heading_deg, elev_m, end_elev_m, length_m, width_m,
    #  north_m, east_m, traffic_side, wind_mps)
    DCS_MAP_PROFILES: tuple[tuple[object, ...], ...] = (
        (
            "Caucasus",
            "Batumi",
            "13",
            126.0,
            10.0,
            11.0,
            2_500.0,
            45.0,
            -356_000.0,
            617_000.0,
            "right",
            Vec3(3.0, 0.0, -4.0),
        ),
        (
            "PersianGulf",
            "Kerman",
            "16L",
            160.0,
            1_751.0,
            1_754.0,
            3_800.0,
            45.0,
            440_000.0,
            82_000.0,
            "left",
            Vec3(4.0, 0.0, 2.5),
        ),
        (
            "Syria",
            "Incirlik",
            "05",
            50.0,
            73.0,
            70.0,
            3_050.0,
            45.0,
            220_000.0,
            -45_000.0,
            "left",
            Vec3(-2.0, 0.0, -5.0),
        ),
        (
            "Nevada",
            "Nellis AFB",
            "21L",
            211.0,
            569.0,
            560.0,
            3_080.0,
            60.0,
            -397_000.0,
            -17_000.0,
            "left",
            Vec3(4.0, 0.0, 3.0),
        ),
        (
            "Kola",
            "Bodo",
            "07",
            71.0,
            13.0,
            14.0,
            2_794.0,
            45.0,
            85_000.0,
            -310_000.0,
            "right",
            Vec3(5.0, 0.0, -2.0),
        ),
        (
            "Sinai",
            "Dead Sea Strip",
            "18",
            180.0,
            -380.0,
            -382.0,
            2_800.0,
            40.0,
            110_000.0,
            140_000.0,
            "left",
            Vec3(3.0, 0.0, 3.0),
        ),
        (
            "GermanyCW",
            "Ramstein",
            "27",
            268.0,
            238.0,
            235.0,
            3_200.0,
            45.0,
            -120_000.0,
            -220_000.0,
            "right",
            Vec3(1.5, 0.0, 5.5),
        ),
        (
            "Marianas",
            "Andersen AFB",
            "06R",
            63.0,
            186.0,
            189.0,
            3_414.0,
            60.0,
            52_000.0,
            18_000.0,
            "right",
            Vec3(-3.0, 0.0, -4.5),
        ),
        (
            "Afghanistan",
            "Kabul",
            "11",
            110.0,
            1_791.0,
            1_785.0,
            3_500.0,
            50.0,
            195_000.0,
            310_000.0,
            "left",
            Vec3(-2.0, 0.0, -4.0),
        ),
        (
            "SouthAtlantic",
            "Mount Pleasant",
            "28",
            280.0,
            74.0,
            72.0,
            2_590.0,
            45.0,
            -90_000.0,
            120_000.0,
            "left",
            Vec3(5.0, 0.0, 4.0),
        ),
    )

    def test_every_map_profile_recovers_to_break_on_centerline_and_altitude(self) -> None:
        for (
            theatre,
            airbase,
            designator,
            heading_deg,
            elev_m,
            end_elev_m,
            length_m,
            width_m,
            north_m,
            east_m,
            traffic_side,
            wind,
        ) in self.DCS_MAP_PROFILES:
            with self.subTest(theatre=theatre, airbase=airbase, rwy=designator):
                runway = Runway(
                    airbase=str(airbase),
                    designator=str(designator),
                    heading_deg=float(heading_deg),
                    width_m=float(width_m),
                    length_m=float(length_m),
                    threshold_x_m=float(north_m),
                    threshold_y_m=float(elev_m),
                    threshold_z_m=float(east_m),
                    end_y_m=float(end_elev_m),
                )
                entry = RunwayCatalogEntry(
                    runway=runway,
                    source="DCS_API",
                    wind_north_mps=wind.x,
                    wind_east_mps=wind.z,
                )
                self.assertIsNone(
                    runway_rejection(entry, max_crosswind_kts=15.0, max_tailwind_kts=5.0)
                )
                heading = runway.heading_rad
                along, lateral = -14.0 * NM_M, 2.5 * NM_M
                start_alt_m = elev_m + 4_200.0 * FEET_TO_METERS
                state = SimState(
                    altitude_m=start_alt_m,
                    heading_rad=heading + math.radians(30.0),
                    speed_mps=320.0 / MPS_TO_KNOTS,
                    north_m=runway.threshold_x_m
                    + along * math.cos(heading)
                    - lateral * math.sin(heading),
                    east_m=runway.threshold_z_m
                    + along * math.sin(heading)
                    + lateral * math.cos(heading),
                )
                executor = RunwayRecoveryExecutor(
                    runway,
                    traffic_side=str(traffic_side),
                    cruise_altitude_ft=start_alt_m / FEET_TO_METERS,
                    runway_source="DCS_API",
                    selection_basis=f"{theatre} matrix",
                )
                dt = 0.05
                sample = state.telemetry(0)
                for seq in range(5_000):
                    raw = state.telemetry(seq)
                    air = raw.velocity_mps
                    sample = replace(
                        raw,
                        agl_m=state.altitude_m - elev_m,
                        wind_mps=wind,
                        velocity_mps=Vec3(air.x + wind.x, air.y, air.z + wind.z),
                    )
                    command = executor.update(sample, _inactive_mission(seq, str(theatre)), dt=dt)
                    self.assertIsNone(executor.envelope_failure(sample))
                    if executor.last_guidance.control_stage == "BREAK_ENTRY":
                        break
                    state.step(command, dt)
                    state.north_m += wind.x * dt
                    state.east_m += wind.z * dt

                self.assertEqual(executor.current_phase, "INITIAL")
                self.assertEqual(executor.last_guidance.control_stage, "BREAK_ENTRY")
                geom = runway_geometry(runway, sample)
                self.assertLess(abs(geom.lateral_m), 55.0)
                self.assertAlmostEqual(
                    (state.altitude_m - elev_m) / FEET_TO_METERS,
                    1_500.0,
                    delta=220.0,
                )
                self.assertAlmostEqual(sample.ias_kts or 0.0, 320.0, delta=25.0)

    def test_final_turn_crosswind_overshoot_recaptures_and_tapers_bank_by_300ft(self) -> None:
        """Regressions from live Al Dhafra crosswind (362fdd) and heavy 34k (9402ac) passes."""
        runway = Runway(
            airbase="Al Dhafra AFB",
            designator="13",
            heading_deg=127.95,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=-211_877.5,
            threshold_y_m=16.0,
            threshold_z_m=-174_306.9,
            end_y_m=16.0,
        )
        # 1) Far-side overshoot in FINAL_TURN (right traffic, drifted 250 m left):
        #    must command an active right intercept (>= +6 deg past crab), not parallel flight.
        executor = LandingProfileExecutor(runway, traffic_side="right")
        executor._downwind_established = True
        executor._final_turn_started = True
        hdg = runway.heading_rad
        along_m, lat_m = -4_000.0, -250.0  # 250 m left of centerline on right-traffic turn
        state = SimState(
            altitude_m=16.0 + 700.0 * FEET_TO_METERS,
            heading_rad=hdg,
            speed_mps=175.0 / MPS_TO_KNOTS,
            north_m=runway.threshold_x_m + along_m * math.cos(hdg) - lat_m * math.sin(hdg),
            east_m=runway.threshold_z_m + along_m * math.sin(hdg) + lat_m * math.cos(hdg),
        )
        wind = Vec3(14.0, 0.0, -5.0)  # 15.5 kt right crosswind + headwind
        raw = state.telemetry(1)
        air = raw.velocity_mps
        sample = replace(
            raw,
            agl_m=700.0 * FEET_TO_METERS,
            wind_mps=wind,
            velocity_mps=Vec3(air.x + wind.x, air.y, air.z + wind.z),
            gear_nose=1.0,
            gear_left=1.0,
            gear_right=1.0,
        )
        executor.airframe.update(sample)
        mission = MissionState(
            sequence=1, received_at=1.0, active=True, fields={"phase": "FINAL_TURN"}
        )
        guidance = executor.guidance(sample, mission)
        crab = executor.wind_correction_deg(sample)
        intercept_past_crab = (
            guidance.directive.heading_deg - (runway.heading_deg + crab) + 180.0
        ) % 360.0 - 180.0
        self.assertGreater(intercept_past_crab, 6.0)
        self.assertGreaterEqual(guidance.max_bank_deg, 15.0)

        # 2) Heavy jet approaching 320 ft AGL in FINAL_TURN must cap bank <= 18 deg
        #    before reaching the 300-ft (20 deg) stability gate.
        low_lat_m = 100.0
        low_state = SimState(
            altitude_m=16.0 + 325.0 * FEET_TO_METERS,
            heading_rad=math.radians(121.0),
            bank_rad=math.radians(30.0),
            speed_mps=192.0 / MPS_TO_KNOTS,
            north_m=runway.threshold_x_m - 3_100.0 * math.cos(hdg) - low_lat_m * math.sin(hdg),
            east_m=runway.threshold_z_m - 3_100.0 * math.sin(hdg) + low_lat_m * math.cos(hdg),
        )
        low_sample = replace(
            low_state.telemetry(2),
            agl_m=325.0 * FEET_TO_METERS,
            gear_nose=1.0,
            gear_left=1.0,
            gear_right=1.0,
        )
        low_guidance = executor.guidance(low_sample, mission)
        self.assertLessEqual(low_guidance.max_bank_deg, 18.0)

    def test_opposite_direction_arrival_routes_via_clear_traffic_side_and_respects_agl_floor(
        self,
    ) -> None:
        """Regression from live Caucasus Senaki RWY 27 arrival from the west."""
        senaki = Runway(
            airbase="Senaki-Kolkhi",
            designator="27",
            heading_deg=274.71,
            width_m=60.0,
            length_m=2_211.6,
            threshold_x_m=-281_873.2,
            threshold_y_m=13.2,
            threshold_z_m=648_381.6,
            end_y_m=13.2,
        )
        # Start 11 NM west of Senaki heading east (opposite to RWY 27), with a
        # 210 m (689 ft) foothill ridge to the north.
        state = SimState(
            altitude_m=1_400.0,
            heading_rad=math.radians(90.0),
            speed_mps=320.0 / MPS_TO_KNOTS,
            north_m=-281_650.0,
            east_m=647_180.0 - 11.0 * NM_M,
        )
        executor = RunwayRecoveryExecutor(
            senaki,
            traffic_side="left",
            cruise_altitude_ft=1_400.0 / FEET_TO_METERS,
            runway_source="DCS_API",
            selection_basis="Senaki opposite-end arrival regression",
        )
        dt = 0.05
        max_north_intrusion_m = -1e9
        for seq in range(14_000):
            # Model a 220 m hill whenever north of Senaki by > 4 km.
            hill_m = 220.0 if state.north_m > senaki.threshold_x_m + 4_000.0 else 13.2
            sample = replace(state.telemetry(seq), agl_m=max(5.0, state.altitude_m - hill_m))
            command = executor.update(sample, _inactive_mission(seq, "Caucasus"), dt=dt)
            self.assertIsNone(executor.envelope_failure(sample))
            max_north_intrusion_m = max(max_north_intrusion_m, state.north_m - senaki.threshold_x_m)
            if executor.last_guidance.control_stage == "BREAK_ENTRY":
                break
            state.step(command, dt)

        self.assertEqual(executor.current_phase, "INITIAL")
        self.assertEqual(executor.last_guidance.control_stage, "BREAK_ENTRY")
        # Kept the reversal on the southern (left traffic) side, never swinging
        # 13 km north into foothills.
        self.assertLess(max_north_intrusion_m, 3_500.0)
        geom = runway_geometry(senaki, sample)
        self.assertLess(abs(geom.lateral_m), 55.0)


if __name__ == "__main__":
    unittest.main()
