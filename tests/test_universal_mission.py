"""Offline protocol, simulator, and integration tests for universal gate-to-gate autopilot."""

from __future__ import annotations

import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from dcs_ai_pilot.mission import NM_M, Runway, RunwayCatalogEntry, runway_geometry
from dcs_ai_pilot.mission_director import FullFlightPlan, MissionDirector
from dcs_ai_pilot.models import MPS_TO_KNOTS, AxisCommand, CockpitAction, Vec3
from dcs_ai_pilot.navigation import RouteNavigator, RouteWaypoint
from dcs_ai_pilot.protocol import encode_command, parse_telemetry
from dcs_ai_pilot.simulator import SimState
from dcs_ai_pilot.startup import ColdStartConfig, ColdStartExecutor, ColdStartPlant
from dcs_ai_pilot.takeoff import (
    TakeoffConfig,
    TakeoffExecutor,
    TakeoffSimPlant,
    takeoff_rotate_speed_kts,
)
from dcs_ai_pilot.taxi import (
    SURFACE_MARKER,
    AirfieldSurfaceMap,
    GroundObstacle,
    ParkingSpot,
    TaxiExecutor,
    TaxiSimPlant,
    decode_rle_grid,
    encode_rle_grid,
    latest_airfield_surface,
    parse_airfield_surface,
    plan_taxi_route,
)

# Strictly forbidden combat/weapon/countermeasure device IDs in F-16C.
FORBIDDEN_COMBAT_DEVICES = frozenset({22, 31, 32, 33, 57, 58, 62, 63, 64, 66, 67})


def _make_synthetic_airfield(
    *,
    with_obstacle_on_short_taxiway: bool = False,
) -> tuple[AirfieldSurfaceMap, Runway]:
    """Build a realistic 15 m-resolution airfield grid with apron, two taxiways, and RWY 09."""
    # Grid: north [0..750 m] (51 rows), east [0..1500 m] (101 cols), cell = 15 m.
    rows, cols, cell = 51, 101, 15.0
    grid = bytearray(rows * cols)

    def paint_rect(n0: float, n1: float, e0: float, e1: float) -> None:
        for r in range(rows):
            n = r * cell
            if n0 <= n <= n1:
                for c in range(cols):
                    e = c * cell
                    if e0 <= e <= e1:
                        grid[r * cols + c] = 1

    # Runway 09 along north = 600 m, east = 200..1450 m (width 45 m).
    paint_rect(570.0, 630.0, 180.0, 1470.0)
    # Parallel taxiway along north = 360 m, east = 180..1200 m (width 30 m).
    paint_rect(345.0, 375.0, 180.0, 1200.0)
    # West connector from parallel taxiway to RWY 09 threshold (east = 210..240 m).
    paint_rect(345.0, 630.0, 200.0, 245.0)
    # East connector (east = 750..795 m) + alternate loop (north = 180..210 m).
    paint_rect(180.0, 630.0, 750.0, 795.0)
    paint_rect(180.0, 210.0, 200.0, 795.0)
    # Parking apron south-west (north = 90..210 m, east = 300..550 m) + connector north to parallel
    # taxiway.
    paint_rect(90.0, 210.0, 300.0, 550.0)
    paint_rect(180.0, 375.0, 345.0, 390.0)

    obstacles: list[GroundObstacle] = []
    if with_obstacle_on_short_taxiway:
        # Park a large C-130 / static obstacle right on the short direct north connector.
        obstacles.append(GroundObstacle(north_m=285.0, east_m=365.0, radius_m=22.0))

    surface = AirfieldSurfaceMap(
        airbase="Universal Test AB",
        theatre="Caucasus",
        emitted_t=10.0,
        origin_x_m=0.0,
        origin_z_m=0.0,
        cell_m=cell,
        rows=rows,
        cols=cols,
        paved=bytes(grid),
        parking=(ParkingSpot(spot_id=1, term_type=72, north_m=120.0, east_m=365.0),),
        obstacles=tuple(obstacles),
    )
    runway = Runway(
        airbase="Universal Test AB",
        designator="09",
        heading_deg=90.0,
        width_m=45.0,
        length_m=2_600.0,
        threshold_x_m=600.0,
        threshold_y_m=15.0,
        threshold_z_m=200.0,
        end_y_m=15.0,
    )
    return surface, runway


class ProtocolV4Tests(unittest.TestCase):
    def test_v4_telemetry_parses_engine_and_cockpit_and_encodes_dcsai4(self) -> None:
        packet = json.dumps(
            {
                "source": "DCSAIPilot",
                "kind": "telemetry",
                "version": 4,
                "sequence": 7,
                "model_time": 12.5,
                "aircraft": "F-16C_50",
                "position_m": {"x": 100.0, "y": 20.0, "z": 200.0},
                "attitude_rad": {"heading": 1.57, "pitch": 0.0, "bank": 0.0},
                "velocity_mps": {"x": 0.0, "y": 0.0, "z": 0.0},
                "ias_mps": 0.0,
                "vertical_speed_mps": 0.0,
                "agl_m": 2.0,
                "engine": {"rpm_pct": 66.4, "ftit_c": 510.0, "oil_pct": 74.5},
                "cockpit": {
                    "main_pwr": 1.0,
                    "jfs_run": 0.0,
                    "canopy_pos": 0.0,
                    "canopy_warn": 0.0,
                    "canopy_lock": 1.0,
                    "nws_engaged": 1.0,
                    "parking_brake": 0.0,
                    "ins_mode": 0.3,
                    "ejection_armed": 1.0,
                    "engine_warn": 0.0,
                    "hyd_oil_warn": 0.0,
                    "flcs_fault": 0.0,
                    "throttle_pos": 0.1,
                    "air_refuel_door": 0.0,
                    "rdy_lamp": 0.0,
                },
                "control_ack": {
                    "active": True,
                    "session": "abcd1234",
                    "sequence": 3,
                    "cockpit_action_applied": True,
                },
            }
        ).encode("utf-8")
        t = parse_telemetry(packet)
        assert t.engine is not None and t.cockpit is not None and t.control_ack is not None
        self.assertAlmostEqual(t.engine.rpm_pct or 0.0, 66.4)
        self.assertEqual(t.cockpit.main_pwr, 1.0)
        self.assertEqual(t.cockpit.nws_engaged, 1.0)
        self.assertTrue(t.control_ack.cockpit_action_applied)

        v4_cmd = encode_command(
            AxisCommand(
                wheel_brake=True, gear_down=True, cockpit_action=CockpitAction(3, 3001, 1.0)
            ),
            session_id="abcd1234",
            sequence=4,
            model_time=12.5,
            expires_model_time=12.7,
            armed=True,
        ).decode("ascii")
        self.assertTrue(v4_cmd.startswith("DCSAI/4|abcd1234|4|"))
        self.assertTrue(v4_cmd.endswith("|3|3001|1.0000"))

        v2_cmd = encode_command(
            AxisCommand(throttle=0.5),
            session_id="abcd1234",
            sequence=5,
            model_time=12.5,
            expires_model_time=12.7,
            armed=True,
        ).decode("ascii")
        self.assertTrue(v2_cmd.startswith("DCSAI/2|abcd1234|5|"))


class UniversalColdStartTests(unittest.TestCase):
    def test_full_cold_and_dark_startup_completes_without_combat_switches(self) -> None:
        plant = ColdStartPlant(hot=False)
        executor = ColdStartExecutor(ColdStartConfig(ins_align_wait_s=5.0))
        dt = 0.25
        for seq in range(600):
            sample = plant.telemetry(seq)
            self.assertIsNone(executor.envelope_failure(sample))
            cmd = executor.update(sample, dt=dt)
            plant.step(cmd, dt)
            if executor.complete:
                break
        self.assertTrue(executor.complete, f"ended in {executor.stage}: {executor.reason}")
        self.assertGreaterEqual(plant.rpm_pct, 60.0)
        self.assertLessEqual(plant.canopy_pos, 0.02)
        self.assertEqual(plant.canopy_lock, 1.0)
        self.assertEqual(plant.parking_brake, 0.0)
        self.assertEqual(plant.ejection_armed, 1.0)
        self.assertAlmostEqual(plant.ins_mode, 0.3)
        self.assertTrue(plant.nws_engaged)
        for act in plant.actions_log:
            self.assertNotIn(act.device, FORBIDDEN_COMBAT_DEVICES)
            self.assertFalse(
                act.device == 19 and act.command == 3002, "Master Arm must never be touched"
            )

    def test_hot_on_ramp_skips_engine_start_and_engages_nws(self) -> None:
        plant = ColdStartPlant(hot=True)
        executor = ColdStartExecutor(ColdStartConfig(ins_align_wait_s=95.0))
        dt = 0.25
        for seq in range(80):
            cmd = executor.update(plant.telemetry(seq), dt=dt)
            plant.step(cmd, dt)
            if executor.complete:
                break
        self.assertTrue(executor.complete)
        self.assertLess(plant.time_s, 10.0)
        self.assertTrue(plant.nws_engaged)


class UniversalTaxiTests(unittest.TestCase):
    def test_rle_roundtrip_and_log_parsing(self) -> None:
        surface, _ = _make_synthetic_airfield()
        rle = encode_rle_grid(surface.paved)
        self.assertEqual(decode_rle_grid(rle, surface.rows * surface.cols), surface.paved)
        line = SURFACE_MARKER + json.dumps(
            {
                "schema": "DCSAI_SURFACE/1",
                "airbase": surface.airbase,
                "theatre": surface.theatre,
                "emitted_t": surface.emitted_t,
                "origin_x_m": surface.origin_x_m,
                "origin_z_m": surface.origin_z_m,
                "cell_m": surface.cell_m,
                "rows": surface.rows,
                "cols": surface.cols,
                "rle": rle,
                "parking": [{"id": 1, "type": 72, "x": 120.0, "z": 365.0}],
                "obstacles": [{"x": 285.0, "z": 365.0, "r": 20.0}],
            }
        )
        parsed = parse_airfield_surface(line[len(SURFACE_MARKER) :])
        self.assertEqual(parsed.paved, surface.paved)
        self.assertEqual(len(parsed.parking), 1)
        self.assertEqual(len(parsed.obstacles), 1)
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "dcs.log"
            log.write_text(f"2026-12-25 INFO: {line}\n", encoding="utf-8")
            loaded = latest_airfield_surface(log, airbase="Universal Test AB")
            self.assertIsNotNone(loaded)
            assert loaded is not None
            self.assertEqual(loaded.airbase, "Universal Test AB")

            # Multi-part chunked emission (avoids DCS 4095-byte env.info line truncation).
            payload = line[len(SURFACE_MARKER) :]
            chunk_size = 60
            chunks = [payload[i : i + chunk_size] for i in range(0, len(payload), chunk_size)]
            part_lines = [
                f"2026-12-25 INFO: DCS_AI_PILOT_AIRFIELD_SURFACE_PART|2|{idx}|{len(chunks)}|{part}"
                for idx, part in enumerate(chunks, start=1)
            ]
            chunked_log = Path(tmp) / "dcs_chunked.log"
            chunked_log.write_text("\n".join(part_lines) + "\n", encoding="utf-8")
            loaded_chunked = latest_airfield_surface(chunked_log, airbase="Universal Test AB")
            self.assertIsNotNone(loaded_chunked)
            assert loaded_chunked is not None
            self.assertEqual(loaded_chunked.paved, surface.paved)
            self.assertEqual(len(loaded_chunked.parking), 1)
            self.assertEqual(len(loaded_chunked.obstacles), 1)

    def test_taxi_from_parking_shelter_and_obstacle_reroute_completes_runway_lineup(self) -> None:
        for with_obstacle in (False, True):
            with self.subTest(obstacle=with_obstacle):
                surface, runway = _make_synthetic_airfield(
                    with_obstacle_on_short_taxiway=with_obstacle
                )
                # Spawn facing north in a south-west parking bay; RWY 09 is 500 m north-west.
                route = plan_taxi_route(
                    surface,
                    start_north_m=120.0,
                    start_east_m=365.0,
                    start_heading_deg=0.0,
                    runway=runway,
                )
                self.assertFalse(route.already_on_runway)
                self.assertFalse(route.used_bridge_fallback)
                if with_obstacle:
                    # Verify every waypoint stays clear of the parked obstacle at (285, 365).
                    for wp in route.waypoints:
                        self.assertGreater(math.hypot(wp.north_m - 285.0, wp.east_m - 365.0), 20.0)

                plant = TaxiSimPlant(
                    north_m=120.0, east_m=365.0, heading_deg=0.0, nws_engaged=False
                )
                executor = TaxiExecutor(route, runway, surface=surface)
                dt = 0.1
                for seq in range(4_000):
                    sample = plant.telemetry(seq)
                    self.assertIsNone(executor.envelope_failure(sample))
                    cmd = executor.update(sample, dt=dt)
                    plant.step(cmd, dt)
                    if executor.complete:
                        break
                self.assertTrue(
                    executor.complete,
                    f"stuck at {executor.stage} wp={executor._wp_index}/{len(route.waypoints)}",
                )
                geom = runway_geometry(runway, plant.telemetry(seq))
                self.assertLess(abs(geom.lateral_m), 12.0)
                self.assertTrue(plant.nws_engaged)


class UniversalTakeoffTests(unittest.TestCase):
    def test_light_sea_level_and_heavy_hot_high_crosswind_takeoffs(self) -> None:
        cases = (
            ("SeaLevel-Light", 15.0, 3_400.0, 23_000.0, 0.0, 0.85),
            ("Kabul-Heavy-Xwind", 1_791.0, 2_300.0, 35_000.0, 15.0, 1.0),
        )
        for label, elev_m, length_m, weight_lb, xwind_kts, expected_thr in cases:
            with self.subTest(case=label):
                rwy = Runway(
                    airbase=label,
                    designator="11",
                    heading_deg=110.0,
                    width_m=45.0,
                    length_m=length_m,
                    threshold_x_m=0.0,
                    threshold_y_m=elev_m,
                    threshold_z_m=0.0,
                    end_y_m=elev_m,
                )
                plant = TakeoffSimPlant(
                    rwy,
                    weight_lb=weight_lb,
                    crosswind_kts=xwind_kts,
                    initial_lateral_m=3.0,
                    nws_engaged=True,
                )
                executor = TakeoffExecutor(
                    rwy,
                    config=TakeoffConfig(cruise_altitude_ft=elev_m / 0.3048 + 4_000.0),
                    departure_terrain_m=elev_m + 300.0,
                )
                dt = 0.05
                nws_disengaged = False
                for seq in range(3_000):
                    sample = plant.telemetry(seq)
                    self.assertIsNone(executor.envelope_failure(sample))
                    cmd = executor.update(sample, dt=dt)
                    plant.step(cmd, dt)
                    if not plant.nws_engaged:
                        nws_disengaged = True
                    if executor.complete:
                        break
                self.assertTrue(executor.complete, f"{label} ended in {executor.stage}")
                self.assertTrue(nws_disengaged, "NWS should disengage on takeoff roll")
                self.assertAlmostEqual(executor.last_guidance.target_throttle, expected_thr)
                self.assertEqual(plant.gear_val, 0.0)
                self.assertGreater(
                    takeoff_rotate_speed_kts(35_000.0),
                    takeoff_rotate_speed_kts(23_000.0),
                )


class UniversalNavigationAndDirectorTests(unittest.TestCase):
    def test_route_navigator_flies_multi_waypoint_in_crosswind_and_clears_ridge(self) -> None:
        wps = (
            RouteWaypoint("WP1", 10.0 * NM_M, 0.0, altitude_ft=6_000.0, airspeed_kts=340.0),
            RouteWaypoint("WP2", 10.0 * NM_M, 10.0 * NM_M, altitude_ft=6_000.0, airspeed_kts=340.0),
        )
        nav = RouteNavigator(wps)
        state = SimState(
            altitude_m=6_000.0 * 0.3048,
            heading_rad=0.0,
            speed_mps=340.0 / MPS_TO_KNOTS,
            north_m=0.0,
            east_m=0.0,
        )
        wind = Vec3(0.0, 0.0, 10.0)  # ~19.4 kt crosswind east
        dt = 0.05
        peak_alt_ft = 0.0
        for seq in range(7_000):
            base = state.telemetry(seq)
            # Realistic sloped mountain ridge rising from 0 m at 2 NM to 1,550 m at 5.5 NM and back
            # down.
            if 2.0 * NM_M < state.north_m < 5.5 * NM_M:
                ridge_m = 1_550.0 * (state.north_m - 2.0 * NM_M) / (3.5 * NM_M)
            elif 5.5 * NM_M <= state.north_m < 9.0 * NM_M:
                ridge_m = 1_550.0 * (9.0 * NM_M - state.north_m) / (3.5 * NM_M)
            else:
                ridge_m = 0.0
            sample = replace(
                base,
                wind_mps=wind,
                velocity_mps=Vec3(
                    base.velocity_mps.x + wind.x, base.velocity_mps.y, base.velocity_mps.z + wind.z
                ),
                agl_m=max(50.0, state.altitude_m - ridge_m),
            )
            peak_alt_ft = max(peak_alt_ft, state.altitude_m / 0.3048)
            self.assertIsNone(nav.envelope_failure(sample))
            cmd = nav.update(sample, dt=dt)
            state.step(cmd, dt)
            state.north_m += wind.x * dt
            state.east_m += wind.z * dt
            if nav.complete:
                break
        self.assertTrue(nav.complete)
        self.assertGreater(peak_alt_ft, 6_300.0, "navigator should climb over the rising ridge")

    def test_mission_director_chains_tanker_rendezvous_refuel_and_destination_handoff(self) -> None:
        from dcs_ai_pilot.refueling import RefuelingObservation, TankerState
        from dcs_ai_pilot.tanker_directory import TankerContact

        dep_rwy = Runway(
            airbase="Departure AB",
            designator="09",
            heading_deg=90.0,
            width_m=45.0,
            length_m=3_000.0,
            threshold_x_m=0.0,
            threshold_y_m=20.0,
            threshold_z_m=0.0,
            end_y_m=20.0,
        )
        dest_rwy = Runway(
            airbase="Destination AB",
            designator="27",
            heading_deg=270.0,
            width_m=45.0,
            length_m=3_000.0,
            threshold_x_m=0.0,
            threshold_y_m=40.0,
            threshold_z_m=40.0 * NM_M,
            end_y_m=40.0,
        )
        plan = FullFlightPlan(
            departure_airbase="Departure AB",
            tanker_id="Shell 1-1",
            destination_airbase="Destination AB",
            cruise_altitude_ft=18_000.0,
            target_fuel_fraction=0.90,
        )
        director = MissionDirector(
            plan,
            runway_catalog=(
                RunwayCatalogEntry(runway=dep_rwy, source="DCS_API"),
                RunwayCatalogEntry(runway=dest_rwy, source="DCS_API"),
            ),
        )
        # Start airborne -> should jump straight to TANKER_RENDEZVOUS.
        airborne_t0 = replace(
            SimState(
                time_s=1.0,
                altitude_m=18_000.0 * 0.3048,
                heading_rad=0.0,
                speed_mps=310.0 / MPS_TO_KNOTS,
                north_m=0.0,
                east_m=0.0,
            ).telemetry(1),
            aircraft="F-16C_50",
            gear_nose=0.0,
            gear_left=0.0,
            gear_right=0.0,
        )
        tanker_far = TankerContact(
            unit_id="Shell 1-1",
            aircraft="KC-135",
            callsign="Shell11",
            position_m=Vec3(12.0 * NM_M, 18_000.0 * 0.3048, 0.0),
            velocity_mps=Vec3(150.0, 0.0, 0.0),
            forward=Vec3(1.0, 0.0, 0.0),
            distance_m=12.0 * NM_M,
        )
        director.update(airborne_t0, dt=0.05, tanker_contact=tanker_far, tanker_time_s=1.0)
        self.assertEqual(director.phase, "TANKER_RENDEZVOUS")

        # Bring ownship inside rendezvous handoff box with live refueling obs -> transitions to
        # AERIAL_REFUEL.
        airborne_t2 = replace(airborne_t0, sequence=2, model_time=2.0)
        tanker_near = TankerContact(
            unit_id="Shell 1-1",
            aircraft="KC-135",
            callsign="Shell11",
            position_m=Vec3(120.0, 18_000.0 * 0.3048, 0.0),
            velocity_mps=Vec3(150.0, 0.0, 0.0),
            forward=Vec3(1.0, 0.0, 0.0),
            distance_m=120.0,
        )
        obs = RefuelingObservation(
            sequence=2,
            model_time=2.0,
            mission_id="test-mission",
            receiver_id="Pilot-1",
            receiver_type="F-16C_50",
            tanker=TankerState(
                unit_id="Shell 1-1",
                aircraft="KC-135",
                position_m=tanker_near.position_m,
                velocity_mps=tanker_near.velocity_mps,
                forward=Vec3(1.0, 0.0, 0.0),
                up=Vec3(0.0, 1.0, 0.0),
                right=Vec3(0.0, 0.0, 1.0),
                angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
            ),
            fuel_fraction=0.55,
            door_open=True,
            contact=False,
            ready_precontact=True,
            clearance="cleared",
            clearance_time=1.0,
            offline=True,
        )
        assert director.rendezvous is not None
        director.rendezvous.stage = "COMPLETE"
        director.update(
            airborne_t2,
            dt=0.05,
            tanker_contact=tanker_near,
            tanker_time_s=2.0,
            refueling_obs=obs,
        )
        self.assertEqual(director.phase, "AERIAL_REFUEL")

        # Mark refueling controller complete -> transitions to NAV_TO_DESTINATION (40 NM away).
        assert director.refueling is not None
        director.refueling.stage = "COMPLETE"
        airborne_t3 = replace(airborne_t0, sequence=3, model_time=3.0)
        obs_full = replace(obs, sequence=3, model_time=3.0, fuel_fraction=0.95)
        director.update(
            airborne_t3,
            dt=0.05,
            tanker_contact=tanker_near,
            tanker_time_s=3.0,
            refueling_obs=obs_full,
        )
        self.assertEqual(director.phase, "NAV_TO_DESTINATION")
        self.assertIsNotNone(director.destination_entry)
        self.assertEqual(director.destination_entry.runway.airbase, "Destination AB")

        # Reach destination IAF -> transitions to RECOVERY_AND_LANDING at Destination AB.
        assert director.navigator is not None
        director.navigator._complete = True
        t4 = replace(airborne_t0, sequence=4, model_time=4.0)
        director.update(t4, dt=0.05)
        self.assertEqual(director.phase, "RECOVERY_AND_LANDING")
        self.assertIsNotNone(director.recovery)
        self.assertEqual(director.recovery.runway.airbase, "Destination AB")
        # Envelope check on the exact handoff tick before recovery.update() runs must not fault.
        self.assertIsNone(director.envelope_failure(t4))

        # Stabilized GO_AROUND automatically recycles into NAV_TO_DESTINATION for a second approach.
        assert director.recovery is not None
        director.recovery._phase_tracker.phase = "UPWIND"
        director.recovery.landing._go_around_reason = "synthetic test go-around"
        director.recovery._handed_off = True
        for i in range(15):
            ti = replace(airborne_t0, sequence=10 + i, model_time=10.0 + float(i))
            director.update(ti, dt=0.05)
            if director.phase == "NAV_TO_DESTINATION":
                break
        self.assertEqual(director.phase, "NAV_TO_DESTINATION")
        self.assertEqual(director._go_around_count, 1)

    def test_mission_director_chains_cold_start_taxi_and_takeoff_end_to_end(self) -> None:
        surface, rwy = _make_synthetic_airfield(with_obstacle_on_short_taxiway=True)
        entry = RunwayCatalogEntry(runway=rwy, source="DCS_API")
        plan = FullFlightPlan(
            departure_airbase="Universal Test AB",
            destination_airbase="Universal Test AB",
            cruise_altitude_ft=8_000.0,
            skip_landing=True,
        )
        director = MissionDirector(
            plan,
            runway_catalog=(entry,),
            surface_map=surface,
            cold_start_config=ColdStartConfig(ins_align_wait_s=2.0),
        )

        # Phase 1: Cold & Dark in parking spot (120, 365).
        cs_plant = ColdStartPlant(hot=False, position_m=Vec3(120.0, 17.0, 365.0))
        for seq in range(500):
            cmd = director.update(cs_plant.telemetry(seq), dt=0.25)
            cs_plant.step(cmd, 0.25)
            if director.phase == "TAXI":
                break
        self.assertEqual(director.phase, "TAXI")

        # Phase 2: Taxi from parking bay around obstacle to RWY 09 threshold.
        taxi_plant = TaxiSimPlant(north_m=120.0, east_m=365.0, heading_deg=0.0, nws_engaged=True)
        for seq in range(4_000):
            cmd = director.update(taxi_plant.telemetry(seq), dt=0.1)
            taxi_plant.step(cmd, 0.1)
            if director.phase == "TAKEOFF":
                break
        self.assertEqual(director.phase, "TAKEOFF")

        # Phase 3: Takeoff from RWY 09 to initial climb handoff -> COMPLETE.
        to_plant = TakeoffSimPlant(rwy, weight_lb=24_500.0, nws_engaged=True)
        for seq in range(3_000):
            cmd = director.update(to_plant.telemetry(seq), dt=0.05)
            to_plant.step(cmd, 0.05)
            if director.complete:
                break
        self.assertTrue(director.complete)

    def test_departure_selects_headwind_runway_on_2200m_airfields(self) -> None:
        # Senaki-Kolkhi (2,212 m) is ample for F-16C takeoff even though 30,000 lb
        # assumed-weight landing distance checks require > 2,338 m.
        rwy_09 = Runway(
            airbase="Senaki-Kolkhi",
            designator="09",
            heading_deg=95.0,
            width_m=60.0,
            length_m=2_212.0,
            threshold_x_m=-281_692.0,
            threshold_y_m=13.0,
            threshold_z_m=646_177.0,
            end_y_m=13.0,
        )
        rwy_27 = Runway(
            airbase="Senaki-Kolkhi",
            designator="27",
            heading_deg=275.0,
            width_m=60.0,
            length_m=2_212.0,
            threshold_x_m=-281_873.0,
            threshold_y_m=13.0,
            threshold_z_m=648_382.0,
            end_y_m=13.0,
        )
        entries = (
            RunwayCatalogEntry(
                runway=rwy_09, source="DCS_API", wind_north_mps=0.0, wind_east_mps=-5.0
            ),
            RunwayCatalogEntry(
                runway=rwy_27, source="DCS_API", wind_north_mps=0.0, wind_east_mps=-5.0
            ),
        )
        director = MissionDirector(
            FullFlightPlan(departure_airbase="Senaki-Kolkhi", skip_landing=True),
            runway_catalog=entries,
        )
        tel = ColdStartPlant(hot=False, position_m=Vec3(-281_230.0, 15.0, 646_209.0)).telemetry(1)
        director.update(tel, dt=0.1)
        self.assertEqual(director.phase, "COLD_START")
        assert director.departure_entry is not None
        self.assertEqual(director.departure_entry.runway.designator, "09")

    def test_mission_director_joins_racetrack_orbiting_kc135_within_ten_minutes(self) -> None:
        from dcs_ai_pilot.refueling_simulator import RefuelingPlant
        from dcs_ai_pilot.tanker_directory import TankerContact

        # Exact live Senaki-Kolkhi -> Arco 1-1 geometry:
        # KC-135 on a 50 km N/S racetrack at 18,000 ft MSL (5486 m), 190 m/s,
        # turning 180 deg at 20 deg bank at each leg end; F-16C departs 33 km east
        # at 1,500 ft heading 092 deg (away from the tanker).
        rwy_dst = Runway(
            airbase="Kutaisi",
            designator="07",
            heading_deg=74.0,
            width_m=60.0,
            length_m=2_500.0,
            threshold_x_m=-285_000.0,
            threshold_y_m=45.0,
            threshold_z_m=683_000.0,
            end_y_m=45.0,
        )
        director = MissionDirector(
            FullFlightPlan(
                tanker_id="Arco 1-1",
                destination_airbase="Kutaisi",
                skip_cold_start=True,
                skip_taxi=True,
                skip_takeoff=True,
            ),
            runway_catalog=(RunwayCatalogEntry(runway=rwy_dst, source="DCS_API"),),
        )
        # Simulate F-16 dynamics via RefuelingPlant while driving a true 50 km racetrack KC-135.
        plant = RefuelingPlant(tanker_speed_mps=190.0)
        plant.position = Vec3(10_000.0, 500.0, 33_000.0)
        plant.heading = math.radians(92.0)

        tanker_n, tanker_e, tanker_y = 0.0, 0.0, 5_486.4
        tanker_hdg = 0.0
        tanker_speed = 190.0
        leg_dist = 0.0
        turning_remaining = 0.0
        turn_rate = 9.80665 * math.tan(math.radians(20.0)) / tanker_speed

        dt = 0.05
        contact: TankerContact | None = None
        contact_t = -10.0
        reached_complete_t: float | None = None
        closest = math.inf

        for seq in range(int(720.0 / dt)):
            # Advance racetrack KC-135 (50 km straight legs + 180 deg right turns).
            if turning_remaining > 0.0:
                d_hdg = min(turning_remaining, turn_rate * dt)
                tanker_hdg = (tanker_hdg + d_hdg) % (2.0 * math.pi)
                turning_remaining -= d_hdg
                if turning_remaining <= 1e-6:
                    leg_dist = 0.0
            else:
                leg_dist += tanker_speed * dt
                if leg_dist >= 50_000.0:
                    turning_remaining = math.pi
            tvx = tanker_speed * math.cos(tanker_hdg)
            tvz = tanker_speed * math.sin(tanker_hdg)
            tanker_n += tvx * dt
            tanker_e += tvz * dt

            own = plant.telemetry(seq)
            if own.model_time - contact_t >= 1.0:
                contact = TankerContact(
                    unit_id="Arco 1-1",
                    aircraft="KC-135",
                    callsign="Arco11",
                    position_m=Vec3(tanker_n, tanker_y, tanker_e),
                    velocity_mps=Vec3(tvx, 0.0, tvz),
                    forward=Vec3(math.cos(tanker_hdg), 0.0, math.sin(tanker_hdg)),
                    distance_m=math.dist(
                        (own.position_m.x, own.position_m.y, own.position_m.z),
                        (tanker_n, tanker_y, tanker_e),
                    ),
                )
                contact_t = own.model_time
            assert contact is not None
            cmd = director.update(
                own,
                dt=dt,
                tanker_contact=contact,
                tanker_time_s=contact_t,
            )
            assert director.rendezvous is not None and director.rendezvous.last_guidance is not None
            closest = min(closest, director.rendezvous.last_guidance.tanker_distance_m)
            plant.step(cmd, dt)
            if director.rendezvous.stage == "COMPLETE":
                reached_complete_t = own.model_time
                break

        stage = director.rendezvous.stage if director.rendezvous else None
        self.assertIsNotNone(
            reached_complete_t,
            f"failed to reach COMPLETE; ended in {stage} at closest={closest:.1f} m",
        )
        assert reached_complete_t is not None
        self.assertLess(reached_complete_t, 600.0)
        self.assertGreater(closest, 120.0)


if __name__ == "__main__":
    unittest.main()
