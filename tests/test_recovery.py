from __future__ import annotations

import math
import unittest
from dataclasses import replace

from dcs_ai_pilot.mission import (
    NM_M,
    MissionState,
    Runway,
    RunwayCatalogEntry,
    runway_geometry,
)
from dcs_ai_pilot.models import MPS_TO_KNOTS, FlightDirective, Telemetry, Vec3
from dcs_ai_pilot.recovery import (
    DEBRIEF_ROLLOUT_SOURCE,
    LIVE_LOSS_MIRROR_SOURCE,
    RunwayRecoveryExecutor,
    select_runway,
)
from dcs_ai_pilot.simulator import SimState

RUNWAY = Runway(
    airbase="Al Dhafra AFB",
    designator="13L",
    heading_deg=45.0,
    width_m=60.0,
    length_m=3_475.8,
    threshold_x_m=0.0,
    threshold_y_m=0.0,
    threshold_z_m=0.0,
)
RECIPROCAL_RUNWAY = replace(
    RUNWAY, designator="31R", heading_deg=RUNWAY.reciprocal_deg,
    threshold_x_m=RUNWAY.length_m * math.cos(RUNWAY.heading_rad),
    threshold_z_m=RUNWAY.length_m * math.sin(RUNWAY.heading_rad),
    end_y_m=RUNWAY.threshold_y_m,
)


def inactive_mission(sequence: int = 1) -> MissionState:
    return MissionState(
        sequence=sequence,
        received_at=1.0,
        active=False,
        fields={"phase": "SEARCH", "theatre": "PersianGulf"},
    )


def live_mission(phase: str, sequence: int = 1) -> MissionState:
    return MissionState(
        sequence=sequence,
        received_at=1.0,
        active=True,
        fields={
            "phase": phase,
            "version": "0.3.0",
            "runway_airbase": RUNWAY.airbase,
            "runway_name": RUNWAY.designator,
            "runway_heading": str(RUNWAY.heading_deg),
            "runway_width": str(RUNWAY.width_m),
            "runway_length": str(RUNWAY.length_m),
            "runway_threshold_x": str(RUNWAY.threshold_x_m),
            "runway_threshold_z": str(RUNWAY.threshold_z_m),
            "runway_threshold_elevation": str(RUNWAY.threshold_y_m),
        },
    )


def ground_mission(
    phase: str, sequence: int = 1, *, catalog_runway: Runway = RUNWAY,
) -> MissionState:
    mission = live_mission(phase, sequence)
    fields = {
        **mission.fields,
        "player": "New callsign",
        "unit_type": "F-16C_50",
        "state_source": "F16LT external runtime hook dcs.log relay",
        "nearby_runway_count": "1",
        "nearby_runway_1": ",".join(str(value) for value in (
            catalog_runway.airbase, catalog_runway.designator,
            catalog_runway.heading_deg, catalog_runway.width_m,
            catalog_runway.length_m, catalog_runway.length_m, 0,
            catalog_runway.threshold_x_m, catalog_runway.threshold_y_m,
            catalog_runway.threshold_z_m,
            catalog_runway.surface_elevation_m(catalog_runway.length_m),
            "F16LT_API",
        )),
    }
    if phase == "SEARCH":
        fields = {key: value for key, value in fields.items() if not key.startswith("runway_")}
    return replace(mission, fields=fields)


def ground_sample(
    sequence: int = 1, *, model_time: float = 229.0,
    speed_kts: float = 105.2, along_m: float = 2503.0,
) -> Telemetry:
    return replace(
        SimState(
            time_s=model_time, altitude_m=6.1 * 0.3048,
            heading_rad=RUNWAY.heading_rad, speed_mps=speed_kts / MPS_TO_KNOTS,
            north_m=along_m * math.cos(RUNWAY.heading_rad),
            east_m=along_m * math.sin(RUNWAY.heading_rad),
        ).telemetry(sequence),
        gear_nose=1.0, gear_left=1.0, gear_right=1.0,
    )


def primed_ground_rollout() -> RunwayRecoveryExecutor:
    executor = RunwayRecoveryExecutor(
        RUNWAY, cruise_altitude_ft=1500,
        runway_source="F16LT_API", selection_basis="ground rollout regression",
    )
    for sequence in range(11):
        executor.update(
            ground_sample(sequence, model_time=222.0 + sequence * 0.1),
            ground_mission("ROLLOUT" if sequence < 5 else "DEBRIEF", sequence), dt=0.1,
        )
    return executor


class RunwayRecoveryTests(unittest.TestCase):
    def test_ground_rollout_brakes_to_stop_after_grader_clears_runway(self) -> None:
        """One-dimensional ground plant; no wheel-impact or steering fidelity claim."""
        for braking_mps2, catalog_runway in (
            (2.5, RUNWAY), (4.0, RUNWAY), (2.5, RECIPROCAL_RUNWAY),
        ):
            with self.subTest(braking_mps2=braking_mps2, catalog=catalog_runway.designator):
                executor = RunwayRecoveryExecutor(
                    RUNWAY, cruise_altitude_ft=1500,
                    runway_source="F16LT_API", selection_basis="ground rollout simulation",
                )
                dt, coast_mps2, reset_s = 0.1, 0.7, 6.5
                # Anchor the scoring reset at the recorded 105.2 kt / 2503 m.
                reset_speed_mps = 105.2 / MPS_TO_KNOTS
                speed_mps = reset_speed_mps + coast_mps2 * reset_s
                along_m = 2503.0 - (speed_mps + reset_speed_mps) * reset_s / 2.0
                saw_braking = False
                saw_continuation = False
                for sequence in range(600):
                    elapsed = sequence * dt
                    phase = "ROLLOUT" if elapsed < 0.5 else (
                        "DEBRIEF" if elapsed < reset_s else "SEARCH"
                    )
                    mission = ground_mission(phase, sequence, catalog_runway=catalog_runway)
                    sample = ground_sample(
                        sequence, model_time=222.0 + elapsed,
                        speed_kts=speed_mps * MPS_TO_KNOTS, along_m=along_m,
                    )
                    command = executor.update(sample, mission, dt=dt)
                    self.assertEqual(command.throttle, 0.0)
                    self.assertTrue(command.gear_down)
                    self.assertIn(executor.last_guidance.control_stage, {"ROLLOUT", "STOPPED"})
                    if phase == "SEARCH":
                        self.assertIsNone(mission.runway())
                        self.assertEqual(mission.phase, "SEARCH")
                        self.assertEqual(
                            executor.last_guidance.phase_source, DEBRIEF_ROLLOUT_SOURCE,
                        )
                        self.assertEqual(executor.current_phase, "DEBRIEF")
                        saw_continuation = True
                    if command.wheel_brake:
                        # Limited runway can now require settled-ground braking
                        # before the normal 95-kt trigger. The dedicated braking
                        # simulator also verifies that trigger with ample pavement.
                        self.assertLessEqual(sample.ground_speed_kts, 135.0)
                        self.assertTrue(sample.gear_down)
                        self.assertLessEqual(sample.agl_m, 7.0 * 0.3048)
                        self.assertLessEqual(command.pitch, 0.0)
                        saw_braking = True
                    if executor.last_guidance.control_stage == "STOPPED":
                        break
                    deceleration = braking_mps2 if command.wheel_brake else coast_mps2
                    next_speed = max(0.0, speed_mps - deceleration * dt)
                    along_m += (speed_mps + next_speed) * dt / 2.0
                    speed_mps = next_speed
                self.assertTrue(saw_continuation)
                self.assertTrue(saw_braking)
                self.assertEqual(executor.last_guidance.control_stage, "STOPPED")
                self.assertLessEqual(sample.ground_speed_kts, 1.0)
                self.assertLess(runway_geometry(RUNWAY, sample).along_m, RUNWAY.length_m)
                self.assertTrue(command.wheel_brake)
                self.assertIsNone(executor.landing.go_around_reason)

    def test_debrief_handoff_accepts_rollout_on_a_humped_runway(self) -> None:
        """Abu Dhabi Intl 13 (2026-10-04): the line between the surveyed ends
        (10.7 m and 28.0 m) sat 23 ft under the wheels at 2,108 m, so the
        trainer's DEBRIEF clear-out disarmed a 109-kt rollout."""

        runway = replace(RUNWAY, length_m=3031.6, threshold_y_m=10.7, end_y_m=28.0)
        executor = RunwayRecoveryExecutor(
            runway, cruise_altitude_ft=1500,
            runway_source="F16LT_API", selection_basis="humped runway regression",
        )
        along = 2108.0
        sample = ground_sample(speed_kts=126.0, along_m=along)
        on_pavement = replace(sample, position_m=Vec3(
            sample.position_m.x, 28.0 + 6.1 * 0.3048, sample.position_m.z,
        ))
        self.assertTrue(executor._ground_rollout_sample(on_pavement))
        # Radar AGL that places the ground outside the runway's surveyed
        # elevation range still has to agree with the surveyed line.
        floating = replace(on_pavement, position_m=Vec3(
            sample.position_m.x, 40.0 + 6.1 * 0.3048, sample.position_m.z,
        ))
        self.assertFalse(executor._ground_rollout_sample(floating))

    def test_ground_debrief_handoff_keeps_mission_and_contact_faults(self) -> None:
        sample, mission = ground_sample(), ground_mission("SEARCH")
        wrong_catalog = mission.fields["nearby_runway_1"].split(",")
        wrong_catalog[7] = "100.0"  # Inside the old 150-m airborne match; wrong pavement.
        field_changes = (
            {"version": "0.4.0"}, {"player": "Another pilot"},
            {"unit_type": "Another aircraft"}, {"state_source": "another relay"},
            {"nearby_runway_count": "0"}, {"ownship_in_air": "1"},
            {"nearby_runway_1": ",".join(wrong_catalog)},
            {**live_mission("SEARCH").fields, "runway_width": "30.0"},
            ground_mission("SEARCH", catalog_runway=replace(
                RECIPROCAL_RUNWAY,
                threshold_x_m=RECIPROCAL_RUNWAY.threshold_x_m + 100.0,
            )).fields,
        )
        cases = [("missing/stale mission", sample, None),
                 ("inactive mission", sample, replace(mission, active=False))]
        cases.extend(
            (str(changes), sample, replace(mission, fields={**mission.fields, **changes}))
            for changes in field_changes
        )
        cases.extend((label, replace(sample, **changes), mission) for label, changes in (
            ("time rewind", {"model_time": 2.0}),
            ("handoff expiry", {"model_time": 283.0}),
            ("airborne", {"agl_m": 25.0 * 0.3048}),
            ("climbing", {"vertical_speed_mps": 2.0}),
            ("unknown gear", {"gear_nose": None}),
            ("missing velocity", {"velocity_mps": None}),
            ("off runway", {"position_m": Vec3(2503, 6.1 * 0.3048, 0)}),
        ))
        for label, changed_sample, changed_mission in cases:
            with self.subTest(case=label):
                executor = primed_ground_rollout()
                with self.assertRaisesRegex(ValueError, "live F16LT state disappeared"):
                    executor.update(changed_sample, changed_mission, dt=0.1)

    def test_ground_handoff_needs_active_debrief_and_is_cleared_by_reset(self) -> None:
        for preview_debrief in (False, True):
            executor = RunwayRecoveryExecutor(
                RUNWAY, cruise_altitude_ft=1500,
                runway_source="F16LT_API", selection_basis="debrief authorization regression",
            )
            for sequence in range(10):
                executor.update(
                    ground_sample(sequence, model_time=222.0 + sequence * 0.1),
                    ground_mission("ROLLOUT"), dt=0.1,
                )
            if preview_debrief:
                for sequence in range(10):
                    executor.guidance(
                        ground_sample(sequence, model_time=223.0 + sequence * 0.1),
                        ground_mission("DEBRIEF"),
                    )
            # The trainer resetting mid-rollout continues the rollout on the
            # mirror (live 2026-10-08 run 8 released control at 112 kt) and,
            # retaining runway metadata during SEARCH, never requests a takeoff.
            for search in (ground_mission("SEARCH"), live_mission("SEARCH")):
                executor.update(ground_sample(), search, dt=0.1)
                self.assertEqual(executor.current_phase, "ROLLOUT")
                assert executor.last_guidance is not None
                self.assertIn(executor.last_guidance.control_stage, {"ROLLOUT", "STOPPED"})
                self.assertEqual(executor.last_guidance.phase_source, LIVE_LOSS_MIRROR_SOURCE)

        executor = primed_ground_rollout()
        self.assertIn(
            "not in DEBRIEF",
            executor.arming_failure(ground_sample(), ground_mission("SEARCH")) or "",
        )
        executor.reset()
        executor.update(ground_sample(), ground_mission("ROLLOUT"), dt=0.1)
        executor.update(ground_sample(), ground_mission("SEARCH"), dt=0.1)
        self.assertEqual(executor.current_phase, "ROLLOUT")

    def test_startup_pitch_damping_reduces_lagged_flight_path_overshoot(self) -> None:
        """Exercise a delayed flight-path plant, not only a saved axis sample."""
        results = []
        for damped in (False, True):
            controller = RunwayRecoveryExecutor(
                RUNWAY, cruise_altitude_ft=1500,
                runway_source="DCS_API", selection_basis="startup lag regression",
            ).navigation_controller
            if not damped:
                controller.config = replace(controller.config, pitch_rate_damping=0.0)
            state = SimState(
                altitude_m=1719.9 * 0.3048, speed_mps=426.0 / MPS_TO_KNOTS,
                pitch_rad=math.radians(-1.3), vertical_speed_mps=-1960.7 * 0.3048 / 60,
            )
            trace = []
            for sequence in range(800):
                sample = state.telemetry(sequence)
                command = controller.update(sample, FlightDirective(0, 1500, 320), dt=0.05)
                previous_vs, previous_altitude = state.vertical_speed_mps, state.altitude_m
                state.step(command, 0.05)
                # One-second lag represents lift/flight-path response after
                # nose motion. This regression plant is not a DCS flight model.
                state.vertical_speed_mps = previous_vs + 0.05 / 1.05 * (
                    state.vertical_speed_mps - previous_vs
                )
                state.altitude_m = previous_altitude + state.vertical_speed_mps * 0.05
                trace.append(state.vertical_speed_mps)
            results.append(max(trace))
            if damped:
                self.assertGreater(min(trace), -12.0)
                self.assertLess(abs(state.altitude_m / 0.3048 - 1500), 100)
        self.assertGreater(results[0], 1.0)
        self.assertLess(results[1], results[0] * 0.25)

    def test_live_airborne_signal_overrides_export_contact_proxy(self) -> None:
        executor = RunwayRecoveryExecutor(
            RUNWAY, cruise_altitude_ft=1500, runway_source="DCS_API", selection_basis="test"
        )
        executor._phase_tracker.phase = "SHORT_FINAL"
        state = SimState(
            altitude_m=2.0, north_m=300 / math.sqrt(2), east_m=300 / math.sqrt(2),
            heading_rad=RUNWAY.heading_rad, speed_mps=140 / MPS_TO_KNOTS,
        )
        airborne = replace(inactive_mission(), fields={"ownship_in_air": "1"})
        on_ground = replace(inactive_mission(), fields={"ownship_in_air": "0"})
        for sequence in range(10):
            sample = replace(
                state.telemetry(sequence), model_time=sequence * 0.1,
                gear_nose=1, gear_left=1, gear_right=1,
            )
            executor.update(sample, airborne, dt=0.1)
        self.assertEqual(executor.current_phase, "SHORT_FINAL")
        executor.update(replace(sample, sequence=10, model_time=1.0), on_ground, dt=0.1)
        self.assertEqual(executor.current_phase, "TOUCHDOWN")
        bounce = replace(
            sample, sequence=11, model_time=1.1, agl_m=30, vertical_speed_mps=3,
            position_m=Vec3(state.north_m, 30, state.east_m),
        )
        command = executor.update(bounce, airborne, dt=0.1)
        self.assertEqual(executor.current_phase, "UPWIND")
        self.assertEqual(executor.last_guidance.control_stage, "GO_AROUND")
        self.assertFalse(command.wheel_brake)

    def test_airport_recovery_is_invariant_to_heading_location_and_elevation(self) -> None:
        for heading_deg, elevation_m, width_m in (
            (0, 0, 45), (90, 1500, 60), (180, 200, 35), (270, 800, 50), (359, 20, 45)
        ):
            with self.subTest(heading=heading_deg, elevation=elevation_m):
                runway = replace(
                    RUNWAY, airbase=f"Airport {heading_deg}", heading_deg=heading_deg,
                    threshold_x_m=1_500_000, threshold_z_m=-2_500_000,
                    threshold_y_m=elevation_m, width_m=width_m,
                )
                heading = runway.heading_rad
                along, lateral = -18 * NM_M, 4 * NM_M
                state = SimState(
                    altitude_m=elevation_m + 5000 * 0.3048,
                    heading_rad=heading + math.radians(35), speed_mps=320 / MPS_TO_KNOTS,
                    north_m=runway.threshold_x_m + along * math.cos(heading)
                    - lateral * math.sin(heading),
                    east_m=runway.threshold_z_m + along * math.sin(heading)
                    + lateral * math.cos(heading),
                )
                executor = RunwayRecoveryExecutor(
                    runway, cruise_altitude_ft=state.altitude_m / 0.3048,
                    runway_source="DCS_API", selection_basis="terrain-independent replay",
                )
                for sequence in range(6000):
                    sample = replace(
                        state.telemetry(sequence), agl_m=state.altitude_m - elevation_m
                    )
                    command = executor.update(sample, inactive_mission(sequence), dt=0.05)
                    self.assertIsNone(executor.envelope_failure(sample))
                    if executor.current_phase == "INITIAL":
                        break
                    state.step(command, 0.05)
                self.assertEqual(executor.current_phase, "INITIAL")
                geometry = runway_geometry(runway, sample)
                self.assertLess(abs(geometry.lateral_nm), 0.5)
                self.assertAlmostEqual(sample.agl_m / 0.3048, 1500, delta=350)

    def test_selects_requested_airbase_and_direction_from_live_geometry(self) -> None:
        reciprocal = Runway(
            airbase="Al Dhafra AB",
            designator="31R",
            heading_deg=225.0,
            width_m=60.0,
            length_m=3_475.8,
            threshold_x_m=2_457.8,
            threshold_y_m=0.0,
            threshold_z_m=2_457.8,
        )
        entries = (
            RunwayCatalogEntry(RUNWAY, "F16LT_API"),
            RunwayCatalogEntry(reciprocal, "F16LT_API"),
        )

        selected, basis = select_runway(
            entries,
            north_m=-10_000.0,
            east_m=-10_000.0,
            airbase="Al Dhafra",
            designator="RWY 13L",
        )
        self.assertIs(selected.runway, RUNWAY)
        self.assertIn("requested live DCS", basis)

        nearest, nearest_basis = select_runway(
            entries,
            north_m=3_000.0,
            east_m=3_000.0,
        )
        self.assertIs(nearest.runway, reciprocal)
        self.assertIn("nearest", nearest_basis)

    def test_live_phase_handoff_is_guarded_and_survives_losing_the_trainer(self) -> None:
        state = SimState(
            heading_rad=RUNWAY.heading_rad,
            altitude_m=1_500.0 * 0.3048,
            speed_mps=320.0 / MPS_TO_KNOTS,
            north_m=-1_000.0 / math.sqrt(2.0),
            east_m=-1_000.0 / math.sqrt(2.0),
        )
        executor = RunwayRecoveryExecutor(
            RUNWAY,
            cruise_altitude_ft=1_500.0,
            runway_source="F16LT_API",
            selection_basis="live test",
        )
        sample = state.telemetry(1)

        upwind = executor.guidance(sample, live_mission("UPWIND"))
        self.assertTrue(executor.handed_off)
        self.assertEqual(upwind.control_stage, "CLOSED_BREAK_ENTRY")
        self.assertIn(
            "not in UPWIND",
            executor.arming_failure(sample, live_mission("UPWIND")) or "",
        )

        executor.reset()
        executor.update(sample, live_mission("INITIAL"), dt=0.05)
        self.assertEqual(executor.current_phase, "INITIAL")
        # The trainer is optional: losing it mid-pattern continues on the
        # synchronized local mirror from the same phase instead of faulting.
        executor.update(sample, inactive_mission(2), dt=0.05)
        self.assertEqual(executor.current_phase, "INITIAL")
        assert executor.last_guidance is not None
        self.assertEqual(executor.last_guidance.phase_source, LIVE_LOSS_MIRROR_SOURCE)

    def test_losing_the_trainer_on_the_rollout_keeps_steering_and_braking(self) -> None:
        """Live 2026-10-08 run 8 released control at 112 kt when the trainer vanished."""
        state = SimState(
            heading_rad=RUNWAY.heading_rad,
            altitude_m=RUNWAY.threshold_y_m + 2.0,
            speed_mps=112.0 / MPS_TO_KNOTS,
            north_m=RUNWAY.threshold_x_m + 1_400.0 * math.cos(RUNWAY.heading_rad),
            east_m=RUNWAY.threshold_z_m + 1_400.0 * math.sin(RUNWAY.heading_rad),
        )
        executor = RunwayRecoveryExecutor(
            RUNWAY, cruise_altitude_ft=1_500.0, runway_source="F16LT_API",
            selection_basis="live test",
        )
        sample = replace(state.telemetry(1), agl_m=2.0, vertical_speed_mps=0.0)
        executor.update(sample, live_mission("ROLLOUT"), dt=0.05)
        self.assertEqual(executor.current_phase, "ROLLOUT")
        executor.update(replace(sample, sequence=2, model_time=sample.model_time + 0.05),
                        inactive_mission(2), dt=0.05)
        self.assertEqual(executor.current_phase, "ROLLOUT")
        assert executor.last_guidance is not None
        self.assertEqual(executor.last_guidance.phase_source, LIVE_LOSS_MIRROR_SOURCE)

    def test_descent_guard_scales_with_field_and_allows_the_arming_transient(self) -> None:
        """Kerman 2026-10-08: armed at -2,041 fpm, the pull-out passed -2,360 in 0.45 s."""
        kerman = replace(RUNWAY, airbase="Kerman", threshold_y_m=1_751.0)
        executor = RunwayRecoveryExecutor(
            kerman, cruise_altitude_ft=1_500.0, runway_source="F16LT_API",
            selection_basis="guard test",
        )
        # Field density 0.84: 2,360 fpm becomes 2,574.
        self.assertAlmostEqual(executor.max_descent_mps(0.0) / 0.3048 * 60.0, 2_574.0, delta=5.0)
        state = SimState(
            heading_rad=kerman.heading_rad, altitude_m=1_751.0 + 520.0,
            speed_mps=408.0 / MPS_TO_KNOTS,
            north_m=kerman.threshold_x_m - 9_800.0 * math.cos(kerman.heading_rad),
            east_m=kerman.threshold_z_m - 9_800.0 * math.sin(kerman.heading_rad),
        )
        armed = replace(state.telemetry(1), vertical_speed_mps=-2_041.0 * 0.3048 / 60.0,
                        model_time=4.0)
        executor.update(armed, inactive_mission(), dt=0.05)
        deeper = -2_620.0 * 0.3048 / 60.0
        within = replace(armed, sequence=2, model_time=4.5, vertical_speed_mps=deeper)
        self.assertNotIn("descent rate", executor.envelope_failure(within) or "")
        later = replace(armed, sequence=3, model_time=7.5, vertical_speed_mps=deeper)
        self.assertIn("descent rate exceeded 2,574 fpm", executor.envelope_failure(later) or "")
        # At sea level the limit stays 2,360 fpm once the transient is over.
        sea = RunwayRecoveryExecutor(
            RUNWAY, cruise_altitude_ft=1_500.0, runway_source="F16LT_API",
            selection_basis="guard test",
        )
        self.assertAlmostEqual(
            sea.max_descent_mps(100.0) / 0.3048 * 60.0, 2_362.0, delta=5.0,
        )

    def test_offline_simulator_captures_initial_without_f16lt_miz(self) -> None:
        heading = RUNWAY.heading_rad
        right = heading + math.pi / 2.0
        along_m = -18.0 * NM_M
        lateral_m = 4.0 * NM_M
        north_m = along_m * math.cos(heading) + lateral_m * math.cos(right)
        east_m = along_m * math.sin(heading) + lateral_m * math.sin(right)
        state = SimState(
            heading_rad=math.radians(80.0),
            altitude_m=5_000.0 * 0.3048,
            speed_mps=320.0 / MPS_TO_KNOTS,
            north_m=north_m,
            east_m=east_m,
        )
        executor = RunwayRecoveryExecutor(
            RUNWAY,
            traffic_side="left",
            cruise_altitude_ft=5_000.0,
            runway_source="DCS_API",
            selection_basis="offline simulator",
        )
        initial = executor.guidance(state.telemetry(0), inactive_mission())
        initial_distance_nm = initial.distance_to_initial_nm
        maximum_bank_deg = 0.0

        dt = 0.05
        for sequence in range(round(300.0 / dt)):
            sample = state.telemetry(sequence)
            command = executor.update(sample, inactive_mission(sequence), dt=dt)
            self.assertLessEqual(abs(command.roll), 0.45)
            self.assertLessEqual(abs(command.pitch), 1.0)
            self.assertGreaterEqual(command.throttle, 0.0)
            self.assertLessEqual(command.throttle, 1.0)
            state.step(command, dt)
            maximum_bank_deg = max(maximum_bank_deg, abs(math.degrees(state.bank_rad)))
            if executor.current_phase == "INITIAL":
                break

        final_sample = state.telemetry(sequence + 1)
        final_geometry = runway_geometry(RUNWAY, final_sample)
        self.assertEqual(executor.current_phase, "INITIAL")
        self.assertTrue(executor.handed_off)
        self.assertLess(abs(final_geometry.lateral_nm), 0.5)
        self.assertGreaterEqual(final_geometry.along_nm, -3.0)
        self.assertLess(initial.distance_to_initial_nm, 20.0)
        self.assertLess(executor.last_guidance.distance_to_initial_nm, initial_distance_nm)
        self.assertLessEqual(maximum_bank_deg, 40.0)
        self.assertAlmostEqual(final_sample.agl_m / 0.3048, 1_500.0, delta=350.0)
        self.assertEqual(
            executor.last_guidance.phase_source,
            "DCS export F16LT v0.3.0 phase mirror",
        )


if __name__ == "__main__":
    unittest.main()
