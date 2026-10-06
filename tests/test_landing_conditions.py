"""Phase 5: the landing adapts to wind and load, not only runway length."""

from __future__ import annotations

import math
import unittest
from dataclasses import replace

from dcs_ai_pilot.landing import LandingProfileExecutor, stopping_distance_m
from dcs_ai_pilot.mission import MissionState, Runway, runway_geometry
from dcs_ai_pilot.models import MPS_TO_KNOTS, StoreItem, Telemetry, Vec3

RUNWAY = Runway(
    airbase="Conditions", designator="36", heading_deg=0.0, width_m=45.0,
    length_m=3000.0, threshold_x_m=0.0, threshold_y_m=0.0, threshold_z_m=0.0,
)
HEAVY_STORES = (
    StoreItem(4, "Fuel tank 370 gal", 1), StoreItem(6, "Fuel tank 370 gal", 1),
    StoreItem(3, "AIM-120C", 1), StoreItem(7, "AIM-120C", 1),
    StoreItem(1, "AIM-9M", 1), StoreItem(9, "AIM-9M", 1),
)


def mission(phase: str) -> MissionState:
    return MissionState(sequence=1, received_at=1.0, active=True,
                        fields={"phase": phase, "version": "0.3.0"})


def flying(*, time_s: float = 1.0, along_m: float = -600.0, agl_ft: float = 120.0,
           heading_deg: float = 0.0, track_deg: float = 0.0, speed_kts: float = 165.0,
           **fields: object) -> Telemetry:
    speed = speed_kts / MPS_TO_KNOTS
    track = math.radians(track_deg)
    sink = -speed * math.tan(math.radians(2.5))
    return Telemetry(
        sequence=int(time_s * 20) + 1, model_time=time_s, aircraft="F-16C_50",
        position_m=Vec3(along_m, agl_ft * 0.3048, 0.0),
        velocity_mps=Vec3(speed * math.cos(track), sink, speed * math.sin(track)),
        angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
        heading_rad=math.radians(heading_deg), pitch_rad=math.radians(3.0), bank_rad=0.0,
        ias_mps=speed, tas_mps=speed, vertical_speed_mps=sink,
        aoa_rad=math.radians(11.0), agl_m=agl_ft * 0.3048,
        gear_nose=1.0, gear_left=1.0, gear_right=1.0, **fields,
    )


class CrosswindTests(unittest.TestCase):
    def test_final_gate_judges_track_so_a_crab_is_stable(self) -> None:
        # A 12-degree crab (nose left, track on centerline) at 120 ft: the
        # <=150-ft band allows 10 degrees of error.
        profile = LandingProfileExecutor(RUNWAY)
        crabbed = flying(heading_deg=-12.0, track_deg=0.0)
        self.assertIsNone(profile.guidance(crabbed, mission("SHORT_FINAL")).go_around_reason)
        # The track itself 12 degrees off is still unstable.
        drifting = flying(heading_deg=-12.0, track_deg=-12.0)
        reason = LandingProfileExecutor(RUNWAY).guidance(
            drifting, mission("SHORT_FINAL"),
        ).go_around_reason
        self.assertIn("heading", reason or "")

    def test_flare_decrabs_with_rudder_only_near_the_runway(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        low = profile.update(
            flying(along_m=200.0, agl_ft=10.0, heading_deg=-6.0), mission("SHORT_FINAL"),
            dt=0.05,
        )
        self.assertEqual(profile.last_guidance.control_stage, "FLARE")
        # Nose 6 degrees left of the runway: right rudder.
        self.assertAlmostEqual(low.rudder, 0.18, places=6)
        profile = LandingProfileExecutor(RUNWAY)
        high = profile.update(
            flying(along_m=-100.0, agl_ft=40.0, heading_deg=-6.0), mission("SHORT_FINAL"),
            dt=0.05,
        )
        self.assertEqual(profile.last_guidance.control_stage, "FLARE")
        self.assertLess(abs(high.rudder), 0.05)


class LoadTests(unittest.TestCase):
    def ground(
        self, time_s: float, along_m: float, speed_kts: float, **fields: object,
    ) -> Telemetry:
        speed = speed_kts / MPS_TO_KNOTS
        return Telemetry(
            sequence=round(time_s * 10) + 1, model_time=time_s, aircraft="F-16C_50",
            position_m=Vec3(along_m, 6.1 * 0.3048, 0.0), velocity_mps=Vec3(speed, 0.0, 0.0),
            heading_rad=0.0, pitch_rad=math.radians(1.3), bank_rad=0.0,
            ias_mps=speed, tas_mps=speed, vertical_speed_mps=0.0, agl_m=6.1 * 0.3048,
            gear_nose=1.0, gear_left=1.0, gear_right=1.0, **fields,
        )

    def braking_at(self, **load: object) -> bool:
        profile = LandingProfileExecutor(RUNWAY)
        command = None
        for step in range(8):
            command = profile.update(
                self.ground(step * 0.1, 1_950.0, 120.0, **load),
                mission("ROLLOUT"), dt=0.1,
            )
        return command.wheel_brake

    def test_a_heavy_jet_brakes_earlier_than_a_light_one(self) -> None:
        # 1,050 m left at 120 kt. A 10,200-kg jet needs 833 m (3.3 m/s^2) and
        # keeps rolling; at 15,200 kg with tanks and missiles it needs
        # 1,115 m (2.2 m/s^2) and must brake now.
        light = {"fuel_internal": 1_200.0 / 3_249.0, "fuel_external": 0.0, "stores": ()}
        heavy = {"fuel_internal": 5_449.0 / 3_249.0, "fuel_external": 0.0,
                 "stores": HEAVY_STORES}
        self.assertFalse(self.braking_at(**light))
        self.assertTrue(self.braking_at(**heavy))

    def test_status_reports_the_measured_load(self) -> None:
        profile = LandingProfileExecutor(RUNWAY)
        profile.update(
            flying(fuel_internal=5_000.0 / 3_249.0, fuel_external=0.0, stores=HEAVY_STORES),
            mission("FINAL"), dt=0.05,
        )
        airframe = profile.last_guidance.as_dict()["airframe"]
        self.assertGreater(airframe["gross_mass_kg"], 14_500)
        self.assertEqual(airframe["unrecognised_stores"], 0)
        self.assertLess(airframe["braking_decel_mps2"], 2.5)


class RunwaySlopeTests(unittest.TestCase):
    def test_uphill_shortens_and_downhill_lengthens_the_stop(self) -> None:
        level = stopping_distance_m(70.0)
        self.assertLess(stopping_distance_m(70.0, slope_percent=1.0), level)
        self.assertGreater(stopping_distance_m(70.0, slope_percent=-1.0), level)


class WindTests(unittest.TestCase):
    def test_downwind_leg_crabs_into_a_crosswind(self) -> None:
        # Runway 36, left traffic: the downwind leg heads 180 and air moving
        # east blows across it from the west.
        profile = LandingProfileExecutor(RUNWAY)
        sample = flying(along_m=1_000.0, agl_ft=1_500.0, heading_deg=180.0, track_deg=180.0,
                        speed_kts=210.0)
        for step in range(20):
            profile.airframe.update(replace(sample, model_time=1.0 + step * 0.05,
                                            wind_mps=Vec3(0.0, 0.0, 8.0)))
        geometry = runway_geometry(RUNWAY, sample)
        windy_heading = profile._downwind_capture_heading(geometry, sample)
        calm_heading = profile._downwind_capture_heading(geometry)
        # Air moving east pushes a southbound jet east: point the nose west
        # (a heading above 180) to hold the track.
        crab = (windy_heading - calm_heading + 180.0) % 360.0 - 180.0
        self.assertAlmostEqual(crab, math.degrees(math.asin(8.0 / (210.0 / MPS_TO_KNOTS))),
                               delta=0.2)

    def test_gusts_raise_the_approach_speed_and_its_gate(self) -> None:
        def final_target(gusty: bool) -> tuple[float, float]:
            profile = LandingProfileExecutor(RUNWAY)
            guidance = None
            for step in range(120):
                gust = 6.0 if gusty and step % 30 == 0 else 0.0
                sample = replace(
                    flying(time_s=1.0 + step * 0.05, along_m=-2_000.0 + step * 4.0,
                           agl_ft=350.0, fuel_internal=2_500.0 / 3_249.0, fuel_external=0.0,
                           stores=()),
                    wind_mps=Vec3(-8.0 - gust, 0.0, 0.0),
                )
                profile.update(sample, mission("FINAL"), dt=0.05)
                guidance = profile.last_guidance
            return guidance.directive.airspeed_kts, guidance.stabilized_reference_kts

        calm_target, calm_reference = final_target(False)
        gusty_target, gusty_reference = final_target(True)
        self.assertGreater(gusty_target - calm_target, 4.0)
        self.assertLessEqual(gusty_target - calm_target, 10.0)
        self.assertAlmostEqual(gusty_reference - calm_reference, gusty_target - calm_target,
                               delta=0.5)


if __name__ == "__main__":
    unittest.main()
