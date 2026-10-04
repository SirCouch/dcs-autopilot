"""Geometric portability checks, not qualification of real DCS airfields."""

from __future__ import annotations

import math
import unittest
from dataclasses import replace
from itertools import product

from test_landing import TrackAwareTurnSimState, mission

from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.mission import NM_M, Runway, RunwayCatalogEntry
from dcs_ai_pilot.models import Vec3
from dcs_ai_pilot.recovery import normalized_airfield_name, select_runway


def replay(phase, heading_offset, height_ft, along_nm, lateral_nm, *,
           heading, elevation, width, side):
    """Run the same local flight plant under a translated/rotated world frame."""
    sign = -1 if side == "left" else 1
    runway = Runway(
        airbase="Synthetic portability fixture", designator="36", heading_deg=heading,
        width_m=width, length_m=3200, threshold_x_m=1_500_000,
        threshold_y_m=elevation, threshold_z_m=-2_500_000,
    )
    profile = LandingProfileExecutor(runway, traffic_side=side)
    profile._downwind_established = True
    profile._break_rollout_complete = True
    turning = phase == "FINAL_TURN"
    state = TrackAwareTurnSimState(
        heading_deg=-sign * heading_offset, bank_deg=sign * 10 if turning else 0,
        agl_ft=height_ft, speed_kts=208 if height_ft > 500 else 170,
        along_m=along_nm * NM_M, lateral_m=sign * lateral_nm * NM_M,
        aoa_deg=11, vertical_speed_fpm=-300 if height_ft < 500 else -100,
    )
    cosine, sine = math.cos(runway.heading_rad), math.sin(runway.heading_rad)
    result = []
    for index in range(25):
        sample = state.telemetry(index)
        p, v = sample.position_m, sample.velocity_mps
        transformed = replace(
            sample,
            position_m=Vec3(runway.threshold_x_m + p.x * cosine - p.z * sine,
                            elevation + p.y,
                            runway.threshold_z_m + p.x * sine + p.z * cosine),
            velocity_mps=Vec3(v.x * cosine - v.z * sine, v.y, v.x * sine + v.z * cosine),
            heading_rad=math.radians((math.degrees(sample.heading_rad) + heading) % 360),
        )
        command = profile.update(transformed, mission(phase), dt=0.05)
        guidance = profile.last_guidance
        result.append((guidance.control_stage, guidance.max_bank_deg,
                       command.pitch, command.roll, command.rudder, command.throttle,
                       guidance.directive.altitude_ft - elevation / 0.3048))
        state.step(command, 0.05)
    return result


class AirportPortabilityTests(unittest.TestCase):
    def test_landing_simulation_is_invariant_under_world_frame_changes(self) -> None:
        scenarios = (
            ("DOWNWIND", 180, 1387, 0.14, 1.286),
            ("FINAL_TURN", 180, 1270, -1.3, 1.2),
            ("FINAL_TURN", 0, 600, -2, 0.05),
            ("FINAL", 5, 300, -1, 0.001),
            ("SHORT_FINAL", 0, 40, -0.05, 0),
        )
        for scenario, width, side in product(scenarios, (30, 45, 60), ("left", "right")):
            reference = replay(*scenario, heading=37, elevation=0, width=width, side=side)
            self.assertNotEqual(reference[0][0], "GO_AROUND", "fixture starts outside envelope")
            for heading, elevation in product((0, 90, 180, 270, 359, 37), (-100, 0, 1500, 4500)):
                with self.subTest(phase=scenario, width=width, side=side,
                                  heading=heading, elevation=elevation):
                    actual = replay(*scenario, heading=heading, elevation=elevation,
                                    width=width, side=side)
                    for expected_step, actual_step in zip(reference, actual, strict=True):
                        self.assertEqual(expected_step[0], actual_step[0])
                        for expected, value in zip(expected_step[1:], actual_step[1:], strict=True):
                            self.assertAlmostEqual(expected, value, delta=1e-6)

    def test_airport_names_preserve_non_latin_identity_and_normalize_accents(self) -> None:
        self.assertEqual(normalized_airfield_name("Évreux Airport"), "evreux")
        self.assertNotEqual(normalized_airfield_name("Анапа"), normalized_airfield_name("Сочи"))
        runway = Runway("Анапа", "04", 40, 45, 3000, 0, 0, 0)
        entries = (RunwayCatalogEntry(runway, "DCS_API"),
                   RunwayCatalogEntry(replace(runway, airbase="Сочи"), "DCS_API"))
        selected, _ = select_runway(entries, north_m=0, east_m=0, airbase="Сочи")
        self.assertEqual(selected.runway.airbase, "Сочи")

    def test_ambiguous_normalized_airport_names_require_an_exact_name(self) -> None:
        runway = Runway("Example AB", "04", 40, 45, 3000, 0, 0, 0)
        entries = (RunwayCatalogEntry(runway, "DCS_API"),
                   RunwayCatalogEntry(replace(runway, airbase="Example Airport"), "DCS_API"))
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            select_runway(entries, north_m=0, east_m=0, airbase="Example")
        selected, _ = select_runway(entries, north_m=0, east_m=0, airbase="Example Airport")
        self.assertEqual(selected.runway.airbase, "Example Airport")
