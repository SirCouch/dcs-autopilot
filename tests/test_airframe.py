from __future__ import annotations

import math
import unittest

from dcs_ai_pilot.airframe import (
    DEFAULT_LANDING_MASS_KG,
    F16_EMPTY_MASS_KG,
    F16_INTERNAL_FUEL_KG,
    AirframeEstimator,
    WindSample,
    braking_deceleration_mps2,
    store_mass_kg,
)
from dcs_ai_pilot.models import StoreItem, Telemetry, Vec3


def sample(time_s: float, **fields: object) -> Telemetry:
    return Telemetry(sequence=int(time_s * 20), model_time=time_s, aircraft="F-16C_50", **fields)


class AirframeTests(unittest.TestCase):
    def test_gross_mass_counts_fuel_and_named_stores(self) -> None:
        estimator = AirframeEstimator()
        self.assertIsNone(estimator.gross_mass_kg)
        stores = (
            StoreItem(1, "AIM-9M", 1), StoreItem(9, "AIM-9M", 1),
            StoreItem(4, "Fuel tank 370 gal", 1), StoreItem(6, "Fuel tank 370 gal", 1),
            StoreItem(3, "AIM-120C", 1), StoreItem(5, "Mystery pod", 1),
        )
        estimator.update(sample(1.0, fuel_internal=5200.0 / F16_INTERNAL_FUEL_KG,
                                stores=stores))
        expected = (F16_EMPTY_MASS_KG + 5200.0 + 2 * 85.7 + 2 * 140.0 + 161.5 + 250.0)
        self.assertAlmostEqual(estimator.gross_mass_kg, expected)
        self.assertEqual(estimator.stores_mass_kg[1], 1)
        # Packets between store lists keep the last list.
        estimator.update(sample(1.05, fuel_internal=5190.0 / F16_INTERNAL_FUEL_KG))
        self.assertAlmostEqual(estimator.gross_mass_kg, expected - 10.0)
        summary = estimator.summary(runway_heading_deg=128.0)
        self.assertEqual(summary["unrecognised_stores"], 1)
        self.assertEqual(len(summary["stores"]), 6)

    def test_store_names_match_game_file_masses(self) -> None:
        self.assertEqual(store_mass_kg("AIM-9X")[0], 84.5)
        self.assertEqual(store_mass_kg("AIM-120B")[0], 157.9)
        self.assertEqual(store_mass_kg("Fuel tank 300 gal")[0], 120.0)
        self.assertEqual(store_mass_kg("AN/AAQ-28 LITENING")[0], 208.0)
        self.assertFalse(store_mass_kg("Something new")[1])

    def test_braking_falls_with_mass_and_keeps_the_default(self) -> None:
        self.assertAlmostEqual(braking_deceleration_mps2(None), 2.5)
        self.assertAlmostEqual(braking_deceleration_mps2(DEFAULT_LANDING_MASS_KG), 2.5)
        light = braking_deceleration_mps2(11_500.0)
        heavy = braking_deceleration_mps2(17_500.0)
        self.assertGreater(light, 2.9)
        self.assertLess(heavy, 2.0)
        # Never beyond tyre friction, however light.
        self.assertLess(braking_deceleration_mps2(1_000.0), 0.55 * 9.81)

    def test_wind_components_and_gust(self) -> None:
        # Air moving south-west (from the north-east) on a runway heading 045.
        wind = WindSample(north_mps=-10.0, east_mps=-10.0, gust_mps=0.0)
        head, cross = wind.components_mps(45.0)
        self.assertAlmostEqual(head, math.hypot(10, 10))
        self.assertAlmostEqual(cross, 0.0, places=9)
        # Air moving west is a crosswind from the right on a north runway.
        head, cross = WindSample(0.0, -8.0, 0.0).components_mps(0.0)
        self.assertAlmostEqual(head, 0.0, places=9)
        self.assertAlmostEqual(cross, 8.0)

        estimator = AirframeEstimator()
        for step in range(200):
            gust = 5.0 if step % 40 == 0 else 0.0
            estimator.update(sample(step * 0.05, wind_mps=Vec3(-6.0 - gust, 0.0, 0.0)))
        smoothed = estimator.wind
        self.assertAlmostEqual(smoothed.north_mps, -6.0, delta=0.5)
        self.assertGreater(smoothed.gust_mps, 4.0)

    def test_density_from_ias_and_airspeed_through_the_air(self) -> None:
        estimator = AirframeEstimator()
        # Kerman, 1,751 m: sigma about 0.84, so TAS about 9 % above IAS. The
        # jet flies north with a 10-m/s tailwind: DCS's "TAS" export is the
        # 97.3-m/s inertial speed, but the air passes at 87.3 m/s.
        for step in range(100):
            estimator.update(sample(
                step * 0.05, ias_mps=80.0, tas_mps=97.3, mach=0.27,
                velocity_mps=Vec3(97.3, 0.0, 0.0), wind_mps=Vec3(10.0, 0.0, 0.0),
            ))
        self.assertAlmostEqual(estimator.density_ratio, (80.0 / 87.3) ** 2, places=3)
        # High-AoA samples (final, flare) do not move it.
        settled = estimator.density_ratio
        for step in range(100, 200):
            estimator.update(sample(
                step * 0.05, ias_mps=95.0, tas_mps=97.3, mach=0.27, aoa_rad=math.radians(13.0),
                velocity_mps=Vec3(97.3, 0.0, 0.0), wind_mps=Vec3(10.0, 0.0, 0.0),
            ))
        self.assertEqual(estimator.density_ratio, settled)
        # Without the wind there is no true airspeed, so no density.
        estimator.reset()
        estimator.update(sample(0.0, ias_mps=80.0, tas_mps=97.3, mach=0.27,
                                velocity_mps=Vec3(97.3, 0.0, 0.0)))
        self.assertIsNone(estimator.density_ratio)
        estimator.update(sample(0.05, ias_mps=10.0, velocity_mps=Vec3(11.0, 0.0, 0.0),
                                wind_mps=Vec3(0.0, 0.0, 0.0)))
        self.assertIsNone(estimator.density_ratio)


if __name__ == "__main__":
    unittest.main()
