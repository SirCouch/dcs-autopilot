from __future__ import annotations

import unittest

from dcs_ai_pilot.theater import bundled_theater_maps, detect_theater_map


class PersianGulfTheaterMapTests(unittest.TestCase):
    def test_bundled_map_has_decoded_airfields_and_precise_coordinate_fit(self) -> None:
        maps = bundled_theater_maps()
        persian_gulf = next(item for item in maps if item.identifier == "PersianGulf")

        self.assertEqual(len(persian_gulf.airfields), 30)
        self.assertTrue(
            all(
                persian_gulf.contains(airfield.center_north_m, airfield.center_east_m)
                for airfield in persian_gulf.airfields
            )
        )
        fit = persian_gulf.metadata["control_fit"]
        self.assertEqual(fit["points"], 101)
        self.assertLess(fit["radial_rms_m"], 0.1)
        self.assertLess(fit["max_error_m"], 0.1)

    def test_position_context_finds_al_dhafra_and_coarse_terrain(self) -> None:
        persian_gulf = next(
            item for item in bundled_theater_maps() if item.identifier == "PersianGulf"
        )
        al_dhafra = persian_gulf.find_airfield("Al Dhafra")
        self.assertIsNotNone(al_dhafra)
        assert al_dhafra is not None

        detected = detect_theater_map(
            al_dhafra.center_north_m,
            al_dhafra.center_east_m,
            theatre_hint="Persian Gulf",
        )
        self.assertIs(detected, persian_gulf)
        context = persian_gulf.position_context(
            al_dhafra.center_north_m,
            al_dhafra.center_east_m,
        )
        self.assertEqual(context["nearest_airfields"][0]["name"], "Al Dhafra AFB")
        self.assertEqual(context["terrain_class"]["cell_size_m"], 1024.0)
        self.assertIn("not an obstacle-clearance", context["terrain_class"]["authority"])
        self.assertEqual(
            context["runway_geometry_authority"],
            "live DCS Airbase:getRunways catalogue",
        )


if __name__ == "__main__":
    unittest.main()
