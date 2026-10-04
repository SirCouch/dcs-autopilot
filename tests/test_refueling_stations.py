from __future__ import annotations

import unittest
from dataclasses import replace

from dcs_ai_pilot.refueling_control import RefuelingConfig
from dcs_ai_pilot.refueling_stations import (
    CALIBRATION_DIR,
    TANKER_METHODS,
    compatibility,
    station_for,
)


class TankerStationTests(unittest.TestCase):
    def test_kc135_station_uses_the_packaged_accepted_calibration(self) -> None:
        station = station_for("KC-135")
        self.assertAlmostEqual(station.contact_m.x, -23.66, places=2)
        self.assertAlmostEqual(station.contact_m.y, -8.20, places=2)
        self.assertLess(abs(station.contact_m.z), 0.01)
        self.assertTrue((CALIBRATION_DIR / "kc135-f16c50-contact.json").is_file())
        self.assertEqual(station.contact_provenance["path"],
                         "dcs_ai_pilot/calibrations/kc135-f16c50-contact.json")
        self.assertEqual(len(station.contact_provenance["sha256"]), 64)
        # The station satisfies the controller's own ordering checks.
        replace(RefuelingConfig(), precontact_m=station.precontact_m,
                contact_m=station.contact_m, separation_m=station.separation_m)

    def test_drogue_and_unknown_tankers_are_refused_with_a_reason(self) -> None:
        for tanker in (name for name, method in TANKER_METHODS.items() if method == "drogue"):
            with self.subTest(tanker=tanker):
                self.assertIn("drogue", compatibility(tanker) or "")
                with self.assertRaisesRegex(ValueError, "drogue"):
                    station_for(tanker)
        self.assertIn("no calibrated boom station", compatibility("KC-46A") or "")
        self.assertIn("receiver", compatibility("KC-135", "F-15C") or "")
        self.assertIsNone(compatibility("KC-135"))


if __name__ == "__main__":
    unittest.main()
