"""The stabilized-approach policy's in-turn lateral check (predicted roll-out)."""

from __future__ import annotations

import unittest

from dcs_ai_pilot.landing_policy import unstable_final_reason


class PredictedRolloutGateTests(unittest.TestCase):
    def turn_band(self, rollout: float | None) -> str | None:
        # Live 2026-10-04 Al Dhafra sample: 287 m off centerline mid-turn at 499 ft.
        return unstable_final_reason(
            phase="FINAL_TURN", agl_ft=450.0, along_m=-3500.0, lateral_m=-287.0,
            runway_width_m=60.0, heading_error_deg=25.0, bank_deg=45.0, ias_kts=205.0,
            stabilized_reference_kts=200.0, rollout_lateral_m=rollout,
        )

    def test_turn_band_uses_the_predicted_rollout_when_given(self) -> None:
        self.assertIn("centerline error 4.78", self.turn_band(None) or "")
        self.assertIsNone(self.turn_band(120.0))
        self.assertIn("predicted roll-out centerline error", self.turn_band(300.0) or "")

    def test_other_bands_ignore_the_prediction(self) -> None:
        reason = unstable_final_reason(
            phase="FINAL", agl_ft=250.0, along_m=-2000.0, lateral_m=-150.0,
            runway_width_m=60.0, heading_error_deg=5.0, bank_deg=5.0, ias_kts=180.0,
            stabilized_reference_kts=180.0, rollout_lateral_m=0.0,
        )
        self.assertIn("centerline error 2.50", reason or "")


if __name__ == "__main__":
    unittest.main()
