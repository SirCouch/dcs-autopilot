"""Offline stress matrix for AAR across crosswinds, turns, and weight & balance."""

from __future__ import annotations

import unittest

from dcs_ai_pilot.models import MPS_TO_KNOTS
from dcs_ai_pilot.refueling_control import RefuelingConfig
from dcs_ai_pilot.refueling_simulator import run_scenario

KT = 1.0 / MPS_TO_KNOTS
EXPECTED_STAGES = [
    "STABILIZE",
    "WAIT_CLEARANCE",
    "CLOSURE",
    "CONTACT",
    "TRANSFER",
    "DISCONNECT",
    "SEPARATE",
    "COMPLETE",
]


class RefuelingConfigBoundsTests(unittest.TestCase):
    def test_new_turn_and_roll_trim_config_fields_are_bounded(self) -> None:
        for field, bad_value in (
            ("roll_integral_gain", -0.01),
            ("roll_integral_gain", 0.6),
            ("roll_integral_limit", -0.01),
            ("roll_integral_limit", 0.2),
            ("bank_throttle_feedforward", -0.1),
            ("bank_throttle_feedforward", 0.5),
            ("bank_rollin_pitch_feedforward", -0.1),
            ("bank_rollin_pitch_feedforward", 2.0),
        ):
            with self.subTest(field=field, value=bad_value), self.assertRaises(ValueError):
                RefuelingConfig(**{field: bad_value})


class RefuelingCrosswindMatrixTests(unittest.TestCase):
    def test_crosswinds_up_to_25_kt_with_dcs_inertial_tas_complete_cleanly(self) -> None:
        """Export v3 wind_mps keeps tracking exact even when LoGetTrueAirSpeed == |velocity|."""
        for heading_deg, crosswind_kts in (
            (0, 12.0),
            (90, -20.0),
            (215, 25.0),
            (310, -25.0),
        ):
            with self.subTest(heading=heading_deg, crosswind_kts=crosswind_kts):
                result = run_scenario(
                    heading_deg=heading_deg,
                    altitude_m=5_500.0,
                    crosswind_mps=crosswind_kts * KT,
                    dcs_inertial_tas=True,
                    trim_bias=0.02,
                    initial_lateral_m=2.0,
                )
                self.assertEqual(result["final_stage"], "COMPLETE", result)
                self.assertEqual([s["stage"] for s in result["stages"]], EXPECTED_STAGES)
                self.assertGreaterEqual(result["fuel_fraction"], 0.85)
                self.assertLess(result["max_contact_error_m"], 2.5)

    def test_crosswind_plus_banked_orbit_with_dcs_inertial_tas(self) -> None:
        """Rotating tanker orbit sweeps a 22-kt wind through head/cross/tail directions."""
        for bank_deg in (-20.0, 20.0):
            with self.subTest(bank=bank_deg):
                result = run_scenario(
                    heading_deg=45.0,
                    altitude_m=6_000.0,
                    turn_bank_deg=bank_deg,
                    crosswind_mps=22.0 * KT,
                    wind_mps=6.0,
                    dcs_inertial_tas=True,
                    duration_s=280.0,
                )
                self.assertEqual(result["final_stage"], "COMPLETE", result)
                self.assertEqual([s["stage"] for s in result["stages"]], EXPECTED_STAGES)
                self.assertGreaterEqual(result["fuel_fraction"], 0.85)
                self.assertLess(result["max_contact_error_m"], 3.0)


class RefuelingTurnsMatrixTests(unittest.TestCase):
    def test_sustained_turns_up_to_25_deg_in_acceleration_and_rate_models(self) -> None:
        for pitch_model, bank_deg in (
            ("acceleration", 15.0),
            ("acceleration", -25.0),
            ("acceleration", 25.0),
            ("rate", -20.0),
            ("rate", 20.0),
        ):
            with self.subTest(pitch_model=pitch_model, bank_deg=bank_deg):
                kwargs: dict[str, object] = {}
                if abs(bank_deg) >= 25.0:
                    kwargs["config"] = RefuelingConfig(max_tanker_roll_rate_rps=0.05)
                if pitch_model == "rate":
                    kwargs.update(
                        dict(
                            pitch_response_s=0.5,
                            thrust_response_s=1.2,
                            tanker_speed_mps=205.0,
                            ias_ratio=0.68,
                            trim_bias=-0.12,
                            pitch_rate_gain_dps=10.0,
                            negative_pitch_effectiveness=0.45,
                            pitch_deadband=0.025,
                            flight_path_response_s=1.8,
                            duration_s=300.0,
                        )
                    )
                result = run_scenario(
                    heading_deg=135.0,
                    altitude_m=5_500.0,
                    turn_bank_deg=bank_deg,
                    crosswind_mps=15.0 * KT,
                    dcs_inertial_tas=True,
                    pitch_model=pitch_model,
                    **kwargs,
                )
                self.assertEqual(result["final_stage"], "COMPLETE", result)
                self.assertGreaterEqual(result["fuel_fraction"], 0.85)
                self.assertLess(result["max_contact_error_m"], 3.2)
                self.assertNotIn("BREAKAWAY", [s["stage"] for s in result["stages"]])

    def test_racetrack_orbit_with_roll_in_roll_out_and_crosswind(self) -> None:
        """Full racetrack: roll +20 deg, hold, roll level, roll -20 deg, in 18 kt crosswind."""
        config = RefuelingConfig(
            max_tanker_angular_rate_rps=0.035,
            max_tanker_roll_rate_rps=0.06,
        )
        result = run_scenario(
            heading_deg=20.0,
            altitude_m=6_000.0,
            turn_bank_deg=20.0,
            tanker_roll_rate_dps=1.8,
            orbit_profile="racetrack",
            crosswind_mps=18.0 * KT,
            dcs_inertial_tas=True,
            config=config,
            duration_s=300.0,
        )
        self.assertEqual(result["final_stage"], "COMPLETE", result)
        self.assertEqual([s["stage"] for s in result["stages"]], EXPECTED_STAGES)
        self.assertGreaterEqual(result["fuel_fraction"], 0.85)
        self.assertLess(result["max_contact_error_m"], 3.0)


class RefuelingWeightAndBalanceMatrixTests(unittest.TestCase):
    def test_light_nominal_and_heavy_loadouts_with_dynamic_fuel_mass_coupling(self) -> None:
        for label, mass_kg in (
            ("light_slick", 10_500.0),
            ("nominal_mid", 13_600.0),
            ("heavy_3tank", 17_200.0),
        ):
            with self.subTest(loadout=label, mass_kg=mass_kg):
                result = run_scenario(
                    heading_deg=70.0,
                    altitude_m=5_000.0,
                    turn_bank_deg=15.0,
                    crosswind_mps=15.0 * KT,
                    mass_kg=mass_kg,
                    fuel_mass_effect=True,
                    emit_load_sensor=True,
                    dcs_inertial_tas=True,
                    duration_s=300.0,
                )
                self.assertEqual(result["final_stage"], "COMPLETE", result)
                self.assertEqual([s["stage"] for s in result["stages"]], EXPECTED_STAGES)
                self.assertGreaterEqual(result["fuel_fraction"], 0.85)
                self.assertLess(result["max_contact_error_m"], 3.0)

    def test_forward_and_aft_cg_pitch_trim_biases_converge_and_complete(self) -> None:
        for pitch_model in ("acceleration", "rate"):
            for cg_bias in (-0.04, 0.04):
                with self.subTest(pitch_model=pitch_model, cg_bias=cg_bias):
                    kwargs = {}
                    if pitch_model == "rate":
                        kwargs = dict(
                            pitch_response_s=0.4,
                            thrust_response_s=1.0,
                            tanker_speed_mps=200.0,
                            ias_ratio=0.70,
                            trim_bias=-0.10,
                            pitch_rate_gain_dps=10.0,
                            negative_pitch_effectiveness=0.5,
                            pitch_deadband=0.02,
                            flight_path_response_s=1.6,
                            duration_s=340.0,
                        )
                    result = run_scenario(
                        pitch_model=pitch_model,
                        cg_pitch_trim_bias=cg_bias,
                        emit_load_sensor=True,
                        **kwargs,
                    )
                    self.assertEqual(result["final_stage"], "COMPLETE", result)
                    self.assertGreaterEqual(result["fuel_fraction"], 0.85)
                    self.assertLess(result["max_contact_error_m"], 3.2)

    def test_asymmetric_wing_stores_roll_trim_bias_is_cancelled_by_roll_integrator(self) -> None:
        for roll_bias in (-0.05, 0.05):
            with self.subTest(roll_bias=roll_bias):
                result = run_scenario(
                    heading_deg=180.0,
                    altitude_m=5_500.0,
                    turn_bank_deg=15.0,
                    crosswind_mps=12.0 * KT,
                    asymmetric_roll_trim_bias=roll_bias,
                    dcs_inertial_tas=True,
                    duration_s=280.0,
                )
                self.assertEqual(result["final_stage"], "COMPLETE", result)
                self.assertEqual([s["stage"] for s in result["stages"]], EXPECTED_STAGES)
                self.assertGreaterEqual(result["fuel_fraction"], 0.85)
                self.assertLess(result["max_contact_error_m"], 2.8)

    def test_combined_crosswind_racetrack_and_asymmetric_heavy_loadout(self) -> None:
        """Worst-case: 20 kt crosswind + racetrack +/-20 deg + heavy W&B + CG & roll bias."""
        config = RefuelingConfig(
            max_tanker_angular_rate_rps=0.035,
            max_tanker_roll_rate_rps=0.06,
        )
        result = run_scenario(
            heading_deg=245.0,
            altitude_m=6_000.0,
            turn_bank_deg=20.0,
            tanker_roll_rate_dps=1.6,
            orbit_profile="racetrack",
            crosswind_mps=20.0 * KT,
            mass_kg=16_800.0,
            fuel_mass_effect=True,
            cg_pitch_trim_bias=0.035,
            asymmetric_roll_trim_bias=-0.04,
            dcs_inertial_tas=True,
            emit_load_sensor=True,
            config=config,
            duration_s=320.0,
        )
        self.assertEqual(result["final_stage"], "COMPLETE", result)
        self.assertEqual([s["stage"] for s in result["stages"]], EXPECTED_STAGES)
        self.assertGreaterEqual(result["fuel_fraction"], 0.85)
        self.assertLess(result["max_contact_error_m"], 3.2)

    def test_stabilize_dive_arrest_slew_recovers_initial_sink_transient(self) -> None:
        """Arming into an initial sink in STABILIZE ramps pitch promptly with gentle boom slew."""
        from dcs_ai_pilot.refueling_control import RefuelingController
        from dcs_ai_pilot.refueling_simulator import RefuelingPlant

        controller = RefuelingController()
        plant = RefuelingPlant(initial_vertical_speed_mps=-8.5)
        plant.time = 0.05
        guidance = controller.update(plant.telemetry(1), plant.observation(1), dt=0.05)
        # 0.85/s * 0.05s = 0.0425 > 0.25/s * 0.05s = 0.0125
        self.assertGreater(guidance.command.pitch, 0.03)
        self.assertLessEqual(guidance.command.pitch, 0.18)


if __name__ == "__main__":
    unittest.main()
