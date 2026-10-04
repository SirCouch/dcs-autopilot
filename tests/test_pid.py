from __future__ import annotations

import unittest

from dcs_ai_pilot.pid import PID, PIDGains


class PIDTests(unittest.TestCase):
    def test_proportional_output_adds_feedforward_and_clamps(self) -> None:
        pid = PID(PIDGains(kp=0.5, output_min=0.0, output_max=1.0))
        self.assertAlmostEqual(pid.update(0.4, dt=0.05, feedforward=0.3), 0.5)
        self.assertEqual(pid.update(5.0, dt=0.05, feedforward=0.3), 1.0)
        self.assertEqual(pid.update(-5.0, dt=0.05, feedforward=0.3), 0.0)

    def test_integral_accumulates_within_its_limits(self) -> None:
        pid = PID(PIDGains(kp=0.0, ki=0.1, integral_min=-0.2, integral_max=0.2))
        for _ in range(10):
            pid.update(1.0, dt=0.1)
        self.assertAlmostEqual(pid.integral, 0.1)
        for _ in range(100):
            pid.update(1.0, dt=0.1)
        self.assertEqual(pid.integral, 0.2)

    def test_integral_freezes_into_saturation_but_unwinds(self) -> None:
        pid = PID(PIDGains(kp=1.0, ki=0.5, output_min=-1.0, output_max=1.0))
        pid.update(0.5, dt=0.1)
        held = pid.integral
        for _ in range(50):
            self.assertEqual(pid.update(3.0, dt=0.1), 1.0)
        self.assertEqual(pid.integral, held)
        pid.update(-0.5, dt=0.1)
        self.assertLess(pid.integral, held)

    def test_derivative_acts_on_measurement_not_setpoint(self) -> None:
        pid = PID(PIDGains(kp=0.0, kd=1.0, derivative_filter_s=0.0))
        pid.update(0.0, dt=0.1, measurement=5.0)
        # A new target changes the error but not the measurement: no kick.
        self.assertEqual(pid.update(10.0, dt=0.1, measurement=5.0), 0.0)
        # A rising measurement is damped.
        self.assertAlmostEqual(pid.update(10.0, dt=0.1, measurement=5.1), -1.0)

    def test_measured_rate_replaces_differentiation(self) -> None:
        pid = PID(PIDGains(kp=1.0, kd=0.5))
        self.assertAlmostEqual(pid.update(0.2, dt=0.05, rate=0.4), 0.0)

    def test_derivative_filter_smooths_a_measurement_step(self) -> None:
        pid = PID(PIDGains(kp=0.0, kd=1.0, derivative_filter_s=0.25))
        pid.update(0.0, dt=0.05, measurement=0.0)
        first = pid.update(0.0, dt=0.05, measurement=1.0)
        self.assertLess(abs(first), 1.0 / 0.05)
        self.assertLess(first, 0.0)

    def test_gain_change_and_seeded_integral_are_bumpless(self) -> None:
        pid = PID(PIDGains(kp=1.0, ki=0.2), integral=0.3)
        self.assertAlmostEqual(pid.update(0.0, dt=0.05), 0.3)
        pid.gains = PIDGains(kp=1.0, ki=0.05)
        self.assertAlmostEqual(pid.update(0.0, dt=0.05), 0.3)
        pid.reset(5.0)
        self.assertEqual(pid.integral, 1.0)

    def test_integrate_flag_holds_the_integral(self) -> None:
        pid = PID(PIDGains(kp=0.0, ki=1.0))
        pid.update(1.0, dt=0.1, integrate=False)
        self.assertEqual(pid.integral, 0.0)

    def test_invalid_configuration_and_step_are_rejected(self) -> None:
        for gains in (
            dict(kp=-1.0),
            dict(kp=1.0, ki=float("nan")),
            dict(kp=1.0, output_min=1.0, output_max=0.0),
            dict(kp=1.0, integral_min=0.5, integral_max=-0.5),
            dict(kp=True),
        ):
            with self.subTest(gains=gains), self.assertRaises(ValueError):
                PIDGains(**gains)
        with self.assertRaises(ValueError):
            PID(PIDGains(kp=1.0)).update(1.0, dt=0.0)


if __name__ == "__main__":
    unittest.main()
