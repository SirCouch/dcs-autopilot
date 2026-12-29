"""Property-based invariant tests for math, PID, protocol, policy, and matrix safety.

Uses Hypothesis when installed (``uv sync --extra dev``) and falls back to a
deterministic seeded randomized generator under stdlib ``unittest`` so every
invariant executes in dependency-free environments too.
"""

from __future__ import annotations

import contextlib
import math
import random
import unittest

from dcs_ai_pilot.advisor_benchmark import session_cluster_bootstrap_ci
from dcs_ai_pilot.advisory_matrix import MatrixPolicy, compose_decision, rules_decision
from dcs_ai_pilot.approach_facts import build_facts
from dcs_ai_pilot.f16lt import angle_diff
from dcs_ai_pilot.landing_policy import LANDING_POLICY_VERSION, final_limits
from dcs_ai_pilot.models import AxisCommand, Telemetry, wrap_radians
from dcs_ai_pilot.pid import PID, PIDGains
from dcs_ai_pilot.protocol import PacketError, encode_command, parse_telemetry
from dcs_ai_pilot.session_timing import SimulationRateMonitor

try:
    from hypothesis import given, settings
    from hypothesis import strategies as st

    HAS_HYPOTHESIS = True
except ImportError:  # pragma: no cover - covered by deterministic stdlib fallback
    HAS_HYPOTHESIS = False


def _complete_row(t: float, *, airspeed_kts: float = 175.0) -> dict:
    return {
        "time": 1000.0 + t,
        "armed": True,
        "stage": "FINAL",
        "proof": {"session_suffix": "prop-session"},
        "telemetry": {
            "model_time_s": t,
            "aircraft": "F-16C_50",
            "heading_deg": 0.0,
            "bank_deg": 0.0,
            "altitude_ft_agl": 400.0,
            "altitude_ft_msl": 400.0 + 10.0 / 0.3048,
            "airspeed_kts": airspeed_kts,
            "vertical_speed_fpm": 0.0,
            "gear_down": True,
        },
        "relative": {
            "along_nm": -1.0,
            "lateral_nm": 0.0,
            "lineup_deg": 0.0,
            "glidepath_deg": 2.5,
            "motion": {
                "runway_track_error_deg": 0.0,
                "along_runway_kts": airspeed_kts,
                "lateral_right_kts": 0.0,
            },
        },
        "target_agl_ft": 400.0,
        "advisory_context": {
            "profile": "F16-OVERHEAD",
            "policy_version": LANDING_POLICY_VERSION,
            "trainer_phase": "FINAL",
            "runway": {
                "airbase": "Synthetic",
                "designator": "01",
                "heading_deg": 0.0,
                "width_m": 45.0,
                "length_m": 3200.0,
                "threshold_x_m": 0.0,
                "threshold_y_m": 10.0,
                "threshold_z_m": 0.0,
            },
            "target": {
                "airspeed_kts": 175.0,
                "source": "codex-mission-profile",
                "id": "final",
                "altitude_ft_msl": 400.0 + 10.0 / 0.3048,
                "height_above_threshold_ft": 400.0,
            },
            "stabilized_reference_kts": 175.0,
            "required_gear_down": True,
            "units": {"altitude": "ft", "airspeed": "kt", "angles": "deg"},
            "guard": {"active": False, "reasons": []},
        },
    }


def _check_angle_invariants(angle: float, target: float) -> None:
    wrapped = wrap_radians(angle)
    assert -math.pi <= wrapped < math.pi
    assert math.isclose(wrap_radians(wrapped), wrapped, abs_tol=1e-12)
    diff = angle_diff(angle, target)
    assert -180.0 <= diff <= 180.0
    assert math.isclose(angle_diff(angle + 360.0, target), diff, abs_tol=1e-9)


def _check_pid_invariants(kp: float, ki: float, kd: float, error: float, dt: float) -> None:
    gains = PIDGains(
        kp=kp,
        ki=ki,
        kd=kd,
        output_min=-0.8,
        output_max=0.8,
        integral_min=-0.3,
        integral_max=0.3,
    )
    pid = PID(gains)
    for step in range(10):
        out = pid.update(error, dt=dt, measurement=float(step) * 0.1)
        assert gains.output_min <= out <= gains.output_max
        assert gains.integral_min <= pid.integral <= gains.integral_max
    pid.reset()
    assert pid.integral == 0.0 and pid.output == 0.0


def _check_matrix_precedence(p0: float, p1: float, confidence: float) -> None:
    p2 = max(0.0, 1.0 - p0 - p1)
    total = p0 + p1 + p2
    probs = {"0": p0 / total, "1": p1 / total, "2": p2 / total}
    score = probs["1"] + 2.0 * probs["2"]
    diagnostics = {
        "scores": {
            dim: {"score": score, "confidence": confidence, "probabilities": probs}
            for dim in ("alignment", "energy", "descent")
        }
    }
    warn_facts = build_facts([_complete_row(t, airspeed_kts=196.0) for t in (0.0, 0.5, 1.0)])
    assert rules_decision(warn_facts)["status"] == "WARN_ENERGY"
    composed = compose_decision(warn_facts, diagnostics, MatrixPolicy())
    assert composed["status"].startswith("WARN_")
    assert "WARN_ENERGY" in composed["flags"]


class PropertyInvariantTests(unittest.TestCase):
    def test_angle_wrapping_and_periodicity_invariants(self) -> None:
        rng = random.Random(20261225)
        for _ in range(250):
            _check_angle_invariants(rng.uniform(-1000.0, 1000.0), rng.uniform(-1000.0, 1000.0))

    def test_pid_bounds_and_anti_windup_invariants(self) -> None:
        rng = random.Random(20261226)
        for _ in range(200):
            _check_pid_invariants(
                rng.uniform(0.0, 2.0),
                rng.uniform(0.0, 0.5),
                rng.uniform(0.0, 1.0),
                rng.uniform(-50.0, 50.0),
                rng.uniform(0.01, 0.25),
            )

    def test_protocol_parser_fuzz_only_raises_packet_error(self) -> None:
        rng = random.Random(20261227)
        for _ in range(200):
            raw = rng.randbytes(rng.randint(0, 128))
            with contextlib.suppress(PacketError):
                parse_telemetry(raw)

    def test_encode_command_always_enforces_ttl_and_bounds(self) -> None:
        rng = random.Random(20261228)
        for _ in range(150):
            cmd = AxisCommand(
                pitch=rng.uniform(-5.0, 5.0),
                roll=rng.uniform(-5.0, 5.0),
                rudder=rng.uniform(-5.0, 5.0),
                throttle=rng.uniform(-2.0, 3.0),
            )
            ttl = rng.uniform(0.01, 0.25)
            encoded = encode_command(
                cmd,
                session_id="0123456789abcdef",
                sequence=1,
                model_time=10.0,
                expires_model_time=10.0 + ttl,
                armed=True,
            )
            self.assertTrue(encoded.startswith(b"DCSAI/2|"))
            with self.assertRaises(ValueError):
                encode_command(
                    cmd,
                    session_id="0123456789abcdef",
                    sequence=1,
                    model_time=10.0,
                    expires_model_time=10.30,
                    armed=True,
                )

    def test_deterministic_warning_never_downgraded_across_all_model_scores(self) -> None:
        rng = random.Random(20261229)
        for _ in range(200):
            p0 = rng.uniform(0.0, 1.0)
            p1 = rng.uniform(0.0, 1.0 - p0)
            _check_matrix_precedence(p0, p1, rng.uniform(0.0, 1.0))

    def test_landing_policy_limits_tighten_monotonically_with_descent(self) -> None:
        for ref in (None, 165.0, 190.0, 215.0):
            for phase in ("FINAL", "FINAL_TURN"):
                high = final_limits(phase, 400.0, ref)
                mid = final_limits(phase, 250.0, ref)
                low = final_limits(phase, 100.0, ref)
                assert high is not None and mid is not None and low is not None
                self.assertGreaterEqual(high.lateral_limit_widths, mid.lateral_limit_widths)
                self.assertGreaterEqual(mid.lateral_limit_widths, low.lateral_limit_widths)
                self.assertGreaterEqual(high.heading_limit_deg, mid.heading_limit_deg)
                self.assertGreaterEqual(mid.heading_limit_deg, low.heading_limit_deg)
                self.assertGreaterEqual(high.bank_limit_deg, mid.bank_limit_deg)
                self.assertGreaterEqual(mid.bank_limit_deg, low.bank_limit_deg)
                self.assertGreaterEqual(high.speed_limit_kts, mid.speed_limit_kts)
                self.assertGreaterEqual(mid.speed_limit_kts, low.speed_limit_kts)

    def test_simulation_rate_monitor_accepts_one_x_and_rejects_fast_forward(self) -> None:
        monitor = SimulationRateMonitor()
        wall = 100.0
        for step in range(25):
            t = step * 0.05
            monitor.observe(Telemetry(sequence=step, model_time=t, aircraft="F-16C_50"), wall + t)
        self.assertIsNone(monitor.failure_reason(wall + 1.25))
        fast = SimulationRateMonitor()
        for step in range(25):
            t = step * 0.05
            fast.observe(
                Telemetry(sequence=step, model_time=t * 2.0, aircraft="F-16C_50"), wall + t
            )
        self.assertIsNotNone(fast.failure_reason(wall + 1.25))

    def test_session_cluster_bootstrap_ci_is_ordered_and_deterministic(self) -> None:
        cases = [
            {"flight": f"s{i}-001", "label": i % 2 == 0, "score": 0.8 if i % 2 == 0 else 0.2}
            for i in range(8)
        ]
        ci1 = session_cluster_bootstrap_ci(cases, lambda c: c["score"], resamples=200, seed=42)
        ci2 = session_cluster_bootstrap_ci(cases, lambda c: c["score"], resamples=200, seed=42)
        self.assertEqual(ci1, ci2)
        self.assertEqual(ci1["sessions"], 8)
        self.assertIsNotNone(ci1["brier"])
        self.assertLessEqual(ci1["brier"][0], ci1["brier"][1])


if HAS_HYPOTHESIS:

    class HypothesisInvariantTests(unittest.TestCase):
        @settings(max_examples=100, deadline=None)
        @given(
            st.floats(min_value=-1e4, max_value=1e4, allow_nan=False, allow_infinity=False),
            st.floats(min_value=-1e4, max_value=1e4, allow_nan=False, allow_infinity=False),
        )
        def test_hypothesis_angle_invariants(self, a: float, b: float) -> None:
            _check_angle_invariants(a, b)

        @settings(max_examples=100, deadline=None)
        @given(
            st.floats(min_value=0.0, max_value=2.0),
            st.floats(min_value=0.0, max_value=0.5),
            st.floats(min_value=0.0, max_value=1.0),
            st.floats(min_value=-50.0, max_value=50.0),
            st.floats(min_value=0.01, max_value=0.25),
        )
        def test_hypothesis_pid_invariants(
            self, kp: float, ki: float, kd: float, error: float, dt: float
        ) -> None:
            _check_pid_invariants(kp, ki, kd, error, dt)

        @settings(max_examples=100, deadline=None)
        @given(
            st.floats(min_value=0.0, max_value=1.0),
            st.floats(min_value=0.0, max_value=1.0),
            st.floats(min_value=0.0, max_value=1.0),
        )
        def test_hypothesis_matrix_warning_precedence(
            self, raw0: float, raw1: float, confidence: float
        ) -> None:
            p0 = raw0
            p1 = raw1 * (1.0 - p0)
            _check_matrix_precedence(p0, p1, confidence)


if __name__ == "__main__":
    unittest.main()
