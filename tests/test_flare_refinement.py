"""Flare regression with delayed lift and a damped landing-gear contact model."""

import unittest

from dcs_ai_pilot.landing import LandingProfileExecutor
from dcs_ai_pilot.mission import MissionState
from dcs_ai_pilot.models import MPS_TO_KNOTS, AxisCommand
from tests.test_break_refinement import RUNWAY, MeasuredBreakPlant


class FlareContactPlant(MeasuredBreakPlant):
    """Use the measured airborne lift fit; contact coefficients are sensitivity cases.

    This deliberately includes reference-point height and gear compliance, which
    the generic point-mass smoke simulator omits. Live contact evidence is still
    required because these coefficients are not a DCS landing-gear model.
    """

    def __init__(self, speed_kts=188.0, sink_mps=-3.5, damping=12.0):
        super().__init__(speed_kts)
        self.altitude = 16 + 50 * 0.3048
        self.vs = sink_mps
        pressure = (speed_kts / 330) ** 2
        self.alpha = (1 / pressure - 0.8927135) / 0.2244114
        self.gear = True
        self.x = -450.0
        self.damping = damping
        self.contacts = []
        self.in_contact = False
        self.maximum_rebound = 0.0

    def step(self, command: AxisCommand, dt: float) -> None:
        alpha_accel = (
            9.8562885
            + 8.1748713 * command.pitch
            - 0.8300729 * self.alpha
            - 0.5132918 * self.alpha_rate
            - 4.2042817 * self.speed * MPS_TO_KNOTS / 330
        )
        self.alpha_rate += alpha_accel * dt
        self.alpha += self.alpha_rate * dt
        pressure = (self.speed * MPS_TO_KNOTS / 330) ** 2
        self.load = pressure * (0.8927135 + 0.2244114 * self.alpha)
        clearance = self.altitude - 16 - 2.25
        gear_acceleration = 0.0
        if clearance <= 0:
            if not self.in_contact:
                self.contacts.append((self.time, -self.vs, self.x))
            self.in_contact = True
            gear_acceleration = max(0.0, -60 * clearance - self.damping * self.vs)
        elif clearance > 0.08:
            self.in_contact = False
        self.vs += (9.80665 * (self.load - 1) + gear_acceleration) * dt
        self.altitude += self.vs * dt
        self.speed = max(50.0, self.speed - (0.85 - 2 * command.throttle) * dt)
        self.x += self.speed * dt
        self.time += dt
        if self.contacts:
            self.maximum_rebound = max(self.maximum_rebound, self.altitude - 18.25)


def run_flare(profile, speed=188.0, sink=-3.5, damping=12.0):
    state = FlareContactPlant(speed, sink, damping)
    # Initialize a steady approach consistently with this plant's trim.
    profile._final_pitch_command = (
        0.8300729 * state.alpha + 4.2042817 * speed / 330 - 9.8562885
    ) / 8.1748713
    samples = []
    for _ in range(1000):
        phase = "SHORT_FINAL" if not state.contacts else "ROLLOUT"
        mission = MissionState(
            sequence=1, received_at=1, active=True, fields={"phase": phase, "version": "0.3.0"}
        )
        command = profile.update(state.telemetry(), mission, dt=0.02)
        samples.append((state.time, state.vs, command.pitch, state.alpha))
        state.step(command, 0.02)
        if state.contacts and state.time - state.contacts[0][0] >= 6:
            break
    return state, samples


class FlareRefinementTests(unittest.TestCase):
    def test_flare_makes_one_soft_contact_with_delayed_lift(self):
        for speed, sink, damping in ((188, -3.5, 12), (184, -3, 10), (180, -4, 14)):
            with self.subTest(speed=speed, sink=sink, damping=damping):
                state, samples = run_flare(LandingProfileExecutor(RUNWAY), speed, sink, damping)
                detail = {
                    "contacts": state.contacts,
                    "rebound_m": state.maximum_rebound,
                    "minimum_sink": min(s[1] for s in samples),
                }
                self.assertEqual(len(state.contacts), 1, detail)
                self.assertLess(state.contacts[0][1], 1.5, detail)
                self.assertLess(state.maximum_rebound, 0.3, detail)
