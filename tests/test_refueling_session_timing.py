"""A delayed telemetry-log read must not extend refueling control authority."""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from test_refueling_session import SimulatedBridge, packets

from dcs_ai_pilot.config import RuntimeConfig
from dcs_ai_pilot.refueling_simulator import RefuelingPlant
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSession, FlightSessionError


class DelayedRead:
    """Keep the actual file parser, advancing only the injected wall clock."""

    def __init__(self, stream, after_read):
        self.stream, self.after_read = stream, after_read

    def __getattr__(self, name):
        return getattr(self.stream, name)

    def read(self, size):
        result = self.stream.read(size)
        self.after_read()
        return result


class RefuelingSessionTimingTests(unittest.TestCase):
    def test_slow_read_disarms_before_sending_and_fresh_frames_do_not_rearm(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"dcs.log"
            path.write_text("")
            session = FlightSession(config=RuntimeConfig(mission_log_fallback=False))
            session._running = True
            session.prepare_refueling_profile("Texaco-1", str(path))
            bridge = SimulatedBridge(session, path, seconds=3)
            profile = session._refueling_profile
            delayed_at = None

            def delay():
                nonlocal delayed_at
                if bridge.sequence == 30 and delayed_at is None:
                    bridge.now += .55  # beyond the 0.5 s wall-clock hang limit
                    delayed_at = bridge.now

            profile.feed._stream = DelayedRead(profile.feed._stream, delay)
            session._sender = session._receiver = bridge
            try:
                with patch("dcs_ai_pilot.session.time.monotonic", side_effect=lambda: bridge.now):
                    session._control_loop()
                    state = session.status()
                self.assertIsNone(bridge.arm_error)
                self.assertTrue(bridge.armed_once)
                self.assertIsNotNone(delayed_at)
                self.assertTrue(any(fields[4] == "1" for _, fields in bridge.sent))
                later = [fields for when, fields in bridge.sent if when >= delayed_at]
                self.assertGreater(len(later), 10)
                self.assertTrue(all(fields[4] == "0" for fields in later))
                self.assertFalse(state["armed"])
                self.assertTrue(state["refueling_profile"]["released"])
                self.assertRegex(state["last_disarm_reason"],
                                 "fresh refueling frame required|telemetry became stale")
                self.assertEqual(session._session_id, bridge.arm_token)
                self.assertGreater(profile.feed.latest.observation.sequence, 40)
                self.assertLess(state["refueling_profile"]["feed_age_s"], .15)
            finally:
                profile.close()

    def test_frozen_simulation_hitch_does_not_disarm(self):
        # Live trials 2-4: DCS stalled 0.2-0.3 s of wall time while the
        # simulation itself advanced ~10 ms. Staleness is judged in sim time;
        # a sub-0.5 s wall hitch must not end an armed attempt.
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"dcs.log"
            path.write_text("")
            session = FlightSession(config=RuntimeConfig(mission_log_fallback=False))
            session._running = True
            session.prepare_refueling_profile("Texaco-1", str(path), maximum_duration_s=20)
            bridge = SimulatedBridge(session, path, seconds=8)
            profile = session._refueling_profile
            hitched_at = None

            def hitch():
                nonlocal hitched_at
                # After the 3 s rate history exists, as in the live trials.
                if bridge.sequence == 100 and hitched_at is None:
                    bridge.now += .3
                    hitched_at = bridge.now

            profile.feed._stream = DelayedRead(profile.feed._stream, hitch)
            session._sender = session._receiver = bridge
            try:
                with patch("dcs_ai_pilot.session.time.monotonic", side_effect=lambda: bridge.now):
                    session._control_loop()
                    state = session.status()
                self.assertTrue(bridge.armed_once)
                self.assertIsNotNone(hitched_at)
                later = [fields for when, fields in bridge.sent if when > hitched_at]
                self.assertGreater(len(later), 10)
                self.assertTrue(all(fields[4] == "1" for fields in later),
                                state["last_disarm_reason"])
                self.assertTrue(state["armed"])
            finally:
                profile.close()

    def test_slow_arming_read_rejects_paired_and_udp_expiry_without_authority(self):
        for action in ("readiness", "arm"):
            for delay_s, reason in ((.55, "fresh DCS telemetry is required"),
                                    (.6, "fresh DCS telemetry is required")):
                with self.subTest(action=action, delay_s=delay_s), \
                        tempfile.TemporaryDirectory() as directory:
                    path = Path(directory)/"dcs.log"
                    path.write_text("")
                    now = [100.0]
                    session = FlightSession(config=RuntimeConfig(mission_log_fallback=False))
                    session._running = True
                    session.prepare_refueling_profile("Texaco-1", str(path))
                    profile = session._refueling_profile
                    own, _, line = packets(RefuelingPlant(), 1, ready=False)
                    path.write_text(line)
                    session._latest, session._latest_received_at = own, now[0]
                    session._simulation_rate = 1.0
                    session._simulation_rate_measured_at = now[0]
                    token = session._session_id

                    def delay(clock=now, seconds=delay_s):
                        clock[0] += seconds

                    profile.feed._stream = DelayedRead(profile.feed._stream, delay)
                    try:
                        with patch("dcs_ai_pilot.session.time.monotonic",
                                   side_effect=lambda clock=now: clock[0]):
                            if action == "arm":
                                with self.assertRaisesRegex(FlightSessionError, reason):
                                    session.arm(ARM_CONFIRMATION)
                            else:
                                readiness = session.refueling_readiness()
                                self.assertFalse(readiness["ready"])
                                self.assertIn(reason, readiness["reason"])
                            state = session.status()
                        self.assertFalse(state["armed"])
                        self.assertFalse(state["control_active"])
                        self.assertEqual(session._session_id, token)
                        self.assertEqual(session._command_sequence, 0)
                        self.assertIsNone(profile._started_at)
                    finally:
                        profile.close()
