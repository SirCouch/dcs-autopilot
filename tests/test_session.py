from __future__ import annotations

import json
import math
import socket
import time
import unittest

from dcs_ai_pilot.models import FlightDirective
from dcs_ai_pilot.runtime import RuntimeConfig
from dcs_ai_pilot.session import ARM_CONFIRMATION, FlightSession, FlightSessionError


def free_udp_port() -> int:
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()
    return port


def telemetry_packet(
    sequence: int,
    model_time: float,
    *,
    aircraft: str = "F-16C_50",
    bank_rad: float = 0.01,
) -> bytes:
    return json.dumps(
        {
            "source": "DCSAIPilot",
            "kind": "telemetry",
            "version": 1,
            "sequence": sequence,
            "model_time": model_time,
            "aircraft": aircraft,
            "position_m": {"x": 1, "y": 4572, "z": 2},
            "velocity_mps": {"x": 0, "y": 0, "z": 154},
            "angular_velocity_rps": {"x": 0, "y": 0, "z": 0},
            "attitude_rad": {"heading": 1.0, "pitch": 0.02, "bank": bank_rad},
            "ias_mps": 154,
            "tas_mps": 160,
            "vertical_speed_mps": 0,
            "aoa_rad": 0.05,
            "mach": 0.47,
            "agl_m": 4000,
        },
        separators=(",", ":"),
    ).encode()


def wait_until(predicate, timeout: float = 1.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError("condition did not become true before timeout")


class FlightSessionTests(unittest.TestCase):
    def setUp(self) -> None:
        self.telemetry_port = free_udp_port()
        self.command_listener = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.command_listener.bind(("127.0.0.1", 0))
        self.command_listener.settimeout(0.5)
        command_port = self.command_listener.getsockname()[1]
        self.telemetry_sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.session = FlightSession(
            config=RuntimeConfig(
                telemetry_port=self.telemetry_port,
                command_port=command_port,
                telemetry_timeout_s=0.15,
                command_ttl_s=0.1,
            )
        )
        self.session.start()

    def tearDown(self) -> None:
        self.session.stop()
        self.telemetry_sender.close()
        self.command_listener.close()

    def send(
        self,
        sequence: int,
        model_time: float,
        *,
        aircraft: str = "F-16C_50",
        bank_rad: float = 0.01,
    ) -> None:
        self.telemetry_sender.sendto(
            telemetry_packet(
                sequence,
                model_time,
                aircraft=aircraft,
                bank_rad=bank_rad,
            ),
            ("127.0.0.1", self.telemetry_port),
        )

    def receive_armed_packet(self) -> str:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            packet, _address = self.command_listener.recvfrom(4096)
            text = packet.decode()
            if text.split("|")[4] == "1":
                return text
        raise AssertionError("did not receive an armed command")

    def test_codex_can_set_directive_arm_and_auto_disarm(self) -> None:
        self.send(1, 1.0)
        wait_until(lambda: self.session.status()["telemetry_fresh"])

        updated = self.session.set_directive(FlightDirective(120, 16000, 320))
        self.assertEqual(updated["directive"]["heading_deg"], 120)
        with self.assertRaises(FlightSessionError):
            self.session.arm("yes")

        # Let shadow mode accumulate a turn command before arming. Arming must
        # reset it so the first live packet is slew-limited from neutral.
        for sequence in range(2, 7):
            self.send(sequence, 1.0 + (sequence - 1) * 0.05)
            wait_until(
                lambda sequence=sequence: self.session.status()["telemetry"][
                    "model_time_s"
                ]
                >= 1.0 + (sequence - 1) * 0.05
            )

        armed = self.session.arm(ARM_CONFIRMATION)
        self.assertTrue(armed["armed"])
        self.send(7, 1.3)
        packet = self.receive_armed_packet()
        self.assertEqual(packet.split("|")[4], "1")
        self.assertLessEqual(abs(float(packet.split("|")[6])), 0.023)

        wait_until(lambda: not self.session.status()["armed"], timeout=1.0)
        status = self.session.status()
        self.assertIn("stale", status["last_disarm_reason"])
        self.assertFalse(status["control_active"])

    def test_hold_captures_current_state(self) -> None:
        self.send(1, 1.0)
        wait_until(lambda: self.session.status()["telemetry_fresh"])
        status = self.session.hold_current_flight()
        self.assertAlmostEqual(status["directive"]["heading_deg"], 57.3, places=1)
        self.assertAlmostEqual(status["directive"]["altitude_ft"], 15000, delta=1)

    def test_wait_for_fresh_telemetry_covers_receiver_startup(self) -> None:
        self.assertFalse(self.session.wait_for_fresh_telemetry(0.01))
        self.send(1, 1.0)
        self.assertTrue(self.session.wait_for_fresh_telemetry(0.5))
        self.assertTrue(self.session.status()["telemetry_fresh"])

        with self.assertRaisesRegex(ValueError, "non-negative"):
            self.session.wait_for_fresh_telemetry(-1.0)

    def test_unvalidated_aircraft_cannot_be_armed(self) -> None:
        self.send(1, 1.0, aircraft="A-10C_2")
        wait_until(lambda: self.session.status()["telemetry_fresh"])
        with self.assertRaisesRegex(FlightSessionError, "only the F-16"):
            self.session.arm(ARM_CONFIRMATION)

    def test_live_envelope_breach_latches_disarmed(self) -> None:
        self.send(1, 1.0)
        self.assertTrue(self.session.wait_for_fresh_telemetry(0.5))
        self.session.arm(ARM_CONFIRMATION)

        self.send(2, 1.05, bank_rad=math.radians(36))
        wait_until(lambda: not self.session.status()["armed"])
        status = self.session.status()
        self.assertIn("flight envelope exceeded", status["last_disarm_reason"])
        self.assertIn("bank angle", status["last_disarm_reason"])


if __name__ == "__main__":
    unittest.main()
