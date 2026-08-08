from __future__ import annotations

import json
import unittest

from dcs_ai_pilot.models import AxisCommand
from dcs_ai_pilot.protocol import PacketError, encode_command, parse_telemetry


class ProtocolTests(unittest.TestCase):
    def test_full_telemetry_packet(self) -> None:
        packet = {
            "source": "DCSAIPilot",
            "kind": "telemetry",
            "version": 2,
            "sequence": 42,
            "model_time": 12.5,
            "aircraft": "F-16C_50",
            "position_m": {"x": 1, "y": 3000, "z": 2},
            "velocity_mps": {"x": 0, "y": 1, "z": 150},
            "angular_velocity_rps": {"x": 0.1, "y": 0.2, "z": 0.3},
            "attitude_rad": {"heading": 1.0, "pitch": 0.05, "bank": -0.1},
            "ias_mps": 150,
            "tas_mps": 155,
            "vertical_speed_mps": 1,
            "aoa_rad": 0.05,
            "mach": 0.45,
            "agl_m": 2900,
            "acceleration_g": {"x": 0, "y": 1, "z": 0},
            "gear": {"nose": 1, "right": 1, "left": 1},
            "control_ack": {
                "active": True,
                "session": "0a1b",
                "sequence": 9,
                "pitch": 0.1,
                "roll": -0.2,
                "rudder": 0,
                "throttle": 0.7,
                "gear_down": True,
                "wheel_brake": False,
            },
        }
        telemetry = parse_telemetry(json.dumps(packet).encode())
        self.assertTrue(telemetry.controllable)
        self.assertEqual(telemetry.aircraft, "F-16C_50")
        self.assertAlmostEqual(telemetry.altitude_ft, 9842.52, places=1)
        self.assertTrue(telemetry.gear_down)
        self.assertTrue(telemetry.control_ack.active)

    def test_heartbeat_is_valid_but_not_controllable(self) -> None:
        telemetry = parse_telemetry(
            b'{"source":"DCSAIPilot","kind":"telemetry","version":1,'
            b'"sequence":1,"model_time":2.5,"aircraft":null}'
        )
        self.assertFalse(telemetry.occupied)
        self.assertFalse(telemetry.controllable)

    def test_optional_vectors_can_be_null(self) -> None:
        packet = {
            "source": "DCSAIPilot",
            "kind": "telemetry",
            "version": 1,
            "sequence": 2,
            "model_time": 4,
            "aircraft": "F-16C_50",
            "position_m": {"x": 0, "y": 3000, "z": 0},
            "velocity_mps": None,
            "angular_velocity_rps": None,
            "attitude_rad": {"heading": 0, "pitch": 0, "bank": 0},
            "ias_mps": 150,
            "vertical_speed_mps": 0,
        }
        telemetry = parse_telemetry(json.dumps(packet).encode())
        self.assertTrue(telemetry.controllable)
        self.assertIsNone(telemetry.velocity_mps)

    def test_wrong_source_and_nonfinite_values_are_rejected(self) -> None:
        with self.assertRaises(PacketError):
            parse_telemetry(b'{"source":"other","kind":"telemetry","version":1}')
        with self.assertRaises(PacketError):
            parse_telemetry(
                b'{"source":"DCSAIPilot","kind":"telemetry","version":1,'
                b'"sequence":1,"model_time":NaN,"aircraft":null}'
            )

    def test_command_encoding_is_bounded_and_versioned(self) -> None:
        packet = encode_command(
            AxisCommand(
                pitch=2,
                roll=-2,
                rudder=0.25,
                throttle=1.5,
                gear_down=True,
                wheel_brake=True,
            ),
            session_id="0a1b",
            sequence=7,
            expires_model_time=12.75,
            armed=True,
        ).decode()
        self.assertEqual(
            packet,
            "DCSAI/2|0a1b|7|12.750000|1|1.000000|-1.000000|0.250000|1.000000|1|1",
        )


if __name__ == "__main__":
    unittest.main()
