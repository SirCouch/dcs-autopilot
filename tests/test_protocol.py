from __future__ import annotations

import json
import re
import unittest
from pathlib import Path

from dcs_ai_pilot.config import RuntimeConfig
from dcs_ai_pilot.models import (
    REFUELING_RELEASE_OUTCOMES,
    REFUELING_RELEASE_THROTTLE_FLOOR,
    REFUELING_RELEASE_THROTTLE_STEP,
    AxisCommand,
)
from dcs_ai_pilot.protocol import PacketError, encode_command, parse_telemetry


class ProtocolTests(unittest.TestCase):
    def test_refueling_capability_and_ack_are_strict_and_optional(self) -> None:
        base = {"source": "DCSAIPilot", "kind": "telemetry", "version": 2,
                "sequence": 1, "model_time": 10, "control_ack": {"active": False}}
        legacy = parse_telemetry(json.dumps(base).encode())
        self.assertFalse(legacy.refueling_disconnect_supported)
        self.assertFalse(legacy.control_ack.refueling_disconnect_applied)
        packet = {**base, "refueling_disconnect_supported": True,
                  "control_ack": {"active": True, "refueling_disconnect_applied": True}}
        sample = parse_telemetry(json.dumps(packet).encode())
        self.assertTrue(sample.refueling_disconnect_supported)
        self.assertTrue(sample.control_ack.refueling_disconnect_applied)
        for invalid in (1, "true", {}, []):
            with self.subTest(invalid=invalid), self.assertRaises(PacketError):
                parse_telemetry(json.dumps({
                    **base, "refueling_disconnect_supported": invalid}).encode())
            with self.subTest(invalid=invalid), self.assertRaises(PacketError):
                parse_telemetry(json.dumps({**base, "control_ack": {
                    "active": True, "refueling_disconnect_applied": invalid}}).encode())

    def test_refueling_release_outcome_is_strict_and_matches_lua(self) -> None:
        base = {"source": "DCSAIPilot", "kind": "telemetry", "version": 2,
                "sequence": 1, "model_time": 10, "control_ack": {"active": False}}
        self.assertIsNone(parse_telemetry(json.dumps(base).encode()).control_ack.refueling_release)
        for outcome in sorted(REFUELING_RELEASE_OUTCOMES):
            sample = parse_telemetry(json.dumps({**base, "control_ack": {
                "active": False, "fault": "expired", "refueling_release": outcome}}).encode())
            self.assertEqual(sample.control_ack.refueling_release, outcome)
        for invalid in ("DISCONNECTED", "", 1, True, {}):
            with self.subTest(invalid=invalid), self.assertRaises(PacketError):
                parse_telemetry(json.dumps({**base, "control_ack": {
                    "active": False, "refueling_release": invalid}}).encode())
        # The bridge's outcome strings and thrust-release constants must agree.
        source = (Path(__file__).parents[1] / "dcs" / "DCSAIPilotExport.lua").read_text(
            encoding="utf-8")
        release = source[source.index("local function releaseRefueling"):]
        release = release[:release.index("\nend\n")]
        emitted = set(re.findall(r'"([a-z_]+)"', release)) & {
            "disconnected", "not_in_contact", "door_closed", "failed", "unavailable"}
        self.assertEqual(emitted, REFUELING_RELEASE_OUTCOMES)
        step = re.search(r"refuelingReleaseThrottleStep = ([0-9.]+)", source)
        floor = re.search(r"refuelingReleaseThrottleFloor = ([0-9.]+)", source)
        self.assertEqual(float(step.group(1)), REFUELING_RELEASE_THROTTLE_STEP)
        self.assertEqual(float(floor.group(1)), REFUELING_RELEASE_THROTTLE_FLOOR)

    def test_v3_load_air_and_configuration_fields(self) -> None:
        base = {"source": "DCSAIPilot", "kind": "telemetry", "version": 3,
                "sequence": 1, "model_time": 10.0, "ias_mps": 100.0, "tas_mps": 110.0,
                "mach": 0.33, "aircraft": "F-16C_50"}
        packet = {
            **base,
            # As measured live: a fraction of internal capacity, tanks included.
            "fuel_kg": {"internal": 1.207, "external": 0},
            "wind_mps": {"x": -3, "y": 0, "z": 4},
            # 110 m/s through the air; "tas_mps" is DCS's inertial speed.
            "velocity_mps": {"x": 107, "y": 0, "z": 4},
            "pressure_mmhg": 620.5,
            "sideslip_raw": 0.5,
            "mech": {"gear": 1, "flaps": 0.5, "speedbrakes": 0.25, "wheelbrakes": 0},
            "payload": [{"station": 1, "name": "AIM-9M", "count": 1},
                        {"station": 4, "name": "Fuel tank 370 gal", "count": 1}],
        }
        sample = parse_telemetry(json.dumps(packet).encode())
        self.assertAlmostEqual(sample.fuel_kg, 1.207 * 3_249.0)
        self.assertEqual((sample.wind_mps.x, sample.wind_mps.z), (-3.0, 4.0))
        self.assertEqual(sample.pressure_mmhg, 620.5)
        self.assertEqual((sample.flaps, sample.speedbrakes, sample.wheelbrakes), (0.5, 0.25, 0.0))
        self.assertEqual([store.name for store in sample.stores], ["AIM-9M", "Fuel tank 370 gal"])
        self.assertAlmostEqual(sample.density_ratio, (100.0 / 110.0) ** 2)
        self.assertEqual(sample.planner_payload()["fuel_kg"], round(1.207 * 3_249.0, 1))
        # No mass for an aircraft whose capacity (the fraction's unit) is unknown.
        other = parse_telemetry(json.dumps({**packet, "aircraft": "FA-18C_hornet"}).encode())
        self.assertIsNone(other.fuel_kg)

        # Packets between the once-a-second store lists, and v2 packets.
        between = parse_telemetry(json.dumps(base).encode())
        self.assertIsNone(between.stores)
        self.assertIsNone(between.fuel_kg)
        self.assertEqual(
            parse_telemetry(json.dumps({**base, "payload": []}).encode()).stores, (),
        )
        self.assertIsNone(parse_telemetry(json.dumps({**base, "version": 2}).encode()).wind_mps)
        for bad in ({"fuel_kg": 5}, {"mech": []}, {"payload": {}},
                    {"payload": [{"station": 0, "name": "x", "count": 1}]},
                    {"payload": [{"station": 1, "count": 1}]},
                    {"wind_mps": {"x": 1}}):
            with self.subTest(bad=bad), self.assertRaises(PacketError):
                parse_telemetry(json.dumps({**base, **bad}).encode())

    def test_malformed_ack_fields_and_versions_raise_packet_error(self) -> None:
        base = {
            "source": "DCSAIPilot", "kind": "telemetry", "version": 2,
            "sequence": 1, "model_time": 10.0,
        }
        for field in ("pitch", "roll", "rudder", "throttle"):
            with self.subTest(field=field), self.assertRaises(PacketError):
                parse_telemetry(json.dumps({
                    **base, "control_ack": {"active": True, field: None}
                }).encode())
        for version in ([], {}, True, "2"):
            with self.subTest(version=version), self.assertRaises(PacketError):
                parse_telemetry(json.dumps({**base, "version": version}).encode())
        with self.assertRaises(PacketError):
            parse_telemetry(json.dumps({**base, "model_time": 10**400}).encode())

    def test_bridge_fault_ack_is_parseable_without_applied_axes(self) -> None:
        sample = parse_telemetry(json.dumps({
            "source": "DCSAIPilot", "kind": "telemetry", "version": 2,
            "sequence": 2, "model_time": 10.1,
            "control_ack": {"active": False, "session": "aabb", "sequence": 1,
                            "fault": "DCS actuator command failed"},
        }).encode())
        self.assertEqual(sample.control_ack.fault, "DCS actuator command failed")
        self.assertFalse(sample.control_ack.active)

    def test_command_and_configuration_enforce_short_finite_local_lifetime(self) -> None:
        for expiry in (10.0, 9.0, 10.251, float("inf"), float("nan")):
            with self.subTest(expiry=expiry), self.assertRaises(ValueError):
                encode_command(
                    AxisCommand(), session_id="abcd", sequence=1, model_time=10.0,
                    expires_model_time=expiry, armed=True,
                )
        for ttl in (0.0, -1.0, 0.251, float("inf"), float("nan")):
            with self.subTest(ttl=ttl), self.assertRaises(ValueError):
                RuntimeConfig(command_ttl_s=ttl)
        with self.assertRaisesRegex(ValueError, "127.0.0.1"):
            RuntimeConfig(host="0.0.0.0")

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
            model_time=12.5,
            expires_model_time=12.75,
            armed=True,
        ).decode()
        self.assertEqual(
            packet,
            "DCSAI/2|0a1b|7|12.750000|1|1.000000|-1.000000|0.250000|1.000000|1|1",
        )


if __name__ == "__main__":
    unittest.main()
