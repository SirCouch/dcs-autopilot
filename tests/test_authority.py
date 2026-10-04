from __future__ import annotations

import unittest

from dcs_ai_pilot.authority import encode_authority_packet, parse_authority_packet
from dcs_ai_pilot.models import AxisCommand, ControlAck, FlightDirective, Telemetry
from dcs_ai_pilot.overlay import render_overlay


def telemetry(ack: ControlAck | None) -> Telemetry:
    return Telemetry(
        sequence=1,
        model_time=1,
        aircraft="F-16C_50",
        control_ack=ack,
    )


class AuthorityTests(unittest.TestCase):
    def packet(self, ack: ControlAck | None, *, armed: bool = True) -> dict:
        encoded = encode_authority_packet(
            armed=armed,
            fresh=True,
            telemetry=telemetry(ack),
            directive=FlightDirective(90, 5000, 250),
            command=AxisCommand(pitch=0.1, roll=-0.2, throttle=0.6),
            session_id="001122aabbcc",
            mission={"phase": "BREAK"},
            profile={"control_stage": "BREAK"},
            disarm_reason=None,
            error=None,
        )
        return parse_authority_packet(encoded)

    def test_green_proof_requires_matching_dcs_ack(self) -> None:
        matching = self.packet(
            ControlAck(
                active=True,
                session="001122aabbcc",
                sequence=8,
                pitch=0.1,
                roll=-0.2,
                throttle=0.6,
            )
        )
        self.assertTrue(matching["dcs_acknowledged"])
        title, color, lines = render_overlay(matching, age_s=0.1)
        self.assertIn("ACTIVE", title)
        self.assertEqual(color, "#39ff88")
        self.assertTrue(any("AI FLIGHT INPUTS ARE BEING APPLIED" in line for line in lines))
        self.assertTrue(any("DCS ACK #8" in line for line in lines))

        wrong_session = self.packet(ControlAck(active=True, session="deadbeef", sequence=9))
        self.assertFalse(wrong_session["dcs_acknowledged"])
        title, color, _lines = render_overlay(wrong_session, age_s=0.1)
        self.assertIn("WAITING", title)
        self.assertEqual(color, "#ffd166")

        disarmed = self.packet(None, armed=False)
        title, color, lines = render_overlay(disarmed, age_s=0.1)
        self.assertIn("YOU ARE FLYING", title)
        self.assertEqual(color, "#ff5c6c")
        self.assertTrue(any("NO AI FLIGHT INPUTS" in line for line in lines))

    def test_overlay_times_out_instead_of_preserving_a_stale_claim(self) -> None:
        payload = self.packet(ControlAck(active=True, session="001122aabbcc", sequence=8))
        title, _color, _lines = render_overlay(payload, age_s=2.0)
        self.assertIn("OFFLINE", title)


if __name__ == "__main__":
    unittest.main()
