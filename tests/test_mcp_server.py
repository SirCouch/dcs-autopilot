from __future__ import annotations

import asyncio
import unittest

from dcs_ai_pilot import mcp_server


class FakeSession:
    def __init__(self) -> None:
        self.calls = []
        self.started = False
        self.wait_timeout = None
        self.config = mcp_server.RuntimeConfig(telemetry_timeout_s=0.25)

    def start(self):
        self.started = True

    def status(self):
        return {"running": True, "armed": False}

    def wait_for_fresh_telemetry(self, timeout_s):
        self.wait_timeout = timeout_s
        return True

    def set_directive(self, directive):
        self.calls.append(("directive", directive))
        return {"directive": directive.as_dict()}

    def hold_current_flight(self):
        self.calls.append(("hold",))
        return {"held": True}

    def prepare_landing_profile(self, traffic_side):
        self.calls.append(("prepare_landing", traffic_side))
        return {"landing_profile": {"prepared": True, "traffic_side": traffic_side}}

    def cancel_landing_profile(self, reason):
        self.calls.append(("cancel_landing", reason))
        return {"landing_profile": None, "armed": False}

    def arm(self, confirmation):
        self.calls.append(("arm", confirmation))
        return {"armed": True}

    def disarm(self, reason):
        self.calls.append(("disarm", reason))
        return {"armed": False}


class MCPServerTests(unittest.TestCase):
    def setUp(self) -> None:
        self.session = FakeSession()
        mcp_server._replace_session(self.session)  # type: ignore[arg-type]

    def tearDown(self) -> None:
        mcp_server._replace_session(None)

    def test_tools_are_focused_and_annotated(self) -> None:
        tools = asyncio.run(mcp_server.server.list_tools())
        by_name = {tool.name: tool for tool in tools}
        self.assertEqual(
            set(by_name),
            {
                "get_flight_status",
                "set_flight_directive",
                "hold_current_flight",
                "prepare_93rd_landing_profile",
                "cancel_landing_profile",
                "arm_flight_control",
                "disarm_flight_control",
            },
        )
        self.assertTrue(by_name["get_flight_status"].annotations.read_only_hint)
        self.assertTrue(by_name["arm_flight_control"].annotations.destructive_hint)
        self.assertFalse(by_name["set_flight_directive"].annotations.open_world_hint)

    def test_tool_handlers_control_the_active_session(self) -> None:
        self.assertFalse(mcp_server.get_flight_status()["armed"])
        self.assertTrue(self.session.started)
        self.assertEqual(
            self.session.wait_timeout,
            self.session.config.telemetry_timeout_s,
        )
        result = mcp_server.set_flight_directive(180, 18000, 325, "turn south")
        self.assertEqual(result["directive"]["heading_deg"], 180)
        prepared = mcp_server.prepare_93rd_landing_profile("left")
        self.assertTrue(prepared["landing_profile"]["prepared"])
        cancelled = mcp_server.cancel_landing_profile("test cancel")
        self.assertIsNone(cancelled["landing_profile"])
        self.assertTrue(mcp_server.arm_flight_control("ARM DCS AI PILOT")["armed"])
        self.assertFalse(mcp_server.disarm_flight_control("test complete")["armed"])
        self.assertEqual(self.session.calls[-1], ("disarm", "test complete"))

    def test_server_instructions_require_user_authorization(self) -> None:
        self.assertIn("Never arm unless the user explicitly asks", mcp_server.INSTRUCTIONS)
        self.assertIn("weapons", mcp_server.INSTRUCTIONS)


if __name__ == "__main__":
    unittest.main()
